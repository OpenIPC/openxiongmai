#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Test scenes for vi-inject, and the measurements of what an encoder made
of them.

  bench.py gen [-W 1280] [-H 720] [-n 8] [--sigma 2.5] [--move] scene.nv12
      writes n frames of a still scene -- flat sky and snow, a band of fine
      texture like foliage, hard-edged dark blocks like parked cars -- each
      with fresh temporal noise of that sigma (luma; half of it on chroma),
      and scene.clean.y, the noise-free luma the measurements compare with.
      --move adds a block crossing the snow, 16 pixels a frame; the rows it
      crosses are kept in scene.json and left out of every measurement.

  bench.py measure scene.nv12 stream.(h264|mp4) [--skip-frames 15]
      decodes the stream and reports: bitrate (from the stream's
      timestamps), P-frame QP, the P-frame macroblock mix (skip, inter,
      intra 16x16, intra 4x4), luma PSNR against the clean scene, and
      flicker -- the mean frame-to-frame change of the decoded flat areas,
      beside what the input's noise alone gives there. The stream needs
      timestamps (a container) or a frame rate in its headers; a decode or
      analysis that fails, or leaves fewer than two frames after
      --skip-frames, is an error rather than a row of zeros.

Needs numpy, ffmpeg and ffprobe. The scene is static, so no frame
alignment is needed: every decoded frame is held against the same clean
picture.
"""
import argparse
import json
import re
import subprocess
import sys

import numpy as np

def regions(w, h):
    """The scene's parts, as (row slice, column slice)"""
    sky = (slice(0, h * 3 // 10), slice(0, w))
    trees = (slice(h * 3 // 10, h * 5 // 10), slice(0, w))
    snow = (slice(h * 5 // 10, h), slice(0, w))
    return sky, trees, snow


def move_rows(h):
    """The rows --move's block crosses, with the margin the mask leaves
    round edges"""
    y = h * 8 // 10
    return max(0, y - 16), min(h, y + 64 + 16)


def flat_mask(w, h):
    """Flat areas: the sky and the snow, less a margin round the cars and
    the texture band, where an edge's ringing would count as flicker"""
    m = np.zeros((h, w), bool)
    sky, trees, snow = regions(w, h)
    m[sky] = True
    m[snow] = True
    m[sky[0].stop - 16:trees[0].stop + 16, :] = False
    for x, y, cw, ch in cars(w, h):
        m[max(0, y - 16):y + ch + 16, max(0, x - 16):x + cw + 16] = False
    return m


def cars(w, h):
    rng = np.random.default_rng(7)
    out = []
    y = h * 6 // 10
    x = w // 20
    while x < w - w // 8:
        cw = int(w * rng.uniform(0.07, 0.1))
        ch = int(h * rng.uniform(0.07, 0.09))
        out.append((x, y + int(rng.integers(0, h // 20)), cw, ch))
        x += cw + int(w * rng.uniform(0.02, 0.05))
    return out


def clean_scene(w, h):
    rng = np.random.default_rng(1)
    y = np.zeros((h, w), np.float32)
    sky, trees, snow = regions(w, h)
    # sky: a gentle gradient, the kind a quantiser bands and flickers on
    rows = np.arange(sky[0].stop, dtype=np.float32)[:, None]
    y[sky] = 196 + 12 * rows / max(1, sky[0].stop)
    # foliage: band-limited noise, fine detail with no motion
    t = rng.normal(0, 1, (trees[0].stop - trees[0].start, w)).astype(np.float32)
    k = np.array([1, 4, 6, 4, 1], np.float32) / 16
    for axis in (0, 1):
        t = np.apply_along_axis(lambda v: np.convolve(v, k, "same"), axis, t)
    y[trees] = np.clip(80 + 140 * t, 16, 235)
    # snow: almost flat, a faint slope
    rows = np.arange(h - snow[0].start, dtype=np.float32)[:, None]
    y[snow] = 214 - 6 * rows / max(1, h - snow[0].start)
    for x, cy, cw, ch in cars(w, h):
        y[cy:cy + ch, x:x + cw] = 45 + (x * 7 % 40)
    return np.clip(y, 0, 255)


def gen(a):
    w, h = a.W, a.H
    base = clean_scene(w, h)
    rng = np.random.default_rng(2)
    uv = np.full((h // 2, w), 128, np.float32)
    with open(a.out, "wb") as f:
        for i in range(a.n):
            y = base.copy()
            if a.move:
                bx = (i * 16) % (w - 96)
                y[h * 8 // 10:h * 8 // 10 + 64, bx:bx + 96] = 60
            y += rng.normal(0, a.sigma, (h, w))
            c = uv + rng.normal(0, a.sigma / 2, uv.shape)
            f.write(np.clip(np.rint(y), 0, 255).astype(np.uint8).tobytes())
            f.write(np.clip(np.rint(c), 0, 255).astype(np.uint8).tobytes())
    stem = re.sub(r"\.nv12$", "", a.out)
    np.clip(np.rint(base), 0, 255).astype(np.uint8).tofile(stem + ".clean.y")
    with open(stem + ".json", "w") as f:
        json.dump({"width": w, "height": h, "frames": a.n,
                   "move_rows": list(move_rows(h)) if a.move else None}, f)
    print(f"{a.out}: {a.n} frames {w}x{h}, noise sigma {a.sigma}"
          f"{', moving block' if a.move else ''}")


def run(cmd, binary=False):
    r = subprocess.run(cmd, capture_output=True, text=not binary)
    if r.returncode:
        err = r.stderr if not binary else r.stderr.decode(errors="replace")
        sys.exit(f"{cmd[0]} failed ({r.returncode}): {err.strip()[-400:]}")
    return r


# the symbols ffmpeg's -debug mb_type prints for a macroblock
MB_FIRST = set("SPAiIdDgG><X|=+-?")


def measure(a):
    probe = json.loads(run(
        ["ffprobe", "-v", "error", "-select_streams", "v", "-show_entries",
         "stream=width,height,avg_frame_rate,r_frame_rate:"
         "packet=pts_time,size,flags", "-of", "json", a.stream]).stdout)
    st = probe["streams"][0]
    w, h = st["width"], st["height"]
    pk = probe["packets"]
    t = [float(p["pts_time"]) for p in pk if p.get("pts_time") not in (None, "N/A")]
    if len(t) > 1:
        dur = (max(t) - min(t)) * len(t) / (len(t) - 1)
    else:
        num, _, den = (st.get("avg_frame_rate") or st.get("r_frame_rate")
                       or "0/0").partition("/")
        fps = float(num) / float(den) if den and float(den) else 0
        if not fps:
            sys.exit(f"{a.stream}: no timestamps and no frame rate: record it "
                     "into a container (.mp4, .mkv)")
        dur = len(pk) / fps
    kbps = sum(int(p["size"]) for p in pk) * 8 / dur / 1000

    # slice QP: pic_init_qp + slice_qp_delta
    trace = run(["ffmpeg", "-hide_banner", "-i", a.stream, "-c", "copy",
                 "-bsf:v", "trace_headers", "-f", "null", "-"]).stderr
    init, qp_p, qp_i, sl = 26, [], [], 0
    for line in trace.splitlines():
        m = re.search(r"(\w+)\s+[01]+ = (-?\d+)$", line)
        if not m:
            continue
        k, v = m.group(1), int(m.group(2))
        if k == "pic_init_qp_minus26":
            init = 26 + v
        elif k == "slice_type":
            sl = v % 5
        elif k == "slice_qp_delta":
            (qp_i if sl == 2 else qp_p).append(init + v)
    if not qp_p:
        sys.exit(f"{a.stream}: no P slices in the headers' trace")

    # macroblock mix of the P frames after the first few; every other
    # frame type ends the run, and only macroblock symbols count
    dbg = run(["ffmpeg", "-hide_banner", "-debug", "mb_type", "-i", a.stream,
               "-f", "null", "-"]).stderr
    cnt, fr, inp = {}, 0, False
    for line in dbg.splitlines():
        m = re.search(r"New frame, type: (\w)", line)
        if m:
            if m.group(1) == "P":
                fr += 1
                inp = fr > a.skip_frames
            else:
                inp = False
            continue
        if not inp or not line.startswith("[h264 @"):
            continue
        toks = re.sub(r"^\[h264 @ [^]]*\] *", "", line).split()
        mbs = [c for c in toks if not c.isdigit()]
        if mbs and all(c[0] in MB_FIRST and len(c) <= 3 for c in mbs):
            for c in mbs:
                cnt[c[0]] = cnt.get(c[0], 0) + 1
    tot = sum(cnt.values())
    if not tot:
        sys.exit(f"{a.stream}: no P-frame macroblocks in the decoder's debug "
                 f"output (fewer than {a.skip_frames + 1} P frames?)")
    mix = {k: 100.0 * cnt.get(c, 0) / tot
           for k, c in (("skip", "S"), ("inter", ">"), ("i16", "I"),
                        ("i4", "i"))}

    # decoded luma against the clean scene, and its flicker in flat areas,
    # a frame at a time
    stem = re.sub(r"\.nv12$", "", a.scene)
    clean = np.fromfile(stem + ".clean.y", np.uint8).astype(np.float32)
    if clean.size != w * h:
        sys.exit("the stream is {}x{}, the scene is not".format(w, h))
    clean = clean.reshape(h, w)
    use = np.ones((h, w), bool)
    try:
        with open(stem + ".json") as f:
            rows = json.load(f).get("move_rows")
        if rows:
            use[rows[0]:rows[1], :] = False
    except FileNotFoundError:
        pass
    mask = flat_mask(w, h) & use
    fsz = w * h * 3 // 2
    dec = subprocess.Popen(["ffmpeg", "-v", "error", "-i", a.stream, "-f",
                            "rawvideo", "-"], stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE)
    n, psnrs, flicks, prev = 0, [], [], None
    while True:
        buf = dec.stdout.read(fsz)
        if len(buf) < fsz:
            break
        n += 1
        if n <= a.skip_frames:
            continue
        y = np.frombuffer(buf, np.uint8, w * h).reshape(h, w).astype(np.float32)
        mse = float(((y - clean) ** 2)[use].mean())
        psnrs.append(10 * np.log10(255 ** 2 / max(mse, 1e-6)))
        if prev is not None:
            flicks.append(float(np.abs(y - prev)[mask].mean()))
        prev = y
    err = dec.stderr.read().decode(errors="replace")
    if dec.wait():
        sys.exit(f"ffmpeg could not decode {a.stream}: {err.strip()[-400:]}")
    if len(psnrs) < 2:
        sys.exit(f"{a.stream}: {len(psnrs)} frames after --skip-frames "
                 f"{a.skip_frames}; two at least are needed")
    psnr, flick = float(np.mean(psnrs)), float(np.mean(flicks))

    # what the input's noise alone gives: frame to frame of the source
    src = np.memmap(a.scene, np.uint8, "r")
    ns = src.size // fsz
    src_flick = float(np.mean([
        np.abs(src[i * fsz:i * fsz + w * h].reshape(h, w).astype(np.float32) -
               src[(i - 1) * fsz:(i - 1) * fsz + w * h].reshape(h, w))[mask].mean()
        for i in range(1, ns)])) if ns > 1 else 0.0

    print(f"{a.stream}: {kbps:.0f} kbps, P QP {np.mean(qp_p):.1f}"
          f" (I {np.mean(qp_i) if qp_i else 0:.1f}), P MBs skip {mix['skip']:.1f}%"
          f" inter {mix['inter']:.1f}% i16 {mix['i16']:.1f}% i4 {mix['i4']:.1f}%,"
          f" PSNR {psnr:.2f} dB, flicker {flick:.2f} (input noise {src_flick:.2f})")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="cmd", required=True)
    g = s.add_parser("gen")
    g.add_argument("-W", type=int, default=1280)
    g.add_argument("-H", type=int, default=720)
    g.add_argument("-n", type=int, default=8)
    g.add_argument("--sigma", type=float, default=2.5)
    g.add_argument("--move", action="store_true")
    g.add_argument("out")
    m = s.add_parser("measure")
    m.add_argument("scene")
    m.add_argument("stream")
    m.add_argument("--skip-frames", type=int, default=15)
    a = p.parse_args()
    gen(a) if a.cmd == "gen" else measure(a)


if __name__ == "__main__":
    main()
