# SPDX-License-Identifier: MIT
"""A compiled YOLOv8 (.dpu) against its FP32 ONNX on the same pictures.

    python3 evaluate.py model.onnx model.dpu images_dir [--order bgr]

The int8 side is sim.run_model (bit-exact with the chip) on the picture's
u8 planes; the FP32 side is onnxruntime on the same pixels / 255. Reports
each output's cosine similarity and, as OpenIPC/xmnpu-models' eval.py
does, whether every detection at PASS_SCORE or above on one side has one
of the same class overlapping it by PASS_IOU on the other.
"""
import argparse
import glob
import os

import numpy as np

import ir
import sim
import xmv1
from compile import load_pixels, normalise, parse_norm

PASS_SCORE, PASS_IOU, NMS_IOU, KEEP = 0.5, 0.6, 0.45, 0.25


def decode(outs, in_h, in_w):
    """Raw YOLOv8 head maps (box 64 ch, cls N ch, per scale) to boxes."""
    dets = []
    for i in range(0, len(outs), 2):
        bx, cl = outs[i], outs[i + 1]
        _, gh, gw = cl.shape
        stride = in_w / gw
        sc = 1 / (1 + np.exp(-cl))
        best = sc.max(0)
        cls = sc.argmax(0)
        ys, xs = np.nonzero(best >= KEEP)
        for y, x in zip(ys, xs):
            b = bx[:, y, x].reshape(4, 16)
            e = np.exp(b - b.max(1, keepdims=True))
            d = (e / e.sum(1, keepdims=True) * np.arange(16)).sum(1) * stride
            cx, cy = (x + 0.5) * stride, (y + 0.5) * stride
            dets.append([cx - d[0], cy - d[1], cx + d[2], cy + d[3],
                         float(best[y, x]), int(cls[y, x])])
    dets.sort(key=lambda d: -d[4])
    kept = []
    for d in dets:
        if all(k[5] != d[5] or iou(k, d) <= NMS_IOU for k in kept):
            kept.append(d)
    return kept


def iou(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    i = w * h
    return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1])
                - i)


def unmatched(ref, other):
    """ref's detections at PASS_SCORE or above with no counterpart in
    other: the same class, overlapping by PASS_IOU, each counterpart
    taken once, best scores first."""
    used = set()
    miss = []
    for r in sorted(ref, key=lambda d: -d[4]):
        if r[4] < PASS_SCORE:
            continue
        best, bi = None, 0.0
        for i, o in enumerate(other):
            if i in used or o[5] != r[5]:
                continue
            v = iou(o, r)
            if v >= PASS_IOU and v > bi:
                best, bi = i, v
        if best is None:
            miss.append(r)
        else:
            used.add(best)
    return miss


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('onnx')
    ap.add_argument('dpu')
    ap.add_argument('images')
    ap.add_argument('--order', default='bgr')
    ap.add_argument('--input-norm', default='0,255', type=parse_norm,
                    metavar='MEAN,STD')
    ap.add_argument('--md', metavar='NAME',
                    help='print Markdown table rows for model NAME')
    a = ap.parse_args()
    m = xmv1.read(open(a.dpu, 'rb').read())
    g = ir.load(a.onnx)
    c, h, w = g.in_shape
    paths = sorted(glob.glob(os.path.join(a.images, '*')))
    pics = [load_pixels(p, h, w) for p in paths]
    perm = {'rgb': [0, 1, 2], 'bgr': [2, 1, 0]}[a.order]
    fails = 0
    for p, pix in zip(paths, pics):
        ref = ir.run_fp32(a.onnx, normalise(pix, a.input_norm))
        ref = [r[0] for r in ref]
        q = sim.run_model(m, pix[perm])
        deq = [qi.astype(np.float32) * 2.0 ** -t.quant.fl
               for qi, (_, t) in zip(q, m.outputs)]
        cos = [float((r * d).sum() / (np.linalg.norm(r) * np.linalg.norm(d)
                                     + 1e-12)) for r, d in zip(ref, deq)]
        dr, dq = decode(ref, h, w), decode(deq, h, w)
        miss = unmatched(dr, dq) + unmatched(dq, dr)
        fails += bool(miss)
        nf = sum(d[4] >= PASS_SCORE for d in dr)
        nq = sum(d[4] >= PASS_SCORE for d in dq)
        verdict = 'ok' if not miss else 'MISMATCH %d' % len(miss)
        if a.md:
            print('| %s | %s | %s | %d | %d | %s |' % (
                a.md, os.path.basename(p), ' '.join('%.3f' % v for v in cos),
                nf, nq, verdict))
        else:
            print('%-22s cos %s  FP32 %d  int8 %d  %s' % (
                os.path.basename(p), ' '.join('%.3f' % v for v in cos),
                nf, nq, verdict))
    if not a.md:
        print('%d of %d pictures differ; accumulator overflows: %d layers' %
              (fails, len(paths), len(sim.OVERFLOW)))
    return fails or bool(sim.OVERFLOW)


if __name__ == '__main__':
    raise SystemExit(1 if main() else 0)
