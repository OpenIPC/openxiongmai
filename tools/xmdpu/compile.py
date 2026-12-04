# SPDX-License-Identifier: MIT
"""ONNX to XMV1 for the V200 series' CNN accelerator.

    python3 compile.py model.onnx calib_dir out.dpu [--input-order bgr]

The network (ir.py) is quantized to the chip's arithmetic (sim.py): int8
tensors with a power-of-two fixed point each, int8 weights with one fixed
point a layer, int16 biases at the accumulator's, which is 16 bits and
saturates, so every layer's fixed points keep its accumulator (measured
on the calibration pictures, with a margin) in range.

Accelerator layers: convolutions (1x1, 3x3, stride 1 or 2) with no
activation, ReLU, LeakyReLU (a table, tables.leaky) or the sigmoid
(the vendor's table); element-wise adds. CPU layers (libxmv200 nn.c):
max pooling (SPPF's 5x5) and nearest upsampling. A concat is layout: its
inputs are written next to each other in the work area.

The input is the picture's u8 planes, each pixel halved (fl -1), as the
vendor's models take it; the first convolution has 1/255 folded in, and
its input channels in the order the camera gives them (--input-order).
"""
import argparse
import glob
import math
import os
import sys

import numpy as np

import desc
import ir
import xmv1

ACC_MAX = 32767
ACC_STAT = 0  # 0: the calibration's largest pre-activation; 1: p99.99
ACC_MARGIN = 1.0  # the calibration's largest accumulator, times this, fits
ALIGN = 4096  # work-area offsets
LEAKY_M = 4  # a LeakyReLU table holds 16 * leaky(n)

PERM = {'rgb': [0, 1, 2], 'bgr': [2, 1, 0]}

# our CPU operations (libxmv200 nn.c), beside the vendor's numbering
OP_INPUT = 0
OP_UPSAMPLE = 200  # prm: factor
OP_MAXPOOL = 201  # prm: k, s, pad
OP_CONV, OP_CONV_RELU, OP_ADD, OP_TABLE = 7, 8, 26, 101


def leaky_table(alpha):
    n = np.arange(4096, dtype=np.float64) - 2048
    v = np.where(n >= 0, n, n * alpha) * (1 << LEAKY_M)
    return np.clip(np.floor(v + 0.5), -32768, 32767).astype('<i2').tobytes()


def pitch(w):
    return (w + 15) & ~15


def fl_for(absmax, top=127.0):
    """The finest power-of-two fixed point that holds absmax."""
    if absmax <= 0:
        return 7
    return int(math.floor(math.log2(top / absmax)))


class Groups:
    """Tensors that must share one fixed point."""

    def __init__(self):
        self.p = {}

    def find(self, t):
        self.p.setdefault(t, t)
        while self.p[t] != t:
            self.p[t] = self.p[self.p[t]]
            t = self.p[t]
        return t

    def union(self, a, b):
        self.p[self.find(a)] = self.find(b)


def quantize(g, stats, in_fl=-1, fixed=None):
    """Fixed points: {tensor: fl}, {conv op name: fl_w}. `fixed` sets some
    tensors' outright (a YOLOv8's class logits: only those near the
    threshold matter, so a fine grid that clips the rest)."""
    grp = Groups()
    for o in g.ops:
        if o.kind in ('concat', 'upsample', 'maxpool'):
            for i in o.ins:
                grp.union(i, o.out)
    want = {}
    err = getattr(stats, 'err', {})
    for t, (mx, p) in stats.items():
        # the fixed point with the least error on the calibration pictures
        # (clipping a rare outlier can pay), else from the range
        want[t] = min(err[t], key=err[t].get) if err.get(t) else fl_for(p)
    want[g.input] = in_fl
    for t, f in (fixed or {}).items():
        if t not in want:
            raise ValueError('--fl: no tensor %s' % t)
        want[t] = f
    fl = {}
    for t in want:
        r = grp.find(t)
        fl[r] = min(fl.get(r, 99), want[t])

    def get(t):
        return fl[grp.find(t)]

    def lower(t, v):
        r = grp.find(t)
        if v < fl[r]:
            fl[r] = v
            return True
        return False

    if grp.find(g.input) != g.input:
        raise ValueError('the input cannot share a fixed point')
    flw = {}
    changed = True
    while changed:
        changed = False
        for o in g.ops:
            if o.kind == 'conv':
                fin = get(o.ins[0])
                wmax = float(np.abs(o.w).max()) or 1.0
                pre = stats[o.pre][ACC_STAT]
                bmax = float(np.abs(o.b).max())
                a = fl_for(pre * ACC_MARGIN, ACC_MAX)
                if bmax > 0:
                    a = min(a, fl_for(bmax, ACC_MAX))
                fw = min(best_weight_fl(o.w), a - fin)
                flw[o.name] = fw
                facc = fin + fw
                if get(o.out) > facc:  # an output finer than the sums
                    changed |= lower(o.out, facc)
            elif o.kind == 'add':
                top = max(get(o.ins[0]), get(o.ins[1]))
                if get(o.out) > top:
                    changed |= lower(o.out, top)
    return {t: get(t) for t in set(list(want) + [o.out for o in g.ops])}, flw


def best_weight_fl(w, candidates=3):
    """The weights' fixed point with the least squared error, from the one
    that holds the largest weight down (clipping a rare large weight can
    pay)."""
    top = fl_for(float(np.abs(w).max()) or 1.0)
    best, be = top, None
    for fl in range(top, top + candidates):
        q = np.clip(np.round(w * 2.0 ** fl), -127, 127) * 2.0 ** -fl
        e = float(((q - w) ** 2).sum())
        if be is None or e < be:
            best, be = fl, e
    return best


def bias_correction(w, wq, fw, mean_in):
    """What the quantized weights add on average to each output (their
    error against the inputs' per-channel means), to take off the bias."""
    if mean_in is None or len(mean_in) != w.shape[1]:
        return np.zeros(w.shape[0], np.float32)
    dw = (wq.astype(np.float64) * 2.0 ** -fw - w).sum(axis=(2, 3))
    return (dw @ np.asarray(mean_in, np.float64)).astype(np.float32)


def first_conv_fold(g, order):
    """The input is u8 pixels (fl -1 halves them): fold 1/255 and the
    camera's plane order into the convolutions that read it."""
    perm = PERM[order]
    for o in g.ops:
        if g.input in o.ins:
            if o.kind != 'conv':
                raise ValueError('the input must go to convolutions only')
            o.w = (o.w / 255.0)[:, perm].astype(np.float32)


def plan_memory(g, steps, outputs):
    """Work-area offsets: each buffer (a tensor, or a concat's region with
    its inputs inside it) lives from its first write to its last read."""
    region = {}  # tensor -> (concat output, offset within)
    for o in g.ops:
        if o.kind == 'concat':
            off = 0
            for i in o.ins:
                if i in region:
                    raise ValueError('%s is in two concats' % i)
                region[i] = (o.out, off)
                c, h, w = g.shapes[i]
                off += c * h * pitch(w)

    def owner(t):
        while t in region:
            t = region[t][0]
        return t

    def rel(t):
        off = 0
        while t in region:
            off += region[t][1]
            t = region[t][0]
        return off

    def size(t):
        c, h, w = g.shapes[t]
        return c * h * pitch(w)

    life = {}
    for step, o in enumerate(steps):
        for t in o.ins:
            b = owner(t)
            life[b] = (life.get(b, (step, step))[0], step)
        b = owner(o.out)
        life[b] = (min(life.get(b, (step, step))[0], step),
                   max(life.get(b, (step, step))[1], step))
    b = owner(g.input)
    life[b] = (-1, life.get(b, (-1, -1))[1])
    free, offs, top = [], {}, 0  # free: (off, len)
    order = sorted(life, key=lambda b: life[b][0])
    active = []
    for b in order:
        if b in outputs:
            continue
        start = life[b][0]
        for a in list(active):
            if life[a][1] < start:
                free.append((offs[a], (size(a) + ALIGN - 1) // ALIGN * ALIGN))
                active.remove(a)
        free.sort()
        # merge neighbours
        merged = []
        for f in free:
            if merged and merged[-1][0] + merged[-1][1] == f[0]:
                merged[-1] = (merged[-1][0], merged[-1][1] + f[1])
            else:
                merged.append(f)
        free = merged
        n = (size(b) + ALIGN - 1) // ALIGN * ALIGN
        for i, (fo, fl_) in enumerate(free):
            if fl_ >= n:
                offs[b] = fo
                free[i] = (fo + n, fl_ - n)
                break
        else:
            offs[b] = top
            top += n
        active.append(b)
    out = {}
    for t in g.shapes:
        b = owner(t)
        if b in offs:
            out[t] = offs[b] + rel(t)
    return out, top


def compile_graph(g, stats, order='bgr', fixed=None, name='model'):
    first_conv_fold(g, order)
    # the folded weights change the first layers' ranges: re-measured by
    # the caller passing stats of the folded graph is not needed, since the
    # fold only rescales the input (u8 pixels against pixels / 255)
    fls, flw = quantize(g, stats, fixed=fixed)
    steps = [o for o in g.ops if o.kind != 'concat']
    outputs = set(g.outputs)
    # A concat is its inputs written side by side in one region, which
    # the accelerator's layers read as one tensor. A model output has its
    # own buffer, so it can be neither a concat nor one's input; and the
    # CPU layers take a whole tensor written by one layer.
    for o in g.ops:
        if o.kind != 'concat':
            continue
        if o.out in outputs:
            raise ValueError('%s: a concat cannot be a model output' % o.out)
        for t in o.ins:
            if t in outputs:
                raise ValueError('%s: a model output cannot also be a '
                                 'concat\'s input' % t)
    for o in steps:
        p = g.producer(o.ins[0])
        if o.kind in ('upsample', 'maxpool') and p is not None and \
                p.kind == 'concat' and len(p.ins) > 1:
            raise ValueError('%s: a CPU layer on a concat' % o.name)
    offs, pool = plan_memory(g, steps, outputs)
    tables = {}

    # segments: runs of accelerator layers, and CPU layers between them
    segs = []
    for o in steps:
        dpu = o.kind in ('conv', 'add')
        if not segs or segs[-1][0] != dpu:
            segs.append((dpu, []))
        segs[-1][1].append(o)
    # the input layer is segment 0
    node_of = {g.input: (0, 0)}
    layers_by_seg = [[_input_layer(g, fls, offs[g.input])]]
    for si, (dpu, ops) in enumerate(segs, start=1):
        ls = []
        for k, o in enumerate(ops):
            node_of[o.out] = (si, k)
        layers_by_seg.append(ls)

    def src_ref(t):
        # a concat's tensor: the layer that writes the start of its region
        while g.producer(t) is not None and g.producer(t).kind == 'concat':
            t = g.producer(t).ins[0]
        return node_of[t]

    lid = 1
    out_index = {t: i for i, t in enumerate(g.outputs)}
    for si, (dpu, ops) in enumerate(segs, start=1):
        loaded = None
        specs = []
        for o in ops:
            c, h, w = g.shapes[o.out]
            is_out = o.out in outputs
            L = xmv1.Layer(name=o.out[:120], dpu=dpu, op=0, x=1, ins=[],
                           out_off=0 if is_out else offs[o.out],
                           tens3=[lid, 1000 + lid, 0 if is_out else 1],
                           dims=[1, c, h, w],
                           quant=xmv1.Quant(0, 0, fls[o.out]),
                           hdr_a=156 if dpu else 160, hdr_b=37)
            lid += 1
            if o.kind == 'conv':
                ci, hi, wi = g.shapes[o.ins[0]]
                fin, fw = fls[o.ins[0]], flw[o.name]
                facc = fin + fw
                wq = np.clip(np.round(o.w * 2.0 ** fw), -127, 127).astype(
                    np.int8)
                mean_in = getattr(stats, 'mean', {}).get(o.ins[0])
                if mean_in is not None and o.ins[0] == g.input:
                    mean_in = mean_in * 255.0  # the chip's input is pixels
                if mean_in is not None:
                    mean_in = mean_in[PERM[order]] if o.ins[0] == g.input \
                        else mean_in
                b = o.b - bias_correction(o.w, wq, fw, mean_in)
                bq = np.clip(np.round(b * 2.0 ** facc), -32768,
                             32767).astype(np.int16)
                sp = desc.LayerSpec(
                    kind='conv', in_w=wi, in_h=hi, cin=ci, cout=c, kw=o.k,
                    kh=o.k, sw=o.s, sh=o.s, pw=o.pad, ph=o.pad,
                    groups=o.groups, fl_in=fin, fl_w=fw, fl_out=fls[o.out],
                    in_off=offs.get(o.ins[0], 0),
                    out_off=offs[o.out] if not is_out else desc.MODEL_OUT,
                    bias=bq)
                op = OP_CONV
                if o.act == 'relu':
                    sp.relu = True
                    op = OP_CONV_RELU
                elif o.act in ('leaky', 'sigmoid'):
                    sp.sigmoid = True
                    op = OP_TABLE
                    if o.act == 'leaky':
                        tab = leaky_table(o.alpha)
                        sp.table = tab
                        sp.lut_b = facc - fls[o.out]
                        sp.lut_s = LEAKY_M
                    else:
                        tab = desc.sigmoid_table()
                    sp.load_lut = loaded != tab
                    loaded = tab
                    L.lut = 1
                L.op = op
                L.ins = [src_ref(o.ins[0])]
                L.l86 = [len(specs), c]
                L.weights = _pack(wq, o.groups)
                specs.append((L, sp))
            elif o.kind == 'add':
                a, b = o.ins
                if fls[a] < fls[b]:
                    a, b = b, a
                ci, hi, wi = g.shapes[a]
                sp = desc.LayerSpec(
                    kind='add', in_w=wi, in_h=hi, cin=ci, cout=ci,
                    fl_in=fls[a], fl_in1=fls[b], fl_out=fls[o.out],
                    in_off=offs.get(a, 0), in1_off=offs.get(b, 0),
                    out_off=offs[o.out] if not is_out else desc.MODEL_OUT)
                L.op = OP_ADD
                L.ins = [src_ref(a), src_ref(b)]
                L.weights = b''
                specs.append((L, sp))
            elif o.kind == 'upsample':
                L.op = OP_UPSAMPLE
                L.prm = [o.factor]
                L.ins = [src_ref(o.ins[0]) + (0,)]
                L.n2, L.f180 = 1, 1
                specs.append((L, None))
            elif o.kind == 'maxpool':
                L.op = OP_MAXPOOL
                L.prm = [o.k, o.s, o.pad]
                L.ins = [src_ref(o.ins[0]) + (0,)]
                L.n2, L.f180 = 1, 1
                specs.append((L, None))
            if is_out:
                L.out_index = out_index[o.out]
        # chain the register images
        for k, (L, sp) in enumerate(specs):
            if sp is None:
                continue
            nxt = specs[k + 1][1] if k + 1 < len(specs) else None
            sp.next_len = desc.length(nxt) if nxt else 0
            sp.next_bias = 0 if nxt is None or nxt.kind == 'add' else \
                2 * nxt.cout
            L.desc = desc.encode(sp)
        layers_by_seg[si] = [L for L, _ in specs]
    segments = [xmv1.Segment(False, [0], layers_by_seg[0])]
    for (dpu, _), ls in zip(segs, layers_by_seg[1:]):
        segments.append(xmv1.Segment(dpu, [L.tens3[0] for L in ls], ls))
    ci, hi, wi = g.in_shape
    tin = xmv1.Tensor('input_0', [1, ci, hi, wi], xmv1.Quant(0, 0, -1), 0)
    outs = []
    for t in g.outputs:
        si, k = node_of[t]
        L = layers_by_seg[si][k]
        c, h, w = g.shapes[t]
        outs.append((L.op, xmv1.Tensor(t, [1, c, h, w],
                                       xmv1.Quant(0, 0, fls[t]),
                                       L.tens3[0])))
    import probe
    hdr = probe.header(name=name, scale=1.0, mean=0.0)
    return xmv1.Model(pool=max(pool, ALIGN), hdr=hdr, inputs=[(0, tin)],
                      outputs=outs, segments=segments), fls, flw


def _input_layer(g, fls, off):
    c, h, w = g.in_shape
    return xmv1.Layer(name='input_0', dpu=False, op=OP_INPUT, x=1, ins=[],
                      n2=1, f180=1, out_off=off, tens3=[0, 0, 1],
                      dims=[1, c, h, w], quant=xmv1.Quant(0, 0, -1),
                      hdr_a=160, hdr_b=37)


def _pack(wq, groups):
    import sim
    return sim.pack_weights(wq, groups)


def load_images(paths, h, w):
    from PIL import Image
    out = []
    for p in paths:
        im = Image.open(p).convert('RGB').resize((w, h), Image.BILINEAR)
        a = np.asarray(im, dtype=np.float32) / 255.0
        out.append(a.transpose(2, 0, 1)[None].copy())
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('onnx')
    ap.add_argument('calib')
    ap.add_argument('out')
    ap.add_argument('--input-order', default='bgr')
    ap.add_argument('--fl', action='append', default=[],
                    help='NAME=FL: a tensor\'s fixed point, outright')
    a = ap.parse_args()
    g = ir.load(a.onnx)
    c, h, w = g.in_shape
    imgs = load_images(sorted(glob.glob(os.path.join(a.calib, '*'))), h, w)
    stats = ir.calibrate(a.onnx, g, imgs)
    # the input as the chip has it: u8 pixels, not pixels / 255
    stats[g.input] = (255.0, 255.0)
    fixed = {k: int(v) for k, v in (f.split('=') for f in a.fl)}
    m, fls, flw = compile_graph(
        g, stats, a.input_order, fixed,
        name=os.path.splitext(os.path.basename(a.onnx))[0])
    data = xmv1.write(m)
    open(a.out, 'wb').write(data)
    nd = sum(1 for L in m.layers() if L.dpu)
    print('%s: %d bytes, %d segments, %d accelerator layers, work area %d '
          'KB' % (a.out, len(data), len(m.segments), nd, m.pool // 1024))


if __name__ == '__main__':
    main()
