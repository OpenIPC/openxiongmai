# SPDX-License-Identifier: MIT
"""A bit-exact model of the V200 series' CNN accelerator: what one layer
computes from its register image, weights and input.

Tensors are int8 numpy arrays (C, H, W) with no row padding here; the
runtime's buffers pad rows to align16(W) (see pad_rows / unpad_rows).

The arithmetic, as measured on the XM530V200 (tools/xmdpu/probe.py), is
kept in one place, conv_out(), so a new measurement changes one function.
"""
import math
import struct

import numpy as np


def u16(d, o):
    return struct.unpack_from('<H', d, o)[0]


def s8(d, o):
    return struct.unpack_from('b', d, o)[0]


def pitch(w):
    return (w + 15) & ~15


def pad_rows(x):
    c, h, w = x.shape
    out = np.zeros((c, h, pitch(w)), dtype=x.dtype)
    out[:, :, :w] = x
    return out


def unpad_rows(x, w):
    return x[:, :, :w]


# ---- weights ----

def pairs(n):
    """Output channels in pairs (an odd count is padded to even)."""
    return (n + 1) // 2


# a model's layers unpacked once, for running it on many pictures
_UNPACKED = {}


def unpack_weights(blob, cin, cout, kh, kw, groups=1):
    """The register image's weight order to OIHW int8 (cout, cin/g, kh, kw).

    3x3 (kw > 1): [oc/16][ic][oc-pair][kh][oc in pair][kw]
    1x1:          [oc/16][ic/3][oc-pair][oc in pair][ic%3]
    A short last group of 16 holds its output channels rounded up to even;
    1x1 input channels are rounded up to a multiple of 3.
    """
    b = np.frombuffer(blob, dtype=np.int8)
    cig = cin // groups
    w = np.zeros((cout, cig, kh, kw), dtype=np.int8)
    at = 0
    if groups > 1:
        # depthwise: each group laid out as a 1-in 1-out layer of its own,
        # the output padded to a pair (and a 1x1's input to a slot of 3)
        if cig != 1 or cout != groups:
            raise NotImplementedError('grouped, not depthwise')
        for g in range(groups):
            if kh == 1 and kw == 1:
                w[g, 0, 0, 0] = b[at]
                at += 6
            else:
                for y in range(kh):
                    w[g, 0, y] = b[at:at + kw]
                    at += 2 * kw
        return w
    for g0 in range(0, cout, 16):
        n = min(16, cout - g0)
        npair = pairs(n)
        if kh == 1 and kw == 1:
            for ic0 in range(0, cin, 3):
                for p in range(npair):
                    for j in range(2):
                        oc = g0 + 2 * p + j
                        for k in range(3):
                            ic = ic0 + k
                            if oc < cout and ic < cin:
                                w[oc, ic, 0, 0] = b[at]
                            at += 1
        else:
            for ic in range(cin):
                for p in range(npair):
                    for y in range(kh):
                        for j in range(2):
                            oc = g0 + 2 * p + j
                            for x in range(kw):
                                if oc < cout:
                                    w[oc, ic, y, x] = b[at]
                                at += 1
    if at != len(b):
        raise ValueError('weights: %d bytes, layout wants %d' % (len(b), at))
    return w


def pack_weights(w, groups=1):
    """OIHW int8 to the register image's order (inverse of unpack_weights)."""
    cout, cig, kh, kw = w.shape
    out = bytearray()
    if groups > 1:
        if cig != 1 or cout != groups:
            raise NotImplementedError('grouped, not depthwise')
        for g in range(groups):
            if kh == 1 and kw == 1:
                out += bytes([int(w[g, 0, 0, 0]) & 0xff, 0, 0, 0, 0, 0])
            else:
                for y in range(kh):
                    out += bytes(int(v) & 0xff for v in w[g, 0, y])
                    out += bytes(kw)
        return bytes(out)
    cin = cig
    for g0 in range(0, cout, 16):
        n = min(16, cout - g0)
        npair = pairs(n)
        if kh == 1 and kw == 1:
            for ic0 in range(0, cin, 3):
                for p in range(npair):
                    for j in range(2):
                        oc = g0 + 2 * p + j
                        for k in range(3):
                            ic = ic0 + k
                            out.append(int(w[oc, ic, 0, 0]) & 0xff
                                       if oc < cout and ic < cin else 0)
        else:
            for ic in range(cin):
                for p in range(npair):
                    for y in range(kh):
                        for j in range(2):
                            oc = g0 + 2 * p + j
                            for x in range(kw):
                                out.append(int(w[oc, ic, y, x]) & 0xff
                                           if oc < cout else 0)
    return bytes(out)


def bias_of(desc, cout):
    return np.frombuffer(desc[176:176 + 2 * cout], dtype='<i2').astype(
        np.int64)


# ---- arithmetic ----

OVERFLOW = []  # (layer, count): accumulators past int16, which the
# chip saturates (on partial sums) and this model does not; a compiled
# network should have none


def conv_acc(x, w, stride=(1, 1), pad=(0, 0), groups=1):
    """int64 accumulators (cout, ho, wo) of an int8 conv, zero padding
    (im2col and a float64 product: exact, every value is a small integer)."""
    c, h, wd = x.shape
    cout, cig, kh, kw = w.shape
    sh, sw = stride
    ph, pw = pad
    xp = np.zeros((c, h + 2 * ph, wd + 2 * pw), dtype=np.float64)
    xp[:, ph:ph + h, pw:pw + wd] = x
    ho = (h + 2 * ph - kh) // sh + 1
    wo = (wd + 2 * pw - kw) // sw + 1
    opg = cout // groups
    acc = np.zeros((cout, ho * wo), dtype=np.float64)
    for g in range(groups):
        xs = xp[g * cig:(g + 1) * cig]
        cols = np.empty((cig, kh, kw, ho, wo), dtype=np.float64)
        for y in range(kh):
            for z in range(kw):
                cols[:, y, z] = xs[:, y:y + sh * ho:sh, z:z + sw * wo:sw]
        wg = w[g * opg:(g + 1) * opg].reshape(opg, -1).astype(np.float64)
        acc[g * opg:(g + 1) * opg] = wg @ cols.reshape(cig * kh * kw, -1)
    return acc.reshape(cout, ho, wo).astype(np.int64)


def conv_out(acc, bias, s, relu):
    """The accumulators to int8, as the chip does (measured): the int16
    bias, stored at the accumulator's fixed point (fl_in + fl_w), added as
    it is; a rounding right shift by s (half up); ReLU; saturation."""
    v = acc + bias[:, None, None]
    if s > 0:
        v = (v + (1 << (s - 1))) >> s
    if relu:
        v = np.maximum(v, 0)
    return np.clip(v, -128, 127).astype(np.int8)


def maxpool(x, k, st, ceil=True):
    c, h, w = x.shape
    ho = -(-(h - k) // st) + 1 if ceil else (h - k) // st + 1
    wo = -(-(w - k) // st) + 1 if ceil else (w - k) // st + 1
    out = np.full((c, ho, wo), -128, dtype=np.int16)
    for y in range(k):
        for z in range(k):
            ys = np.arange(ho) * st + y
            zs = np.arange(wo) * st + z
            ok_y, ok_z = ys < h, zs < w
            blk = np.full((c, ho, wo), -128, dtype=np.int16)
            sub = x[:, ys[ok_y]][:, :, zs[ok_z]]
            blk[:, :ok_y.sum(), :ok_z.sum()] = sub
            out = np.maximum(out, blk)
    return out.astype(np.int8)


# ---- a layer from its register image ----

def fields(desc):
    k = desc[46]
    return dict(flags=desc[0], cin=u16(desc, 5), cout=u16(desc, 7),
                pad=(desc[9] & 15, desc[9] >> 4), groups=desc[10],
                kh=k >> 4, kw=k & 15,
                stride=(desc[66] >> 4, desc[66] & 15),
                pool_k=(desc[67] >> 4, desc[67] & 15),
                pool_s=(desc[68] >> 4, desc[68] & 15),
                s=desc[74] & 0x1f, b=s8(desc, 106),
                in_w=u16(desc, 113), in_h=u16(desc, 115),
                in_c=u16(desc, 117))


def sigmoid_out(acc, b, s, table):
    """A table layer (the sigmoid, or any 4096-entry int16 table, e.g. a
    LeakyReLU): the accumulator shifted by b, rounding half up, plus 2048
    indexes the table (clamped), whose values are shifted by s, rounding
    half up, to the output (measured: both shifts round)."""
    t = np.frombuffer(table, dtype='<i2').astype(np.int64)
    if b > 0:
        v = (acc + (1 << (b - 1))) >> b
    else:
        v = acc << (-b)
    idx = np.clip(v + 2048, 0, 4095)
    q = t[idx]
    q = (q + (1 << (s - 1))) >> s if s > 0 else q
    return np.clip(q, -128, 127).astype(np.int8)


def add_out(x0, x1, desc):
    """An element-wise add: the second input brought to the first's fixed
    point (+175 high nibble, a left shift), the sum shifted (+74). The
    ReLU flag is not applied to an add (measured): the sum stays signed."""
    f = fields(desc)
    d1 = desc[175] >> 4
    acc = x0.astype(np.int64) + (x1.astype(np.int64) << d1)
    s = f['s']
    v = (acc + (1 << (s - 1))) >> s if s > 0 else acc
    return np.clip(v, -128, 127).astype(np.int8)


def run_layer(desc, weights, x, x2=None, table=None):
    """What a layer writes, from its register image, given input x (and an
    add's second input x2; a sigmoid layer without its own table, the one
    loaded before it)."""
    f = fields(desc)
    flags = f['flags']
    if flags & 0x80:
        return add_out(x, x2, desc)
    groups = max(f['groups'], 1)
    cin = f['cin'] * groups
    cout = f['cout'] * groups
    key = (bytes(weights), cin, cout, f['kh'], f['kw'], groups)
    w = _UNPACKED.get(key)
    if w is None:
        w = _UNPACKED[key] = unpack_weights(weights, cin, cout, f['kh'],
                                            f['kw'], groups)
    acc = conv_acc(x.astype(np.int64), w, f['stride'], f['pad'], groups)
    bias = bias_of(desc, cout)
    n = int((np.abs(acc + bias[:, None, None]) > 32767).sum())
    if n:
        OVERFLOW.append((desc[:16].hex(), n))
    if flags & 0x0c:  # the sigmoid table
        nb = (2 * cout + 15) // 16 * 16
        if len(desc) >= 176 + nb + 8192:
            table = desc[176 + nb:176 + nb + 8192]
        return sigmoid_out(acc + bias[:, None, None], f['b'], f['s'], table)
    y = conv_out(acc, bias, f['s'], relu=bool(flags & 0x02))
    if flags & 0x10:
        y = maxpool(y, f['pool_k'][0], f['pool_s'][0])
    return y


# ---- a whole network, as the runtime (libxmv200 nn.c) runs it ----

def _tensor(pool, off, c, h, w):
    p = pitch(w)
    return pool[off:off + c * h * p].reshape(c, h, p)[:, :, :w]


def run_model(m, planes, trace=None):
    """An XMV1 model (xmv1.Model) on u8 input planes (C, H, W): the
    outputs, int8 (C, H, W) each, in the model's output order, exactly as
    the runtime and the chip compute them."""
    import struct as _s
    scale, *mean = _s.unpack_from('<ffff', m.hdr, 0x100)
    pool = np.zeros(m.pool, dtype=np.int8)
    outbufs = {}
    segs = m.segments
    layers = {}

    def node(seg, k):
        return segs[seg].layers[k]

    def where(L):
        """The buffer and offset a layer writes."""
        if not L.tens3[2]:
            return outbufs.setdefault(L.tens3[0], np.zeros(
                L.dims[1] * L.dims[2] * pitch(L.dims[3]), dtype=np.int8)), 0
        return pool, L.out_off

    def write(L, y):
        if trace is not None:
            trace[L.name] = y.copy()
        buf, off = where(L)
        c, h, w = y.shape
        p = pitch(w)
        t = buf[off:off + c * h * p].reshape(c, h, p)
        t[:, :, :w] = y

    def read(L, c=None, h=None, w=None):
        buf, off = where(L)
        c = L.dims[1] if c is None else c
        h = L.dims[2] if h is None else h
        w = L.dims[3] if w is None else w
        return _tensor(buf, off, c, h, w).copy()

    table = None
    for si, s in enumerate(segs):
        for k, L in enumerate(s.layers):
            if not L.dpu and L.op == 0:  # the input
                fl = L.quant.fl
                e = math.frexp(scale)[1] - 1
                shift = e - fl
                c, h, w = L.dims[1:]
                x = planes.astype(np.int64) - np.array(
                    [int(mean[min(i, 2)]) for i in range(c)])[:, None, None]
                if shift > 0:
                    x = (x + (1 << (shift - 1))) >> shift
                elif shift < 0:
                    x = x << (-shift)
                write(L, np.clip(x, -128, 127).astype(np.int8))
            elif L.dpu:
                d = L.desc
                f = fields(d)
                src = node(*L.ins[0])
                x = read(src, f['in_c'], f['in_h'], f['in_w'])
                x2 = None
                if d[0] & 0x80:
                    x2 = read(node(*L.ins[1]), f['in_c'], f['in_h'],
                              f['in_w'])
                if d[0] & 0x0c:
                    nb = (2 * L.dims[1] + 15) // 16 * 16
                    if len(d) >= 176 + nb + 8192:
                        table = d[176 + nb:176 + nb + 8192]
                y = run_layer(d, L.weights, x, x2=x2, table=table)
                write(L, y)
            elif L.op == 200:  # upsample, nearest
                fct = L.prm[0]
                x = read(node(*L.ins[0][:2]))
                write(L, x.repeat(fct, axis=1).repeat(fct, axis=2))
            elif L.op == 201:  # max pool, padding never wins
                kk, st, pd = L.prm[:3]
                x = read(node(*L.ins[0][:2])).astype(np.int16)
                c, h, w = x.shape
                xp = np.full((c, h + 2 * pd, w + 2 * pd), -129, np.int16)
                xp[:, pd:pd + h, pd:pd + w] = x
                ho, wo = L.dims[2], L.dims[3]
                y = np.full((c, ho, wo), -129, np.int16)
                for i in range(kk):
                    for j in range(kk):
                        y = np.maximum(y, xp[:, i:i + st * ho:st,
                                             j:j + st * wo:st])
                write(L, y.astype(np.int8))
            elif L.op == 202:  # every step-th row or column from start
                ax, at, st = L.prm[:3]
                x = read(node(*L.ins[0][:2]))
                n = L.dims[ax]
                y = x[:, at:at + st * n:st] if ax == 2 else \
                    x[:, :, at:at + st * n:st]
                write(L, np.ascontiguousarray(y))
            elif L.op == 203:  # zeros around
                t, lft = L.prm[:2]
                x = read(node(*L.ins[0][:2]))
                c, h, w = x.shape
                y = np.zeros((c, L.dims[2], L.dims[3]), np.int8)
                y[:, t:t + h, lft:lft + w] = x
                write(L, y)
            elif L.op == 204:  # mean of each window, rounded half up
                kh, kw, sh, sw = L.prm[:4]
                x = read(node(*L.ins[0][:2])).astype(np.int64)
                ho, wo = L.dims[2], L.dims[3]
                acc = np.zeros((x.shape[0], ho, wo), np.int64)
                for i in range(kh):
                    for j in range(kw):
                        acc += x[:, i:i + sh * ho:sh, j:j + sw * wo:sw]
                n = kh * kw
                write(L, ((2 * acc + n) // (2 * n)).astype(np.int8))
            else:
                raise NotImplementedError('CPU op %d' % L.op)
    res = []
    for _, t in m.outputs:
        for L in m.layers():
            if L.tens3[0] == t.tail and not L.tens3[2]:
                res.append(read(L))
    return res
