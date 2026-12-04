# SPDX-License-Identifier: MIT
"""A bit-exact model of the V200 series' CNN accelerator: what one layer
computes from its register image, weights and input.

Tensors are int8 numpy arrays (C, H, W) with no row padding here; the
runtime's buffers pad rows to align16(W) (see pad_rows / unpad_rows).

The arithmetic, as measured on the XM530V200 (tools/xmdpu/probe.py), is
kept in one place, conv_out(), so a new measurement changes one function.
"""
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
        # a grouped layer: each group a 1-in 1-out conv (pairs, 1x1 rows of 3)
        for g in range(groups):
            if kh == 1 and kw == 1:
                # one oc pair, one slot of 3 input channels
                w[g, 0, 0, 0] = b[at]
                at += 6
            else:
                raise NotImplementedError('grouped kxk')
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
        for g in range(groups):
            out += bytes([w[g, 0, 0, 0] & 0xff, 0, 0, 0, 0, 0])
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

def conv_acc(x, w, stride=(1, 1), pad=(0, 0), groups=1):
    """int64 accumulators (cout, ho, wo) of an int8 conv, zero padding."""
    c, h, wd = x.shape
    cout, cig, kh, kw = w.shape
    sh, sw = stride
    ph, pw = pad
    xp = np.zeros((c, h + 2 * ph, wd + 2 * pw), dtype=np.int64)
    xp[:, ph:ph + h, pw:pw + wd] = x
    ho = (h + 2 * ph - kh) // sh + 1
    wo = (wd + 2 * pw - kw) // sw + 1
    acc = np.zeros((cout, ho, wo), dtype=np.int64)
    w64 = w.astype(np.int64)
    opg = cout // groups
    for o in range(cout):
        g = o // opg
        for i in range(cig):
            ic = g * cig + i
            for y in range(kh):
                for z in range(kw):
                    acc[o] += w64[o, i, y, z] * xp[ic, y:y + sh * ho:sh,
                                                   z:z + sw * wo:sw]
    return acc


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
    point (+175 high nibble, a left shift), the sum shifted (+74)."""
    f = fields(desc)
    d1 = desc[175] >> 4
    acc = x0.astype(np.int64) + (x1.astype(np.int64) << d1)
    s = f['s']
    v = (acc + (1 << (s - 1))) >> s if s > 0 else acc
    if f['flags'] & 0x02:
        v = np.maximum(v, 0)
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
    w = unpack_weights(weights, cin, cout, f['kh'], f['kw'], groups)
    acc = conv_acc(x.astype(np.int64), w, f['stride'], f['pad'], groups)
    bias = bias_of(desc, cout)
    if flags & 0x0c:  # the sigmoid table
        nb = (2 * cout + 15) // 16 * 16
        if len(desc) >= 176 + nb + 8192:
            table = desc[176 + nb:176 + nb + 8192]
        return sigmoid_out(acc + bias[:, None, None], f['b'], f['s'], table)
    y = conv_out(acc, bias, f['s'], relu=bool(flags & 0x02))
    if flags & 0x10:
        y = maxpool(y, f['pool_k'][0], f['pool_s'][0])
    return y
