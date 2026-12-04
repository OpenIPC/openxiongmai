# SPDX-License-Identifier: MIT
"""The register image of one accelerator layer: 176 bytes, then the int16
biases (padded to 16 bytes) and, for a layer that loads it, the sigmoid
table (4096 int16).

encode(LayerSpec) writes one. The geometry fields follow the arithmetic of
the vendor's own re-encoder (Sofia 0x3FF978: tiles of 16x8 outputs, the
input-SRAM split); the rest were read off the vendor's compiled files and
measured on the XM530V200 (see sim.py). encode() reproduces every register
image of the vendor's person detector, apart from the addresses the runtime
writes (input +16, weights +40, output +75, an add's +120/+136/+152).

Field map (offset: meaning):
  0 flags: 0x01 MAC, 0x02 ReLU, 0x0c sigmoid table, 0x10 pool, 0x80 add
  1,3 input W, H plus padding;  5,7 Cin, Cout per group;  9 pad h | w<<4
  10 groups;  12,13 input tile W, H;  14,15 input step per tile W, H
  16 input address;  20 input plane;  24 input pitch;  26 pitch * step H
  32 pitch * (step H - pad h);  36,38 tiles across, down
  40 weights address;  44 weight bytes per input slot (16 outputs)
  46 kernel w | h<<4;  47 3 when 4 tiles across or fewer, | 4 sigmoid
  48 as 44 for the last, short, group of outputs;  50 4
  51..62 input-SRAM split (see _sram);  63 1 when Cin per group > 3
  64 strips of 4 tiles;  66 stride w | h<<4;  67 pool kernel;  68 pool step
  70 6.0 at the accumulator's fixed point (3 << (b + 9));  74 0x20 | shift (fl_acc - fl_out; a sigmoid layer 15 - fl_out)
  75 output address;  79 0x10;  80 output pitch;  82 output pitch * tile H
  86 output plane;  90..97 tile sizes (conv, last conv, pooled, last pooled)
  98 the next register image's length / 16 (11 after the last)
  101 the next layer's bias bytes / 16;  105 3 (0 for an add)
  106 b = accumulator fixed point - 8 (the sigmoid table's index shift)
  108..110 0x10 0xf4 0x7f;  113,115,117 input W, H, C;  119 512 / pitch
  120.. three tensor blocks (in0, in1, out): address, pitch, plane, pitch*k
  171 an add: fl_out - max(fl_in), 5 bits;  172,173 1, 10
  175 fl of the input (<< 4; -fl in the low nibble when negative); an add:
      (fl_in0 - fl_in1) << 4
The accumulator's fixed point is fl_in + fl_w; the biases are stored at it.
"""
import math
import struct
from dataclasses import dataclass

import numpy as np

DESC = 176
LUT_LEN = 8192
ADDR_IN = 0x11111111
ADDR_W = 0x22222222
NO_IN1 = 0x33333333
MODEL_OUT = 0x22222222


@dataclass
class LayerSpec:
    kind: str  # 'conv', 'pool' (conv then pool), 'add'
    in_w: int
    in_h: int
    cin: int
    cout: int
    kw: int = 1
    kh: int = 1
    sw: int = 1
    sh: int = 1
    pw: int = 0
    ph: int = 0
    pool_k: int = 1
    pool_s: int = 1
    groups: int = 1
    relu: bool = False
    sigmoid: bool = False
    load_lut: bool = True  # a table layer: carry the table (else reuse)
    table: object = None  # 4096 int16 (bytes); None: the sigmoid
    lut_b: object = None  # the table's index shift; None: fl_acc - 8
    lut_s: object = None  # the table's output shift; None: 15 - fl_out
    fl_in: int = 0
    fl_in1: int = 0  # an add's second input
    fl_w: int = 0
    fl_out: int = 0
    in_off: int = 0  # pool offsets, informational (the runtime patches)
    in1_off: int = NO_IN1
    out_off: int = MODEL_OUT
    next_len: int = DESC  # the next register image's length (0: last)
    next_bias: int = 0  # the next layer's bias bytes
    bias: object = None  # int16 array, cout


def ceil_div(a, b):
    return -(-a // b)


def pitch(w):
    return (w + 15) & ~15


def out_size(s):
    """The layer's output W, H (pooling rounds up, as the chip does)."""
    if s.kind == 'add':
        return s.in_w, s.in_h
    ow = (s.in_w + 2 * s.pw - s.kw) // s.sw + 1
    oh = (s.in_h + 2 * s.ph - s.kh) // s.sh + 1
    if s.kind == 'pool':
        ow = ceil_div(ow - s.pool_k, s.pool_s) + 1
        oh = ceil_div(oh - s.pool_k, s.pool_s) + 1
    return ow, oh


def sigmoid_table():
    x = (np.arange(4096, dtype=np.float32) - 2048) / np.float32(256)
    return np.floor(np.float32(32768) / (np.float32(1) + np.exp(-x))) \
        .astype('<i2').tobytes()


def bias_len(cout):
    return ceil_div(2 * cout, 16) * 16


def length(s):
    """The register image's length: 176, the biases, the table."""
    if s.kind == 'add':
        return DESC
    n = DESC + bias_len(s.cout)
    if s.sigmoid and s.load_lut:
        n += LUT_LEN
    return n


def encode(s):
    d = bytearray(DESC)

    def put(o, fmt, v):
        struct.pack_into('<' + fmt, d, o, v)

    if s.kind == 'add':
        cin_g = cout_g = s.cin
        kw = kh = sw = sh = 1
        pw = ph = 0
        pkw = pkh = ps = 1
        groups = 1
    else:
        groups = s.groups
        cin_g, cout_g = s.cin // groups, s.cout // groups
        kw, kh, sw, sh, pw, ph = s.kw, s.kh, s.sw, s.sh, s.pw, s.ph
        if s.kind == 'pool':
            pkw = pkh = s.pool_k
            ps = s.pool_s
        else:
            pkw = pkh = ps = 1
    in_pitch = pitch(s.in_w)
    plane = in_pitch * s.in_h
    out_w, out_h = out_size(s)
    # tiles of 16 x 8 outputs (fewer, pooled)
    twp = (16 - max(pkw, ps)) // ps + 1
    thp = (8 - max(pkh, ps)) // ps + 1
    wt, ht = ceil_div(out_w, twp), ceil_div(out_h, thp)
    last_wp, last_hp = out_w % twp or twp, out_h % thp or thp
    if wt == 1:
        twp = last_wp = out_w
    if ht == 1:
        thp = last_hp = out_h
    twc = ps * twp if pkw < ps else (twp - 1) * ps + pkw
    thc = ps * thp if pkh < ps else (thp - 1) * ps + pkh
    twi = twc * sw if kw < sw else (twc - 1) * sw + kw
    thi = thc * sh if kh < sh else (thc - 1) * sh + kh
    step_w, step_h = twp * ps * sw, thp * ps * sh
    last_wc = (s.in_w + 2 * pw - step_w * (wt - 1) - max(kw, sw)) // sw + 1
    last_hc = (s.in_h + 2 * ph - step_h * (ht - 1) - max(kh, sh)) // sh + 1

    if s.kind == 'add' and s.relu:
        raise ValueError('add: the accelerator does not apply ReLU to an add')
    flags = 0x80 if s.kind == 'add' else 0x01
    if s.relu:
        flags |= 0x02
    if s.sigmoid:
        flags |= 0x0e
    if s.kind == 'pool':
        flags |= 0x10
    d[0] = flags
    put(1, 'H', s.in_w + 2 * pw)
    put(3, 'H', s.in_h + 2 * ph)
    put(5, 'H', cin_g)
    put(7, 'H', cout_g)
    d[9] = (ph & 15) | (pw & 15) << 4
    if not 1 <= groups <= 255:
        raise ValueError('groups %d: one byte holds them' % groups)
    d[10] = groups
    d[12], d[13], d[14], d[15] = twi, thi, step_w, step_h
    put(16, 'I', ADDR_IN)
    put(20, 'I', plane)
    put(24, 'H', in_pitch)
    put(26, 'I', in_pitch * step_h)
    put(32, 'I', in_pitch * (step_h - ph))
    put(36, 'H', wt)
    put(38, 'H', ht)
    put(40, 'I', ADDR_W)
    put(44, 'H', 16 * kh * 3)
    d[46] = (kw & 15) | (kh & 15) << 4
    d[47] = (7 if wt <= 4 else 4) if s.sigmoid else (3 if wt <= 4 else 0)
    short = cout_g % 16
    d[48] = ((short + 1) & ~1) * kh * 3 if short else 0
    d[50] = 4
    _sram(d, wt, ht, cout_g, cin_g, kw, s.in_w, s.in_h, step_w, twi, thi)
    d[63] = 1 if cin_g > 3 else 0
    put(64, 'H', ceil_div(wt, 4))
    d[66] = (sw & 15) | (sh & 15) << 4
    d[67] = (pkw & 15) | (pkh & 15) << 4
    d[68] = (ps & 15) | (ps & 15) << 4
    if s.kind == 'add':
        fl_acc = max(s.fl_in, s.fl_in1)
    else:
        fl_acc = s.fl_in + s.fl_w
    b = fl_acc - 8
    # a table layer: the accumulator shifted by b indexes the table (the
    # sigmoid's at fl 8), whose values are shifted to the output's fixed
    # point (the sigmoid's are Q15)
    shift = fl_acc - s.fl_out
    if s.sigmoid:
        b = fl_acc - 8 if s.lut_b is None else s.lut_b
        shift = 15 - s.fl_out if s.lut_s is None else s.lut_s
    if not 0 <= shift <= 31:
        raise ValueError('output shift %d out of range' % shift)
    put(70, 'H', (3 << (b + 9)) & 0xffff if b + 9 >= 0 else 0)
    d[74] = 0x20 | shift
    put(75, 'I', s.out_off if s.kind != 'add' else 0)
    d[79] = 0x10
    opitch = pitch(out_w)
    put(80, 'H', opitch)
    put(82, 'I', thp * opitch)
    put(86, 'I', opitch * out_h)
    d[90:98] = bytes([twc, thc, last_wc, last_hc, twp, thp, last_wp, last_hp])
    put(98, 'H', (s.next_len // 16) if s.next_len else 11)
    d[101] = ceil_div(s.next_bias, 16)
    d[105] = 0 if s.kind == 'add' else 3
    put(106, 'b', b)
    d[108], d[109], d[110] = 0x10, 0xf4, 0x7f
    put(113, 'H', s.in_w)
    put(115, 'H', s.in_h)
    put(117, 'H', s.cin)
    k = 1 if s.in_w > 512 else 512 // in_pitch
    d[119] = k
    for base, addr in ((120, s.in_off), (136, s.in1_off), (152, s.out_off)):
        put(base, 'I', addr)
        put(base + 4, 'I', in_pitch)
        put(base + 8, 'I', plane)
        put(base + 12, 'I', in_pitch * k)
    if s.kind == 'add':
        # the second input is shifted left to the first's fixed point,
        # by a 4-bit count
        if not 0 <= s.fl_in - s.fl_in1 <= 15:
            raise ValueError('add: fixed points %d and %d, the second must '
                             'be the first less 0..15' % (s.fl_in, s.fl_in1))
        d[171] = (s.fl_out - fl_acc) & 0x1f
        d[175] = ((s.fl_in - s.fl_in1) & 15) << 4
    else:
        d[175] = (s.fl_in << 4) if s.fl_in >= 0 else (-s.fl_in & 15)
    d[172], d[173] = 0x01, 0x0a
    out = bytes(d)
    if s.kind != 'add':
        bias = np.zeros(s.cout, dtype='<i2') if s.bias is None else \
            np.asarray(s.bias, dtype='<i2')
        out += bias.tobytes() + bytes(bias_len(s.cout) - 2 * s.cout)
        if s.sigmoid and s.load_lut:
            out += sigmoid_table() if s.table is None else bytes(s.table)
    return out


def _sram(d, wt, ht, cout_g, cin_g, kw, in_w, in_h, step_w, twi, thi):
    """+51..+62: how many 16-byte lines of the input SRAM a tile's input
    takes (the vendor's arithmetic; 2047 lines in all)."""
    def put(o, fmt, v):
        struct.pack_into('<' + fmt, d, o, v)

    if wt <= 4 and ht == 1:
        put(51, 'I', 0)
        put(55, 'I', 0x7ff)
        put(59, 'H', 0x7ff)
        put(61, 'H', 0x7ff)
    elif cout_g <= 15:
        put(51, 'I', 0)
        put(55, 'I', 0)
        put(59, 'H', 0)
        put(61, 'H', 0x7ff)
    else:
        if kw > 3:
            raise ValueError('kernels wider than 3: the split is unknown')
        sb = in_w if wt <= 4 else 3 * step_w + max(twi, step_w)
        sl = in_h if ht <= 1 else thi
        slots = math.ceil(cin_g * kw / 3)
        k3 = 3 // kw
        rem = cin_g % k3 or k3
        area = sl * sb
        per = math.ceil(area * 3 / kw / 16)
        tot = math.ceil(rem * area / 16) + per * (slots - 1)
        lines = per * math.floor(2047 / per) if tot > 2047 else tot
        put(51, 'I', 0)
        put(55, 'I', lines)
        put(59, 'H', 0x7ff if lines > 0x7fe else lines + 1)
        put(61, 'H', 0x7ff)


# addresses the runtime writes, left out of comparisons with vendor files
PATCHED = set(range(16, 20)) | set(range(40, 44)) | set(range(75, 79)) | \
    set(range(120, 124)) | set(range(136, 140)) | set(range(152, 156))
