# SPDX-License-Identifier: MIT
"""XMV1 (.dpu) files: the V200 series' compiled networks.

The layout is the one libraries/libxmv200/nn.c parses (see its parse());
this reads a file into plain objects, keeping every layer's register image
and weights as bytes, and writes one back (write()), so a file read and
written again is the same bytes.

Little-endian, no alignment. A file is:
  header (0x110 bytes): "XMV1", work-area size, ..., counts, version,
    name, input scale (f32) and three means (f32)
  the input tensor and the output tensors
  the segment table: per segment kind (1 accelerator, 0 CPU), its layers'
    ids and four (accelerator) or two (CPU) words each
  the layer records, in segment order
  every accelerator layer's register image, then every one's weights
"""
import struct
from dataclasses import dataclass, field


@dataclass
class Quant:
    dtype: int = 0  # 0 int8, 1 int16 (constants)
    qtype: int = 0  # 0: fixed point fl
    fl: int = 0


@dataclass
class Tensor:
    name: str
    dims: list
    quant: Quant
    tail: int = 0  # an output's layer id; the input's 0


@dataclass
class Const:
    words: list  # {u32, len, u32, u32}
    dims: list
    quant: Quant
    data: bytes


@dataclass
class Layer:
    name: str
    dpu: bool
    op: int
    x: int
    ins: list  # accelerator: (seg, node); CPU: (seg, node, tensor)
    # accelerator
    out_index: int = 0
    f84: int = 0
    l86: object = None  # None when absent (0x7fff), else list of u32
    l87: object = None
    lut: int = 0
    # CPU
    b179: int = 0
    n2: int = 1
    outs2: list = field(default_factory=list)
    f180: int = 1
    prm: list = field(default_factory=list)
    consts: dict = field(default_factory=dict)  # 'bias', 'weights', 'f183'
    # both
    out_off: int = 0
    tens3: list = field(default_factory=list)  # id, tensor, internal
    dims: list = field(default_factory=list)
    quant: Quant = field(default_factory=Quant)
    # accelerator: from the segment table, and the blobs
    hdr_a: int = 0
    hdr_b: int = 0
    desc: bytes = b''
    weights: bytes = b''


@dataclass
class Segment:
    dpu: bool
    ids: list
    layers: list  # Layer


@dataclass
class Model:
    pool: int
    hdr: bytes  # 0x00..0x110 verbatim (written back with pool patched)
    inputs: list  # (id, Tensor)
    outputs: list  # (id, Tensor)
    segments: list

    def layers(self):
        for s in self.segments:
            yield from s.layers


ABSENT = 0x7FFF

OP_PARAMS = {}
for _ops, _n in (((1, 2, 3), 8), ((7, 8, 9, 10, 11, 12, 35, 36, 101), 13),
                 ((17, 102, 105), 10), ((18, 19, 24, 25, 30), 1),
                 ((21, 22), 4), ((29, 107, 108, 109), 2),
                 # ours (libxmv200 nn.c): upsample (factor), max pool (k, s,
                 # pad), slice (axis, start, step), pad (top, left), average
                 # pool (kh, kw, sh, sw)
                 ((200,), 1), ((201, 202), 3), ((203,), 2), ((204,), 4)):
    for _o in _ops:
        OP_PARAMS[_o] = _n


class _Name(str):
    """A name as read: its text, and the 128 bytes it came in (the vendor's
    tools leave old bytes after the NUL; written back as they were)."""

    def __new__(cls, text, raw=None):
        o = super().__new__(cls, text)
        o.raw = raw
        return o


class _R:
    def __init__(self, b, at=0):
        self.b, self.at = b, at

    def u32(self):
        v = struct.unpack_from('<I', self.b, self.at)[0]
        self.at += 4
        return v

    def u8(self):
        v = self.b[self.at]
        self.at += 1
        return v

    def f32(self):
        v = struct.unpack_from('<f', self.b, self.at)[0]
        self.at += 4
        return v

    def bytes(self, n):
        v = self.b[self.at:self.at + n]
        if len(v) != n:
            raise ValueError('truncated')
        self.at += n
        return bytes(v)

    def name(self):
        raw = self.bytes(128)
        return _Name(raw.split(b'\0')[0].decode(), raw)

    def quant(self):
        dt, qt = self.u32(), self.u32()
        if qt != 0:
            raise ValueError('only fixed-point tensors are known')
        return Quant(dt, qt, struct.unpack('b', bytes([self.u8()]))[0])

    def dims(self):
        n = self.u32()
        return [self.u32() for _ in range(n)]


def read(data):
    r = _R(data)
    if data[:4] != b'XMV1':
        raise ValueError('not XMV1')
    pool = struct.unpack_from('<I', data, 4)[0]
    n_in, n_out = struct.unpack_from('<II', data, 0x20)
    r.at = 0x110
    inputs, outputs = [], []
    for _ in range(n_in):
        i, skip = r.u32(), r.u32()
        if skip == 0:
            t = Tensor(r.name(), r.dims(), r.quant())
            t.tail = r.u32()
            inputs.append((i, t))
    for _ in range(n_out):
        i, present = r.u32(), r.u32()
        if present == 1:
            t = Tensor(r.name(), r.dims(), r.quant())
            t.tail = r.u32()
            outputs.append((i, t))
    segs = []
    for _ in range(r.u32()):
        dpu = r.u32() == 1
        n = r.u32()
        ids = [r.u32() for _ in range(n)]
        hdr = [[r.u32() for _ in range(4 if dpu else 2)] for _ in range(n)]
        segs.append((dpu, ids, hdr))
    segments = []
    for dpu, ids, hdr in segs:
        layers = []
        for k in range(len(ids)):
            L = Layer(r.name(), dpu, r.u32(), r.u32(), [])
            n_in = r.u32()
            if dpu:
                L.ins = [(r.u32(), r.u32()) for _ in range(n_in)]
                L.out_index, L.f84 = r.u32(), r.u32()
                l86, l87 = r.u32(), r.u32()
                L.lut = r.u8()
                L.out_off = r.u32()
                L.tens3 = [r.u32() for _ in range(3)]
                L.dims, L.quant = r.dims(), r.quant()
                L.l86 = None if l86 == ABSENT else [l86]
                L.l87 = None if l87 == ABSENT else [l87]
                if L.l86 is not None:
                    L.l86 += [r.u32() for _ in range(r.u32())]
                if L.l87 is not None:
                    L.l87 += [r.u32() for _ in range(r.u32())]
                L.hdr_a, L.hdr_b = hdr[k][0], hdr[k][1]
                L._wlen, L._dlen = hdr[k][2], hdr[k][3]
            else:
                L.ins = [(r.u32(), r.u32(), r.u32()) for _ in range(n_in)]
                L.b179, L.n2 = r.u32(), r.u32()
                L.outs2 = [r.u32() for _ in range(L.n2)] if L.n2 > 1 else []
                L.f180 = r.u32()
                f181, f182, f183 = r.u32(), r.u32(), r.u32()
                np_ = 0 if L.op == 0 else OP_PARAMS[L.op]
                L.prm = [r.u32() for _ in range(np_)]
                L.out_off = r.u32()
                L.tens3 = [r.u32() for _ in range(3)]
                L.dims, L.quant = r.dims(), r.quant()
                L._flags = (f181, f182, f183)
                for key, flag in (('bias', f182), ('weights', f181),
                                  ('f183', f183)):
                    if flag != ABSENT:
                        w = [r.u32() for _ in range(4)]
                        d = r.dims()
                        q = r.quant()
                        L.consts[key] = Const(w, d, q, r.bytes(w[1]))
                L.hdr_a, L.hdr_b = hdr[k][0], hdr[k][1]
            layers.append(L)
        segments.append(Segment(dpu, ids, layers))
    m = Model(pool, bytes(data[:0x110]), inputs, outputs, segments)
    for L in m.layers():
        if L.dpu:
            L.desc = r.bytes(L._dlen)
    for L in m.layers():
        if L.dpu:
            L.weights = r.bytes(L._wlen)
    if r.at != len(data):
        raise ValueError('%d bytes left over' % (len(data) - r.at))
    return m


class _W:
    def __init__(self):
        self.b = bytearray()

    def u32(self, v):
        self.b += struct.pack('<I', v)

    def u8(self, v):
        self.b.append(v & 0xff)

    def name(self, s):
        raw = getattr(s, 'raw', None)
        if raw is not None and raw.split(b'\0')[0].decode() == s:
            self.b += raw
            return
        e = s.encode()[:127]
        self.b += e + b'\0' * (128 - len(e))

    def dims(self, d):
        self.u32(len(d))
        for v in d:
            self.u32(v)

    def quant(self, q):
        self.u32(q.dtype)
        self.u32(q.qtype)
        self.b += struct.pack('b', q.fl)


def write(m):
    w = _W()
    hdr = bytearray(m.hdr)
    struct.pack_into('<I', hdr, 4, m.pool)
    struct.pack_into('<II', hdr, 0x20, len(m.inputs), len(m.outputs))
    w.b += hdr
    for i, t in m.inputs:
        w.u32(i)
        w.u32(0)
        w.name(t.name)
        w.dims(t.dims)
        w.quant(t.quant)
        w.u32(t.tail)
    for i, t in m.outputs:
        w.u32(i)
        w.u32(1)
        w.name(t.name)
        w.dims(t.dims)
        w.quant(t.quant)
        w.u32(t.tail)
    w.u32(len(m.segments))
    for s in m.segments:
        w.u32(1 if s.dpu else 0)
        w.u32(len(s.layers))
        for i in s.ids:
            w.u32(i)
        for L in s.layers:
            w.u32(L.hdr_a)
            w.u32(L.hdr_b)
            if s.dpu:
                w.u32(len(L.weights))
                w.u32(len(L.desc))
    for L in m.layers():
        w.name(L.name)
        w.u32(L.op)
        w.u32(L.x)
        w.u32(len(L.ins))
        if L.dpu:
            for a in L.ins:
                w.u32(a[0])
                w.u32(a[1])
            w.u32(L.out_index)
            w.u32(L.f84)
            w.u32(ABSENT if L.l86 is None else L.l86[0])
            w.u32(ABSENT if L.l87 is None else L.l87[0])
            w.u8(L.lut)
            w.u32(L.out_off)
            for v in L.tens3:
                w.u32(v)
            w.dims(L.dims)
            w.quant(L.quant)
            for lst in (L.l86, L.l87):
                if lst is not None:
                    w.u32(len(lst) - 1)
                    for v in lst[1:]:
                        w.u32(v)
        else:
            for a in L.ins:
                for v in a:
                    w.u32(v)
            w.u32(L.b179)
            w.u32(L.n2)
            for v in L.outs2:
                w.u32(v)
            w.u32(L.f180)
            flags = getattr(L, '_flags', None)
            if flags is None:
                flags = tuple(ABSENT if k not in L.consts else 0
                              for k in ('weights', 'bias', 'f183'))
            for v in flags:
                w.u32(v)
            for v in L.prm:
                w.u32(v)
            w.u32(L.out_off)
            for v in L.tens3:
                w.u32(v)
            w.dims(L.dims)
            w.quant(L.quant)
            for key in ('bias', 'weights', 'f183'):
                c = L.consts.get(key)
                if c is not None:
                    for v in c.words[:1]:
                        w.u32(v)
                    w.u32(len(c.data))
                    for v in c.words[2:]:
                        w.u32(v)
                    w.dims(c.dims)
                    w.quant(c.quant)
                    w.b += c.data
    for L in m.layers():
        if L.dpu:
            w.b += L.desc
    for L in m.layers():
        if L.dpu:
            w.b += L.weights
    return bytes(w.b)


if __name__ == '__main__':
    import sys
    data = open(sys.argv[1], 'rb').read()
    m = read(data)
    print('pool %#x, %d segments' % (m.pool, len(m.segments)))
    for si, s in enumerate(m.segments):
        for k, L in enumerate(s.layers):
            print('s%d n%d %-34s %s op%-3d in%s out@%#x %s fl%d desc %d wts %d'
                  % (si, k, L.name, 'DPU' if L.dpu else 'CPU', L.op, L.ins,
                     L.out_off, L.dims, L.quant.fl, len(L.desc),
                     len(L.weights)))
    print('round trip:', 'same' if write(m) == data else 'DIFFERENT')
