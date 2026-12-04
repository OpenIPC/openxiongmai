# SPDX-License-Identifier: MIT
"""An ONNX network as the compiler sees it: a list of operations in
topological order over named tensors, and FP32 statistics of every tensor
from calibration pictures.

Operations:
  conv     Conv, with the LeakyRelu / Relu / Sigmoid that alone reads it
           fused (act: None, 'leaky', 'relu', 'sigmoid'; alpha)
  add      Add of two tensors
  concat   Concat along channels
  maxpool  MaxPool (k, s, pad)
  upsample Resize, nearest, by an integer factor
  slice    Slice of rows or of columns, with a step (prm: axis, start, step)
  pad      Pad with zeros around (prm: top, left, bottom, right)
  avgpool  AveragePool without padding (prm: kh, kw, sh, sw)
Anything else is refused. All but conv and add run on the CPU.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Op:
    kind: str
    name: str
    ins: list
    out: str
    w: object = None  # conv: OIHW float32
    b: object = None  # conv: float32
    k: int = 1
    s: int = 1
    pad: int = 0
    groups: int = 1
    act: object = None
    alpha: float = 0.0
    pre: str = ''  # conv: the pre-activation tensor's name (calibration)
    factor: int = 2  # upsample
    prm: list = field(default_factory=list)  # slice, pad, avgpool


@dataclass
class Graph:
    input: str
    in_shape: tuple  # C, H, W
    outputs: list
    ops: list
    shapes: dict = field(default_factory=dict)  # tensor -> (C, H, W)

    def producer(self, t):
        for o in self.ops:
            if o.out == t:
                return o
        return None

    def consumers(self, t):
        return [o for o in self.ops if t in o.ins]


def _s(v):
    return v.decode() if isinstance(v, bytes) else v


def check_auto_pad(n, attr):
    if _s(attr(n, 'auto_pad', 'NOTSET')) not in ('NOTSET', 'VALID'):
        raise ValueError('%s: auto_pad: give the pads' % n.name)


def nearest_is_repeat(ctm, mode, f):
    """Whether ONNX's nearest Resize by integer factor f, with this
    coordinate transformation and rounding, picks source pixel x // f for
    output pixel x -- what the runtime's upsample does."""
    import math
    rnd = {'floor': math.floor, 'ceil': math.ceil,
           'round_prefer_floor': lambda v: math.ceil(v - 0.5),
           'round_prefer_ceil': lambda v: math.floor(v + 0.5)}.get(mode)
    tr = {'asymmetric': lambda x: x / f,
          'half_pixel': lambda x: (x + 0.5) / f - 0.5,
          'pytorch_half_pixel': lambda x: (x + 0.5) / f - 0.5,
          'tf_half_pixel_for_nn': lambda x: (x + 0.5) / f}.get(ctm)
    if rnd is None or tr is None:
        return False
    n = 8  # source pixels
    return all(min(max(rnd(tr(x)), 0), n - 1) == x // f
               for x in range(n * f))


def load(path):
    import onnx
    from onnx import numpy_helper, shape_inference

    m = shape_inference.infer_shapes(onnx.load(path))
    g = m.graph
    init = {i.name: numpy_helper.to_array(i) for i in g.initializer}
    consts = {}
    for n in g.node:
        if n.op_type == 'Constant':
            consts[n.output[0]] = numpy_helper.to_array(n.attribute[0].t)
    shapes = {}
    for vi in list(g.value_info) + list(g.input) + list(g.output):
        d = [x.dim_value for x in vi.type.tensor_type.shape.dim]
        if len(d) == 4:
            shapes[vi.name] = tuple(d[1:])

    def attr(n, name, default=None):
        for a in n.attribute:
            if a.name == name:
                return onnx.helper.get_attribute_value(a)
        return default

    users = {}
    for n in g.node:
        for i in n.input:
            users.setdefault(i, []).append(n)
    ops, fused = [], set()
    for n in g.node:
        if n.op_type == 'Constant' or id(n) in fused:
            continue
        t = n.op_type
        if t == 'Conv':
            w = init[n.input[1]].astype(np.float32)
            b = init[n.input[2]].astype(np.float32) if len(n.input) > 2 \
                else np.zeros(w.shape[0], np.float32)
            k = attr(n, 'kernel_shape')
            st = attr(n, 'strides', [1, 1])
            pads = attr(n, 'pads', [0, 0, 0, 0])
            # the accelerator's kernels and strides are square: anything
            # else was seen to hang it or leave it computing wrong
            if k[0] != k[1] or st[0] != st[1] or len(set(pads)) != 1 or \
                    attr(n, 'dilations', [1, 1]) != [1, 1]:
                raise ValueError('%s: only square kernels, equal strides '
                                 'and pads' % n.name)
            check_auto_pad(n, attr)
            groups = attr(n, 'group', 1)
            if groups > 1 and not (groups == w.shape[0] and w.shape[1] == 1):
                raise ValueError('%s: of grouped convolutions only '
                                 'depthwise ones (a channel in, one out)'
                                 % n.name)
            op = Op('conv', n.name or n.output[0], [n.input[0]], n.output[0],
                    w=w, b=b,
                    k=k[0], s=st[0], pad=pads[0],
                    groups=groups, pre=n.output[0])
            u = users.get(n.output[0], [])
            if len(u) == 1 and u[0].op_type in ('LeakyRelu', 'Relu',
                                                'Sigmoid'):
                a = u[0]
                op.act = {'LeakyRelu': 'leaky', 'Relu': 'relu',
                          'Sigmoid': 'sigmoid'}[a.op_type]
                op.alpha = attr(a, 'alpha', 0.01) if op.act == 'leaky' \
                    else 0.0
                op.out = a.output[0]
                fused.add(id(a))
            ops.append(op)
        elif t == 'Add':
            ops.append(Op('add', n.name, list(n.input), n.output[0]))
        elif t == 'Concat':
            if attr(n, 'axis') != 1:
                raise ValueError('%s: Concat only along channels' % n.name)
            ops.append(Op('concat', n.name, list(n.input), n.output[0]))
        elif t == 'MaxPool':
            k = attr(n, 'kernel_shape')
            st = attr(n, 'strides', [1, 1])
            pads = attr(n, 'pads', [0, 0, 0, 0])
            if k[0] != k[1] or st[0] != st[1] or len(set(pads)) != 1 or \
                    attr(n, 'dilations', [1, 1]) != [1, 1] or \
                    attr(n, 'ceil_mode', 0):
                raise ValueError('%s: only square pooling, equal strides '
                                 'and pads, floor' % n.name)
            check_auto_pad(n, attr)
            ops.append(Op('maxpool', n.name, [n.input[0]], n.output[0],
                          k=k[0], s=st[0], pad=pads[0]))
        elif t == 'Resize':
            sc = None
            for i in n.input[1:]:
                v = consts.get(i, init.get(i))
                if v is not None and v.size == 4:
                    sc = v
            if attr(n, 'mode', b'nearest') not in (b'nearest', 'nearest') or \
                    sc is None or sc[2] != sc[3] or sc[2] != int(sc[2]) or \
                    sc[0] != 1 or sc[1] != 1 or not nearest_is_repeat(
                        _s(attr(n, 'coordinate_transformation_mode',
                                b'half_pixel')),
                        _s(attr(n, 'nearest_mode', b'round_prefer_floor')),
                        int(sc[2])):
                raise ValueError('%s: only nearest, integer factors, each '
                                 'pixel repeated' % n.name)
            ops.append(Op('upsample', n.name, [n.input[0]], n.output[0],
                          factor=int(sc[2])))
        elif t == 'Slice':
            def const(i):
                if i >= len(n.input) or not n.input[i]:
                    return None
                v = consts.get(n.input[i], init.get(n.input[i]))
                if v is None:
                    raise ValueError('%s: Slice bounds must be constants'
                                     % n.name)
                return [int(x) for x in v.ravel()]
            shp = shapes[n.input[0]]
            starts, ends = const(1), const(2)
            axes = const(3) or list(range(len(starts)))
            steps = const(4) or [1] * len(starts)
            cut = []
            for a, st, en, sp in zip(axes, starts, ends, steps):
                a = a + 4 if a < 0 else a
                size = 1 if a == 0 else shp[a - 1]
                st = max(0, st + size if st < 0 else min(st, size))
                en = max(0, en + size if en < 0 else min(en, size))
                if sp < 1:
                    raise ValueError('%s: Slice steps forward only' % n.name)
                if (st, en, sp) != (0, size, 1):
                    cut.append((a, st, sp))
            if len(cut) != 1 or cut[0][0] not in (2, 3):
                raise ValueError('%s: Slice of rows or of columns only'
                                 % n.name)
            ops.append(Op('slice', n.name or n.output[0], [n.input[0]],
                          n.output[0], prm=list(cut[0])))
        elif t == 'Pad':
            if _s(attr(n, 'mode', b'constant')) != 'constant':
                raise ValueError('%s: Pad with zeros only' % n.name)
            pads = consts.get(n.input[1], init.get(n.input[1]))
            cv = consts.get(n.input[2], init.get(n.input[2])) \
                if len(n.input) > 2 and n.input[2] else None
            if pads is None or (cv is not None and float(cv) != 0):
                raise ValueError('%s: Pad with zeros only' % n.name)
            p8 = [int(x) for x in pads.ravel()]
            if len(p8) != 8 or any(p8[i] for i in (0, 1, 4, 5)) or \
                    min(p8) < 0:
                raise ValueError('%s: Pad rows and columns only' % n.name)
            ops.append(Op('pad', n.name or n.output[0], [n.input[0]],
                          n.output[0], prm=[p8[2], p8[3], p8[6], p8[7]]))
        elif t == 'AveragePool':
            k = attr(n, 'kernel_shape')
            st = attr(n, 'strides', [1, 1])
            if any(attr(n, 'pads', [0, 0, 0, 0])) or \
                    attr(n, 'ceil_mode', 0) or len(k) != 2:
                raise ValueError('%s: AveragePool without padding only'
                                 % n.name)
            check_auto_pad(n, attr)
            ops.append(Op('avgpool', n.name or n.output[0], [n.input[0]],
                          n.output[0], prm=[k[0], k[1], st[0], st[1]]))
        else:
            raise ValueError('%s: %s is not supported' % (n.name, t))
    inp = g.input[0]
    return Graph(inp.name, shapes[inp.name], [o.name for o in g.output], ops,
                 shapes)


class Stats(dict):
    """{tensor: (absmax, p99.99)}, plus, for choosing fixed points, the
    squared error each candidate fixed point would give (err[t][fl]) and
    each tensor's per-channel mean (mean[t])."""

    def __init__(self):
        super().__init__()
        self.err = {}
        self.mean = {}


def calibrate(path, graph, images, candidates=4):
    """Every tensor's FP32 values over `images`, walked twice: a sized
    iterable of 1x3xHxW float32 pictures (compile.Pictures reads them one
    at a time)."""
    import onnx
    import onnxruntime as ort

    m = onnx.load(path)
    names = {graph.input}
    for o in graph.ops:
        names.add(o.out)
        if o.pre:
            names.add(o.pre)
    have = {o.name for o in m.graph.output}
    for n in sorted(names - have - {graph.input}):
        m.graph.output.append(onnx.helper.make_tensor_value_info(
            n, onnx.TensorProto.FLOAT, None))
    sess = ort.InferenceSession(m.SerializeToString(),
                                providers=['CPUExecutionProvider'])
    outs = [o.name for o in sess.get_outputs()]
    st = Stats()

    def run(x):
        vals = dict(zip(outs, sess.run(None, {graph.input: x})))
        vals[graph.input] = x
        return vals

    # two passes, so memory does not grow with the pictures: the ranges
    # and means, then each candidate fixed point's error, which the range
    # decides the candidates of
    for x in images:
        vals = run(x)
        for n in names:
            v = np.abs(vals[n]).ravel()
            mx = float(v.max())
            p = float(np.percentile(v, 99.99))
            a = st.get(n)
            st[n] = (max(mx, a[0]), max(p, a[1])) if a else (mx, p)
            c = vals[n][0].reshape(vals[n].shape[1], -1).mean(1)
            st.mean[n] = st.mean.get(n, 0) + c / len(images)
    # each fixed point from the largest range down: the squared error of
    # rounding to it and clipping to int8
    tops = {n: int(np.floor(np.log2(127.0 / max(st[n][0], 1e-12))))
            for n in names}
    st.err = {n: {tops[n] + k: 0.0 for k in range(candidates)}
              for n in names}
    for x in images:
        vals = run(x)
        for n in names:
            v = vals[n].ravel()
            for fl in st.err[n]:
                q = np.clip(np.round(v * 2.0 ** fl), -128, 127) * 2.0 ** -fl
                st.err[n][fl] += float(((q - v) ** 2).sum())
    return st


def run_fp32(path, x):
    import onnxruntime as ort
    sess = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
    return sess.run(None, {sess.get_inputs()[0].name: x})
