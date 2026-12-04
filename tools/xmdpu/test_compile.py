# SPDX-License-Identifier: MIT
"""The compiler on a small network with every operation it takes: 3x3
stride-1 and stride-2 convolutions with LeakyReLU, depthwise ones at
both strides, 1x1 convolutions, an add, SPPF's max pooling, nearest
upsampling and concats, slices of rows and of columns, zero padding,
average pooling, and three plain output convolutions. Builds the ONNX in memory, compiles it with random
calibration pictures, and checks that

  - the file reads and writes back to the same bytes (xmv1.py),
  - the runtime would load it (host_check, libxmv200 nn.c), if built,
  - the simulated int8 outputs follow FP32 (cosine >= 0.98),
  - no accumulator leaves int16.

    python3 test_compile.py
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

import compile as C
import ir
import sim
import xmv1

H, W = 64, 96


def build(path, rng):
    import onnx
    from onnx import TensorProto, helper, numpy_helper

    nodes, inits = [], []
    shapes = {'images': (3, H, W)}

    def conv(x, cout, k, s, name, act=True, groups=1):
        cin = shapes[x][0]
        w = (rng.standard_normal((cout, cin // groups, k, k)) /
             np.sqrt(cin // groups * k * k)).astype(np.float32)
        b = (rng.standard_normal(cout) * 0.1).astype(np.float32)
        inits.append(numpy_helper.from_array(w, name + '.w'))
        inits.append(numpy_helper.from_array(b, name + '.b'))
        o = name + '.conv'
        nodes.append(helper.make_node('Conv', [x, name + '.w', name + '.b'],
                                      [o], kernel_shape=[k, k],
                                      strides=[s, s], group=groups,
                                      pads=[k // 2] * 4))
        h, w_ = shapes[x][1:]
        shapes[o] = (cout, (h + 2 * (k // 2) - k) // s + 1,
                     (w_ + 2 * (k // 2) - k) // s + 1)
        if not act:
            return o
        a = name + '.act'
        nodes.append(helper.make_node('LeakyRelu', [o], [a], alpha=0.1))
        shapes[a] = shapes[o]
        return a

    x0 = conv('images', 16, 3, 2, 'c0')                 # 32x48
    x1 = conv(x0, 32, 3, 2, 'c1')                       # 16x24
    x1 = conv(x1, 32, 3, 1, 'dw1', groups=32)           # depthwise
    dw2 = conv(x0, 16, 3, 2, 'dw2', groups=16)          # depthwise, stride 2
    nodes.append(helper.make_node('Concat', ['dw1.act', dw2], ['cat_dw'],
                                  axis=1))
    shapes['cat_dw'] = (48, 16, 24)
    x1 = conv('cat_dw', 32, 1, 1, 'c1b')
    a = conv(x1, 16, 1, 1, 'c2a')
    b = conv(x1, 16, 1, 1, 'c2b')
    m = conv(b, 16, 3, 1, 'm0')
    r = 'res'
    nodes.append(helper.make_node('Add', [b, m], [r]))
    shapes[r] = shapes[b]
    cat = 'cat0'
    nodes.append(helper.make_node('Concat', [a, b, r], [cat], axis=1))
    shapes[cat] = (48, 16, 24)
    y = conv(cat, 32, 1, 1, 'c3')
    p1, p2 = 'p1', 'p2'
    nodes.append(helper.make_node('MaxPool', [y], [p1], kernel_shape=[5, 5],
                                  strides=[1, 1], pads=[2, 2, 2, 2]))
    nodes.append(helper.make_node('MaxPool', [p1], [p2], kernel_shape=[5, 5],
                                  strides=[1, 1], pads=[2, 2, 2, 2]))
    shapes[p1] = shapes[p2] = shapes[y]
    sp = 'sppf'
    nodes.append(helper.make_node('Concat', [y, p1, p2], [sp], axis=1))
    shapes[sp] = (96, 16, 24)
    z = conv(sp, 32, 1, 1, 'c4')
    sc = 'scales'
    inits.append(numpy_helper.from_array(
        np.array([1, 1, 2, 2], np.float32), sc))
    inits.append(numpy_helper.from_array(np.zeros(0, np.float32), 'roi'))
    up = 'up'
    nodes.append(helper.make_node('Resize', [z, 'roi', sc], [up],
                                  mode='nearest'))
    shapes[up] = (32, 32, 48)
    c2 = 'cat1'
    nodes.append(helper.make_node('Concat', [up, x0], [c2], axis=1))
    shapes[c2] = (48, 32, 48)
    h1 = conv(c2, 32, 3, 1, 'h1')
    out0 = conv(h1, 64, 1, 1, 'o0', act=False)
    out1 = conv(z, 8, 1, 1, 'o1', act=False)
    # the CPU's slices, padding and averaging: even rows; the columns moved
    # one left; 2x2 means
    def const(name, v):
        inits.append(numpy_helper.from_array(np.array(v, np.int64), name))
        return name
    nodes.append(helper.make_node(
        'Slice', [x1, const('s0s', [0]), const('s0e', [16]),
                  const('s0a', [2]), const('s0p', [2])], ['rows']))
    shapes['rows'] = (32, 8, 24)
    nodes.append(helper.make_node(
        'Pad', ['rows', const('pads', [0, 0, 0, 1, 0, 0, 0, 1])], ['padded'],
        mode='constant'))
    shapes['padded'] = (32, 8, 26)
    nodes.append(helper.make_node(
        'Slice', ['padded', const('s1s', [2]), const('s1e', [26]),
                  const('s1a', [3])], ['moved']))
    shapes['moved'] = (32, 8, 24)
    nodes.append(helper.make_node('AveragePool', ['moved'], ['means'],
                                  kernel_shape=[2, 2], strides=[2, 2]))
    shapes['means'] = (32, 4, 12)
    out2 = conv('means', 8, 1, 1, 'o2', act=False)
    graph = helper.make_graph(
        nodes, 'test',
        [helper.make_tensor_value_info('images', TensorProto.FLOAT,
                                       [1, 3, H, W])],
        [helper.make_tensor_value_info(o, TensorProto.FLOAT,
                                       [1] + list(shapes[o]))
         for o in (out0, out1, out2)], inits)
    model = helper.make_model(graph, opset_imports=[
        helper.make_opsetid('', 11)])
    model.ir_version = 7  # what any onnxruntime takes
    onnx.save(model, path)


def main():
    rng = np.random.default_rng(1406)
    d = tempfile.mkdtemp()
    path = os.path.join(d, 'test.onnx')
    build(path, rng)
    g = ir.load(path)
    # smooth pictures, as calibration and test (a camera's are, not noise)
    def picture():
        base = rng.uniform(0, 1, (3, H // 8, W // 8))
        p = base.repeat(8, 1).repeat(8, 2)
        p += rng.uniform(-0.1, 0.1, (3, H, W))
        return np.clip(np.round(p * 255), 0, 255).astype(np.uint8)
    pics = [picture() for _ in range(12)]
    imgs = [(p.astype(np.float32) / 255)[None] for p in pics]
    stats = ir.calibrate(path, g, imgs[:8])
    stats[g.input] = (255.0, 255.0)
    m, _, _ = C.compile_graph(g, stats, 'rgb')
    data = xmv1.write(m)
    ok = xmv1.write(xmv1.read(data)) == data
    print('round trip:', 'same' if ok else 'DIFFERENT')
    dpu = os.path.join(d, 'test.dpu')
    open(dpu, 'wb').write(data)
    hc = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      'host_check')
    if os.path.exists(hc):
        r = subprocess.run([hc, dpu])
        ok &= r.returncode == 0
    else:
        print('host_check not built: the runtime parse is not checked')
    m = xmv1.read(data)
    worst = 1.0
    for p in pics[8:]:
        ref = [r[0] for r in ir.run_fp32(path,
                                         (p.astype(np.float32) / 255)[None])]
        q = sim.run_model(m, p)
        for r, qi, (_, t) in zip(ref, q, m.outputs):
            dq = qi.astype(np.float32) * 2.0 ** -t.quant.fl
            cos = float((r * dq).sum() / (np.linalg.norm(r) *
                                          np.linalg.norm(dq) + 1e-12))
            worst = min(worst, cos)
    print('worst cosine against FP32: %.4f' % worst)
    print('accumulator overflows:', len(sim.OVERFLOW))
    ok &= worst >= 0.98 and not sim.OVERFLOW
    print('PASS' if ok else 'FAIL')
    return ok


if __name__ == '__main__':
    sys.exit(0 if main() else 1)
