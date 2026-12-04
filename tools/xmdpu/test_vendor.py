# SPDX-License-Identifier: MIT
"""desc.encode() against a vendor-compiled file: every register image
rebuilt from its layer's parameters must equal the file's, byte for byte,
apart from the addresses the runtime writes.

    python3 test_vendor.py pd_s_d1_xmdpu1_0.dpu
"""
import struct
import sys

import numpy as np

import desc
import xmv1

KIND = {26: 'add', 100: 'add', 35: 'pool', 36: 'pool'}


def specs(m):
    segs = m.segments
    layers = []
    for si, s in enumerate(segs):
        if s.dpu:
            layers.extend(s.layers)

    def src(L, k):
        a = L.ins[k]
        return segs[a[0]].layers[a[1]]

    out = []
    for si, s in enumerate(segs):
        if not s.dpu:
            continue
        for k, L in enumerate(s.layers):
            d = L.desc
            nxt = s.layers[k + 1] if k + 1 < len(s.layers) else None
            kind = KIND.get(L.op, 'conv')
            x = src(L, 0)
            _, cin, ih, iw = x.dims
            cout = L.dims[1]
            groups = d[10]
            sp = desc.LayerSpec(
                kind=kind, in_w=iw, in_h=ih, cin=cin, cout=cout,
                kw=d[46] & 15, kh=d[46] >> 4, sw=d[66] & 15, sh=d[66] >> 4,
                pw=d[9] >> 4, ph=d[9] & 15, pool_k=d[67] & 15,
                pool_s=d[68] & 15, groups=groups, relu=bool(d[0] & 2),
                sigmoid=L.op == 101, fl_in=x.quant.fl, fl_out=L.quant.fl,
                in_off=x.out_off,
                out_off=L.out_off if L.tens3[2] else desc.MODEL_OUT,
                next_len=len(nxt.desc) if nxt else 0,
                next_bias=0 if nxt is None or KIND.get(nxt.op) == 'add'
                else 2 * nxt.dims[1])
            if kind == 'add':
                x1 = src(L, 1)
                sp.fl_in1 = x1.quant.fl
                sp.in1_off = x1.out_off
            else:
                if L.op == 101:  # b = fl_acc - 8
                    sp.fl_w = struct.unpack_from('b', d, 106)[0] + 8 - \
                        x.quant.fl
                else:
                    sp.fl_w = (d[74] & 0x1f) - x.quant.fl + L.quant.fl
                sp.bias = np.frombuffer(d[176:176 + 2 * cout], dtype='<i2')
                sp.load_lut = len(d) > desc.DESC + desc.bias_len(cout)
            out.append((L, sp))
    return out


def main(path):
    m = xmv1.read(open(path, 'rb').read())
    bad = 0
    for L, sp in specs(m):
        e = desc.encode(sp)
        d = L.desc
        diff = [o for o in range(max(len(d), len(e)))
                if o not in desc.PATCHED and
                (o >= len(d) or o >= len(e) or d[o] != e[o])]
        if len(d) != len(e):
            diff.append('len %d/%d' % (len(d), len(e)))
        if diff:
            bad += 1
            print('%-34s %s' % (L.name[:34], ' '.join(
                '+%s:%02x/%02x' % (o, d[o], e[o]) if isinstance(o, int) and
                o < min(len(d), len(e)) else str(o) for o in diff[:12])))
    n = len(specs(m))
    print('%d of %d register images reproduced' % (n - bad, n))
    return bad == 0


if __name__ == '__main__':
    sys.exit(0 if main(sys.argv[1]) else 1)
