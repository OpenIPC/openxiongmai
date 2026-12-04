# SPDX-License-Identifier: MIT
"""The accelerator in the loop: wrap layers into XMV1 files the runtime runs
(tools/xmv200-nn), run them on a camera, read their outputs back.

A probe model is one accelerator segment of one or more layers behind the
input layer. Its input is scale 1, fl 0, mean 128, so the u8 file a run is
given reaches the first layer as the int8 values pix - 128, any of them.

    m = single(desc, weights, cin, h, w, cout, ho, wo, fl_out=0)
    open('x.dpu', 'wb').write(xmv1.write(m))

run() puts models and inputs in an NFS directory the camera has mounted,
runs each there over ssh, and returns their outputs (int8, rows of
align16(W)).
"""
import os
import shutil
import struct
import subprocess

import numpy as np

import xmv1

HEADER_LEN = 0x110


def pitch(w):
    return (w + 15) & ~15


def header(name='probe', scale=1.0, mean=128.0):
    h = bytearray(HEADER_LEN)
    h[0:4] = b'XMV1'
    struct.pack_into('<I', h, 8, 8)
    h[0x0c:0x0f] = bytes([1, 6, 14])
    h[0x40:0x43] = b'1.0'
    e = name.encode()[:127]
    h[0x80:0x80 + len(e)] = e
    struct.pack_into('<ffff', h, 0x100, scale, mean, mean, mean)
    return bytes(h)


def input_layer(c, h, w):
    return xmv1.Layer(name='input_0', dpu=False, op=0, x=1, ins=[], b179=0,
                      n2=1, f180=1, prm=[], out_off=0, tens3=[0, 0, 1],
                      dims=[1, c, h, w], quant=xmv1.Quant(0, 0, 0),
                      hdr_a=160, hdr_b=37)


def chain(layers, cin, h, w, name='probe'):
    """An input of cin x h x w, then `layers`: dicts with desc, weights,
    cout, ho, wo, fl, bias (bool), lut (0/1), add (bool: its second input
    is the layer before the last). Every layer's output is a model output
    (none is overwritten), at most 8."""
    inp = input_layer(cin, h, w)
    off = cin * h * pitch(w)
    dl, outs = [], []
    for i, p in enumerate(layers):
        prev = (0, 0) if i == 0 else (1, i - 1)
        ins = [prev]
        if p.get('add'):
            ins = [(1, i - 2) if i >= 2 else (0, 0), prev]
        lid = i + 1
        L = xmv1.Layer(name='l%d' % lid, dpu=True, op=p.get('op', 8), x=1,
                       ins=ins, out_index=i, f84=0,
                       l86=[p['cout']] if p.get('bias', True) else None,
                       l87=None, lut=p.get('lut', 0), out_off=0,
                       tens3=[lid, 100 + lid, 0],
                       dims=[1, p['cout'], p['ho'], p['wo']],
                       quant=xmv1.Quant(0, 0, p.get('fl', 0)),
                       hdr_a=156, hdr_b=37, desc=p['desc'],
                       weights=p['weights'])
        dl.append(L)
        outs.append((i, xmv1.Tensor('out%d' % lid, [1, p['cout'], p['ho'],
                                                     p['wo']],
                                    xmv1.Quant(0, 0, p.get('fl', 0)), lid)))
    segs = [xmv1.Segment(False, [0], [inp]),
            xmv1.Segment(True, [L.tens3[0] for L in dl], dl)]
    tin = xmv1.Tensor('input_0', [1, cin, h, w], xmv1.Quant(0, 0, 0), 0)
    return xmv1.Model(pool=max(off, 4096), hdr=header(name),
                      inputs=[(0, tin)], outputs=outs, segments=segs)


def single(desc, weights, cin, h, w, cout, ho, wo, fl=0, bias=True, lut=0,
           op=8):
    return chain([dict(desc=desc, weights=weights, cout=cout, ho=ho, wo=wo,
                       fl=fl, bias=bias, lut=lut, op=op)], cin, h, w)


class Camera:
    """A camera with NFS mounted at `mount` on the board and `local` here,
    and tools/xmv200-nn in it."""

    def __init__(self, host='root@openipc-xm530v200.dlab.torturelabs.com',
                 local='/build/shared/nfs/ai-20261204-xmnn',
                 mount='/tmp/nfs', sub='probe'):
        self.host, self.local, self.mount, self.sub = host, local, mount, sub
        os.makedirs(os.path.join(local, sub), exist_ok=True)

    def ssh(self, cmd, timeout=600):
        return subprocess.run(['ssh', '-o', 'BatchMode=yes', self.host, cmd],
                              capture_output=True, text=True,
                              timeout=timeout)

    def mount_nfs(self):
        r = self.ssh('mkdir -p %s; mount | grep -q " %s " || mount -t nfs '
                     '-o nolock,tcp,vers=3,port=2049,mountport=2049,'
                     'mountproto=tcp 10.216.32.2:%s %s; ls %s >/dev/null'
                     % (self.mount, self.mount, self.local, self.mount,
                        self.mount))
        if r.returncode:
            raise RuntimeError(r.stderr)

    def run(self, jobs, canary=None):
        """jobs: list of (name, model, input u8 array (c, h, w)). Returns
        {name: [output arrays (c, h, pitch) int8]} or {name: error}.

        canary: (model, input, outputs hash), paths relative to the NFS
        directory: run after every job, and res['_canary'][name] is True
        while it still gives its known outputs. A layer the accelerator
        cannot run can leave it computing wrong from then on (seen: every
        later model's outputs changed run to run until a reboot), so a
        probe after one that broke the canary measures nothing."""
        d = os.path.realpath(os.path.join(self.local, self.sub))
        # only ever the probe's own directory under the NFS export
        if not d.startswith(os.path.realpath(self.local) + os.sep):
            raise ValueError('refusing to clear ' + d)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        names = []
        for name, m, x in jobs:
            open(os.path.join(d, name + '.dpu'), 'wb').write(xmv1.write(m))
            np.ascontiguousarray(x, dtype=np.uint8).tofile(
                os.path.join(d, name + '.in'))
            os.makedirs(os.path.join(d, name), exist_ok=True)
            names.append(name)
        check = ''
        if canary:
            check = '../xmv200-nn -n 1 ../%s ../%s | grep -o "outputs ' \
                    '[0-9a-f]*" > $n.canary 2>&1; ' % canary[:2]
        script = 'cd %s/%s && for n in %s; do ../xmv200-nn -n 1 -d $n ' \
                 '$n.dpu $n.in > $n.log 2>&1 || echo FAIL $n; %sdone; ' \
                 'dmesg | tail -3' % (self.mount, self.sub, ' '.join(names),
                                      check)
        r = self.ssh(script, timeout=60 + 30 * len(names))
        res = {}
        for name, m, x in jobs:
            outs = []
            for _, t in m.outputs:
                # as tools/xmv200-nn names the file: [A-Za-z0-9_-], else _
                fn = ''.join(ch if ch.isalnum() or ch in '_-' else '_'
                             for ch in t.name)
                p = os.path.join(d, name, fn + '.bin')
                if not os.path.exists(p):
                    outs = open(os.path.join(d, name + '.log')).read() \
                        if os.path.exists(os.path.join(d, name + '.log')) \
                        else 'no output'
                    break
                c, h, w = t.dims[1], t.dims[2], t.dims[3]
                outs.append(np.fromfile(p, dtype=np.int8).reshape(
                    c, h, pitch(w)))
            res[name] = outs
        res['_dmesg'] = r.stdout + r.stderr
        if canary:
            res['_canary'] = {}
            for name in names:
                p = os.path.join(d, name + '.canary')
                got = open(p).read().split() if os.path.exists(p) else []
                res['_canary'][name] = got == ['outputs', canary[2]]
        return res
