#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""derive_online.py OFFLINE NAME: an XM530V200 tuning with the BPU online, for
a sensor whose online capture does not match its driver, from its offline
tuning.

The vendor's isp daemon starts a sensor online (vi.ko, the 64 MB products)
and offline (vpss.ko) with the same program but for four things, the same in
every pair captured from the 85X40's and X3-WR-BL's firmware (SC035GS,
SC1336, SC1345, SC200AI, SC2331, SC2335, SC307C, SC307E, SC3235, SC3335,
SC3338, SC401AI, SC430AI, SC4336, SC500AI, SC5239AI):

- 0x4962 words 2-4 and 7-9: 0x10100, 0x101, 0 and no raw buffers (offline
  0x30201, 0x10302, 0x200, and its raw buffers);
- no 0x4913 {0, 10}, and the VICU's interrupt mask left alone (no
  XMV200_OP_VICU_IRQ around the window: the HDR tunings, online too, have
  none either);
- 0x4974 byte 14: 0 (offline 10);
- 0x495d words 2, 3 and 5: 2, 4, 1 (offline 3, 6, 2).

Everything else is the offline tuning's. Writes the C of xmv200_tuning_NAME
to stdout.
"""
import re
import sys


def fail(msg):
    sys.exit('derive_online: ' + msg)


def array(src, cmd):
    m = re.search(r'static const uint8_t (p\d+_%04x)\[(\d+)\] = \{(.*?)\};\n\n'
                  % cmd, src, re.S)
    if not m:
        fail('no 0x%04x block' % cmd)
    return m


def set_bytes(src, cmd, changes):
    m = array(src, cmd)
    data = [int(x, 16) for x in re.findall(r'0x[0-9a-f]+', m.group(3))]
    for off, (was, now) in changes.items():
        if data[off] != was:
            fail('0x%04x byte %d is 0x%x, not 0x%x' % (cmd, off, data[off], was))
        data[off] = now
    rows = ['    ' + ' '.join('0x%02x,' % b for b in data[i:i + 12])
            for i in range(0, len(data), 12)]
    body = '\n' + '\n'.join(rows) + '\n'
    return src[:m.start(3)] + body + src[m.end(3):]


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    path, name = sys.argv[1:]
    src = open(path).read()
    if '.chip = "xm530v200"' not in src:
        fail('%s is not an XM530V200 tuning' % path)

    comm = re.search(r'\.comm = \{([^}]*)\}', src)
    words = [int(x, 16) for x in re.findall(r'0x[0-9a-f]+', comm.group(1))]
    if words[2] & 0xff != 1:
        fail('%s does not run the BPU offline' % path)
    words[2], words[3], words[4] = 0x10100, 0x101, 0
    words[7] = words[8] = words[9] = 0
    src = (src[:comm.start(1)] + ', '.join('0x%x' % w for w in words) +
           src[comm.end(1):])

    # 0x4913 out of the blocks, and its step out of the program
    p4913 = array(src, 0x4913)
    sym = p4913.group(1)
    src = src[:p4913.start()] + src[p4913.end():]
    blocks = re.search(r'static const struct xmv200_isp_block blocks\[\] = \{\n'
                       r'(.*?)\n\};', src, re.S)
    entries = re.split(r'(?m)^(?=    \{0x)', blocks.group(1) + '\n')[1:]
    gone = [i for i, e in enumerate(entries) if sym + ',' in e]
    if len(gone) != 1:
        fail('0x4913 is %d blocks' % len(gone))
    k = gone[0]
    del entries[k]
    src = (src[:blocks.start(1)] + ''.join(entries).rstrip('\n') +
           src[blocks.end(1):])

    def step(m):
        n = int(m.group(2))
        if n == k:
            return ''
        return '%sXMV200_OP_BLOCK(%d),\n' % (m.group(1), n - 1 if n > k else n)
    prog = re.search(r'static const uint16_t program\[\] = \{\n(.*?\n)\};',
                     src, re.S)
    body = re.sub(r'(?m)^( *)XMV200_OP_BLOCK\((\d+)\),\n', step, prog.group(1))
    body = re.sub(r'(?m)^ *XMV200_OP_VICU_IRQ\([01]\),\n', '', body)
    src = src[:prog.start(1)] + body + src[prog.end(1):]

    src = set_bytes(src, 0x4974, {14: (10, 0)})
    src = set_bytes(src, 0x495d, {8: (3, 2), 12: (6, 4), 20: (2, 1)})

    old = re.search(r'const struct xmv200_sns_tuning (xmv200_tuning_\w+) = \{',
                    src).group(1)
    src = src.replace(old, 'xmv200_tuning_' + name)
    head = re.match(r'/\*.*?\*/\n/\*.*?\*/\n', src, re.S).group(0)
    src = src.replace(head, (
        '/* SPDX-License-Identifier: MIT */\n'
        '/* %s tuning for libxmv200, made by tools/xmv200-capture/derive_online.py\n'
        ' * from %s (the BPU online). Do not edit. */\n') % (
            name.upper(), path.split('/')[-1]))
    sys.stdout.write(src)


if __name__ == '__main__':
    main()
