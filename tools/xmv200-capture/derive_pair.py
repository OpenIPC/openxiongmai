#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""derive_pair.py PAIR SENSOR NAME: a tuning for a MIPI sensor beside a DVP one
that no capture has, from a captured pair and the sensor's own tuning.

The captured pair (sns_sc2336_x2wq2_tuning.c) is the X2-WQ2's: an SC2336 on two
MIPI lanes beside a DVP one. Its ISP side -- the program, blocks, pages, the
buffers, the MCLKs and the receiver set up for the pair (0x30004000) -- is what
a DVP sensor beside the MIPI one needs. The sensor's own tuning gives what is
the sensor's: its register runs (its mode's table, frame rate and AE start) and
the receiver's lanes (0x30004008). An SC2336P on one lane beside a DVP one
(OpenIPC/majestic#466) is the X2-WQ2's pair with sns_sc2336p_tuning.c's runs and
lane word.

Writes the C of the new tuning, xmv200_tuning_NAME, to stdout.
"""
import re
import sys

LANES = 0x30004008


def block(src, name):
    m = re.search(r'static const struct xmv200_sns_reg %s\[\] = \{.*?\n\};\n'
                  % name, src, re.S)
    if not m:
        sys.exit('derive_pair: no %s' % name)
    return m.group(0)


def lanes(src):
    m = re.search(r'\{0x%x, (0x[0-9a-f]+)\}' % LANES, src)
    if not m:
        sys.exit('derive_pair: no receiver lane word')
    return m.group(1)


def runs(src):
    m = re.search(r'static const struct xmv200_sns_run runs\[\] = \{(.*?)\n\};',
                  src, re.S)
    if not m:
        sys.exit('derive_pair: no runs table')
    return len(re.findall(r'\{run\d+,', m.group(1)))


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    pair_path, sns_path, name = sys.argv[1:]
    pair = open(pair_path).read()
    sns = open(sns_path).read()
    old = re.search(r'const struct xmv200_sns_tuning (xmv200_tuning_\w+) = \{',
                    pair).group(1)
    # the pair's program runs the runs it has: a sensor with more (or fewer)
    # would lose some of its setup, so it takes a capture of its own
    if runs(pair) != runs(sns):
        sys.exit('derive_pair: %s has %d sensor runs, %s %d'
                 % (pair_path, runs(pair), sns_path, runs(sns)))

    out = pair
    for i in range(runs(pair)):
        out = out.replace(block(pair, 'run%d' % i), block(sns, 'run%d' % i))
    out = out.replace('{0x%x, %s}' % (LANES, lanes(pair)),
                      '{0x%x, %s}' % (LANES, lanes(sns)))
    out = out.replace(old, 'xmv200_tuning_' + name)
    head = re.match(r'/\*.*?\*/\n/\*.*?\*/\n', out, re.S).group(0)
    out = out.replace(head, (
        '/* SPDX-License-Identifier: MIT */\n'
        '/* %s tuning for libxmv200, made by tools/xmv200-capture/derive_pair.py\n'
        ' * from %s (the ISP side) and %s (the sensor\'s runs\n'
        ' * and lanes). Do not edit. */\n') % (
            name.upper(), pair_path.split('/')[-1], sns_path.split('/')[-1]))
    sys.stdout.write(out)


if __name__ == '__main__':
    main()
