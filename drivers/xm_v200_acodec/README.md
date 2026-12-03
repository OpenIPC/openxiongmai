# xm_v200_acodec

`xm_v200_acodec` is the V200 series' audio codec, at `/dev/acodec`, and builds as `open_acodec.ko`. It replaces the vendor `acodec.ko`.

| ioctl | |
|-------|-|
| `0x40044101` | output volume 0..100 (0 mutes) |
| `0x40044103` / `0x80044104` | set / get the output mute |
| `0x40044105` | input gain 0..100 (10 or less mutes) |

The codec at 0x10068000 comes in two designs: the XM530V200/XM533's and the XM535s'. Each has its own power-up sequence (from the vendor module's disassembly) and its own mute and gain registers. `alc=1` turns on the input's automatic level and `aomute=1` starts muted (XM530V200/XM533). Build with `ACODEC_CHIP=v200`, `xm533`, `xm535` or `xm535w1`. It exports `acodec_adc_reset`, which is empty on these chips, as in `acodec.ko`.

## XM232 (`ACODEC_CHIP=xm232`)

The XM232's `acodec.ko` sets the codec's clocks first, in the system controller: `+0xc4` = 0xa9b1000d and `+0xc8` = 0xa9b1000e, 10 ms, then both 1 and 10 ms more. Then it sets the codec up exactly as the XM530V200's does (`+0x1c` 0). It exports `get_acodec_status()`, 1 once the codec is set up, which its `i2s.ko` imports, and takes a `sample_rate` parameter (default 8) that it does not use.

## XM530 (`ACODEC_CHIP=xm530`, `xm530_acodec.c`)

The XM530's `acodec.ko`, which the XM8520D DVR carries unchanged, drives an older codec at the same address:
- **Power-up:** `+0x00` 0 then 3 (25 ms each), the volume at 0x40, `+0xa0` ramped from 0x81 to 0xff (1.25 ms a step), 500 ms, then its defaults: volume 0x99, mute off (`+0x98` 0xc0), input gain 0x3f.
- **Output volume (`0x40044101`):** 0 or below mutes (volume 0x80), and over 100 counts as 100. Any other value unmutes. Up to 50 it is `0x80 | v / 2`, over 50 `(v - 50) / 8 + 153`.
- **Mute (`0x40044103` / `0x80044104`):** sets / gets the output mute, the value kept as given.
- **Input gain (`0x40044105`):** `0x20 | v` up to 10, `0x20 | (v / 2 + 6)` to 50, and 0x3f over 50. Below 0 it is 0x20.

It exports nothing, and takes and ignores `sample_rate`. In qemu-bench's xm8520d, the AHB88X04R-LM-V3 board's `acodec.ko` and this one left the same codec registers after loading and after each of a run of volume, mute and gain calls.
