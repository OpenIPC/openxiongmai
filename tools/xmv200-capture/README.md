# xmv200-capture

How libxmv200's sensor tunings (`libraries/libxmv200/sns_*_tuning.c`) are made.

A tuning holds a sensor mode's data. It doesn't hold code. Every piece of it
is something the vendor's `isp` daemon hands to the kernel modules, recorded
while the stock firmware runs under emulation:

- the sensor's register runs (I2C), in the program's order;
- the mode's clocks, MIPI receiver setup and the structural `isp.ko`
  payloads (picture size, channel init, frame length, lens correction);
- channel 0's ISP program: the parameter blocks `isp.ko` takes, in order,
  with libxmv200's own steps between them;
- the shared parameter page `isp.ko` reads every frame, and the lens
  correction table.

Nothing here runs on a camera, and the vendor's binaries are not
redistributed. A capture records only what the vendor stack writes to the
hardware and passes to its kernel modules.

## Making a reference

The emulator is [qemu-bench](https://github.com/OpenIPC/qemu-bench) with its
Xiongmai V200 machines (`-M xm530v200`), built with the `XM_REGTRACE`
write log. A capture runs the stock firmware dump of a V200 camera, made
bootable as for any qemu-bench run, with a SmartSens sensor of the chosen
chip ID (`sensor-id=cb3a`):

1. QEMU starts halted. `XM_REGTRACE=<trace>` logs every register and sensor
   write, with its virtual time and whether it came from user or kernel mode.
2. gdb attaches to QEMU's gdbstub and puts hardware breakpoints on the vendor
   modules' ioctl handlers. Their addresses are fixed, because the modules
   load in the same order on every boot. For each call it appends a line
   with the command and the argument bytes to the same trace file, and it
   also records the record each MMZ allocation returns. QEMU is stopped
   while gdb writes, so the file holds one exact timeline.
3. When the last channel starts capturing (`isp.ko` `0x495e`), gdb copies the
   shared page out of the `isp` process. It also reads the lens correction
   block through the gdbstub's physical-memory mode.

Nothing changes inside the guest.

## Generating a tuning

```sh
./gen_tuning.py merged.trace page.bin ldc.bin sc2336 > ../../libraries/libxmv200/sns_sc2336_tuning.c
```

The generator takes channel 0 and the `isp` process's calls. It recognizes
that process because it is the only user of `/dev/isp` and the only
allocator of the channel buffers (`*_ch0`, `*_ch1`, ...). Payload words that
hold buffer addresses become patches, which libxmv200 resolves against the
buffers it allocates itself. They are found by value, and checked against
channel 1's payload of the same command where there is one.

## All sensors at once

`gen_all.sh CAPTURES_DIR` regenerates every tuning from a directory of
captures (one subdirectory per chip ID, as `capture.sh` leaves them). It
takes each sensor's name from the vendor ISP's console log, and writes
`sns_registry.c`, the chip ID to tuning table that `xmv200_board_start("auto")`
probes against. The library reads neither: `tools/xmv200-tunings` packs them
into the per-family files it loads (`make` there after regenerating).

## Other chip families

The same capture and generator work on the XM533 and XM535 firmware. Name the family:

```sh
./gen_tuning.py merged.trace page.bin ldc.bin sc2336_xm535 xm535 > ../../libraries/libxmv200/sns_sc2336_xm535_tuning.c
./gen_all.sh CAPTURES_DIR xm535      # every sensor captured on that family, and the registry
```

The capture needs `CAP_H`, `CAP_ISZ` and `CAP_PAGEPTR` for the chip's modules and `isp` binary (see `capture.sh`), and `CAP_NCH` set to the board's sensor count. The families are `xm530v200`, `xm535` (XM535D1/D2), `xm535w1` and `xm533`. They differ in where VI's blocks are and in their kernel modules' structs; `libraries/libxmv200/chip.c` has the differences.

`CAP_MMAP` (isp.ko's `isp_mmap`) can stand in for `CAP_PAGEPTR`: the capture then takes the shared pages from the mapping isp.ko made, whatever the `isp` binary keeps it in. The handlers, from each family's stock firmware (modules found in module memory by their `.text`, handlers at their `.ko` symbols):

| family (board) | isp | vpss / vi | vb | hevc | mmz | sys | venc | `CAP_MMAP` |
|---|---|---|---|---|---|---|---|---|
| xm535 (X6E-WEQ) | 0xbf029000+0x13b0 | vpss 0xbf01a000+0x18e4 | 0xbf009000+0xb18 | 0xbf066000+0x740 | 0xbf004000+0xb14 | 0xbf00e000+0x158 | 0xbf059000+0x308 | 0xbf029000+0x388 |
| xm533 (X3-WQ-B) | 0xbf01a000+0x510 | vi 0xbf02a000+0x1a20 | 0xbf009000+0x6b4 | 0xbf04b000+0x3cc | 0xbf004000+0xab8 | 0xbf00e000+0x94 | 0xbf040000+0x2e8 | 0xbf01a000+0x34c |
| xm535w1 (X2W-WNG) | 0xbf024000+0x53c | vi 0xbf01a000+0x2084 | 0xbf009000+0xb18 | 0xbf05f000+0x740 | 0xbf004000+0xb14 | 0xbf00e000+0x13c | 0xbf053000+0x308 | 0xbf024000+0x378 |

(`CAP_H` is the dict of those addresses to `'isp'`, `'vpss'`/`'vi'`, ...; XM530V200's are cap.py's defaults, its `isp_mmap` at 0xbf025000+0x3b4.)

### XM232

The XM232 (X6S-WEQ-H, V5.03.C01) runs under `-M xm232` (64 MiB: no `-m 128M`) with its two SC2336, and its `isp.ko` differs in three ways the capture and the generator know about:

- a channel's capture starts with `0x4959 {chn}` (its `0x495e` suspends): `CAP_START=0x4959`;
- `mmz.ko` allocates with 48-byte records (`0xc0304d01`): cap.py waits for those too;
- the VI and ISP registers are one window, qemu-bench's `vimu` in the write log; `gen_tuning.py ... xm232` takes every VI write before the `isp.ko` setup as the receiver table and finds buffer addresses as `(phys - 0x80000000) >> 3`.

| family (board) | isp | vi | vb | hevc | mmz | sys | venc | rgn | `CAP_MMAP` |
|---|---|---|---|---|---|---|---|---|---|
| xm232 (X6S-WEQ-H) | 0xbf01a000+0x211c | vi_mu 0xbf035000+0x1a10 | 0xbf009000+0xb4c | 0xbf05d000+0x7e0 | 0xbf004000+0xf24 | 0xbf00e000+0x158 | 0xbf054000+0x2c4 | 0xbf046000+0x94 | 0xbf01a000+0x2000 |

Its `isp.ko` commands carry no size, so `CAP_ISZ` lists them from the module's `copy_from_user` calls. Its console does not print the `isp` daemon's `SC2336! Chn:0`, so `gen_all.sh` cannot name the sensor: run `gen_tuning.py` with the name and add the line to `sensors_xm232.list` (`cb3a SC2336 sc2336_xm232`).

A tuning holds the mode, not the board: the program is channel 0's, and libxmv200 builds what depends on the layout from the board's description. That covers the channel index and input, the receiver, the VI device and the windows.

## The BPU online (64 MB products)

The XM530V200's 64 MB products load `vi.ko` instead of `vpss.ko`, and their `isp` daemon starts the BPU online (0x4962 word 2 `0x10100`). Their firmware gives the `<sensor>_online` tunings libxmv200 takes where RAM is that short. Run them with `RAM=64M`, on a qemu-bench with the second SDHCI (their `loadpublic` loads `sdio1_sd.ko`, which waits for it) and the online store's interrupt (SPI 36), `CAP_NCH=1` and `CAP_MMAP`. Their handlers:

| firmware (`isp.ko`) | isp | vi | vb | hevc | mmz | sys | venc | `CAP_MMAP` |
|---|---|---|---|---|---|---|---|---|
| 85X40 V5.00.R02.20230704, X3-WR-BL V5.00.R02.20230826 | 0xbf025000+0x584 | 0xbf03f000+0x261c | 0xbf00a000+0x814 | 0xbf05f000+0x500 | 0xbf005000+0xb44 | 0xbf00f000+0x94 | 0xbf058000+0x2fc | 0xbf025000+0x3a4 |
| X4C-WQ-BL V5.00.R02.20231215 | 0xbf025000+0x584 | 0xbf040000+0x2b9c | 0xbf00a000+0x814 | 0xbf061000+0x500 | 0xbf005000+0xb44 | 0xbf00f000+0x94 | 0xbf05a000+0x2fc | 0xbf025000+0x3a4 |

The X2-WQ, X2-WQ-M and X2-WR firmware (2022 and early 2023) has an older `isp.ko`, whose 0x4962 is laid out one byte further on: its captures don't fit `open_isp`. The daemon doesn't name the sensor on the console, so name the tuning from the chip ID (`sensors_xm530v200.list`) and keep it only where its sensor runs are its driver's (`make -C ../xmv200-sns check`; a busy host can let the AE write more runs before the snapshot: capture again). The SC2336's and SC2336P's online tunings are the X4C-WQ-BL's, 1086 lines at 20 fps, captured on one lane (`MipiAttr="1LANE_10BIT"` in the image's U-Boot environment; as shipped that board runs two). The SC2336's table is the X6C-WEQ's; the SC2336P's has one write more (0x440e), so the driver has it as a mode of its own (`../xmv200-sns/xm530v200_x4c`). The 2023 daemons' SC223A table is not the driver's (1088 lines), and their SC1346 and SC1A4T runs differ: those sensors' online tunings are their offline ones made online by `derive_online.py`, which writes the four differences every captured pair shows:

```sh
./derive_online.py ../../libraries/libxmv200/sns_sc223a_tuning.c sc223a_online \
    > ../../libraries/libxmv200/sns_sc223a_online_tuning.c
```

`gen_all.sh` makes both: a capture directory `<id>.online` gives `sns_<sensor>_online_tuning.c`, named from `<id>`'s capture's console, and the sensors in `derive_online.list` without such a capture get theirs from `derive_online.py`.

## Other modes

A stock firmware runs its sensor in the mode its product settings choose (`/mnt/custom/CustomConfig/Isp.json`). To capture another mode, `isp_json.py` makes an image with those settings changed:

- without `MipiAttr`, for the 2-lane MIPI modes;
- with `Assign2336p` off, for the real SC2337P;
- on the XM535D1, with `FunExt` 1 instead of 17, for the sensors without frame sync;
- on the XM530V200 X6C-WEQ: `Resolution`/`ResolutionSns` "1M" for SC2335 (its 720p picture is otherwise scaled up, which the dual product's offline BPU refuses), "4M" for MIS4001's 4M mode, and `SensorType` "MIS5001/MIPI" with `MultiSnsNum` 1 for MIS5001 (it shares MIS4001's chip ID);
- on the XM535D1, `FunExt` 0 (one ISP) for the sensors the synced product's 1125-line frame cannot hold (SC3338, SC4336, SC500AI, MIS4001, MIS40C1): those run the BPU online.

The `isp` daemon's messages show why a sensor does not start; the stock kernel prints nothing, but hardware breakpoints on the daemon's `printf`/`fprintf`/`fputs`/`puts` PLT stubs give them, arguments and all.

Name the tuning after its mode (`sc2336_2lane`, `sc2336_xm535_nosync`). The registry's first tuning of a sensor is the default.

```sh
./isp_json.py stock.bin nolane.bin -MipiAttr
IMAGE=nolane.bin ./capture.sh cb3a captures/nolane_cb3a
./gen_tuning.py captures/nolane_cb3a/merged.trace ... sc2336_2lane
```

## A pair no capture has

A MIPI sensor beside a DVP one takes a tuning captured that way (`sns_dvp_pairs.c`): its receiver is set up for the pair and its ISP program differs from the sensor's own. Where only another sensor's pair was captured, `derive_pair.py` makes one from it and the sensor's own tuning: the pair's ISP side, and the sensor's register runs and receiver lanes (`0x30004008`). The IPG-X6C-WEQ's SC2336P on one MIPI lane beside a DVP one is the X2-WQ2's pair (an SC2336 on two lanes) with `sns_sc2336p_tuning.c`'s runs and lanes:

```sh
./derive_pair.py ../../libraries/libxmv200/sns_sc2336_x2wq2_tuning.c \
    ../../libraries/libxmv200/sns_sc2336p_tuning.c sc2336p_dvp_pair \
    > ../../libraries/libxmv200/sns_sc2336p_dvp_pair_tuning.c
```

Two SC2331 (OpenIPC/openxiongmai#177) need neither: the X6C-WEQ's firmware (V5.04.R02.20241125) runs a second SC2331 at 0x32 on DVP, so `sns_sc2331_tuning.c`, captured there, is the pair's. It starts the DVP window at line 12, and at 15 with the sensor flipped (0 and 2 on MIPI).

The IPG-X6-WEQ2's two MIS2009 (OpenIPC/majestic#496; `sns_mis2009_x6weq2_tuning.c`) are captured, not derived: its stock firmware (000807CA, V5.00.R02.20240812) with an MIS2009 at 0x30 and one at 0x31, where its daemon looks for a second MIS part. It gives the first the MIPI table on two lanes and the second the DVP one, and leaves `0x30004000` alone, which the X2-WQ2's pair sets. The board has a third MIS2009, on bus 1 at 0x30: the daemon sets it up on the same DVP input with its outputs off (`0x3008` = 0) and turned (`0x3007` = 0). libxmv200 uses that one, and the same tuning. Its modules load where the default handlers are, but for `isp_ioctl` at +0x584 (`CAP_H`) and `CAP_MMAP=0xbf0253a4`.

None of this is read at run time. The streamer picks the mode in its layout (`hdr`, `sync`, `lanes` in `struct xmv200_layout_sensor`), and `xmv200_sensor_modes()` lists the modes there are tunings for.
