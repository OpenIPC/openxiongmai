# xm_dvr_h265d

`xm_dvr_h265d` is the XM8521DV200 DVR's (and, with `H265D_CHIP=xm8520d`, the XM8520D's) HEVC/H.264/JPEG decoder (a VeriSilicon VC8000D), at `/dev/h265d`, and builds as `open_h265d.ko`. It replaces its `xm_h265d.ko`, which is VeriSilicon's `hantrodec` driver built for the DVR and marked "Proprietary".

## Source

This is VeriSilicon's own VC8000D kernel driver, as it publishes it under dual MIT / GPL-2.0-or-later licences in [revyos/vpu-vc8000d-kernel](https://github.com/revyos/vpu-vc8000d-kernel) (`linux/subsys_driver`, commit 7c094c7, September 2024). The files keep VeriSilicon's notices. The modules' licence is GPL.

What changed from it, for the DVR and Linux 3.10:
- **Module and device:** it is a module (not a platform driver probed from a device tree) with its misc device `h265d`, as `xm_h265d.ko` has it.
- **Hardware:** the DVR's one subsystem (`subsys.c`): the VC8000D's 0xc00 bytes at 0x21200800, IRQ 84 (`base_port`, `multicorebase`, `irq` as module parameters).
- **Hardware ID:** 0x9001 is taken as a VC8000D as well as 0x8001; the DVR's reports 0x9001.
- **Removed:** the TH1520 port's parts: clocks, runtime power management, devfreq, debugfs and sysfs, trace points, the dma-buf allocator (`kernel_allocator.c`) and its `mmap`. `xm_h265d.ko` has no `mmap` either.
- **VCMD:** command buffers (`hantro_vcmd.c`) are not built. `xm_h265d.ko` has VCMD but leaves it off (`vcmd=0`), as does this driver; `vcmd_none.c` stands in for its entry points. PCIe is not supported either (`pcie=0`).

The ioctls are VeriSilicon's `hantrodec.h` ones ('k'), the same numbers `xm_h265d.ko` takes. The MMU code is kept: the DVR's has no MMU, and it reports none.

## Tested

In qemu, under the vendor DVR app with the other open modules:
- **Detection:** this module and the vendor's found the same core (ID 0x90010000, build 0x1f9f, H.264, JPEG, HEVC and post-processing) and left the same registers.
- **Use:** the app opened `/dev/h265d`.
- **Not tested:** decoding itself; the app decodes only for playback.

## XM8520D (`H265D_CHIP=xm8520d`)

The XM8520D DVR's `xm_h265d.ko` is an older generation of VeriSilicon's driver: the `hantrodec.c` that NXP publishes under the GPL in linux-imx (`drivers/mxc/hantro`, imx_4.9.88_2.0.0_ga). Its default core base is still NXP's 0x38300000. `xm8520d_hantrodec.c` is NXP's file with its i.MX parts (platform device, clocks, regulator, thermal, power management) removed and the parts `xm_h265d.ko` adds put in. Those additions follow VeriSilicon's later driver (`hantro_dec.c` here):
- **Core:** a VC8000D (ID 0x8001) and its configuration registers. The post-processor at +0x800 is a second ("aux") core, hidden while its main core is reserved and the reverse.
- **Registers:** 437 a core (1748 bytes) on a push; 337 come back on a pull.
- **`struct core_desc`:** `{id, regs, size, reg_id}`. ioctls 22 and 23 write and read the register `reg_id` alone, and 24 gives the build ID (register 309).
- **Module:** the misc device `h265d`. At load, the decoder's clock is enabled in the CRG (0x20000120 bit 1). `base_port` (0x21100000), `multicorebase` and `irq` (108) are parameters.

Under the vendor DVR application in qemu-bench's xm8520d, with the other open modules:
- **Detection:** this module and the vendor's found the same core (ID 0x80010000) and left the same registers.
- **Use:** the app opened `/dev/h265d`.
- **Not tested:** decoding itself. The app decodes only for playback.

