# xm_dvr_h265d

`xm_dvr_h265d` is the XM8521DV200 DVR's HEVC/H.264/JPEG decoder (a VeriSilicon VC8000D), at `/dev/h265d`, and builds as `open_h265d.ko`. It replaces its `xm_h265d.ko`, which is VeriSilicon's `hantrodec` driver built for the DVR and marked "Proprietary".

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
