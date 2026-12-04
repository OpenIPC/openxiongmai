# xm_dvr_h265e

`xm_dvr_h265e` is the XM8520D DVR's H.264/H.265 encoder (a VeriSilicon VC8000E, which reports itself as an H2, ID 0x48321201). It is at `/dev/h265e` and builds as `open_h265e.ko`. It replaces the DVR's `xm_h265e.ko`, which is VeriSilicon's VC8000E kernel driver built for the DVR and marked "Proprietary".

## Source

This is VeriSilicon's own VC8000E "normal" (non-VCMD) kernel driver, which VeriSilicon publishes under dual MIT / GPL-2.0-or-later licences in [revyos/vpu-vc8000e-kernel](https://github.com/revyos/vpu-vc8000e-kernel) (`linux/kernel_module/vc8000_normal_driver.c`, commit d791a37, September 2024). The file keeps VeriSilicon's notice, and the module's licence is GPL. `xm_h265e.ko` was built from an older release of the same driver, one without job IDs.

What changed from it, for the DVR and Linux 3.10:
- **Module and device:** the misc device `h265e`, as `xm_h265e.ko` has it, instead of the char device `vc8000`. It has no `mmap` or `fasync`, and `xm_h265e.ko` has neither.
- **Hardware:** one subsystem of 0x27100 bytes at 0x21000000, with its VC8000E core at +0 on IRQ 77. At load the encoder's clock is turned on in the CRG (0x20000120 bit 0) and all its registers are zeroed.
- **Removed:** VCMD, the MMU, AXI FE, the L2 cache, polling waits, devfreq, PCIe and the TH1520 port's power management.

## Interface

The ioctls are VeriSilicon's ('k'), with `xm_h265e.ko`'s numbers. Where they differ from the newer driver's, this driver does as `xm_h265e.ko` does:

| ioctl | |
|-------|-|
| 3 / 4 | a subsystem's base and size |
| 9 / 10 | the SRAM's base and size (0) |
| 11 / 12 | a core reserved (waits for it; the reserved subsystems' mask back in the low byte) / released |
| 13 | the number of subsystems |
| 14 | a subsystem's `SUBSYS_CORE_INFO` (88 bytes) |
| 19 | wait for a core's interrupt: its status back, the subsystem returned. It times out after 2 s, and it takes the interrupt, so a second wait sleeps until the next one. |
| 20 (`_IO`) | the encoder reset: its registers zeroed and every reservation dropped (no one woken) |

Other 'k' ioctls up to 30 are logged and return 0. A core can be reported as 0x8000xxxx (VC8000E) or 0x4832xxxx (H2).

## Differences from `xm_h265e.ko`

- **Release:** releasing a subsystem out of range only wakes the waiters. `xm_h265e.ko` reads past its table.
- **Load:** an IRQ that cannot be had fails the load whatever the error. `xm_h265e.ko` fails only on -EINVAL and -EBUSY. A missing core fails with -ENODEV, where `xm_h265e.ko` gives -1.

## Tested

In qemu-bench's xm8520d machine, under the vendor DVR app with the other open modules:
- **Load:** the open module and `xm_h265e.ko` found the same core and printed the same messages. Both created `/dev/h265e` and took IRQ 77.
- **Registers:** the clock register matched. In the encoder's registers, only the per-frame settings and buffer addresses differed, and the app's library writes those.
- **Stream:** H.265 came over RTSP, and its pictures decoded.
- **Not tested:** the JPEG (VC8000EJ) path, a timed-out wait, and ioctl 20.
