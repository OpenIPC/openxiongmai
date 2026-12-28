# xm_v200_usb0

`xm_v200_usb0` replaces the vendor `xm_usb0.ko` of the XM530V200, XM535D1/D2/W1 and XM232, and builds as `open_xm_usb0.ko`. It takes the USB PHY out of reset and registers the `dwc2` platform device (id 0, "usb_addr" 0x50300000-0x503fffff, "usb_irq" 76) for `dwc2.ko` (`open_dwc2.ko`, from `drivers/dwc2`).

The PHY is set up in the system controller at 0x20000000, between unlocking and relocking it (+0x00):

| | XM530V200 | XM535D1/D2/W1 (`USB0_CHIP=xm535`) |
|-|-----------|------------------|
| +0x6c | 0x8000, then 10 ms | 0x8000, then 100 us |
| +0x114 | 0x11, then 10 ms | 9, then 1 ms |
| 0x100e0000 | 0, then 0xf at +4 | not written |

The XM232 (`USB0_CHIP=xm232`) has its controller at 0x50200000, IRQ 55, and sets its PHY up its own way: +0x70 = 0x800, then +0x180 = 7, 3, 1 and 9, 10 ms apart, then the lock; then 0 and 0xf (at +4) to the block at 0x10018000, as the XM530V200 does at 0x100e0000, and 10 ms more.

The sequences and the device are `xm_usb0.ko`'s, from its disassembly. Unloading unregisters the device.

The XM530V200 and XM535 builds also set the core's VBUS-valid override (`GOTGCTL` bits 2 and 3), which `xm_usb0.ko` does not. On an X6E-WEQ (XM535D1, OpenIPC/firmware#3377) `open_dwc2` logged "Overcurrent change detected", the port had no power (`HPRT0` 0x00020400) and the USB Wi-Fi never appeared; with the bits set by hand and `dwc2` bound again, it enumerated at high speed. This is the fault of the DVRs below. The vendor `dwc2.ko` gets by without the override because it leaves HNP and SRP off, as `open_dwc2` now does too: on the X6E-WEQ that alone keeps the port powered (`HPRT0` 0x00001005), and with the override as well the Wi-Fi enumerated, joined a network and passed pings. The override was not tried on an XM530V200 board, and the XM232 build does not set it.

## XM8521DV200 (`USB0_CHIP=xm8521dv200`)

The XM8521DV200 DVR's `xm_usb.ko` brings up two controllers, both for `dwc2.ko` (`open_dwc2.ko`):
- `dwc2` 0 at 0x50300000, IRQ 76;
- `dwc2` 1 at 0x50400000, IRQ 45.

Each PHY is set up the XM530V200's way: `+0x6c` bit 15 (its low half kept), then 0x11 at `+0x108` or `+0x10c`, 1 ms each, then 0 and 0xf to 0x100e0000 or 0x100e1000.

In qemu-bench's xm8521dv200, the AHB88X08R-LM-V3 board's `dwc2.ko` and `xm_usb.ko` and `open_dwc2` and this one gave the same two controllers, interrupts, root hubs and PHY registers.


## XM8520D (`USB0_CHIP=xm8520d`)

The XM8520D DVR's `xm_usb.ko` registers two controllers for its `dwc_otg.ko` (Synopsys' own driver, with `dwc_common_port_lib.ko`). This variant registers them for `dwc2.ko` (`open_dwc2.ko`) instead, so the three vendor modules are replaced by two:
- `dwc2` 0 at 0x50300000, IRQ 76;
- `dwc2` 1 at 0x50400000, IRQ 91.

Each PHY is taken out of reset through its control register in the system controller (`+0x114` and `+0x140`), behind the lock: 0, 2, 6, then 7, 10 ms apart. `xm_usb.ko` does this from `dwc_otg.ko`'s power-up callback at probe and then soft-resets the core, which `dwc2.ko` does by itself. The vendor's `usb0_hub` and `usb1_hub` parameters are accepted and not used: they set a flag in `dwc_otg.ko`'s platform data.

In qemu-bench's xm8520d, under the vendor DVR app with the other open modules, the vendor's three modules were compared with `open_dwc2` and this one, using a USB disk on the second controller:
- **Matched:** the two root hubs, qemu's hub and the disk behind it, interrupts on IRQ 91, and the PHY registers (both 7).
- **Disk:** the whole 4 MiB disk read back with the right checksum under both.
- **Not tested:** a device on the first controller at the same time. qemu refuses one device on each controller (both get port path 1).

Both controllers are also given the core's VBUS-valid override (`GOTGCTL` bits 2 and 3) before they are registered. On the NBD88X09S-KL board (XM8536D, the XM8520D's kernel) the PHY never reports VBUS valid. So 100 ms after a port is powered, the core drops the port power itself and latches "overcurrent changed" (`HPRT0` 0x21403, then 0x20422), and `dwc2` logs "Overcurrent change detected". That happens with or without a device, and nothing enumerates. With the override the port stays powered: a USB stick on the second controller enumerated at high speed and took 2560x1440 H.265 recordings, which read back on a PC. `dwc2`'s core reset at probe keeps the bits. The override was not tried on an XM8520D board.

The XM8521DV200 build (the XM8536E's, `USB0_CHIP=xm8521dv200`) sets the same override. On an XM8536E (NBD88X16S-KL-V3) without it, both ports end with their power off (`HPRT0` 0x00020800 and 0, `GOTGCTL` 0x00200000), and a USB mouse plugged in never appears. With the bits set and `dwc2` bound again, the mouse enumerated (`1-1` 10c4:0005) and showed up as an input device.
