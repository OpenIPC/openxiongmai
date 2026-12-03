# xm_dvr_vga_i2c

`xm_dvr_vga_i2c` is the XM8520D DVR's second I2C bus on two GPIOs, by its VGA output, at `/dev/vga_i2c`, and builds as `open_vga_i2c.ko`. It replaces its `vga_i2c.ko`.

The bus is bit-banged on the pins given as `scl` and `sda`, by default 86 and 88:
- **Pins:** a pin's register is `0x10020000 + 4 * pin`. 0x1000 releases the line (bit 13 reads it), 0x400 drives it low and 0xc00 drives it high.
- **Timing:** every step waits 25 us, and each byte goes with interrupts off.

The ioctls take a u32, `dev << 24 | reg << 8 | val`, with a 16-bit register:

| ioctl | |
|-------|-|
| 1 | read `reg` into the low byte (0xff if the device does not answer) |
| 3 | write `val` to `reg` (0, whether or not the device answered) |

A missing acknowledge ends the transfer there without a stop, as the vendor module does. Command 2 never reaches the driver: the kernel answers it (`FIGETBSZ`).

In qemu-bench's xm8520d, the AHB88X04R-LM-V3 board's `vga_i2c.ko` and this one returned the same for reads, writes and an unknown command, and left the pins the same.
