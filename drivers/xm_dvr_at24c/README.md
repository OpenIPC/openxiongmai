# xm_dvr_at24c

`xm_dvr_at24c` is the XM8520D and XM8521DV200 DVRs' AT24C16 EEPROM on two GPIOs, at `/dev/at24c16`, and builds as `open_at24c.ko`. It replaces their `at24c.ko`; both boards carry the same one.

The I2C bus is bit-banged on the pins given as `SCL` and `SDA`. The defaults are 166 and 167; the vendor loaders pass 78/64 on the XM8520D and 131/130 on the XM8521DV200.
- **Pins:** a pin's register is `0x10020000 + 4 * pin`. Writing 0x1000 releases the line (bit 13 reads its level), and 0x400 pulls it low.
- **Timing:** every edge waits 1 us, and each byte goes with interrupts off.
- **NACK:** an unacknowledged byte resets the bus.
- **Writes:** a write waits for the EEPROM by polling its address, for up to 20 ms.
- **Addresses:** 11 bits; the top three are the block bits in the device byte.

Loading writes 0xd2 at address 0 and 0xd4 at 1, and fails unless 1 reads back 0xd4, as `at24c.ko` does.

| ioctl | record | |
|-------|--------|-|
| 7 / 8 | `{u8 dev; u32 addr; u8 val}`, 12 bytes | write / read a byte |
| 9 / 10 | `{u8 dev; u32 addr; u8 data[1024]; u32 len; u32}`, 1040 bytes | page write / read |
| 11 | `{u8 dev; u32 addr; u32 n; u8 data[256]}`, 268 bytes | n single-byte writes (256 writes none, as theirs) |
| 12 / 13 | `{u8 dev; u32 addr; u8 *data; u32 len; u32}`, 20 bytes | page write / read through a pointer |

A page transfer takes at most 1024 bytes and must end by address 1024; anything else is -1 with the vendor's message. A page write goes single bytes to the next 16-byte boundary, then whole pages, then single bytes.

Byte and table transfers past the EEPROM's 2048 bytes are refused (-1). The vendor module takes them, and the wire's 11 bits wrap them onto other bytes.

One other deliberate difference. For a write that starts unaligned and fits inside its 16-byte page, the vendor module moves its address and buffer back by the overshoot. It then writes the bytes before the caller's data into the EEPROM. This driver writes the caller's bytes at the caller's addresses.

In qemu-bench's xm8521dv200 (an EEPROM on pins 131/130), the AHB88X08R-LM-V3 board's `at24c.ko` and this one left the same EEPROM contents and returned and printed the same for byte, page, table and pointer calls and out-of-range ones. On the xm8520d, with no EEPROM, both refused to load the same way.

## XM8536D

The XM8536D NVR's `at24c.ko` is the XM8520D's with its pins built in, SCL 166 and SDA 167: this module's defaults, so it loads with no arguments. In qemu-bench's `xm8520d` (no EEPROM there) under the NBD88X09S-KL's application, both toggled those pins through the same 1048 writes and failed the same check.
