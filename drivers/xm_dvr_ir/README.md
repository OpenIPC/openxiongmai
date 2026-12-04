# xm_dvr_ir

`xm_dvr_ir` is the XM8520D and XM8521DV200 DVRs' infrared remote receiver, at `/dev/xm_ir`, and builds as `open_xm_ir.ko`. It replaces their `xm_ir.ko`. Build with `IR_CHIP=xm8520d` (the default) or `IR_CHIP=xm8521dv200`.

The receiver at 0x10021000 decodes a remote's frames by itself:
- **Input:** a GPIO given as `gpio`: 10..25 on the XM8520D, 6..21 on the XM8521DV200 (default 9). The vendor loaders pass 23 and 10. The pin is set to function 2. A pin out of range fails the load (the vendor module logs it and programs it anyway); the XM8520D has no default, so `gpio` must be given.
- **Clock:** the divider is the bus clock over 100 kHz, worked out from the PLL registers as the vendor module does it: the XM530's PLL on the XM8520D, the PLL that `0x20000030` picks on the XM8521DV200.
- **Frames:** each frame raises IRQ 81 (bit 0 of `+0x30`) and leaves a 64-bit code at `+0x00` (low) and `+0x04` (high).

`read()` waits for a code, gives its 8 bytes and forgets it, whatever count is asked for. A signal during the wait gives what there is (0). `write()` does nothing.

```sh
insmod open_xm_ir.ko gpio=23   # XM8520D (AHB88X04R)
```

In qemu-bench, the AHB88X04R-LM-V3 and AHB88X08R-LM-V3 boards' `xm_ir.ko` and this one left the same receiver registers (divider included), pin mux and interrupt.
