# xm_v200_rtc

`xm_v200_rtc` is the V200 series' real-time clock, at `/dev/rtc` (misc minor 135), and builds as `open_rtc.ko`. It replaces the vendor `rtc.ko`.

The clock counts 1/32768 s in 64 bits at 0x100A0080: command 2 latches the count into +0xC/+0x10 (status +0x14 bit 1), command 1 loads it from +4/+8 (status bit 0). The ioctls are Linux's `RTC_RD_TIME` and `RTC_SET_TIME`, so `hwclock -r`/`hwclock -w` work; loading the module sets the system clock from it, as `rtc.ko` does.

Only the XM530V200 boards load `rtc.ko` in their vendor firmware; the XM533 and XM535 ones do not.

## The DVRs (`RTC_CHIP=xm8520d`, `xm8521dv200`)

The XM8520D's and XM8521DV200's `xm_rtc.ko` drive the same clock:
- **Set-up next to the ADC:** XM8520D `0x10020cf0` 0xf, `0x10020cec` 1, `0x10020cf4` 0x3e0, `0x10020cec` 0. XM8521DV200 `0x10020cec` 1, `0x10020cf0` 8.
- **Kernel clock at load:** set only from a time after 2000-01-01.
- **Unknown command:** answered with `RTC: command error!` and 0.
- **XM8520D only:** every ten minutes after the first, the clock moves on by 1138/32768 s (35 ms) and the kernel clock is set from it, as its module does (from a kernel timer, which here is a work item). On a system kept by NTP, load it with `adjust=0`.

In qemu-bench, the two boards' `xm_rtc.ko` and this one left the same set-up registers and read, wrote (`hwclock -w`) and refused an unknown command the same way.

