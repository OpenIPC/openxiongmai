# xm_dvr_vi

`xm_dvr_vi` is the XM8521DV200 DVR's video capture, at `/dev/vi`, and builds as `open_vi.ko`. It replaces its `xm_vi.ko`. Build with `VI_CHIP=xm8521dv200` (the default, and so far the only one).

It needs `open_vb.ko` built with `DVR_VB=xm8521dv200` (for `vb_find_buf`), the kernel's `clk_get_pts` and the VO module's `vo_get_buf`/`vo_put_buf`.

The capture block at `0x30000000` stores nine channels' pictures in memory:
- **Store block:** each channel has one at `0x20000 + (c & 3) * 0x4000 + (c >> 2) * 0x1000` (channel 8: `0x30000`). It takes the NV12 (SP420) Y and C addresses, the stride and the luma size, or a compressed frame's (COMP2, COMP8) addresses.
- **Control block:** at `0x100000 + c * 0x10000`. It holds the capture window, the scaler (`+0x4000`), the signal (`+0x6008`), and two interrupt bits: A, the frame is done (`+0x604c`), and B, arm the next one (`+0x605c`).

IRQs 69 and 70 both run one handler over all nine channels:
- **At B:** a buffer is taken for the next frame, if the frame-rate control keeps that frame, and the store is armed with it.
- **At A:** the stored frame is checked (both marker registers, the signal and, for COMP2, the line count) and handed on. It goes to the VO channel it is bound to (id 15), to a queue that user space reads (when the channel has a depth), or to the bound module's VB list (8 VPSS, 7 VENC, 17 var).

Frames are taken only while `/dev/vi` is open. A second, "minor" stream gets the frames the main stream drops. The frame-rate masks are the vendor's 30×30 table, which `frc_mask()` computes (a Euclidean rhythm).

The ioctls, `/proc/umap/vi` and the register writes follow the vendor module. The differences:
- The frame handed back by `0x40505608` is checked to be a VB buffer; the vendor module trusts the address.
- Channel numbers are checked.
- `0x5600` returns queued frames to their lists instead of losing them.
- A dropped VO frame goes back to its own VO channel. The vendor module took the channel from the previous frame, which can be NULL.

## XM8520D (`VI_CHIP=xm8520d`)

The XM8520D DVR's `xm_vi.ko` drives an older capture block, so it has its own source, `xm8520d_vi.c`:
- **Channels:** 20 channels on four BT.656 lanes, IRQs 101 and 102.
- **Registers:** each channel's blocks sit at the vendor's offsets: covers, interrupts and scan mode, store, scaler, halving, window, a vertical pre-scaler on channels 8..15, and the capture window and test picture on channels 0..7. +0x08..+0x14 hold a 4-bit sampling delay per lane slot (`0x40505609`), and +0x18 the multiplexing for the device's mode.
- **Buffers:** its `vb.ko`'s 64-byte descriptors (PTS at word 10, bind at 12, "came whole" kept at 15).
- **Pixel formats:** SP420 (and the three-plane layouts the block also stores). There are no compressed formats and no minor stream.
- **Exports for `xm_rgn.ko`:** `vi_set_chn_win()` (16 covers a channel) and `vi_set_chn_line()` (12 lines on each of channels 0..3, the line engine's).
- **ioctls:** as above, without `0x4050560e`. `0x40505609` sets the sampling delay.

Where `xm_vi.ko` differs, this keeps to safe ground:
- a frame dropped when the next is armed goes back to its own VO channel (theirs uses the last frame's, which may be gone);
- lines are taken only for the line engine's four channels (theirs writes past its table for the others);
- a whole frame goes to VO with `show` = 1 (theirs passes whatever is left in the fourth argument's register).

Under the vendor DVR application in qemu-bench's xm8520d, with the other open modules:
- **Stream:** the four cameras' H.265 came over RTSP.
- **`/proc/umap/vi`:** channels 0..7 and 12..19 had the same settings as with the vendor module. In the open run the app was changing its preview channels (8..11) when they were read: three stopped, one at 960x1022.
- **Registers:** the window, scaler, halving, interrupt and store registers of channels 0..4 matched, apart from the buffer addresses.


## XM8536D (`VI_CHIP=xm8536d`, `xm8536d_vi.c`)

The XM8536D NVR has no video input, and its `xm_vi.ko` is a stub with the XM8520D's interface: `/dev/xm_vi`, where `0x5600` returns 0, the known commands take their argument and return -1, and others are a "cmd error" returning 0. `/proc/umap/vi` says the chip does not support video input, and `vi_set_chn_win()`, `vi_set_chn_line()` and `vi_release_frame()` return -1. `reg_vi_base_va` (0x30000000, mapped) is exported, as theirs. Loaded under the NBD88X09S-KL's application in qemu-bench's `xm8520d`, it answered as the vendor's and wrote nothing.
