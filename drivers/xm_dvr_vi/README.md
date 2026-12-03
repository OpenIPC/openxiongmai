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
