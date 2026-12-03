# xm_dvr_vpss

`xm_dvr_vpss` is the XM8521DV200 DVR's video processing, at `/dev/vpss`, and builds as `open_vpss.ko`. It replaces its `xm_vpss.ko`.

It needs:
- `open_vb.ko` built with `DVR_VB=xm8521dv200` (for `vb_find_buf`);
- `vpss_isp.ko` or `open_vpss_isp.ko`;
- the kernel's `clk_get_pts`;
- the VO module's `vo_get_buf`/`vo_put_buf`.

It exports `vpss_set_grp_line` and `vpss_set_chn_win`, which `xm_rgn.ko` uses to draw lines and windows.

The VPSS at `0x33000000` (IRQ 65) is a memory-to-memory engine. It takes one input picture and makes up to four outputs from it, each scaled, cropped and mirrored, with 3D noise reduction through `vpss_isp`.

A kernel thread does the work, one picture at a time:
1. **Take the picture.** VI hands it to VB list 1, bound to VPSS with the group as its dev.
2. **Plan each channel.** Each channel whose frame-rate control keeps this picture gets a buffer: from VO when bound to it, else from VB. These masks are the same as VI's.
3. **Run the engine.** It works out the group's register image, writes it, starts the engine and waits for it.
4. **Hand the outputs on.** Each output goes to VO, to a queue that user space reads, or to the bound module's VB list.

Channel 0 takes the input itself when nothing about it changes.

Frames are only taken while `/dev/vpss` is open.

Output formats:

| Format | Channel |
|---|---|
| SP420 | any |
| COMP2 | 2 |
| COMP8 | 0 |
| RGB888 | 3 |

The ioctls (described at the top of the source), `/proc/umap/vpss` and the register image follow the vendor module. A group's words keep its layout, so the port can be checked against it word by word.

The differences:
- A picture handed back is checked to be a VB buffer.
- Groups and channels are checked.
- A buffer that cannot be used (a VO buffer too small, an output that cannot be scaled, a run that timed out) goes back, where the vendor module would hand it on or lose it.
- The debug registers are kept inside the VPSS.
