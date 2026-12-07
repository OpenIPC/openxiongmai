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

The XM8536E NVR's `xm_vpss.ko` is the XM8521DV200's, byte for byte, so this default build replaces it there too. In qemu-bench's `xm8536e`, with `open_vb` and `open_vpss_isp` (`VPSS_ISP_CHIP=xm8536e`), its writes at load were the vendor module's.

## XM8520D (`VPSS_CHIP=xm8520d`)

The XM8520D DVR's `xm_vpss.ko` drives an older engine, so it has its own source, `xm8520d_vpss.c`:
- **Groups and outputs:** 64 groups of 5 outputs. Outputs 0..3 are SP420; output 4 may take another format (its third plane at +0x9030..).
- **Group state:** each group is kept as `xm_vpss.ko` keeps it, an array of 0x6a2 words. The attribute starts at word 9, the counters at 38, the group crop at 46, 12 lines at 51, the channels at 148 + 160c, and the register image at 948.
- **Each picture:** the thread builds the register image and writes it as `vpss_update_regs()` does. That covers the input and its scaling, the lines (+0xa000..), and for each output its scaler (+0xd000..), window (+0x10000 + 0x1000·k), 16 windows (+0x15000 + 0x1000·k) and store (+0x24000 + 0x1000·k).
- **Noise reduction:** `vpss_isp.ko`'s `vpss_isp_set_val(grp, w, h, full)`. `full` is set for the first picture after a start.
- **ioctls:** the XM8521DV200's list without the debug write (`0x420c5010`). Output 0 takes the input itself when no group crop, output crop or 3D noise reduction is on and the sizes match.
- **Exports for `xm_rgn.ko`:** `vpss_set_chn_win()` (16 windows an output) and `vpss_set_grp_line()` (12 lines a group).

Group, channel, window and line numbers are checked (`xm_vpss.ko` takes them on trust). A VO buffer too small for its output goes back once; theirs puts it back again after the run.

Under the vendor DVR application in qemu-bench's xm8520d, with the other open modules:
- **Stream:** the four cameras' H.265 came over RTSP.
- **`/proc/umap/vpss`:** the same groups, outputs and settings as with the vendor module.
- **Registers:** the engine's registers were the same, apart from the input and output buffer addresses.

