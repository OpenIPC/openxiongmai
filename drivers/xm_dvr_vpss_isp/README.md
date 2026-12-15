# xm_dvr_vpss_isp

`xm_dvr_vpss_isp` is the XM8521DV200 DVR's VPSS 3D noise reduction helper (with `VPSS_ISP_CHIP=xm8536e`, the XM8536E NVR's; with `VPSS_ISP_CHIP=xm8520d`, the XM8520D's noise reduction and sharpening) and builds as `open_vpss_isp.ko`. It replaces its `vpss_isp.ko`. Only `xm_vpss.ko` uses it, through four exported calls: `vpss_isp_init`, `vpss_isp_set_attr`, `vpss_isp_set_val` and `vpss_isp_post_deal`.

It needs `open_mmz.ko` (or the vendor `mmz.ko`) for `mmz_alloc`.

A group with 3D noise reduction on keeps a reference picture:
- **Buffers:** groups of one size share a pool of reference buffers, one more than the groups. Each group also has a motion ("alpha") buffer of w·h/36 bytes.
- **Each picture:** `vpss_isp_set_val` gives the group a free buffer to store the new picture into, and frees the one it stored last time, which it now reads.
- **Registers:** it sets the group's words at `0x10050..`, `0x11004..` and `0x122c8..` of the VPSS, plus a fixed set at `0x12010..0x123c8` (`nr3d_regs.h`, read from the vendor module).

Like the vendor module, it never gives MMZ buffers back.

In qemu, under the vendor DVR app with 8 groups doing 3D noise reduction, this module and the vendor's left the same VPSS registers set. Every value matched except the buffer addresses.

## XM8520D (`VPSS_ISP_CHIP=xm8520d`)

The XM8520D DVR's `vpss_isp.ko` drives an older engine, so it has its own source, `xm8520d_vpss_isp.c`:
- **Groups:** 16 groups of 312 words, with the attribute at words 1..26. `vpss_isp_init()` gives them their defaults and writes the fixed 3D set.
- **Calls:** `vpss_isp_set_val(grp, w, h, full)` takes a fourth argument; `full` puts the 3D strengths at their highest.
- **Buffers:** each group has its own:
  - a motion buffer (w·h/36 bytes after a 4 KiB head);
  - a frame index buffer (w·h/4 bytes and a 1204-byte tail);
  - one reference picture, (h + 4)(3w + 48)/2 bytes, stored into and read from.
- **Registers (from the VPSS base):**
  - 3D noise reduction at `0x4000..` (`0x4000` on, `0x4008` its values written), with its addresses at `0x20000..` and `0x21000..`;
  - luma and chroma 2D noise reduction at `0x5000..` and `0x2d000..`;
  - luma and chroma sharpening at `0x2000..` and `0x2c000..`;
  - each with its own on.
- **As theirs:** registers `0x41f0..0x4230` all take word 47. The 64-entry curve `vpss_isp_set_val()` works out (words 184..247) is never written.

Under the vendor DVR application in qemu-bench's xm8520d, with the other open modules, this module and the vendor's left the same registers in all those blocks. The only differences were the buffer addresses.

## XM8536E (`VPSS_ISP_CHIP=xm8536e`)

The XM8536E NVR's `vpss_isp.ko` is an earlier version of the XM8521DV200's, built from the same file:
- **Buffers:** each group has its own two reference buffers, in one MMZ block `yc3d_fetch_store[n]` filled with 0xaa. They are read and stored by turns, one picture each. There is no pool shared between groups.
- **Strengths:** the attribute's strength words are kept but never used. Their registers get constants.
- **Unlike the vendor's:** a picture larger than the buffers (sized at the group's first attribute) gets no 3D, where the vendor's lets the engine write past them. A group whose reference allocation failed keeps its motion buffer for the next try, because MMZ would refuse the same name again.
- **Registers:** the same set, in the vendor's order (`nr3d_xm8536e.h`, from a trace of its module). Besides the strengths, `0x12370` (8) and `0x12384` (0x30) differ from the XM8521DV200's.

In qemu-bench's `xm8536e`, a test module called `vpss_isp_set_attr()` and `vpss_isp_set_val()` on three groups (3D on at 704x576 with two strength sets, 3D off at 1920x1080), three pictures each, then turned 3D off on one. Against the vendor module, after an MMZ reset, `open_vpss_isp` made the same 1120 register writes in the same order, buffer addresses included, and the same MMZ blocks. The stock NVR application doesn't use VPSS there, so this is the driver's interface, not the application's use of it.
