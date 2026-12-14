# xm_dvr_vo

`xm_dvr_vo` is the XM8521DV200 DVR's video output, at `/dev/vo`, and builds as `open_vo.ko`. It replaces the vendor `xm_vo.ko` and exports `vo_get_buf()`, `vo_put_buf()` and `vo_wbc_release_frame()`, through which vi, vpss and vdec (open or vendor) fill the display's channels.

## What it drives

- **Two display devices.** Device 0 drives HDMI, VGA, AHD or CVBS; device 1 drives the second output. `vo_timing.h` holds the output timings: the pixel clock divider, the HDMI PHY, each interface's own timing and the frame. It covers the 18 modes `xm_vo.ko` supports, from 576P50 to 3840x2160_30, and was generated from `xm_vo.ko`'s own register writes.
- **Channels.** Each device has a video layer of 16 channels, each with three NV12 buffers carved from the layer's MMZ block. "Device 2" channels are picture-in-picture channels on device 0, each with its own block. The buffers are DVR vb descriptors (72 bytes) with two words of state after them. `vo_get_buf()` hands out the free one with the oldest pts, and `vo_put_buf(..., 1)` marks it filled. The frame interrupt (IRQ 58 and IRQ 60) moves each channel on to the older of its next two filled buffers.
- **Layers and colour.** Each device also has an image (GUI) layer with its scaler, a 32x32 cursor, and luma, saturation, contrast and hue.
- **HDMI.** With `hdmi=1`, as the DVR's loader passes it, a hot-plug interrupt (IRQ 88) reads both EDID blocks over DDC. The driver keeps the HDMI vendor block's maximum clock and 4K modes, plus the detailed timings, for `/proc/umap/vo` and ioctl `0x824c4f1e`.
- **Write-back (WBC).** It captures a display through its scaler and frame-rate pattern into VB buffers (IRQ 61). Captured frames are queued for user space, passed to a VO channel, or put back.

## ioctls

All take an 80-byte record `{dev, chn, timeout, -, values from word 4}`; the EDID one returns 588 bytes instead.

| ioctl | |
|-------|-|
| `0x4f00` | forget everything |
| `0x40504f01` | a device: background, interface (0x20 HDMI, 4 VGA, 2 AHD, 1 CVBS), sync, the user timing |
| `0x40504f02` | a channel: -, x, y, w, h, -, priority (its buffers) |
| `0x40504f03` / `04` | a channel on / off |
| `0x40504f05` | the video layer: w, h, x, y, display w, h |
| `0x40504f06` / `07` / `08` | the image layer: format, address, w, h, x, y, display w, h, effect; on; off |
| `0x40504f09` / `0a` / `0b` / `0c` | the cursor: format, x, y, w, h, effect; on; off; its picture |
| `0x40504f0d` / `0e` | a channel shown / hidden |
| `0x40504f0f` / `10` | the WBC's source; its attributes (w, h, src fps, dst fps, ...) |
| `0x4f11` / `0x4f12` | the WBC on / off |
| `0x40504f13` / `14` / `15` | the WBC queue's depth; a captured frame; one back |
| `0x40504f16` | the device's channels forgotten |
| `0x40504f17` | where the WBC sends frames (15: a VO channel) |
| `0x40504f18` | a channel's buffers black |
| `0x40504f19` / `1a` | colour of device 0 / 1: luma, saturation, contrast, hue |
| `0x40504f1b` / `1c` | a channel buffer for user space; then shown |
| `0x824c4f1e` | the EDID block |

## Differences from `xm_vo.ko`

- **Video layer:** setting it a second time works. `xm_vo.ko` looks its MMZ block up by an empty name and fails.
- **WBC frame rate:** the 25 → 11 fps pattern has 11 frames. The entry in `xm_vo.ko`'s table sets a bit past the 25th, so it passes 10.
- **Signals:** a signal while waiting for a WBC frame returns `-ERESTARTSYS`. `xm_vo.ko` goes on to take a frame off the empty queue.
- **Locking:** picture-in-picture blocks are allocated and mapped outside the spinlock. `xm_vo.ko` holds the lock while it allocates and maps.

## Tested

In qemu-bench's `xiongmai` DVR machine, with its `xm-vo2` model of the block, under the vendor DVR app with the other open modules:
- **Settings:** the app set up device 0 for HDMI and VGA at 1280x1024_60, with four 640x512 channels from vpss, the image layer and the cursor.
- **Against the vendor module:** `/proc/umap/vo` and the display, HDMI, VGA, CVBS, WBC and routing registers matched `xm_vo.ko`'s. The only differences were the frame counters and which buffer each channel was showing.
- **Stream:** the stream and the snapshot were fine.
- **Not tested:** HDMI hot-plug and EDID (the model's sink stays unplugged), the WBC (the app does not start it) and picture-in-picture.

## XM8520D (`VO_CHIP=xm8520d`)

The XM8520D DVR's `xm_vo.ko` drives an older block. Its own source, `xm8520d_vo.c`, is this driver with these changes:
- **Channels:** 32 channels per device, in windows at +0x1000 + 0x80·n. Each window has three Y/C address pairs at +0xc·b, strides at +0x30..+0x38, x0 x1 y0 y1 at +0x40..+0x4c, "shown" at +0x50 and "on" at +0x54, all written behind the latch at +4.
- **Channel buffers:** a channel's stride is its width rounded up to 32. Its buffers are the XM8520D's 64-byte vb descriptors. There is no picture-in-picture "dev 2".
- **Video layer:** its scaler is two steps at +0x5000 / +0x5004, on at +0x5040.
- **Colour:** each device has its own block at 0x40000 + 0x10000·dev:
  - hue at +0x18.., halved off its middle;
  - luma at +0x1000;
  - saturation at +0x1004, doubled while the hue is off its middle;
  - a 65-point contrast curve at +0x2000 (64 before, one short of the vendor's).
- **Timings:** `vo_timing_xm8520d.h` carries the vendor's set-device timing switch over statement for statement, labels and gotos included (generated from its register writes). It covers the XM8520D's 18 modes, among them three MIPI panels (`sync` 33..35) and USER, which is computed from words 7..18. Its clock dividers are at 0x20000044.
- **Interfaces:** also the MIPI panel (0x80; `lcd=N` is its power GPIO, low while the timing changes) and the BT.1120 pins (0x40).
- **`0x68044f1d`:** the panel's command list, up to 256 DSI packets with delays.
- **Cursor:** pictures up to 4 KiB; in ARGB1555 a 0 pixel is made transparent.
- **WBC:** its scaler takes two plain steps.
- **HDMI:** its pins are mux 0x500..0x50c, and it uses IRQ 107.

Where it differs from `xm_vo.ko`, besides the points above:
- **Frame interrupt:** it compares the PTS of the two buffers it chooses between. `xm_vo.ko` compares buffers 1 and 2, whichever are next.
- **Range checks:** device and channel numbers out of range are refused.

Under the vendor DVR application in qemu-bench's xm8520d (its `xm-vo2` model, layout 1), with the other open modules:
- **Settings:** the app set up device 0 for HDMI and VGA at 1280x1024_60, with the image layer and one full-screen channel.
- **`/proc/umap/vo`:** the same as with `xm_vo.ko`, apart from the frame counters.
- **Registers:** the device, window, timing, layer, colour, HDMI, VGA, CVBS and routing registers were the same. The exception was the shown-buffer indices of channels left over from the app's previous layout.
- **Stream:** H.265 came over RTSP.
- **Not tested:** HDMI hot-plug and EDID (the model's sink stays unplugged), the WBC, the MIPI panel and its command list, and the modes the app did not choose.

## XM8536D (`VO_CHIP=xm8536d`)

The XM8536D NVR's `xm_vo.ko` is the XM8520D's (its code is the AHB88X04R-LM build's, with these changes), so `VO_CHIP=xm8536d` builds `xm8520d_vo.c` with:
- **`hdmi=1` by default:** the vendor's loader loads it with no argument, and its HDMI set-up runs.
- **No BT.1120:** interface 0x40 does nothing.
- **VGA:** without the `0x80018 = 0` write.
- **`0x4c044f1d`:** the panel's command list as 256 entries of 12 bytes `{5 data bytes, type, -, -, delay ms}` and the count (0xc04 bytes). Type 5 is a long packet: four bytes to `+0x56470`, the fifth its length into the header. Type 2 is a short one of the first two bytes. Other types send nothing.

Tested in qemu-bench's `xm8520d` on a flash made from the NBD88X09S-KL's vendor update (its U-Boot, root, user and custom images, and a hardware-ID block for the XM8536D, product 0xF5), under the stock application, against the vendor module: HDMI and VGA at 1280x1024_60 with the GUI; the same 1159 distinct register writes, the first 800 in the same order; `/proc/umap/vo` the same apart from the frame counters. The panel command list is untested.
