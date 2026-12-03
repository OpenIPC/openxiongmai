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
