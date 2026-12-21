# xm8536e_vo

`xm8536e_vo` is the XM8536E's video output, at `/dev/vo`, and builds as `open_vo.ko`. It replaces the vendor `xm_vo.ko` (loaded `hdmi=1`). Like that module, it exports `vo_get_buf()`/`vo_put_buf()`, through which `xm_vpss.ko` and `xm_vdec.ko` fill the display's channels.

It is `xm530v200_vo` grown to the NVR chip:
- two display devices (device 1's registers 0x20000 on from device 0's) of 16 channels each, and picture-in-picture channels (`dev` 2) with their own MMZ block `vo_pip_chn[n]`;
- outputs: HDMI with its PHY and EDID, VGA, and AHD/CVBS;
- a write-back path that captures a display into vb buffers;
- two CSCs, and an 80-byte ioctl record.

| | |
|-|-|
| registers | 0x31000000, 0x90000 |
| IRQ 58 / 60 | device 0 / 1 frame: status +0x4044 (+0x24044), cleared by writing 0. Only device 0's interrupt is enabled (+0x4040), as `xm_vo.ko` does |
| IRQ 61 | write-back done: +0x7104C, cleared by writing 0 |
| IRQ 88 | HDMI: +0x45320 bit 1 hot plug (bit 7 a sink there), +0x45304 bit 2 the DDC read done |

The ioctls take `{dev, chn, ms, -, a[12]}`:

| ioctl | |
|-------|-|
| `0x4f00` | forget everything |
| `0x4f11` / `0x4f12` | write-back on / off (off waits up to 240 ms for its buffers) |
| `0x40504f01` | the device: a0 background, a1 interface (0x20 HDMI, 4 VGA, 2 AHD, 1 CVBS), a2 sync (`vo_sync_name[]`, 1000 user timing), a3.. the user timing |
| `0x40504f02` | a channel: a1 x, a2 y, a3 width (the stride is it rounded to 16), a4 height, a6 priority |
| `0x40504f03` / `04` | a channel on / off (off frees a picture-in-picture channel's block) |
| `0x40504f05` | the video layer: width, height, x, y, display width, height |
| `0x40504f06` / `07` / `08` | the image layer: format, address, size, position, effect; on; off. A line is at most 4096 bytes (2048 pixels of ARGB1555, 1024 of ARGB8888); a wider layer is refused |
| `0x40504f09` / `0a` / `0b` / `0c` | the cursor: position, size, effect; on; off; its picture |
| `0x40504f0d` / `0e` | a channel shown / hidden (the strobe at +0 is polled up to 120 ms until it clears) |
| `0x40504f0f` / `10` | write-back: its source (bit 1 the device); size, frame rate in and out |
| `0x40504f13` / `14` / `15` / `17` | write-back: frames kept for user space; the next one (ms); give it back; the module its frames go on to |
| `0x40504f16` | the layer's channels forgotten |
| `0x40504f18` | a channel's buffers black |
| `0x40504f19` / `1a` | colour of CSC 0 / 1: luma, saturation, contrast, hue (0..100, 50 neutral) |
| `0x40504f1b` / `1c` | a channel buffer for user space; then shown |
| `0x824c4f1e` | the 0x24c-byte EDID record: the two blocks, the HDMI VSDB's max clock and 4K formats, the detailed timings, plugged |

Module parameters as `xm_vo.ko`'s: `hdmi`, `lcd` (unused, as there), `pllclk`, `mergecsc`.

## Display timings

`vo_modes.h` holds what `xm_vo.ko`'s `set_pub_attr` writes for each sync it knows: the display PLL's divider (system controller +0x4C, bits 5:0 for device 0, 13:8 for device 1), then blocks of writes, each applied when the interface has one of its bits. It was generated from the vendor module: Ghidra's decompilation of `set_pub_attr` was replayed on the build machine for every sync, device and interface bit, and the sequences were split into blocks, which reproduce the replay for every combination tried. The syncs it knows: 1080P25/30/50/60, 720P60/30/50(as 960H_NTSC's slot)/25, 576P50, 480P60, 800x600 to 1680x1050, 2560x1440_30/60, 2560x1600_60, 3840x2160_30/15, 1024x600_60. 4K60 and the others in `vo_sync_name[]` are not among them, in `xm_vo.ko` either.

After the timing it waits up to 120 ms for the HDMI PHY's two PLLs to lock (+0x456A4 and +0x456BC, bit 0). As `xm_vo.ko` does, it only logs `vo: set_pub_attr timeout` if they do not, then carries on. Then come 300 ms of PHY steps.

## Differences from `xm_vo.ko`

- The frame interrupt compares the pts of the two buffers after the one shown, as `xm530v200_vo` does.
- Setting the video layer a second time works (`xm_vo.ko` looks up its block by an empty name and fails).
- Blacking a picture-in-picture channel blacks its three buffers (`xm_vo.ko` blacks the second three times).
- A write-back frame given back (`0x40504f15`) must be one handed out; `xm_vo.ko` takes any address.
- The EDID reads run from a timer, as in `xm_vo.ko`; the CEA parser checks its bounds.
- The `/proc/umap/vo` layout follows `xm_vo.ko`'s headings, not its every column.
- An image layer wider than its 4096-byte line is refused. `xm_vo.ko` takes it, and the screen shows each line's end wrapped to the left and its start lost.

On hardware (an XM8536E NVR with OpenIPC's `xm8536e_lite`, the monitor watched by a camera): the image layer reads at most 4096 bytes a line. ARGB8888 at 1024 pixels shows as drawn, at 1152 and 1280 it does not; ARGB1555 at 1280 does (alpha1 `+0x40` set, or every pixel is transparent). No register in the image, scaler or display blocks, nor any that `xm_vo.ko` writes, moves that limit. An ARGB8888 layer of 1024 pixels scaled to 1280 shows as drawn. A thin vertical seam where the layer's reads meet moves with `+0x08`, the read burst.

Tested in qemu-bench's `xm8536e` (not on hardware):
- In place of the vendor module under the stock DVR application (NBD88X16S-KL-V3 flash): the same console, GUI and wizard, and live view of an IP camera decoding (vdec 949 against 987 frames, 14 fps both).
- In OpenIPC's `xm8536e_lite` firmware: loaded, unloaded and loaded again by `load_xiongmai` with the other open modules, with no errors.
