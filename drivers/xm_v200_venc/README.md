# xm_v200_venc

`xm_v200_venc` is the V200 series' VENC frame queue (XM530V200, XM533, XM535D1/D2/W1, XM232), `/dev/venc_info`, built as `open_venc.ko`. It replaces the vendor `venc.ko` without changes to what uses it: libxmv200 (`xmv200_frame_get`) or Sofia.

VPSS (or VI) hands the pictures bound to VENC to vb.ko's VENC list. A thread takes them from there and has `rgn.ko` draw the OSD regions on them (`osd_process`). It queues them up to `fifo_depth` (default 4); past that a picture goes back to the free list. The thread waits from the first open of the device until `0x4900`.

| ioctl | |
|-------|-|
| `0xc0284902` | the next picture, waiting up to 2 s: `{VENC chn, phys, width, height, stride, 0, pts lo, pts hi, ...}`, with the buffer's descriptor address at word 8 (word 9 on the XM535, which has a word of the descriptor's own at 8) |
| `0x40284903` | that record back: the picture goes to the free list (only a picture this driver handed out is taken back) |
| `0x4900` | start, with the queue empty |
| `0x41044901` (`0x40c44901` XM533, `0x40c04901` XM535W1) | a channel's settings, shown in `/proc/umap/venc` |
| `0x40104904` | 16 bytes kept |
| `0x40284905` | XM535: the OSD regions composed on a channel's picture (`comp_osd_process`) |

## XM8521DV200 (`VENC_LAYOUT=xm8521dv200`)

The XM8521DV200 DVR's `venc.ko`:
- **Descriptors and records:** it uses its `vb.ko`'s 72-byte descriptors (bind at word 14, PTS at 12). The record is 40 bytes (`0xc0284902` / `0x40284903`), with the descriptor's address at word 8 and the descriptor's word 9 at word 5.
- **OSD:** a picture whose word 9 is 0 has its OSD drawn by the thread (`osd_process`). One whose word 9 is 2 has the channel's regions composited when it is taken (`comp_osd_process`).
- **Settings and status:** `0x40c04901` hands in a channel's 192-byte record, kept whole; a channel above 32 is reported and ignored, with 0. `0x40084904` hands in the encoder thread's count and line.
- **`/proc/umap/venc` and `/proc/umap/h26x`:** printed from those records as the vendor module prints them, with `query_8x8_dec_err_cnt()` (hevc.ko's) as DecFail.

With records whose every word is its own offset, its `venc.ko` and this one printed the same `/proc/umap/venc` and `/proc/umap/h26x`, rotation and type cases included. Under the vendor DVR application (Sofia) in qemu-bench's xm8521dv200, the H.265 stream came over RTSP with `open_venc`.

## XM8520D (`VENC_LAYOUT=xm8520d`)

The XM8520D DVR's `xm_venc.ko`, an older one:
- **Descriptors and records:** its `vb.ko`'s 64-byte descriptors (phys at word 4, width 7, height 8, PTS 10, bind 12, the VENC channel 14). The record is 32 bytes (`0xc0204902` / `0x40204903`): `{chn, phys, width, height, pts lo, pts hi, descriptor, 0}`.
- **OSD:** the thread draws every picture's OSD (`osd_process` with `{width, height, phys, phys}`). There is no compositing by the encoder.
- **Start:** the thread runs whenever the device is open. `0x4900` only empties the queue; the settings stay.
- **Settings:** `0x40b44901`, 180 bytes, kept when word 1 is set. A channel above 32 is reported and ignored. Other commands up to 4 are reported and answered with 0.
- **`/proc/umap/venc` and `/proc/umap/h26x`:** printed from those records as the vendor module prints them. `/proc/umap/venc` takes the type from the byte at offset 20 (1 H.265, 2 H.264, 4 JPEG).

Under the vendor DVR application in qemu-bench's xm8520d, with the other open modules, the eight H.265 and four JPEG channels encoded and streamed over RTSP. `/proc/umap/venc` and `/proc/umap/h26x` had the same rows and fields as with the vendor module.

## XM232

`VENC_LAYOUT=xm232` follows the XM232's `venc.ko`:

- the thread draws nothing: the XM232's rgn.ko has no `osd_process`, and user space has the encoder compose a channel's regions with `0x40104905` `{chn, address, width, height}` (`comp_osd_process`);
- 48-byte records: `0xc0304902` the next picture (waiting up to 2 s), `0xc0304906` without waiting, `0x40304903` back. A record is `{chn, address, chroma address, width, height, stride, 0, 0, pts lo, pts hi, the descriptor's word 10, descriptor}`, the address the descriptor's word 4 (a compressed pool's compressed view) and the chroma at address + stride x (word 10, or the height without it);
- `0x4907` wakes a waiting get, which then returns empty-handed;
- channel settings `0x41a04901`, 416 bytes ending in the version `0x20250902` (refused otherwise).

Like `open_vb`, it has to know vb.ko's buffer descriptors: `VENC_LAYOUT=v200` (XM530V200, XM533), `xm535` or `xm232` at build time. It needs `vb_get_buf`/`vb_put_buf` (open_vb or the vendor's) and `rgn.ko`'s `osd_process` (and `comp_osd_process` on the XM535).

The XM535's `venc.ko` also carries the encoder memory book-keeping, `/dev/venc_mem` and `/proc/umap/venc_mem`, which only the vendor's Sofia uses. It is the XM533's `venc_mem.ko` code unchanged (only its init differs), so `VENC_LAYOUT=xm535` builds `drivers/xm533_venc_mem` into `open_venc.ko` and starts it first, as the vendor module does.

On the XM232, `/proc/umap/venc` and `/proc/umap/h26x` are the vendor's: both print the channel settings user space hands in (`0x41a04901`), the VB FIFO counters, `fifo_depth` and the 16 bytes of `0x40104904` (the encoder thread's status).

```sh
make -C drivers/xm_v200_venc KDIR=... ARCH=arm CROSS_COMPILE=... VENC_LAYOUT=xm535
insmod open_venc.ko   # after vb and rgn
```

A picture whose record cannot be copied out goes back to VB instead of staying held.
