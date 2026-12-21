# xm_dvr_vb

`xm_dvr_vb` is the video buffer pools of the XM8520D and XM8521DV200 DVRs, built as `open_vb.ko`. It replaces their vendor `vb.ko` without changes to the modules that use it (vi, vpss, venc, vo, vdec): they take their frame buffers from it and hand them on to each other. Those DVRs' `vb.ko` is an older one than the V200 cameras' (`xm_v200_vb`): one MMZ block per pool, no mode, no freeing.

The modules read and write a buffer's descriptor directly, so its layout is the vendor's:

| word | XM8520D (64 bytes) | XM8521DV200 (72 bytes) |
|------|--------------------|------------------------|
| 0, 1 | the list it is on | the list it is on |
| 2, 3 | the list of every buffer | the list of every buffer |
| 4, 5 | physical address, size | physical address, size |
| 6..8 | stride, width, height | stride, width, height |
| 9 | | set by a put |
| 10 | PTS (64-bit, 10 and 11) | reference count |
| 12..14 | bind id, dev, chn | PTS (12 and 13) |
| 14..16 | | bind id, dev, chn |

Build with `DVR_VB=xm8520d` (the default) or `DVR_VB=xm8521dv200`:

```sh
make -C drivers/xm_dvr_vb KDIR=... ARCH=arm CROSS_COMPILE=... DVR_VB=xm8521dv200
insmod open_vb.ko   # after mmz (open_mmz or the vendor's)
```

Exports: `vb_get_buf(list, size, &buf, ms)`, `vb_put_buf(list, buf)`, `vb_flush_dcache(phys, virt, size)`, on the XM8521DV200 `vb_add_buf_reference(buf)`, and, for the open vdec, `vb_find_buf(addr)`: the descriptor at that address if it is one of the pools' (theirs has no such call; their vdec takes user space's address on trust).

The lists:
- **0, free:** in size order. A get takes the first buffer at least as big as asked for, and counts it out of its pool (`CurCnt`, and `MinCnt` the fewest there were). A put inserts it before the first buffer at least as big.
- **1, 2, 3:** VPSS's, VENC's and var's queues. A get takes the head, a put appends.
- **Waiting:** a get waits forever (`ms < 0`, -512 on a signal), not at all (0, -1 on an empty list) or `ms` milliseconds (-512 if nothing came).
- **References (XM8521DV200):** a get from the free list counts one, `vb_add_buf_reference()` another, and a put to the free list returns the buffer only when the last goes.

`/dev/vb`:

| ioctl | |
|-------|-|
| `0x41044201` | the pools: `{count, {size, count}[32]}` |
| `0x4200` | make them: an MMZ block `vb[size][count]` per pool, of count buffers of size + 0x10 rounded to 32 bytes, each with the "MEMORY BARRIERS" marker in its last 16 bytes; the XM8521DV200's fills the buffers with 0xaa. Making them again frees the blocks made before, when every buffer is back on the free list and no MMZ reset came since they were made (a reset forgot them, and their addresses may be someone else's by then): `open_mmz`'s `mmz_free_named(name, phys, gen)` checks that, and the name at that address, under its lock. The vendor's leaves them in MMZ until a reset, and so does this with an MMZ module without that call, or while a buffer is queued for VPSS, VENC or var. Unloading the module frees them too. |
| `0xc0504202` / `0x40504202` (`0xc0584202` / `0x40584202` on the XM8521DV200) | get and put from user space: `{list, size, a copy of the descriptor, its address, ms}`. A get fills the copy and the address. A put sets stride, width, height, the PTS and the bind (and word 9 on the XM8521DV200) from the copy, then gives the buffer to the list. |

`/proc/umap/vb` lists the pools, every buffer with its marker check (and reference count on the XM8521DV200), and each list.

This driver checks what the vendor's takes on trust, and frees what the vendor's leaks: a put's descriptor address must be one of its buffers (`-EINVAL`), a buffer already on a list is not put on another (-1), and pool sizes that would wrap are refused.

Against the vendor `vb.ko` of the AHB88X04R-LM-V3 and AHB88X08R-LM-V3 boards in qemu-bench, a program setting pools, making them, taking and queueing buffers on every list, waiting on empty lists, and making them again printed the same records and `/proc/umap/vb`, but for the descriptor addresses.
