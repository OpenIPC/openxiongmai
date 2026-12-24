# xm530_mve

`xm530_mve` is the XM530/XM550's H.265 encoder device (an Arm Mali-V550, host protocol 2) at `/dev/mv500`, and builds as `open_mve.ko`. It replaces the vendor `mve_rsrc.ko` (registers, interrupt, scheduler) and `mve_base.ko`, and runs the vendor firmware `hevcenc.fwb` on the engine. Neither vendor module may be loaded beside it: with `mve_rsrc.ko` loaded the registers are taken, and it refuses to load.

It encodes H.265 from NV12 in MMZ. Decoding, other codecs, secure sessions and other kinds of buffers are refused. What else differs from the vendor modules is listed at the top of `xm530_mve.c` and `mve_hw.c`. Suspend is not handled. The first reason for the module is that the vendor module leaks 4 KiB for each open of `/proc/umap/h265` ([OpenIPC/firmware#2956](https://github.com/OpenIPC/firmware/issues/2956)).

```sh
make -C drivers/xm530_mve KDIR=... ARCH=arm CROSS_COMPILE=...
insmod open_mve.ko
```
