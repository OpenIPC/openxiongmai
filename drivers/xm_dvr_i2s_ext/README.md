# xm_dvr_i2s_ext

The XM8536E NVR's `xm_i2s_ext.ko`, built as `open_i2s_ext.ko`, for its boards with an ES8311 codec. It compiles [`xm_dvr_i2s`](../xm_dvr_i2s/)'s source with `I2S_XM8536E_EXT`. What it does, and how it was tested, is in that README under "XM8536E".

It is a directory of its own so that an image can carry it beside `xm_dvr_i2s`'s `open_i2s.ko` (the internal codec's), built from one tree in one pass; the XM8536E's loader picks one of them by the board strap.

```sh
make KDIR=/path/to/linux ARCH=arm CROSS_COMPILE=arm-...-
```
