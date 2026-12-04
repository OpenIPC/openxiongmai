# xmdpu

Tools for the V200 series' CNN accelerator (XM530V200), whose networks are
`.dpu` files (XMV1) that `libraries/libxmv200/nn.c` runs.

| file | |
|---|---|
| `xmv1.py` | reads and writes XMV1 files (a file read and written back is the same bytes) |
| `desc.py` | writes one layer's register image (176 bytes, biases, table) from its parameters |
| `sim.py` | what a layer computes, bit for bit as the chip does |
| `probe.py` | runs layers on a camera (one-segment XMV1 files through `tools/xmv200-nn` over NFS) |
| `test_vendor.py` | `desc.py` against a vendor-compiled file: every register image rebuilt from its layer's parameters |

## What the chip computes (measured on the XM530V200)

- Convolution 1x1 and 3x3, stride 1 and 2, up to 512 input and output channels, inputs up to 640 wide: `out = sat8(relu?(round(acc + bias, s)))`. The int16 bias is stored at the accumulator's fixed point (`fl_in + fl_w`) and added as it is; the shift `s` rounds half up. **The accumulator saturates at int16**, so a layer's fixed points must keep it in range.
- Element-wise add: `x0 + (x1 << d)`, shifted.
- Max pooling after a convolution, kernel 2 or 3, stride 1 to 3. Kernels 4 and 5 are not applied.
- Table layers: the accumulator shifted by `b` (rounding half up) indexes a 4096-entry int16 table carried in the register image, whose value is shifted by `s` (rounding half up). The vendor's sigmoid is one table; a LeakyReLU is another (`t[n] = round(16 * leaky(n - 2048))`, `b = fl_acc - fl_out`, `s = 4`). A later layer of the same command reuses the table.

Weights are int8, `[oc/16][ic][oc pair][kh][oc in pair][kw]` (1x1: `[oc/16][ic/3][oc pair][oc in pair][ic % 3]`).
