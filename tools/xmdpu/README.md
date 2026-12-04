# xmdpu

Tools for the V200 series' CNN accelerator (XM530V200), whose networks are
`.dpu` files (XMV1) that `libraries/libxmv200/nn.c` runs: a compiler from
ONNX, and a simulator that computes what the chip does, bit for bit.

| file | |
|---|---|
| `compile.py` | an ONNX network to a `.dpu`: `compile.py model.onnx calibration-pictures/ out.dpu` |
| `ir.py` | the ONNX operations the compiler takes, and FP32 statistics from calibration pictures |
| `desc.py` | writes one layer's register image (176 bytes, biases, table) from its parameters |
| `xmv1.py` | reads and writes XMV1 files (a file read and written back is the same bytes) |
| `sim.py` | what a layer, and a whole `.dpu` as `nn.c` runs it, computes, bit for bit as the chip does |
| `evaluate.py` | a compiled YOLOv8 against its FP32 ONNX: outputs' cosine, detections matched |
| `probe.py` | runs layers on a camera (XMV1 files through `tools/xmv200-nn` over NFS), with a canary |
| `test_vendor.py` | `desc.py` against a vendor-compiled file: every register image rebuilt from its layer's parameters |
| `test_compile.py` | a small network with every operation, compiled, loaded (`host_check.c`) and simulated |

OpenIPC/xmdpu-models builds its released networks with this.

## What the compiler takes

On the accelerator: convolutions 1x1 and 3x3, stride 1 or 2, depthwise
ones too, with no activation, ReLU, LeakyReLU or the sigmoid; element-wise
adds. On the CPU (`nn.c`'s own operations, numbered from 200): max
pooling, nearest upsampling, slices of rows or of columns with a step, zero
padding, average pooling without padding. A concat is layout: its inputs
are written side by side in the work area.

| op | CPU operation | parameters |
|---|---|---|
| 200 | nearest upsample | factor |
| 201 | max pool, padding never wins | k, s, pad |
| 202 | slice of rows (axis 2) or columns (axis 3) | axis, start, step |
| 203 | zero padding | top, left (the size gives the rest) |
| 204 | average pool, rounded half up | kh, kw, sh, sw |

Quantisation is per tensor, power-of-two fixed points (one shift a layer):
each tensor's the one with the least squared error on the calibration
pictures, each layer's weights likewise within what the int16 accumulator
holds, and biases corrected for the error the rounded weights add on
average. `--input-norm MEAN,STD` says what the network takes, `(pixel -
MEAN) / STD`; the runtime subtracts the mean, and the first convolutions
have `1/STD` folded in, so a zero pad is the mean as in FP32.

## What the chip computes (measured on the XM530V200)

- Convolution 1x1 and 3x3, stride 1 and 2, inputs up to 640 wide: `out = sat8(relu?(round(acc + bias, s)))`. The int16 bias is stored at the accumulator's fixed point (`fl_in + fl_w`) and added as it is; the shift `s` rounds half up. **The accumulator saturates at int16**, so a layer's fixed points must keep it in range.
- Up to 768 channels in and out of a layer are exact; 1344 out came out wrong, and 2496 in hung it.
- Depthwise convolutions (one channel in and out a group), 3x3 at stride 1 and 2, up to 192 channels and 128x208 measured: each group's weights laid out as a one-in, one-out layer of its own, its output padded to a pair (rows of `kw` weights, then `kw` zeros). The group count is one byte.
- Element-wise add: `x0 + (x1 << d)`, shifted. **The ReLU flag is not applied to an add.**
- Max pooling after a convolution, kernel 2 or 3, stride 1 to 3. Kernels 4 and 5 are not applied.
- Table layers: the accumulator shifted by `b` (rounding half up) indexes a 4096-entry int16 table carried in the register image, whose value is shifted by `s` (rounding half up). The vendor's sigmoid is one table; a LeakyReLU is another (`t[n] = round(16 * leaky(n - 2048))`, `b = fl_acc - fl_out`, `s = 4`). A later layer of the same command reuses the table.
- **Kernels and strides are square.** Stride (2, 1), 1x13 and 5x5 kernels, with either nibble order and several weight layouts, never came out right, and some hung the accelerator (`cnn wait for timeout`) or left it computing wrong for every model after until a reboot. `probe.py`'s canary, a known model run after each probe, is how to tell a probe's own result from the damage of one before it.

Weights are int8, `[oc/16][ic][oc pair][kh][oc in pair][kw]` (1x1: `[oc/16][ic/3][oc pair][oc in pair][ic % 3]`).
