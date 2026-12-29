# xm_v200_nn

`xm_v200_nn` is the V200 series' CNN accelerator, at `/dev/nn`, and builds as `open_nn.ko`. It replaces the vendor `nn.ko`. The vendor's detection libraries build the network's command lists in MMZ and hand the accelerator one command at a time; the driver queues the commands (`config_list_num=` of them), starts the next on the accelerator's interrupt, and lets user space wait for its own.

| ioctl | |
|-------|-|
| `0x80186300` | XM530V200: submit a command, 6 words, the last its handle |
| `0x80246300` | XM533, XM535: submit a command, 9 words, the last its handle |
| `0xc0046301` | `{wait, handle, done}`: done once the handle's command has finished; with `wait` set, wait for it (50 s on the XM530V200, 5 s on the XM533, 100 s on the XM535) and reset the accelerator if it never finishes |
| `0xc0046302` | drop every queued command (the XM533's `nn.ko` ignores it) |

The accelerator is at 0x21200000 on the XM530V200 and 0x21500000 on the others, IRQ 75; `/proc/umap/cnn` shows its first registers. Build with `NN_CHIP=v200` (XM530V200), `xm533` or `xm535` (XM535D1/D2/W1). The XM533's driver tells waiters apart by process as well as handle.

Unlike `nn.ko`, the driver starts one queued command per interrupt (`nn.ko` starts every queued one, each over the last), works without the reset ioctl first (the XM530V200's and XM535's `nn.ko` oops on a submit before it), and a query without `wait` on the XM533 no longer leaves a waiter behind (the XM533's `nn.ko` locks up on the next interrupt).

## User space

`libraries/libxmv200/nn.c` (`xmv200_nn_*` in `xmv200.h`) runs a network compiled for the accelerator, a `.dpu` file (magic `XMV1`), on this driver. The file is the accelerator's program: per layer a 176-byte register image (then the int16 biases, and a sigmoid's int16 table) and the int8 weights, with every tensor's place in one work area decided by the vendor's compiler. The library loads it into MMZ as it is, writes each layer's input, output and weight addresses into its register image (+16, +75 and +40; an element-wise add takes its inputs at +120 and +136 and its output at +152), and submits each run of consecutive accelerator layers as one command: `0x1034, 5, layers | first image's length / 16 << 8, its bias length / 16, the first image's address, handle`. The layers between those runs that the accelerator has no operation for (the vendor's grouped transposed convolution and crop; and op codes 200-204, which `tools/xmdpu` writes: nearest upsampling, max pooling, slices of rows or columns, zero padding, average pooling) and the input's conversion to int8 run on the CPU.

`tools/xmv200-nn` runs one on a picture. On the XM530V200 the vendor's person detector (`pd_s_d1_xmdpu1_0.dpu`, 3x240x640, planes B, G, R) takes about 80 ms a picture, four commands, with the same outputs every run. The work area and the outputs are cached, flushed around the CPU's use of them (`xmv200_mmz_flush()`, open_mmz's flush); where `mmz.ko` has no flush they are uncached, and a picture takes about 90 ms and most of the CPU time goes on bus accesses.

The XM535's networks are `XMV3` files, which the same library runs through the 9-word command. The layout is XMV1's; the tensors are uint8 with a zero point and a scale, a register image is 336 bytes, then int32 biases and int16 PReLU slopes or a sigmoid's table, and the first layer reads an NV12 picture itself (`xmv200_nn_input_nv12()`), so there is no conversion on the CPU. The addresses: +16, +40 and +75 as above; the first layer's picture at +178 (Y) and +184 (UV); an add's inputs at +232 and +248 and its output at +264; a layer that convolves one input and adds another takes the first at +16, the second at both +232 and +248, and its output at both +75 and +264. The command: `0x101034, 5, first image's length / 16 << 8, layers, its slope or table blocks << 8 | its bias blocks (of 16 bytes), the first image's address, 0, 0, handle`.

For the X6E-WEQ's person detector (`pd_s_d1_xmdpu1_1.dpu`, 640x224) the library writes the same register images as the vendor's application left in memory, byte for byte, and the command's registers read back the same. It takes 1872 KB of MMZ: the file 388, the work area 1264, the picture 212, the outputs 8. On an X6E-WEQ (XM535D1) it finds both people in the test picture, scores 0.99 and 0.97, nothing in a black one, and takes 30.4 ms a run. Its boxes are `exp(v) * 16` pixels from the cell's centre, one scale of 14x40. A file for the other chip does not load: the driver answers a command of the wrong length with success and runs nothing.
