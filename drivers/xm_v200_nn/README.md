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
