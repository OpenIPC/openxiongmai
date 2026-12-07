# xm_hevc

`xm_hevc` is the H.265 encoder engine of the V200 series (XM530V200, XM533, XM535D1/D2/W1, XM232), built as `open_hevc.ko`. It replaces the vendor `hevc.ko` without changes to what uses it: `/dev/h265`, the same ioctls and records.

User space works out every register of a picture itself (libxmv200's `venc.c`, or Sofia). The driver runs the jobs:

| ioctl | |
|-------|-|
| `0x4803` / `0x4804` | take and give back the engine (a closing holder gives it back too) |
| `0x40044806` | reset, with the engine's key: `0x10002` (v3), `0x04000000` (v1) |
| job | a list of `{value, write}` pairs, entry n for the register at 4n; the entries with write set are kept, written, and the engine started |
| wait | sleeps until the picture is done and gives the job's record back, its word 11 the bytes written; after a failed picture every wait fails until a reset, as the vendor's |

The two engines (`layout=`, or `HEVC_LAYOUT=` at build time):

| | v3 (XM530V200, XM533) | v1 (XM535D1/D2/W1) |
|-|-|-|
| job / wait | `0x40384805` (56 bytes, list at word 13) / `0xc0344802` | `0x40484805` (72 bytes, list at word 17) / `0xc0444802` |
| list | 189 entries; 2..188 written, but 10..12 | 350 entries; 2..349 written |
| start | register 1 | register 0 |
| status, length | `0x58`, `0x1d8` | `0x74`, `0xf8` |
| reset | the engine's reset in the clock block (`0x20000120`): 5, then 7 | halt and wait, then 6, then 7 |

v1 jobs can also run in line mode (word 13 the line count, mode 1 in word 14: the line block at `0x21010000` paces the engine with the capture) or go on into a next output buffer when one fills (mode 4, words 15 and 16), as the vendor's do.

## XM8521DV200 (`HEVC_LAYOUT=xm8521dv200`)

The XM8521DV200 DVR's `hevc.ko` drives the v3 engine with these differences:
- **Records:** jobs are 84 bytes (`0x40544805`, the list at word 20), and the wait gives back 80 bytes (`0xc0504802`).
- **Reset:** a plain `0x4806`, no key, held 100 us.
- **The block at `0x21010000`:** each job sets it up. If word 16 is clear, it is switched off (`+0x00` 1). If word 16 is set, it is configured from the base address in word 13 and the picture size in words 14 and 15 (`+0x20..+0x48`).
- **Failures:** a picture whose `+0x1000c` reads non-zero then fails, and is counted.
- **Exports:** `query_8x8_dec_err_cnt()` and `clear_8x8_dec_err_cnt()` read and clear that count; its `venc.ko` imports them.

Under the vendor DVR application (Sofia) in qemu-bench's xm8521dv200, on the OpenIPC kernel, the H.265 stream came over RTSP with `open_hevc` in place of `hevc.ko`.

## XM8536E (`HEVC_LAYOUT=xm8536e`)

The XM8536E NVR's `hevc.ko` is the XM8521DV200's records, reset and block with these differences:
- **The block at `0x21010000`:** with word 16 clear, only `+0x00` 1 and `+0x04` 0 are written. With it set, `+0x10` is 1, not 0.
- **Block errors:** a picture whose `+0x1000c` reads non-zero is counted (`query_8x8_dec_err_cnt()`) and logged, but doesn't fail.
- **A picture that ends in status 1 without an earlier status 2:** the engine is reset. The vendor's then wakes nobody, so its wait sleeps until a signal, and it forgets the registers jobs had set. This one fails the wait instead (-1, once; the next job clears it) and writes those registers again with the next job.
- **`+0x054`:** handled only when both bits are set.
- **More than 10 interrupts without a picture:** besides the log line, they clear the engine's interrupts and stop it (`+0x028`/`+0x02c`/`+0x030` 3, `+0x004` 0). Here that also fails the running job's wait, where the vendor's sleeps on. Each job starts its own count and its own status-2 flag.

In qemu-bench's `xm8536e` (the stock NVR application never uses the encoder there), a test client ran three 64x64 jobs (block off, on, off; I and P) through the vendor `hevc.ko` and through `open_hevc`. The register writes were the same, apart from where the interrupt for the model's block landed in the first job, and so were the results and stream lengths. The reset path above was not reached.

## XM232

The XM232's engine (H.264, H.265 and JPEG snapshots, SPI 24) has its own driver, `xm232_hevc.c`, built with `HEVC_LAYOUT=xm232`:

| | |
|-|-|
| job / wait | `0x40784805` (120 bytes: word 0 the channel, 4 the line count for line mode, 5 the work type, 29 the list) / `0xc0744802` (the first 29 words back, word 18 the stream's bytes, 26 the JPEG snapshot's) |
| list | 402 entries; 2..401 written; 1 to register 0 starts it |
| reset | key `0x5000508`: halt and wait, then the engine's own reset at `0x21f00000` (at load: the clock block's, `0x20000120`) |
| status | `+0xa0` aux halt, `+0xa4` errors, `+0xb0` begun, `+0xb4` halted, `+0xb8` end (2 done), each written back to `+0x10`..`+0x28`; lengths `+0x174` and `+0x614` |

With `joint_sensor_num` (2 on the X6S-WEQ-H: two sensors spliced into one picture), line mode splits the picture's lines between the sensors in the line block (`+0x90`..`+0x98`), and giving the engine back sets them up again. Work type 4 goes on into the next output buffers when one fills, adding up both lengths. An error (`+0xa4`, an aux halt, the line block's `+0xa8`) stops the engine and the line block and fails every wait until a reset.

```sh
make -C drivers/xm_hevc KDIR=... ARCH=arm CROSS_COMPILE=... HEVC_LAYOUT=v1
insmod open_hevc.ko
```

Only the client holding the engine can unlock it (`-EPERM` otherwise), so a stray unlock cannot let two encoders in.
