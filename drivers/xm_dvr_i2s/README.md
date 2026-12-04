# xm_dvr_i2s

`xm_dvr_i2s` is the XM8521DV200 DVR's (and, with `I2S_CHIP=xm8520d`, the XM8520D's) audio and builds as `open_i2s.ko`. It replaces its `xm_i2s.ko`. The camera chips' audio is a different driver, `xm_v200_i2s`.

It has five I2S blocks, at 0x10063000 + 0x1000·n:

| block | IRQ | device (minor) | what |
|---|---|---|---|
| 0x10063000 | 94 | `ai0`..`ai7` (100..107) | the AHD receivers' capture: eight channels interleaved, 960 samples an interrupt |
| 0x10064000 | 47 | `ao1` (111) | playback |
| 0x10065000 | 48 | `hdmi` (110) | HDMI playback, with the HDMI audio at 0x31040000 |
| 0x10066000 | 49 | `ai` (108) | the codec's capture |
| 0x10067000 | 95 | `ao` (109) | the codec's playback |

How it works:
- **Blocks:** the four single-device blocks move 160 16-bit samples an interrupt.
- **Reading and writing:** every device has a 3200-byte FIFO. `read()` takes from it and `write()` puts into it, and both wait unless `O_NONBLOCK`. A camera channel's FIFO is only filled while that channel is open.
- **Codec (0x10068000):** set up at load for `rate=` (8000, the default; 16000; 32000) and 16 bits. `codec_ai_init()` and `codec_ao_init()` are exported, as the vendor module exports them.
- **ioctl `0x40045801` {0..100}:** on `ao`, the codec's volume (0 mutes); on `hdmi`, mute (0) or not.
- **`gpio=N`:** drives that pin high while `ao` is open, for a speaker amplifier.
- **`/proc/umap/audio`:** shows the blocks' counters, laid out as the vendor's.

Differences from the vendor module:
- An interrupt for a direction a block has no device for is not counted. The vendor module counts it into memory outside its tables.
- `read()` copies only the bytes it took.
- The ioctl reads its argument with `get_user()`.

In qemu, under the vendor DVR app, this module and the vendor's left the same I2S and codec registers. The capture and the HDMI and `ao1` playback ran with the same counters.

## XM8520D (`I2S_CHIP=xm8520d`)

The XM8520D DVR's `xm_i2s.ko` has three blocks, from 0x10065000:

| Block | IRQ | | Devices |
|-------|-----|-|---------|
| 0x10065000 | 47 | the AHD receivers' capture, eight channels interleaved, 960 samples an interrupt | `ai0`..`ai7` |
| 0x10066000 | 48 | HDMI playback, 480 samples an interrupt, with the HDMI audio at 0x31045000 | `hdmi` |
| 0x10067000 | 49 | the codec's capture and playback, 160 samples | `ai`, `ao` |

There is no `ao1`, so eleven devices. The codec is `acodec.ko`'s (`open_acodec`, `ACODEC_CHIP=xm530`); this module only mutes it. ioctls on `ao` and `hdmi`:
- **`0x40044103 {on}`:** on `ao`, 0 mutes the codec's output (register 0x98) and anything else unmutes it. On `hdmi` it sets or clears bit 1 of the HDMI audio's +0x14.
- **`0x80044104`:** reads that back.
- **Other commands:** taken, answered with 0.

`gpio=N` is driven low at load and high while `ao` is open.

Under the vendor DVR application in qemu-bench's xm8520d, with the other open modules, `/proc/umap/audio` counted the same kinds of events with this module as with the vendor's. The blocks' and the HDMI audio's registers were the same.

