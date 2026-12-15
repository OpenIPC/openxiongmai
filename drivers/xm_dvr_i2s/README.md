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
- **ioctl `0x40044101` {0..100}:** on `ao`, the codec's volume (0 mutes); on `hdmi`, mute (0) or not. (`0x40045801` before: not the vendor module's number, so that call failed.)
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


## XM8536D (`I2S_CHIP=xm8536d`)

The XM8536D NVR's `xm_i2s.ko` is the XM8520D's without the pin at 0x44 (it sets 0x48 and 0x4c). Tested with the XM8536D's `open_i2c` and `open_vi` as described in `xm_v200_i2c`'s README: the same writes as the vendor modules, and `/proc/umap/audio` counting the same events.

## XM8536E (`I2S_CHIP=xm8536e`, and `xm_dvr_i2s_ext`)

The XM8536E NVR's loader picks one of two modules by a board strap (pads 0x100 and 0x164 reading back 0x3010):

**`I2S_CHIP=xm8536e`**, its `xm_i2s.ko` (the internal codec): the XM8521DV200's module without the 0x10064000 block and `ao1`, so eleven devices, and:
- the HDMI audio at 0x31045000;
- its pins at 0x208, 0x20c and 0x230;
- the codec's playback gain through 0xc98 = 1, 0xc9c = 0x40000 and 0x834 = the gain, 0..7 (`codec_set_dac_gain()`), at load (3) and from the volume ioctl.

**[`xm_dvr_i2s_ext`](../xm_dvr_i2s_ext/)**, its `xm_i2s_ext.ko` (built from this source as `open_i2s_ext.ko`, in a directory of its own so an image can carry both), for the boards with an ES8311 codec on I2C bus 3 at 0x18 (through `open_i2c`'s `i2c_write()`, `I2C_CHIP=xm8521dv200`). Twelve devices, as the XM8521DV200's, but:

| block | IRQ | device | what |
|---|---|---|---|
| 0x10063000 | 94 | `ai`, `ao` | the ES8311's I2S, 160 samples an interrupt; capture kept only while `ai` is open |
| 0x10064000 | 47 | `ao1` | playback |
| 0x10065000 | 48 | `hdmi` | HDMI playback, the HDMI audio at 0x31045000 |
| 0x10066000, 0x10067000 | | | the internal codec's blocks, set up for 8 kHz, with no interrupt |

- **Clocks:** the codec clock dividers are bytes of SYS +0x64: bits 7:0 the ES8311's, 15:8 capture, 23:16 playback. `ai_rate=` (8000; 16000; 32000) sets the first two and `ao_rate=` the third, as the vendor's: ai and ao share the ES8311's block, so both run at `ai_rate`, and `ao_rate` reaches only the internal codec, which has no device here. `alc=` is taken and not used, as the vendor's.
- **The ES8311:** its 32 register writes at load, in the vendor's order. The internal codec is set up too, as the vendor's does.
- **ioctl `0x40044101` {0..100}:** on `ai`, the ES8311's ADC volume (register 0x17; 0 is refused); on `ao`, its DAC volume (0x32); on `hdmi`, the mute.
- **`/proc/umap/audio`:** as the XM8521DV200's; `ai`'s FIFO-full count rises only when less than 40 bytes fit, as the vendor's.

Tested in qemu-bench's `xm8536e`, on the NVR's flash (NBD88X16S-KL-V3) under the stock application, each against the vendor module with `open_i2c` in place of `xm_i2c.ko`:
- `xm_dvr_i2s_ext` (what the strap picks there): the same 480 writes to the I2S blocks, the codec, SYS +0x64, the HDMI audio and I2C bus 3 (the ES8311's registers), in the same order; `/proc/umap/audio` counting the same events.
- `xm8536e`, with the loader's strap check forced to the internal codec: the same first 800 writes, the same counters.
