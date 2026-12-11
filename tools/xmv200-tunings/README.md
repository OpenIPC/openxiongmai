# xmv200-tunings

libxmv200 does not carry the sensor tunings in its code. They are about 4 MB for all five chip families, and a camera needs only its own family's. It loads them at run time from one file per family, `/usr/share/xmv200/<family>.bin` (`xmv200_tunings_dir()` moves it).

The tunings themselves stay as the generated C in `libraries/libxmv200`:
- `sns_*_tuning.c` and `sns_registry.c`, from `tools/xmv200-capture/gen_all.sh`;
- `sns_dvp_pairs.c`, the tunings taken only beside a DVP sensor.

This tool builds them on the build machine and writes each family's file. The format is in `libraries/libxmv200/tunings_fmt.h`:
- 4-byte-aligned little-endian words;
- pointers become offsets;
- an item repeated across tunings is stored once.

On the camera the file is mapped read-only. Registers, programs and ISP pages are read in place, and only the structs holding pointers are rebuilt (`libraries/libxmv200/tunings.c`).

```sh
make                       # out/<family>.bin for xm530v200 xm533 xm535 xm535w1 xm232
make check                 # each loaded back with libxmv200's loader and compared,
                           # field by field and byte by byte, with its sources
make install FAMILY=xm530v200 DESTDIR=/path/to/target
```

| Family | Tunings | File |
|---|---|---|
| xm530v200 | 45 + 2 DVP pairs | 1.9 MB |
| xm535 (D1, D2) | 26 | 1.2 MB |
| xm533 | 16 | 0.27 MB |
| xm535w1 | 8 | 0.27 MB |
| xm232 | 1 | 0.05 MB |

A new tuning needs nothing here beyond `make`: the file is made from whatever the sources hold.
