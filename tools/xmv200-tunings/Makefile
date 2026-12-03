# SPDX-License-Identifier: MIT
# The sensor tunings as the files libxmv200 loads, one per chip family
# (libraries/libxmv200/tunings_fmt.h), made on the build machine:
#
#   make                       every family's file in out/
#   make check                 ... and each loaded back and compared with
#                              its sources
#   make install FAMILY=F DESTDIR=D   F's file to D/usr/share/xmv200/F.bin
L = ../../libraries/libxmv200
HOSTCC ?= cc
OUT ?= out
SRC = xmv200-tunings.c $(L)/tunings.c $(L)/sns_registry.c \
	$(L)/sns_dvp_pairs.c $(wildcard $(L)/sns_*_tuning.c)
FAMILIES = xm530v200 xm533 xm535 xm535w1 xm232

all: $(FAMILIES:%=$(OUT)/%.bin)

xmv200-tunings: $(SRC) $(L)/sns_tuning.h $(L)/tunings_fmt.h $(L)/xmv200.h
	$(HOSTCC) -O1 -Wall -Werror -std=gnu99 -I$(L) -o $@ $(SRC)

$(OUT)/%.bin: xmv200-tunings
	@mkdir -p $(OUT)
	./xmv200-tunings pack $* $@

check: all
	for f in $(FAMILIES); do ./xmv200-tunings check $$f $(OUT)/$$f.bin || exit 1; done

install: $(OUT)/$(FAMILY).bin
	install -m 644 -D $< $(DESTDIR)/usr/share/xmv200/$(FAMILY).bin

clean:
	-rm -rf xmv200-tunings $(OUT)

.PHONY: all check install clean
