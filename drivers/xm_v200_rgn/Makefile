# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_rgn.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_rgn.o
# RGN_CHIP=xm232: its own driver (no OSD engine; the encoder draws both
# kinds of region)
ifeq ($(RGN_CHIP),xm232)
open_rgn-objs := xm232_rgn.o
else
open_rgn-objs := xm_v200_rgn.o
endif
# RGN_CHIP=v200 (XM530V200; default), xm533, xm535 (XM535D1/D2/W1),
# xm8521dv200, xm8520d (the DVRs' xm_rgn.ko) or xm232
ifeq ($(RGN_CHIP),xm535)
ccflags-y += -DRGN_CHIP_XM535
endif
ifeq ($(RGN_CHIP),xm533)
ccflags-y += -DRGN_CHIP_XM533
endif
ifeq ($(RGN_CHIP),xm8521dv200)
ccflags-y += -DRGN_CHIP_XM8521DV200
endif
ifeq ($(RGN_CHIP),xm8520d)
ccflags-y += -DRGN_CHIP_XM8520D
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD RGN_CHIP=$(RGN_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
