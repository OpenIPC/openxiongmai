# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_ddr.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_ddr.o
# DDR_CHIP=xm232: the XM232's (a kernel timer, three ports in the PHY glue)
ifeq ($(DDR_CHIP),xm232)
open_ddr-objs := xm232_ddr.o
else
open_ddr-objs := xm_v200_ddr.o
endif
# DDR_CHIP=v200 for the XM530V200 (the counters stopped while read)
ifeq ($(DDR_CHIP),v200)
ccflags-y += -DDDR_V200
endif
# the DVRs: DDR_CHIP=xm8521dv200 (the XM530V200's, its counters at
# 0x2004c000) or xm8520d (the XM530's DDR controller, IRQ 95)
ifeq ($(DDR_CHIP),xm8521dv200)
ccflags-y += -DDDR_V200 -DDDR_XM8521DV200
endif
ifeq ($(DDR_CHIP),xm8520d)
ccflags-y += -DDDR_V200 -DDDR_XM8520D
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD DDR_CHIP=$(DDR_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
