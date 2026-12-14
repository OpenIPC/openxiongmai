# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_vi.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_vi.o
# VI_CHIP=xm8521dv200 (the default), xm8520d (an older block, its own
# file) or xm8536d (the NVR's stub)
ifeq ($(VI_CHIP),xm8520d)
open_vi-objs := xm8520d_vi.o
else ifeq ($(VI_CHIP),xm8536d)
# the XM8536D NVR's: a stub, as its vendor's (no video input)
open_vi-objs := xm8536d_vi.o
else ifeq ($(filter-out xm8521dv200,$(VI_CHIP)),)
open_vi-objs := xm_dvr_vi.o
ccflags-y += -DVI_XM8521DV200
else
$(error VI_CHIP=$(VI_CHIP): xm8521dv200, xm8520d or xm8536d)
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD VI_CHIP=$(VI_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
