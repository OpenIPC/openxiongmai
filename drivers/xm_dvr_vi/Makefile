# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_vi.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_vi.o
open_vi-objs := xm_dvr_vi.o
# VI_CHIP=xm8521dv200 (the default, and so far the only one)
ifeq ($(filter-out xm8521dv200,$(VI_CHIP)),)
ccflags-y += -DVI_XM8521DV200
else
$(error VI_CHIP=$(VI_CHIP): only xm8521dv200)
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD VI_CHIP=$(VI_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
