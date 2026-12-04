# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_vo.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_vo.o
# VO_CHIP=xm8520d: the XM8520D DVR's (an older block, its own file); the
# default is the XM8521DV200's
ifeq ($(VO_CHIP),xm8520d)
open_vo-objs := xm8520d_vo.o
else
open_vo-objs := xm_dvr_vo.o
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD VO_CHIP=$(VO_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
