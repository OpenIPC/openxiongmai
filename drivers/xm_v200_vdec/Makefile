# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_vdec.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_vdec.o
open_vdec-objs := xm_v200_vdec.o
# VDEC_CHIP=xm8521dv200: the XM8521DV200 DVR's vdec.ko
ifeq ($(VDEC_CHIP),xm8521dv200)
ccflags-y += -DVDEC_XM8521DV200
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD VDEC_CHIP=$(VDEC_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
