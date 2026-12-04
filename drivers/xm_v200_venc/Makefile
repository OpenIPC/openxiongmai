# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_venc.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_venc.o
open_venc-objs := xm_v200_venc.o
# VENC_LAYOUT=v200 (XM530V200, XM533; default), xm535 (XM535D1/D2/W1) or xm232:
# vb.ko's buffer descriptors, as open_vb's VB_LAYOUT
ifeq ($(VENC_LAYOUT),xm535)
ccflags-y += -DVENC_LAYOUT_XM535
endif
ifeq ($(VENC_LAYOUT),xm232)
ccflags-y += -DVENC_LAYOUT_XM232
endif
# the XM8521DV200 DVR's venc.ko
ifeq ($(VENC_LAYOUT),xm8521dv200)
ccflags-y += -DVENC_LAYOUT_XM8521DV200
endif
# the XM8520D DVR's xm_venc.ko
ifeq ($(VENC_LAYOUT),xm8520d)
ccflags-y += -DVENC_LAYOUT_XM8520D
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD VENC_LAYOUT=$(VENC_LAYOUT) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
