# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_vb.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_vb.o
open_vb-objs := xm_dvr_vb.o
# DVR_VB=xm8520d (default) or xm8521dv200
ifeq ($(DVR_VB),xm8521dv200)
ccflags-y += -DDVR_VB_XM8521DV200
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD DVR_VB=$(DVR_VB) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
