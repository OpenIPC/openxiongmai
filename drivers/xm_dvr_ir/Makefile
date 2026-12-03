# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_xm_ir.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_xm_ir.o
open_xm_ir-objs := xm_dvr_ir.o
# IR_CHIP=xm8520d (default) or xm8521dv200
ifeq ($(IR_CHIP),xm8521dv200)
ccflags-y += -DIR_XM8521DV200
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD IR_CHIP=$(IR_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
