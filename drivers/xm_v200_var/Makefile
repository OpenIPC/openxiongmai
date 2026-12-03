# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_var.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_var.o
open_var-objs := xm_v200_var.o
# VAR_CHIP=xm8520d: the XM8520D DVR's xm_var.ko (IRQ 118)
ifeq ($(VAR_CHIP),xm8520d)
ccflags-y += -DVAR_XM8520D
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD VAR_CHIP=$(VAR_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
