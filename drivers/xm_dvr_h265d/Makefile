# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_h265d.ko: OpenIPC firmware names the open modules that replace
# vendor blobs open_*, and the module's name is the file's.
obj-m := open_h265d.o
# H265D_CHIP=xm8520d: the XM8520D DVR's (NXP's hantrodec generation, one
# file); the default is the XM8521DV200's VC8000D driver
ifeq ($(H265D_CHIP),xm8520d)
open_h265d-objs := xm8520d_hantrodec.o
else
open_h265d-objs := hantro_dec.o hantro_mmu.o hantro_axife.o bidirect_list.o \
	subsys.o vcmd_none.o
endif
ccflags-y += -I$(src)
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD H265D_CHIP=$(H265D_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
