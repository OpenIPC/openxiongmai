# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_vpss_isp.ko: OpenIPC firmware names the open modules that replace
# vendor blobs open_*, and the module's name is the file's.
obj-m := open_vpss_isp.o
# VPSS_ISP_CHIP=xm8520d: the XM8520D DVR's (an older engine, its own file)
ifeq ($(VPSS_ISP_CHIP),xm8520d)
open_vpss_isp-objs := xm8520d_vpss_isp.o
else
open_vpss_isp-objs := xm_dvr_vpss_isp.o
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD VPSS_ISP_CHIP=$(VPSS_ISP_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
