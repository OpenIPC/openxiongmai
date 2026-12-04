# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_rtc.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_rtc.o
open_rtc-objs := xm_v200_rtc.o
# RTC_CHIP=xm8520d or xm8521dv200: the DVRs' xm_rtc.ko
ifeq ($(RTC_CHIP),xm8520d)
ccflags-y += -DRTC_XM8520D
endif
ifeq ($(RTC_CHIP),xm8521dv200)
ccflags-y += -DRTC_XM8521DV200
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD RTC_CHIP=$(RTC_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
