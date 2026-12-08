# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_i2s.ko: OpenIPC firmware names the open modules that replace
# vendor blobs open_*, and the module's name is the file's.
# The XM8536E's ES8311 boards' open_i2s_ext.ko is ../xm_dvr_i2s_ext; the
# old selector fails rather than build the XM8521DV200's module in its place.
ifeq ($(I2S_CHIP),xm8536e_ext)
$(error I2S_CHIP=xm8536e_ext is gone: build drivers/xm_dvr_i2s_ext instead)
endif
obj-m := open_i2s.o
open_i2s-objs := xm_dvr_i2s.o
# I2S_CHIP=xm8520d: the XM8520D DVR's xm_i2s.ko (default: the XM8521DV200's)
ifeq ($(I2S_CHIP),xm8520d)
ccflags-y += -DI2S_XM8520D
endif
# the XM8536D NVR's: the XM8520D's without the pin at 0x44
ifeq ($(I2S_CHIP),xm8536d)
ccflags-y += -DI2S_XM8520D -DI2S_XM8536D=1
endif
# the XM8536E NVR's xm_i2s.ko (the internal codec)
ifeq ($(I2S_CHIP),xm8536e)
ccflags-y += -DI2S_XM8536E
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD I2S_CHIP=$(I2S_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
