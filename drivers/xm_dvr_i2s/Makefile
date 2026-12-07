# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_i2s.ko: OpenIPC firmware names the open modules that replace
# vendor blobs open_*, and the module's name is the file's.
# The XM8536E's ES8311 boards' is open_i2s_ext.ko, as its xm_i2s_ext.ko, so
# an image carries both and its loader picks one by the board strap.
ifeq ($(I2S_CHIP),xm8536e_ext)
obj-m := open_i2s_ext.o
open_i2s_ext-objs := xm_dvr_i2s.o
else
obj-m := open_i2s.o
open_i2s-objs := xm_dvr_i2s.o
endif
# I2S_CHIP=xm8520d: the XM8520D DVR's xm_i2s.ko (default: the XM8521DV200's)
ifeq ($(I2S_CHIP),xm8520d)
ccflags-y += -DI2S_XM8520D
endif
# the XM8536D NVR's: the XM8520D's without the pin at 0x44
ifeq ($(I2S_CHIP),xm8536d)
ccflags-y += -DI2S_XM8520D -DI2S_XM8536D=1
endif
# the XM8536E NVR's: its xm_i2s.ko (the internal codec) or, on the boards
# with an ES8311, its xm_i2s_ext.ko
ifeq ($(I2S_CHIP),xm8536e)
ccflags-y += -DI2S_XM8536E
endif
ifeq ($(I2S_CHIP),xm8536e_ext)
ccflags-y += -DI2S_XM8536E_EXT
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD I2S_CHIP=$(I2S_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
