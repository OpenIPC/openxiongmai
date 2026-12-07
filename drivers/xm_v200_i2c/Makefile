# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_i2c.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_i2c.o
open_i2c-objs := xm_v200_i2c.o
# I2C_CHIP=xm530v200 (default), xm533, xm535 (XM535D1/D2/W1) or xm232
ifeq ($(I2C_CHIP),xm232)
ccflags-y += -DI2C_CHIP_XM232
endif
ifeq ($(I2C_CHIP),xm533)
ccflags-y += -DI2C_CHIP_XM533
endif
ifeq ($(I2C_CHIP),xm535)
ccflags-y += -DI2C_CHIP_XM535
endif
# the DVRs' xm_i2c.ko
ifeq ($(I2C_CHIP),xm8520d)
ccflags-y += -DI2C_CHIP_XM8520D
endif
# the XM8536D NVR's: the XM8520D's without the pin mux at open
ifeq ($(I2C_CHIP),xm8536d)
ccflags-y += -DI2C_CHIP_XM8520D -DI2C_CHIP_XM8536D
endif
ifeq ($(I2C_CHIP),xm8521dv200)
ccflags-y += -DI2C_CHIP_XM8521DV200
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD I2C_CHIP=$(I2C_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
