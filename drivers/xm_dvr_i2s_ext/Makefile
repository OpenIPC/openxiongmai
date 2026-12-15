# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_i2s_ext.ko: the XM8536E NVR's xm_i2s_ext.ko, for its boards with an
# ES8311. It is its own module, beside xm_dvr_i2s's open_i2s.ko (the internal
# codec's), so an image carries both and its loader picks one by the board
# strap. I2S_CHIP is not read here: the firmware passes I2S_CHIP=xm8536e to
# every directory.
obj-m := open_i2s_ext.o
open_i2s_ext-objs := xm_dvr_i2s_ext.o
ccflags-y += -DI2S_XM8536E_EXT
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
