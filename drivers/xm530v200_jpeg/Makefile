# SPDX-License-Identifier: GPL-2.0
ifneq ($(KERNELRELEASE),)
# open_jpeg.ko: OpenIPC firmware names the open modules that replace vendor
# blobs open_*, and the module's name is the file's.
obj-m := open_jpeg.o
open_jpeg-objs := xm530v200_jpeg.o
# JPEG_CHIP=xm8521dv200: the XM8521DV200 DVR's (registers moved)
ifeq ($(JPEG_CHIP),xm8521dv200)
ccflags-y += -DJPEG_XM8521DV200
endif
# JPEG_CHIP=xm8536e: the XM8536E NVR's xm_jpeg.ko (its registers, /dev/xm_jpeg)
ifeq ($(JPEG_CHIP),xm8536e)
ccflags-y += -DJPEG_XM8536E
endif
else
KDIR ?= $(HOME)/projects/cameras/sdk/XM530/os/kernel/linux-xm530

all:
	$(MAKE) -C $(KDIR) M=$$PWD JPEG_CHIP=$(JPEG_CHIP) modules

clean:
	-rm -f *.ko *.o modules.order Module.symvers *.mod.c .*.cmd
	-rm -rf .tmp_versions

endif
