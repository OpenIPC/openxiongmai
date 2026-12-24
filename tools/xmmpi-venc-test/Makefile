CROSS_COMPILE ?= arm-openipc-linux-musleabi-
CC = $(CROSS_COMPILE)gcc
LIBS = ../../libraries
override CFLAGS += -Werror -Wall -std=c99 -O2 -I$(LIBS)/include
LDFLAGS += -static

xmmpi-venc-test: xmmpi-venc-test.c FORCE
	$(MAKE) -C $(LIBS)/libmpi CROSS_COMPILE=$(CROSS_COMPILE) PATH="$(PATH)"
	$(MAKE) -C $(LIBS)/libxmvenc CROSS_COMPILE=$(CROSS_COMPILE)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ xmmpi-venc-test.c \
		$(LIBS)/libmpi/libopenmpi.a $(LIBS)/libxmvenc/libxmvenc.a \
		-lm -lpthread

FORCE:

clean:
	-rm -f xmmpi-venc-test
.PHONY: FORCE clean
