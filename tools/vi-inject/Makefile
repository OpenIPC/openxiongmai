# SPDX-License-Identifier: MIT
CROSS_COMPILE ?= arm-openipc-linux-musleabi-
CC = $(CROSS_COMPILE)gcc
override CFLAGS += -Werror -Wall -std=c99 -O2
LDFLAGS += -static

vi-inject: vi-inject.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ vi-inject.c

clean:
	-rm -f vi-inject
.PHONY: clean
