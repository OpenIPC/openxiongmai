PATH=/opt/vtcs_toolchain/arm-eabi-uclibc/usr/bin:/usr/bin
CROSS_COMPILE=arm-linux-
CC=$(CROSS_COMPILE)gcc
AR=$(CROSS_COMPILE)ar
CFLAGS=-I../include -I../libxmvenc -Werror -Wall -std=c99

# Applications link libxmvenc.a after it, which mpi_venc.o works on, and -lm
# and -lpthread
libopenmpi.a: mpi_sys.o mpi_vi.o mpi_venc.o mpi_region.o
	$(AR) rcs $@ $^

clean:
	-rm -f *.o *.a
