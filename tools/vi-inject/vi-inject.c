// SPDX-License-Identifier: MIT
/*
 * vi-inject: feed a VI way's consumers known test frames instead of the
 * captured ones, through open_vi's VI_IOC_INJECT, so that encoders -- the
 * vendor's and libxmvenc alike, under majestic unchanged -- can be compared
 * on identical pictures.
 *
 * Usage: vi-inject [-c way] -w width -h height file.nv12
 *        vi-inject [-c way] -s
 *
 * file.nv12 holds N frames of width x height NV12, back to back; they are
 * copied into an MMZ block named "vi_inject" and handed out in turn, one
 * per captured frame, which still paces the way. The way must already be
 * set up at that size (start majestic first). -s goes back to capture.
 * The block stays allocated (MMZ has no free); a later run reuses it.
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

struct vi_inject {
  uint32_t way, phys, count;
};
#define VI_IOC_INJECT _IOW('V', 9, struct vi_inject)

/* /dev/mmz's records: 44 bytes on XM530/XM550, 40 on XM510 */
#define MMZ_CMD(dir, nr, size)                                                 \
  (((uint32_t)(dir) << 30) | ((size) << 16) | ('M' << 8) | (nr))
#define MMZ_ALLOC 1
#define MMZ_GET 3

static int mmz_call(int fd, int nr, const char *name, uint32_t *size,
                    uint32_t *phys) {
  static const uint32_t sizes[] = {44, 40};
  struct {
    char name[32];
    uint32_t size, phys, rsvd;
  } arg;

  for (int i = 0; i < 2; i++) {
    memset(&arg, 0, sizeof(arg));
    strncpy(arg.name, name, sizeof(arg.name) - 1);
    arg.size = *size;
    if (ioctl(fd, MMZ_CMD(nr == MMZ_ALLOC ? 3 : 2, nr, sizes[i]), &arg) ==
            0 &&
        arg.phys >= 0x80000000u) {
      *size = arg.size;
      *phys = arg.phys;
      return 0;
    }
  }
  return -1;
}

static int usage(void) {
  fprintf(stderr, "usage: vi-inject [-c way] -w width -h height file.nv12\n"
                  "       vi-inject [-c way] -s\n");
  return 2;
}

int main(int argc, char **argv) {
  struct vi_inject in = {0, 0, 0};
  unsigned w = 0, h = 0;
  int stop = 0, opt;

  while ((opt = getopt(argc, argv, "c:w:h:s")) != -1) {
    switch (opt) {
    case 'c':
      in.way = (uint32_t)atoi(optarg);
      break;
    case 'w':
      w = (unsigned)atoi(optarg);
      break;
    case 'h':
      h = (unsigned)atoi(optarg);
      break;
    case 's':
      stop = 1;
      break;
    default:
      return usage();
    }
  }
  int fd_vi = open("/dev/vi", O_RDWR);
  if (fd_vi < 0) {
    perror("/dev/vi");
    return 1;
  }
  if (stop) {
    if (ioctl(fd_vi, VI_IOC_INJECT, &in) < 0) {
      perror("VI_IOC_INJECT");
      return 1;
    }
    return 0;
  }
  if (optind != argc - 1 || !w || !h)
    return usage();

  const char *path = argv[optind];
  struct stat st;
  int fd_in = open(path, O_RDONLY);
  if (fd_in < 0 || fstat(fd_in, &st) < 0) {
    perror(path);
    return 1;
  }
  const uint32_t frame = w * h * 3 / 2;
  if (st.st_size < (off_t)frame || st.st_size % frame) {
    fprintf(stderr, "%s: %lld bytes is not a whole number of %ux%u frames\n",
            path, (long long)st.st_size, w, h);
    return 1;
  }
  const uint32_t size = (uint32_t)st.st_size;

  int fd_mmz = open("/dev/mmz", O_RDWR);
  if (fd_mmz < 0) {
    perror("/dev/mmz");
    return 1;
  }
  uint32_t got = size, phys = 0;
  if (mmz_call(fd_mmz, MMZ_ALLOC, "vi_inject", &got, &phys) != 0 ||
      got < size) {
    got = 0;
    if (mmz_call(fd_mmz, MMZ_GET, "vi_inject", &got, &phys) != 0 ||
        got < size) {
      fprintf(stderr, "mmz: no %u-byte block (an earlier, smaller one?)\n",
              size);
      return 1;
    }
  }
  int fd_mem = open("/dev/mem", O_RDWR | O_SYNC);
  if (fd_mem < 0) {
    perror("/dev/mem");
    return 1;
  }
  const size_t map = (size + 0xfff) & ~0xfffu;
  uint8_t *dst = mmap(NULL, map, PROT_READ | PROT_WRITE, MAP_SHARED, fd_mem,
                      (off_t)phys);
  if (dst == MAP_FAILED) {
    perror("mmap");
    return 1;
  }
  for (uint32_t done = 0; done < size;) {
    ssize_t n = read(fd_in, dst + done, size - done);
    if (n <= 0) {
      perror(path);
      return 1;
    }
    done += (uint32_t)n;
  }
  munmap(dst, map);

  in.phys = phys;
  in.count = size / frame;
  if (ioctl(fd_vi, VI_IOC_INJECT, &in) < 0) {
    perror("VI_IOC_INJECT");
    return 1;
  }
  printf("way %u: %u frames of %ux%u from %08x\n", in.way, in.count, w, h,
         phys);
  return 0;
}
