// SPDX-License-Identifier: MIT
/*
 * statfake.so: an LD_PRELOAD probe that holds the XM530/XM550 AE at a gain
 * of one's choosing, for tracing the ISP library's tuning by gain where
 * the picture is synthetic (qemu-bench, where the statistics read 0).
 *
 * Each AWB zone's R, G and B sums, as /dev/isp reads give them, become
 * STATFAKE_L x the ISO of the AE library's last result / 100: the picture
 * gets brighter with the gain and nothing else, so AE settles where
 * L x ISO meets its target, the exposure at its longest. The 64-bin luma
 * histogram (0x30073000) reads as every pixel in STATFAKE_BIN (default 24,
 * about the AE target). The ISO comes from wrapping the AE library's run
 * function (in gAlgAeFun, as 3aprobe.so does it, once it is filled), or for
 * a library without that table from the AE's state; it stacks with
 * isptrace.so and 3aprobe.so.
 *   STATFAKE_L      the zone sum at ISO 100 (default 4000)
 *   STATFAKE_BIN    the histogram bin (default 24)
 *   STATFAKE_PIXELS the histogram's total (default 5080400)
 *   STATFAKE_LOG    a file for the AE's state, a line now and then
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <unistd.h>

typedef uint32_t (*fn5)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);

static fn5 ae_run;
static volatile uint32_t iso = 100;

static long env(const char *k, long def) {
  const char *v = getenv(k);
  return v ? strtol(v, NULL, 0) : def;
}

/* The AE's state, in the block /dev/isp shares: lines at 0xd0, the sensor's
 * analog and digital gain and the ISP's from 0xd4 as the AE keeps them, the
 * exposure (lines x gain, 1024 for 1x) at 0xe0, the analog gain's table step
 * at 0x610 */
static const uint32_t *ae_state(void) {
  static const uint32_t *shared;
  if (!shared) {
    const int fd = open("/dev/isp", O_RDWR);
    void *p =
        fd < 0 ? MAP_FAILED : mmap(NULL, 4096, PROT_READ, MAP_SHARED, fd, 0);
    if (fd >= 0)
      close(fd);
    if (p == MAP_FAILED)
      return NULL;
    shared = p;
  }
  return shared + 0x430 / 4;
}

/* Once a frame, at the first zone: the ISO of a library that doesn't show its
 * AE table (the open one), from the state; every 25 frames a line to
 * STATFAKE_LOG */
static void frame(void) {
  static unsigned n;
  static FILE *f;
  const char *path = getenv("STATFAKE_LOG");
  const uint32_t *st = ae_state();
  if (!st)
    return;
  if (!ae_run && st[0xd0 / 4]) {
    const uint32_t i =
        (uint32_t)((uint64_t)st[0xe0 / 4] * 100 / 1024 / st[0xd0 / 4]);
    if (i >= 100 && i < 1000000)
      iso = i;
  }
  if (!path || n++ % 25 || (!f && !(f = fopen(path, "a"))))
    return;
  fprintf(f,
          "%u: lines %u again %u dgain %u ispdgain %u step 0x%x exposure %u "
          "iso %u\n",
          n, st[0xd0 / 4], st[0xd4 / 4], st[0xd8 / 4], st[0xdc / 4],
          st[0x610 / 4], st[0xe0 / 4], iso);
  fflush(f);
}

/* ae_run(dev, handle, info, result, flag): the result's third word is the
 * ISO */
static uint32_t ae_run_wrap(uint32_t a, uint32_t b, uint32_t c, uint32_t d,
                            uint32_t e) {
  const uint32_t r = ae_run(a, b, c, d, e);
  if (d) {
    const uint32_t i = ((const uint32_t *)(uintptr_t)d)[2];
    if (i >= 100 && i < 1000000)
      iso = i;
  }
  return r;
}

/* At the ISP library's register reads, not in place of XM_MPI_ISP_MemInit: a
 * program that takes the library's functions with dlsym() from its own handle
 * doesn't call a preloaded one */
static void wrap_ae(void) {
  uint32_t *ae;
  if (ae_run)
    return;
  ae = dlsym(RTLD_DEFAULT, "gAlgAeFun");
  if (ae && ae[1]) {
    ae_run = (fn5)(uintptr_t)ae[1];
    ae[1] = (uint32_t)(uintptr_t)ae_run_wrap;
  }
}

/* /dev/isp reads: _IOW('I', 2 or 3, 12) on {addr, val, arg} */
#define ISP_READ2 0x400c4902u
#define ISP_READ3 0x400c4903u

int ioctl(int fd, unsigned long req, ...) {
  static int (*real)(int, unsigned long, void *);
  va_list ap;
  va_start(ap, req);
  void *arg = va_arg(ap, void *);
  va_end(ap);
  if (!real)
    real = (int (*)(int, unsigned long, void *))dlsym(RTLD_NEXT, "ioctl");
  const int r = real(fd, req, arg);
  if (r < 0 || !arg || (req != ISP_READ2 && req != ISP_READ3))
    return r;
  wrap_ae();
  uint32_t *p = arg;
  const uint32_t a = p[0];
  if (a >= 0x30011148 && a <= 0x30011150) {
    /* AWB SRAM R, G, B of the zone the port is at: 512 a frame */
    static unsigned zones;
    if (a == 0x30011148 && zones++ % 512 == 0)
      frame();
    p[1] = (uint32_t)((uint64_t)env("STATFAKE_L", 4000) * iso / 100);
  } else if (a >= 0x30073000 && a < 0x30073100) {
    const long bin = env("STATFAKE_BIN", 24);
    p[1] = (a - 0x30073000) / 4 == (uint32_t)bin
               ? (uint32_t)env("STATFAKE_PIXELS", 5080400)
               : 0;
  }
  return r;
}
