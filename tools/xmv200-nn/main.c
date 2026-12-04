/* SPDX-License-Identifier: MIT */
/*
 * xmv200-nn: runs a .dpu network on the V200 series' CNN accelerator
 * (libxmv200's nn.c) on a picture, for bring-up and checks.
 *
 *   xmv200-nn MODEL.dpu INPUT [-n RUNS] [-u LAST_SEGMENT] [-d DIR]
 *
 * INPUT is the network's input as planar u8 (C planes of H rows of W), or
 * "zero". Prints the time of each run and a checksum of the outputs (the
 * same input must give the same outputs), and for a two-scale person
 * detector (pd_s: d1/d2 box and cls) the boxes it finds. -d writes each
 * output, and the work area, to DIR.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "xmv200.h"

static uint64_t now_us(void) {
  struct timespec t;

  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint64_t)t.tv_sec * 1000000 + (uint64_t)t.tv_nsec / 1000;
}

static uint32_t fnv(const void *p, size_t n, uint32_t h) {
  const uint8_t *b = p;

  while (n--)
    h = (h ^ *b++) * 16777619u;
  return h;
}

/* name is the model's: only letters, digits, '-' and '_' of it reach the
 * file's name, so it cannot leave dir */
static void save(const char *dir, const char *name, const void *p, size_t n) {
  char path[512], safe[64];
  size_t k = 0;
  FILE *f;

  for (; name[k] && k + 1 < sizeof(safe); k++) {
    const char ch = name[k];

    safe[k] = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                      (ch >= '0' && ch <= '9') || ch == '-'
                  ? ch
                  : '_';
  }
  safe[k] = 0;
  snprintf(path, sizeof(path), "%s/%s.bin", dir, k ? safe : "out");
  f = fopen(path, "wb");
  if (!f || fwrite(p, 1, n, f) != n)
    perror(path);
  if (f)
    fclose(f);
}

static const struct xmv200_nn_tensor *find(struct xmv200_nn *nn,
                                           const char *prefix) {
  for (int i = 0; i < xmv200_nn_outputs(nn); i++)
    if (!strncmp(xmv200_nn_output(nn, i)->name, prefix, strlen(prefix)))
      return xmv200_nn_output(nn, i);
  return NULL;
}

struct box {
  float score;
  int x1, y1, x2, y2;
};

/* a scale: cls above thr with two of the three cells right and below too;
 * the box is the cell's centre less/plus four distances in strides */
static int decode(const struct xmv200_nn_tensor *cls,
                  const struct xmv200_nn_tensor *box, float stride, float thr,
                  struct box *out, int n, int cap) {
  const int t = (int)(thr * (float)(1 << cls->fl));
  const float k = 1.0f / (float)(1 << box->fl);

#define C(r, c) (cls->data[(r) * cls->pitch + (c)] > t)
  for (uint32_t r = 0; r + 1 < cls->h; r++)
    for (uint32_t c = 0; c + 1 < cls->w; c++) {
      float cx = ((float)c + 0.5f) * stride, cy = ((float)r + 0.5f) * stride;
      const size_t plane = box->h * box->pitch, at = r * box->pitch + c;

      if (!C(r, c) || C(r + 1, c) + C(r, c + 1) + C(r + 1, c + 1) < 2 ||
          n >= cap)
        continue;
      out[n].score = cls->data[r * cls->pitch + c] / (float)(1 << cls->fl);
      out[n].x1 = (int)(cx - box->data[at] * k * stride);
      out[n].y1 = (int)(cy - box->data[plane + at] * k * stride);
      out[n].x2 = (int)(cx + box->data[2 * plane + at] * k * stride);
      out[n].y2 = (int)(cy + box->data[3 * plane + at] * k * stride);
      n++;
    }
#undef C
  return n;
}

static float iou(const struct box *a, const struct box *b) {
  int w = (a->x2 < b->x2 ? a->x2 : b->x2) - (a->x1 > b->x1 ? a->x1 : b->x1);
  int h = (a->y2 < b->y2 ? a->y2 : b->y2) - (a->y1 > b->y1 ? a->y1 : b->y1);
  float i, u;

  if (w <= 0 || h <= 0)
    return 0;
  i = (float)w * (float)h;
  u = (float)(a->x2 - a->x1) * (float)(a->y2 - a->y1) +
      (float)(b->x2 - b->x1) * (float)(b->y2 - b->y1) - i;
  return u > 0 ? i / u : 0;
}

static int by_score(const void *a, const void *b) {
  float d = ((const struct box *)b)->score - ((const struct box *)a)->score;

  return d > 0 ? 1 : d < 0 ? -1 : 0;
}

static void persons(struct xmv200_nn *nn, float thr) {
  const struct xmv200_nn_tensor *c1 = find(nn, "d1_cls"),
                                *b1 = find(nn, "d1_box"),
                                *c2 = find(nn, "d2_cls"),
                                *b2 = find(nn, "d2_box");
  static struct box b[500];
  int n = 0;

  /* a box map of four channels over each score map's cells, rows alike,
   * and fixed points a shift can take */
  for (int s = 0; s < 2; s++) {
    const struct xmv200_nn_tensor *c = s ? c2 : c1, *b = s ? b2 : b1;

    if (!c || !b || c->c != 1 || b->c != 4 || b->h != c->h ||
        b->w != c->w || b->pitch != c->pitch || c->fl < 0 || c->fl > 15 ||
        b->fl < 0 || b->fl > 15)
      return;
  }
  n = decode(c1, b1, 8.0f, thr, b, n, 500);
  n = decode(c2, b2, 16.0f, thr, b, n, 500);
  qsort(b, (size_t)n, sizeof(b[0]), by_score);
  for (int i = 0; i < n; i++) {
    if (b[i].score < 0)
      continue;
    for (int j = i + 1; j < n; j++)
      if (b[j].score >= 0 && iou(&b[i], &b[j]) > 0.2f)
        b[j].score = -1;
    printf("person %.2f %d,%d %d,%d\n", b[i].score, b[i].x1, b[i].y1, b[i].x2,
           b[i].y2);
  }
}

int main(int argc, char **argv) {
  struct xmv200_nn *nn;
  uint32_t c, h, w;
  int runs = 1, last = 1000, opt;
  const char *dir = NULL;
  float thr = 0.6f;
  uint8_t *in;
  const uint8_t **planes;

  while ((opt = getopt(argc, argv, "n:u:d:t:")) != -1)
    switch (opt) {
    case 'n':
      runs = atoi(optarg);
      break;
    case 'u':
      last = atoi(optarg);
      break;
    case 'd':
      dir = optarg;
      break;
    case 't':
      thr = (float)atof(optarg);
      break;
    default:
      goto usage;
    }
  /* no run, no outputs to look at: they are not cleared */
  if (argc - optind != 2 || runs < 1)
    goto usage;
  if (xmv200_nn_open(&nn, argv[optind])) {
    fprintf(stderr, "%s: cannot load\n", argv[optind]);
    return 1;
  }
  xmv200_nn_input_shape(nn, &c, &h, &w);
  printf("input %ux%ux%u, %d outputs\n", c, h, w, xmv200_nn_outputs(nn));
  in = calloc(c, h * w);
  if (strcmp(argv[optind + 1], "zero")) {
    FILE *f = fopen(argv[optind + 1], "rb");

    if (!f || fread(in, 1, c * h * w, f) != c * h * w) {
      fprintf(stderr, "%s: want %u bytes\n", argv[optind + 1], c * h * w);
      return 1;
    }
    fclose(f);
  }
  planes = calloc(c, sizeof(*planes));
  if (!in || !planes)
    return 1;
  for (uint32_t i = 0; i < c; i++)
    planes[i] = in + i * h * w;
  for (int r = 0; r < runs; r++) {
    uint64_t t0 = now_us();
    uint32_t sum = 2166136261u, size;
    const int8_t *pool;

    if (xmv200_nn_run_until(nn, planes, w, last)) {
      fprintf(stderr, "run %d failed\n", r);
      xmv200_nn_close(nn);
      return 1;
    }
    for (int i = 0; i < xmv200_nn_outputs(nn); i++) {
      const struct xmv200_nn_tensor *t = xmv200_nn_output(nn, i);

      sum = fnv(t->data, t->c * t->h * t->pitch, sum);
    }
    pool = xmv200_nn_pool(nn, &size);
    printf("run %d: %llu us, outputs %08x, pool %08x\n", r,
           (unsigned long long)(now_us() - t0), sum,
           fnv(pool, size, 2166136261u));
  }
  for (int i = 0; i < xmv200_nn_outputs(nn); i++) {
    const struct xmv200_nn_tensor *t = xmv200_nn_output(nn, i);
    int lo = 127, hi = -128, nz = 0;

    for (uint32_t k = 0; k < t->c * t->h * t->pitch; k++) {
      lo = t->data[k] < lo ? t->data[k] : lo;
      hi = t->data[k] > hi ? t->data[k] : hi;
      nz += t->data[k] != 0;
    }
    printf("%s %ux%ux%u fl %d: min %d max %d nonzero %d\n", t->name, t->c,
           t->h, t->w, t->fl, lo, hi, nz);
    if (dir)
      save(dir, t->name, t->data, t->c * t->h * t->pitch);
  }
  if (dir) {
    uint32_t size;
    const int8_t *pool = xmv200_nn_pool(nn, &size);

    save(dir, "pool", pool, size);
  }
  persons(nn, thr);
  xmv200_nn_close(nn);
  return 0;
usage:
  fprintf(stderr, "usage: %s MODEL.dpu INPUT|zero [-n RUNS] [-u LAST_SEGMENT]"
                  " [-d DIR] [-t THRESHOLD]\n", argv[0]);
  return 2;
}
