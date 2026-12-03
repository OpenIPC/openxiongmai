// SPDX-License-Identifier: MIT
/*
 * The sensor tunings, from the chip family's file (tunings_fmt.h): mapped
 * read-only, so its registers, programs and pages are read where they lie
 * and only what a layout uses is ever paged in; the structs that hold
 * pointers (the tunings, their blocks, buffers and runs) are rebuilt
 * around it. A family is loaded the first time a chip of it is named, and
 * stays loaded.
 */
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "sns_tuning.h"
#include "tunings_fmt.h"
#include "xmv200.h"
#include "xmv200_priv.h"

#define MAX_FAMILIES 8

static char dir[256] = "/usr/share/xmv200";

/* every loaded family's sensors, and their DVP pairs: tables that never
 * move, so a pointer into one stays good when another family loads (all
 * five families are 96 sensors and one pair) */
#define MAX_SENSORS 256
#define MAX_PAIRS 16
static struct xmv200_sns tab[MAX_SENSORS], pairs_tab[MAX_PAIRS];
const struct xmv200_sns *xmv200_sns_tab = tab;
int xmv200_sns_n;
const struct xmv200_sns *xmv200_sns_pairs = pairs_tab;
int xmv200_sns_n_pairs;

static struct {
  char name[16];
  int failed; /* tried, and not there: said once */
} families[MAX_FAMILIES];
static int n_families;

void xmv200_tunings_dir(const char *d) {
  snprintf(dir, sizeof(dir), "%s", d && *d ? d : "/usr/share/xmv200");
}

/* the file being read: its words, and whether an item is inside it */
struct file {
  const uint8_t *base;
  uint32_t size;
  const char *path;
};

static uint32_t word(const struct file *f, uint32_t off) {
  uint32_t v;

  memcpy(&v, f->base + off, 4);
  return v;
}

/* an item of n units of size at off, inside the file and aligned; NULL for
 * off 0 (a NULL pointer), and *bad for one outside */
static const void *item(const struct file *f, uint32_t off, uint32_t n,
                        uint32_t size, int *bad) {
  if (!off)
    return NULL;
  if (off & 3 || off >= f->size || (size && n > (f->size - off) / size)) {
    *bad = 1;
    return NULL;
  }
  return f->base + off;
}

static const char *string(const struct file *f, uint32_t off, int *bad) {
  const char *s = item(f, off, 1, 1, bad);

  if (s && !memchr(s, 0, f->size - off)) {
    *bad = 1;
    return NULL;
  }
  return s;
}

static int tuning(const struct file *f, uint32_t off,
                  struct xmv200_sns_tuning *t) {
  const uint32_t *w;
  int bad = 0;

  if (off & 3 || off >= f->size || (f->size - off) / 4 < XMV200_TF_T)
    return -1;
  w = (const uint32_t *)(f->base + off);
#define W(i) (w[XMV200_TF_##i])
  memset(t, 0, sizeof(*t));
  t->chip = string(f, W(T_CHIP), &bad);
  t->width = W(T_WIDTH);
  t->height = W(T_HEIGHT);
  for (int i = 0; i < 2; i++) {
    t->sns_clk[i] = w[XMV200_TF_T_SNS_CLK + i];
    t->n_pll[i] = w[XMV200_TF_T_N_PLL + i];
    t->pll[i] = item(f, w[XMV200_TF_T_PLL + i], t->n_pll[i],
                     sizeof(struct xmv200_reg), &bad);
  }
  t->n_mipi = W(T_N_MIPI);
  t->mipi = item(f, W(T_MIPI), t->n_mipi, sizeof(struct xmv200_reg), &bad);
  t->mipi_ctrl = W(T_MIPI_CTRL);
  t->vi_sync = W(T_VI_SYNC);
  memcpy(t->comm, &W(T_COMM), sizeof(t->comm));
  memcpy(t->chn_init, &W(T_CHN_INIT), sizeof(t->chn_init));
  t->n_chn_init = W(T_N_CHN_INIT);
  memcpy(t->chn_attr, &W(T_CHN_ATTR), sizeof(t->chn_attr));
  memcpy(t->chn_size, &W(T_CHN_SIZE), sizeof(t->chn_size));
  t->n_chn_size = W(T_N_CHN_SIZE);
  t->dgain = W(T_DGAIN);
  memcpy(t->gain, &W(T_GAIN), sizeof(t->gain));
  memcpy(t->ldc, &W(T_LDC), sizeof(t->ldc));
  memcpy(t->sel, &W(T_SEL), sizeof(t->sel));
  t->exp_lines = W(T_EXP_LINES);
  t->n_program = W(T_N_PROGRAM);
  t->program = item(f, W(T_PROGRAM), t->n_program, 2, &bad);
  t->page_size = W(T_PAGE_SIZE);
  t->page = item(f, W(T_PAGE), t->page_size, 1, &bad);
  t->ldc_size = W(T_LDC_SIZE);
  t->ldc_table = item(f, W(T_LDC_TABLE), t->ldc_size, 1, &bad);
  if (bad || t->n_chn_init > 20 || t->n_chn_size > 12)
    return -1;

  /* the structs with pointers: buffers, runs and blocks, one allocation */
  uint32_t nb = W(T_N_BUFS), nr = W(T_N_RUNS), nk = W(T_N_BLOCKS);
  const uint32_t *bw = item(f, W(T_BUFS), nb, 4 * XMV200_TF_BUF, &bad);
  const uint32_t *rw = item(f, W(T_RUNS), nr, 4 * XMV200_TF_RUN, &bad);
  const uint32_t *kw = item(f, W(T_BLOCKS), nk, 4 * XMV200_TF_BLK, &bad);
#undef W

  if (bad || nb > 256 || nr > 256 || nk > 0x8000)
    return -1;
  struct xmv200_isp_buf *bufs = nb ? calloc(nb, sizeof(*bufs)) : NULL;
  struct xmv200_sns_run *runs = nr ? calloc(nr, sizeof(*runs)) : NULL;
  struct xmv200_isp_block *blocks = nk ? calloc(nk, sizeof(*blocks)) : NULL;

  if ((nb && !bufs) || (nr && !runs) || (nk && !blocks)) {
    free(bufs);
    free(runs);
    free(blocks);
    return -1;
  }
  for (uint32_t i = 0; i < nb; i++) {
    bufs[i].name = string(f, bw[2 * i], &bad);
    bufs[i].size = bw[2 * i + 1];
  }
  for (uint32_t i = 0; i < nr; i++) {
    runs[i].n = rw[2 * i + 1];
    runs[i].regs = item(f, rw[2 * i], runs[i].n,
                        sizeof(struct xmv200_sns_reg), &bad);
  }
  for (uint32_t i = 0; i < nk; i++) {
    const uint32_t *k = kw + i * XMV200_TF_BLK;

    blocks[i].cmd = k[0];
    blocks[i].size = k[2];
    blocks[i].data = item(f, k[1], blocks[i].size, 1, &bad);
    blocks[i].raw = k[3];
    for (int p = 0; p < 16; p++) {
      uint32_t a = k[4 + 2 * p];

      blocks[i].patch[p].off = a & 0xffff;
      blocks[i].patch[p].buf = (a >> 16) & 0xff;
      blocks[i].patch[p].shift = a >> 24;
      blocks[i].patch[p].rel = k[5 + 2 * p];
    }
  }
  /* what the ISP program and the patches name must be there (isp.c's
   * run_program() and block() index with them): blocks, buffers (at most
   * isp.c's MAX_BUFS) and runs, and a patch's word inside its block */
  for (int i = 0; !bad && i < t->n_program; i++) {
    const uint16_t op = t->program[i];

    if (op & 0x8000)
      bad = (op & 0x7fffu) >= nk;
    else if (op & 0x4000)
      bad = (op & 0xffu) >= nb || (op & 0xffu) >= XMV200_TF_MAX_BUFS;
    else if ((op & 0xf000) == 0x1000 || (op & 0xf800) == 0x0800)
      ; /* WDR and SEL: their own arguments */
    else if (op & 0x2000) /* as run_program() takes them, in this order */
      bad = (op & 0xffu) >= nr;
  }
  for (uint32_t i = 0; !bad && i < nk; i++)
    for (int p = 0; p < 16 && blocks[i].patch[p].buf; p++)
      bad |= blocks[i].patch[p].buf > nb ||
             blocks[i].patch[p].buf > XMV200_TF_MAX_BUFS ||
             (uint32_t)blocks[i].patch[p].off + 4 > blocks[i].size;
  if (bad) {
    free(bufs);
    free(runs);
    free(blocks);
    return -1;
  }
  t->bufs = bufs;
  t->n_bufs = nb;
  t->runs = runs;
  t->n_runs = nr;
  t->blocks = blocks;
  t->n_blocks = (int)nk;
  return 0;
}

/* what tuning() allocated for each of n tunings */
static void forget(struct xmv200_sns_tuning *t, uint32_t n) {
  for (uint32_t i = 0; t && i < n; i++) {
    free((void *)t[i].bufs);
    free((void *)t[i].runs);
    free((void *)t[i].blocks);
  }
  free(t);
}

/* a family's file into the registry; 0 if it is there and whole */
static int load(const char *family) {
  char path[300];
  struct stat st;
  struct file f = {.path = path};
  int fd;

  snprintf(path, sizeof(path), "%s/%s.bin", dir, family);
  if ((fd = open(path, O_RDONLY | O_CLOEXEC)) < 0) {
    fprintf(stderr, "libxmv200: no %s tunings: %s: %m\n", family, path);
    return -1;
  }
  if (fstat(fd, &st) || st.st_size < 4 * XMV200_TF_HDR ||
      st.st_size > 64 << 20) {
    close(fd);
    fprintf(stderr, "libxmv200: %s: not a tunings file\n", path);
    return -1;
  }
  f.size = st.st_size;
  f.base = mmap(NULL, f.size, PROT_READ, MAP_PRIVATE, fd, 0);
  close(fd);
  if (f.base == MAP_FAILED) {
    fprintf(stderr, "libxmv200: %s: %m\n", path);
    return -1;
  }

  int bad = 0;
  uint32_t n = word(&f, 4 * XMV200_TF_H_N_ENTRIES);
  const char *fam = string(&f, word(&f, 4 * XMV200_TF_H_FAMILY), &bad);
  const uint32_t *ew =
      item(&f, word(&f, 4 * XMV200_TF_H_ENTRIES), n, 4 * XMV200_TF_ENT, &bad);

  if (word(&f, 4 * XMV200_TF_H_MAGIC0) != XMV200_TF_MAGIC0 ||
      word(&f, 4 * XMV200_TF_H_MAGIC1) != XMV200_TF_MAGIC1 ||
      word(&f, 4 * XMV200_TF_H_VERSION) != XMV200_TF_VERSION ||
      word(&f, 4 * XMV200_TF_H_SIZE) != f.size || bad || !fam ||
      strcmp(fam, family) || !n || !ew) {
    fprintf(stderr, "libxmv200: %s: not version %d %s tunings\n", path,
            XMV200_TF_VERSION, family);
    munmap((void *)f.base, f.size);
    return -1;
  }

  struct xmv200_sns_tuning *t = calloc(n, sizeof(*t));
  struct xmv200_sns *pairs = pairs_tab;
  int k = 0, kp = 0;

  if (!t)
    goto nomem;
  for (uint32_t i = 0; i < n; i++)
    kp += !!(ew[i * XMV200_TF_ENT + XMV200_TF_E_FLAGS] & XMV200_TF_DVP_PAIR);
  if (xmv200_sns_n + (int)n - kp > MAX_SENSORS ||
      xmv200_sns_n_pairs + kp > MAX_PAIRS) {
    fprintf(stderr, "libxmv200: %s: more tunings than the tables hold\n",
            path);
    forget(t, 0);
    munmap((void *)f.base, f.size);
    return -1;
  }
  kp = 0;
  for (uint32_t i = 0; i < n; i++) {
    const uint32_t *e = ew + i * XMV200_TF_ENT;
    struct xmv200_sns s = {.chip_id = e[XMV200_TF_E_CHIP_ID],
                           .name = string(&f, e[XMV200_TF_E_NAME], &bad),
                           .tuning = &t[i]};

    if (bad || !s.name || tuning(&f, e[XMV200_TF_E_TUNING], &t[i]) ||
        !t[i].chip) {
      fprintf(stderr, "libxmv200: %s: entry %u is damaged\n", path, i);
      /* none of it is taken: the counts were not moved, so the slots it
       * wrote are past them */
      forget(t, i + 1);
      munmap((void *)f.base, f.size);
      return -1;
    }
    if (e[XMV200_TF_E_FLAGS] & XMV200_TF_DVP_PAIR)
      pairs[xmv200_sns_n_pairs + kp++] = s;
    else
      tab[xmv200_sns_n + k++] = s;
  }
  xmv200_sns_n += k;
  xmv200_sns_n_pairs += kp;
  return 0;
nomem:
  forget(t, 0);
  fprintf(stderr, "libxmv200: %s: out of memory\n", path);
  munmap((void *)f.base, f.size);
  return -1;
}

int xmv200_tunings_load(const char *family) {
  if (!family || !*family)
    return -1;
  for (int i = 0; i < n_families; i++)
    if (!strcmp(families[i].name, family))
      return families[i].failed ? -1 : 0;
  if (n_families == MAX_FAMILIES || strlen(family) >= sizeof(families[0].name))
    return -1;
  snprintf(families[n_families].name, sizeof(families[0].name), "%s", family);
  families[n_families].failed = load(family) != 0;
  return families[n_families++].failed ? -1 : 0;
}
