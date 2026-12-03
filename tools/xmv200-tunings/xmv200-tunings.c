// SPDX-License-Identifier: MIT
/*
 * xmv200-tunings: the sensor tunings of a chip family as the file libxmv200
 * loads (libraries/libxmv200/tunings_fmt.h), made on the build machine from
 * the generated sns_*_tuning.c, and checked against them.
 *
 *   xmv200-tunings pack FAMILY FILE    write FAMILY's tunings to FILE
 *   xmv200-tunings check FAMILY FILE   load FILE as libxmv200 does and
 *                                      compare every tuning with the source
 *   xmv200-tunings list                the families there are tunings for
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sns_tuning.h"
#include "tunings_fmt.h"
#include "xmv200.h"
#include "xmv200_priv.h"

/* ---- writing ---- */

static uint8_t *out;
static uint32_t len, cap;

static uint32_t append(const void *p, uint32_t n) {
  uint32_t off = len, pad = (4 - n % 4) % 4;

  if (len + n + pad > cap) {
    cap = (len + n + pad) * 2 + 4096;
    if (!(out = realloc(out, cap))) {
      perror("realloc");
      exit(1);
    }
  }
  memcpy(out + len, p, n);
  memset(out + len + n, 0, pad);
  len += n + pad;
  return off;
}

/* an item stored once: the same bytes again are given the first's offset */
static struct {
  uint32_t off, n;
} seen[1 << 16];
static int n_seen;
static uint32_t saved;

static uint32_t once(const void *p, uint32_t n) {
  if (!p)
    return 0;
  for (int i = 0; i < n_seen; i++)
    if (seen[i].n == n && !memcmp(out + seen[i].off, p, n)) {
      saved += n;
      return seen[i].off;
    }
  uint32_t off = append(p, n);

  if (n_seen < (int)(sizeof(seen) / sizeof(seen[0])))
    seen[n_seen++] = (typeof(seen[0])){off, n};
  return off;
}

static uint32_t str(const char *s) { return s ? once(s, strlen(s) + 1) : 0; }

static uint32_t words(const uint32_t *w, int n) { return once(w, 4 * n); }

/* the program's highest block, + 1 */
static int n_blocks(const struct xmv200_sns_tuning *t) {
  int n = 0;

  for (int i = 0; i < t->n_program; i++)
    if ((t->program[i] & 0x8000) && (t->program[i] & 0x7fff) + 1 > n)
      n = (t->program[i] & 0x7fff) + 1;
  return n;
}

static uint32_t sns_regs(const struct xmv200_sns_reg *r, int n) {
  uint8_t *b = calloc(n ? n : 1, 4);
  uint32_t off;

  for (int i = 0; i < n; i++) {
    b[4 * i] = r[i].reg & 0xff;
    b[4 * i + 1] = r[i].reg >> 8;
    b[4 * i + 2] = r[i].val;
  }
  off = r ? once(b, 4 * n) : 0;
  free(b);
  return off;
}

static uint32_t regs(const struct xmv200_reg *r, int n) {
  uint32_t *w = calloc(n ? 2 * n : 1, 4), off;

  for (int i = 0; i < n; i++)
    w[2 * i] = r[i].addr, w[2 * i + 1] = r[i].val;
  off = r ? words(w, 2 * n) : 0;
  free(w);
  return off;
}

static uint32_t pack_tuning(const struct xmv200_sns_tuning *t) {
  uint32_t w[XMV200_TF_T] = {0};
  int nk = n_blocks(t);

  w[XMV200_TF_T_CHIP] = str(t->chip);
  w[XMV200_TF_T_WIDTH] = t->width;
  w[XMV200_TF_T_HEIGHT] = t->height;
  for (int i = 0; i < 2; i++) {
    w[XMV200_TF_T_SNS_CLK + i] = t->sns_clk[i];
    w[XMV200_TF_T_PLL + i] = regs(t->pll[i], t->n_pll[i]);
    w[XMV200_TF_T_N_PLL + i] = t->n_pll[i];
  }
  w[XMV200_TF_T_MIPI] = regs(t->mipi, t->n_mipi);
  w[XMV200_TF_T_N_MIPI] = t->n_mipi;
  w[XMV200_TF_T_MIPI_CTRL] = t->mipi_ctrl;
  w[XMV200_TF_T_VI_SYNC] = t->vi_sync;
  memcpy(&w[XMV200_TF_T_COMM], t->comm, sizeof(t->comm));
  memcpy(&w[XMV200_TF_T_CHN_INIT], t->chn_init, sizeof(t->chn_init));
  w[XMV200_TF_T_N_CHN_INIT] = t->n_chn_init;
  memcpy(&w[XMV200_TF_T_CHN_ATTR], t->chn_attr, sizeof(t->chn_attr));
  memcpy(&w[XMV200_TF_T_CHN_SIZE], t->chn_size, sizeof(t->chn_size));
  w[XMV200_TF_T_N_CHN_SIZE] = t->n_chn_size;
  w[XMV200_TF_T_DGAIN] = t->dgain;
  memcpy(&w[XMV200_TF_T_GAIN], t->gain, sizeof(t->gain));
  memcpy(&w[XMV200_TF_T_LDC], t->ldc, sizeof(t->ldc));
  memcpy(&w[XMV200_TF_T_SEL], t->sel, sizeof(t->sel));

  uint32_t *b = calloc(t->n_bufs + 1, 4 * XMV200_TF_BUF);
  for (int i = 0; i < t->n_bufs; i++)
    b[2 * i] = str(t->bufs[i].name), b[2 * i + 1] = t->bufs[i].size;
  w[XMV200_TF_T_BUFS] = t->n_bufs ? words(b, 2 * t->n_bufs) : 0;
  w[XMV200_TF_T_N_BUFS] = t->n_bufs;
  free(b);

  uint32_t *r = calloc(t->n_runs + 1, 4 * XMV200_TF_RUN);
  for (int i = 0; i < t->n_runs; i++)
    r[2 * i] = sns_regs(t->runs[i].regs, t->runs[i].n),
    r[2 * i + 1] = t->runs[i].n;
  w[XMV200_TF_T_RUNS] = t->n_runs ? words(r, 2 * t->n_runs) : 0;
  w[XMV200_TF_T_N_RUNS] = t->n_runs;
  free(r);

  w[XMV200_TF_T_EXP_LINES] = t->exp_lines;
  w[XMV200_TF_T_PROGRAM] =
      t->program ? once(t->program, 2 * t->n_program) : 0;
  w[XMV200_TF_T_N_PROGRAM] = t->n_program;

  uint32_t *k = calloc(nk + 1, 4 * XMV200_TF_BLK);
  for (int i = 0; i < nk; i++) {
    const struct xmv200_isp_block *bl = &t->blocks[i];
    uint32_t *e = k + i * XMV200_TF_BLK;

    e[0] = bl->cmd;
    e[1] = bl->data ? once(bl->data, bl->size) : 0;
    e[2] = bl->size;
    e[3] = bl->raw;
    for (int p = 0; p < 16; p++) {
      e[4 + 2 * p] = bl->patch[p].off | (uint32_t)bl->patch[p].buf << 16 |
                     (uint32_t)bl->patch[p].shift << 24;
      e[5 + 2 * p] = bl->patch[p].rel;
    }
  }
  w[XMV200_TF_T_BLOCKS] = nk ? words(k, nk * XMV200_TF_BLK) : 0;
  w[XMV200_TF_T_N_BLOCKS] = nk;
  free(k);

  w[XMV200_TF_T_PAGE] = t->page ? once(t->page, t->page_size) : 0;
  w[XMV200_TF_T_PAGE_SIZE] = t->page_size;
  w[XMV200_TF_T_LDC_TABLE] = t->ldc_table ? once(t->ldc_table, t->ldc_size) : 0;
  w[XMV200_TF_T_LDC_SIZE] = t->ldc_size;
  return append(w, sizeof(w)); /* never shared: one per entry */
}

static int in_family(const struct xmv200_sns *s, const char *family) {
  return s->tuning && s->tuning->chip && !strcmp(s->tuning->chip, family);
}

static int pack(const char *family, const char *path) {
  uint32_t hdr[XMV200_TF_HDR] = {XMV200_TF_MAGIC0, XMV200_TF_MAGIC1,
                                 XMV200_TF_VERSION};
  uint32_t *ent = calloc(xmv200_n_sensors + xmv200_n_dvp_pairs,
                         4 * XMV200_TF_ENT);
  int n = 0;

  append(hdr, sizeof(hdr));
  for (int pass = 0; pass < 2; pass++) {
    const struct xmv200_sns *tab = pass ? xmv200_dvp_pairs : xmv200_sensors;
    int nt = pass ? xmv200_n_dvp_pairs : xmv200_n_sensors;

    for (int i = 0; i < nt; i++) {
      uint32_t *e = ent + n * XMV200_TF_ENT;

      if (!in_family(&tab[i], family))
        continue;
      e[XMV200_TF_E_CHIP_ID] = tab[i].chip_id;
      e[XMV200_TF_E_NAME] = str(tab[i].name);
      e[XMV200_TF_E_TUNING] = pack_tuning(tab[i].tuning);
      e[XMV200_TF_E_FLAGS] = pass ? XMV200_TF_DVP_PAIR : 0;
      n++;
    }
  }
  if (!n) {
    fprintf(stderr, "no %s tunings\n", family);
    return 1;
  }
  hdr[XMV200_TF_H_FAMILY] = str(family);
  hdr[XMV200_TF_H_N_ENTRIES] = n;
  hdr[XMV200_TF_H_ENTRIES] = append(ent, 4 * XMV200_TF_ENT * n);
  hdr[XMV200_TF_H_SIZE] = len;
  memcpy(out, hdr, sizeof(hdr));
  free(ent);

  FILE *f = fopen(path, "wb");

  if (!f || fwrite(out, 1, len, f) != len || fclose(f)) {
    perror(path);
    return 1;
  }
  printf("%s: %d tunings, %u bytes (%u stored once)\n", path, n, len, saved);
  return 0;
}

/* ---- checking ---- */

static int bad;

#define SAME(what, a, b)                                                      \
  do {                                                                        \
    if ((a) != (b)) {                                                         \
      fprintf(stderr, "%s %s: %s differs\n", s->name, t->chip, what);         \
      bad++;                                                                  \
    }                                                                         \
  } while (0)

static void same_bytes(const struct xmv200_sns *s, const char *what,
                       const void *a, const void *b, size_t n) {
  const struct xmv200_sns_tuning *t = s->tuning;

  if ((!a) != (!b) || (a && memcmp(a, b, n))) {
    fprintf(stderr, "%s %s: %s differs\n", s->name, t->chip, what);
    bad++;
  }
}

static void same_tuning(const struct xmv200_sns *s,
                        const struct xmv200_sns_tuning *u) {
  const struct xmv200_sns_tuning *t = s->tuning;

  SAME("chip", strcmp(t->chip, u->chip), 0);
  SAME("width", t->width, u->width);
  SAME("height", t->height, u->height);
  same_bytes(s, "sns_clk", t->sns_clk, u->sns_clk, sizeof(t->sns_clk));
  for (int i = 0; i < 2; i++) {
    SAME("n_pll", t->n_pll[i], u->n_pll[i]);
    same_bytes(s, "pll", t->pll[i], u->pll[i],
               t->n_pll[i] * sizeof(*t->pll[i]));
  }
  SAME("n_mipi", t->n_mipi, u->n_mipi);
  same_bytes(s, "mipi", t->mipi, u->mipi, t->n_mipi * sizeof(*t->mipi));
  SAME("mipi_ctrl", t->mipi_ctrl, u->mipi_ctrl);
  SAME("vi_sync", t->vi_sync, u->vi_sync);
  same_bytes(s, "comm", t->comm, u->comm, sizeof(t->comm));
  same_bytes(s, "chn_init", t->chn_init, u->chn_init, sizeof(t->chn_init));
  SAME("n_chn_init", t->n_chn_init, u->n_chn_init);
  same_bytes(s, "chn_attr", t->chn_attr, u->chn_attr, sizeof(t->chn_attr));
  same_bytes(s, "chn_size", t->chn_size, u->chn_size, sizeof(t->chn_size));
  SAME("n_chn_size", t->n_chn_size, u->n_chn_size);
  SAME("dgain", t->dgain, u->dgain);
  same_bytes(s, "gain", t->gain, u->gain, sizeof(t->gain));
  same_bytes(s, "ldc", t->ldc, u->ldc, sizeof(t->ldc));
  same_bytes(s, "sel", t->sel, u->sel, sizeof(t->sel));
  SAME("n_bufs", t->n_bufs, u->n_bufs);
  for (int i = 0; i < t->n_bufs && i < u->n_bufs; i++) {
    SAME("buf name", strcmp(t->bufs[i].name, u->bufs[i].name), 0);
    SAME("buf size", t->bufs[i].size, u->bufs[i].size);
  }
  SAME("n_runs", t->n_runs, u->n_runs);
  for (int i = 0; i < t->n_runs && i < u->n_runs; i++) {
    SAME("run n", t->runs[i].n, u->runs[i].n);
    same_bytes(s, "run", t->runs[i].regs, u->runs[i].regs,
               t->runs[i].n * sizeof(*t->runs[i].regs));
  }
  SAME("exp_lines", t->exp_lines, u->exp_lines);
  SAME("n_program", t->n_program, u->n_program);
  same_bytes(s, "program", t->program, u->program, 2 * t->n_program);
  /* the loaded count is the file's (u->n_blocks), which need not be what
   * the source's program names: compare it, and only the blocks both have */
  SAME("n_blocks", n_blocks(t), u->n_blocks);
  for (int i = 0; i < n_blocks(t) && i < u->n_blocks; i++) {
    const struct xmv200_isp_block *a = &t->blocks[i], *b = &u->blocks[i];

    SAME("block cmd", a->cmd, b->cmd);
    SAME("block size", a->size, b->size);
    SAME("block raw", a->raw, b->raw);
    same_bytes(s, "block data", a->data, b->data, a->size);
    same_bytes(s, "block patches", a->patch, b->patch, sizeof(a->patch));
  }
  SAME("page_size", t->page_size, u->page_size);
  same_bytes(s, "page", t->page, u->page, t->page_size);
  SAME("ldc_size", t->ldc_size, u->ldc_size);
  same_bytes(s, "ldc_table", t->ldc_table, u->ldc_table, t->ldc_size);
}

static int check(const char *family, const char *path) {
  char dir[512];
  const char *slash = strrchr(path, '/');
  int n = 0, np = 0;

  char want[64];

  snprintf(want, sizeof(want), "%s.bin", family);
  if (!slash || strcmp(slash + 1, want)) {
    fprintf(stderr, "%s: must be <dir>/%s\n", path, want);
    return 1;
  }
  snprintf(dir, sizeof(dir), "%.*s", (int)(slash - path), path);
  xmv200_tunings_dir(dir);
  if (xmv200_tunings_load(family))
    return 1;
  for (int pass = 0; pass < 2; pass++) {
    const struct xmv200_sns *tab = pass ? xmv200_dvp_pairs : xmv200_sensors;
    const struct xmv200_sns *got = pass ? xmv200_sns_pairs : xmv200_sns_tab;
    int nt = pass ? xmv200_n_dvp_pairs : xmv200_n_sensors;
    int ng = pass ? xmv200_sns_n_pairs : xmv200_sns_n, k = 0;

    for (int i = 0; i < nt; i++) {
      if (!in_family(&tab[i], family))
        continue;
      if (k >= ng) {
        fprintf(stderr, "%s: %s missing\n", path, tab[i].name);
        return 1;
      }
      if (got[k].chip_id != tab[i].chip_id ||
          strcmp(got[k].name, tab[i].name)) {
        fprintf(stderr, "%s: entry %d is %s, not %s\n", path, k,
                got[k].name, tab[i].name);
        bad++;
      }
      same_tuning(&tab[i], got[k].tuning);
      k++;
    }
    if (k != ng) {
      fprintf(stderr, "%s: %d entries more than the sources\n", path, ng - k);
      bad++;
    }
    *(pass ? &np : &n) = k;
  }
  printf("%s: %d tunings and %d DVP pairs as their sources%s\n", path, n, np,
         bad ? ", but for the above" : "");
  return !!bad;
}

static int list(void) {
  const char *seen_f[16];
  int n = 0;

  for (int i = 0; i < xmv200_n_sensors; i++) {
    const char *c = xmv200_sensors[i].tuning->chip;
    int k = 0;

    while (k < n && strcmp(seen_f[k], c))
      k++;
    if (k == n && n < 16)
      printf("%s\n", seen_f[n++] = c);
  }
  return 0;
}

int main(int argc, char **argv) {
  if (argc == 4 && !strcmp(argv[1], "pack"))
    return pack(argv[2], argv[3]);
  if (argc == 4 && !strcmp(argv[1], "check"))
    return check(argv[2], argv[3]);
  if (argc == 2 && !strcmp(argv[1], "list"))
    return list();
  fprintf(stderr, "usage: %s pack FAMILY FILE | check FAMILY FILE | list\n",
          argv[0]);
  return 2;
}
