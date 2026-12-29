/* SPDX-License-Identifier: MIT */
/* Runs libxmv200 nn.c's parse() and validate() on a .dpu (XMV1 or
 * XMV3) on the build machine (MMZ stubbed): what the camera's runtime would refuse at load.
 *
 *   cc -I../../libraries/libxmv200 -o host_check host_check.c -lm
 *   ./host_check model.dpu
 */
#include "nn.c"

int xmv200_mmz_alloc(struct xmv200_buf *b, const char *n, uint32_t s,
                     int c) {
  (void)n;
  (void)c;
  b->virt = calloc(1, s);
  b->phys = 0x84000000;
  b->size = s;
  return b->virt ? 0 : -1;
}

void xmv200_mmz_free(struct xmv200_buf *b) { free(b->virt); }

int xmv200_mmz_flush(const struct xmv200_buf *b, uint32_t o, uint32_t l) {
  (void)b;
  (void)o;
  (void)l;
  return 0;
}

const char *xmv200_chip_name(void) { return "xm530v200"; }

int main(int argc, char **argv) {
  static uint8_t buf[32 << 20];
  struct xmv200_nn *nn = calloc(1, sizeof(*nn));
  FILE *f = argc == 2 ? fopen(argv[1], "rb") : NULL;
  size_t n;
  uint32_t pool;
  int p, v;

  if (!f || !nn)
    return 2;
  n = fread(buf, 1, sizeof(buf), f);
  fclose(f);
  memcpy(&pool, buf + 4, 4);
  p = parse(nn, buf, n);
  v = p ? -1 : validate(nn, buf, pool);
  printf("%s: parse %s, validate %s, %d layers, %d outputs\n", argv[1],
         p ? "FAILED" : "ok", v ? "FAILED" : "ok", nn->n_node, nn->n_out);
  return p || v;
}
