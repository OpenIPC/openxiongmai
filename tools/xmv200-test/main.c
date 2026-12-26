// SPDX-License-Identifier: MIT
/* xmv200-test: bring-up steps of the V200 pipeline without vendor userspace */
#include <fcntl.h>
#include <pthread.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "xmv200.h"

#ifdef REPLAY_DATA
int replay(int verbose);
#else
static int replay(int verbose) {
  fprintf(stderr, "built without REPLAY_DATA\n");
  return -1;
}
#endif

static int probe(void) {
  static const uint8_t addrs[] = {0x30, 0x32};

  for (int bus = 0; bus < 3; bus++)
    for (unsigned i = 0; i < sizeof(addrs); i++) {
      uint32_t hi, lo;

      if (xmv200_i2c_read(bus, addrs[i], 0x3107, 2, &hi, 1) ||
          xmv200_i2c_read(bus, addrs[i], 0x3108, 2, &lo, 1))
        continue;
      printf("i2c%d 0x%02x: id %02x%02x\n", bus, addrs[i], hi & 0xff,
             lo & 0xff);
    }
  return 0;
}

/* vpss.ko's 128-byte record: group, channel, then the command's fields */
struct vpss_rec {
  uint32_t grp, chn, timeout_ms, rsvd;
  uint32_t y, c, c2, fmt, stride, width, height, rsvd2;
  uint32_t pts_lo, pts_hi, vb, rsvd3[17];
};

#define VPSS_GET_CHN_FRAME 0x4080500e
#define VPSS_RELEASE_CHN_FRAME 0x4080500f
#define VPSS_SET_DEPTH 0x4080500d

static volatile int running = 1;

/* a 96x32 2-bit card at (16, 16) on each stream: red, green and white
 * bands, then a transparent quarter */
static void osd_card(int n) {
  static uint8_t bmp[32 * 96 / 4];
  static const uint8_t band[4] = {1, 2, 3, 0};
  struct xmv200_osd o = {
      .format = XMV200_OSD_2BIT,
      .x = 16,
      .y = 16,
      .width = 96,
      .height = 32,
      .color = {0, xmv200_osd_color(255, 0, 0, 255),
                xmv200_osd_color(0, 255, 0, 255),
                xmv200_osd_color(255, 255, 255, 255)},
  };

  /* XMV200_OSD_ENC=1: the XM535 encoder's own 2-bit overlay */
  if (getenv("XMV200_OSD_ENC"))
    o.format = XMV200_OSD_ENC_2BIT;
  for (int y = 0; y < 32; y++)
    for (int x = 0; x < 96; x++)
      bmp[y * 24 + x / 4] |= band[x / 24] << (6 - 2 * (x % 4));
  for (int s = 0; s < n; s++)
    if (xmv200_osd_create(s, &o) || xmv200_osd_bitmap(s, bmp, sizeof(bmp)) ||
        xmv200_osd_attach(s, s))
      fprintf(stderr, "osd %d: failed\n", s);
}

/* isp.ko's frame wait, as the vendor ISP thread runs it */
static void *isp_frames(void *p) {
  int fd = open("/dev/isp", O_RDWR);
  uint32_t arg[3];

  while (running && fd >= 0)
    if (ioctl(fd, 0x490a, arg) < 0)
      usleep(20000);
  return NULL;
}

static int grab(int grp, int chn, int count, const char *path) {
  int fd = open("/dev/vpss", O_RDWR), mem = open("/dev/mem", O_RDWR);
  FILE *out = path ? fopen(path, "wb") : NULL;

  if (fd < 0 || mem < 0)
    return -1;
  /* frames reach GetChnFrame only with a user queue on the channel */
  struct vpss_rec d = {.grp = grp, .chn = chn, .y = 2};
  ioctl(fd, VPSS_SET_DEPTH, &d);
  for (int i = 0; i < count; i++) {
    struct vpss_rec r = {.grp = grp, .chn = chn, .timeout_ms = 2000};
    int ret = ioctl(fd, VPSS_GET_CHN_FRAME, &r);

    if (ret < 0) {
      printf("frame %d: none (%d)\n", i, ret);
      continue;
    }
    printf("frame %d: %ux%u stride %u y %08x c %08x pts %u\n", i, r.width,
           r.height, r.stride, r.y, r.c, r.pts_lo);
    if (out && r.y && r.stride && r.height) {
      uint32_t len = r.stride * r.height * 3 / 2;
      uint32_t off = r.y & 0xfff;
      uint8_t *m = mmap(NULL, len + off, PROT_READ, MAP_SHARED, mem,
                        r.y & ~0xfffu);

      if (m != MAP_FAILED) {
        fwrite(m + off, 1, len, out);
        munmap(m, len + off);
      }
    }
    ioctl(fd, VPSS_RELEASE_CHN_FRAME, &r);
  }
  if (out)
    fclose(out);
  return 0;
}

/* the sensor modes there are tunings for on a chip, as a streamer lists
 * them */
static int modes(const char *chip) {
  static struct xmv200_sensor_mode m[256];
  int n = xmv200_sensor_modes(chip, m, 256);

  for (int i = 0; i < n && i < 256; i++)
    printf("%-9s %-30s %ux%u%s%s lanes %d\n", m[i].sensor, m[i].mode,
           m[i].width, m[i].height, m[i].hdr ? " hdr" : "",
           m[i].sync ? " sync" : "", m[i].lanes);
  return 0;
}

/* the board's pipeline from libxmv200 alone, n frames of its streams to
 * files */
static int run(const char *board, int n, int osd) {
  /* the board's pipeline from libxmv200 alone, its streams to files */
  static uint8_t buf[2 << 20];
  struct xmv200_board_info info;
  struct xmv200_venc *e[XMV200_MAX_STREAMS];
  FILE *out[XMV200_MAX_STREAMS];
  int got[XMV200_MAX_STREAMS] = {0};
  int done = 0;

  struct xmv200_layout l = {0};
  int r;

  /* a board's name, or a layout file */
  if (strchr(board, '/') || strstr(board, ".conf")) {
    static char text[8192];
    FILE *lf = fopen(board, "r");
    size_t len = lf ? fread(text, 1, sizeof(text) - 1, lf) : 0;

    if (lf)
      fclose(lf);
    text[len] = 0;
    r = !lf || xmv200_layout_parse(text, &l);
  } else {
    r = xmv200_board_layout(board, &l);
  }
  if (!r)
    r = xmv200_layout_start(&l, &info);
  xmv200_layout_free(&l); /* the start keeps nothing of it */
  if (r) {
    fprintf(stderr, "board %s: start failed\n", board);
    return 1;
  }
  if (osd)
    osd_card(info.n_streams);
  for (int s = 0; s < info.n_streams; s++) {
    char path[32];

    /* XMV200_CODEC=h264 (Baseline) or h264main (Main, CABAC): H.264 (the
     * H1's) in place of H.265 */
    const char *codec = getenv("XMV200_CODEC");
    int h264 = codec && !strncmp(codec, "h264", 4);

    snprintf(path, sizeof(path), "/tmp/stream%d.%s", s, h264 ? "h264" : "h265");
    out[s] = fopen(path, "wb");
    if ((h264 ? xmv200_venc_create_h264
              : xmv200_venc_create)(&e[s], info.stream[s].width,
                                    info.stream[s].height, info.fps, 35,
                                    2 * info.fps)) {
      fprintf(stderr, "venc %d: create failed\n", s);
      return 1;
    }
    if (h264 && !strcmp(codec, "h264main"))
      xmv200_venc_set_cabac(e[s], 1);
  }
  /* XMV200_SNAP=S: a JPEG of stream S's fifth picture, /tmp/snap.jpg */
  const char *snap = getenv("XMV200_SNAP");
  struct xmv200_jpeg *jpeg = NULL;
  int snap_s = snap ? atoi(snap) : -1;

  if (snap_s >= 0 && snap_s < info.n_streams &&
      xmv200_jpeg_create(&jpeg, info.stream[snap_s].width,
                         info.stream[snap_s].height))
    fprintf(stderr, "jpeg: create failed\n");
  /* XMV200_RC="cbr:KBPS", "vbr:KBPS[:QP]" or "qp:QP": stream 0's rate
   * control */
  const char *rcs = getenv("XMV200_RC");
  if (rcs && info.n_streams) {
    struct xmv200_venc_rc rc = {0};
    unsigned a = 0, b = 0;
    char m[4] = "";

    sscanf(rcs, "%3[a-z]:%u:%u", m, &a, &b);
    rc.mode = !strcmp(m, "cbr")   ? XMV200_RC_CBR
              : !strcmp(m, "vbr") ? XMV200_RC_VBR
                                  : XMV200_RC_FIXQP;
    if (rc.mode == XMV200_RC_FIXQP)
      rc.qp = a;
    else
      rc.kbps = a, rc.qp = b;
    if (xmv200_venc_set_rc(e[0], &rc))
      fprintf(stderr, "XMV200_RC=%s: not taken\n", rcs);
  }
  /* XMV200_SLOW=FPS: the slow shutter, down to FPS in the dark */
  const char *slow = getenv("XMV200_SLOW");
  if (slow && xmv200_ae_set_slow_shutter(atoi(slow)))
    fprintf(stderr, "XMV200_SLOW=%s: not taken\n", slow);
  /* XMV200_IMAGE="brightness,contrast,saturation,hue,sharpness,mirror,
   * flip,mono,anti_flicker" (the defaults where empty): set once a few
   * pictures are out */
  const char *ims = getenv("XMV200_IMAGE");
  struct xmv200_image im;

  xmv200_image_defaults(&im);
  if (ims) {
    uint8_t *field[] = {&im.brightness, &im.contrast, &im.saturation,
                        &im.hue,        &im.sharpness, &im.mirror,
                        &im.flip,       &im.mono,      &im.anti_flicker};
    const char *q = ims;

    for (unsigned k = 0; k < sizeof(field) / sizeof(field[0]) && *q; k++) {
      if (*q != ',')
        *field[k] = strtoul(q, NULL, 0);
      q = strchr(q, ',');
      if (!q)
        break;
      q++;
    }
  }
  for (int i = 0; i < 4 * n * info.n_streams / 2 && done < info.n_streams;
       i++) {
    struct xmv200_frame f;
    int len;

    if (xmv200_frame_get(&f)) {
      printf("frame %d: none\n", i);
      continue;
    }
    xmv200_ae_frame(&f);
    /* XMV200_AE=1: AE's state every 8 frames */
    if (getenv("XMV200_AE") && i % (4 * (int)info.n_streams) == 0) {
      struct xmv200_ae_info ae;
      int src = xmv200_ae_state(0, &ae);

      printf("ae frame %d: %s luma %u lines %u gain %u.%02ux of %ux%s\n", i,
             src == 1 ? "stats" : "frames", ae.luma, ae.lines, ae.gain >> 8,
             (ae.gain & 0xff) * 100 / 256, ae.gain_max >> 8,
             ae.at_max ? " (at max)" : "");
      uint16_t wg[3], ct;

      if (!xmv200_awb_state(0, wg, &ct))
        printf("awb frame %d: gains %u %u %u ct %u\n", i, wg[0], wg[1],
               wg[2], ct);
    }
    /* XMV200_BD=level: blind detection on sensor 0, what it saw printed */
    if (getenv("XMV200_BD") && i == 0)
      printf("bd: %d\n", xmv200_bd_set(0, 1, atoi(getenv("XMV200_BD"))));
    if (getenv("XMV200_BD") && i % (8 * (int)info.n_streams) == 0 && i) {
      static const char *const what[] = {"nothing", "change", "bright",
                                         "dark"};
      int b = xmv200_bd_get(0);

      printf("bd frame %d: %s\n", i, b < 0 ? "off" : what[b & 3]);
    }
    /* XMV200_MD=level: motion detection on sensor 0, its state printed */
    if (getenv("XMV200_MD") && i == 0) {
      struct xmv200_md m = {1, (uint8_t)atoi(getenv("XMV200_MD")),
                            {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff}};

      printf("md: %d\n", xmv200_md_set(0, &m));
    }
    if (getenv("XMV200_MD") && i % (8 * (int)info.n_streams) == 0 && i) {
      struct xmv200_md_state ms;

      if (!xmv200_md_get(0, &ms))
        printf("md frame %d: motion %u %u%% events %u blocks %02x %02x %02x "
               "%02x %02x %02x %02x %02x\n",
               i, ms.motion, ms.percent, ms.events, ms.blocks[0],
               ms.blocks[1], ms.blocks[2], ms.blocks[3], ms.blocks[4],
               ms.blocks[5], ms.blocks[6], ms.blocks[7]);
    }
    /* XMV200_MASK="x,y,w,h[,color]": a privacy mask over sensor 0, in
     * thousandths of its picture */
    if (getenv("XMV200_MASK") && i == 2 * (int)info.n_streams) {
      struct xmv200_mask mk = {0, 0, 0, 0, 0, 0x108080};
      char *q = (char *)getenv("XMV200_MASK");
      uint32_t *v[] = {&mk.x, &mk.y, &mk.width, &mk.height, &mk.color};

      for (unsigned k = 0; k < 5 && q && *q; k++) {
        *v[k] = strtoul(q, &q, 0);
        if (*q == ',')
          q++;
      }
      printf("mask: %d\n", xmv200_mask_set(0, &mk));
    }
    /* ...moved, then cleared */
    if (getenv("XMV200_MASK") && i == 6 * (int)info.n_streams) {
      struct xmv200_mask mk = {0, 500, 500, 100, 100, 0x108080};

      printf("mask moved: %d\n", xmv200_mask_set(0, &mk));
    }
    if (getenv("XMV200_MASK") && i == 10 * (int)info.n_streams)
      printf("mask cleared: %d\n", xmv200_mask_clear(0));
    if (ims && i == 2 * (int)info.n_streams) {
      struct xmv200_image got;

      printf("image controls: %d\n", xmv200_image_set(&im));
      xmv200_image_get(&got);
      printf("image: b %u c %u s %u h %u sh %u mirror %u flip %u mono %u "
             "flicker %u\n",
             got.brightness, got.contrast, got.saturation, got.hue,
             got.sharpness, got.mirror, got.flip, got.mono, got.anti_flicker);
    }
    if (jpeg && (int)f.chn == snap_s && got[f.chn] == 4) {
      int jl = xmv200_jpeg_encode(jpeg, &f, 80, buf, sizeof(buf));
      FILE *jf = jl > 0 ? fopen("/tmp/snap.jpg", "wb") : NULL;

      printf("snapshot of stream %d: %d bytes\n", snap_s, jl);
      if (jf) {
        fwrite(buf, 1, jl, jf);
        fclose(jf);
      }
    }
    len = (int)f.chn < info.n_streams
              ? xmv200_venc_encode(e[f.chn], &f, buf, sizeof(buf))
              : -1;
    xmv200_frame_release(&f);
    if (len < 0) {
      printf("frame %d: chn %u %ux%u not encoded\n", i, f.chn, f.width,
             f.height);
      continue;
    }
    fwrite(buf, 1, len, out[f.chn]);
    if (++got[f.chn] == n)
      done++;
    if (got[f.chn] <= 2 || got[f.chn] % 10 == 0) {
      struct xmv200_venc_stats st;

      xmv200_venc_get_stats(e[f.chn], &st);
      printf("stream %u frame %d: %d bytes, qp %u, %u kbit/s\n", f.chn,
             got[f.chn], len, st.qp, st.kbps);
    }
  }
  for (int s = 0; s < info.n_streams; s++) {
    fclose(out[s]);
    xmv200_venc_destroy(e[s]);
    printf("stream %d: %d frames\n", s, got[s]);
  }
  xmv200_jpeg_destroy(jpeg);
  return 0;
}

/* a second of input: its level and frequency (zero crossings), through
 * G.711 and back, then played */
static int audio(uint32_t rate) {
  static int16_t pcm[32000], back[32000];
  static uint8_t g[32000];
  int n, cross = 0;
  double sum = 0, err = 0;

  if (xmv200_audio_open(rate, 1, 1)) {
    fprintf(stderr, "audio: open failed\n");
    return 1;
  }
  xmv200_audio_set_gain(80);
  xmv200_audio_set_volume(80);
  n = xmv200_audio_read(pcm, rate);
  if (n <= 0) {
    fprintf(stderr, "audio: read failed\n");
    return 1;
  }
  for (int i = 0; i < n; i++) {
    sum += (double)pcm[i] * pcm[i];
    if (i && (pcm[i - 1] < 0) != (pcm[i] < 0))
      cross++;
  }
  xmv200_g711_encode(pcm, n, g, 0);
  xmv200_g711_decode(g, n, back, 0);
  for (int i = 0; i < n; i++)
    err += (double)(back[i] - pcm[i]) * (back[i] - pcm[i]);
  printf("audio: %d samples, rms %.0f, %d Hz, A-law snr %.1f dB\n", n,
         sqrt(sum / n), cross * (int)rate / n / 2,
         err ? 10 * log10(sum / err) : 99.0);
  printf("audio: played %d, %d queued\n", xmv200_audio_write(pcm, n),
         xmv200_audio_queued());
  xmv200_audio_close();
  return 0;
}

/* a board's pictures as venc.ko queues them, not encoded: each one's
 * channel, size and addresses, and the first of each channel to
 * /tmp/frame<chn>.yuv (NV12, from /dev/mem) */
static int frames(const char *board, int n) {
  struct xmv200_board_info info;
  struct xmv200_layout l = {0};
  int mem = open("/dev/mem", O_RDWR), dumped[8] = {0}, got = 0;

  if (xmv200_board_layout(board, &l) || xmv200_layout_start(&l, &info)) {
    xmv200_layout_free(&l);
    fprintf(stderr, "board %s: start failed\n", board);
    return 1;
  }
  xmv200_layout_free(&l);
  for (int i = 0; i < 4 * n && got < n; i++) {
    struct xmv200_frame f;

    if (xmv200_frame_get(&f)) {
      printf("frame %d: none\n", i);
      continue;
    }
    got++;
    printf("frame %d: chn %u %ux%u stride %u y %08x c %08x pts %llu\n", i,
           f.chn, f.width, f.height, f.stride, f.y, f.c,
           (unsigned long long)f.pts);
    if (f.chn < 8 && !dumped[f.chn]++ && mem >= 0 && f.stride && f.height) {
      char path[32];
      FILE *out;

      snprintf(path, sizeof(path), "/tmp/frame%u.yuv", f.chn);
      out = fopen(path, "wb");
      for (int plane = 0; out && plane < 2; plane++) {
        uint32_t a = plane ? f.c : f.y,
                 len = f.stride * f.height / (plane ? 2 : 1), off = a & 0xfff;
        uint8_t *m = mmap(NULL, len + off, PROT_READ, MAP_SHARED, mem,
                          a & ~0xfffu);

        if (m != MAP_FAILED) {
          fwrite(m + off, 1, len, out);
          munmap(m, len + off);
        }
      }
      if (out)
        fclose(out);
    }
    xmv200_frame_release(&f);
  }
  xmv200_layout_stop();
  return got ? 0 : 1;
}

/* xmv200_sensor_switch on its own thread, as a streamer calls it while its
 * frames go on: sensor c to its other lens and back, times over, 2 s apart */
static struct {
  int c, times, failed;
  volatile int done;
} sw;

static uint64_t now_ms(void) {
  struct timespec t;

  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* the capture's counts, isp.ko's, on one line per channel */
static void vicu(const char *when) {
  FILE *f = fopen("/proc/umap/isp", "r");
  char line[160];
  int in = 0, v[2];

  while (f && fgets(line, sizeof(line), f)) {
    if (line[0] == '[')
      in = !!strstr(line, "VICU_info");
    else if (in && sscanf(line, "%d %d", &v[0], &v[1]) == 2)
      printf("  %s vicu %s", when, line);
  }
  if (f)
    fclose(f);
}

/* is channel c's capture counting? */
static int counting(int c) {
  int n[2] = {-1, -1};

  for (int k = 0; k < 2; k++) {
    FILE *f = fopen("/proc/umap/isp", "r");
    char line[160];
    int in = 0, v[3];

    while (f && fgets(line, sizeof(line), f))
      if (line[0] == '[')
        in = !!strstr(line, "VICU_info");
      else if (in && sscanf(line, "%d %*s %d", &v[0], &v[1]) == 2 && v[0] == c)
        n[k] = v[1];
    if (f)
      fclose(f);
    if (!k)
      usleep(500000);
  }
  return n[0] >= 0 && n[1] != n[0];
}

/* a stalled channel 1: what its capture says, twice, and whether its reset
 * (isp.ko's at a stop: 0x30054020) brings it back */
static void stalled(void) {
  static const uint16_t at[] = {0x4c, 0x5c, 0x08, 0x40, 0x50, 0x80, 0x90, 0x94};

  for (int k = 0; k < 2; k++) {
    printf("  stalled: 0x300570xx");
    for (unsigned i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
      uint32_t v = 0;

      xmv200_reg_read(0x30057000 + at[i], &v);
      printf(" %02x=%x", at[i], v);
    }
    printf("\n");
    usleep(130000);
  }
  xmv200_reg_write(0x30054020, 1);
  printf("  stalled: after the capture's reset: %s\n",
         counting(1) ? "counting" : "still stalled");
}

static void *switcher(void *p) {
  uint32_t seed = (uint32_t)now_ms();

  vicu("start");
  for (int i = 0; i < sw.times; i++) {
    uint64_t t0;
    int r, to, ms;

    seed = seed * 1103515245 + 12345; /* at any moment of a frame */
    usleep(1500000 + (seed >> 16) % 500 * 1000);
    to = !xmv200_sensor_active(sw.c);
    t0 = now_ms();
    r = xmv200_sensor_switch(sw.c, to);
    ms = (int)(now_ms() - t0);
    const int ok = counting(sw.c);

    printf("switch %d: lens %d: %d, %d ms, %s\n", i + 1, to, r, ms,
           ok ? "counting" : "STALLED");
    if (!ok) {
      sw.failed++;
      if (sw.c == 1)
        stalled();
    } else if (r) {
      sw.failed++;
    }
    fflush(stdout);
  }
  vicu("end");
  printf("%d of %d switches failed\n", sw.failed, sw.times);
  sw.done = 1;
  return NULL;
}

/* each stream's frames, and its longest wait for one, over the switches */
static int switches(const char *path, int c, int times) {
  static char text[8192];
  struct xmv200_board_info info;
  struct xmv200_layout l;
  uint64_t last[XMV200_MAX_STREAMS] = {0}, gap[XMV200_MAX_STREAMS] = {0};
  int got[XMV200_MAX_STREAMS] = {0}, r = 0;
  FILE *f = fopen(path, "r");
  pthread_t t;

  if (!f || !fread(text, 1, sizeof(text) - 1, f)) {
    fprintf(stderr, "%s: cannot read\n", path);
    return 1;
  }
  fclose(f);
  if (xmv200_layout_parse(text, &l))
    return 1;
  if (xmv200_layout_start(&l, &info) || xmv200_sensor_active(c) < 0) {
    fprintf(stderr, "%s: no start, or sensor %d has one lens\n", path, c);
    xmv200_layout_free(&l);
    xmv200_layout_stop();
    return 1;
  }
  xmv200_layout_free(&l);
  sw.c = c;
  sw.times = times;
  if (pthread_create(&t, NULL, switcher, NULL)) {
    fprintf(stderr, "no thread to switch from\n");
    xmv200_layout_stop();
    return 1;
  }
  while (!sw.done) {
    struct xmv200_frame fr;
    uint64_t now;

    if (xmv200_frame_get(&fr))
      continue;
    now = now_ms();
    if (fr.chn < XMV200_MAX_STREAMS) {
      if (last[fr.chn] && now - last[fr.chn] > gap[fr.chn])
        gap[fr.chn] = now - last[fr.chn];
      last[fr.chn] = now;
      got[fr.chn]++;
    }
    xmv200_ae_frame(&fr);
    xmv200_frame_release(&fr);
  }
  pthread_join(t, NULL);
  for (int s = 0; s < info.n_streams; s++) {
    /* a stream that stopped for good has its gap still open */
    uint64_t open_ms = last[s] ? now_ms() - last[s] : 0;

    printf("stream %d: %d frames, longest wait %d ms, last one %d ms ago\n",
           s, got[s], (int)gap[s], (int)open_ms);
    r |= !got[s] || open_ms > 1000;
  }
  xmv200_layout_stop();
  return r || sw.failed;
}

int main(int argc, char **argv) {
  /* XMV200_TUNINGS=DIR: the sensor tunings' files (<family>.bin) from DIR
   * rather than /usr/share/xmv200 */
  if (getenv("XMV200_TUNINGS"))
    xmv200_tunings_dir(getenv("XMV200_TUNINGS"));
  if (argc > 1 && !strcmp(argv[1], "probe"))
    return probe();
  if (argc > 1 && !strcmp(argv[1], "modes"))
    return modes(argc > 2 ? argv[2] : NULL);
  if (argc > 1 && !strcmp(argv[1], "replay")) {
    pthread_t t;

    if (replay(argc > 2 && !strcmp(argv[2], "-v"))) {
      fprintf(stderr, "replay failed\n");
      return 1;
    }
    pthread_create(&t, NULL, isp_frames, NULL);
    grab(0, 0, 3, "/tmp/g0c0.yuv");
    grab(1, 0, 3, "/tmp/g1c0.yuv");
    grab(1, 1, 3, "/tmp/g1c1.yuv");
    running = 0;
    return 0;
  }
  if (argc > 1 && !strcmp(argv[1], "encode")) {
    /* the recorded board: main 2304x2592 (two sensors spliced) on venc
     * channel 0, sub 640x720 on channel 1 */
    /* the main stream's room (half its luma picture, 2.85 MiB) and the
     * headers */
    static uint8_t buf[4 << 20];
    struct xmv200_venc *e[2];
    FILE *out[2] = {fopen("/tmp/main.h265", "wb"), fopen("/tmp/sub.h265", "wb")};
    int n = argc > 2 ? atoi(argv[2]) : 30, got[2] = {0, 0};
    pthread_t t;

    if (replay(0)) {
      fprintf(stderr, "replay failed\n");
      return 1;
    }
    pthread_create(&t, NULL, isp_frames, NULL);
    if (xmv200_venc_create(&e[0], 2304, 2592, 12, 35, 24) ||
        xmv200_venc_create(&e[1], 640, 720, 12, 35, 24)) {
      fprintf(stderr, "venc create failed\n");
      return 1;
    }
    for (int i = 0; i < 4 * n && (got[0] < n || got[1] < n); i++) {
      struct xmv200_frame f;
      uint32_t chn;
      int len;

      if (xmv200_frame_get(&f)) {
        printf("frame %d: none\n", i);
        continue;
      }
      chn = f.chn;
      len = chn < 2 ? xmv200_venc_encode(e[chn], &f, buf, sizeof(buf)) : -1;
      xmv200_frame_release(&f);
      if (len < 0) {
        printf("frame %d: chn %u len %d\n", i, chn, len);
        continue;
      }
      fwrite(buf, 1, len, out[chn]);
      if (got[chn]++ < 3 || i % 10 == 0)
        printf("chn %u frame %d: %d bytes\n", chn, got[chn], len);
    }
    fclose(out[0]);
    fclose(out[1]);
    running = 0;
    return 0;
  }
  if (argc > 1 && !strcmp(argv[1], "audio"))
    return audio(argc > 2 ? atoi(argv[2]) : 8000);
  if (argc > 2 && !strcmp(argv[1], "run")) {
    /* run BOARD [N [osd]] [then BOARD2 [N2]]: BOARD2 after stopping BOARD,
     * in the same process */
    int n = argc > 3 ? atoi(argv[3]) : 30, k = 4, r;

    r = run(argv[2], n, argc > 4 && !strcmp(argv[4], "osd"));
    while (k < argc && strcmp(argv[k], "then"))
      k++;
    if (!r && k + 1 < argc) {
      xmv200_layout_stop();
      printf("stopped; then %s\n", argv[k + 1]);
      r = run(argv[k + 1], k + 2 < argc ? atoi(argv[k + 2]) : n, 0);
    }
    xmv200_layout_stop();
    return r;
  }
  if (argc > 2 && !strcmp(argv[1], "frames"))
    return frames(argv[2], argc > 3 ? atoi(argv[3]) : 10);
  if (argc > 3 && !strcmp(argv[1], "switch"))
    return switches(argv[2], atoi(argv[3]), argc > 4 ? atoi(argv[4]) : 4);
  if (argc > 2 && !strcmp(argv[1], "layout")) {
    /* a board's layout as text, to start a layout file from */
    struct xmv200_layout l;
    static char text[8192];

    if (xmv200_board_layout(argv[2], &l))
      return 1;
    xmv200_layout_format(&l, text, sizeof(text));
    fputs(text, stdout);
    return 0;
  }
  fprintf(stderr,
          "usage: %s probe | modes [chip] | run <board|layout file> [frames [osd]] | "
          "layout <board> | frames <board> [n] | "
          "switch <layout file> <sensor> [times]"
          " | replay | encode [n]\n",
          argv[0]);
  return 1;
}
