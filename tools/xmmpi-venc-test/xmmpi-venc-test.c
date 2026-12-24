/*
 * Encodes what a VI channel delivers with libmpi's XM_MPI_VENC_* calls, the
 * way an application written for the vendor's SDK does: H.264 or H.265 from
 * VI channel 0 and, with -j, a JPEG every second from the same channel.
 *
 * It doesn't set the sensor, the ISP or VI up: a streamer must have run, and
 * be stopped (capture goes on without it).
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "re_common.h"
#include "re_venc.h"
#include "re_vi.h"

#define CHECK(call)                                                            \
  do {                                                                         \
    XM_S32 r = (call);                                                         \
    if (r != XM_SUCCESS) {                                                     \
      fprintf(stderr, "%s: 0x%08x\n", #call, (unsigned)r);                     \
      return 1;                                                                \
    }                                                                          \
  } while (0)
/* a call that must be refused */
#define REFUSED(call, err)                                                     \
  do {                                                                         \
    XM_S32 r = (call);                                                         \
    if (r != (err)) {                                                          \
      fprintf(stderr, "%s: 0x%08x, not %s\n", #call, (unsigned)r, #err);       \
      return 1;                                                                \
    }                                                                          \
  } while (0)

/* Gets a frame and writes it; returns its packs' types as text, or NULL */
static const char *take(VENC_CHN chn, FILE *f, XM_BOOL block, long *bytes) {
  static char types[64];
  VENC_PACK_S packs[4];
  VENC_STREAM_S st = {.pstPack = packs, .u32PackCount = 4};
  size_t at = 0;
  XM_S32 r = XM_MPI_VENC_GetStream(chn, &st, block);

  if (r != XM_SUCCESS) {
    if (r != XM_ERR_VENC_BUF_EMPTY)
      fprintf(stderr, "XM_MPI_VENC_GetStream(%d): 0x%08x\n", chn, (unsigned)r);
    return NULL;
  }
  for (XM_U32 i = 0; i < st.u32PackCount; i++) {
    at += snprintf(types + at, sizeof(types) - at, " %d",
                   (int)packs[i].DataType.enH264EType);
    *bytes += packs[i].u32Len;
    if (f &&
        fwrite(packs[i].pu8Addr, 1, packs[i].u32Len, f) != packs[i].u32Len) {
      perror("write");
      return NULL;
    }
  }
  if (XM_MPI_VENC_ReleaseStream(chn, &st) != XM_SUCCESS)
    return NULL;
  return types;
}

int main(int argc, char **argv) {
  int w = 1920, h = 1080, n = 100, fps = 20, kbps = 2000, h265 = 0, jpeg = 0;
  const char *out = "/tmp/mpi.h26x";
  VENC_CHN_ATTR_S attr = {0};
  VENC_CHN_STAT_S stat;
  long bytes = 0, jbytes = 0;
  int opt, i;

  while ((opt = getopt(argc, argv, "w:h:n:f:b:Hjo:")) != -1)
    switch (opt) {
    case 'w':
      w = atoi(optarg);
      break;
    case 'h':
      h = atoi(optarg);
      break;
    case 'n':
      n = atoi(optarg);
      break;
    case 'f':
      fps = atoi(optarg);
      break;
    case 'b':
      kbps = atoi(optarg);
      break;
    case 'H':
      h265 = 1;
      break;
    case 'j':
      jpeg = 1;
      break;
    case 'o':
      out = optarg;
      break;
    default:
      fprintf(stderr,
              "usage: %s [-w width] [-h height] (VI channel 0's) [-n frames] "
              "[-f fps] [-b kbps] [-H] (H.265) [-j] (JPEGs too, to "
              "/tmp/mpi.jpg) [-o file]\n",
              argv[0]);
      return 2;
    }

  CHECK(XM_MPI_VENC_Init());
  CHECK(XM_MPI_VI_EnableChn(0));

  REFUSED(XM_MPI_VENC_StartRecvPic(1), XM_ERR_VENC_UNEXIST);
  attr.stVeAttr.enType = h265 ? PT_H265 : PT_H264;
  attr.stVeAttr.stAttrH264e = (VENC_ATTR_H264_S){.u32MaxPicWidth = w,
                                                 .u32MaxPicHeight = h,
                                                 .u32Profile = h265 ? 0 : 1,
                                                 .bByFrame = XM_TRUE,
                                                 .u32PicWidth = w,
                                                 .u32PicHeight = h};
  attr.stRcAttr.enRcMode = h265 ? VENC_RC_MODE_H265CBR : VENC_RC_MODE_H264CBR;
  attr.stRcAttr.stAttrH264Cbr = (VENC_ATTR_H264_CBR_S){.u32Gop = 2 * fps,
                                                       .u32SrcFrmRate = fps,
                                                       .fr32DstFrmRate = fps,
                                                       .u32BitRate = kbps};
  CHECK(XM_MPI_VENC_CreateGroup(0));
  CHECK(XM_MPI_VENC_CreateChn(0, &attr));
  REFUSED(XM_MPI_VENC_CreateChn(0, &attr), XM_ERR_VENC_EXIST);
  CHECK(XM_MPI_VENC_RegisterChn(0, 0));
  REFUSED(XM_MPI_VENC_DestroyGroup(0), XM_ERR_VENC_BUSY);
  if (jpeg) {
    VENC_CHN_ATTR_S ja = {.stVeAttr = {.enType = PT_JPEG}};

    ja.stVeAttr.stAttrJpeg.u32PicWidth = w;
    ja.stVeAttr.stAttrJpeg.u32PicHeight = h;
    CHECK(XM_MPI_VENC_CreateChn(1, &ja));
    /* from VI channel 0 as well, not its own number's */
    CHECK(XM_MPI_VENC_RegisterChn(0, 1));
  }

  FILE *f = fopen(out, "wb");
  if (!f) {
    perror(out);
    return 1;
  }
  CHECK(XM_MPI_VENC_StartRecvPic(0));
  for (i = 0; i < n; i++) {
    const char *types;

    if (jpeg && i % fps == 0)
      CHECK(XM_MPI_VENC_StartRecvPicEx(1, &(VENC_RECV_PIC_PARAM_S){1}));
    if (i == n / 2 + 3)
      CHECK(XM_MPI_VENC_RequestIDR(0));
    /* three ways to wait, all of which must work */
    if (i % 3 == 0) {
      CHECK(XM_MPI_VENC_SelectData());
    } else if (i % 3 == 1) {
      struct pollfd p = {.fd = XM_MPI_VENC_GetFd(0), .events = POLLIN};

      if (poll(&p, 1, 2000) != 1) {
        fprintf(stderr, "no frame in 2 s\n");
        return 1;
      }
      CHECK(XM_MPI_VENC_Query(0, &stat));
      if (!stat.u32LeftStreamFrames || !stat.u32CurPacks) {
        fprintf(stderr, "a frame waits, but not by XM_MPI_VENC_Query\n");
        return 1;
      }
    }
    if (!(types = take(0, f, XM_TRUE, &bytes)))
      return 1;
    if (strlen(types) > 2)
      printf("frame %d: packs%s\n", i, types);
    if (jpeg) {
      FILE *j = fopen("/tmp/mpi.jpg.new", "wb");
      const char *got = j ? take(1, j, XM_FALSE, &jbytes) : NULL;

      if (j)
        fclose(j);
      if (got)
        rename("/tmp/mpi.jpg.new", "/tmp/mpi.jpg");
    }
  }
  CHECK(XM_MPI_VENC_StopRecvPic(0));
  while (take(0, f, XM_TRUE, &bytes)) /* ends: it is stopped */
    i++;
  fclose(f);
  unlink("/tmp/mpi.jpg.new");

  /* a change while stopped, and the stream begins anew */
  attr.stRcAttr.stAttrH264Cbr.u32BitRate = kbps / 2;
  CHECK(XM_MPI_VENC_SetChnAttr(0, &attr));
  CHECK(XM_MPI_VENC_StartRecvPic(0));
  long more = 0;
  const char *types = take(0, NULL, XM_TRUE, &more);
  if (!types || strlen(types) <= 2) {
    fprintf(stderr, "no parameter sets after a restart\n");
    return 1;
  }
  CHECK(XM_MPI_VENC_StopRecvPic(0));
  if (jpeg)
    CHECK(XM_MPI_VENC_DestroyChn(1));
  CHECK(XM_MPI_VENC_UnRegisterChn(0));
  CHECK(XM_MPI_VENC_DestroyChn(0));
  CHECK(XM_MPI_VENC_DestroyGroup(0));
  printf("%d frames, %ld bytes to %s", i, bytes, out);
  if (jpeg)
    printf(", %ld bytes of JPEG", jbytes);
  printf("\n");
  if (jpeg && !jbytes) {
    fprintf(stderr, "no JPEG came\n");
    return 1;
  }
  return 0;
}
