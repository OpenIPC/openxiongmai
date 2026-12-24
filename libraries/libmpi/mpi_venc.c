/*
 * XM_MPI_VENC_* on libxmvenc (../libxmvenc), which drives the encoders
 * without the vendor's libraries: H.264 and JPEG on the Hantro 8290, H.265 on
 * the XM530/XM550's Mali-V550. Link with libxmvenc.a, -lm and -lpthread.
 *
 * A channel encodes what a VI channel delivers: the one of the group it is
 * registered with, or without a group the one of its own number. The
 * application sets that VI channel up and enables it, at the size of the
 * picture to encode.
 *
 * The encoder is set up at the first XM_MPI_VENC_StartRecvPic*(), so an
 * attribute the encoder doesn't take is refused there.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>

#include "re_comm_venc.h"
#include "re_type.h"
#include "re_venc.h"

#include "xmvenc.h"

#define NO_GROUP (-1)
#define MAX_PACKS 4 /* VPS, SPS, PPS and the slice */
/* Where the attributes say nothing */
#define DEF_QP 32
#define DEF_QMIN 20
#define DEF_QMAX 45
#define DEF_JPEG_QUALITY 80

struct venc_chn {
  XM_BOOL created;
  VENC_CHN_ATTR_S attr;
  VENC_CHN_PARAM_S param;
  VENC_PARAM_REF_EX_S ref_ex;
  VENC_GRP group;
  struct xmvenc_pipe *pipe; /* from the first start on */
  int users;                /* calls that wait on the pipe, unlocked */
  int held;                 /* frames got and not released */
};

/* Everything below; not held while a call waits for a frame */
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static struct venc_chn chns[VENC_MAX_CHN_NUM];
static XM_BOOL groups[VENC_MAX_CHN_NUM];
static struct xmvenc *enc;

static void enc_log(const char *msg) { fprintf(stderr, "venc: %s\n", msg); }

/* Locks and finds a channel; without one, unlocked, NULL and the error */
static struct venc_chn *get_chn(VENC_CHN VeChn, XM_S32 *err) {
  if (VeChn < 0 || VeChn >= VENC_MAX_CHN_NUM) {
    *err = XM_ERR_VENC_INVALID_CHNID;
    return NULL;
  }
  pthread_mutex_lock(&lock);
  if (!chns[VeChn].created) {
    pthread_mutex_unlock(&lock);
    *err = XM_ERR_VENC_UNEXIST;
    return NULL;
  }
  return &chns[VeChn];
}

static XM_S32 done(XM_S32 ret) {
  pthread_mutex_unlock(&lock);
  return ret;
}

/*
 * Attributes
 */

/* A rate is a number, or a fraction with the denominator in the upper half */
static double rate(XM_FR32 r) {
  return r >> 16 ? (double)(r & 0xffff) / (r >> 16) : (double)r;
}

static void cbr(struct xmvenc_chn_attr *a, const VENC_ATTR_H264_CBR_S *rc,
                const VENC_CHN_PARAM_S *param) {
  a->gop = rc->u32Gop;
  a->fps = rate(rc->fr32DstFrmRate);
  a->kbps = rc->u32BitRate;
  a->qmin = param->u32MinIQp ? (int)param->u32MinIQp : DEF_QMIN;
  a->qmax = DEF_QMAX;
}

static void vbr(struct xmvenc_chn_attr *a, const VENC_ATTR_H264_VBR_S *rc) {
  a->gop = rc->u32Gop;
  a->fps = rate(rc->fr32DstFrmRate);
  a->kbps = rc->u32MaxBitRate;
  a->qmin = rc->u32MinQp ? (int)rc->u32MinQp : DEF_QMIN;
  a->qmax = rc->u32MaxQp ? rc->u32MaxQp : DEF_QMAX;
  a->vbr = 1;
}

static void fixqp(struct xmvenc_chn_attr *a, const VENC_ATTR_H264_FIXQP_S *rc) {
  a->gop = rc->u32Gop;
  a->fps = rate(rc->fr32DstFrmRate);
  a->qp = rc->u32IQp; /* one for all frames */
}

static XM_S32 to_xmvenc(const struct venc_chn *c, struct xmvenc_chn_attr *a) {
  const VENC_ATTR_S *ve = &c->attr.stVeAttr;
  const VENC_RC_ATTR_S *rc = &c->attr.stRcAttr;
  XM_U32 buf;

  memset(a, 0, sizeof(*a));
  a->qp = DEF_QP;
  a->gop = 1;
  switch (ve->enType) {
  case PT_H264:
    a->codec = XMVENC_H264;
    a->width = ve->stAttrH264e.u32PicWidth;
    a->height = ve->stAttrH264e.u32PicHeight;
    a->cabac = ve->stAttrH264e.u32Profile > 0;
    a->vui_timing = 1;
    buf = ve->stAttrH264e.u32BufSize;
    break;
  case PT_H265:
    a->codec = XMVENC_H265;
    a->width = ve->stAttrH265e.u32PicWidth;
    a->height = ve->stAttrH265e.u32PicHeight;
    buf = ve->stAttrH265e.u32BufSize;
    break;
  case PT_JPEG:
  case PT_MJPEG:
    a->codec = XMVENC_JPEG;
    a->quality = DEF_JPEG_QUALITY;
    if (ve->enType == PT_JPEG) {
      a->width = ve->stAttrJpeg.u32PicWidth;
      a->height = ve->stAttrJpeg.u32PicHeight;
      buf = ve->stAttrJpeg.u32BufSize;
    } else {
      a->width = ve->stAttrMjpeg.u32PicWidth;
      a->height = ve->stAttrMjpeg.u32PicHeight;
      buf = ve->stAttrMjpeg.u32BufSize;
    }
    break;
  default:
    return XM_ERR_VENC_NOT_SUPPORT;
  }
  /* the library's own size when the application asks for less than it takes */
  if (buf >= 65536 && buf <= 64 << 20)
    a->strm_size = buf;

  if (a->codec == XMVENC_JPEG) {
    if (rc->enRcMode == VENC_RC_MODE_MJPEGFIXQP) {
      a->quality = rc->stAttrMjpegeFixQp.u32Qfactor;
      a->fps = rate(rc->stAttrMjpegeFixQp.fr32DstFrmRate);
    } else if (ve->enType == PT_MJPEG) {
      return XM_ERR_VENC_NOT_SUPPORT; /* the quality doesn't follow a rate */
    }
    return XM_SUCCESS;
  }
  /* H.265's modes are laid out as H.264's */
  switch (rc->enRcMode) {
  case VENC_RC_MODE_H264CBR:
  case VENC_RC_MODE_H265CBR:
    cbr(a, &rc->stAttrH264Cbr, &c->param);
    break;
  case VENC_RC_MODE_H264VBR:
  case VENC_RC_MODE_H265VBR:
    vbr(a, &rc->stAttrH264Vbr);
    break;
  case VENC_RC_MODE_H264FIXQP:
  case VENC_RC_MODE_H265FIXQP:
    fixqp(a, &rc->stAttrH264FixQp);
    return XM_SUCCESS;
  default:
    return XM_ERR_VENC_NOT_SUPPORT;
  }
  /* without a bitrate the encoder would run at a fixed QP */
  return a->kbps > 0 && a->fps > 0 && a->qmin >= 0 && a->qmin <= a->qmax &&
                 a->qmax <= 51
             ? XM_SUCCESS
             : XM_ERR_VENC_ILLEGAL_PARAM;
}

/* The channel's encoder, set up when it is first needed */
static XM_S32 make_pipe(VENC_CHN VeChn, struct venc_chn *c) {
  struct xmvenc_chn_attr a;
  XM_S32 ret = to_xmvenc(c, &a);

  if (c->pipe || ret != XM_SUCCESS)
    return c->pipe ? XM_SUCCESS : ret;
  if (!enc && !(enc = xmvenc_open(enc_log)))
    return XM_ERR_VENC_SYS_NOTREADY;
  c->pipe = xmvenc_pipe_create(enc, VeChn,
                               c->group == NO_GROUP ? VeChn : c->group, &a);
  /* the log says why: a size it doesn't take, or no MMZ for its buffers */
  return c->pipe ? XM_SUCCESS : XM_ERR_VENC_HW_FAILED;
}

/* Fails while the application still has something of the channel's */
static XM_S32 drop_pipe(struct venc_chn *c) {
  if (c->users || c->held)
    return XM_ERR_VENC_BUSY;
  xmvenc_pipe_destroy(c->pipe);
  c->pipe = NULL;
  return XM_SUCCESS;
}

/*
 * Set-up
 */
XM_S32 XM_MPI_VENC_Init(void) {
  sigset_t set;

  /* the encoder's driver may signal it */
  sigemptyset(&set);
  sigaddset(&set, SIGIO);
  pthread_sigmask(SIG_BLOCK, &set, NULL);
  return XM_SUCCESS;
}

XM_S32 XM_MPI_VENC_CreateGroup(VENC_GRP VeGroup) {
  if (VeGroup < 0 || VeGroup >= VENC_MAX_CHN_NUM)
    return XM_ERR_VENC_INVALID_CHNID;
  pthread_mutex_lock(&lock);
  if (groups[VeGroup])
    return done(XM_ERR_VENC_EXIST);
  groups[VeGroup] = XM_TRUE;
  return done(XM_SUCCESS);
}

XM_S32 XM_MPI_VENC_DestroyGroup(VENC_GRP VeGroup) {
  if (VeGroup < 0 || VeGroup >= VENC_MAX_CHN_NUM)
    return XM_ERR_VENC_INVALID_CHNID;
  pthread_mutex_lock(&lock);
  if (!groups[VeGroup])
    return done(XM_ERR_VENC_UNEXIST);
  for (int i = 0; i < VENC_MAX_CHN_NUM; i++)
    if (chns[i].created && chns[i].group == VeGroup)
      return done(XM_ERR_VENC_BUSY);
  groups[VeGroup] = XM_FALSE;
  return done(XM_SUCCESS);
}

XM_S32 XM_MPI_VENC_CreateChn(VENC_CHN VeChn, const VENC_CHN_ATTR_S *pstAttr) {
  struct venc_chn c = {
      .created = XM_TRUE, .param = {.u32QuarterPixelMv = 2}, .group = NO_GROUP};
  struct xmvenc_chn_attr a;
  XM_S32 ret;

  if (VeChn < 0 || VeChn >= VENC_MAX_CHN_NUM)
    return XM_ERR_VENC_INVALID_CHNID;
  if (!pstAttr)
    return XM_ERR_VENC_NULL_PTR;
  c.attr = *pstAttr;
  ret = to_xmvenc(&c, &a);
  if (ret != XM_SUCCESS)
    return ret;
  pthread_mutex_lock(&lock);
  if (chns[VeChn].created)
    return done(XM_ERR_VENC_EXIST);
  chns[VeChn] = c;
  return done(XM_SUCCESS);
}

XM_S32 XM_MPI_VENC_DestroyChn(VENC_CHN VeChn) {
  XM_S32 ret;
  struct venc_chn *c = get_chn(VeChn, &ret);

  if (!c)
    return ret;
  ret = drop_pipe(c);
  if (ret != XM_SUCCESS)
    return done(ret);
  c->created = XM_FALSE;
  for (int i = 0; i < VENC_MAX_CHN_NUM; i++)
    if (chns[i].created)
      return done(XM_SUCCESS);
  xmvenc_close(enc); /* the last one */
  enc = NULL;
  return done(XM_SUCCESS);
}

XM_S32 XM_MPI_VENC_RegisterChn(VENC_GRP VeGroup, VENC_CHN VeChn) {
  XM_S32 ret;
  struct venc_chn *c;

  if (VeGroup < 0 || VeGroup >= VENC_MAX_CHN_NUM)
    return XM_ERR_VENC_INVALID_CHNID;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  if (!groups[VeGroup])
    return done(XM_ERR_VENC_UNEXIST);
  if (c->group != NO_GROUP || c->pipe)
    return done(XM_ERR_VENC_NOT_PERM);
  c->group = VeGroup;
  return done(XM_SUCCESS);
}

XM_S32 XM_MPI_VENC_UnRegisterChn(VENC_CHN VeChn) {
  XM_S32 ret;
  struct venc_chn *c = get_chn(VeChn, &ret);

  if (!c)
    return ret;
  ret = drop_pipe(c);
  if (ret == XM_SUCCESS)
    c->group = NO_GROUP;
  return done(ret);
}

XM_S32 XM_MPI_VENC_GetChnAttr(VENC_CHN VeChn, VENC_CHN_ATTR_S *pstAttr) {
  XM_S32 ret;
  struct venc_chn *c;

  if (!pstAttr)
    return XM_ERR_VENC_NULL_PTR;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  *pstAttr = c->attr;
  return done(XM_SUCCESS);
}

/* Takes effect at the next start: the channel must be stopped, and its frames
 * released. Those still queued are lost, and the stream begins anew. */
static XM_S32 change(struct venc_chn *c, const struct venc_chn *to) {
  struct xmvenc_chn_attr a;
  XM_S32 ret = to_xmvenc(to, &a);

  if (ret == XM_SUCCESS)
    ret = drop_pipe(c);
  if (ret == XM_SUCCESS) {
    c->attr = to->attr;
    c->param = to->param;
  }
  return ret;
}

XM_S32 XM_MPI_VENC_SetChnAttr(VENC_CHN VeChn, const VENC_CHN_ATTR_S *pstAttr) {
  XM_S32 ret;
  struct venc_chn *c, to;

  if (!pstAttr)
    return XM_ERR_VENC_NULL_PTR;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  if (pstAttr->stVeAttr.enType != c->attr.stVeAttr.enType)
    return done(XM_ERR_VENC_NOT_PERM);
  to = *c;
  to.attr = *pstAttr;
  return done(change(c, &to));
}

XM_S32 XM_MPI_VENC_GetH264Param(VENC_CHN VeChn, VENC_CHN_PARAM_S *pstParam) {
  XM_S32 ret;
  struct venc_chn *c;

  if (!pstParam)
    return XM_ERR_VENC_NULL_PTR;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  *pstParam = c->param;
  return done(XM_SUCCESS);
}

/* u32MinIQp bounds the constant bitrate's QP. The encoder runs without
 * quarter-pixel motion whatever u32QuarterPixelMv says. */
XM_S32 XM_MPI_VENC_SetH264Param(VENC_CHN VeChn,
                                const VENC_CHN_PARAM_S *pstParam) {
  XM_S32 ret;
  struct venc_chn *c, to;

  if (!pstParam)
    return XM_ERR_VENC_NULL_PTR;
  if (pstParam->u32MinIQp > DEF_QMAX)
    return XM_ERR_VENC_ILLEGAL_PARAM;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  if (c->attr.stVeAttr.enType != PT_H264)
    return done(XM_ERR_VENC_NOT_SUPPORT);
  to = *c;
  to.param = *pstParam;
  return done(change(c, &to));
}

XM_S32 XM_MPI_VENC_GETRefParamEx(VENC_CHN VeChn,
                                 VENC_PARAM_REF_EX_S *pstRefParam) {
  XM_S32 ret;
  struct venc_chn *c;

  if (!pstRefParam)
    return XM_ERR_VENC_NULL_PTR;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  *pstRefParam = c->ref_ex;
  return done(XM_SUCCESS);
}

/* There are no virtual I frames: only turning them off works */
XM_S32 XM_MPI_VENC_SetRefParamEx(VENC_CHN VeChn,
                                 VENC_PARAM_REF_EX_S *pstRefParam) {
  XM_S32 ret;
  struct venc_chn *c;

  if (!pstRefParam)
    return XM_ERR_VENC_NULL_PTR;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  if (pstRefParam->bVirtualEnable)
    return done(XM_ERR_VENC_NOT_SUPPORT);
  c->ref_ex = *pstRefParam;
  return done(XM_SUCCESS);
}

/*
 * Encoding
 */
static XM_S32 start(VENC_CHN VeChn, int frames) {
  XM_S32 ret;
  struct venc_chn *c = get_chn(VeChn, &ret);

  if (!c)
    return ret;
  ret = make_pipe(VeChn, c);
  if (ret == XM_SUCCESS && xmvenc_pipe_start(c->pipe, frames))
    ret = XM_ERR_VENC_NOMEM;
  return done(ret);
}

XM_S32 XM_MPI_VENC_StartRecvPic(VENC_CHN VeChn) { return start(VeChn, 0); }

XM_S32 XM_MPI_VENC_StartRecvPicEx(VENC_CHN VeChn,
                                  VENC_RECV_PIC_PARAM_S *pstRecvParam) {
  if (!pstRecvParam)
    return XM_ERR_VENC_NULL_PTR;
  if (pstRecvParam->s32RecvPicNum <= 0)
    return XM_ERR_VENC_ILLEGAL_PARAM;
  return start(VeChn, pstRecvParam->s32RecvPicNum);
}

/* The frames encoded so far can still be got; one waiting for more returns */
XM_S32 XM_MPI_VENC_StopRecvPic(VENC_CHN VeChn) {
  XM_S32 ret;
  struct venc_chn *c = get_chn(VeChn, &ret);

  if (!c)
    return ret;
  if (c->pipe)
    xmvenc_pipe_stop(c->pipe);
  return done(XM_SUCCESS);
}

XM_S32 XM_MPI_VENC_RequestIDR(VENC_CHN VeChn) {
  XM_S32 ret;
  struct venc_chn *c = get_chn(VeChn, &ret);

  if (!c)
    return ret;
  if (c->attr.stVeAttr.enType != PT_H264 && c->attr.stVeAttr.enType != PT_H265)
    return done(XM_ERR_VENC_NOT_SUPPORT);
  /* before the first start there is nothing to ask: it begins with one */
  if (c->pipe)
    xmvenc_chn_request_idr(xmvenc_pipe_chn(c->pipe));
  return done(XM_SUCCESS);
}

/*
 * Streams
 */
static void add_pack(VENC_PACK_S *packs, XM_U32 *n, const uint8_t *data,
                     XM_U32 len, XM_U64 pts, VENC_DATA_TYPE_U type) {
  packs[(*n)++] = (VENC_PACK_S){
      .pu8Addr = (XM_U8 *)data, .u32Len = len, .u64PTS = pts, .DataType = type};
}

/* A frame's packs, a parameter set each and then the picture; returns how
 * many. u32PhyAddr stays 0: the headers are in ordinary memory. */
static XM_U32 split(PAYLOAD_TYPE_E codec, const struct xmvenc_packet *pkt,
                    VENC_PACK_S packs[MAX_PACKS]) {
  const uint8_t *h = pkt->hdr;
  VENC_DATA_TYPE_U type = {0};
  XM_U32 n = 0, at = 0, end;

  if (codec != PT_H264 && codec != PT_H265) {
    type.enJPEGEType = JPEGE_PACK_PIC;
    if (pkt->hdr_len)
      add_pack(packs, &n, h, pkt->hdr_len, pkt->pts, type);
    type.enJPEGEType = JPEGE_PACK_ECS;
  } else {
    /* start codes of four bytes; the last pack is the picture's, and the one
     * before it takes all that is left of the header */
    while (at < pkt->hdr_len) {
      for (end = at + 4; end < pkt->hdr_len; end++)
        if (n < MAX_PACKS - 2 && pkt->hdr_len - end > 4 &&
            !memcmp(h + end, "\0\0\0\1", 4))
          break;
      if (codec == PT_H264)
        type.enH264EType = h[at + 4] & 0x1f;
      else
        type.enH265EType = h[at + 4] >> 1 & 0x3f;
      add_pack(packs, &n, h + at, end - at, pkt->pts, type);
      at = end;
    }
    if (codec == PT_H264)
      type.enH264EType =
          pkt->type == 'I' ? H264E_NALU_ISLICE : H264E_NALU_PSLICE;
    else
      type.enH265EType =
          pkt->type == 'I' ? H265E_NALU_ISLICE : H265E_NALU_PSLICE;
  }
  add_pack(packs, &n, pkt->data, pkt->len, pkt->pts, type);
  packs[n - 1].bFrameEnd = XM_TRUE;
  return n;
}

/* What the next XM_MPI_VENC_GetStream() needs: u32CurPacks packs */
XM_S32 XM_MPI_VENC_Query(VENC_CHN VeChn, VENC_CHN_STAT_S *pstStat) {
  XM_S32 ret;
  struct venc_chn *c;
  struct xmvenc_pipe_stats st;
  struct xmvenc_packet pkt;
  VENC_PACK_S packs[MAX_PACKS];

  if (!pstStat)
    return XM_ERR_VENC_NULL_PTR;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  memset(pstStat, 0, sizeof(*pstStat));
  if (c->pipe) {
    xmvenc_pipe_stats(c->pipe, &st);
    pstStat->u32LeftStreamFrames = st.queued;
    if (!xmvenc_pipe_peek(c->pipe, &pkt)) {
      pstStat->u32CurPacks = split(c->attr.stVeAttr.enType, &pkt, packs);
      pstStat->u32LeftStreamBytes = pkt.hdr_len + pkt.len;
    }
  }
  return done(XM_SUCCESS);
}

/* Fills pstStream->pstPack, which has room for u32PackCount packs, and sets
 * the count. Too little room is an error, and the frame stays queued. */
XM_S32 XM_MPI_VENC_GetStream(VENC_CHN VeChn, VENC_STREAM_S *pstStream,
                             XM_BOOL bBlockFlag) {
  VENC_PACK_S packs[MAX_PACKS];
  struct xmvenc_pipe_stats st;
  struct xmvenc_packet pkt;
  struct pollfd pfd = {.events = POLLIN};
  struct venc_chn *c;
  XM_S32 ret;
  XM_U32 n;

  if (!pstStream || !pstStream->pstPack)
    return XM_ERR_VENC_NULL_PTR;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  if (!c->pipe)
    return done(XM_ERR_VENC_NOT_CONFIG);
  while (xmvenc_pipe_peek(c->pipe, &pkt)) {
    /* asked in this order: a frame queued before the pipe stopped is seen */
    xmvenc_pipe_stats(c->pipe, &st);
    if (st.queued)
      continue;
    if (!bBlockFlag || !st.running)
      return done(XM_ERR_VENC_BUF_EMPTY);
    pfd.fd = xmvenc_pipe_fd(c->pipe);
    if (pfd.fd < 0)
      return done(XM_ERR_VENC_NOMEM);
    c->users++;
    pthread_mutex_unlock(&lock);
    poll(&pfd, 1, 100); /* then see whether it still runs */
    pthread_mutex_lock(&lock);
    c->users--;
  }
  n = split(c->attr.stVeAttr.enType, &pkt, packs);
  if (pstStream->u32PackCount < n)
    return done(XM_ERR_VENC_ILLEGAL_PARAM);
  if (xmvenc_pipe_get(c->pipe, &pkt, 0))
    return done(XM_ERR_VENC_BUF_EMPTY);
  memcpy(pstStream->pstPack, packs, n * sizeof(packs[0]));
  pstStream->u32PackCount = n;
  pstStream->u32Seq = pkt.seq;
  c->held++;
  return done(XM_SUCCESS);
}

/* Frames are released in the order they were got */
XM_S32 XM_MPI_VENC_ReleaseStream(VENC_CHN VeChn, VENC_STREAM_S *pstStream) {
  XM_S32 ret;
  struct venc_chn *c;

  if (!pstStream)
    return XM_ERR_VENC_NULL_PTR;
  if (!(c = get_chn(VeChn, &ret)))
    return ret;
  if (!c->held)
    return done(XM_ERR_VENC_ILLEGAL_PARAM);
  xmvenc_pipe_release(c->pipe, NULL);
  c->held--;
  return done(XM_SUCCESS);
}

/* For select() and poll(): readable while a frame can be got. The channel must
 * have been started; the descriptor is the channel's until it is changed or
 * destroyed. */
XM_S32 XM_MPI_VENC_GetFd(VENC_CHN VeChn) {
  XM_S32 ret;
  struct venc_chn *c = get_chn(VeChn, &ret);

  if (!c)
    return ret;
  ret = c->pipe ? xmvenc_pipe_fd(c->pipe) : XM_ERR_VENC_NOT_CONFIG;
  return done(ret == -1 ? XM_ERR_VENC_NOMEM : ret);
}

/* Waits until a channel has a frame to get, for up to a second */
XM_S32 XM_MPI_VENC_SelectData(void) {
  struct venc_chn *waiting[VENC_MAX_CHN_NUM];
  struct pollfd fds[VENC_MAX_CHN_NUM];
  int n = 0, ret;

  pthread_mutex_lock(&lock);
  for (int i = 0; i < VENC_MAX_CHN_NUM; i++)
    if (chns[i].created && chns[i].pipe) {
      chns[i].users++;
      waiting[n] = &chns[i];
      fds[n++] =
          (struct pollfd){.fd = xmvenc_pipe_fd(chns[i].pipe), .events = POLLIN};
    }
  pthread_mutex_unlock(&lock);
  if (!n)
    return XM_ERR_VENC_NOT_CONFIG;
  ret = poll(fds, n, 1000);
  pthread_mutex_lock(&lock);
  while (n)
    waiting[--n]->users--;
  return done(ret > 0 ? XM_SUCCESS : XM_ERR_VENC_BUF_EMPTY);
}
