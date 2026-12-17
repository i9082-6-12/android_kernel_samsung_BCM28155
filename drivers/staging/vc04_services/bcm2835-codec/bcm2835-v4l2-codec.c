// SPDX-License-Identifier: GPL-2.0
/*
 * Broadcom VideoCore IV V4L2 M2M Stateful Video Decoder/Encoder Driver
 *
 * Bridges Linux V4L2 M2M multi-planar API (/dev/video0 decode, /dev/video1
 * encode) to VideoCore IV hardware video codecs ("ril.video_decode" and
 * "ril.video_encode") through upstream VCHIQ + vchiq-mmal.
 *
 * Designed for zero-patch compatibility with Android external/v4l2_codec2.
 */

#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/videodev2.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "../interface/vchiq_arm/vchiq_bus.h"
#include "../vchiq-mmal/mmal-common.h"
#include "../vchiq-mmal/mmal-encodings.h"
#include "../vchiq-mmal/mmal-msg.h"
#include "../vchiq-mmal/mmal-parameters.h"
#include "../vchiq-mmal/mmal-vchiq.h"

#define BCM2835_CODEC_NAME	"bcm2835-codec"

#define MIN_W		32
#define MIN_H		32
#define MAX_W		1920
#define MAX_H		1920
#define DEFAULT_W	1280
#define DEFAULT_H	720
#define DEFAULT_BITRATE	4000000
#define DEFAULT_GOP	30

#define MMAL_EVENT_FORMAT_CHANGED	MMAL_FOURCC('E', 'F', 'C', 'H')

struct bcm2835_mmal_event_format_changed {
	u32 buffer_size_min;
	u32 buffer_num_min;
	u32 buffer_size_recommended;
	u32 buffer_num_recommended;
	struct mmal_es_format format;
	union mmal_es_specific_format es;
};

enum bcm2835_codec_role {
	ROLE_DECODE = 0,
	ROLE_ENCODE = 1,
};

struct bcm2835_codec_fmt {
	u32 fourcc;
	u32 mmal_fmt;
	u8 num_planes;
	bool compressed;
};

static const struct bcm2835_codec_fmt dec_coded_fmts[] = {
	{ V4L2_PIX_FMT_H264,  MMAL_ENCODING_H264, 1, true },
	{ V4L2_PIX_FMT_VP8,   MMAL_ENCODING_VP8,  1, true },
	{ V4L2_PIX_FMT_MPEG4, MMAL_ENCODING_MP4V, 1, true },
	{ V4L2_PIX_FMT_H263,  MMAL_ENCODING_H263, 1, true },
};

static const struct bcm2835_codec_fmt enc_coded_fmts[] = {
	{ V4L2_PIX_FMT_H264,  MMAL_ENCODING_H264, 1, true },
	{ V4L2_PIX_FMT_MPEG4, MMAL_ENCODING_MP4V, 1, true },
};

static const struct bcm2835_codec_fmt raw_fmts[] = {
	{ V4L2_PIX_FMT_NV12,    MMAL_ENCODING_NV12, 1, false },
	{ V4L2_PIX_FMT_YUV420,  MMAL_ENCODING_I420, 1, false },
	{ V4L2_PIX_FMT_NV12M,   MMAL_ENCODING_NV12, 2, false },
	{ V4L2_PIX_FMT_YUV420M, MMAL_ENCODING_I420, 3, false },
};

struct bcm2835_codec_q_data {
	const struct bcm2835_codec_fmt *fmt;
	u32 width;
	u32 height;
	u32 bytesperline;
	u32 sizeimage;
	struct v4l2_rect crop;
};

struct bcm2835_codec_buf {
	struct v4l2_m2m_buffer m2m_buf;
	struct mmal_buffer mmal;
};

struct bcm2835_codec_dev {
	struct vchiq_device *vchiq_dev;
	struct v4l2_device v4l2_dev;
	struct vchiq_mmal_instance *mmal;
	struct mutex dev_mutex;

	struct video_device vfd_dec;
	struct video_device vfd_enc;
	struct v4l2_m2m_dev *m2m_dec;
	struct v4l2_m2m_dev *m2m_enc;
};

struct bcm2835_codec_ctx {
	struct v4l2_fh fh;
	struct bcm2835_codec_dev *dev;
	enum bcm2835_codec_role role;

	struct mutex ctx_mutex;
	struct v4l2_ctrl_handler hdl;
	struct vchiq_mmal_component *component;

	struct bcm2835_codec_q_data q_out;
	struct bcm2835_codec_q_data q_cap;

	u32 bitrate;
	u32 gop_size;
	bool prepend_spspps;
	bool stopping;
};

static inline struct bcm2835_codec_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct bcm2835_codec_ctx, fh);
}

static inline struct bcm2835_codec_buf *vb_to_codec_buf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct bcm2835_codec_buf, m2m_buf.vb);
}

static const struct bcm2835_codec_fmt *
get_fmts_for_queue(enum bcm2835_codec_role role, u32 type, unsigned int *count)
{
	bool is_out = V4L2_TYPE_IS_OUTPUT(type);

	if (role == ROLE_DECODE) {
		if (is_out) {
			*count = ARRAY_SIZE(dec_coded_fmts);
			return dec_coded_fmts;
		}
		*count = ARRAY_SIZE(raw_fmts);
		return raw_fmts;
	}

	if (is_out) {
		*count = ARRAY_SIZE(raw_fmts);
		return raw_fmts;
	}
	*count = ARRAY_SIZE(enc_coded_fmts);
	return enc_coded_fmts;
}

static const struct bcm2835_codec_fmt *
find_fmt(enum bcm2835_codec_role role, u32 type, u32 fourcc)
{
	unsigned int i, count;
	const struct bcm2835_codec_fmt *fmts = get_fmts_for_queue(role, type, &count);

	for (i = 0; i < count; i++) {
		if (fmts[i].fourcc == fourcc)
			return &fmts[i];
	}
	return &fmts[0];
}

static struct bcm2835_codec_q_data *
get_q_data(struct bcm2835_codec_ctx *ctx, u32 type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->q_out : &ctx->q_cap;
}

static void update_q_geometry(struct bcm2835_codec_q_data *q)
{
	q->width = clamp_t(u32, ALIGN(q->width, 16), MIN_W, MAX_W);
	q->height = clamp_t(u32, ALIGN(q->height, 16), MIN_H, MAX_H);
	if (q->fmt->compressed) {
		q->bytesperline = 0;
		q->sizeimage = max_t(u32, q->sizeimage, 512 * 1024);
	} else {
		q->bytesperline = ALIGN(q->width, 32);
		q->sizeimage = q->bytesperline * ALIGN(q->height, 16) * 3 / 2;
	}
}

static void bcm2835_codec_fill_pix_mp(struct bcm2835_codec_q_data *q,
				      struct v4l2_pix_format_mplane *pix)
{
	u32 y_size = q->bytesperline * ALIGN(q->height, 16);

	pix->width = q->width;
	pix->height = q->height;
	pix->pixelformat = q->fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->num_planes = q->fmt->num_planes;

	if (q->fmt->compressed) {
		pix->plane_fmt[0].bytesperline = 0;
		pix->plane_fmt[0].sizeimage = q->sizeimage;
	} else if (q->fmt->num_planes == 1) {
		pix->plane_fmt[0].bytesperline = q->bytesperline;
		pix->plane_fmt[0].sizeimage = q->sizeimage;
	} else if (q->fmt->num_planes == 2) {
		pix->plane_fmt[0].bytesperline = q->bytesperline;
		pix->plane_fmt[0].sizeimage = y_size;
		pix->plane_fmt[1].bytesperline = q->bytesperline;
		pix->plane_fmt[1].sizeimage = y_size / 2;
	} else {
		pix->plane_fmt[0].bytesperline = q->bytesperline;
		pix->plane_fmt[0].sizeimage = y_size;
		pix->plane_fmt[1].bytesperline = q->bytesperline / 2;
		pix->plane_fmt[1].sizeimage = y_size / 4;
		pix->plane_fmt[2].bytesperline = q->bytesperline / 2;
		pix->plane_fmt[2].sizeimage = y_size / 4;
	}
}

static void mmal_port_buffer_cb(struct vchiq_mmal_instance *instance,
				struct vchiq_mmal_port *port,
				int status, struct mmal_buffer *mmal_buf)
{
	struct bcm2835_codec_ctx *ctx = port->cb_ctx;
	struct bcm2835_codec_buf *cbuf;
	struct vb2_v4l2_buffer *vbuf;
	enum vb2_buffer_state state;
	unsigned int i;

	if (!mmal_buf)
		return;

	cbuf = container_of(mmal_buf, struct bcm2835_codec_buf, mmal);
	vbuf = &cbuf->m2m_buf.vb;

	if (status != 0) {
		state = VB2_BUF_STATE_ERROR;
	} else if (mmal_buf->cmd == MMAL_EVENT_FORMAT_CHANGED && ctx &&
		   !V4L2_TYPE_IS_OUTPUT(vbuf->vb2_buf.type)) {
		static const struct v4l2_event ev_src = {
			.type = V4L2_EVENT_SOURCE_CHANGE,
			.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
		};

		if (mmal_buf->buffer &&
		    mmal_buf->length >= sizeof(struct bcm2835_mmal_event_format_changed)) {
			const struct bcm2835_mmal_event_format_changed *ev =
				mmal_buf->buffer;
			u32 w = ev->es.video.width;
			u32 h = ev->es.video.height;

			if (w >= MIN_W && w <= MAX_W && h >= MIN_H && h <= MAX_H) {
				ctx->q_cap.width = w;
				ctx->q_cap.height = h;
				update_q_geometry(&ctx->q_cap);
				if (ev->es.video.crop.width && ev->es.video.crop.height) {
					ctx->q_cap.crop.left = ev->es.video.crop.x;
					ctx->q_cap.crop.top = ev->es.video.crop.y;
					ctx->q_cap.crop.width = ev->es.video.crop.width;
					ctx->q_cap.crop.height = ev->es.video.crop.height;
				} else {
					ctx->q_cap.crop = (struct v4l2_rect){ 0, 0, w, h };
				}
			}
			if (ev->buffer_size_min > ctx->q_cap.sizeimage)
				ctx->q_cap.sizeimage = ev->buffer_size_min;
		}
		for (i = 0; i < vbuf->vb2_buf.num_planes; i++)
			vb2_set_plane_payload(&vbuf->vb2_buf, i, 0);
		vbuf->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_event_queue_fh(&ctx->fh, &ev_src);
		state = VB2_BUF_STATE_DONE;
	} else {
		state = VB2_BUF_STATE_DONE;
		if (!V4L2_TYPE_IS_OUTPUT(vbuf->vb2_buf.type)) {
			u32 len = mmal_buf->length;

			if (vbuf->vb2_buf.num_planes == 1) {
				vb2_set_plane_payload(&vbuf->vb2_buf, 0, len);
			} else {
				u32 rem = len;

				for (i = 0; i < vbuf->vb2_buf.num_planes; i++) {
					u32 psz = vb2_plane_size(&vbuf->vb2_buf, i);
					u32 used = min(rem, psz);

					vb2_set_plane_payload(&vbuf->vb2_buf, i, used);
					rem -= used;
				}
			}
			vbuf->vb2_buf.timestamp = mmal_buf->pts * 1000ULL;
			if (mmal_buf->mmal_flags & MMAL_BUFFER_HEADER_FLAG_KEYFRAME)
				vbuf->flags |= V4L2_BUF_FLAG_KEYFRAME;
			if (mmal_buf->mmal_flags & MMAL_BUFFER_HEADER_FLAG_EOS) {
				static const struct v4l2_event ev_eos = {
					.type = V4L2_EVENT_EOS,
				};
				vbuf->flags |= V4L2_BUF_FLAG_LAST;
				if (ctx)
					v4l2_event_queue_fh(&ctx->fh, &ev_eos);
			}
		}
	}

	vb2_buffer_done(&vbuf->vb2_buf, state);
}

static int configure_mmal_port(struct bcm2835_codec_ctx *ctx,
			       struct vchiq_mmal_port *port,
			       struct bcm2835_codec_q_data *q)
{
	port->format.type = MMAL_ES_TYPE_VIDEO;
	port->format.encoding = q->fmt->mmal_fmt;
	port->format.encoding_variant = 0;
	port->format.bitrate = ctx->bitrate;
	port->es.video.width = ALIGN(q->width, 32);
	port->es.video.height = ALIGN(q->height, 16);
	port->es.video.crop.x = q->crop.left;
	port->es.video.crop.y = q->crop.top;
	port->es.video.crop.width = q->crop.width;
	port->es.video.crop.height = q->crop.height;
	port->es.video.frame_rate.numerator = 30;
	port->es.video.frame_rate.denominator = 1;
	port->current_buffer.size = max_t(u32, q->sizeimage,
					  port->minimum_buffer.size);
	port->current_buffer.num = max_t(u32, 4, port->recommended_buffer.num);
	port->cb_ctx = ctx;

	return vchiq_mmal_port_set_format(ctx->dev->mmal, port);
}

/* ---- V4L2 IOCTLs ---- */

static int vidioc_querycap(struct file *file, void *priv,
			   struct v4l2_capability *cap)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);

	strscpy(cap->driver, BCM2835_CODEC_NAME, sizeof(cap->driver));
	strscpy(cap->card,
		ctx->role == ROLE_DECODE ? "vc4-mmal-decoder" : "vc4-mmal-encoder",
		sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s-%s",
		 BCM2835_CODEC_NAME, ctx->role == ROLE_DECODE ? "dec" : "enc");
	return 0;
}

static int vidioc_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);
	unsigned int count;
	const struct bcm2835_codec_fmt *fmts =
		get_fmts_for_queue(ctx->role, f->type, &count);

	if (f->index >= count)
		return -EINVAL;

	f->pixelformat = fmts[f->index].fourcc;
	if (fmts[f->index].compressed)
		f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int vidioc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);
	struct bcm2835_codec_q_data *q = get_q_data(ctx, f->type);

	bcm2835_codec_fill_pix_mp(q, &f->fmt.pix_mp);
	return 0;
}

static int vidioc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);
	struct bcm2835_codec_q_data tmp;

	tmp.fmt = find_fmt(ctx->role, f->type, f->fmt.pix_mp.pixelformat);
	tmp.width = f->fmt.pix_mp.width ? f->fmt.pix_mp.width : DEFAULT_W;
	tmp.height = f->fmt.pix_mp.height ? f->fmt.pix_mp.height : DEFAULT_H;
	tmp.sizeimage = f->fmt.pix_mp.plane_fmt[0].sizeimage;
	update_q_geometry(&tmp);
	bcm2835_codec_fill_pix_mp(&tmp, &f->fmt.pix_mp);
	return 0;
}

static int vidioc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);
	struct bcm2835_codec_q_data *q = get_q_data(ctx, f->type);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;

	q->fmt = find_fmt(ctx->role, f->type, f->fmt.pix_mp.pixelformat);
	q->width = f->fmt.pix_mp.width ? f->fmt.pix_mp.width : DEFAULT_W;
	q->height = f->fmt.pix_mp.height ? f->fmt.pix_mp.height : DEFAULT_H;
	q->sizeimage = f->fmt.pix_mp.plane_fmt[0].sizeimage;
	update_q_geometry(q);
	q->crop.left = 0;
	q->crop.top = 0;
	q->crop.width = q->width;
	q->crop.height = q->height;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->q_cap.width = q->width;
		ctx->q_cap.height = q->height;
		update_q_geometry(&ctx->q_cap);
		ctx->q_cap.crop = q->crop;
	}

	bcm2835_codec_fill_pix_mp(q, &f->fmt.pix_mp);
	return 0;
}

static int vidioc_enum_framesizes(struct file *file, void *priv,
				  struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MIN_W;
	fsize->stepwise.max_width = MAX_W;
	fsize->stepwise.step_width = 16;
	fsize->stepwise.min_height = MIN_H;
	fsize->stepwise.max_height = MAX_H;
	fsize->stepwise.step_height = 16;
	return 0;
}

static int vidioc_g_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);
	struct bcm2835_codec_q_data *q = get_q_data(ctx, s->type);

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = q->crop;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_s_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);
	struct bcm2835_codec_q_data *q = get_q_data(ctx, s->type);

	if (s->target != V4L2_SEL_TGT_CROP && s->target != V4L2_SEL_TGT_COMPOSE)
		return -EINVAL;

	s->r.left = 0;
	s->r.top = 0;
	s->r.width = clamp_t(u32, s->r.width, MIN_W, q->width);
	s->r.height = clamp_t(u32, s->r.height, MIN_H, q->height);
	q->crop = s->r;
	return 0;
}

static int vidioc_subscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static int vidioc_try_decoder_cmd(struct file *file, void *priv,
				  struct v4l2_decoder_cmd *cmd)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);

	if (ctx->role != ROLE_DECODE)
		return -ENOTTY;

	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
	case V4L2_DEC_CMD_START:
		cmd->flags = 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_decoder_cmd(struct file *file, void *priv,
			      struct v4l2_decoder_cmd *cmd)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);

	if (ctx->role != ROLE_DECODE)
		return -ENOTTY;

	if (cmd->cmd == V4L2_DEC_CMD_STOP) {
		ctx->stopping = true;
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
		return 0;
	}
	if (cmd->cmd == V4L2_DEC_CMD_START) {
		ctx->stopping = false;
		return 0;
	}
	return -EINVAL;
}

static int vidioc_try_encoder_cmd(struct file *file, void *priv,
				  struct v4l2_encoder_cmd *cmd)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);

	if (ctx->role != ROLE_ENCODE)
		return -ENOTTY;

	switch (cmd->cmd) {
	case V4L2_ENC_CMD_STOP:
	case V4L2_ENC_CMD_START:
		cmd->flags = 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_encoder_cmd(struct file *file, void *priv,
			      struct v4l2_encoder_cmd *cmd)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(priv);

	if (ctx->role != ROLE_ENCODE)
		return -ENOTTY;

	if (cmd->cmd == V4L2_ENC_CMD_STOP) {
		ctx->stopping = true;
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
		return 0;
	}
	if (cmd->cmd == V4L2_ENC_CMD_START) {
		ctx->stopping = false;
		return 0;
	}
	return -EINVAL;
}

static const struct v4l2_ioctl_ops bcm2835_codec_ioctl_ops = {
	.vidioc_querycap		= vidioc_querycap,
	.vidioc_enum_fmt_vid_cap	= vidioc_enum_fmt,
	.vidioc_enum_fmt_vid_out	= vidioc_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= vidioc_g_fmt,
	.vidioc_g_fmt_vid_out_mplane	= vidioc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= vidioc_try_fmt,
	.vidioc_try_fmt_vid_out_mplane	= vidioc_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane	= vidioc_s_fmt,
	.vidioc_s_fmt_vid_out_mplane	= vidioc_s_fmt,
	.vidioc_enum_framesizes		= vidioc_enum_framesizes,
	.vidioc_g_selection		= vidioc_g_selection,
	.vidioc_s_selection		= vidioc_s_selection,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event		= vidioc_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
	.vidioc_try_decoder_cmd		= vidioc_try_decoder_cmd,
	.vidioc_decoder_cmd		= vidioc_decoder_cmd,
	.vidioc_try_encoder_cmd		= vidioc_try_encoder_cmd,
	.vidioc_encoder_cmd		= vidioc_encoder_cmd,
};

/* ---- VB2 Queue Ops ---- */

static int bcm2835_codec_queue_setup(struct vb2_queue *vq,
				     unsigned int *nbuffers,
				     unsigned int *nplanes,
				     unsigned int sizes[],
				     struct device *alloc_devs[])
{
	struct bcm2835_codec_ctx *ctx = vb2_get_drv_priv(vq);
	struct bcm2835_codec_q_data *q = get_q_data(ctx, vq->type);
	struct v4l2_pix_format_mplane pix;
	unsigned int i;

	bcm2835_codec_fill_pix_mp(q, &pix);
	if (*nplanes) {
		if (*nplanes != pix.num_planes)
			return -EINVAL;
		for (i = 0; i < *nplanes; i++) {
			if (sizes[i] < pix.plane_fmt[i].sizeimage)
				return -EINVAL;
		}
		return 0;
	}

	*nplanes = pix.num_planes;
	for (i = 0; i < *nplanes; i++)
		sizes[i] = pix.plane_fmt[i].sizeimage;
	if (*nbuffers < 4)
		*nbuffers = 4;
	return 0;
}

static int bcm2835_codec_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct bcm2835_codec_buf *cbuf = vb_to_codec_buf(vbuf);
	struct bcm2835_codec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	return mmal_vchi_buffer_init(ctx->dev->mmal, &cbuf->mmal);
}

static void bcm2835_codec_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct bcm2835_codec_buf *cbuf = vb_to_codec_buf(vbuf);

	mmal_vchi_buffer_cleanup(&cbuf->mmal);
}

static int bcm2835_codec_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct bcm2835_codec_buf *cbuf = vb_to_codec_buf(vbuf);

	cbuf->mmal.buffer = vb2_plane_vaddr(vb, 0);
	cbuf->mmal.buffer_size = vb2_plane_size(vb, 0);
	if (!cbuf->mmal.buffer)
		return -EINVAL;

	return 0;
}

static void bcm2835_codec_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct bcm2835_codec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int bcm2835_codec_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct bcm2835_codec_ctx *ctx = vb2_get_drv_priv(vq);
	struct vchiq_mmal_port *port;
	struct bcm2835_codec_q_data *q;
	int ret;

	if (!ctx->component)
		return -ENODEV;

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		port = &ctx->component->input[0];
		q = &ctx->q_out;
	} else {
		port = &ctx->component->output[0];
		q = &ctx->q_cap;
	}

	ret = configure_mmal_port(ctx, port, q);
	if (ret)
		return ret;

	if (!ctx->component->enabled) {
		ret = vchiq_mmal_component_enable(ctx->dev->mmal, ctx->component);
		if (ret)
			return ret;
	}

	return vchiq_mmal_port_enable(ctx->dev->mmal, port, mmal_port_buffer_cb);
}

static void bcm2835_codec_stop_streaming(struct vb2_queue *vq)
{
	struct bcm2835_codec_ctx *ctx = vb2_get_drv_priv(vq);
	struct vchiq_mmal_port *port;
	struct vb2_v4l2_buffer *vbuf;

	if (ctx->component) {
		port = V4L2_TYPE_IS_OUTPUT(vq->type) ?
			&ctx->component->input[0] : &ctx->component->output[0];
		vchiq_mmal_port_disable(ctx->dev->mmal, port);
	}

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops bcm2835_codec_qops = {
	.queue_setup		= bcm2835_codec_queue_setup,
	.buf_init		= bcm2835_codec_buf_init,
	.buf_cleanup		= bcm2835_codec_buf_cleanup,
	.buf_prepare		= bcm2835_codec_buf_prepare,
	.buf_queue		= bcm2835_codec_buf_queue,
	.start_streaming	= bcm2835_codec_start_streaming,
	.stop_streaming		= bcm2835_codec_stop_streaming,
	.wait_prepare		= vb2_ops_wait_prepare,
	.wait_finish		= vb2_ops_wait_finish,
};

static int bcm2835_codec_queue_init(void *priv, struct vb2_queue *src_vq,
				    struct vb2_queue *dst_vq)
{
	struct bcm2835_codec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct bcm2835_codec_buf);
	src_vq->ops = &bcm2835_codec_qops;
	src_vq->mem_ops = &vb2_vmalloc_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->ctx_mutex;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct bcm2835_codec_buf);
	dst_vq->ops = &bcm2835_codec_qops;
	dst_vq->mem_ops = &vb2_vmalloc_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->ctx_mutex;
	return vb2_queue_init(dst_vq);
}

/* ---- M2M Device Run ---- */

static void bcm2835_codec_device_run(void *priv)
{
	struct bcm2835_codec_ctx *ctx = priv;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct bcm2835_codec_buf *cbuf;

	if (!ctx->component)
		goto finish;

	while ((dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)) != NULL) {
		cbuf = vb_to_codec_buf(dst_buf);
		cbuf->mmal.length = 0;
		cbuf->mmal.mmal_flags = 0;
		if (vchiq_mmal_submit_buffer(ctx->dev->mmal,
					     &ctx->component->output[0],
					     &cbuf->mmal)) {
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
		}
	}

	while ((src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)) != NULL) {
		cbuf = vb_to_codec_buf(src_buf);
		cbuf->mmal.length = vb2_get_plane_payload(&src_buf->vb2_buf, 0);
		cbuf->mmal.pts = div_u64(src_buf->vb2_buf.timestamp, 1000);
		cbuf->mmal.dts = MMAL_TIME_UNKNOWN;
		cbuf->mmal.mmal_flags = ctx->stopping ?
			MMAL_BUFFER_HEADER_FLAG_EOS : 0;
		if (vchiq_mmal_submit_buffer(ctx->dev->mmal,
					     &ctx->component->input[0],
					     &cbuf->mmal)) {
			v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
		}
	}

finish:
	v4l2_m2m_job_finish(ctx->role == ROLE_DECODE ?
			    ctx->dev->m2m_dec : ctx->dev->m2m_enc,
			    ctx->fh.m2m_ctx);
}

static int bcm2835_codec_job_ready(void *priv)
{
	struct bcm2835_codec_ctx *ctx = priv;

	return v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) > 0 ||
	       v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) > 0;
}

static const struct v4l2_m2m_ops bcm2835_codec_m2m_ops = {
	.device_run	= bcm2835_codec_device_run,
	.job_ready	= bcm2835_codec_job_ready,
};

/* ---- Controls ---- */

static int bcm2835_codec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bcm2835_codec_ctx *ctx =
		container_of(ctrl->handler, struct bcm2835_codec_ctx, hdl);
	u32 val = ctrl->val;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->bitrate = val;
		if (ctx->component && ctx->role == ROLE_ENCODE)
			vchiq_mmal_port_parameter_set(ctx->dev->mmal,
						      &ctx->component->output[0],
						      MMAL_PARAMETER_VIDEO_BIT_RATE,
						      &val, sizeof(val));
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
	case V4L2_CID_MPEG_VIDEO_H264_I_PERIOD:
		ctx->gop_size = val;
		if (ctx->component && ctx->role == ROLE_ENCODE)
			vchiq_mmal_port_parameter_set(ctx->dev->mmal,
						      &ctx->component->output[0],
						      MMAL_PARAMETER_INTRAPERIOD,
						      &val, sizeof(val));
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		if (ctx->component && ctx->role == ROLE_ENCODE) {
			u32 req = 1;

			vchiq_mmal_port_parameter_set(ctx->dev->mmal,
						      &ctx->component->output[0],
						      MMAL_PARAMETER_VIDEO_REQUEST_I_FRAME,
						      &req, sizeof(req));
		}
		break;
	case V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR:
		ctx->prepend_spspps = !!val;
		if (ctx->component && ctx->role == ROLE_ENCODE)
			vchiq_mmal_port_parameter_set(ctx->dev->mmal,
						      &ctx->component->output[0],
						      MMAL_PARAMETER_VIDEO_ENCODE_INLINE_HEADER,
						      &val, sizeof(val));
		break;
	default:
		break;
	}
	return 0;
}

static const struct v4l2_ctrl_ops bcm2835_codec_ctrl_ops = {
	.s_ctrl = bcm2835_codec_s_ctrl,
};

/* ---- File Ops ---- */

static int bcm2835_codec_open(struct file *file)
{
	struct video_device *vfd = video_devdata(file);
	struct bcm2835_codec_dev *dev = video_drvdata(file);
	struct bcm2835_codec_ctx *ctx;
	enum bcm2835_codec_role role =
		(vfd == &dev->vfd_dec) ? ROLE_DECODE : ROLE_ENCODE;
	const char *comp_name =
		(role == ROLE_DECODE) ? "ril.video_decode" : "ril.video_encode";
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	ctx->role = role;
	ctx->bitrate = DEFAULT_BITRATE;
	ctx->gop_size = DEFAULT_GOP;
	mutex_init(&ctx->ctx_mutex);

	ctx->q_out.fmt = find_fmt(role, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, 0);
	ctx->q_out.width = DEFAULT_W;
	ctx->q_out.height = DEFAULT_H;
	update_q_geometry(&ctx->q_out);
	ctx->q_out.crop = (struct v4l2_rect){ 0, 0, DEFAULT_W, DEFAULT_H };

	ctx->q_cap.fmt = find_fmt(role, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, 0);
	ctx->q_cap.width = DEFAULT_W;
	ctx->q_cap.height = DEFAULT_H;
	update_q_geometry(&ctx->q_cap);
	ctx->q_cap.crop = (struct v4l2_rect){ 0, 0, DEFAULT_W, DEFAULT_H };

	v4l2_fh_init(&ctx->fh, vfd);
	file->private_data = &ctx->fh;

	v4l2_ctrl_handler_init(&ctx->hdl, 8);
	v4l2_ctrl_new_std(&ctx->hdl, &bcm2835_codec_ctrl_ops,
			  V4L2_CID_MIN_BUFFERS_FOR_CAPTURE, 1, 16, 1, 4);
	if (role == ROLE_ENCODE) {
		v4l2_ctrl_new_std(&ctx->hdl, &bcm2835_codec_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_BITRATE,
				  64000, 25000000, 1, DEFAULT_BITRATE);
		v4l2_ctrl_new_std_menu(&ctx->hdl, &bcm2835_codec_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
				       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, 0,
				       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
		v4l2_ctrl_new_std(&ctx->hdl, &bcm2835_codec_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_GOP_SIZE,
				  0, 300, 1, DEFAULT_GOP);
		v4l2_ctrl_new_std(&ctx->hdl, &bcm2835_codec_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_H264_I_PERIOD,
				  0, 300, 1, DEFAULT_GOP);
		v4l2_ctrl_new_std(&ctx->hdl, &bcm2835_codec_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
		v4l2_ctrl_new_std(&ctx->hdl, &bcm2835_codec_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR,
				  0, 1, 1, 1);
		v4l2_ctrl_new_std_menu(&ctx->hdl, &bcm2835_codec_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
				       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH, 0,
				       V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE);
		v4l2_ctrl_new_std_menu(&ctx->hdl, &bcm2835_codec_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_H264_LEVEL,
				       V4L2_MPEG_VIDEO_H264_LEVEL_4_1, 0,
				       V4L2_MPEG_VIDEO_H264_LEVEL_4_0);
	}
	ctx->fh.ctrl_handler = &ctx->hdl;
	v4l2_ctrl_handler_setup(&ctx->hdl);

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(role == ROLE_DECODE ?
					    dev->m2m_dec : dev->m2m_enc,
					    ctx, bcm2835_codec_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrl;
	}

	ret = vchiq_mmal_component_init(dev->mmal, comp_name, &ctx->component);
	if (ret) {
		dev_warn(&dev->vchiq_dev->dev,
			 "MMAL component %s init failed (%d)\n", comp_name, ret);
		ctx->component = NULL;
	}

	v4l2_fh_add(&ctx->fh);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int bcm2835_codec_release(struct file *file)
{
	struct bcm2835_codec_ctx *ctx = fh_to_ctx(file->private_data);

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	if (ctx->component) {
		vchiq_mmal_component_disable(ctx->dev->mmal, ctx->component);
		vchiq_mmal_component_finalise(ctx->dev->mmal, ctx->component);
	}
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_del(&ctx->fh);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations bcm2835_codec_fops = {
	.owner		= THIS_MODULE,
	.open		= bcm2835_codec_open,
	.release	= bcm2835_codec_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static int register_role_vdev(struct bcm2835_codec_dev *dev,
			      struct video_device *vfd,
			      const char *name, int nr)
{
	strscpy(vfd->name, name, sizeof(vfd->name));
	vfd->fops = &bcm2835_codec_fops;
	vfd->ioctl_ops = &bcm2835_codec_ioctl_ops;
	vfd->release = video_device_release_empty;
	vfd->lock = &dev->dev_mutex;
	vfd->v4l2_dev = &dev->v4l2_dev;
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vfd, dev);
	return video_register_device(vfd, VFL_TYPE_VIDEO, nr);
}

static int bcm2835_codec_probe(struct vchiq_device *device)
{
	struct bcm2835_codec_dev *dev;
	int ret;

	dev = devm_kzalloc(&device->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->vchiq_dev = device;
	mutex_init(&dev->dev_mutex);
	dev_set_drvdata(&device->dev, dev);

	ret = vchiq_mmal_init(&device->dev, &dev->mmal);
	if (ret) {
		dev_err(&device->dev, "failed to initialize vchiq-mmal (%d)\n", ret);
		return ret;
	}

	ret = v4l2_device_register(&device->dev, &dev->v4l2_dev);
	if (ret)
		goto err_mmal;

	dev->m2m_dec = v4l2_m2m_init(&bcm2835_codec_m2m_ops);
	if (IS_ERR(dev->m2m_dec)) {
		ret = PTR_ERR(dev->m2m_dec);
		goto err_v4l2;
	}

	dev->m2m_enc = v4l2_m2m_init(&bcm2835_codec_m2m_ops);
	if (IS_ERR(dev->m2m_enc)) {
		ret = PTR_ERR(dev->m2m_enc);
		goto err_m2m_dec;
	}

	/* Register strictly on /dev/video0 (dec) and /dev/video1 (enc) for v4l2_codec2 */
	ret = register_role_vdev(dev, &dev->vfd_dec, "bcm2835-codec-decode", 0);
	if (ret)
		goto err_m2m_enc;

	ret = register_role_vdev(dev, &dev->vfd_enc, "bcm2835-codec-encode", 1);
	if (ret)
		goto err_dec_vdev;

	dev_info(&device->dev, "VideoCore IV V4L2 M2M codec ready (/dev/video%d dec, /dev/video%d enc)\n",
		 dev->vfd_dec.num, dev->vfd_enc.num);
	return 0;

err_dec_vdev:
	video_unregister_device(&dev->vfd_dec);
err_m2m_enc:
	v4l2_m2m_release(dev->m2m_enc);
err_m2m_dec:
	v4l2_m2m_release(dev->m2m_dec);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
err_mmal:
	vchiq_mmal_finalise(dev->mmal);
	return ret;
}

static void bcm2835_codec_remove(struct vchiq_device *device)
{
	struct bcm2835_codec_dev *dev = dev_get_drvdata(&device->dev);

	video_unregister_device(&dev->vfd_enc);
	video_unregister_device(&dev->vfd_dec);
	v4l2_m2m_release(dev->m2m_enc);
	v4l2_m2m_release(dev->m2m_dec);
	v4l2_device_unregister(&dev->v4l2_dev);
	vchiq_mmal_finalise(dev->mmal);
}

static const struct vchiq_device_id bcm2835_codec_id_table[] = {
	{ .name = "bcm2835-codec" },
	{ }
};
MODULE_DEVICE_TABLE(vchiq, bcm2835_codec_id_table);

static struct vchiq_driver bcm2835_codec_driver = {
	.probe		= bcm2835_codec_probe,
	.remove		= bcm2835_codec_remove,
	.id_table	= bcm2835_codec_id_table,
	.driver		= {
		.name	= BCM2835_CODEC_NAME,
	},
};
module_vchiq_driver(bcm2835_codec_driver);

MODULE_DESCRIPTION("Broadcom VideoCore IV V4L2 M2M MMAL Video Codec");
MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_LICENSE("GPL");
