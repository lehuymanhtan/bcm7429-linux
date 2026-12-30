// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM7429B0 AVD0/SVD0 Stateful V4L2 M2M Multi-Codec Hardware Decoder
 *
 * Wraps the pure open-source BCM7429B0 AVD0/SVD0 hardware video decoder into
 * a standard Linux V4L2 memory-to-memory stateful decoder (/dev/videoX), so
 * FFmpeg (*_v4l2m2m), mpv, and GStreamer (v4l2*dec) can use it natively.
 *
 * Supported formats:
 *   OUTPUT (coded): V4L2_PIX_FMT_H264 (Annex-B, Baseline/Main/High up to L4.1),
 *                   V4L2_PIX_FMT_MPEG2, V4L2_PIX_FMT_MPEG1,
 *                   V4L2_PIX_FMT_MPEG4 (MPEG-4 Part 2 / DivX / Xvid),
 *                   V4L2_PIX_FMT_VC1_ANNEX_G (VC-1 Advanced Profile),
 *                   V4L2_PIX_FMT_VP8, V4L2_PIX_FMT_H263
 *   CAPTURE (raw):  V4L2_PIX_FMT_NV12 (default), V4L2_PIX_FMT_YUV420,
 *                   V4L2_PIX_FMT_YUYV
 */

#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/refcount.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/videodev2.h>
#include <linux/vmalloc.h>

#ifdef CONFIG_MIPS
#include <asm/addrspace.h>
#endif

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-memops.h>
#include <media/videobuf2-vmalloc.h>

#include "bcm7429_avd.h"

struct bcm7429_avd_fmt {
	u32 fourcc;
	u32 flags;
	u32 avd_proto;
};

#define AVD_CODED_FLAGS	(V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_DYN_RESOLUTION)

static const struct bcm7429_avd_fmt avd_out_fmts[] = {
	{ .fourcc = V4L2_PIX_FMT_H264,        .flags = AVD_CODED_FLAGS, .avd_proto = AVD_PROTO_H264   },
	{ .fourcc = V4L2_PIX_FMT_MPEG2,       .flags = AVD_CODED_FLAGS, .avd_proto = AVD_PROTO_MPEG2  },
	{ .fourcc = V4L2_PIX_FMT_MPEG1,       .flags = AVD_CODED_FLAGS, .avd_proto = AVD_PROTO_MPEG1  },
	{ .fourcc = V4L2_PIX_FMT_MPEG4,       .flags = AVD_CODED_FLAGS, .avd_proto = AVD_PROTO_MPEG4  },
	{ .fourcc = V4L2_PIX_FMT_VC1_ANNEX_G, .flags = AVD_CODED_FLAGS, .avd_proto = AVD_PROTO_VC1_AP },
	{ .fourcc = V4L2_PIX_FMT_VP8,         .flags = AVD_CODED_FLAGS, .avd_proto = AVD_PROTO_VP8    },
	{ .fourcc = V4L2_PIX_FMT_H263,        .flags = AVD_CODED_FLAGS, .avd_proto = AVD_PROTO_H263   },
};

static const struct bcm7429_avd_fmt avd_cap_fmts[] = {
	{ .fourcc = V4L2_PIX_FMT_NV12,   .flags = 0 },
	{ .fourcc = V4L2_PIX_FMT_YUV420, .flags = 0 },
	{ .fourcc = V4L2_PIX_FMT_YUYV,   .flags = 0 },
};

static inline struct bcm7429_avd_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct bcm7429_avd_ctx, fh);
}

static const struct bcm7429_avd_fmt *find_out_fmt(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(avd_out_fmts); i++) {
		if (avd_out_fmts[i].fourcc == fourcc)
			return &avd_out_fmts[i];
	}
	return &avd_out_fmts[0];
}

static const struct bcm7429_avd_fmt *find_cap_fmt(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(avd_cap_fmts); i++) {
		if (avd_cap_fmts[i].fourcc == fourcc)
			return &avd_cap_fmts[i];
	}
	return &avd_cap_fmts[0];
}

static bool is_supported_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(avd_out_fmts); i++)
		if (avd_out_fmts[i].fourcc == fourcc)
			return true;
	for (i = 0; i < ARRAY_SIZE(avd_cap_fmts); i++)
		if (avd_cap_fmts[i].fourcc == fourcc)
			return true;
	return false;
}

static const struct bcm7429_avd_fmt *
avd_fill_out_pixfmt(struct v4l2_pix_format_mplane *mp,
		    u32 fourcc, u32 width, u32 height, u32 req_size)
{
	const struct bcm7429_avd_fmt *fmt = find_out_fmt(fourcc);
	u32 min_size;

	width = clamp(ALIGN(width, 2U), AVD_MIN_WIDTH, AVD_MAX_WIDTH);
	height = clamp(ALIGN(height, 2U), AVD_MIN_HEIGHT, AVD_MAX_HEIGHT);
	min_size = max_t(u32, 128U * 1024U, (width * height) / 2U);

	if (req_size == 0)
		req_size = AVD_DEFAULT_SRC_SIZE;
	req_size = clamp(ALIGN(req_size, PAGE_SIZE), min_size, AVD_MAX_SRC_SIZE);

	mp->width = width;
	mp->height = height;
	mp->pixelformat = fmt->fourcc;
	mp->field = V4L2_FIELD_NONE;
	mp->num_planes = 1;
	mp->plane_fmt[0].bytesperline = 0;
	mp->plane_fmt[0].sizeimage = req_size;
	mp->flags = 0;
	return fmt;
}

static void avd_fill_cap_pixfmt(struct v4l2_pix_format_mplane *mp,
				u32 fourcc, u32 width, u32 height)
{
	const struct bcm7429_avd_fmt *fmt = find_cap_fmt(fourcc);
	u32 bpl, sizeimage;

	width = clamp(ALIGN(width, 2U), AVD_MIN_WIDTH, AVD_MAX_WIDTH);
	height = clamp(ALIGN(height, 2U), AVD_MIN_HEIGHT, AVD_MAX_HEIGHT);

	switch (fmt->fourcc) {
	case V4L2_PIX_FMT_YUYV:
		bpl = ALIGN(width, 16U) * 2U;
		sizeimage = bpl * height;
		break;
	case V4L2_PIX_FMT_YUV420:
	case V4L2_PIX_FMT_NV12:
	default:
		bpl = ALIGN(width, 16U);
		sizeimage = (bpl * height * 3U) / 2U;
		break;
	}

	mp->width = width;
	mp->height = height;
	mp->pixelformat = fmt->fourcc;
	mp->field = V4L2_FIELD_NONE;
	mp->num_planes = 1;
	mp->plane_fmt[0].bytesperline = bpl;
	mp->plane_fmt[0].sizeimage = sizeimage;
	mp->flags = 0;
}

static void avd_queue_src_change_event(struct bcm7429_avd_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void avd_queue_eos_event(struct bcm7429_avd_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_EOS,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void avd_apply_timestamp(struct bcm7429_avd_ctx *ctx,
				struct vb2_v4l2_buffer *dst_buf,
				u32 ppb_flags, u32 ppb_pts)
{
	struct bcm7429_avd_ts_entry *ent;

	if ((ppb_flags & AVD_PPB_FLAG_PTS_VALID) && ppb_pts != 0) {
		ent = &ctx->ts_ring[ppb_pts & AVD_TS_RING_MASK];
		if (ent->tag == ppb_pts) {
			dst_buf->vb2_buf.timestamp = ent->timestamp;
			dst_buf->timecode = ent->timecode;
			dst_buf->flags &= ~(V4L2_BUF_FLAG_TIMECODE |
					    V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
			dst_buf->flags |= ent->flags;
			ent->tag = 0;
			if (ctx->ts_fifo_rd != ctx->ts_fifo_wr)
				ctx->ts_fifo_rd++;
			return;
		}
	}

	/* Fallback FIFO if hardware did not attach a matching 0x21 PTS tag */
	if (ctx->ts_fifo_rd != ctx->ts_fifo_wr) {
		ent = &ctx->ts_fifo[ctx->ts_fifo_rd & AVD_TS_RING_MASK];
		ctx->ts_fifo_rd++;
		dst_buf->vb2_buf.timestamp = ent->timestamp;
		dst_buf->timecode = ent->timecode;
		dst_buf->flags &= ~(V4L2_BUF_FLAG_TIMECODE |
				    V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
		dst_buf->flags |= ent->flags;
	}
}

/* ==================== Async Hardware Decode Worker ==================== */

static void bcm7429_avd_worker(struct work_struct *work)
{
	struct bcm7429_avd_dev *dev =
		container_of(work, struct bcm7429_avd_dev, worker.work);
	struct bcm7429_avd_ctx *ctx;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct vb2_queue *dst_vq;
	bool made_progress = false;
	bool need_resched = false;
	int iter;

	mutex_lock(&dev->hw_lock);

	ctx = dev->active_ctx;
	if (!ctx || READ_ONCE(ctx->stopping) || !dev->ch_started) {
		mutex_unlock(&dev->hw_lock);
		return;
	}

	m2m_ctx = ctx->fh.m2m_ctx;
	dst_vq = v4l2_m2m_get_dst_vq(m2m_ctx);

	/* 1. Feed ready OUTPUT buffers into circular XPT_RAVE_CX0 CDB/ITB */
	while (!READ_ONCE(ctx->stopping) &&
	       v4l2_m2m_num_src_bufs_ready(m2m_ctx) > 0) {
		struct vb2_v4l2_buffer *src_buf = v4l2_m2m_next_src_buf(m2m_ctx);
		size_t len;
		const u8 *vaddr;
		int ret;

		if (!src_buf)
			break;

		len = vb2_get_plane_payload(&src_buf->vb2_buf, 0);
		vaddr = vb2_plane_vaddr(&src_buf->vb2_buf, 0);

		if (len == 0 || !vaddr) {
			src_buf = v4l2_m2m_src_buf_remove(m2m_ctx);
			ctx->cur_src_off = 0;
			ctx->cur_src_pts_emitted = false;
			if (src_buf) {
				src_buf->sequence = ctx->out_seq++;
				v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_DONE);
				made_progress = true;
			}
			continue;
		}

		ret = bcm7429_avd_rave_feed_buf(dev, ctx, vaddr, len, src_buf);
		if (ret == -EAGAIN)
			break;

		src_buf = v4l2_m2m_src_buf_remove(m2m_ctx);
		if (src_buf) {
			src_buf->sequence = ctx->out_seq++;
			v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_DONE);
			made_progress = true;
		}
	}

	/* 2. If draining and all OUTPUT buffers are fed, push AVD0 EOS sequence */
	if (ctx->draining && !ctx->eos_fed &&
	    v4l2_m2m_num_src_bufs_ready(m2m_ctx) == 0) {
		if (bcm7429_avd_rave_feed_eos(dev, ctx) == 0) {
			ctx->eos_fed = true;
			ctx->eos_fed_jiffies = jiffies;
			made_progress = true;
		}
	}

	/* 3. Drain decoded PPBs from HIM DeliveryQueue into CAPTURE buffers */
	for (iter = 0; iter < 16 && !READ_ONCE(ctx->stopping); iter++) {
		void __iomem *ppb;
		u32 ppb_flags, luma_pa, chroma_pa, hsize, vsize;
		u32 luma_sh, chroma_sh, ppb_pts, coded_wh, h264_val, ext0_flags;
		u32 coded_w, coded_h, cr_l = 0, cr_r = 0, cr_t = 0, cr_b = 0;
		u32 crop_x, crop_y, disp_w, disp_h;
		struct vb2_v4l2_buffer *dst_buf;
		u8 *dst_va;

		if (!ctx->pending_ppb_pa) {
			if (!bcm7429_avd_dq_pop(dev, &ctx->pending_ppb_pa))
				break;
		}

		ppb = bcm7429_avd_pa_to_uc(dev, ctx->pending_ppb_pa);
		if (!ppb) {
			dev_warn_ratelimited(dev->dev,
					     "Invalid PPB PA 0x%08x\n",
					     ctx->pending_ppb_pa);
			ctx->pending_ppb_pa = 0;
			continue;
		}

		rmb();
		ppb_flags  = __raw_readl(ppb + 0x000);
		luma_pa    = __raw_readl(ppb + 0x004);
		chroma_pa  = __raw_readl(ppb + 0x008);
		hsize      = __raw_readl(ppb + 0x00c);
		vsize      = __raw_readl(ppb + 0x010);
		luma_sh    = __raw_readl(ppb + 0x014);
		chroma_sh  = __raw_readl(ppb + 0x018);
		ppb_pts    = __raw_readl(ppb + 0x034);
		coded_wh   = __raw_readl(ppb + 0x074);
		h264_val   = __raw_readl(ppb + 0x0a4);
		ext0_flags = __raw_readl(ppb + 0x13c);

		if (ext0_flags & AVD_PPB_EXT0_LAST_PIC)
			ctx->saw_last_pic = true;

		if (hsize < 16 || vsize < 16 ||
		    hsize > AVD_MAX_WIDTH || vsize > AVD_MAX_HEIGHT ||
		    luma_sh < 16 || chroma_sh < 16) {
			bcm7429_avd_rq_push(dev, ctx->pending_ppb_pa);
			ctx->pending_ppb_pa = 0;
			continue;
		}

		coded_w = (coded_wh >> 16) & 0xffffU;
		coded_h = coded_wh & 0xffffU;
		if (ctx->avd_proto == AVD_PROTO_H264 &&
		    (h264_val & AVD_PPB_H264_CROP_VALID)) {
			u32 w_rl = __raw_readl(ppb + 0x0d0);
			u32 w_bt = __raw_readl(ppb + 0x0d4);

			cr_r = w_rl & 0xffffU;
			cr_l = (w_rl >> 16) & 0xffffU;
			cr_b = w_bt & 0xffffU;
			cr_t = (w_bt >> 16) & 0xffffU;
		}

		crop_x = cr_l & ~3U;
		crop_y = cr_t & ~1U;
		if (ctx->avd_proto == AVD_PROTO_VP8) {
			u32 vp8_dw = __raw_readl(ppb + 0x0ac);
			u32 vp8_dh = __raw_readl(ppb + 0x0b0);

			disp_w = (vp8_dw >= 16 && vp8_dw <= hsize) ?
				 (vp8_dw & ~1U) : (hsize & ~1U);
			disp_h = (vp8_dh >= 16 && vp8_dh <= vsize) ?
				 (vp8_dh & ~1U) : (vsize & ~1U);
		} else {
			if (cr_l + cr_r > 0 && cr_l + cr_r < hsize &&
			    (coded_w == 0 || hsize >= coded_w))
				disp_w = (hsize - cr_l - cr_r) & ~1U;
			else
				disp_w = hsize & ~1U;

			if (cr_t + cr_b > 0 && cr_t + cr_b < vsize &&
			    (coded_h == 0 || vsize >= coded_h))
				disp_h = (vsize - cr_t - cr_b) & ~1U;
			else
				disp_h = (vsize == 1088U) ? 1080U : (vsize & ~1U);
		}

		disp_w = clamp(disp_w, AVD_MIN_WIDTH, AVD_MAX_WIDTH);
		disp_h = clamp(disp_h, AVD_MIN_HEIGHT, AVD_MAX_HEIGHT);

		/* Dynamic Resolution Change (DRC) check */
		if (disp_w != ctx->src_disp_w || disp_h != ctx->src_disp_h) {
			bool need_drc = !vb2_is_streaming(dst_vq) ||
					ctx->cap_fmt.width != disp_w ||
					ctx->cap_fmt.height != disp_h;

			ctx->src_disp_w = disp_w;
			ctx->src_disp_h = disp_h;
			ctx->src_crop_x = crop_x;
			ctx->src_crop_y = crop_y;
			ctx->compose.left = 0;
			ctx->compose.top = 0;
			ctx->compose.width = disp_w;
			ctx->compose.height = disp_h;

			dev_dbg(dev->dev,
				"Stream format: ppb=%ux%u coded=%ux%u crop=(%u,%u,%u,%u) -> %ux%u (drc=%d)\n",
				hsize, vsize, coded_w, coded_h,
				cr_l, cr_r, cr_t, cr_b, disp_w, disp_h, need_drc);

			if (need_drc) {
				avd_fill_cap_pixfmt(&ctx->cap_fmt,
						    ctx->cap_fmt.pixelformat,
						    disp_w, disp_h);
				ctx->drc_pending = true;
				avd_queue_src_change_event(ctx);

				if (vb2_is_streaming(dst_vq)) {
					dst_buf = v4l2_m2m_dst_buf_remove(m2m_ctx);
					if (dst_buf) {
						vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
						v4l2_m2m_last_buffer_done(m2m_ctx, dst_buf);
					} else {
						v4l2_m2m_mark_stopped(m2m_ctx);
					}
				}
				/* Hold pending_ppb_pa until CAPTURE is reconfigured */
				break;
			}
		}

		if (ctx->drc_pending || !vb2_is_streaming(dst_vq))
			break;

		dst_buf = v4l2_m2m_dst_buf_remove(m2m_ctx);
		if (!dst_buf)
			break;

		dst_va = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
		if (dst_va &&
		    vb2_plane_size(&dst_buf->vb2_buf, 0) >=
		    ctx->cap_fmt.plane_fmt[0].sizeimage) {
			dma_addr_t *p_pa = vb2_plane_cookie(&dst_buf->vb2_buf, 0);
			dma_addr_t dst_pa = p_pa ? *p_pa : 0;

			bcm7429_avd_detile_frame(dev, luma_pa, chroma_pa,
						 luma_sh, chroma_sh,
						 crop_x, crop_y,
						 disp_w, disp_h,
						 ctx->cap_fmt.pixelformat,
						 dst_va, dst_pa,
						 ctx->cap_fmt.plane_fmt[0].bytesperline,
						 ctx->cap_fmt.plane_fmt[0].sizeimage);
			vb2_set_plane_payload(&dst_buf->vb2_buf, 0,
					      ctx->cap_fmt.plane_fmt[0].sizeimage);
		} else {
			vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
		}

		/* Immediately recycle AVD0 picture atom via ReleaseQueue */
		bcm7429_avd_rq_push(dev, ctx->pending_ppb_pa);
		ctx->pending_ppb_pa = 0;

		dst_buf->field = V4L2_FIELD_NONE;
		dst_buf->sequence = ctx->cap_seq++;
		avd_apply_timestamp(ctx, dst_buf, ppb_flags, ppb_pts);

		ctx->last_frame_jiffies = jiffies;
		if (ctx->frames_in_flight > 0)
			ctx->frames_in_flight--;

		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_DONE);
		made_progress = true;
	}

	/* 4. Complete EOS drain once AVD0 finishes flushing all buffered frames */
	if (ctx->draining && ctx->eos_fed && !ctx->eos_sent &&
	    !ctx->pending_ppb_pa && !ctx->drc_pending) {
		unsigned long ref_jiff =
			time_after(ctx->last_frame_jiffies, ctx->eos_fed_jiffies) ?
			ctx->last_frame_jiffies : ctx->eos_fed_jiffies;
		bool caught_up = bcm7429_avd_rave_itb_caught_up(dev);

		if (ctx->saw_last_pic ||
		    (caught_up && time_after(jiffies, ref_jiff + msecs_to_jiffies(100))) ||
		    time_after(jiffies, ref_jiff + msecs_to_jiffies(500))) {
			if (vb2_is_streaming(dst_vq)) {
				struct vb2_v4l2_buffer *dst_buf =
					v4l2_m2m_dst_buf_remove(m2m_ctx);

				if (dst_buf) {
					vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
					v4l2_m2m_last_buffer_done(m2m_ctx, dst_buf);
				} else {
					v4l2_m2m_mark_stopped(m2m_ctx);
				}
			}
			avd_queue_eos_event(ctx);
			ctx->draining = false;
			ctx->eos_sent = true;
			ctx->frames_in_flight = 0;
		}
	}

	/* 5. Reschedule only while work is actively in flight or draining */
	if (!READ_ONCE(ctx->stopping)) {
		if (v4l2_m2m_num_src_bufs_ready(m2m_ctx) > 0)
			need_resched = true;
		else if (ctx->draining && !ctx->eos_sent && !ctx->drc_pending)
			need_resched = true;
		else if (!ctx->drc_pending &&
			 (ctx->frames_in_flight > 0 ||
			  !bcm7429_avd_rave_itb_caught_up(dev)) &&
			 (vb2_is_streaming(dst_vq) || ctx->src_disp_w == 0))
			need_resched = true;
		else if (!ctx->drc_pending && ctx->pending_ppb_pa &&
			 vb2_is_streaming(dst_vq) &&
			 v4l2_m2m_num_dst_bufs_ready(m2m_ctx) > 0)
			need_resched = true;
	}

	if (need_resched) {
		unsigned long delay = made_progress ? 0 : 1;

		queue_delayed_work(dev->wq, &dev->worker, delay);
	}

	mutex_unlock(&dev->hw_lock);
}

/* ==================== V4L2 M2M & VB2 Queue Ops ==================== */

static void bcm7429_avd_device_run(void *priv)
{
	struct bcm7429_avd_ctx *ctx = priv;
	struct bcm7429_avd_dev *dev = ctx->dev;

	queue_delayed_work(dev->wq, &dev->worker, 0);
	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
}

static int bcm7429_avd_job_ready(void *priv)
{
	struct bcm7429_avd_ctx *ctx = priv;

	return !READ_ONCE(ctx->stopping);
}

static const struct v4l2_m2m_ops bcm7429_avd_m2m_ops = {
	.device_run = bcm7429_avd_device_run,
	.job_ready  = bcm7429_avd_job_ready,
};

static int bcm7429_avd_queue_setup(struct vb2_queue *vq,
				   unsigned int *nbuffers,
				   unsigned int *nplanes,
				   unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct bcm7429_avd_ctx *ctx = vb2_get_drv_priv(vq);
	u32 expected_sz;

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		expected_sz = ctx->out_fmt.plane_fmt[0].sizeimage;
		if (*nbuffers < 2)
			*nbuffers = 2;
	} else {
		expected_sz = ctx->cap_fmt.plane_fmt[0].sizeimage;
		*nbuffers = clamp_t(unsigned int, *nbuffers,
				    AVD_MIN_CAPTURE_BUFS, 8U);
	}

	if (*nplanes) {
		if (*nplanes != 1 || sizes[0] < expected_sz)
			return -EINVAL;
		return 0;
	}

	*nplanes = 1;
	sizes[0] = expected_sz;
	return 0;
}

static int bcm7429_avd_buf_prepare(struct vb2_buffer *vb)
{
	struct bcm7429_avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		if (vb2_get_plane_payload(vb, 0) > vb2_plane_size(vb, 0))
			return -EINVAL;
	} else {
		if (vb2_plane_size(vb, 0) < ctx->cap_fmt.plane_fmt[0].sizeimage)
			return -EINVAL;
	}
	return 0;
}

static void bcm7429_avd_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct bcm7429_avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);

	if (ctx->dev->active_ctx == ctx && !READ_ONCE(ctx->stopping))
		queue_delayed_work(ctx->dev->wq, &ctx->dev->worker, 0);
}

static void avd_return_all_bufs(struct bcm7429_avd_ctx *ctx,
				enum v4l2_buf_type type,
				enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *vbuf;

	if (V4L2_TYPE_IS_OUTPUT(type)) {
		while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vbuf, state);
	} else {
		while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vbuf, state);
	}
}

static int bcm7429_avd_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct bcm7429_avd_ctx *ctx = vb2_get_drv_priv(q);
	struct bcm7429_avd_dev *dev = ctx->dev;
	int ret = 0;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		mutex_lock(&dev->hw_lock);
		if (dev->active_ctx && dev->active_ctx != ctx) {
			mutex_unlock(&dev->hw_lock);
			avd_return_all_bufs(ctx, q->type, VB2_BUF_STATE_QUEUED);
			return -EBUSY;
		}

		ret = bcm7429_avd_hw_ensure_booted(dev);
		if (!ret)
			ret = bcm7429_avd_hw_open_channel(dev);
		if (!ret)
			ret = bcm7429_avd_hw_start_channel(dev, ctx->avd_proto);

		if (ret) {
			bcm7429_avd_hw_close_channel(dev);
			dev->active_ctx = NULL;
			mutex_unlock(&dev->hw_lock);
			avd_return_all_bufs(ctx, q->type, VB2_BUF_STATE_QUEUED);
			return ret;
		}

		dev->active_ctx = ctx;
		ctx->out_seq = 0;
		ctx->cur_src_off = 0;
		ctx->cur_src_pts_emitted = false;
		ctx->draining = false;
		ctx->eos_fed = false;
		ctx->eos_sent = false;
		ctx->saw_last_pic = false;
		ctx->frames_in_flight = 0;
		ctx->ts_fifo_rd = 0;
		ctx->ts_fifo_wr = 0;
		ctx->last_frame_jiffies = jiffies;
		WRITE_ONCE(ctx->stopping, false);
		mutex_unlock(&dev->hw_lock);
	} else {
		mutex_lock(&dev->hw_lock);
		ctx->cap_seq = 0;
		ctx->drc_pending = false;
		ctx->eos_sent = false;
		WRITE_ONCE(ctx->stopping, false);
		vb2_clear_last_buffer_dequeued(q);
		mutex_unlock(&dev->hw_lock);
	}

	queue_delayed_work(dev->wq, &dev->worker, 0);
	return 0;
}

static void bcm7429_avd_stop_streaming(struct vb2_queue *q)
{
	struct bcm7429_avd_ctx *ctx = vb2_get_drv_priv(q);
	struct bcm7429_avd_dev *dev = ctx->dev;
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;

	WRITE_ONCE(ctx->stopping, true);
	cancel_delayed_work_sync(&dev->worker);

	v4l2_m2m_update_stop_streaming_state(m2m_ctx, q);

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		mutex_lock(&dev->hw_lock);
		if (dev->active_ctx == ctx) {
			bcm7429_avd_hw_stop_channel(dev);
			if (ctx->pending_ppb_pa) {
				bcm7429_avd_rq_push(dev, ctx->pending_ppb_pa);
				ctx->pending_ppb_pa = 0;
			}
			bcm7429_avd_drain_and_release_dq(dev);
			bcm7429_avd_hw_reset_rave(dev);

			ctx->cur_src_off = 0;
			ctx->cur_src_pts_emitted = false;
			ctx->draining = false;
			ctx->eos_fed = false;
			ctx->eos_sent = false;
			ctx->saw_last_pic = false;
			ctx->frames_in_flight = 0;
			ctx->ts_fifo_rd = 0;
			ctx->ts_fifo_wr = 0;

			if (!vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m_ctx))) {
				bcm7429_avd_hw_close_channel(dev);
				dev->active_ctx = NULL;
			}
		}
		WRITE_ONCE(ctx->stopping, false);
		mutex_unlock(&dev->hw_lock);

		avd_return_all_bufs(ctx, q->type, VB2_BUF_STATE_ERROR);
	} else {
		avd_return_all_bufs(ctx, q->type, VB2_BUF_STATE_ERROR);

		mutex_lock(&dev->hw_lock);
		WRITE_ONCE(ctx->stopping, false);
		if (dev->active_ctx == ctx &&
		    !vb2_is_streaming(v4l2_m2m_get_src_vq(m2m_ctx))) {
			if (ctx->pending_ppb_pa) {
				bcm7429_avd_rq_push(dev, ctx->pending_ppb_pa);
				ctx->pending_ppb_pa = 0;
			}
			bcm7429_avd_hw_close_channel(dev);
			dev->active_ctx = NULL;
		}
		mutex_unlock(&dev->hw_lock);
	}
}

static const struct vb2_ops bcm7429_avd_vb2_ops = {
	.queue_setup     = bcm7429_avd_queue_setup,
	.buf_prepare     = bcm7429_avd_buf_prepare,
	.buf_queue       = bcm7429_avd_buf_queue,
	.start_streaming = bcm7429_avd_start_streaming,
	.stop_streaming  = bcm7429_avd_stop_streaming,
	.wait_prepare    = vb2_ops_wait_prepare,
	.wait_finish     = vb2_ops_wait_finish,
};

/*
 * Cached physically-contiguous capture buffer allocator (zero-copy M2MC DMA).
 *
 * Allocates cached lowmem pages from DMA_CMA via dma_alloc_noncoherent() so
 * M2MC writes directly into the V4L2 CAPTURE buffer PA while userspace mmap()
 * reads at full cached DDR bandwidth (~800 MB/s). Transparently falls back to
 * vmalloc_user() (with M2MC avd_mem staging) if CMA is unavailable.
 */
struct bcm7429_avd_cap_buf {
	struct device *dev;
	void *vaddr;
	dma_addr_t dma_addr;
	unsigned long size;
	bool is_contig;
	refcount_t refcount;
	struct vb2_vmarea_handler handler;
};

static void avd_cap_put(void *buf_priv)
{
	struct bcm7429_avd_cap_buf *buf = buf_priv;

	if (!refcount_dec_and_test(&buf->refcount))
		return;

	if (buf->is_contig)
		dma_free_noncoherent(buf->dev, buf->size, buf->vaddr,
				     buf->dma_addr, DMA_FROM_DEVICE);
	else
		vfree(buf->vaddr);

	put_device(buf->dev);
	kfree(buf);
}

static void *avd_cap_alloc(struct vb2_buffer *vb, struct device *dev,
			   unsigned long size)
{
	struct bcm7429_avd_cap_buf *buf;
	unsigned long alloc_sz = PAGE_ALIGN(size);

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	buf->dev = get_device(dev);
	buf->size = alloc_sz;

	buf->vaddr = dma_alloc_noncoherent(dev, alloc_sz, &buf->dma_addr,
					   DMA_FROM_DEVICE,
					   GFP_KERNEL | __GFP_NOWARN);
	if (buf->vaddr) {
		buf->is_contig = true;
	} else {
		buf->dma_addr = 0;
		buf->vaddr = vmalloc_user(alloc_sz);
		if (!buf->vaddr) {
			put_device(buf->dev);
			kfree(buf);
			return ERR_PTR(-ENOMEM);
		}
	}

	buf->handler.refcount = &buf->refcount;
	buf->handler.put = avd_cap_put;
	buf->handler.arg = buf;
	refcount_set(&buf->refcount, 1);
	return buf;
}

static void *avd_cap_cookie(struct vb2_buffer *vb, void *buf_priv)
{
	struct bcm7429_avd_cap_buf *buf = buf_priv;

	return &buf->dma_addr;
}

static void *avd_cap_vaddr(struct vb2_buffer *vb, void *buf_priv)
{
	struct bcm7429_avd_cap_buf *buf = buf_priv;

	return buf->vaddr;
}

static unsigned int avd_cap_num_users(void *buf_priv)
{
	struct bcm7429_avd_cap_buf *buf = buf_priv;

	return refcount_read(&buf->refcount);
}

static int avd_cap_mmap(void *buf_priv, struct vm_area_struct *vma)
{
	struct bcm7429_avd_cap_buf *buf = buf_priv;
	unsigned long usize = vma->vm_end - vma->vm_start;
	int ret;

	if (!buf)
		return -EINVAL;

	if (buf->is_contig) {
		if (usize > buf->size)
			return -EINVAL;
		ret = remap_pfn_range(vma, vma->vm_start,
				      buf->dma_addr >> PAGE_SHIFT,
				      usize, vma->vm_page_prot);
		if (ret)
			return ret;
		vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	} else {
		ret = remap_vmalloc_range(vma, buf->vaddr, 0);
		if (ret)
			return ret;
		vm_flags_set(vma, VM_DONTEXPAND);
	}

	vma->vm_private_data = &buf->handler;
	vma->vm_ops = &vb2_common_vm_ops;
	vma->vm_ops->open(vma);
	return 0;
}

static const struct vb2_mem_ops bcm7429_avd_cap_memops = {
	.alloc     = avd_cap_alloc,
	.put       = avd_cap_put,
	.cookie    = avd_cap_cookie,
	.vaddr     = avd_cap_vaddr,
	.mmap      = avd_cap_mmap,
	.num_users = avd_cap_num_users,
};

static int bcm7429_avd_queue_init(void *priv, struct vb2_queue *src_vq,
				  struct vb2_queue *dst_vq)
{
	struct bcm7429_avd_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &bcm7429_avd_vb2_ops;
	src_vq->mem_ops = &vb2_vmalloc_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = ctx->dev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &bcm7429_avd_vb2_ops;
	dst_vq->mem_ops = &bcm7429_avd_cap_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;
	return vb2_queue_init(dst_vq);
}

/* ==================== V4L2 IOCTL Operations ==================== */

static int vidioc_querycap(struct file *file, void *priv,
			   struct v4l2_capability *cap)
{
	strscpy(cap->driver, BCM7429_AVD_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Broadcom BCM7429 AVD0 Decoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 BCM7429_AVD_DRV_NAME);
	return 0;
}

static int vidioc_enum_fmt_vid_out(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(avd_out_fmts))
		return -EINVAL;

	f->pixelformat = avd_out_fmts[f->index].fourcc;
	f->flags = avd_out_fmts[f->index].flags;
	return 0;
}

static int vidioc_enum_fmt_vid_cap(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(avd_cap_fmts))
		return -EINVAL;

	f->pixelformat = avd_cap_fmts[f->index].fourcc;
	f->flags = avd_cap_fmts[f->index].flags;
	return 0;
}

static int vidioc_enum_framesizes(struct file *file, void *priv,
				  struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	if (!is_supported_fourcc(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = AVD_MIN_WIDTH;
	fsize->stepwise.max_width = AVD_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = AVD_MIN_HEIGHT;
	fsize->stepwise.max_height = AVD_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int vidioc_g_fmt_vid_out_mplane(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct bcm7429_avd_ctx *ctx = fh_to_ctx(priv);

	f->fmt.pix_mp = ctx->out_fmt;
	return 0;
}

static int vidioc_g_fmt_vid_cap_mplane(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct bcm7429_avd_ctx *ctx = fh_to_ctx(priv);

	f->fmt.pix_mp = ctx->cap_fmt;
	return 0;
}

static int vidioc_try_fmt_vid_out_mplane(struct file *file, void *priv,
					 struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *mp = &f->fmt.pix_mp;

	avd_fill_out_pixfmt(mp, mp->pixelformat, mp->width, mp->height,
			    mp->plane_fmt[0].sizeimage);
	return 0;
}

static int vidioc_try_fmt_vid_cap_mplane(struct file *file, void *priv,
					 struct v4l2_format *f)
{
	struct bcm7429_avd_ctx *ctx = fh_to_ctx(priv);
	struct v4l2_pix_format_mplane *mp = &f->fmt.pix_mp;
	u32 w = ctx->src_disp_w ? ctx->src_disp_w : mp->width;
	u32 h = ctx->src_disp_h ? ctx->src_disp_h : mp->height;

	avd_fill_cap_pixfmt(mp, mp->pixelformat, w, h);
	mp->colorspace = ctx->out_fmt.colorspace;
	mp->ycbcr_enc = ctx->out_fmt.ycbcr_enc;
	mp->quantization = ctx->out_fmt.quantization;
	mp->xfer_func = ctx->out_fmt.xfer_func;
	return 0;
}

static int vidioc_s_fmt_vid_out_mplane(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct bcm7429_avd_ctx *ctx = fh_to_ctx(priv);
	struct vb2_queue *src_vq = v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	const struct bcm7429_avd_fmt *fmt;
	int ret;

	if (vb2_is_busy(src_vq))
		return -EBUSY;

	ret = vidioc_try_fmt_vid_out_mplane(file, priv, f);
	if (ret)
		return ret;

	fmt = find_out_fmt(f->fmt.pix_mp.pixelformat);
	ctx->out_fmt = f->fmt.pix_mp;
	ctx->avd_proto = fmt->avd_proto;

	/* Propagate colorspace and initial dimensions to CAPTURE if not yet locked */
	ctx->cap_fmt.colorspace = ctx->out_fmt.colorspace;
	ctx->cap_fmt.ycbcr_enc = ctx->out_fmt.ycbcr_enc;
	ctx->cap_fmt.quantization = ctx->out_fmt.quantization;
	ctx->cap_fmt.xfer_func = ctx->out_fmt.xfer_func;

	if (!vb2_is_busy(dst_vq) && ctx->src_disp_w == 0) {
		avd_fill_cap_pixfmt(&ctx->cap_fmt, ctx->cap_fmt.pixelformat,
				    ctx->out_fmt.width, ctx->out_fmt.height);
		ctx->compose.left = 0;
		ctx->compose.top = 0;
		ctx->compose.width = ctx->cap_fmt.width;
		ctx->compose.height = ctx->cap_fmt.height;
	}

	return 0;
}

static int vidioc_s_fmt_vid_cap_mplane(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct bcm7429_avd_ctx *ctx = fh_to_ctx(priv);
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	int ret;

	if (vb2_is_busy(dst_vq))
		return -EBUSY;

	ret = vidioc_try_fmt_vid_cap_mplane(file, priv, f);
	if (ret)
		return ret;

	ctx->cap_fmt = f->fmt.pix_mp;
	if (ctx->src_disp_w == 0) {
		ctx->compose.left = 0;
		ctx->compose.top = 0;
		ctx->compose.width = ctx->cap_fmt.width;
		ctx->compose.height = ctx->cap_fmt.height;
	}

	return 0;
}

static int vidioc_g_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct bcm7429_avd_ctx *ctx = fh_to_ctx(priv);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r = ctx->compose;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->cap_fmt.width;
		s->r.height = ctx->cap_fmt.height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_try_decoder_cmd(struct file *file, void *priv,
				  struct v4l2_decoder_cmd *cmd)
{
	return v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);
}

static int vidioc_decoder_cmd(struct file *file, void *priv,
			      struct v4l2_decoder_cmd *cmd)
{
	struct bcm7429_avd_ctx *ctx = fh_to_ctx(priv);
	struct bcm7429_avd_dev *dev = ctx->dev;
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_queue *src_vq = v4l2_m2m_get_src_vq(m2m_ctx);
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(m2m_ctx);
	int ret;

	ret = vidioc_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	if (cmd->cmd == V4L2_DEC_CMD_STOP) {
		mutex_lock(&dev->hw_lock);
		if (!vb2_is_streaming(src_vq)) {
			if (vb2_is_streaming(dst_vq)) {
				struct vb2_v4l2_buffer *dst_buf =
					v4l2_m2m_dst_buf_remove(m2m_ctx);

				if (dst_buf) {
					vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
					v4l2_m2m_last_buffer_done(m2m_ctx, dst_buf);
				} else {
					v4l2_m2m_mark_stopped(m2m_ctx);
				}
			}
			avd_queue_eos_event(ctx);
			ctx->eos_sent = true;
			mutex_unlock(&dev->hw_lock);
			return 0;
		}

		ctx->draining = true;
		ctx->eos_sent = false;
		mutex_unlock(&dev->hw_lock);

		queue_delayed_work(dev->wq, &dev->worker, 0);
		return 0;
	}

	if (cmd->cmd == V4L2_DEC_CMD_START) {
		mutex_lock(&dev->hw_lock);
		ctx->draining = false;
		ctx->eos_fed = false;
		ctx->eos_sent = false;
		ctx->saw_last_pic = false;
		vb2_clear_last_buffer_dequeued(dst_vq);
		mutex_unlock(&dev->hw_lock);

		queue_delayed_work(dev->wq, &dev->worker, 0);
		return 0;
	}

	return -EINVAL;
}

static int vidioc_subscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static const struct v4l2_ioctl_ops bcm7429_avd_ioctl_ops = {
	.vidioc_querycap             = vidioc_querycap,

	.vidioc_enum_fmt_vid_out     = vidioc_enum_fmt_vid_out,
	.vidioc_enum_fmt_vid_cap     = vidioc_enum_fmt_vid_cap,
	.vidioc_enum_framesizes      = vidioc_enum_framesizes,

	.vidioc_g_fmt_vid_out_mplane   = vidioc_g_fmt_vid_out_mplane,
	.vidioc_g_fmt_vid_cap_mplane   = vidioc_g_fmt_vid_cap_mplane,
	.vidioc_try_fmt_vid_out_mplane = vidioc_try_fmt_vid_out_mplane,
	.vidioc_try_fmt_vid_cap_mplane = vidioc_try_fmt_vid_cap_mplane,
	.vidioc_s_fmt_vid_out_mplane   = vidioc_s_fmt_vid_out_mplane,
	.vidioc_s_fmt_vid_cap_mplane   = vidioc_s_fmt_vid_cap_mplane,

	.vidioc_g_selection          = vidioc_g_selection,

	.vidioc_reqbufs              = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs          = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf             = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf                 = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf                = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf          = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_expbuf               = v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon             = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff            = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_decoder_cmd      = vidioc_try_decoder_cmd,
	.vidioc_decoder_cmd          = vidioc_decoder_cmd,

	.vidioc_subscribe_event      = vidioc_subscribe_event,
	.vidioc_unsubscribe_event    = v4l2_event_unsubscribe,
};

/* ==================== V4L2 File Operations ==================== */

static int bcm7429_avd_open(struct file *file)
{
	struct bcm7429_avd_dev *dev = video_drvdata(file);
	struct bcm7429_avd_ctx *ctx;
	struct v4l2_ctrl *ctrl;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	ctrl = v4l2_ctrl_new_std(&ctx->ctrl_hdl, NULL,
				 V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
				 1, 16, 1, AVD_MIN_CAPTURE_BUFS);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (ctx->ctrl_hdl.error) {
		ret = ctx->ctrl_hdl.error;
		goto err_ctrl;
	}
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	/* Initialize default 1080p H.264 -> NV12 formats */
	avd_fill_out_pixfmt(&ctx->out_fmt, V4L2_PIX_FMT_H264,
			    AVD_DEFAULT_WIDTH, AVD_DEFAULT_HEIGHT,
			    AVD_DEFAULT_SRC_SIZE);
	ctx->avd_proto = AVD_PROTO_H264;
	ctx->out_fmt.colorspace = V4L2_COLORSPACE_DEFAULT;
	avd_fill_cap_pixfmt(&ctx->cap_fmt, V4L2_PIX_FMT_NV12,
			    AVD_DEFAULT_WIDTH, AVD_DEFAULT_HEIGHT);
	ctx->cap_fmt.colorspace = V4L2_COLORSPACE_DEFAULT;
	ctx->compose.left = 0;
	ctx->compose.top = 0;
	ctx->compose.width = AVD_DEFAULT_WIDTH;
	ctx->compose.height = AVD_DEFAULT_HEIGHT;

	if (mutex_lock_interruptible(&dev->dev_mutex)) {
		ret = -ERESTARTSYS;
		goto err_ctrl;
	}

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx,
					    bcm7429_avd_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&dev->dev_mutex);
		goto err_ctrl;
	}

	/* Allow decoupled async ring-buffer decoding & header parsing before CAP STREAMON */
	ctx->fh.m2m_ctx->out_q_ctx.buffered = true;
	ctx->fh.m2m_ctx->cap_q_ctx.buffered = true;
	ctx->fh.m2m_ctx->ignore_cap_streaming = true;

	v4l2_fh_add(&ctx->fh);
	mutex_unlock(&dev->dev_mutex);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int bcm7429_avd_release(struct file *file)
{
	struct bcm7429_avd_dev *dev = video_drvdata(file);
	struct bcm7429_avd_ctx *ctx = fh_to_ctx(file->private_data);

	mutex_lock(&dev->dev_mutex);

	WRITE_ONCE(ctx->stopping, true);
	cancel_delayed_work_sync(&dev->worker);

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);

	mutex_lock(&dev->hw_lock);
	if (dev->active_ctx == ctx) {
		if (ctx->pending_ppb_pa) {
			bcm7429_avd_rq_push(dev, ctx->pending_ppb_pa);
			ctx->pending_ppb_pa = 0;
		}
		bcm7429_avd_hw_close_channel(dev);
		dev->active_ctx = NULL;
	}
	mutex_unlock(&dev->hw_lock);

	v4l2_fh_del(&ctx->fh);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	kfree(ctx);

	mutex_unlock(&dev->dev_mutex);
	return 0;
}

static const struct v4l2_file_operations bcm7429_avd_fops = {
	.owner          = THIS_MODULE,
	.open           = bcm7429_avd_open,
	.release        = bcm7429_avd_release,
	.poll           = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap           = v4l2_m2m_fop_mmap,
};

/* ==================== Platform Driver Probe & Remove ==================== */

static int bcm7429_avd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bcm7429_avd_dev *avd;
	struct device_node *mem_np;
	struct resource mem_res;
	struct resource *rave_res;
	struct video_device *vfd;
	int ret;

	avd = devm_kzalloc(dev, sizeof(*avd), GFP_KERNEL);
	if (!avd)
		return -ENOMEM;

	avd->dev = dev;
	dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	mutex_init(&avd->dev_mutex);
	mutex_init(&avd->hw_lock);
	init_completion(&avd->mbx_done);
	init_completion(&avd->m2mc_done);
	INIT_DELAYED_WORK(&avd->worker, bcm7429_avd_worker);

	/* 1. Map dedicated AVD0/SVD0, XPT_RAVE, and optional M2MC MMIO regions */
	avd->avd_mmio = devm_platform_ioremap_resource_byname(pdev, "avd");
	if (IS_ERR(avd->avd_mmio))
		return dev_err_probe(dev, PTR_ERR(avd->avd_mmio),
				     "failed to map avd MMIO\n");

	rave_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "rave");
	if (!rave_res)
		return dev_err_probe(dev, -ENODEV, "missing rave MMIO resource\n");
	avd->rave_phys = rave_res->start;
	avd->rave_mmio = devm_ioremap_resource(dev, rave_res);
	if (IS_ERR(avd->rave_mmio))
		return dev_err_probe(dev, PTR_ERR(avd->rave_mmio),
				     "failed to map rave MMIO\n");

	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "m2mc")) {
		avd->m2mc_mmio = devm_platform_ioremap_resource_byname(pdev, "m2mc");
		if (IS_ERR(avd->m2mc_mmio)) {
			dev_warn(dev, "Failed to map m2mc MMIO (%ld); using CPU detiler\n",
				 PTR_ERR(avd->m2mc_mmio));
			avd->m2mc_mmio = NULL;
		}
	}

	/* 2. Lookup shared SUN_TOP_CTRL syscon (or ioremap fallback) & CLKGEN */
	avd->sun_regmap = syscon_regmap_lookup_by_phandle(dev->of_node,
							  "brcm,sun-top-ctrl");
	if (IS_ERR(avd->sun_regmap)) {
		avd->sun_regmap = NULL;
		avd->sun_mmio = devm_ioremap(dev, BCM7429_SUN_PHYS_BASE,
					     BCM7429_SUN_SPAN);
		if (!avd->sun_mmio)
			return -ENOMEM;
	}

	avd->clk_mmio = devm_ioremap(dev, BCM7429_CLKGEN_PHYS_BASE,
				     BCM7429_CLKGEN_SPAN);
	if (!avd->clk_mmio)
		return -ENOMEM;

	/* 3. Parse reserved contiguous avd_mem carveout (64 MB @ 0x0c000000) */
	mem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!mem_np)
		return dev_err_probe(dev, -ENODEV, "missing memory-region phandle\n");

	ret = of_address_to_resource(mem_np, 0, &mem_res);
	of_node_put(mem_np);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse memory-region\n");

	avd->mem_pa = mem_res.start;
	avd->mem_size = resource_size(&mem_res);
	if (avd->mem_size < AVD_MIN_MEM_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "avd_mem too small (%llu B < %u B)\n",
				     (unsigned long long)avd->mem_size,
				     AVD_MIN_MEM_SIZE);

#ifdef CONFIG_MIPS
	if (avd->mem_pa + avd->mem_size > 0x20000000ULL)
		return dev_err_probe(dev, -EINVAL,
				     "avd_mem must reside within KSEG0 (<512MB)\n");
	avd->mem_cached = (void *)CKSEG0ADDR(avd->mem_pa);
	avd->mem_uc = (void __iomem *)CKSEG1ADDR(avd->mem_pa);
#else
	avd->mem_cached = devm_memremap(dev, avd->mem_pa, avd->mem_size, MEMREMAP_WB);
	if (IS_ERR(avd->mem_cached))
		return PTR_ERR(avd->mem_cached);
	avd->mem_uc = devm_ioremap(dev, avd->mem_pa, avd->mem_size);
	if (!avd->mem_uc)
		return -ENOMEM;
#endif

	/* 4. Optional SVD0_0_CPU_INTR (hwirq 37) and M2MC GFX_L2 (hwirq 19) IRQs */
	avd->irq = platform_get_irq_optional(pdev, 0);
	if (avd->irq > 0) {
		ret = devm_request_irq(dev, avd->irq, bcm7429_avd_isr,
				       0, BCM7429_AVD_DRV_NAME, avd);
		if (ret) {
			dev_warn(dev, "Failed to request IRQ %d (%d); falling back to polling\n",
				 avd->irq, ret);
			avd->irq = 0;
		}
	}

	if (avd->m2mc_mmio) {
		avd->m2mc_irq = platform_get_irq_optional(pdev, 1);
		if (avd->m2mc_irq > 0) {
			ret = devm_request_irq(dev, avd->m2mc_irq,
					       bcm7429_avd_m2mc_isr,
					       IRQF_SHARED, "bcm7429-m2mc", avd);
			if (ret) {
				dev_warn(dev, "Failed to request M2MC IRQ %d (%d); using polling\n",
					 avd->m2mc_irq, ret);
				avd->m2mc_irq = 0;
			}
		}
		bcm7429_avd_m2mc_init(avd);
	}

	/* 5. Create ordered workqueue & register V4L2 M2M video device */
	avd->wq = alloc_ordered_workqueue(BCM7429_AVD_DRV_NAME, WQ_MEM_RECLAIM);
	if (!avd->wq)
		return -ENOMEM;

	ret = v4l2_device_register(dev, &avd->v4l2_dev);
	if (ret)
		goto err_wq;

	avd->m2m_dev = v4l2_m2m_init(&bcm7429_avd_m2m_ops);
	if (IS_ERR(avd->m2m_dev)) {
		ret = PTR_ERR(avd->m2m_dev);
		goto err_v4l2;
	}

	vfd = video_device_alloc();
	if (!vfd) {
		ret = -ENOMEM;
		goto err_m2m;
	}

	strscpy(vfd->name, BCM7429_AVD_DRV_NAME, sizeof(vfd->name));
	vfd->fops = &bcm7429_avd_fops;
	vfd->ioctl_ops = &bcm7429_avd_ioctl_ops;
	vfd->release = video_device_release;
	vfd->lock = &avd->dev_mutex;
	vfd->v4l2_dev = &avd->v4l2_dev;
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vfd, avd);
	avd->vfd = vfd;

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		video_device_release(vfd);
		goto err_m2m;
	}

	platform_set_drvdata(pdev, avd);
	dev_info(dev,
		 "BCM7429 AVD0/SVD0 V4L2 M2M decoder (H.264/MPEG-1/2/4/VC-1/VP8/H.263) registered as /dev/%s (PA=0x%08llx %llu MB, irq=%d)\n",
		 video_device_node_name(vfd),
		 (unsigned long long)avd->mem_pa,
		 (unsigned long long)(avd->mem_size >> 20),
		 avd->irq);
	return 0;

err_m2m:
	v4l2_m2m_release(avd->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&avd->v4l2_dev);
err_wq:
	destroy_workqueue(avd->wq);
	return ret;
}

static void bcm7429_avd_remove(struct platform_device *pdev)
{
	struct bcm7429_avd_dev *avd = platform_get_drvdata(pdev);

	if (!avd)
		return;

	cancel_delayed_work_sync(&avd->worker);
	video_unregister_device(avd->vfd);
	v4l2_m2m_release(avd->m2m_dev);
	v4l2_device_unregister(&avd->v4l2_dev);
	destroy_workqueue(avd->wq);

	mutex_lock(&avd->hw_lock);
	bcm7429_avd_hw_close_channel(avd);
	mutex_unlock(&avd->hw_lock);
}

static const struct of_device_id bcm7429_avd_of_match[] = {
	{ .compatible = "brcm,bcm7429-avd" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm7429_avd_of_match);

static struct platform_driver bcm7429_avd_driver = {
	.probe  = bcm7429_avd_probe,
	.remove = bcm7429_avd_remove,
	.driver = {
		.name           = BCM7429_AVD_DRV_NAME,
		.of_match_table = bcm7429_avd_of_match,
	},
};
module_platform_driver(bcm7429_avd_driver);

MODULE_DESCRIPTION("Broadcom BCM7429B0 AVD0/SVD0 V4L2 M2M Stateful Multi-Codec Decoder");
MODULE_AUTHOR("bcm7429-linux contributors");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("brcm/BXVD_IMG_ELF_DecOuter.elf");
MODULE_FIRMWARE("brcm/BXVD_IMG_ELF_DecInner.elf");
MODULE_FIRMWARE("brcm/BXVD_IMG_ELF_DecBase.elf");
