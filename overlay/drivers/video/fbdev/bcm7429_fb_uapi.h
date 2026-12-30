/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * UAPI for Broadcom BCM7429 GFD_0 / CMP_0 HDMI framebuffer driver (bcm7429_fb).
 */

#ifndef _BCM7429_FB_UAPI_H
#define _BCM7429_FB_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* Pixel formats supported natively by BCM7429 GFD_0 */
#define BCM7429_PIXFMT_ARGB8888		0 /* [B,G,R,A] LE 0xAARRGGBB, 32 bpp */
#define BCM7429_PIXFMT_XRGB8888		1 /* [B,G,R,X] LE 0xXXRRGGBB, 32 bpp */
#define BCM7429_PIXFMT_YUYV		2 /* [Y0,Cb,Y1,Cr] (ffmpeg yuyv422), 16 bpp */
#define BCM7429_PIXFMT_UYVY		3 /* [Cb,Y0,Cr,Y1] (ffmpeg uyvy422), 16 bpp */

/* FourCC values accepted in fb_var_screeninfo.nonstd */
#define BCM7429_FOURCC_YUYV		0x56595559U /* 'YUYV' */
#define BCM7429_FOURCC_UYVY		0x59565955U /* 'UYVY' */

/* Color matrix hint for YUYV/UYVY (output is HDMI YCbCr 4:4:4 BT.709) */
#define BCM7429_CSC_AUTO		0 /* BT.601->BT.709 for <720p, identity for >=720p */
#define BCM7429_CSC_BT709		1 /* YCbCr identity passthrough */
#define BCM7429_CSC_BT601		2 /* BT.601 limited -> BT.709 limited */

/* cfg.flags bits */
#define BCM7429_FB_FLAG_SCL_SHARP	(1U << 0) /* Use sharp polyphase FIR scaler coeffs */

struct bcm7429_fb_video_cfg {
	__u32 src_w;		/* Source frame width (must be even for YUYV/UYVY) */
	__u32 src_h;		/* Source frame height */
	__u32 src_pitch;	/* Bytes per row (0 = auto) */
	__u32 dst_x;		/* Destination X offset on HDMI canvas */
	__u32 dst_y;		/* Destination Y offset on HDMI canvas */
	__u32 dst_w;		/* Destination width (0 = canvas_w) */
	__u32 dst_h;		/* Destination height (0 = canvas_h) */
	__u32 pixfmt;		/* BCM7429_PIXFMT_* */
	__u32 csc;		/* BCM7429_CSC_* */
	__u32 num_buffers;	/* Requested buffer count (0 = auto up to 3) */
	__u32 flags;		/* BCM7429_FB_FLAG_* */
	__u32 out_canvas_w;	/* Output: active HDMI canvas width */
	__u32 out_canvas_h;	/* Output: active HDMI canvas height */
	__u32 out_pitch;	/* Output: active bytes per row */
	__u32 out_buf_size;	/* Output: bytes per frame buffer (pitch * src_h) */
	__u32 out_num_buffers;	/* Output: granted frame buffer count */
};

struct bcm7429_fb_flip {
	__u32 buf_index;	/* 0 .. out_num_buffers - 1 (used when offset == 0) */
	__u32 offset;		/* Explicit byte offset into VRAM (if non-zero) */
};

/* Zero-copy MFD_0 -> VNET -> CMP_0 V0 striped NV12 video plane configuration */
struct bcm7429_fb_mfd0_cfg {
	__u32 src_w;		/* Display width in pixels (<= canvas_w) */
	__u32 src_h;		/* Display height in pixels (<= canvas_h) */
	__u32 dst_x;		/* Destination X offset on HDMI canvas */
	__u32 dst_y;		/* Destination Y offset on HDMI canvas */
	__u32 luma_pa;		/* Striped NV12 luma physical address (with crop) */
	__u32 chroma_pa;	/* Striped NV12 chroma physical address (with crop) */
	__u32 luma_stripe_h;	/* Luma stripe height in rows (mult of 16) */
	__u32 chroma_stripe_h;	/* Chroma stripe height in chroma rows (mult of 16) */
	__u32 stripe_width_enum;/* 0=64B, 1=128B (BCM7429 default), 2=256B */
	__u32 flags;		/* Reserved (0) */
	__u32 out_canvas_w;	/* Output: active HDMI canvas width */
	__u32 out_canvas_h;	/* Output: active HDMI canvas height */
};

struct bcm7429_fb_mfd0_flip {
	__u32 luma_pa;		/* New striped NV12 luma physical address */
	__u32 chroma_pa;	/* New striped NV12 chroma physical address */
	__u32 luma_stripe_h;	/* 0 = keep current */
	__u32 chroma_stripe_h;	/* 0 = keep current */
};

/* Flush dirty L1+L2 cache lines for a single VRAM rectangle (0x0 = full VRAM) */
struct bcm7429_fb_flush_rect {
	__u32 x;		/* Left X in pixels */
	__u32 y;		/* Top Y in pixels */
	__u32 width;		/* Width in pixels (0 = full VRAM flush) */
	__u32 height;		/* Height in pixels (0 = full VRAM flush) */
};

#define BCM7429_FB_SET_VIDEO_MODE	_IOWR('B', 0x01, struct bcm7429_fb_video_cfg)
#define BCM7429_FB_RESET_CONSOLE_MODE	_IO('B', 0x02)
#define BCM7429_FB_FLIP_BUFFER		_IOW('B', 0x03, struct bcm7429_fb_flip)
#define BCM7429_FB_GET_VIDEO_MODE	_IOR('B', 0x04, struct bcm7429_fb_video_cfg)
#define BCM7429_FB_SET_MFD0_VIDEO	_IOWR('B', 0x05, struct bcm7429_fb_mfd0_cfg)
#define BCM7429_FB_FLIP_MFD0		_IOW('B', 0x06, struct bcm7429_fb_mfd0_flip)
#define BCM7429_FB_FLUSH_RECT		_IOW('B', 0x07, struct bcm7429_fb_flush_rect)

#endif /* _BCM7429_FB_UAPI_H */
