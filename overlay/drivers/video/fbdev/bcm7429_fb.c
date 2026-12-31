// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM7429 BVN (GFD_0 + CMP_0 + RDC) / VEC / HDMI_TX Framebuffer Driver
 * for Broadcom BCM7429B0 STB (CK/CH2 HDMI PHY lane swap).
 *
 * Features:
 *   - High-speed cached VRAM mapping (MIPS32 CCA = 3,
 *     _CACHE_CACHABLE_NONCOHERENT, ~800 MB/s) paired with explicit BMIPS5000
 *     inclusive-L2 (ZSCM, 128 B lines) cache writebacks via dma_cache_wback_inv
 *     on every fbcon draw op, fb_write, fb_sync, pan/flip, and optional
 *     periodic writeback for single-buffered mmap users (e.g. Xorg fbdev).
 *     (Live BMIPS5000 silicon probing confirmed CCAs 0/1/3/7 are all L1+L2
 *     write-back cached and only CCA = 2 is uncached; wmb()/sync alone does
 *     not evict dirty L2 lines to DRAM.)
 *   - Native GFD_0 packed YUYV / UYVY (YCbCr 4:2:2, 16 bpp) and hardware
 *     USCL/VSCL upscaling/downscaling with tear-free ping-pong RDC RUL swap
 *     and zero HDMI resync.
 *   - Always-opaque CMP_0_G0_BLEND_CTRL (0x0002ff54: window=G0, const=0xff,
 *     back=eInvConstantAlpha, front=eConstantAlpha) so XRGB8888 (alpha=0x00)
 *     and YUYV/UYVY render 100% opaque.
 */

#include <linux/bcm7429_m2mc.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/errno.h>
#include <linux/fb.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#ifdef CONFIG_MIPS
#include <asm/addrspace.h>
#include <asm/cacheflush.h>
#include <asm/pgtable-bits.h>
#endif

#include "bcm7429_fb_uapi.h"
#include "bcm7429_modes.h"

#define BCM7429_RBUS_BASE		0x10400000U
#define BCM7429_RBUS_SIZE		0x00300000U
#define BCM7429_RDC_OFF			(0x10602000U - BCM7429_RBUS_BASE)

#define BCM7429_RUL_RSVD_SIZE		0x00010000U /* Top 64 KB of fb_mem */
#define BCM7429_RUL_SLOT_BYTES		0x00001000U /* 4 KB per ping-pong RUL slot */
#define BCM7429_RUL_NOP_OFF		0x00002000U /* Disarm landing zone */

/* CMP_0_G0_BLEND_CTRL: [19:16]=2 (G0), [15:8]=0xff, [7:4]=5 (InvConstA), [3:0]=4 (ConstA) */
#define BCM7429_CMP_BLEND_OPAQUE	0x0002ff54U

/* GFD_0_HW_CONFIGURATION (0x10641004) bits (verified in BVDC_P_GfxFeeder_Create) */
#define BCM7429_GFD_HW_CFG_VSCL		BIT(0)
#define BCM7429_GFD_HW_CFG_LINEBUF_MASK	0x00007ff8U
#define BCM7429_GFD_HW_CFG_LINEBUF_SHFT	3

#define PSEUDO_PALETTE_SIZE		16

/* BMIPS5000 inclusive L2 (ZSCM): 256 KB total, 128-byte cache lines */
#define BCM7429_SCACHE_LINE_SZ		128UL
#define BCM7429_SCACHE_FULL_THRESH	(256UL * 1024UL)

enum bcm7429_map_mode {
	BCM7429_MAP_UC = 0,	/* MIPS CCA = 2 (_CACHE_UNCACHED) */
	BCM7429_MAP_CACHED = 1,	/* MIPS CCA = 3 (_CACHE_CACHABLE_NONCOHERENT) + L2 flush */
};

static char *mode_option = "1080p";
module_param_named(mode, mode_option, charp, 0444);
MODULE_PARM_DESC(mode, "Initial HDMI video mode: '1080p' (default) or '720p'");

static char *map_mode_opt = "cached";
module_param_named(map_mode, map_mode_opt, charp, 0444);
MODULE_PARM_DESC(map_mode, "VRAM mapping mode: 'cached'/'wc' (CCA=3+L2 flush, default) or 'uc' (CCA=2)");

static unsigned int mmap_flush_hz = 60;
module_param(mmap_flush_hz, uint, 0644);
MODULE_PARM_DESC(mmap_flush_hz, "Periodic L2 flush rate (Hz, 0..60) for single-buffered mmap users (default 60)");

struct bcm7429_fb_par {
	struct device *dev;
	void __iomem *mmio;
	u32 __iomem *rul;
	phys_addr_t fb_phys;
	resource_size_t fb_total_size;
	resource_size_t vram_size;
	phys_addr_t rul_phys;

	struct mutex mode_lock;		/* Serializes modeset/ioctl/open/release */
	struct mutex blit_lock;		/* Serializes M2MC userspace batch buffers */
	spinlock_t rul_lock;		/* Guards active_rul_slot & src_start_rul_idx */
	struct bcm7429_m2mc_state *m2mc_pkts;
	struct bcm7429_fb_blit_op *m2mc_ops;
	int active_rul_slot;		/* 0 or 1 */
	int src_start_rul_idx;		/* Index into active slot (dwords) */

	bool is_1080p;
	int map_mode;			/* BCM7429_MAP_CACHED or BCM7429_MAP_UC */
	u32 max_linebuf_w;		/* Read from GFD_0_HW_CONFIGURATION (1280) */
	bool has_vscl;

	bool video_active;
	bool mfd0_active;
	bool mmap_active;		/* Userspace has mmap()'d /dev/fb0 */
	bool explicit_flush;		/* Client manages L2 flushes via FLUSH_RECT */
	bool has_flipped;		/* True after a non-zero offset page flip */
	unsigned long last_flip_jiffies;/* Timestamp of last explicit page flip */
	u64 last_scanout_off;		/* Last scanout offset programmed via pan/flip */
	int fb_openers;			/* Userspace open count (user != 0) */
	struct delayed_work mmap_flush_work;
	struct bcm7429_fb_video_cfg active_cfg;
	struct bcm7429_fb_mfd0_cfg active_mfd0;
	u32 pseudo_palette[PSEUDO_PALETTE_SIZE];
};

static inline u32 bcm_r32(struct bcm7429_fb_par *par, u32 pa)
{
	return __raw_readl(par->mmio + (pa - BCM7429_RBUS_BASE));
}

static inline void bcm_w32(struct bcm7429_fb_par *par, u32 pa, u32 val)
{
	__raw_writel(val, par->mmio + (pa - BCM7429_RBUS_BASE));
}

static inline void bcm_rmw32(struct bcm7429_fb_par *par, u32 pa, u32 mask_and, u32 mask_or)
{
	bcm_w32(par, pa, (bcm_r32(par, pa) & mask_and) | mask_or);
}

#define RUL_EMIT(rul, idx, reg, val) do {			\
	__raw_writel(0x01000000U, &(rul)[(idx)++]);		\
	__raw_writel((reg),       &(rul)[(idx)++]);		\
	__raw_writel((val),       &(rul)[(idx)++]);		\
} while (0)

static inline u32 __iomem *bcm7429_rul_slot_ptr(struct bcm7429_fb_par *par, int slot)
{
	return par->rul + (slot * (BCM7429_RUL_SLOT_BYTES / 4));
}

static inline phys_addr_t bcm7429_rul_slot_pa(struct bcm7429_fb_par *par, int slot)
{
	return par->rul_phys + (slot * BCM7429_RUL_SLOT_BYTES);
}

static inline unsigned long bcm7429_cache_attr(int mode)
{
#ifdef CONFIG_MIPS
	if (mode == BCM7429_MAP_CACHED)
		return _CACHE_CACHABLE_NONCOHERENT; /* CCA = 3 (matches KSEG0) */
	return _CACHE_UNCACHED;                     /* CCA = 2 */
#else
	return 0;
#endif
}

static inline pgprot_t bcm7429_pgprot_for_mode(pgprot_t prot, int mode)
{
#ifdef CONFIG_MIPS
	unsigned long val = pgprot_val(prot) & ~_CACHE_MASK;

	val |= bcm7429_cache_attr(mode);
	return __pgprot(val);
#else
	return (mode == BCM7429_MAP_CACHED) ? pgprot_writecombine(prot) :
					      pgprot_noncached(prot);
#endif
}

/*
 * Write back dirty L1+L2 (BMIPS5000 inclusive ZSCM) cache lines in VRAM so
 * GFD_0 DMA scanout immediately observes CPU writes.
 */
static void bcm7429_fb_flush_range(struct bcm7429_fb_par *par,
				   unsigned long off, unsigned long len)
{
	unsigned long start, end;

	if (par->map_mode == BCM7429_MAP_UC) {
		wmb();
		return;
	}
	if (!len || off >= par->vram_size)
		return;
	if (len > par->vram_size - off)
		len = par->vram_size - off;

#ifdef CONFIG_MIPS
	start = off & ~(BCM7429_SCACHE_LINE_SZ - 1UL);
	end = min_t(unsigned long, ALIGN(off + len, BCM7429_SCACHE_LINE_SZ),
		    par->vram_size);
	if (end > start)
		dma_cache_wback_inv((unsigned long)CKSEG0ADDR(par->fb_phys + start),
				    end - start);
#else
	wmb();
#endif
}

static void bcm7429_fb_flush_rect(struct fb_info *info, u32 dx, u32 dy,
				  u32 width, u32 height)
{
	struct bcm7429_fb_par *par = info->par;
	u32 bpp = info->var.bits_per_pixel >> 3;
	u32 pitch = info->fix.line_length;
	unsigned long row_bytes;
	u32 y;

	if (par->map_mode == BCM7429_MAP_UC) {
		wmb();
		return;
	}
	if (!bpp || !pitch || !width || !height)
		return;

	row_bytes = (unsigned long)width * bpp;

	/* Large update (e.g. full-screen scroll/clear): single L2 blast */
	if ((unsigned long)height * row_bytes >= BCM7429_SCACHE_FULL_THRESH) {
		bcm7429_fb_flush_range(par, 0, par->vram_size);
		return;
	}

	/* Wide horizontal band: flush as one contiguous range */
	if (row_bytes * 2UL >= pitch) {
		unsigned long off = (unsigned long)dy * pitch;
		unsigned long span = (unsigned long)height * pitch;

		bcm7429_fb_flush_range(par, off, span);
		return;
	}

	/* Small rect (glyph, cursor, logo): flush exact touched L2 lines */
	for (y = 0; y < height; y++) {
		unsigned long off = (unsigned long)(dy + y) * pitch +
				    (unsigned long)dx * bpp;

		bcm7429_fb_flush_range(par, off, row_bytes);
	}
}

static void bcm7429_schedule_mmap_flush(struct bcm7429_fb_par *par)
{
	unsigned int hz = READ_ONCE(mmap_flush_hz);
	unsigned long delay;

	if (par->map_mode == BCM7429_MAP_UC || !hz)
		return;
	if (READ_ONCE(par->fb_openers) <= 0 || !READ_ONCE(par->mmap_active))
		return;
	if (READ_ONCE(par->video_active) || READ_ONCE(par->mfd0_active) ||
	    READ_ONCE(par->explicit_flush))
		return;

	delay = max_t(unsigned long, 1UL,
		      HZ / clamp_t(unsigned int, hz, 1U, 60U));
	schedule_delayed_work(&par->mmap_flush_work, delay);
}

static void bcm7429_mmap_flush_work_fn(struct work_struct *work)
{
	struct bcm7429_fb_par *par =
		container_of(to_delayed_work(work), struct bcm7429_fb_par,
			     mmap_flush_work);

	if (par->map_mode == BCM7429_MAP_UC || !READ_ONCE(mmap_flush_hz))
		return;
	if (READ_ONCE(par->fb_openers) <= 0 || !READ_ONCE(par->mmap_active))
		return;
	if (READ_ONCE(par->video_active) || READ_ONCE(par->mfd0_active) ||
	    READ_ONCE(par->explicit_flush))
		return;

	/*
	 * If a double-buffered RGB client is actively page-flipping to
	 * different offsets via FBIOPAN_DISPLAY, back off briefly to avoid
	 * redundant L2 flushes, then re-check so single-buffered drawing
	 * resumes seamlessly if flipping stops.
	 */
	if (READ_ONCE(par->has_flipped)) {
		if (time_before(jiffies, READ_ONCE(par->last_flip_jiffies) + HZ / 2)) {
			schedule_delayed_work(&par->mmap_flush_work,
					      max_t(unsigned long, 1UL, HZ / 4));
			return;
		}
		WRITE_ONCE(par->has_flipped, false);
	}

	bcm7429_fb_flush_range(par, 0, par->vram_size);
	bcm7429_schedule_mmap_flush(par);
}

/*
 * GFD_0 CSC matrices (0x10641100..0x10641138, 15 u16 regs, Q13 coeff / offset*32):
 * RGB->YCbCr BT.709 and YCbCr identity passthrough.
 */
static const u32 bcm7429_csc_rgb_to_ycbcr709[15] = {
	0x000005dbU, 0x000013a6U, 0x000001fcU, 0x00000200U, 0x00000000U,
	0x0000fcc5U, 0x0000f52fU, 0x00000e0cU, 0x00001000U, 0x00000000U,
	0x00000e0cU, 0x0000f33bU, 0x0000feb8U, 0x00001000U, 0x00000000U,
};

static const u32 bcm7429_csc_ycbcr_identity[15] = {
	0x00002000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U,
	0x00000000U, 0x00002000U, 0x00000000U, 0x00000000U, 0x00000000U,
	0x00000000U, 0x00000000U, 0x00002000U, 0x00000000U, 0x00000000U,
};

/* Exact BT.601 limited -> BT.709 limited YCbCr (black/gray/white preserved) */
static const u32 bcm7429_csc_ycbcr_601_to_709[15] = {
	0x00002000U, 0x0000fc4dU, 0x0000f959U, 0x0000052dU, 0x00000000U,
	0x00000000U, 0x00002099U, 0x000003abU, 0x0000fddeU, 0x00000000U,
	0x00000000U, 0x00000267U, 0x000020cfU, 0x0000fe65U, 0x00000000U,
};

/*
 * USCL 4-word polyphase FIR filter coeffs (0x106410f0..0x106410fc, all rows sum to 4096).
 */
static void bcm7429_pick_uscl_coeffs(u32 src_w, u32 dst_w, bool is_yuv422,
				     bool sharp, u32 out[4])
{
	static const u32 c_1to1[4]     = { 0x00000000U, 0x10000000U, 0x00000000U, 0x00000000U };
	static const u32 c_bilinear[4] = { 0x00000000U, 0x10000000U, 0x00000000U, 0x08000000U };
	static const u32 c_up_2x[4]    = { 0x3f6002a0U, 0x0c000000U, 0x3ff03f50U, 0x08c00000U };
	static const u32 c_up_1x[4]    = { 0x00000000U, 0x10000000U, 0x00403e50U, 0x09700000U };
	static const u32 c_dn_mild[4]  = { 0x3fc003d0U, 0x08e00000U, 0x3fc000e0U, 0x07600000U };
	static const u32 c_dn_hi[4]    = { 0x01d003d0U, 0x04c00000U, 0x00e002c0U, 0x04600000U };
	const u32 *sel;

	if (dst_w == src_w)
		sel = is_yuv422 ? c_bilinear : c_1to1;
	else if (!sharp)
		sel = c_bilinear;
	else if (dst_w >= src_w * 2U)
		sel = c_up_2x;
	else if (dst_w > src_w)
		sel = c_up_1x;
	else if (dst_w * 4U >= src_w * 3U)
		sel = c_dn_mild;
	else
		sel = c_dn_hi;

	memcpy(out, sel, 4 * sizeof(u32));
}

/*
 * VSCL 2-word polyphase FIR filter coeffs (0x10641210..0x10641214, all rows sum to 4096).
 */
static void bcm7429_pick_vscl_coeffs(u32 src_h, u32 dst_h, bool sharp, u32 out[2])
{
	static const u32 c_1to1[2]     = { 0x10000000U, 0x00000000U };
	static const u32 c_bilinear[2] = { 0x10000000U, 0x08000000U };
	static const u32 c_up_2x[2]    = { 0x0e6000d0U, 0x08403fc0U };
	static const u32 c_up_1x[2]    = { 0x09200370U, 0x07700090U };
	static const u32 c_dn_mild[2]  = { 0x05800540U, 0x042003e0U };
	static const u32 c_dn_hi[2]    = { 0x05600550U, 0x041003f0U };
	const u32 *sel;

	if (dst_h == src_h)
		sel = c_1to1;
	else if (!sharp)
		sel = c_bilinear;
	else if (dst_h >= src_h * 2U)
		sel = c_up_2x;
	else if (dst_h > src_h)
		sel = c_up_1x;
	else if (dst_h * 4U >= src_h * 3U)
		sel = c_dn_mild;
	else
		sel = c_dn_hi;

	memcpy(out, sel, 2 * sizeof(u32));
}

static bool bcm7429_pixfmt_is_yuv422(u32 pixfmt)
{
	return pixfmt == BCM7429_PIXFMT_YUYV || pixfmt == BCM7429_PIXFMT_UYVY;
}

static u32 bcm7429_pixfmt_bpp(u32 pixfmt)
{
	return bcm7429_pixfmt_is_yuv422(pixfmt) ? 2U : 4U;
}

static int bcm7429_validate_video_cfg(struct bcm7429_fb_par *par,
				      struct bcm7429_fb_video_cfg *cfg)
{
	u32 canvas_w = par->is_1080p ? 1920U : 1280U;
	u32 canvas_h = par->is_1080p ? 1080U : 720U;
	bool is_yuv;
	u32 bpp, min_pitch, pitch, buf_size, max_bufs;

	if (cfg->pixfmt > BCM7429_PIXFMT_UYVY)
		return -EINVAL;
	if (cfg->csc > BCM7429_CSC_BT601)
		return -EINVAL;

	is_yuv = bcm7429_pixfmt_is_yuv422(cfg->pixfmt);
	bpp = bcm7429_pixfmt_bpp(cfg->pixfmt);

	if (cfg->dst_w == 0)
		cfg->dst_w = canvas_w;
	if (cfg->dst_h == 0)
		cfg->dst_h = canvas_h;

	if (cfg->src_w < 16 || cfg->src_h < 16 ||
	    cfg->dst_w < 16 || cfg->dst_h < 16)
		return -EINVAL;
	if (is_yuv && (cfg->src_w & 1U))
		return -EINVAL;

	if (cfg->dst_x >= canvas_w || cfg->dst_y >= canvas_h ||
	    cfg->dst_w > canvas_w - cfg->dst_x ||
	    cfg->dst_h > canvas_h - cfg->dst_y)
		return -EINVAL;

	/* Hardware scaler ratio limits (H: 1/8x..8x, V: 1/12x..8x) */
	if (cfg->dst_w > cfg->src_w * 8U || cfg->src_w > cfg->dst_w * 8U)
		return -EINVAL;
	if (cfg->dst_h > cfg->src_h * 8U || cfg->src_h > cfg->dst_h * 12U)
		return -EINVAL;

	/* Internal HW line buffer limit when VSCL is enabled (1280 px on BCM7429) */
	if (cfg->src_h != cfg->dst_h) {
		if (!par->has_vscl)
			return -EOPNOTSUPP;
		if (cfg->src_w > par->max_linebuf_w)
			return -EINVAL;
	}

	min_pitch = cfg->src_w * bpp;
	if (cfg->src_pitch == 0) {
		pitch = ALIGN(min_pitch, 16);
	} else {
		if (cfg->src_pitch < min_pitch)
			return -EINVAL;
		if (is_yuv && (cfg->src_pitch & 1U))
			return -EINVAL;
		pitch = cfg->src_pitch;
	}

	if (pitch > U32_MAX / cfg->src_h)
		return -EINVAL;
	buf_size = pitch * cfg->src_h;
	max_bufs = (u32)(par->vram_size / buf_size);
	if (max_bufs == 0)
		return -ENOMEM;

	cfg->out_canvas_w = canvas_w;
	cfg->out_canvas_h = canvas_h;
	cfg->out_pitch = pitch;
	cfg->out_buf_size = buf_size;
	if (cfg->num_buffers == 0)
		cfg->out_num_buffers = min_t(u32, 3U, max_bufs);
	else
		cfg->out_num_buffers = clamp_t(u32, cfg->num_buffers, 1U, max_bufs);

	return 0;
}

static void bcm7429_default_console_cfg(struct bcm7429_fb_par *par,
					struct bcm7429_fb_video_cfg *cfg)
{
	u32 w = par->is_1080p ? 1920U : 1280U;
	u32 h = par->is_1080p ? 1080U : 720U;
	u32 pitch = w * 4U;

	memset(cfg, 0, sizeof(*cfg));
	cfg->src_w = w;
	cfg->src_h = h;
	cfg->src_pitch = pitch;
	cfg->dst_w = w;
	cfg->dst_h = h;
	cfg->pixfmt = BCM7429_PIXFMT_XRGB8888;
	cfg->csc = BCM7429_CSC_BT709;
	cfg->out_canvas_w = w;
	cfg->out_canvas_h = h;
	cfg->out_pitch = pitch;
	cfg->out_buf_size = pitch * h;
	cfg->out_num_buffers = min_t(u32, 2U, (u32)(par->vram_size / cfg->out_buf_size));
}

/*
 * Build the complete CMP_0 + GFD_0 repeating 60Hz VSYNC RUL into the inactive
 * ping-pong slot and switch RDC DESC[10..11] atomically to it (zero HDMI resync).
 */
static void bcm7429_commit_plane_rul(struct bcm7429_fb_par *par,
				     const struct bcm7429_fb_video_cfg *cfg,
				     u32 scanout_pa)
{
	void __iomem *rdc = par->mmio + BCM7429_RDC_OFF;
	u32 canvas_w = cfg->out_canvas_w;
	u32 canvas_h = cfg->out_canvas_h;
	u32 canvas_wh = (canvas_w << 16) | canvas_h;
	u32 dst_wh = (cfg->dst_w << 16) | cfg->dst_h;
	u32 dst_xy = (cfg->dst_x << 16) | cfg->dst_y;
	bool is_yuv = bcm7429_pixfmt_is_yuv422(cfg->pixfmt);
	bool hscl_en = (cfg->src_w != cfg->dst_w) || is_yuv;
	bool vscl_en = (cfg->src_h != cfg->dst_h);
	bool sharp = !!(cfg->flags & BCM7429_FB_FLAG_SCL_SHARP);
	u32 h_step, v_step, fmt_def1, fmt_def2, gfd_ctrl, vscl_cfg, vscl_start, vscl_ctrl;
	u32 uscl_c[4], vscl_c[2];
	const u32 *csc;
	u32 __iomem *rul;
	phys_addr_t rul_pa;
	int new_slot, k, i, start_idx;
	unsigned long flags;
	u32 cnt_m1;

	/* Fixed-point Q17 scaler step: (src << 17) / dst */
	h_step = (u32)div_u64((u64)cfg->src_w << 17, cfg->dst_w);
	if (h_step > 0x001fffffU)
		h_step = 0x001fffffU;

	v_step = (u32)div_u64((u64)cfg->src_h << 17, cfg->dst_h);
	if (v_step > 0x001fffffU)
		v_step = 0x001fffffU;

	/* Exact FORMAT_DEF_1 / FORMAT_DEF_2 simulated from BVDC_P_GfxFeeder_BuildRul_isr */
	switch (cfg->pixfmt) {
	case BCM7429_PIXFMT_YUYV: /* BPXL_eCr8_Y18_Cb8_Y08 (0x0a278888): [Y0,Cb,Y1,Cr] */
		fmt_def1 = 0x00048888U;
		fmt_def2 = 0x00100818U;
		break;
	case BCM7429_PIXFMT_UYVY: /* BPXL_eY18_Cr8_Y08_Cb8 (0x0a728888): [Cb,Y0,Cr,Y1] */
		fmt_def1 = 0x00048888U;
		fmt_def2 = 0x08180010U;
		break;
	case BCM7429_PIXFMT_ARGB8888: /* BPXL_eA8_R8_G8_B8 (0x07e48888): [B,G,R,A] */
		fmt_def1 = 0x00008888U;
		fmt_def2 = 0x18100800U;
		break;
	case BCM7429_PIXFMT_XRGB8888:
	default: /* 32-bit W-alpha mode + W_ALPHA=0x00ff00ff: always opaque for any X byte */
		fmt_def1 = 0x00018888U;
		fmt_def2 = 0x18100800U;
		break;
	}

	if (!is_yuv) {
		csc = bcm7429_csc_rgb_to_ycbcr709;
	} else if (cfg->csc == BCM7429_CSC_BT601 ||
		   (cfg->csc == BCM7429_CSC_AUTO && cfg->src_h < 720U)) {
		csc = bcm7429_csc_ycbcr_601_to_709;
	} else {
		csc = bcm7429_csc_ycbcr_identity;
	}

	bcm7429_pick_uscl_coeffs(cfg->src_w, cfg->dst_w, is_yuv, sharp, uscl_c);
	bcm7429_pick_vscl_coeffs(cfg->src_h, cfg->dst_h, sharp, vscl_c);

	/* GFD_0_CTRL (0x3f7060..0x3f70d8): bit4=CSC_EN(1), bit2=HSCL_EN */
	gfd_ctrl = 0x00000010U | (hscl_en ? 0x00000004U : 0U);

	/* GFD_0_VSCL_CFG (0x3f64ac..0x3f64dc): bit[2:1]=VSCL_EN, bit3=(h_step<1.0) */
	vscl_cfg = 0x00000031U;
	if (vscl_en)
		vscl_cfg |= 0x00000006U;
	if (h_step < 0x00020000U)
		vscl_cfg |= 0x00000008U;
	vscl_start = (vscl_en && v_step <= 0x00020000U) ? 0x00000001U : 0x00000000U;
	vscl_ctrl = (hscl_en && h_step <= 0x00030000U) ? 0x00000007U : 0x00000000U;

	new_slot = par->active_rul_slot ^ 1;
	rul = bcm7429_rul_slot_ptr(par, new_slot);
	rul_pa = bcm7429_rul_slot_pa(par, new_slot);

	k = 0;
	/* Ensure MFD_0 / CMP_0 V0 bypass path is disabled when scanning out G0 */
	RUL_EMIT(rul, k, 0x10600030U, 0x00000000U); /* MFD_0_PIC_FEED_CMD = 0 */
	RUL_EMIT(rul, k, 0x10622040U, 0x0000000fU); /* VNET_F_LOOPBACK_0_SRC = disabled */
	RUL_EMIT(rul, k, 0x10622228U, 0x0000000fU); /* VNET_B_CMP_0_V0_SRC = disabled */
	RUL_EMIT(rul, k, 0x106420c4U, 0x00000000U); /* CMP_0_V0_SURFACE_CTRL = disabled */

	RUL_EMIT(rul, k, 0x10643018U, 0x00000008U);
	RUL_EMIT(rul, k, 0x1064200cU, canvas_wh);
	RUL_EMIT(rul, k, 0x10642010U, 0x00108080U); /* YCbCr black background */
	RUL_EMIT(rul, k, 0x10642014U, BCM7429_CMP_BLEND_OPAQUE);
	RUL_EMIT(rul, k, 0x10642018U, 0x000f0000U);
	RUL_EMIT(rul, k, 0x1064201cU, 0x000f0000U);
	RUL_EMIT(rul, k, 0x10642028U, 0x00000000U);
	RUL_EMIT(rul, k, 0x1064205cU, 0x00000000U);
	RUL_EMIT(rul, k, 0x10642080U, dst_wh);
	RUL_EMIT(rul, k, 0x10642084U, dst_xy);
	RUL_EMIT(rul, k, 0x10642088U, dst_wh);
	RUL_EMIT(rul, k, 0x1064208cU, 0x00000000U);
	RUL_EMIT(rul, k, 0x10642090U, 0x00000000U);
	RUL_EMIT(rul, k, 0x10642094U, 0x00000001U);

	RUL_EMIT(rul, k, 0x10641004U, 0x00002807U);
	RUL_EMIT(rul, k, 0x1064100cU, 0x00000000U);
	RUL_EMIT(rul, k, 0x10641014U, fmt_def1);
	RUL_EMIT(rul, k, 0x10641018U, fmt_def2);
	RUL_EMIT(rul, k, 0x1064101cU, h_step << 3);
	RUL_EMIT(rul, k, 0x10641020U, 0x00000000U);
	RUL_EMIT(rul, k, 0x10641024U, 0x00000000U);
	RUL_EMIT(rul, k, 0x10641028U, 0x00000000U);
	RUL_EMIT(rul, k, 0x1064102cU, 0x00ff00ffU); /* GFD_0_W_ALPHA: W1=0xff, W0=0xff */
	RUL_EMIT(rul, k, 0x10641030U, 0x00000000U);
	RUL_EMIT(rul, k, 0x10641034U, 0x00000000U);
	RUL_EMIT(rul, k, 0x10641038U, 0x00000000U);
	RUL_EMIT(rul, k, 0x1064103cU, 0x0000ff00U);
	RUL_EMIT(rul, k, 0x10641040U, 0x00000000U);
	RUL_EMIT(rul, k, 0x10641044U, cfg->src_w);

	start_idx = k + 2;
	RUL_EMIT(rul, k, 0x10641048U, scanout_pa);

	RUL_EMIT(rul, k, 0x1064104cU, 0x00000000U);
	RUL_EMIT(rul, k, 0x10641050U, cfg->out_pitch);
	RUL_EMIT(rul, k, 0x10641054U, 0x00000000U);
	RUL_EMIT(rul, k, 0x10641058U, 0x00000000U);
	RUL_EMIT(rul, k, 0x1064105cU, dst_wh);

	RUL_EMIT(rul, k, 0x106410f0U, uscl_c[0]);
	RUL_EMIT(rul, k, 0x106410f4U, uscl_c[1]);
	RUL_EMIT(rul, k, 0x106410f8U, uscl_c[2]);
	RUL_EMIT(rul, k, 0x106410fcU, uscl_c[3]);

	for (i = 0; i < 15; i++)
		RUL_EMIT(rul, k, 0x10641100U + i * 4U, csc[i]);

	RUL_EMIT(rul, k, 0x10641200U, vscl_cfg);
	RUL_EMIT(rul, k, 0x10641204U, vscl_en ? cfg->src_h : cfg->dst_h);
	RUL_EMIT(rul, k, 0x10641208U, 0x00000000U);
	RUL_EMIT(rul, k, 0x1064120cU, v_step << 3);
	RUL_EMIT(rul, k, 0x10641210U, vscl_c[0]);
	RUL_EMIT(rul, k, 0x10641214U, vscl_c[1]);
	RUL_EMIT(rul, k, 0x10641218U, vscl_start);
	RUL_EMIT(rul, k, 0x1064121cU, vscl_ctrl);

	RUL_EMIT(rul, k, 0x10641010U, gfd_ctrl);
	RUL_EMIT(rul, k, 0x10641008U, 0x00000001U);
	RUL_EMIT(rul, k, 0x10642008U, 0x00000001U);
	while (k & 7)
		__raw_writel(0x00000000U, &rul[k++]);
	wmb();

	cnt_m1 = (u32)(k - 1);
	spin_lock_irqsave(&par->rul_lock, flags);
	__raw_writel((u32)rul_pa,          rdc + 0x2a0);
	__raw_writel(0x8e080000U | cnt_m1, rdc + 0x2a4);
	__raw_writel(0x00000001U,          rdc + 0x2a8);

	__raw_writel((u32)rul_pa,          rdc + 0x2b0);
	__raw_writel(0x8e090000U | cnt_m1, rdc + 0x2b4);
	__raw_writel(0x00000001U,          rdc + 0x2b8);
	wmb();

	par->active_rul_slot = new_slot;
	par->src_start_rul_idx = start_idx;
	par->active_cfg = *cfg;
	spin_unlock_irqrestore(&par->rul_lock, flags);
}

static int bcm7429_validate_mfd0_cfg(struct bcm7429_fb_par *par,
				     struct bcm7429_fb_mfd0_cfg *cfg)
{
	u32 canvas_w = par->is_1080p ? 1920U : 1280U;
	u32 canvas_h = par->is_1080p ? 1080U : 720U;

	if (cfg->src_w < 16 || cfg->src_h < 16)
		return -EINVAL;
	if (cfg->dst_x >= canvas_w || cfg->dst_y >= canvas_h ||
	    cfg->src_w > canvas_w - cfg->dst_x ||
	    cfg->src_h > canvas_h - cfg->dst_y)
		return -EINVAL;
	if (!cfg->luma_pa || !cfg->chroma_pa)
		return -EINVAL;
	if (cfg->luma_stripe_h < 16 || (cfg->luma_stripe_h & 15U) ||
	    cfg->chroma_stripe_h < 16 || (cfg->chroma_stripe_h & 15U))
		return -EINVAL;
	if (cfg->stripe_width_enum > 2U)
		return -EINVAL;

	cfg->out_canvas_w = canvas_w;
	cfg->out_canvas_h = canvas_h;
	return 0;
}

/*
 * Build an atomic ping-pong VSYNC RUL routing AVD0 striped NV12 directly
 * through MFD_0 -> VNET_F_LOOPBACK_0 -> VNET_B_CMP_0_V0 -> CMP_0 V0.
 */
static void bcm7429_commit_mfd0_rul(struct bcm7429_fb_par *par,
				    const struct bcm7429_fb_mfd0_cfg *cfg)
{
	void __iomem *rdc = par->mmio + BCM7429_RDC_OFF;
	u32 canvas_w = cfg->out_canvas_w;
	u32 canvas_h = cfg->out_canvas_h;
	u32 canvas_wh = (canvas_w << 16) | canvas_h;
	u32 v0_wh = ((cfg->src_w & 0x7ffU) << 16) | (cfg->src_h & 0xfffU);
	u32 v0_xy = ((cfg->dst_x & 0x7ffU) << 16) | (cfg->dst_y & 0xfffU);
	u32 stripe_w = 64U << cfg->stripe_width_enum;
	u32 feeder_cntl = ((cfg->stripe_width_enum & 7U) << 11) |
			  ((cfg->src_w * cfg->src_h >= 1280U * 720U) ? 0x80U : 0U);
	u32 __iomem *rul;
	phys_addr_t rul_pa;
	int new_slot, k;
	unsigned long flags;
	u32 cnt_m1;

	new_slot = par->active_rul_slot ^ 1;
	rul = bcm7429_rul_slot_ptr(par, new_slot);
	rul_pa = bcm7429_rul_slot_pa(par, new_slot);

	k = 0;
	/* Route MFD_0 -> VNET_F_LOOPBACK_0 -> VNET_B_CMP_0_V0 */
	RUL_EMIT(rul, k, 0x10622040U, 0x00000000U); /* VNET_F_LOOPBACK_0_SRC = MFD_0 */
	RUL_EMIT(rul, k, 0x10622228U, 0x00000005U); /* VNET_B_CMP_0_V0_SRC = LOOPBACK_0 */

	/* MFD_0 progressive 8-bit 4:2:0 Broadcom striped NV12 feeder */
	RUL_EMIT(rul, k, 0x10600004U, feeder_cntl);
	RUL_EMIT(rul, k, 0x10600008U, 0x00108080U); /* FIXED_COLOUR (YCbCr black) */
	RUL_EMIT(rul, k, 0x1060000cU, 0x00000002U); /* LAC_CNTL: 4:2:0 progressive */
	RUL_EMIT(rul, k, 0x10600010U, (stripe_w << 16) | stripe_w);
	RUL_EMIT(rul, k, 0x10600014U, cfg->src_w & 0x1fffU);
	RUL_EMIT(rul, k, 0x10600018U, cfg->src_h & 0x1fffU);
	RUL_EMIT(rul, k, 0x1060001cU, cfg->luma_pa);
	RUL_EMIT(rul, k, 0x10600024U, 0x00000000U); /* DATA_MODE: 8-bit */
	RUL_EMIT(rul, k, 0x1060002cU, 0x00000093U); /* BYTE_ORDER: AVD0 striped */
	RUL_EMIT(rul, k, 0x10600034U, cfg->chroma_pa);
	RUL_EMIT(rul, k, 0x10600038U, 0x00000000U); /* CHROMA_SAMPLING_CNTL: 4:2:0 */
	RUL_EMIT(rul, k, 0x1060003cU, (cfg->luma_stripe_h >> 4) & 0x3ffU);
	RUL_EMIT(rul, k, 0x10600040U, (cfg->chroma_stripe_h >> 4) & 0x3ffU);
	RUL_EMIT(rul, k, 0x10600054U, 0x00000108U); /* BIT_DEPTH: 8-bit */
	RUL_EMIT(rul, k, 0x10600084U, 0x00000000U); /* PIC_OFFSET */
	RUL_EMIT(rul, k, 0x10600098U, 0x00000000U); /* CHROMA_REPOS_DERING_EN */
	RUL_EMIT(rul, k, 0x10600030U, 0x00000001U); /* PIC_FEED_CMD: START_FEED */

	/* CMP_0: display V0 opaque on BLEND_0, hide G0 cleanly */
	RUL_EMIT(rul, k, 0x10643018U, 0x00000008U);
	RUL_EMIT(rul, k, 0x1064200cU, canvas_wh);
	RUL_EMIT(rul, k, 0x10642010U, 0x00108080U);
	RUL_EMIT(rul, k, 0x10642014U, 0x0000ff54U); /* BLEND_0 = V0 opaque */
	RUL_EMIT(rul, k, 0x10642018U, 0x000f0000U); /* BLEND_1 = bypass */
	RUL_EMIT(rul, k, 0x1064201cU, 0x000f0000U); /* BLEND_2 = bypass */
	RUL_EMIT(rul, k, 0x10642028U, 0x00000000U);
	RUL_EMIT(rul, k, 0x1064205cU, 0x00000000U);
	RUL_EMIT(rul, k, 0x10642094U, 0x00000000U); /* G0 disabled */
	RUL_EMIT(rul, k, 0x106420b0U, v0_wh);       /* V0_SURFACE_SIZE */
	RUL_EMIT(rul, k, 0x106420b4U, 0x00000000U); /* V0_SURFACE_OFFSET */
	RUL_EMIT(rul, k, 0x106420b8U, v0_wh);       /* V0_DISPLAY_SIZE */
	RUL_EMIT(rul, k, 0x106420bcU, v0_xy);       /* V0_CANVAS_OFFSET */
	RUL_EMIT(rul, k, 0x106420c0U, 0x00000000U); /* V0_SURFACE_OFFSET_R */
	RUL_EMIT(rul, k, 0x106420c4U, 0x0000ff47U); /* V0_SURFACE_CTRL: enabled opaque */
	RUL_EMIT(rul, k, 0x10642008U, 0x00000001U); /* CMP_0_CANVAS_CTRL: latch */
	while (k & 7)
		__raw_writel(0x00000000U, &rul[k++]);
	wmb();

	cnt_m1 = (u32)(k - 1);
	spin_lock_irqsave(&par->rul_lock, flags);
	__raw_writel((u32)rul_pa,          rdc + 0x2a0);
	__raw_writel(0x8e080000U | cnt_m1, rdc + 0x2a4);
	__raw_writel(0x00000001U,          rdc + 0x2a8);

	__raw_writel((u32)rul_pa,          rdc + 0x2b0);
	__raw_writel(0x8e090000U | cnt_m1, rdc + 0x2b4);
	__raw_writel(0x00000001U,          rdc + 0x2b8);
	wmb();

	par->active_rul_slot = new_slot;
	par->active_mfd0 = *cfg;
	spin_unlock_irqrestore(&par->rul_lock, flags);
}

static void bcm7429_apply_cpu_tbl(struct bcm7429_fb_par *par,
				  const void *tbl_ptr, size_t count,
				  bool pre_hdmi_only, bool hdmi_and_after)
{
	const struct { u32 reg, val; } *tbl = tbl_ptr;
	bool seen_hdmi = false;
	size_t i;

	for (i = 0; i < count; i++) {
		u32 r = tbl[i].reg;
		u32 v = tbl[i].val;

		if (r >= 0x106a0000U && r < 0x106b0000U)
			seen_hdmi = true;
		if (pre_hdmi_only && seen_hdmi)
			break;
		if (hdmi_and_after && !seen_hdmi)
			continue;
		if (hdmi_and_after && r == 0x106a0834U)
			continue;

		bcm_w32(par, r, v);
		if (r == 0x106a0a84U || r == 0x10423110U)
			udelay(200);
	}
}

static void bcm7429_apply_vec_and_rm(struct bcm7429_fb_par *par,
				     const void *tbl_ptr, size_t count)
{
	const struct { u32 reg, val; } *tbl = tbl_ptr;
	size_t i;

	for (i = 0; i < count; i++) {
		u32 r = tbl[i].reg;
		u32 v = tbl[i].val;

		bcm_w32(par, r, v);
		if (r == 0x106a0ab0U && v == 0x00000001U) {
			bcm_rmw32(par, 0x106a0a98U, 0xfcffffffU, 0x02000000U);
			bcm_rmw32(par, 0x106a0a90U, 0xc00fffffU, 0x2a300000U);
			bcm_rmw32(par, 0x106a0a9cU, 0xfffffff3U, 0x0000000cU);
			udelay(200);
			bcm_rmw32(par, 0x106a0a9cU, 0xfffffff3U, 0x00000000U);
			udelay(200);
		}
		if (r == 0x10683680U)
			bcm_rmw32(par, 0x106a0b00U, 0xffffc000U, 0x00000900U);
	}
	bcm_w32(par, 0x106a0ab0U, 0x00000000U);
}

static void bcm7429_hw_modeset(struct bcm7429_fb_par *par, bool is_1080p,
			       const struct bcm7429_fb_video_cfg *cfg, u32 scanout_pa)
{
	void __iomem *rdc = par->mmio + BCM7429_RDC_OFF;
	u32 hw_cfg;
	int d;

	/* Zero NOP landing zone at RUL + 0x2000 and disarm all 32 RDC slots */
	for (d = 0; d < 16; d++)
		__raw_writel(0, &par->rul[BCM7429_RUL_NOP_OFF / 4 + d]);
	wmb();

	for (d = 0; d < 32; d++) {
		u32 off = 0x200 + d * 0x10;

		if (__raw_readl(rdc + off + 4) & 0x80000000U) {
			__raw_writel((u32)(par->rul_phys + BCM7429_RUL_NOP_OFF), rdc + off + 0);
			__raw_writel(0x80fb0000U, rdc + off + 4);
			__raw_writel(0x00000001U, rdc + off + 8);
			udelay(200);
		}
		__raw_writel(0x687f0000U, rdc + off + 4);
		__raw_writel(0x00000000U, rdc + off + 0);
	}
	mdelay(20);

	/* Ungate CLKGEN BVN, VEC, and HDMI_TX / DVP_HT clocks */
	bcm7429_apply_cpu_tbl(par, bcm7429_display_clks,
			      ARRAY_SIZE(bcm7429_display_clks), false, false);
	bcm_rmw32(par, 0x104202bcU, ~0x1fU, 0x1fU);
	bcm_rmw32(par, 0x1042030cU, ~0x1fU, 0x00U);
	bcm_rmw32(par, 0x1042031cU, ~0x03U, 0x03U);
	bcm_rmw32(par, 0x10420340U, ~0x08U, 0x08U);
	/* Do not gate 0x10420348 (CLKGEN_GFX_V3D); owned by drm/vc4 */
	bcm_rmw32(par, 0x10420424U, ~0x01U, 0x00U);

	/* Pulse HDMI_TX core soft reset prior to RM/PLL configuration */
	bcm_w32(par, 0x106a0834U, 0x40000000U);
	udelay(200);
	bcm_w32(par, 0x106a0834U, 0x00000000U);
	udelay(200);

	if (is_1080p) {
		bcm7429_apply_cpu_tbl(par, bcm7429_cpu_init_1080p,
				      ARRAY_SIZE(bcm7429_cpu_init_1080p), true, false);
		bcm7429_apply_cpu_tbl(par, bcm7429_vnet_1080p,
				      ARRAY_SIZE(bcm7429_vnet_1080p), false, false);
		bcm7429_apply_vec_and_rm(par, bcm7429_vec_rul_1080p,
					 ARRAY_SIZE(bcm7429_vec_rul_1080p));
		bcm7429_apply_cpu_tbl(par, bcm7429_cpu_init_1080p,
				      ARRAY_SIZE(bcm7429_cpu_init_1080p), false, true);
	} else {
		bcm7429_apply_cpu_tbl(par, bcm7429_cpu_init_720p,
				      ARRAY_SIZE(bcm7429_cpu_init_720p), true, false);
		bcm7429_apply_cpu_tbl(par, bcm7429_vnet_720p,
				      ARRAY_SIZE(bcm7429_vnet_720p), false, false);
		bcm7429_apply_vec_and_rm(par, bcm7429_vec_rul_720p,
					 ARRAY_SIZE(bcm7429_vec_rul_720p));
		bcm7429_apply_cpu_tbl(par, bcm7429_cpu_init_720p,
				      ARRAY_SIZE(bcm7429_cpu_init_720p), false, true);

		/* PCB CK/CH2 lane swap + 60mA TMDS drive + CEA-861 720p60 scheduler */
		bcm_w32(par, 0x106a0890U, 0x76235410U);
		bcm_w32(par, 0x106a0a84U, 0x0000000bU);
		udelay(200);
		bcm_w32(par, 0x106a0a80U, 0x00000030U);
		bcm_w32(par, 0x106a0a84U, 0x00000000U);
		udelay(500);
		bcm_w32(par, 0x106a0a88U, 0xc3c0f03cU);
		bcm_w32(par, 0x106a0a8cU, 0x0009183cU);
		bcm_rmw32(par, 0x106a0a90U, 0xc00fffffU, 0x2a300000U);
		bcm_w32(par, 0x106a095cU, 0x00000003U);
		bcm_w32(par, 0x106a08d8U, 0x006ec500U);
		bcm_w32(par, 0x106a08dcU, 0x00dc0028U);
		bcm_w32(par, 0x106a08e0U, 0x050502d0U);
		bcm_w32(par, 0x106a08e4U, 0x00000014U);
		bcm_w32(par, 0x106a08e8U, 0x050502d0U);
		bcm_w32(par, 0x106a08ecU, 0x00000014U);
		bcm_w32(par, 0x106a08f4U, 0x00000000U);
		bcm_w32(par, 0x106a08d0U, 0x00000083U);
		bcm_w32(par, 0x106a0874U, 0x00000000U);
		bcm_w32(par, 0x106a08b0U, 0x00010010U);
		bcm_w32(par, 0x106a0894U, 0x000000ffU);
		bcm_w32(par, 0x106a08acU, 0x21000403U);
		bcm_w32(par, 0x106a08d4U, 0x000cb009U);
		bcm_w32(par, 0x106a0960U, 0x00000010U);
		bcm_w32(par, 0x106a095cU, 0x80000003U);
		bcm_w32(par, 0x106a0c24U, 0x000d0282U);
		bcm_w32(par, 0x106a0c28U, 0x00a85172U);
		bcm_w32(par, 0x106a0c2cU, 0x00000004U);
		/* CEA-861 Audio InfoFrame (2-ch L-PCM) for 720p HDMI audio */
		bcm_w32(par, 0x106a0c48U, 0x000a0184U);
		bcm_w32(par, 0x106a0c4cU, 0x00000170U);
		for (d = 0; d < 7; d++)
			bcm_w32(par, 0x106a0c50U + d * 4, 0x00000000U);
		bcm_w32(par, 0x106a08b0U, 0x0001001eU);
		bcm_w32(par, 0x106a0868U, 0x00002002U);
		bcm_w32(par, 0x106a0868U, 0x00002042U);
		bcm_w32(par, 0x106a0868U, 0x00006002U);
		bcm_w32(par, 0x106a0868U, 0x00006042U);
	}

	hw_cfg = bcm_r32(par, 0x10641004U);
	par->has_vscl = !!(hw_cfg & BCM7429_GFD_HW_CFG_VSCL);
	par->max_linebuf_w = (hw_cfg & BCM7429_GFD_HW_CFG_LINEBUF_MASK) >>
			     BCM7429_GFD_HW_CFG_LINEBUF_SHFT;
	if (!par->max_linebuf_w)
		par->max_linebuf_w = 1280U;

	__raw_writel(0x00000000U, rdc + 0x908);
	mdelay(10);

	par->is_1080p = is_1080p;
	bcm7429_commit_plane_rul(par, cfg, scanout_pa);
}

static void bcm7429_fill_var_rgb(struct fb_var_screeninfo *var, bool is_1080p,
				 resource_size_t vram_size)
{
	u32 w = is_1080p ? 1920U : 1280U;
	u32 h = is_1080p ? 1080U : 720U;
	u32 pitch = w * 4U;

	var->xres = w;
	var->yres = h;
	var->xres_virtual = w;
	var->yres_virtual = min_t(u32, h * 2U, (u32)(vram_size / pitch));
	var->xoffset = 0;
	var->yoffset = 0;
	var->bits_per_pixel = 32;
	var->nonstd = 0;

	var->red.offset = 16;
	var->red.length = 8;
	var->green.offset = 8;
	var->green.length = 8;
	var->blue.offset = 0;
	var->blue.length = 8;
	var->transp.offset = 24;
	var->transp.length = 8;

	var->activate = FB_ACTIVATE_NOW;
	var->vmode = FB_VMODE_NONINTERLACED;
	var->pixclock = is_1080p ? 6734 : 13468;
	var->left_margin = is_1080p ? 148 : 220;
	var->right_margin = is_1080p ? 88 : 110;
	var->upper_margin = is_1080p ? 36 : 20;
	var->lower_margin = is_1080p ? 4 : 5;
	var->hsync_len = is_1080p ? 44 : 40;
	var->vsync_len = 5;
}

static void bcm7429_restore_console_locked(struct fb_info *info)
{
	struct bcm7429_fb_par *par = info->par;
	struct bcm7429_fb_video_cfg cfg;
	u64 off;
	u32 scanout_pa;

	bcm7429_default_console_cfg(par, &cfg);
	if (info->var.nonstd != 0 || info->fix.line_length != cfg.out_pitch) {
		bcm7429_fill_var_rgb(&info->var, par->is_1080p, par->vram_size);
		info->fix.line_length = cfg.out_pitch;
	}
	off = (u64)info->var.yoffset * cfg.out_pitch +
	      (u64)info->var.xoffset * 4U;
	if (off + cfg.out_buf_size > par->vram_size)
		off = 0;
	scanout_pa = (u32)par->fb_phys + (u32)off;
	bcm7429_commit_plane_rul(par, &cfg, scanout_pa);
	par->last_scanout_off = off;
	par->video_active = false;
	par->mfd0_active = false;
	bcm7429_schedule_mmap_flush(par);
}

static inline void bcm7429_update_src_start_locked(struct bcm7429_fb_par *par,
						   u32 scanout_pa)
{
	u32 __iomem *rul = bcm7429_rul_slot_ptr(par, par->active_rul_slot);

	__raw_writel(scanout_pa, &rul[par->src_start_rul_idx]);
	wmb();
}

static int bcm7429_fb_open(struct fb_info *info, int user)
{
	struct bcm7429_fb_par *par = info->par;

	if (user) {
		mutex_lock(&par->mode_lock);
		par->fb_openers++;
		mutex_unlock(&par->mode_lock);
	}
	return 0;
}

static int bcm7429_fb_release(struct fb_info *info, int user)
{
	struct bcm7429_fb_par *par = info->par;

	if (user) {
		mutex_lock(&par->mode_lock);
		if (par->fb_openers > 0)
			par->fb_openers--;
		if (par->fb_openers == 0) {
			WRITE_ONCE(par->mmap_active, false);
			WRITE_ONCE(par->explicit_flush, false);
			WRITE_ONCE(par->has_flipped, false);
			par->last_scanout_off = 0;
			cancel_delayed_work_sync(&par->mmap_flush_work);
			bcm7429_fb_flush_range(par, 0, par->vram_size);
			if (par->video_active || par->mfd0_active)
				bcm7429_restore_console_locked(info);
		}
		mutex_unlock(&par->mode_lock);
	}
	return 0;
}

static int bcm7429_fb_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	struct bcm7429_fb_par *par = info->par;
	unsigned long start = par->fb_phys;
	unsigned long len = par->vram_size;
	unsigned long pages = PAGE_ALIGN(len) >> PAGE_SHIFT;
	int ret;

	if (vma->vm_pgoff >= pages)
		return -EINVAL;

	/*
	 * Map VRAM with CCA=3 (_CACHE_CACHABLE_NONCOHERENT, matching KSEG0)
	 * in cached mode or CCA=2 (_CACHE_UNCACHED) when map_mode=uc.
	 */
	vma->vm_page_prot = vm_get_page_prot(vma->vm_flags);
	vma->vm_page_prot = bcm7429_pgprot_for_mode(vma->vm_page_prot, par->map_mode);

	ret = vm_iomap_memory(vma, start, len);
	if (!ret && par->map_mode == BCM7429_MAP_CACHED) {
		WRITE_ONCE(par->mmap_active, true);
		bcm7429_schedule_mmap_flush(par);
	}
	return ret;
}

static int bcm7429_fb_setcolreg(unsigned int regno, unsigned int red,
				unsigned int green, unsigned int blue,
				unsigned int transp, struct fb_info *info)
{
	u32 *pal = info->pseudo_palette;

	if (regno >= PSEUDO_PALETTE_SIZE)
		return -EINVAL;

	pal[regno] = 0xff000000U |
		     ((red   >> 8) << 16) |
		     ((green >> 8) << 8)  |
		     ((blue  >> 8) << 0);
	return 0;
}

static int bcm7429_fb_check_var(struct fb_var_screeninfo *var,
				struct fb_info *info)
{
	struct bcm7429_fb_par *par = info->par;

	if (var->nonstd == BCM7429_FOURCC_YUYV ||
	    var->nonstd == BCM7429_FOURCC_UYVY) {
		struct bcm7429_fb_video_cfg cfg;
		u32 yoff = var->yoffset;
		u32 xoff = var->xoffset;
		int ret;

		memset(&cfg, 0, sizeof(cfg));
		cfg.src_w = var->xres;
		cfg.src_h = var->yres;
		cfg.pixfmt = (var->nonstd == BCM7429_FOURCC_YUYV) ?
			     BCM7429_PIXFMT_YUYV : BCM7429_PIXFMT_UYVY;
		cfg.csc = BCM7429_CSC_AUTO;
		cfg.num_buffers = 3;

		ret = bcm7429_validate_video_cfg(par, &cfg);
		if (ret)
			return ret;

		var->bits_per_pixel = 16;
		var->xres_virtual = cfg.out_pitch / 2U;
		var->yres_virtual = min_t(u32, cfg.src_h * cfg.out_num_buffers,
					  (u32)(par->vram_size / cfg.out_pitch));
		var->xoffset = (xoff + var->xres <= var->xres_virtual) ? (xoff & ~1U) : 0;
		var->yoffset = (yoff + var->yres <= var->yres_virtual) ? yoff : 0;
		var->red.offset = 0;
		var->red.length = 0;
		var->green.offset = 0;
		var->green.length = 0;
		var->blue.offset = 0;
		var->blue.length = 0;
		var->transp.offset = 0;
		var->transp.length = 0;
		return 0;
	}

	{
		bool want_1080p = (var->xres > 1280 || var->yres > 720);
		u32 yoff = var->yoffset;
		u32 xoff = var->xoffset;

		bcm7429_fill_var_rgb(var, want_1080p, par->vram_size);
		if (yoff + var->yres <= var->yres_virtual)
			var->yoffset = yoff;
		if (xoff + var->xres <= var->xres_virtual)
			var->xoffset = xoff;
	}
	return 0;
}

static int bcm7429_fb_set_par(struct fb_info *info)
{
	struct bcm7429_fb_par *par = info->par;
	struct bcm7429_fb_video_cfg cfg;
	u32 scanout_pa;
	int ret = 0;

	mutex_lock(&par->mode_lock);

	if (info->var.nonstd == BCM7429_FOURCC_YUYV ||
	    info->var.nonstd == BCM7429_FOURCC_UYVY) {
		memset(&cfg, 0, sizeof(cfg));
		cfg.src_w = info->var.xres;
		cfg.src_h = info->var.yres;
		cfg.pixfmt = (info->var.nonstd == BCM7429_FOURCC_YUYV) ?
			     BCM7429_PIXFMT_YUYV : BCM7429_PIXFMT_UYVY;
		cfg.csc = BCM7429_CSC_AUTO;
		cfg.num_buffers = 3;

		ret = bcm7429_validate_video_cfg(par, &cfg);
		if (ret)
			goto out;

		info->fix.line_length = cfg.out_pitch;
		scanout_pa = (u32)par->fb_phys +
			     info->var.yoffset * cfg.out_pitch +
			     info->var.xoffset * 2U;
		bcm7429_commit_plane_rul(par, &cfg, scanout_pa);
		par->video_active = true;
		par->mfd0_active = false;
		goto out;
	}

	{
		bool want_1080p = (info->var.xres >= 1920);
		u32 pitch = info->var.xres * 4U;

		info->fix.line_length = pitch;
		scanout_pa = (u32)par->fb_phys +
			     info->var.yoffset * pitch +
			     info->var.xoffset * 4U;

		memset(&cfg, 0, sizeof(cfg));
		cfg.src_w = info->var.xres;
		cfg.src_h = info->var.yres;
		cfg.src_pitch = pitch;
		cfg.dst_w = info->var.xres;
		cfg.dst_h = info->var.yres;
		cfg.pixfmt = BCM7429_PIXFMT_XRGB8888;
		cfg.csc = BCM7429_CSC_BT709;
		cfg.out_canvas_w = info->var.xres;
		cfg.out_canvas_h = info->var.yres;
		cfg.out_pitch = pitch;
		cfg.out_buf_size = pitch * info->var.yres;
		cfg.out_num_buffers = min_t(u32, 2U, (u32)(par->vram_size / cfg.out_buf_size));

		if (want_1080p != par->is_1080p)
			bcm7429_hw_modeset(par, want_1080p, &cfg, scanout_pa);
		else
			bcm7429_commit_plane_rul(par, &cfg, scanout_pa);
		par->last_scanout_off = (u64)info->var.yoffset * pitch +
					(u64)info->var.xoffset * 4U;
		par->video_active = false;
		par->mfd0_active = false;
		bcm7429_schedule_mmap_flush(par);
	}

out:
	mutex_unlock(&par->mode_lock);
	return ret;
}

static int bcm7429_fb_pan_display(struct fb_var_screeninfo *var,
				  struct fb_info *info)
{
	struct bcm7429_fb_par *par = info->par;
	unsigned long flags;
	u64 offset, flush_len;
	u32 pitch, bpp;
	int ret = 0;

	spin_lock_irqsave(&par->rul_lock, flags);
	if (par->video_active) {
		pitch = par->active_cfg.out_pitch;
		bpp = bcm7429_pixfmt_bpp(par->active_cfg.pixfmt);
		offset = (u64)var->yoffset * pitch + (u64)var->xoffset * bpp;
		flush_len = par->active_cfg.out_buf_size;
		if (offset >= par->vram_size ||
		    flush_len > par->vram_size - offset) {
			ret = -EINVAL;
			goto out_unlock;
		}
	} else {
		pitch = info->fix.line_length;
		if (var->yoffset + info->var.yres > info->var.yres_virtual ||
		    var->xoffset + info->var.xres > info->var.xres_virtual) {
			ret = -EINVAL;
			goto out_unlock;
		}
		offset = (u64)var->yoffset * pitch + (u64)var->xoffset * 4U;
		flush_len = (u64)info->var.yres * pitch;
		if (offset >= par->vram_size) {
			ret = -EINVAL;
			goto out_unlock;
		}
	}

	if (READ_ONCE(par->mmap_active) || par->video_active) {
		/*
		 * Only mark active page-flipping when the scanout offset
		 * actually changes; single-buffered users like Xorg fbdev
		 * call FBIOPAN_DISPLAY(0, 0) once during init/VT-enter and
		 * still rely on periodic L2 flushing afterwards.
		 */
		if (offset != par->last_scanout_off) {
			WRITE_ONCE(par->last_flip_jiffies, jiffies);
			WRITE_ONCE(par->has_flipped, true);
		}
		bcm7429_fb_flush_range(par, (unsigned long)offset,
				       (unsigned long)flush_len);
	}
	par->last_scanout_off = offset;
	bcm7429_update_src_start_locked(par, (u32)par->fb_phys + (u32)offset);

out_unlock:
	spin_unlock_irqrestore(&par->rul_lock, flags);
	return ret;
}

static int bcm7429_m2mc_fmt_regs(u32 fmt, bool is_src, bool preserve_raw_alpha,
				 u32 *def1, u32 *def2, u32 *def3, u32 *bpp)
{
	u32 src_hi = is_src ? 0x00210000U : 0U;

	switch (fmt) {
	case BCM7429_PIXFMT_ARGB8888:
		*bpp = 4U;
		*def1 = 0x00008888U;
		*def2 = 0x18100800U;
		*def3 = src_hi;
		return 0;
	case BCM7429_PIXFMT_XRGB8888:
		*bpp = 4U;
		*def1 = 0x00008888U;
		*def2 = 0x18100800U;
		*def3 = src_hi | (preserve_raw_alpha ? 0U : 0x00001000U);
		return 0;
	case BCM7429_PIXFMT_RGB565:
		*bpp = 2U;
		*def1 = 0x00000565U;
		*def2 = 0x000b0500U;
		*def3 = src_hi | 0x00001000U;
		return 0;
	case BCM7429_PIXFMT_A8:
		*bpp = 1U;
		*def1 = 0x00058000U;
		*def2 = 0x00000000U;
		*def3 = src_hi | 0x00000e00U;
		return 0;
	default:
		return -EINVAL;
	}
}

static int bcm7429_fb_validate_surf(const struct bcm7429_fb_par *par,
				    u32 offset, u32 pitch, u32 bpp,
				    u32 x, u32 y, u32 w, u32 h,
				    u32 *out_pa, u64 *out_start, u64 *out_end)
{
	u64 row_end, first_byte, last_byte;

	if (!w || !h || w > 4096U || h > 4096U)
		return -EINVAL;
	if (!pitch || pitch > 32768U || (pitch & (bpp - 1U)))
		return -EINVAL;
	if (offset & (bpp - 1U))
		return -EINVAL;

	row_end = (u64)(x + w) * bpp;
	if (row_end > pitch)
		return -EINVAL;

	first_byte = (u64)offset + (u64)y * pitch + (u64)x * bpp;
	last_byte = (u64)offset + (u64)(y + h - 1U) * pitch + row_end;
	if (last_byte > par->vram_size)
		return -EINVAL;
	if ((u64)par->fb_phys + last_byte > 0x10000000ULL)
		return -EINVAL;

	*out_pa = (u32)par->fb_phys + offset;
	if (out_start)
		*out_start = first_byte;
	if (out_end)
		*out_end = last_byte;
	return 0;
}

static bool bcm7429_rop_uses_dst(u8 rop)
{
	return rop != 0x00U && rop != 0x33U && rop != 0xccU && rop != 0xffU;
}

static int bcm7429_fb_encode_blit_op(const struct bcm7429_fb_par *par,
				     const struct bcm7429_fb_blit_op *op,
				     struct bcm7429_m2mc_state *st)
{
	u32 src_def1 = 0, src_def2 = 0, src_def3 = 0, src_bpp = 0;
	u32 dst_def1 = 0, dst_def2 = 0, dst_def3 = 0, dst_bpp = 0;
	u32 out_def1 = 0, out_def2 = 0, out_def3 = 0;
	u32 src_pa = 0, dst_pa = 0;
	u64 src_start = 0, src_end = 0, dst_start = 0, dst_end = 0;
	u32 sz_reg, dst_tl_reg;
	u8 rop;
	int ret;

	if (op->flags)
		return -EINVAL;

	bcm7429_m2mc_state_init(st);
	sz_reg = ((u32)op->width << 16) | op->height;
	dst_tl_reg = ((u32)op->dst_y << 16) | op->dst_x;

	switch (op->op) {
	case BCM7429_OP_SOLID_FILL:
		ret = bcm7429_m2mc_fmt_regs(op->dst_fmt, false, true,
					    &out_def1, &out_def2, &out_def3,
					    &dst_bpp);
		if (ret)
			return ret;
		ret = bcm7429_fb_validate_surf(par, op->dst_offset,
					       op->dst_pitch, dst_bpp,
					       op->dst_x, op->dst_y,
					       op->width, op->height,
					       &dst_pa, NULL, NULL);
		if (ret)
			return ret;

		rop = op->rop ? op->rop : 0xccU;
		st->src_feeder_enable = 1U;
		st->src_addr_0 = bcm7429_m2mc_dummy_pa();
		st->src_stride_0 = 0U;
		st->src_fmt_def1 = 0x00051000U;
		st->src_fmt_def2 = 0U;
		st->src_fmt_def3 = 0x00211e00U;
		st->src_w_alpha = (op->color >> 24) & 0xffU;
		st->src_const_color = op->color;

		st->out_feeder_enable = 1U;
		st->out_addr_0 = dst_pa;
		st->out_stride_0 = op->dst_pitch;
		st->out_fmt_def1 = out_def1;
		st->out_fmt_def2 = out_def2;
		st->out_fmt_def3 = out_def3;

		st->blit_header = 0x00004000U;
		st->blit_src_tl = 0U;
		st->blit_src_sz = sz_reg;
		st->blit_dst_tl = dst_tl_reg;
		st->blit_dst_sz = sz_reg;
		st->blit_out_tl = dst_tl_reg;
		st->blit_out_sz = sz_reg;
		st->rop_op = rop;

		if (bcm7429_rop_uses_dst(rop)) {
			st->dst_feeder_enable = 1U;
			st->dst_addr_0 = dst_pa;
			st->dst_stride_0 = op->dst_pitch;
			st->dst_fmt_def1 = out_def1;
			st->dst_fmt_def2 = out_def2;
			st->dst_fmt_def3 = out_def3;
			st->dst_w_alpha = 0x00ff00ffU;
			st->dst_const_color = 0xff000000U;
		}
		return 0;

	case BCM7429_OP_COPY: {
		bool raw_alpha = (op->src_fmt == op->dst_fmt);
		u32 ctrl = 0U;

		ret = bcm7429_m2mc_fmt_regs(op->src_fmt, true, raw_alpha,
					    &src_def1, &src_def2, &src_def3,
					    &src_bpp);
		if (ret)
			return ret;
		ret = bcm7429_m2mc_fmt_regs(op->dst_fmt, false, raw_alpha,
					    &out_def1, &out_def2, &out_def3,
					    &dst_bpp);
		if (ret)
			return ret;
		ret = bcm7429_fb_validate_surf(par, op->src_offset,
					       op->src_pitch, src_bpp,
					       op->src_x, op->src_y,
					       op->width, op->height,
					       &src_pa, &src_start, &src_end);
		if (ret)
			return ret;
		ret = bcm7429_fb_validate_surf(par, op->dst_offset,
					       op->dst_pitch, dst_bpp,
					       op->dst_x, op->dst_y,
					       op->width, op->height,
					       &dst_pa, &dst_start, &dst_end);
		if (ret)
			return ret;

		rop = op->rop ? op->rop : 0xccU;
		st->src_feeder_enable = 1U;
		st->src_addr_0 = src_pa;
		st->src_stride_0 = op->src_pitch;
		st->src_fmt_def1 = src_def1;
		st->src_fmt_def2 = src_def2;
		st->src_fmt_def3 = src_def3;
		st->src_w_alpha = 0x00ff00ffU;
		st->src_const_color = 0xff000000U;

		st->out_feeder_enable = 1U;
		st->out_addr_0 = dst_pa;
		st->out_stride_0 = op->dst_pitch;
		st->out_fmt_def1 = out_def1;
		st->out_fmt_def2 = out_def2;
		st->out_fmt_def3 = out_def3;

		st->blit_header = 0x00004000U;
		st->blit_src_tl = ((u32)op->src_y << 16) | op->src_x;
		st->blit_src_sz = sz_reg;
		st->blit_dst_tl = dst_tl_reg;
		st->blit_dst_sz = sz_reg;
		st->blit_out_tl = dst_tl_reg;
		st->blit_out_sz = sz_reg;
		st->rop_op = rop;

		if (bcm7429_rop_uses_dst(rop)) {
			st->dst_feeder_enable = 1U;
			st->dst_addr_0 = dst_pa;
			st->dst_stride_0 = op->dst_pitch;
			st->dst_fmt_def1 = out_def1;
			st->dst_fmt_def2 = out_def2;
			st->dst_fmt_def3 = out_def3;
			st->dst_w_alpha = 0x00ff00ffU;
			st->dst_const_color = 0xff000000U;
		}

		/* Reverse scan direction automatically for overlapping copies */
		if (src_start < dst_end && dst_start < src_end) {
			if (op->src_offset == op->dst_offset &&
			    op->src_pitch == op->dst_pitch) {
				if (op->dst_y > op->src_y)
					ctrl |= M2MC_BLIT_CTRL_SRC_V_REV |
						M2MC_BLIT_CTRL_OUT_V_REV;
				if (op->dst_y == op->src_y && op->dst_x > op->src_x)
					ctrl |= M2MC_BLIT_CTRL_SRC_H_REV |
						M2MC_BLIT_CTRL_OUT_H_REV;
			} else if (dst_start > src_start) {
				ctrl |= M2MC_BLIT_CTRL_SRC_V_REV |
					M2MC_BLIT_CTRL_OUT_V_REV |
					M2MC_BLIT_CTRL_SRC_H_REV |
					M2MC_BLIT_CTRL_OUT_H_REV;
			}
			if (st->dst_feeder_enable) {
				if (ctrl & M2MC_BLIT_CTRL_OUT_V_REV)
					ctrl |= M2MC_BLIT_CTRL_DST_V_REV;
				if (ctrl & M2MC_BLIT_CTRL_OUT_H_REV)
					ctrl |= M2MC_BLIT_CTRL_DST_H_REV;
			}
		}
		st->blit_ctrl = ctrl;
		return 0;
	}

	case BCM7429_OP_COMPOSITE: {
		bool need_dst = true;

		ret = bcm7429_m2mc_fmt_regs(op->dst_fmt, false, false,
					    &dst_def1, &dst_def2, &dst_def3,
					    &dst_bpp);
		if (ret)
			return ret;
		ret = bcm7429_fb_validate_surf(par, op->dst_offset,
					       op->dst_pitch, dst_bpp,
					       op->dst_x, op->dst_y,
					       op->width, op->height,
					       &dst_pa, &dst_start, &dst_end);
		if (ret)
			return ret;

		if (op->blend_op == BCM7429_BLEND_SOLID_OVER) {
			st->src_feeder_enable = 1U;
			st->src_addr_0 = bcm7429_m2mc_dummy_pa();
			st->src_stride_0 = 0U;
			st->src_fmt_def1 = 0x00051000U;
			st->src_fmt_def2 = 0U;
			st->src_fmt_def3 = 0x00211e00U;
			st->src_w_alpha = (op->color >> 24) & 0xffU;
			st->src_const_color = op->color;
			st->blit_src_tl = 0U;
		} else {
			if (op->blend_op == BCM7429_BLEND_SOLID_MASK_A8 &&
			    op->src_fmt != BCM7429_PIXFMT_A8)
				return -EINVAL;

			ret = bcm7429_m2mc_fmt_regs(op->src_fmt, true, false,
						    &src_def1, &src_def2, &src_def3,
						    &src_bpp);
			if (ret)
				return ret;
			ret = bcm7429_fb_validate_surf(par, op->src_offset,
						       op->src_pitch, src_bpp,
						       op->src_x, op->src_y,
						       op->width, op->height,
						       &src_pa, &src_start, &src_end);
			if (ret)
				return ret;

			st->src_feeder_enable = 1U;
			st->src_addr_0 = src_pa;
			st->src_stride_0 = op->src_pitch;
			st->src_fmt_def1 = src_def1;
			st->src_fmt_def2 = src_def2;
			st->src_fmt_def3 = src_def3;
			st->src_w_alpha = 0x00ff00ffU;
			st->src_const_color = (op->blend_op == BCM7429_BLEND_SOLID_MASK_A8) ?
					      (op->color | 0xff000000U) : 0xff000000U;
			st->blit_src_tl = ((u32)op->src_y << 16) | op->src_x;
		}

		switch (op->blend_op) {
		case BCM7429_BLEND_SRC:
			need_dst = false;
			st->blend_color_op = M2MC_BLEND_OP(M2MC_BF_SRC_COLOR,
							   M2MC_BF_ONE,
							   0, 0, 0, 0, 0);
			st->blend_alpha_op = M2MC_BLEND_OP(M2MC_BF_SRC_ALPHA,
							   M2MC_BF_ONE,
							   0, 0, 0, 0, 0);
			break;
		case BCM7429_BLEND_OVER:
		case BCM7429_BLEND_SOLID_OVER:
			st->blend_color_op = M2MC_BLEND_OP(M2MC_BF_SRC_COLOR,
							   M2MC_BF_ONE,
							   0,
							   M2MC_BF_DST_COLOR,
							   M2MC_BF_INV_SRC_ALPHA,
							   0, 0);
			st->blend_alpha_op = M2MC_BLEND_OP(M2MC_BF_SRC_ALPHA,
							   M2MC_BF_ONE,
							   0,
							   M2MC_BF_DST_ALPHA,
							   M2MC_BF_INV_SRC_ALPHA,
							   0, 0);
			break;
		case BCM7429_BLEND_OVER_STRAIGHT:
		case BCM7429_BLEND_SOLID_MASK_A8:
			st->blend_color_op = M2MC_BLEND_OP(M2MC_BF_SRC_COLOR,
							   M2MC_BF_SRC_ALPHA,
							   0,
							   M2MC_BF_DST_COLOR,
							   M2MC_BF_INV_SRC_ALPHA,
							   0, 0);
			st->blend_alpha_op = M2MC_BLEND_OP(M2MC_BF_SRC_ALPHA,
							   M2MC_BF_ONE,
							   0,
							   M2MC_BF_DST_ALPHA,
							   M2MC_BF_INV_SRC_ALPHA,
							   0, 0);
			break;
		case BCM7429_BLEND_ADD:
			st->blend_color_op = M2MC_BLEND_OP(M2MC_BF_SRC_COLOR,
							   M2MC_BF_ONE,
							   0,
							   M2MC_BF_DST_COLOR,
							   M2MC_BF_ONE,
							   0, 0);
			st->blend_alpha_op = M2MC_BLEND_OP(M2MC_BF_SRC_ALPHA,
							   M2MC_BF_ONE,
							   0,
							   M2MC_BF_DST_ALPHA,
							   M2MC_BF_ONE,
							   0, 0);
			break;
		default:
			return -EINVAL;
		}

		if (need_dst) {
			st->dst_feeder_enable = 1U;
			st->dst_addr_0 = dst_pa;
			st->dst_stride_0 = op->dst_pitch;
			st->dst_fmt_def1 = dst_def1;
			st->dst_fmt_def2 = dst_def2;
			st->dst_fmt_def3 = dst_def3;
			st->dst_w_alpha = 0x00ff00ffU;
			st->dst_const_color = 0xff000000U;
		}

		st->out_feeder_enable = 1U;
		st->out_addr_0 = dst_pa;
		st->out_stride_0 = op->dst_pitch;
		st->out_fmt_def1 = dst_def1;
		st->out_fmt_def2 = dst_def2;
		st->out_fmt_def3 = dst_def3;

		st->blit_header = 0x00004000U;
		st->blit_src_sz = sz_reg;
		st->blit_dst_tl = dst_tl_reg;
		st->blit_dst_sz = sz_reg;
		st->blit_out_tl = dst_tl_reg;
		st->blit_out_sz = sz_reg;
		st->rop_op = 0xccU;
		return 0;
	}

	default:
		return -EINVAL;
	}
}

static int bcm7429_fb_cache_sync_ioctl(struct bcm7429_fb_par *par,
				       const struct bcm7429_fb_cache_sync *s)
{
	unsigned long row_bytes, span;
	u32 y;

	if (s->flags > BCM7429_SYNC_WBACK_INV)
		return -EINVAL;

	WRITE_ONCE(par->explicit_flush, true);

	if (par->map_mode == BCM7429_MAP_UC) {
		wmb();
		return 0;
	}

	/* Flat byte range (pitch == 0): width == 0 means full VRAM */
	if (s->pitch == 0U) {
		if (s->width == 0U) {
			bcm7429_fb_flush_range(par, 0, par->vram_size);
			return 0;
		}
		if (s->offset >= par->vram_size)
			return -EINVAL;
		bcm7429_fb_flush_range(par, s->offset, s->width);
		return 0;
	}

	if (!s->width || !s->height)
		return 0;
	if (s->bpp != 1U && s->bpp != 2U && s->bpp != 4U)
		return -EINVAL;
	if ((u64)(s->x + s->width) * s->bpp > s->pitch)
		return -EINVAL;
	if ((u64)s->offset + (u64)(s->y + s->height - 1U) * s->pitch +
	    (u64)(s->x + s->width) * s->bpp > par->vram_size)
		return -EINVAL;

	/*
	 * Note: bcm7429_fb_flush_range() uses MIPS dma_cache_wback_inv(), which
	 * cleanly handles both CPU->M2MC writebacks and M2MC->CPU invalidations
	 * without discarding unrelated dirty pixels sharing unaligned 128B L2 lines.
	 */
	row_bytes = (unsigned long)s->width * s->bpp;
	if ((unsigned long)s->height * row_bytes >= BCM7429_SCACHE_FULL_THRESH) {
		bcm7429_fb_flush_range(par, 0, par->vram_size);
		return 0;
	}

	if (row_bytes * 2UL >= s->pitch) {
		span = (unsigned long)s->height * s->pitch;
		bcm7429_fb_flush_range(par,
				       (unsigned long)s->offset +
				       (unsigned long)s->y * s->pitch,
				       span);
		return 0;
	}

	for (y = 0; y < s->height; y++) {
		unsigned long off = (unsigned long)s->offset +
				    (unsigned long)(s->y + y) * s->pitch +
				    (unsigned long)s->x * s->bpp;
		bcm7429_fb_flush_range(par, off, row_bytes);
	}
	return 0;
}

static int bcm7429_fb_blit_batch_ioctl(struct bcm7429_fb_par *par,
				       const struct bcm7429_fb_blit_batch *batch)
{
	unsigned int i;
	int ret;

	if (!bcm7429_m2mc_ready())
		return -ENODEV;
	if (batch->flags || !batch->count ||
	    batch->count > BCM7429_M2MC_MAX_BATCH || !batch->ops_ptr)
		return -EINVAL;

	WRITE_ONCE(par->explicit_flush, true);

	mutex_lock(&par->blit_lock);
	if (!par->m2mc_pkts) {
		par->m2mc_pkts = kcalloc(BCM7429_M2MC_MAX_BATCH,
					 sizeof(*par->m2mc_pkts), GFP_KERNEL);
		if (!par->m2mc_pkts) {
			mutex_unlock(&par->blit_lock);
			return -ENOMEM;
		}
	}
	if (!par->m2mc_ops) {
		par->m2mc_ops = kcalloc(BCM7429_M2MC_MAX_BATCH,
					sizeof(*par->m2mc_ops), GFP_KERNEL);
		if (!par->m2mc_ops) {
			mutex_unlock(&par->blit_lock);
			return -ENOMEM;
		}
	}

	if (copy_from_user(par->m2mc_ops,
			   (const void __user *)(uintptr_t)batch->ops_ptr,
			   batch->count * sizeof(*par->m2mc_ops))) {
		mutex_unlock(&par->blit_lock);
		return -EFAULT;
	}

	for (i = 0; i < batch->count; i++) {
		ret = bcm7429_fb_encode_blit_op(par, &par->m2mc_ops[i],
						&par->m2mc_pkts[i]);
		if (ret) {
			mutex_unlock(&par->blit_lock);
			return ret;
		}
	}

	ret = bcm7429_m2mc_submit_packets(par->m2mc_pkts, batch->count);
	mutex_unlock(&par->blit_lock);
	return ret;
}

/* M2MC YCbCr (limited range) -> XRGB8888 CSC matrices (12 regs, Q2.10, 14-bit signed) */
static const u32 bcm7429_m2mc_csc_bt601[12] = {
	0x04a80000U, 0x06620000U, 0x00003212U,
	0x04a83e6fU, 0x3cc00000U, 0x00000878U,
	0x04a80812U, 0x00000000U, 0x00002eb2U,
	0x00000000U, 0x00000400U, 0x00000000U,
};

static const u32 bcm7429_m2mc_csc_bt709[12] = {
	0x04a80000U, 0x072c0000U, 0x0000307eU,
	0x04a83f26U, 0x3dde0000U, 0x000004ceU,
	0x04a80873U, 0x00000000U, 0x00002df0U,
	0x00000000U, 0x00000400U, 0x00000000U,
};

static void bcm7429_m2mc_pick_filter(u32 src_len, u32 dst_len, u32 out[4])
{
	u32 ratio = src_len / dst_len;

	if (ratio < 2U) {
		out[0] = 0x00000000U;
		out[1] = 0x00000400U;
		out[2] = 0x00000000U;
		out[3] = 0x00000200U;
	} else if (ratio < 4U) {
		out[0] = 0x00000154U;
		out[1] = 0x00000158U;
		out[2] = 0x000000acU;
		out[3] = 0x00000154U;
	} else if (ratio == 4U) {
		out[0] = 0x00cc00ccU;
		out[1] = 0x000000d0U;
		out[2] = 0x006800ccU;
		out[3] = 0x000000ccU;
	} else {
		out[0] = 0x00cc00ccU;
		out[1] = 0x000000d0U;
		out[2] = 0x00a800acU;
		out[3] = 0x000000acU;
	}
}

/*
 * M2MC horizontal striping solver (128-pixel line buffer, verified from
 * libnexus.so BGRC_Packet_SetRestoreState+0x704).
 */
static void bcm7429_m2mc_solve_stripes(u32 src_w, u32 dst_w, u32 h_step,
				       u32 *out_ovl, u32 *out_sw_p,
				       u32 *in_sw_p, u32 *num_stripes_p)
{
	u32 phase_abs, base_ovl, ovl, out_sw, in_sw;
	u32 src_q16, max_rem_dst, ovl_q16;

	if (src_w <= 128U || dst_w <= 128U) {
		*out_ovl = 0U;
		*out_sw_p = 0U;
		*in_sw_p = 0U;
		*num_stripes_p = 1U;
		return;
	}

	if (h_step >= 0x00100000U)
		phase_abs = (h_step - 0x00100000U) >> 1;
	else
		phase_abs = (0x00100000U - h_step) >> 1;

	if (h_step <= 0x00200000U)
		base_ovl = 4U;
	else if (h_step <= 0x00400000U)
		base_ovl = 3U;
	else if (h_step <= 0x00600000U)
		base_ovl = 2U;
	else
		base_ovl = 1U;

	ovl = base_ovl + (phase_abs >> 20);
	out_sw = (ovl * 2U < 128U) ? (128U - 2U * ovl) : 2U;
	if (src_w < dst_w)
		out_sw = (u32)div_u64((u64)out_sw << 20, h_step);
	out_sw &= ~1U;

	src_q16 = src_w << 16;
	ovl_q16 = ovl << 16;
	max_rem_dst = 0x00400000U / h_step;

	while (out_sw >= 8U) {
		u32 n_in, n_out, rem_dst, rem_in;

		in_sw = (u32)(((u64)out_sw * h_step) >> 4);
		if (!in_sw)
			break;

		n_in = (src_q16 - 1U + in_sw) / in_sw;
		n_out = (dst_w - 1U + out_sw) / out_sw;
		if (n_in != n_out) {
			out_sw -= 2U;
			continue;
		}

		rem_dst = dst_w % out_sw;
		if (rem_dst != 0U) {
			if (rem_dst < 4U) {
				out_sw -= 2U;
				continue;
			}
			if (out_sw > max_rem_dst + 1U &&
			    rem_dst >= out_sw - max_rem_dst - 1U) {
				out_sw -= 2U;
				continue;
			}
		}

		rem_in = src_q16 % in_sw;
		if (rem_in != 0U && rem_in < ovl_q16) {
			out_sw -= 2U;
			continue;
		}

		break;
	}

	if (out_sw < 8U)
		out_sw = min_t(u32, dst_w & ~1U, 112U);

	in_sw = (u32)(((u64)out_sw * h_step) >> 4);
	*out_ovl = ovl;
	*out_sw_p = out_sw;
	*in_sw_p = in_sw;
	*num_stripes_p = out_sw ? ((dst_w - 1U + out_sw) / out_sw) : 1U;
}

static int bcm7429_fb_yuv_blit_ioctl(struct bcm7429_fb_par *par,
				     const struct bcm7429_fb_yuv_blit *req)
{
	bool is_nv, is_422, use_709;
	u32 src_x, src_y, src_w, src_h;
	u32 dst_x, dst_y, dst_w, dst_h;
	u32 y_pa = 0, uv_pa = 0, dst_pa = 0;
	u32 h_step, v_step, ovl, out_sw, in_sw, num_stripes;
	s32 h_init_phase_s, v_init_phase_s;
	u32 h_filt[4], v_filt[4];
	const u32 *csc;
	struct bcm7429_m2mc_state *st0;
	unsigned int i, pkt_count;
	int ret;

	if (!bcm7429_m2mc_ready())
		return -ENODEV;
	if (req->flags)
		return -EINVAL;
	if (req->csc > BCM7429_CSC_BT601)
		return -EINVAL;
	if (req->dst_fmt != BCM7429_PIXFMT_XRGB8888 &&
	    req->dst_fmt != BCM7429_PIXFMT_ARGB8888)
		return -EINVAL;

	is_nv = (req->src_fmt == BCM7429_PIXFMT_NV12 ||
		 req->src_fmt == BCM7429_PIXFMT_NV21);
	is_422 = (req->src_fmt == BCM7429_PIXFMT_YUYV ||
		  req->src_fmt == BCM7429_PIXFMT_UYVY);
	if (!is_nv && !is_422)
		return -EINVAL;

	/* Round source crop rect to subsampling alignment (4:2:0 or 4:2:2) */
	src_x = req->src_x & ~1U;
	src_w = req->src_w & ~1U;
	src_y = is_nv ? (req->src_y & ~1U) : req->src_y;
	src_h = is_nv ? (req->src_h & ~1U) : req->src_h;
	dst_x = req->dst_x;
	dst_y = req->dst_y;
	dst_w = req->dst_w;
	dst_h = req->dst_h;

	if (src_w < 2U || src_h < 2U || dst_w < 2U || dst_h < 2U)
		return -EINVAL;

	if (is_nv) {
		ret = bcm7429_fb_validate_surf(par, req->y_offset, req->y_pitch,
					       1U, src_x, src_y, src_w, src_h,
					       &y_pa, NULL, NULL);
		if (ret)
			return ret;
		ret = bcm7429_fb_validate_surf(par, req->uv_offset, req->uv_pitch,
					       2U, src_x >> 1, src_y >> 1,
					       src_w >> 1, src_h >> 1,
					       &uv_pa, NULL, NULL);
		if (ret)
			return ret;
	} else {
		ret = bcm7429_fb_validate_surf(par, req->y_offset, req->y_pitch,
					       2U, src_x, src_y, src_w, src_h,
					       &y_pa, NULL, NULL);
		if (ret)
			return ret;
	}

	ret = bcm7429_fb_validate_surf(par, req->dst_offset, req->dst_pitch,
				       4U, dst_x, dst_y, dst_w, dst_h,
				       &dst_pa, NULL, NULL);
	if (ret)
		return ret;

	h_step = (u32)clamp_t(u64, div_u64((u64)src_w << 20, dst_w),
			      1ULL, 0x00f00000ULL);
	v_step = (u32)clamp_t(u64, div_u64((u64)src_h << 20, dst_h),
			      1ULL, 0x00f00000ULL);
	h_init_phase_s = (s32)(h_step - 0x00100000U) >> 1;
	v_init_phase_s = (s32)(v_step - 0x00100000U) >> 1;

	bcm7429_m2mc_solve_stripes(src_w, dst_w, h_step,
				   &ovl, &out_sw, &in_sw, &num_stripes);

	if (is_422 && num_stripes > BCM7429_M2MC_MAX_BATCH)
		return -EINVAL;

	if (req->csc == BCM7429_CSC_BT709)
		use_709 = true;
	else if (req->csc == BCM7429_CSC_BT601)
		use_709 = false;
	else
		use_709 = (src_w >= 1280U || src_h >= 720U);
	csc = use_709 ? bcm7429_m2mc_csc_bt709 : bcm7429_m2mc_csc_bt601;

	bcm7429_m2mc_pick_filter(src_w, dst_w, h_filt);
	bcm7429_m2mc_pick_filter(src_h, dst_h, v_filt);

	WRITE_ONCE(par->explicit_flush, true);

	mutex_lock(&par->blit_lock);
	if (!par->m2mc_pkts) {
		par->m2mc_pkts = kcalloc(BCM7429_M2MC_MAX_BATCH,
					 sizeof(*par->m2mc_pkts), GFP_KERNEL);
		if (!par->m2mc_pkts) {
			mutex_unlock(&par->blit_lock);
			return -ENOMEM;
		}
	}

	/* Build shared packet fields in slot 0 */
	st0 = &par->m2mc_pkts[0];
	bcm7429_m2mc_state_init(st0);

	st0->src_feeder_enable = 1U;
	st0->src_addr_0 = y_pa;
	st0->src_stride_0 = req->y_pitch;
	st0->src_w_alpha = 0x00ff00ffU;
	st0->src_const_color = 0xff000000U;

	if (is_nv) {
		/*
		 * Linear little-endian NV12/NV21 uses M2MC surface type 0
		 * (type 7 / type 15 read 32-bit big-endian words for AVD0).
		 */
		st0->src_addr_1 = uv_pa;
		st0->src_stride_1 = req->uv_pitch;
		st0->src_fmt_def1 = 0x00000800U;
		st0->src_fmt_def2 = 0U;
		st0->src_fmt_def3 = 0x00211600U;
		st0->src1_fmt_def1 = 0x00000088U;
		st0->src1_fmt_def2 = (req->src_fmt == BCM7429_PIXFMT_NV12) ?
				     0x00000008U : 0x00000800U;
		st0->src1_fmt_def3 = 0x00211800U;
	} else {
		st0->src_addr_1 = 0U;
		st0->src_stride_1 = 0U;
		st0->src_fmt_def1 = 0x00048888U;
		st0->src_fmt_def2 = (req->src_fmt == BCM7429_PIXFMT_YUYV) ?
				    0x00100818U : 0x08180010U;
		st0->src_fmt_def3 = 0x00210000U;
		st0->src1_fmt_def1 = 0U;
		st0->src1_fmt_def2 = 0U;
		st0->src1_fmt_def3 = 0x00211e00U;
	}

	st0->out_feeder_enable = 1U;
	st0->out_addr_0 = dst_pa;
	st0->out_stride_0 = req->dst_pitch;
	st0->out_fmt_def1 = 0x00008888U;
	st0->out_fmt_def2 = 0x18100800U;
	st0->out_fmt_def3 = (req->dst_fmt == BCM7429_PIXFMT_XRGB8888) ?
			    0x00001000U : 0U;

	/* Enable scaler (bit 31), CSC matrix (bit 22), and normal blit (bit 14) */
	st0->blit_header = 0x80404000U;
	st0->blit_stripe_hw_0 = 0U;
	st0->blit_stripe_hw_1 = 0U;

	memcpy(&st0->filter[0],  h_filt, sizeof(h_filt));
	memcpy(&st0->filter[4],  h_filt, sizeof(h_filt));
	memcpy(&st0->filter[8],  v_filt, sizeof(v_filt));
	memcpy(&st0->filter[12], v_filt, sizeof(v_filt));
	memcpy(st0->cmatrix, csc, sizeof(st0->cmatrix));

	if (is_nv) {
		/*
		 * Dual-plane linear NV12/NV21: single packet with HW striping.
		 * Verified in libnexus.so (0x39382c + 0x38f2f4) to handle all
		 * valid v_step <= 0x00f00000U (including >4x downscale) in HW.
		 */
		u32 h1_step = h_step >> 1;
		u32 v1_step = v_step >> 1;
		s32 h1_init_phase_s = (s32)(h1_step - 0x00080000U) >> 1;
		s32 v1_init_phase_s = (s32)(v1_step - 0x00100000U) >> 1;
		u32 ovl1;

		if (h1_step < 0x00100000U) {
			ovl1 = (((0x00100000U - h1_step) >> 1) >> 20) + 4U;
		} else {
			u32 p1 = ((h1_step - 0x00100000U) >> 1) >> 20;
			u32 b1;

			if (h1_step <= 0x00200000U)
				b1 = 4U;
			else if (h1_step <= 0x00400000U)
				b1 = 3U;
			else if (h1_step <= 0x00600000U)
				b1 = 2U;
			else
				b1 = 1U;
			ovl1 = p1 + b1;
		}

		st0->blit_src_tl = (src_y << 16) | src_x;
		st0->blit_src_sz = (src_w << 16) | src_h;
		st0->blit_src_tl_1 = ((src_y >> 1) << 16) | (src_x >> 1);
		st0->blit_src_sz_1 = ((src_w >> 1) << 16) | (src_h >> 1);
		st0->blit_dst_tl = (dst_y << 16) | dst_x;
		st0->blit_dst_sz = (dst_w << 16) | dst_h;
		st0->blit_out_tl = st0->blit_dst_tl;
		st0->blit_out_sz = st0->blit_dst_sz;

		st0->blit_in_stripe_w = in_sw;
		st0->blit_in_stripe_w_1 = in_sw >> 1;
		st0->blit_out_stripe_w = out_sw;
		st0->blit_stripe_ovl = ovl;
		st0->blit_stripe_ovl_1 = ovl1;
		st0->blit_ctrl = (num_stripes >= 2U) ?
				 M2MC_BLIT_CTRL_STRIPE_EN : 0U;

		st0->scaler_ctrl = (src_w >= dst_w) ? 0x16U : 0x14U;
		st0->h_init_phase = (u32)h_init_phase_s & 0x00ffffffU;
		st0->h_step = h_step & 0x00ffffffU;
		st0->h1_init_phase = (u32)h1_init_phase_s & 0x00ffffffU;
		st0->h1_step = h1_step & 0x00ffffffU;
		st0->v_init_phase = (u32)v_init_phase_s & 0x00ffffffU;
		st0->v_step = v_step & 0x00ffffffU;
		st0->v1_init_phase = (u32)v1_init_phase_s & 0x00ffffffU;
		st0->v1_step = v1_step & 0x00ffffffU;

		pkt_count = 1U;
	} else {
		/*
		 * Packed 4:2:2 YUYV/UYVY: software multi-striping across
		 * chained M2MC packets (libnexus.so 0x38f774).
		 */
		for (i = 1U; i < num_stripes; i++)
			par->m2mc_pkts[i] = *st0;

		for (i = 0U; i < num_stripes; i++) {
			struct bcm7429_m2mc_state *st = &par->m2mc_pkts[i];
			u32 sx, sw_p, ox, ow_p;
			s32 phase_p;

			if (num_stripes < 2U) {
				sx = src_x;
				sw_p = src_w;
				ox = dst_x;
				ow_p = dst_w;
				phase_p = h_init_phase_s;
			} else {
				u32 left_trim = 0U;

				if (i == 0U) {
					sx = src_x;
					ox = dst_x;
					phase_p = h_init_phase_s;
				} else {
					u64 in_off_q16 = (u64)i * in_sw;
					s64 pos_q16 = (s64)in_off_q16 +
						      ((s64)h_init_phase_s >> 4);
					s32 sx_s = (s32)src_x +
						   (s32)(pos_q16 >> 16) - 3;
					u32 frac_q20 = (u32)((in_off_q16 << 4) +
							     (u64)(s64)h_init_phase_s) &
						       0x000fffffU;

					phase_p = (s32)(frac_q20 + 0x00300000U);
					if (sx_s < (s32)src_x) {
						left_trim = (u32)((s32)src_x - sx_s);
						sx = src_x;
						phase_p -= (s32)(left_trim << 20);
					} else {
						sx = (u32)sx_s;
					}
					ox = dst_x + i * out_sw;
				}

				if (i + 1U < num_stripes) {
					ow_p = out_sw;
					sw_p = (in_sw >> 16) +
					       ((i == 0U) ? 3U : 6U);
					if (left_trim < sw_p)
						sw_p -= left_trim;
				} else {
					ow_p = dst_w - i * out_sw;
					sw_p = (sx < src_x + src_w) ?
					       ((src_x + src_w) - sx) : 2U;
				}

				if (sx & 1U) {
					sx -= 1U;
					phase_p += 0x00100000;
					sw_p += 1U;
				}

				if (sx + sw_p > src_x + src_w)
					sw_p = (src_x + src_w) - sx;
			}

			st->blit_src_tl = (src_y << 16) | sx;
			st->blit_src_sz = (sw_p << 16) | src_h;
			st->blit_src_tl_1 = st->blit_src_tl;
			st->blit_src_sz_1 = st->blit_src_sz;
			st->blit_dst_tl = (dst_y << 16) | ox;
			st->blit_dst_sz = (ow_p << 16) | dst_h;
			st->blit_out_tl = st->blit_dst_tl;
			st->blit_out_sz = st->blit_dst_sz;
			st->blit_ctrl = 0U;

			st->scaler_ctrl = (sw_p >= ow_p) ? 0x16U : 0x14U;
			st->h_init_phase = (u32)phase_p & 0x00ffffffU;
			st->h_step = h_step & 0x00ffffffU;
			st->h1_init_phase = st->h_init_phase;
			st->h1_step = st->h_step;
			st->v_init_phase = (u32)v_init_phase_s & 0x00ffffffU;
			st->v_step = v_step & 0x00ffffffU;
			st->v1_init_phase = st->v_init_phase;
			st->v1_step = st->v_step;
		}

		pkt_count = num_stripes;
	}

	ret = bcm7429_m2mc_submit_packets(par->m2mc_pkts, pkt_count);
	mutex_unlock(&par->blit_lock);
	return ret;
}

#ifdef CONFIG_DMA_SHARED_BUFFER
static int bcm7429_fb_dmabuf_blit_ioctl(struct bcm7429_fb_par *par,
					const struct bcm7429_fb_dmabuf_blit *req)
{
	bool raw_alpha = (req->src_fmt == req->dst_fmt);
	u32 src_def1, src_def2, src_def3, src_bpp;
	u32 out_def1, out_def2, out_def3, dst_bpp;
	u32 dst_pa = 0;
	u64 src_end, dma_base, dma_len, src_pa;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	struct scatterlist *sg;
	struct bcm7429_m2mc_state *st;
	long wait_ret;
	int i, ret;

	if (!bcm7429_m2mc_ready())
		return -ENODEV;
	if (!par->dev)
		return -ENODEV;
	if (req->flags || req->dmabuf_fd < 0 || !req->width || !req->height)
		return -EINVAL;
	if (req->src_fmt != BCM7429_PIXFMT_XRGB8888 &&
	    req->src_fmt != BCM7429_PIXFMT_ARGB8888 &&
	    req->src_fmt != BCM7429_PIXFMT_RGB565)
		return -EINVAL;
	if (req->dst_fmt != BCM7429_PIXFMT_XRGB8888 &&
	    req->dst_fmt != BCM7429_PIXFMT_ARGB8888 &&
	    req->dst_fmt != BCM7429_PIXFMT_RGB565)
		return -EINVAL;

	ret = bcm7429_m2mc_fmt_regs(req->src_fmt, true, raw_alpha,
				    &src_def1, &src_def2, &src_def3, &src_bpp);
	if (ret)
		return ret;
	ret = bcm7429_m2mc_fmt_regs(req->dst_fmt, false, raw_alpha,
				    &out_def1, &out_def2, &out_def3, &dst_bpp);
	if (ret)
		return ret;

	if (!req->src_pitch || (req->src_pitch & 3U))
		return -EINVAL;
	if ((u64)(req->src_x + req->width) * src_bpp > req->src_pitch)
		return -EINVAL;

	src_end = (u64)req->src_offset +
		  (u64)(req->src_y + req->height - 1U) * req->src_pitch +
		  (u64)(req->src_x + req->width) * src_bpp;

	ret = bcm7429_fb_validate_surf(par, req->dst_offset, req->dst_pitch,
				       dst_bpp, req->dst_x, req->dst_y,
				       req->width, req->height,
				       &dst_pa, NULL, NULL);
	if (ret)
		return ret;

	dmabuf = dma_buf_get(req->dmabuf_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	if (src_end > dmabuf->size) {
		ret = -EINVAL;
		goto err_put;
	}

	/* Wait for any in-flight GPU (V3D) rendering into this dma-buf */
	wait_ret = dma_resv_wait_timeout(dmabuf->resv, DMA_RESV_USAGE_WRITE,
					 true, msecs_to_jiffies(2000));
	if (wait_ret == 0) {
		ret = -ETIMEDOUT;
		goto err_put;
	} else if (wait_ret < 0) {
		ret = (int)wait_ret;
		goto err_put;
	}

	attach = dma_buf_attach(dmabuf, par->dev);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		goto err_put;
	}

	sgt = dma_buf_map_attachment_unlocked(attach, DMA_TO_DEVICE);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto err_detach;
	}

	/* Verify single contiguous DMA address range covering [0, src_end) */
	dma_base = 0;
	dma_len = 0;
	for_each_sgtable_dma_sg(sgt, sg, i) {
		u64 seg_addr = sg_dma_address(sg);
		u64 seg_len = sg_dma_len(sg);

		if (i == 0) {
			dma_base = seg_addr;
			dma_len = seg_len;
		} else if (seg_addr == dma_base + dma_len) {
			dma_len += seg_len;
		} else {
			ret = -EINVAL;
			goto err_unmap;
		}
	}

	if (!dma_len || src_end > dma_len) {
		ret = -EINVAL;
		goto err_unmap;
	}

	src_pa = dma_base + req->src_offset;
	if (src_pa + (src_end - req->src_offset) > 0x100000000ULL) {
		ret = -EINVAL;
		goto err_unmap;
	}

	WRITE_ONCE(par->explicit_flush, true);

	mutex_lock(&par->blit_lock);
	if (!par->m2mc_pkts) {
		par->m2mc_pkts = kcalloc(BCM7429_M2MC_MAX_BATCH,
					 sizeof(*par->m2mc_pkts), GFP_KERNEL);
		if (!par->m2mc_pkts) {
			mutex_unlock(&par->blit_lock);
			ret = -ENOMEM;
			goto err_unmap;
		}
	}

	st = &par->m2mc_pkts[0];
	bcm7429_m2mc_state_init(st);

	st->src_feeder_enable = 1U;
	st->src_addr_0 = (u32)src_pa;
	st->src_stride_0 = req->src_pitch;
	st->src_fmt_def1 = src_def1;
	st->src_fmt_def2 = src_def2;
	st->src_fmt_def3 = src_def3;
	st->src_w_alpha = 0x00ff00ffU;
	st->src_const_color = 0xff000000U;

	st->out_feeder_enable = 1U;
	st->out_addr_0 = dst_pa;
	st->out_stride_0 = req->dst_pitch;
	st->out_fmt_def1 = out_def1;
	st->out_fmt_def2 = out_def2;
	st->out_fmt_def3 = out_def3;

	st->blit_header = 0x00004000U;
	st->blit_src_tl = ((u32)req->src_y << 16) | req->src_x;
	st->blit_src_sz = ((u32)req->width << 16) | req->height;
	st->blit_dst_tl = ((u32)req->dst_y << 16) | req->dst_x;
	st->blit_dst_sz = st->blit_src_sz;
	st->blit_out_tl = st->blit_dst_tl;
	st->blit_out_sz = st->blit_src_sz;
	st->rop_op = 0xccU;
	st->blit_ctrl = 0U;

	ret = bcm7429_m2mc_submit_packets(st, 1U);
	mutex_unlock(&par->blit_lock);

err_unmap:
	dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_TO_DEVICE);
err_detach:
	dma_buf_detach(dmabuf, attach);
err_put:
	dma_buf_put(dmabuf);
	return ret;
}
#else
static int bcm7429_fb_dmabuf_blit_ioctl(struct bcm7429_fb_par *par,
					const struct bcm7429_fb_dmabuf_blit *req)
{
	return -EOPNOTSUPP;
}
#endif

static int bcm7429_fb_ioctl(struct fb_info *info, unsigned int cmd,
			    unsigned long arg)
{
	struct bcm7429_fb_par *par = info->par;
	void __user *argp = (void __user *)arg;

	switch (cmd) {
	case BCM7429_FB_SET_VIDEO_MODE: {
		struct bcm7429_fb_video_cfg cfg;
		int ret;

		if (copy_from_user(&cfg, argp, sizeof(cfg)))
			return -EFAULT;

		mutex_lock(&par->mode_lock);
		ret = bcm7429_validate_video_cfg(par, &cfg);
		if (!ret) {
			bcm7429_commit_plane_rul(par, &cfg, (u32)par->fb_phys);
			par->video_active = true;
			par->mfd0_active = false;
		}
		mutex_unlock(&par->mode_lock);

		if (ret)
			return ret;
		if (copy_to_user(argp, &cfg, sizeof(cfg)))
			return -EFAULT;
		return 0;
	}
	case BCM7429_FB_RESET_CONSOLE_MODE:
		mutex_lock(&par->mode_lock);
		bcm7429_restore_console_locked(info);
		mutex_unlock(&par->mode_lock);
		return 0;
	case BCM7429_FB_FLIP_BUFFER: {
		struct bcm7429_fb_flip flip;
		unsigned long flags;
		u32 offset;
		int ret = 0;

		if (copy_from_user(&flip, argp, sizeof(flip)))
			return -EFAULT;

		spin_lock_irqsave(&par->rul_lock, flags);
		if (flip.offset) {
			offset = flip.offset;
			if (offset >= par->vram_size ||
			    par->active_cfg.out_buf_size > par->vram_size - offset)
				ret = -EINVAL;
		} else {
			if (!par->active_cfg.out_num_buffers ||
			    flip.buf_index >= par->active_cfg.out_num_buffers)
				ret = -EINVAL;
			else
				offset = flip.buf_index * par->active_cfg.out_buf_size;
		}
		if (!ret) {
			WRITE_ONCE(par->last_flip_jiffies, jiffies);
			WRITE_ONCE(par->has_flipped, true);
			par->last_scanout_off = offset;
			bcm7429_fb_flush_range(par, offset,
					       par->active_cfg.out_buf_size);
			bcm7429_update_src_start_locked(par, (u32)par->fb_phys + offset);
		}
		spin_unlock_irqrestore(&par->rul_lock, flags);
		return ret;
	}
	case BCM7429_FB_GET_VIDEO_MODE: {
		struct bcm7429_fb_video_cfg cfg;

		mutex_lock(&par->mode_lock);
		cfg = par->active_cfg;
		mutex_unlock(&par->mode_lock);
		if (copy_to_user(argp, &cfg, sizeof(cfg)))
			return -EFAULT;
		return 0;
	}
	case BCM7429_FB_SET_MFD0_VIDEO: {
		struct bcm7429_fb_mfd0_cfg cfg;
		int ret;

		if (copy_from_user(&cfg, argp, sizeof(cfg)))
			return -EFAULT;

		mutex_lock(&par->mode_lock);
		ret = bcm7429_validate_mfd0_cfg(par, &cfg);
		if (!ret) {
			bcm7429_commit_mfd0_rul(par, &cfg);
			par->mfd0_active = true;
			par->video_active = false;
		}
		mutex_unlock(&par->mode_lock);

		if (ret)
			return ret;
		if (copy_to_user(argp, &cfg, sizeof(cfg)))
			return -EFAULT;
		return 0;
	}
	case BCM7429_FB_FLIP_MFD0: {
		struct bcm7429_fb_mfd0_flip flip;
		struct bcm7429_fb_mfd0_cfg cfg;
		int ret = 0;

		if (copy_from_user(&flip, argp, sizeof(flip)))
			return -EFAULT;
		if (!flip.luma_pa || !flip.chroma_pa)
			return -EINVAL;

		mutex_lock(&par->mode_lock);
		if (!par->mfd0_active) {
			ret = -EINVAL;
		} else {
			cfg = par->active_mfd0;
			cfg.luma_pa = flip.luma_pa;
			cfg.chroma_pa = flip.chroma_pa;
			if (flip.luma_stripe_h) {
				if (flip.luma_stripe_h < 16 || (flip.luma_stripe_h & 15U))
					ret = -EINVAL;
				else
					cfg.luma_stripe_h = flip.luma_stripe_h;
			}
			if (!ret && flip.chroma_stripe_h) {
				if (flip.chroma_stripe_h < 16 || (flip.chroma_stripe_h & 15U))
					ret = -EINVAL;
				else
					cfg.chroma_stripe_h = flip.chroma_stripe_h;
			}
			if (!ret)
				bcm7429_commit_mfd0_rul(par, &cfg);
		}
		mutex_unlock(&par->mode_lock);
		return ret;
	}
	case BCM7429_FB_FLUSH_RECT: {
		struct bcm7429_fb_flush_rect r;
		u32 max_w, max_h;

		if (copy_from_user(&r, argp, sizeof(r)))
			return -EFAULT;

		WRITE_ONCE(par->explicit_flush, true);

		if (r.width == 0 || r.height == 0) {
			bcm7429_fb_flush_range(par, 0, par->vram_size);
			return 0;
		}

		max_w = info->var.xres_virtual ? info->var.xres_virtual : info->var.xres;
		max_h = info->var.yres_virtual ? info->var.yres_virtual : info->var.yres;
		if (r.x >= max_w || r.y >= max_h)
			return 0;
		if (r.width > max_w - r.x)
			r.width = max_w - r.x;
		if (r.height > max_h - r.y)
			r.height = max_h - r.y;

		bcm7429_fb_flush_rect(info, r.x, r.y, r.width, r.height);
		return 0;
	}
	case BCM7429_FB_CACHE_SYNC: {
		struct bcm7429_fb_cache_sync s;

		if (copy_from_user(&s, argp, sizeof(s)))
			return -EFAULT;
		return bcm7429_fb_cache_sync_ioctl(par, &s);
	}
	case BCM7429_FB_BLIT_BATCH: {
		struct bcm7429_fb_blit_batch batch;

		if (copy_from_user(&batch, argp, sizeof(batch)))
			return -EFAULT;
		return bcm7429_fb_blit_batch_ioctl(par, &batch);
	}
	case BCM7429_FB_GET_CAPS: {
		struct bcm7429_fb_caps caps;

		memset(&caps, 0, sizeof(caps));
		caps.version = 1U;
		if (bcm7429_m2mc_ready()) {
			caps.caps |= BCM7429_FB_CAP_M2MC |
				     BCM7429_FB_CAP_COMPOSITE |
				     BCM7429_FB_CAP_SOLID_MASK_A8 |
				     BCM7429_FB_CAP_YUV_BLIT;
			if (IS_ENABLED(CONFIG_DMA_SHARED_BUFFER))
				caps.caps |= BCM7429_FB_CAP_DMABUF_BLIT;
		}
		if (par->map_mode == BCM7429_MAP_CACHED)
			caps.caps |= BCM7429_FB_CAP_CACHED_VRAM;
		caps.vram_size = (u32)par->vram_size;
		caps.front_size = info->fix.line_length * info->var.yres;
		caps.max_batch_ops = BCM7429_M2MC_MAX_BATCH;
		caps.cache_line_size = BCM7429_SCACHE_LINE_SZ;

		if (copy_to_user(argp, &caps, sizeof(caps)))
			return -EFAULT;
		return 0;
	}
	case BCM7429_FB_YUV_BLIT: {
		struct bcm7429_fb_yuv_blit req;

		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;
		return bcm7429_fb_yuv_blit_ioctl(par, &req);
	}
	case BCM7429_FB_DMABUF_BLIT: {
		struct bcm7429_fb_dmabuf_blit req;

		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;
		return bcm7429_fb_dmabuf_blit_ioctl(par, &req);
	}
	default:
		return -ENOTTY;
	}
}

/*
 * Flush dirty L1+L2 (BMIPS5000 inclusive ZSCM) cache lines after fbcon draw
 * ops and direct /dev/fb0 writes so GFD_0 DMA immediately scans them out.
 *
 * We use Linux's system-RAM fb helpers (sys_fillrect / sys_copyarea /
 * sys_imageblit / fb_sys_{read,write}) rather than cfb_* / fb_io_* because on
 * MIPS32 every fb_writel() / __raw_writel() inserts a hardware sync barrier
 * (iobarrier_rw()), which drops 1080p console fill/redraw to ~11 MB/s (~760ms
 * per screen). Our VRAM is normal cached DDR3 DRAM with explicit L2 flushes,
 * so plain word stores run ~50x faster.
 */
static ssize_t bcm7429_fb_write(struct fb_info *info, const char __user *buf,
				size_t count, loff_t *ppos)
{
	struct bcm7429_fb_par *par = info->par;
	unsigned long start = *ppos;
	ssize_t ret;

	ret = fb_sys_write(info, buf, count, ppos);
	if (ret > 0)
		bcm7429_fb_flush_range(par, start, (unsigned long)ret);
	return ret;
}

static void bcm7429_fb_fillrect(struct fb_info *info,
				const struct fb_fillrect *rect)
{
	sys_fillrect(info, rect);
	bcm7429_fb_flush_rect(info, rect->dx, rect->dy,
			      rect->width, rect->height);
}

static void bcm7429_fb_copyarea(struct fb_info *info,
				const struct fb_copyarea *area)
{
	sys_copyarea(info, area);
	bcm7429_fb_flush_rect(info, area->dx, area->dy,
			      area->width, area->height);
}

static void bcm7429_fb_imageblit(struct fb_info *info,
				 const struct fb_image *image)
{
	sys_imageblit(info, image);
	bcm7429_fb_flush_rect(info, image->dx, image->dy,
			      image->width, image->height);
}

static int bcm7429_fb_sync(struct fb_info *info)
{
	struct bcm7429_fb_par *par = info->par;

	bcm7429_fb_flush_range(par, 0, par->vram_size);
	return 0;
}

static const struct fb_ops bcm7429_fb_ops = {
	.owner		= THIS_MODULE,
	.fb_read	= fb_sys_read,
	.fb_write	= bcm7429_fb_write,
	.fb_fillrect	= bcm7429_fb_fillrect,
	.fb_copyarea	= bcm7429_fb_copyarea,
	.fb_imageblit	= bcm7429_fb_imageblit,
	.fb_sync	= bcm7429_fb_sync,
	.fb_mmap	= bcm7429_fb_mmap,
	.fb_open	= bcm7429_fb_open,
	.fb_release	= bcm7429_fb_release,
	.fb_ioctl	= bcm7429_fb_ioctl,
	.fb_setcolreg	= bcm7429_fb_setcolreg,
	.fb_check_var	= bcm7429_fb_check_var,
	.fb_set_par	= bcm7429_fb_set_par,
	.fb_pan_display	= bcm7429_fb_pan_display,
};

static int bcm7429_fb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mem_np;
	struct resource mem_res;
	struct fb_info *info;
	struct bcm7429_fb_par *par;
	struct bcm7429_fb_video_cfg init_cfg;
	bool init_1080p = true;
	unsigned long prot_cca;
	u32 i, pixels;
	u32 *fb32;
	int ret;

	mem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!mem_np)
		return dev_err_probe(dev, -ENODEV, "missing memory-region phandle\n");

	ret = of_address_to_resource(mem_np, 0, &mem_res);
	of_node_put(mem_np);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse memory-region\n");

	if (resource_size(&mem_res) < 0x00800000U + BCM7429_RUL_RSVD_SIZE)
		return dev_err_probe(dev, -EINVAL, "fb memory-region too small\n");

	if (mode_option && (!strncmp(mode_option, "720", 3) ||
			    !strncmp(mode_option, "1280", 4)))
		init_1080p = false;

	info = framebuffer_alloc(sizeof(*par), dev);
	if (!info)
		return -ENOMEM;

	par = info->par;
	par->dev = dev;
	dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	mutex_init(&par->mode_lock);
	mutex_init(&par->blit_lock);
	spin_lock_init(&par->rul_lock);
	INIT_DELAYED_WORK(&par->mmap_flush_work, bcm7429_mmap_flush_work_fn);

	par->fb_phys = mem_res.start;
	par->fb_total_size = resource_size(&mem_res);
	par->vram_size = par->fb_total_size - BCM7429_RUL_RSVD_SIZE;
	par->rul_phys = par->fb_phys + par->vram_size;
	par->is_1080p = init_1080p;
	par->map_mode = (map_mode_opt && !strcmp(map_mode_opt, "uc")) ?
			BCM7429_MAP_UC : BCM7429_MAP_CACHED;
#ifdef CONFIG_MIPS
	/* Cached mode uses CKSEG0ADDR() for L2 cache writeback (<512 MB PA) */
	if (par->map_mode == BCM7429_MAP_CACHED &&
	    par->fb_phys + par->vram_size > 0x20000000ULL) {
		dev_warn(dev, "fb_mem above 512MB KSEG0, falling back to uncached\n");
		par->map_mode = BCM7429_MAP_UC;
	}
#endif

	par->mmio = devm_ioremap(dev, BCM7429_RBUS_BASE, BCM7429_RBUS_SIZE);
	if (!par->mmio) {
		ret = -ENOMEM;
		goto err_release;
	}

	/* Keep RDC RUL uncached (CKSEG1) so DMA immediately observes writes */
	par->rul = devm_ioremap(dev, par->rul_phys, BCM7429_RUL_RSVD_SIZE);
	if (!par->rul) {
		ret = -ENOMEM;
		goto err_release;
	}

	/*
	 * Call ioremap_prot() with explicit CCA=3 (_CACHE_CACHABLE_NONCOHERENT)
	 * in cached mode (matching KSEG0 for coherent L2 writebacks) or CCA=2
	 * (_CACHE_UNCACHED) when map_mode=uc.
	 */
	prot_cca = bcm7429_cache_attr(par->map_mode);
	info->screen_base = ioremap_prot(par->fb_phys, par->vram_size, prot_cca);
	if (!info->screen_base) {
		dev_warn(dev, "ioremap_prot(cca=%lu) failed, falling back to uncached\n",
			 prot_cca);
		par->map_mode = BCM7429_MAP_UC;
		info->screen_base = ioremap(par->fb_phys, par->vram_size);
		if (!info->screen_base) {
			ret = -ENOMEM;
			goto err_release;
		}
	}
	info->screen_size = par->vram_size;

	/* Initialize VRAM to opaque black (0xff000000) and commit to DRAM */
	fb32 = (u32 *)info->screen_buffer;
	pixels = par->vram_size / 4;
	for (i = 0; i < pixels; i++)
		fb32[i] = 0xff000000U;
	bcm7429_fb_flush_range(par, 0, par->vram_size);

	info->flags = FBINFO_VIRTFB | FBINFO_HWACCEL_YPAN;
	if (par->map_mode == BCM7429_MAP_CACHED)
		info->flags |= FBINFO_READS_FAST;

	strscpy(info->fix.id, "bcm7429-fb", sizeof(info->fix.id));
	info->fix.type = FB_TYPE_PACKED_PIXELS;
	info->fix.visual = FB_VISUAL_TRUECOLOR;
	info->fix.xpanstep = 1;
	info->fix.ypanstep = 1;
	info->fix.accel = FB_ACCEL_NONE;
	info->fix.smem_start = par->fb_phys;
	info->fix.smem_len = par->vram_size;

	bcm7429_fill_var_rgb(&info->var, init_1080p, par->vram_size);
	info->fix.line_length = info->var.xres * 4U;

	info->fbops = &bcm7429_fb_ops;
	info->pseudo_palette = par->pseudo_palette;

	bcm7429_default_console_cfg(par, &init_cfg);
	bcm7429_hw_modeset(par, init_1080p, &init_cfg, (u32)par->fb_phys);

	platform_set_drvdata(pdev, info);
	ret = register_framebuffer(info);
	if (ret < 0)
		goto err_unmap;

	dev_info(dev,
		 "BCM7429 HDMI fb%d: %ux%u@60Hz (%ux%u virtual) PA=0x%08llx VA=%p map=%s(CCA=%u) linebuf=%u vscl=%u\n",
		 info->node, info->var.xres, info->var.yres,
		 info->var.xres_virtual, info->var.yres_virtual,
		 (unsigned long long)par->fb_phys, info->screen_base,
		 par->map_mode == BCM7429_MAP_CACHED ? "cached" : "uc",
#ifdef CONFIG_MIPS
		 (unsigned int)(bcm7429_cache_attr(par->map_mode) >> _CACHE_SHIFT),
#else
		 0U,
#endif
		 par->max_linebuf_w, par->has_vscl ? 1U : 0U);
	return 0;

err_unmap:
	cancel_delayed_work_sync(&par->mmap_flush_work);
	iounmap(info->screen_base);
err_release:
	framebuffer_release(info);
	return ret;
}

static void bcm7429_fb_remove(struct platform_device *pdev)
{
	struct fb_info *info = platform_get_drvdata(pdev);

	if (info) {
		struct bcm7429_fb_par *par = info->par;

		WRITE_ONCE(par->mmap_active, false);
		cancel_delayed_work_sync(&par->mmap_flush_work);
		unregister_framebuffer(info);
		kfree(par->m2mc_pkts);
		kfree(par->m2mc_ops);
		if (info->screen_base)
			iounmap(info->screen_base);
		framebuffer_release(info);
	}
}

static const struct of_device_id bcm7429_fb_of_match[] = {
	{ .compatible = "brcm,bcm7429-fb" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm7429_fb_of_match);

static struct platform_driver bcm7429_fb_driver = {
	.probe		= bcm7429_fb_probe,
	.remove		= bcm7429_fb_remove,
	.driver		= {
		.name		= "bcm7429-fb",
		.of_match_table	= bcm7429_fb_of_match,
	},
};
module_platform_driver(bcm7429_fb_driver);

MODULE_DESCRIPTION("Broadcom BCM7429 HDMI / BVN GFD_0 Framebuffer Driver (WC + YUYV + HW Scaler)");
MODULE_LICENSE("GPL");
