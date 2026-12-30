/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Broadcom BCM7429B0 AVD0/SVD0 V4L2 M2M Stateful Multi-Codec Hardware Decoder
 * (H.264, MPEG-1/2, MPEG-4 Part 2, VC-1 AP, VP8, H.263)
 *
 * Pure open-source kernel driver for Broadcom BCM7429B0 (BMIPS5000, MIPS32 LE).
 * Zero dependency on proprietary bcmdriver.ko, nxserver, libnexus.so, or XPT
 * TS demux microcode.
 */

#ifndef _BCM7429_AVD_H_
#define _BCM7429_AVD_H_

#include <linux/completion.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#define BCM7429_AVD_DRV_NAME		"bcm7429-avd"

/* Resolution limits supported by BCM7429B0 AVD0/SVD0 (H.264 High L4.1) */
#define AVD_MIN_WIDTH			64U
#define AVD_MAX_WIDTH			1920U
#define AVD_MIN_HEIGHT			64U
#define AVD_MAX_HEIGHT			1088U
#define AVD_DEFAULT_WIDTH		1920U
#define AVD_DEFAULT_HEIGHT		1080U
#define AVD_DEFAULT_SRC_SIZE		(1024U * 1024U)
#define AVD_MAX_SRC_SIZE		(2U * 1024U * 1024U)
#define AVD_MIN_CAPTURE_BUFS		4U

/* Minimum required avd_mem carveout size (64 MB @ 0x0c000000) */
#define AVD_MIN_MEM_SIZE		0x03400000U

/*
 * Static layout inside avd_mem (offsets relative to dev->mem_pa).
 * Verified bit-exact on BCM7429B0 silicon across 320p..1080p High L4.1 I+P+B.
 */
#define AVD_FW_OFF			0x00000000U
#define AVD_FW_SIZE			0x00180000U
#define AVD_OUTER_OFF			0x00000000U
#define AVD_OUTER_CODE			0x00070000U
#define AVD_OUTER_SZ			0x00090000U
#define AVD_INNER_OFF			0x00090000U
#define AVD_INNER_CODE			0x0007d000U
#define AVD_INNER_SZ			0x0009d000U
#define AVD_BASE_OFF			0x0012d000U
#define AVD_BASE_CODE			0x00020000U
#define AVD_BASE_SZ			0x00053000U
#define AVD_MBOX_OFF			(AVD_OUTER_OFF + AVD_OUTER_CODE)

#define AVD_CDB_OFF			0x00200000U
#define AVD_CDB_SZ			0x00100000U /* 1 MB circular ES ring (256B aligned) */
#define AVD_ITB_OFF			0x00300000U
#define AVD_ITB_SZ			0x00040000U /* 256 KB circular 16B ITB ring (128B aligned) */

#define AVD_GEN_MEM_OFF			0x00400000U
#define AVD_GEN_MEM_SZ			0x00047d40U
#define AVD_DIR_MEM_OFF			0x00480000U
#define AVD_DIR_MEM_SZ			0x0017ff80U /* 0x180000 - 128 per BXVD_OpenChannel */
#define AVD_CAB_BIN_OFF			0x00600000U
#define AVD_CAB_BIN_SZ			0x004f8100U
#define AVD_CAB_WL_OFF			0x00d00000U
#define AVD_CAB_WL_SZ			0x00020080U
#define AVD_DBGLOG_OFF			0x00f00000U
#define AVD_DBGLOG_SZ			0x00010000U
#define AVD_PIC_POOL_OFF		0x01000000U
#define AVD_PIC_ATOM_SZ			0x00320000U /* BXVD_P_GetBufferAtomSize_RevE0(sw=1,sm=1,HD) */
#define AVD_PIC_ATOM_CNT		10U         /* 10 x 0x320000 = 31.25 MB */
#define AVD_CAB_MISC_OFF		0x03000000U /* 3 MB Direct-Mode (DM) for 1080p High L4.1 */
#define AVD_CAB_MISC_SZ			0x00300000U

/* M2MC 2D hardware destriping packet + fallback staging regions inside avd_mem */
#define AVD_M2MC_PKT_OFF		0x03300000U /* 64 KB uncached pkt list + dummy CLUT */
#define AVD_M2MC_DUMMY_OFF		0x03301000U /* 4 KB dummy CLUT / scratch page */
#define AVD_M2MC_STAGE_OFF		0x03400000U /* 4.5 MB fallback staging for non-contig dst */
#define AVD_M2MC_STAGE_SZ		0x00480000U

/* Physical register bases (for ARC GISB config & shared CLKGEN/SUN fallback) */
#define BCM7429_BREG_PHYS_BASE		0x10000000U
#define BCM7429_SUN_PHYS_BASE		0x10404000U
#define BCM7429_SUN_SPAN		0x0000051cU
#define BCM7429_CLKGEN_PHYS_BASE	0x10420000U
#define BCM7429_CLKGEN_SPAN		0x00001000U

/* SUN_TOP_CTRL soft-reset registers */
#define SUN_SW_INIT_0_SET		0x0318U
#define SUN_SW_INIT_0_CLEAR		0x031cU
#define SUN_SW_INIT_SVD0_BIT		0x00001000U

/* CLKGEN SVD0 & GFX/M2MC clock gates */
#define CLKGEN_GFX_M2MC_CLKS		0x0340U
#define CLKGEN_GFX_M2MC_SRAM		0x0358U
#define CLKGEN_SVD0_PM_CTRL		0x0478U
#define CLKGEN_SVD0_CLKS		0x046cU

/* M2MC 2D Blitter + GFX_L2 + GFX_RGR offsets relative to 0x10460000 */
#define M2MC_REVISION			0x0000U
#define M2MC_LIST_CTRL			0x000cU
#define M2MC_LIST_STATUS		0x0010U
#define M2MC_LIST_FIRST_PKT		0x0014U
#define M2MC_LIST_CURR_PKT		0x0018U
#define M2MC_BLIT_STATUS		0x001cU
#define M2MC_SW_RESET_WAIT		0x02b8U
#define M2MC_GFX_L2_STATUS		0x3000U
#define M2MC_GFX_L2_CLEAR		0x3008U
#define M2MC_GFX_L2_MASK_SET		0x3010U
#define M2MC_GFX_L2_MASK_CLEAR		0x3014U
#define M2MC_GFX_L2_M2MC_BIT		BIT(0)
#define M2MC_GFX_RGR_SW_RESET_0		0x4008U

/* AVD0 / SVD0 register offsets relative to 0x10000000 */
#define AVD_INTR2_CPU_STATUS		0x00000e00U
#define AVD_INTR2_CPU_SET		0x00000e04U
#define AVD_INTR2_CPU_CLEAR		0x00000e08U
#define AVD_INTR2_CPU_MASK_STATUS	0x00000e0cU
#define AVD_INTR2_CPU_MASK_SET		0x00000e10U
#define AVD_INTR2_CPU_MASK_CLEAR	0x00000e14U
#define AVD_INTR2_MBX_BIT		BIT(2)

#define AVD_MBX_HOST_TO_FW		0x00000f80U
#define AVD_MBX_FW_TO_HOST		0x00000f84U
#define AVD_OLP_CODE_BASE		0x00000f8cU
#define AVD_FW_BOOT_STATUS		0x00000f9cU
#define AVD_FW_EXTRA_CFG		0x00000facU
#define AVD_OLP_CODE_LIMIT		0x00000fb4U
#define AVD_OLP_GISB_BASE		0x00000fb8U

#define AVD_ILP_CODE_BASE		0x00000f0cU
#define AVD_ILP_CODE_LIMIT		0x00000f34U
#define AVD_ILP_GISB_BASE		0x00000f38U

#define AVD_BLD_CODE_BASE		0x00100f0cU
#define AVD_BLD_CODE_LIMIT		0x00100f34U
#define AVD_BLD_GISB_BASE		0x00100f38U

#define AVD_CORE_REV_ID			0x00060010U
#define AVD_CORE_SVD_FLAG		BIT(24)
#define AVD_GISB_BRIDGE_CTRL		0x00060014U
#define AVD_HIM_ADDR			0x00060070U
#define AVD_HIM_DATA			0x00060078U
#define AVD_BUS_QUIESCE			0x00060080U
#define AVD_PCACHE_MODE			0x00062000U

#define AVD_ILP_STRIPE_H		0x00040818U
#define AVD_ILP_STRIPE_W		0x00040980U
#define AVD_BLD_STRIPE_H		0x00140818U
#define AVD_BLD_STRIPE_W		0x00140980U

#define AVD_OLP_CTRL			0x00051010U
#define AVD_OLP_PC			0x00055018U
#define AVD_OLP_DEBUG			0x00055028U
#define AVD_ILP_CTRL			0x00041010U
#define AVD_ILP_PC			0x00045018U
#define AVD_ILP_DEBUG			0x00045028U
#define AVD_BLD_CTRL			0x00141010U
#define AVD_BLD_PC			0x00145018U
#define AVD_BLD_DEBUG			0x00145028U

#define AVD_ARC_CLOCK_HZ		426000000U
#define AVD_FW_BOOT_READY_VAL		9U
#define AVD_MBOX_WORDS			63U

/* Host-to-ARC Mailbox Opcodes (HIM API v5) */
#define AVD_CMD_INIT			0x73760001U
#define AVD_CMD_DEC_CHANNEL_OPEN	0x73760002U
#define AVD_CMD_DEC_CHANNEL_CLOSE	0x73760003U
#define AVD_CMD_DEC_CHANNEL_START	0x73760005U
#define AVD_CMD_DEC_CHANNEL_STOP	0x73760006U
#define AVD_CMD_DBG_LOG_CONTROL		0x73760008U

/* AVD0/SVD0 DEC_CHANNEL_START protocol enum (live-verified on BCM7429B0) */
#define AVD_PROTO_H264			0U
#define AVD_PROTO_MPEG2			1U
#define AVD_PROTO_H263			3U
#define AVD_PROTO_VC1_AP		4U
#define AVD_PROTO_MPEG1			5U
#define AVD_PROTO_MPEG4			8U
#define AVD_PROTO_VP8			16U

/* XPT_RAVE_CX0 register offsets relative to 0x10220000 */
#define RAVE_CX0_CDB_WRITE		0x0000U
#define RAVE_CX0_CDB_READ		0x0004U
#define RAVE_CX0_CDB_BASE		0x0008U
#define RAVE_CX0_CDB_END		0x000cU
#define RAVE_CX0_CDB_VALID		0x0010U
#define RAVE_CX0_CDB_WRAP		0x0014U
#define RAVE_CX0_CDB_THRESH		0x0020U
#define RAVE_CX0_ITB_WRITE		0x0024U
#define RAVE_CX0_ITB_READ		0x0028U
#define RAVE_CX0_ITB_BASE		0x002cU
#define RAVE_CX0_ITB_END		0x0030U
#define RAVE_CX0_ITB_VALID		0x0034U
#define RAVE_CX0_ITB_WRAP		0x0038U
#define RAVE_CX0_ITB_CFG		0x0070U
#define RAVE_CX0_STRIDE			0x0120U
#define RAVE_CX_OVFL_CLEAR		0x34c8U

/* PPB flags */
#define AVD_PPB_FLAG_INTERLACED		BIT(0)
#define AVD_PPB_FLAG_PTS_VALID		BIT(5)
#define AVD_PPB_H264_CROP_VALID		BIT(1)
#define AVD_PPB_EXT0_LAST_PIC		BIT(0)

/* Timestamp tracking across B-frame reordering */
#define AVD_TS_RING_SIZE		256U
#define AVD_TS_RING_MASK		(AVD_TS_RING_SIZE - 1U)

struct bcm7429_avd_ts_entry {
	u32 tag;
	u64 timestamp;
	struct v4l2_timecode timecode;
	u32 flags;
};

struct bcm7429_avd_ctx;

struct bcm7429_avd_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct video_device *vfd;
	struct v4l2_m2m_dev *m2m_dev;

	/* MMIO regions */
	void __iomem *avd_mmio;
	void __iomem *rave_mmio;
	void __iomem *m2mc_mmio;
	void __iomem *clk_mmio;
	struct regmap *sun_regmap;
	void __iomem *sun_mmio;
	phys_addr_t rave_phys;

	/* Reserved contiguous avd_mem carveout (64 MB @ 0x0c000000) */
	phys_addr_t mem_pa;
	resource_size_t mem_size;
	void *mem_cached;	/* KSEG0 cached mapping (CDB/ITB writes, NV12 reads) */
	void __iomem *mem_uc;	/* KSEG1 uncached mapping (FW ELFs, MBOX, DQ/RQ, PPBs) */

	/* Hardware IRQs (SVD0_0_CPU_INTR & GFX_L2 M2MC) */
	int irq;
	int m2mc_irq;
	struct completion mbx_done;
	struct completion m2mc_done;
	bool m2mc_ready;

	/* Locking: dev_mutex -> (cancel_delayed_work_sync) -> hw_lock */
	struct mutex dev_mutex;
	struct mutex hw_lock;

	/* Hardware firmware & channel state (protected by hw_lock) */
	bool is_svd;
	bool fw_booted;
	bool ch_opened;
	bool ch_started;
	struct bcm7429_avd_ctx *active_ctx;

	/* HIM queue pointers returned by DEC_CHANNEL_OPEN */
	u32 dq_pa;
	u32 rq_pa;
	u32 him_dq_rd;
	u32 him_dq_wr;
	u32 him_rq_rd;
	u32 him_rq_wr;
	u32 him_err_cnt;

	/* Circular RAVE CDB/ITB producer state */
	u32 cdb_wr;
	u32 itb_wr;
	bool cdb_wrapped;
	bool itb_wrapped;

	/* Dedicated async decode worker */
	struct workqueue_struct *wq;
	struct delayed_work worker;
};

struct bcm7429_avd_ctx {
	struct v4l2_fh fh;
	struct bcm7429_avd_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;

	/* Negotiated V4L2 formats (single-memory-plane MPLANE) */
	struct v4l2_pix_format_mplane out_fmt;
	struct v4l2_pix_format_mplane cap_fmt;
	struct v4l2_rect compose;
	u32 avd_proto;

	/* Active stream parameters discovered from decoded PPBs */
	u32 src_disp_w;
	u32 src_disp_h;
	u32 src_crop_x;
	u32 src_crop_y;
	bool drc_pending;

	/* Partial consumption offset into head OUTPUT buffer */
	size_t cur_src_off;
	bool cur_src_pts_emitted;

	/* 1-deep peeked PPB from DeliveryQueue (held during DRC or when no cap buf) */
	u32 pending_ppb_pa;

	/* EOS / drain & stop state */
	bool draining;
	bool eos_fed;
	bool eos_sent;
	bool saw_last_pic;
	bool stopping;
	unsigned long eos_fed_jiffies;
	unsigned long last_frame_jiffies;

	/* Sequence counters */
	u32 out_seq;
	u32 cap_seq;
	u64 frames_in_flight;

	/* PTS tag ring + fallback FIFO for B-frame timestamp preservation */
	u32 next_pts_tag;
	struct bcm7429_avd_ts_entry ts_ring[AVD_TS_RING_SIZE];
	struct bcm7429_avd_ts_entry ts_fifo[AVD_TS_RING_SIZE];
	u32 ts_fifo_rd;
	u32 ts_fifo_wr;
};

/* Inline hardware register helpers */
static inline u32 avd_rd(struct bcm7429_avd_dev *dev, u32 off)
{
	return __raw_readl(dev->avd_mmio + off);
}

static inline void avd_wr(struct bcm7429_avd_dev *dev, u32 off, u32 val)
{
	__raw_writel(val, dev->avd_mmio + off);
	wmb();
}

static inline u32 rave_rd(struct bcm7429_avd_dev *dev, u32 off)
{
	return __raw_readl(dev->rave_mmio + off);
}

static inline void rave_wr(struct bcm7429_avd_dev *dev, u32 off, u32 val)
{
	__raw_writel(val, dev->rave_mmio + off);
	wmb();
}

/* bcm7429_avd_hw.c interface */
irqreturn_t bcm7429_avd_isr(int irq, void *priv);
irqreturn_t bcm7429_avd_m2mc_isr(int irq, void *priv);
void bcm7429_avd_m2mc_init(struct bcm7429_avd_dev *dev);
int bcm7429_avd_hw_ensure_booted(struct bcm7429_avd_dev *dev);
int bcm7429_avd_hw_open_channel(struct bcm7429_avd_dev *dev);
int bcm7429_avd_hw_start_channel(struct bcm7429_avd_dev *dev, u32 avd_proto);
void bcm7429_avd_hw_stop_channel(struct bcm7429_avd_dev *dev);
void bcm7429_avd_hw_close_channel(struct bcm7429_avd_dev *dev);
void bcm7429_avd_hw_reset_rave(struct bcm7429_avd_dev *dev);

int bcm7429_avd_rave_feed_buf(struct bcm7429_avd_dev *dev,
			      struct bcm7429_avd_ctx *ctx,
			      const u8 *buf, size_t len,
			      struct vb2_v4l2_buffer *vbuf);
int bcm7429_avd_rave_feed_eos(struct bcm7429_avd_dev *dev,
			      struct bcm7429_avd_ctx *ctx);
bool bcm7429_avd_rave_itb_caught_up(struct bcm7429_avd_dev *dev);

bool bcm7429_avd_dq_pop(struct bcm7429_avd_dev *dev, u32 *out_ppb_pa);
void bcm7429_avd_rq_push(struct bcm7429_avd_dev *dev, u32 ppb_pa);
void bcm7429_avd_drain_and_release_dq(struct bcm7429_avd_dev *dev);

void __iomem *bcm7429_avd_pa_to_uc(struct bcm7429_avd_dev *dev, u32 pa);
void *bcm7429_avd_pa_to_cached(struct bcm7429_avd_dev *dev, u32 pa);
void bcm7429_avd_cache_inv(struct bcm7429_avd_dev *dev, u32 pa, u32 size);
void bcm7429_avd_cache_wback(struct bcm7429_avd_dev *dev, u32 pa, u32 size);

void bcm7429_avd_detile_frame(struct bcm7429_avd_dev *dev,
			      u32 luma_pa, u32 chroma_pa,
			      u32 luma_sh, u32 chroma_sh,
			      u32 crop_x, u32 crop_y,
			      u32 out_w, u32 out_h,
			      u32 pixfmt, u8 *dst, dma_addr_t dst_pa,
			      u32 dst_bpl, u32 dst_size);

#endif /* _BCM7429_AVD_H_ */
