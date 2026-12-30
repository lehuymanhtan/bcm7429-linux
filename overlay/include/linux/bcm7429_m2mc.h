/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Broadcom BCM7429B0 M2MC (Memory-to-Memory Compositor) 2D Hardware Engine
 *
 * Shared kernel arbiter for the BCM7429 M2MC 2D blitter block (0x10460000,
 * GFX_L2 hwirq 19). Used concurrently by:
 *   - bcm7429-avd (128-byte striped NV12/YUV420/YUYV hardware video destriping)
 *   - bcm7429_fb  (Xorg EXA 2D hardware acceleration: Solid, Copy, Composite)
 */

#ifndef _LINUX_BCM7429_M2MC_H
#define _LINUX_BCM7429_M2MC_H

#include <linux/types.h>

#define BCM7429_M2MC_MAX_BATCH		64U
#define BCM7429_M2MC_PKT_GRP_ALL	0x7ff2U
#define BCM7429_M2MC_PKT_STRIDE		512U

/* M2MC hardware packet descriptor body (107 dwords = 428 bytes, Groups 14..4 + 1) */
struct bcm7429_m2mc_state {
	/* Group 14 (13w): 0x104..0x134 */
	u32 src_feeder_enable;
	u32 src_addr_0;
	u32 src_stride_0;
	u32 src_addr_1;
	u32 src_stride_1;
	u32 src_fmt_def1;
	u32 src_fmt_def2;
	u32 src_fmt_def3;
	u32 src1_fmt_def1;
	u32 src1_fmt_def2;
	u32 src1_fmt_def3;
	u32 src_w_alpha;
	u32 src_const_color;
	/* Group 13 (10w): 0x138..0x15c */
	u32 dst_feeder_enable;
	u32 dst_addr_0;
	u32 dst_stride_0;
	u32 dst_addr_1;
	u32 dst_stride_1;
	u32 dst_fmt_def1;
	u32 dst_fmt_def2;
	u32 dst_fmt_def3;
	u32 dst_w_alpha;
	u32 dst_const_color;
	/* Group 12 (8w): 0x160..0x17c */
	u32 out_feeder_enable;
	u32 out_addr_0;
	u32 out_stride_0;
	u32 out_addr_1;
	u32 out_stride_1;
	u32 out_fmt_def1;
	u32 out_fmt_def2;
	u32 out_fmt_def3;
	/* Group 11 (17w): 0x180..0x1c0 */
	u32 blit_header;
	u32 blit_src_tl;
	u32 blit_src_sz;
	u32 blit_src_tl_1;
	u32 blit_src_sz_1;
	u32 blit_stripe_hw_0;
	u32 blit_stripe_hw_1;
	u32 blit_dst_tl;
	u32 blit_dst_sz;
	u32 blit_out_tl;
	u32 blit_out_sz;
	u32 blit_in_stripe_w;
	u32 blit_in_stripe_w_1;
	u32 blit_out_stripe_w;
	u32 blit_stripe_ovl;
	u32 blit_stripe_ovl_1;
	u32 blit_ctrl;
	/* Group 10 (13w): 0x1c4..0x1f4 */
	u32 scaler_ctrl;
	u32 h_avg_cnt;
	u32 h_avg_coeff;
	u32 v_avg_cnt;
	u32 v_avg_coeff;
	u32 h_init_phase;
	u32 h_step;
	u32 h1_init_phase;
	u32 h1_step;
	u32 v_init_phase;
	u32 v_step;
	u32 v1_init_phase;
	u32 v1_step;
	/* Group 9 (4w): 0x1f8..0x204 */
	u32 blend_color_op;
	u32 blend_alpha_op;
	u32 blend_const_color;
	u32 blend_ckey_action;
	/* Group 8 (5w): 0x208..0x218 */
	u32 rop_op;
	u32 rop_pat_top;
	u32 rop_pat_bot;
	u32 rop_pat_col0;
	u32 rop_pat_col1;
	/* Group 7 (5w): 0x21c..0x22c */
	u32 src_ckey[5];
	/* Group 6 (5w): 0x230..0x240 */
	u32 dst_ckey[5];
	/* Group 5 (16w): 0x244..0x280 */
	u32 filter[16];
	/* Group 4 (12w): 0x284..0x2b0 */
	u32 cmatrix[12];
	/* Group 1 (1w): 0x400 */
	u32 clut_addr;
};

/* M2MC BLIT_CTRL (0x1c0) scan-direction and striping flags */
#define M2MC_BLIT_CTRL_SRC_H_REV	BIT(0)
#define M2MC_BLIT_CTRL_SRC_V_REV	BIT(1)
#define M2MC_BLIT_CTRL_DST_H_REV	BIT(2)
#define M2MC_BLIT_CTRL_DST_V_REV	BIT(3)
#define M2MC_BLIT_CTRL_OUT_H_REV	BIT(4)
#define M2MC_BLIT_CTRL_OUT_V_REV	BIT(5)
#define M2MC_BLIT_CTRL_STRIPE_EN	BIT(16)
#define M2MC_BLIT_CTRL_FAST_FILL	BIT(17)

/*
 * M2MC 5-bit blend factor encodings for BLEND_COLOR_OP / BLEND_ALPHA_OP:
 *   result = (a * b) [+/-] (c * d) [+/-] e
 * Bit layout: a[4:0], b[9:5], c[14:10], d[19:15], sub_cd[20], e[25:21], sub_e[26]
 */
#define M2MC_BF_ZERO			0x00U
#define M2MC_BF_SRC_COLOR		0x01U
#define M2MC_BF_DST_COLOR		0x02U
#define M2MC_BF_CONST_COLOR		0x03U
#define M2MC_BF_HALF			0x04U
#define M2MC_BF_SRC_ALPHA		0x05U
#define M2MC_BF_DST_ALPHA		0x06U
#define M2MC_BF_CONST_ALPHA		0x07U
#define M2MC_BF_ONE			0x10U
#define M2MC_BF_INV_SRC_COLOR		0x11U
#define M2MC_BF_INV_DST_COLOR		0x12U
#define M2MC_BF_INV_CONST_COLOR		0x13U
#define M2MC_BF_INV_SRC_ALPHA		0x15U
#define M2MC_BF_INV_DST_ALPHA		0x16U
#define M2MC_BF_INV_CONST_ALPHA		0x17U

#define M2MC_BLEND_OP(a, b, sub_cd, c, d, sub_e, e) \
	(((a) & 0x1fU) | (((b) & 0x1fU) << 5) | \
	 (((c) & 0x1fU) << 10) | (((d) & 0x1fU) << 15) | \
	 (((sub_cd) & 1U) << 20) | (((e) & 0x1fU) << 21) | \
	 (((sub_e) & 1U) << 26))

#if IS_ENABLED(CONFIG_BCM7429_M2MC)
bool bcm7429_m2mc_ready(void);
u32 bcm7429_m2mc_dummy_pa(void);
void bcm7429_m2mc_state_init(struct bcm7429_m2mc_state *st);
int bcm7429_m2mc_submit_packets(const struct bcm7429_m2mc_state *pkts,
				unsigned int count);
#else
static inline bool bcm7429_m2mc_ready(void)
{
	return false;
}

static inline u32 bcm7429_m2mc_dummy_pa(void)
{
	return 0;
}

static inline void bcm7429_m2mc_state_init(struct bcm7429_m2mc_state *st)
{
}

static inline int bcm7429_m2mc_submit_packets(const struct bcm7429_m2mc_state *pkts,
					      unsigned int count)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_BCM7429_M2MC_H */
