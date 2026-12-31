// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM7429B0 M2MC (Memory-to-Memory Compositor) 2D Hardware Engine
 *
 * Pure open-source shared kernel arbiter for the BCM7429 M2MC 2D blitter block
 * (0x10460000, GFX_L2_CPU_STATUS 0x10463000 bit 0, bcm7038-l1 hwirq 19).
 *
 * Serializes access across bcm7429-avd (128B striped video destriping) and
 * bcm7429_fb (Xorg EXA 2D hardware acceleration) using a single 64 KB
 * uncached coherent DMA packet ring (up to 64 chained hardware descriptors per
 * submission, 1 completion IRQ per batch).
 */

#include <linux/bcm7429_m2mc.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#define BCM7429_CLKGEN_PHYS_BASE	0x10420000U
#define BCM7429_CLKGEN_SPAN		0x00001000U
#define CLKGEN_GFX_M2MC_CLKS		0x0340U
#define CLKGEN_GFX_M2MC_SRAM		0x0358U

#define BCM7429_GFX_L2_PHYS_BASE	0x10463000U
#define BCM7429_GFX_L2_SPAN		0x00000100U
#define BCM7429_GFX_RGR_PHYS_BASE	0x10464000U
#define BCM7429_GFX_RGR_SPAN		0x00000100U

/* M2MC offsets relative to 0x10460000 */
#define M2MC_REVISION			0x0000U
#define M2MC_LIST_CTRL			0x000cU
#define M2MC_LIST_STATUS		0x0010U
#define M2MC_LIST_FIRST_PKT		0x0014U
#define M2MC_LIST_CURR_PKT		0x0018U
#define M2MC_BLIT_STATUS		0x001cU
#define M2MC_SW_RESET_WAIT		0x02b8U

/* GFX_L2 offsets relative to 0x10463000 */
#define GFX_L2_STATUS			0x0000U
#define GFX_L2_CLEAR			0x0008U
#define GFX_L2_MASK_SET			0x0010U
#define GFX_L2_MASK_CLEAR		0x0014U
#define GFX_L2_M2MC_BIT			BIT(0)

/* GFX_RGR offsets relative to 0x10464000 (bit 0 = V3D, bit 1 = M2MC) */
#define GFX_RGR_SW_RESET_0		0x0008U
#define GFX_RGR_SW_RESET_M2MC		BIT(1)

/* 64 KB coherent DMA pool: 64 x 512 B packet slots + 4 KB dummy CLUT/scratch */
#define M2MC_DMA_POOL_SIZE		(64U * 1024U)
#define M2MC_DUMMY_OFF			(60U * 1024U)

struct bcm7429_m2mc_dev {
	struct device *dev;
	void __iomem *mmio;
	void __iomem *l2_mmio;
	void __iomem *rgr_mmio;
	void __iomem *clk_mmio;
	int irq;

	void *pkt_cpu;
	dma_addr_t pkt_dma;
	u32 dummy_pa;

	struct mutex hw_lock;
	struct completion done;
	bool ready;
};

static struct bcm7429_m2mc_dev *g_m2mc;

static inline u32 m2mc_rd(struct bcm7429_m2mc_dev *m2mc, u32 off)
{
	return __raw_readl(m2mc->mmio + off);
}

static inline void m2mc_wr(struct bcm7429_m2mc_dev *m2mc, u32 off, u32 val)
{
	__raw_writel(val, m2mc->mmio + off);
	wmb();
}

static inline u32 gfx_l2_rd(struct bcm7429_m2mc_dev *m2mc, u32 off)
{
	return __raw_readl(m2mc->l2_mmio + off);
}

static inline void gfx_l2_wr(struct bcm7429_m2mc_dev *m2mc, u32 off, u32 val)
{
	__raw_writel(val, m2mc->l2_mmio + off);
	wmb();
}

static void m2mc_rgr_reset_pulse(struct bcm7429_m2mc_dev *m2mc)
{
	u32 v = __raw_readl(m2mc->rgr_mmio + GFX_RGR_SW_RESET_0);

	__raw_writel(v | GFX_RGR_SW_RESET_M2MC,
		     m2mc->rgr_mmio + GFX_RGR_SW_RESET_0);
	wmb();
	__raw_writel(v & ~GFX_RGR_SW_RESET_M2MC,
		     m2mc->rgr_mmio + GFX_RGR_SW_RESET_0);
	wmb();
}

static void m2mc_hw_reset(struct bcm7429_m2mc_dev *m2mc)
{
	int i;

	m2mc_rgr_reset_pulse(m2mc);
	m2mc_wr(m2mc, M2MC_SW_RESET_WAIT, 1U);
	for (i = 0; i < 10000; i++) {
		if (m2mc_rd(m2mc, M2MC_BLIT_STATUS) == 0U)
			break;
		udelay(1);
	}
	m2mc_rgr_reset_pulse(m2mc);
	gfx_l2_wr(m2mc, GFX_L2_CLEAR, GFX_L2_M2MC_BIT);
}

static irqreturn_t bcm7429_m2mc_isr(int irq, void *priv)
{
	struct bcm7429_m2mc_dev *m2mc = priv;
	u32 stat;

	if (!m2mc->mmio || !m2mc->l2_mmio)
		return IRQ_NONE;

	stat = gfx_l2_rd(m2mc, GFX_L2_STATUS);
	if (!(stat & GFX_L2_M2MC_BIT))
		return IRQ_NONE;

	gfx_l2_wr(m2mc, GFX_L2_CLEAR, GFX_L2_M2MC_BIT);
	if (m2mc_rd(m2mc, M2MC_LIST_STATUS) & 2U)
		complete(&m2mc->done);

	return IRQ_HANDLED;
}

bool bcm7429_m2mc_ready(void)
{
	struct bcm7429_m2mc_dev *m2mc = READ_ONCE(g_m2mc);

	return m2mc && READ_ONCE(m2mc->ready);
}
EXPORT_SYMBOL_GPL(bcm7429_m2mc_ready);

u32 bcm7429_m2mc_dummy_pa(void)
{
	struct bcm7429_m2mc_dev *m2mc = READ_ONCE(g_m2mc);

	return m2mc ? m2mc->dummy_pa : 0U;
}
EXPORT_SYMBOL_GPL(bcm7429_m2mc_dummy_pa);

void bcm7429_m2mc_state_init(struct bcm7429_m2mc_state *st)
{
	u32 dummy_pa = bcm7429_m2mc_dummy_pa();
	int i;

	memset(st, 0, sizeof(*st));
	st->src_feeder_enable = 1U;
	st->src_addr_0 = dummy_pa;
	st->src_fmt_def1 = 0x00051000U;
	st->src_fmt_def3 = 0x00211e00U;
	st->src1_fmt_def3 = 0x00211e00U;
	st->src_w_alpha = 0x00ff00ffU;
	st->src_const_color = 0xff000000U;

	st->dst_fmt_def3 = 0x00001e00U;

	st->out_feeder_enable = 1U;
	st->out_addr_0 = dummy_pa;
	st->out_stride_0 = 4U;
	st->out_fmt_def1 = 0x00008888U;
	st->out_fmt_def2 = 0x18100800U;

	st->blend_color_op = M2MC_BLEND_OP(M2MC_BF_SRC_COLOR, M2MC_BF_ONE,
					   0, 0, 0, 0, 0); /* 0x00000201 */
	st->blend_alpha_op = M2MC_BLEND_OP(M2MC_BF_SRC_ALPHA, M2MC_BF_ONE,
					   0, 0, 0, 0, 0); /* 0x00000205 */
	st->blend_ckey_action = 0x000000faU;
	st->rop_op = 0x000000ccU;

	/* Bilinear filter coeffs: [0, 0x400, 0, 0x200] x 4 */
	for (i = 0; i < 4; i++) {
		st->filter[i * 4 + 0] = 0x00000000U;
		st->filter[i * 4 + 1] = 0x00000400U;
		st->filter[i * 4 + 2] = 0x00000000U;
		st->filter[i * 4 + 3] = 0x00000200U;
	}

	st->clut_addr = dummy_pa;
}
EXPORT_SYMBOL_GPL(bcm7429_m2mc_state_init);

static void m2mc_emit_slot(struct bcm7429_m2mc_dev *m2mc, unsigned int slot,
			   const struct bcm7429_m2mc_state *st, u32 next_pa)
{
	u32 *p = (u32 *)((u8 *)m2mc->pkt_cpu + slot * BCM7429_M2MC_PKT_STRIDE);
	const u32 *src = (const u32 *)st;
	unsigned int i;

	WRITE_ONCE(p[0], next_pa);
	WRITE_ONCE(p[1], BCM7429_M2MC_PKT_GRP_ALL);
	for (i = 0; i < sizeof(*st) / sizeof(u32); i++)
		WRITE_ONCE(p[2 + i], src[i]);
}

int bcm7429_m2mc_submit_packets(const struct bcm7429_m2mc_state *pkts,
				unsigned int count)
{
	struct bcm7429_m2mc_dev *m2mc = READ_ONCE(g_m2mc);
	unsigned long deadline;
	u32 base_pa;
	unsigned int i;
	int ret = 0;

	if (!m2mc || !READ_ONCE(m2mc->ready))
		return -ENODEV;
	if (!pkts || !count || count > BCM7429_M2MC_MAX_BATCH)
		return -EINVAL;

	BUILD_BUG_ON(sizeof(struct bcm7429_m2mc_state) + 8U >
		     BCM7429_M2MC_PKT_STRIDE);

	mutex_lock(&m2mc->hw_lock);
	if (!m2mc->ready) {
		ret = -ENODEV;
		goto out_unlock;
	}

	base_pa = (u32)m2mc->pkt_dma;
	for (i = 0; i < count; i++) {
		u32 next_pa = (i + 1U < count) ?
			      (base_pa + (i + 1U) * BCM7429_M2MC_PKT_STRIDE) : 1U;
		m2mc_emit_slot(m2mc, i, &pkts[i], next_pa);
	}

	wmb();
	gfx_l2_wr(m2mc, GFX_L2_CLEAR, GFX_L2_M2MC_BIT);
	reinit_completion(&m2mc->done);

	/* Stop previous list so LIST_STATUS resets before latching FIRST_PKT */
	m2mc_wr(m2mc, M2MC_LIST_CTRL, 0U);
	(void)m2mc_rd(m2mc, M2MC_LIST_STATUS);
	m2mc_wr(m2mc, M2MC_LIST_FIRST_PKT, base_pa);
	m2mc_wr(m2mc, M2MC_LIST_CTRL, 6U);

	if (m2mc->irq > 0) {
		unsigned long timeout = msecs_to_jiffies(200U + count * 40U);

		if (!wait_for_completion_timeout(&m2mc->done, timeout)) {
			if (!((m2mc_rd(m2mc, M2MC_LIST_STATUS) & 2U) &&
			      m2mc_rd(m2mc, M2MC_BLIT_STATUS) == 0U)) {
				dev_warn_ratelimited(m2mc->dev,
						     "M2MC IRQ timeout (n=%u LSTAT=0x%x BSTAT=0x%x)\n",
						     count,
						     m2mc_rd(m2mc, M2MC_LIST_STATUS),
						     m2mc_rd(m2mc, M2MC_BLIT_STATUS));
				m2mc_hw_reset(m2mc);
				ret = -ETIMEDOUT;
				goto out_unlock;
			}
		}
	}

	deadline = jiffies + msecs_to_jiffies(200U + count * 40U);
	while (!((m2mc_rd(m2mc, M2MC_LIST_STATUS) & 2U) &&
		 m2mc_rd(m2mc, M2MC_BLIT_STATUS) == 0U)) {
		if (time_after(jiffies, deadline)) {
			dev_warn_ratelimited(m2mc->dev,
					     "M2MC poll timeout (n=%u LSTAT=0x%x BSTAT=0x%x)\n",
					     count,
					     m2mc_rd(m2mc, M2MC_LIST_STATUS),
					     m2mc_rd(m2mc, M2MC_BLIT_STATUS));
			m2mc_hw_reset(m2mc);
			ret = -ETIMEDOUT;
			goto out_unlock;
		}
		udelay(10);
	}

out_unlock:
	mutex_unlock(&m2mc->hw_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(bcm7429_m2mc_submit_packets);

static int bcm7429_m2mc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bcm7429_m2mc_dev *m2mc;
	u32 rev;
	int ret;

	m2mc = devm_kzalloc(dev, sizeof(*m2mc), GFP_KERNEL);
	if (!m2mc)
		return -ENOMEM;

	m2mc->dev = dev;
	mutex_init(&m2mc->hw_lock);
	init_completion(&m2mc->done);

	m2mc->mmio = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(m2mc->mmio))
		return dev_err_probe(dev, PTR_ERR(m2mc->mmio),
				     "failed to map M2MC MMIO\n");

	/* Shared non-exclusive GFX_L2 and GFX_RGR mappings (shared with V3D) */
	m2mc->l2_mmio = devm_ioremap(dev, BCM7429_GFX_L2_PHYS_BASE,
				     BCM7429_GFX_L2_SPAN);
	if (!m2mc->l2_mmio)
		return dev_err_probe(dev, -ENOMEM, "failed to map GFX_L2 MMIO\n");

	m2mc->rgr_mmio = devm_ioremap(dev, BCM7429_GFX_RGR_PHYS_BASE,
				      BCM7429_GFX_RGR_SPAN);
	if (!m2mc->rgr_mmio)
		return dev_err_probe(dev, -ENOMEM, "failed to map GFX_RGR MMIO\n");

	/* Non-exclusive CLKGEN mapping to ungate GFX/M2MC clocks & SRAM */
	m2mc->clk_mmio = devm_ioremap(dev, BCM7429_CLKGEN_PHYS_BASE,
				      BCM7429_CLKGEN_SPAN);
	if (m2mc->clk_mmio) {
		__raw_writel(__raw_readl(m2mc->clk_mmio + CLKGEN_GFX_M2MC_SRAM) & ~0x1U,
			     m2mc->clk_mmio + CLKGEN_GFX_M2MC_SRAM);
		__raw_writel(__raw_readl(m2mc->clk_mmio + CLKGEN_GFX_M2MC_CLKS) | 0x1fU,
			     m2mc->clk_mmio + CLKGEN_GFX_M2MC_CLKS);
		wmb();
		udelay(10);
	}

	rev = m2mc_rd(m2mc, M2MC_REVISION);
	if (!rev || rev == 0xffffffffU)
		return dev_err_probe(dev, -ENODEV,
				     "invalid M2MC revision 0x%08x\n", rev);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 32-bit DMA mask\n");

	m2mc->pkt_cpu = dmam_alloc_coherent(dev, M2MC_DMA_POOL_SIZE,
					    &m2mc->pkt_dma, GFP_KERNEL);
	if (!m2mc->pkt_cpu)
		return -ENOMEM;
	if (m2mc->pkt_dma + M2MC_DMA_POOL_SIZE > 0x10000000ULL)
		return dev_err_probe(dev, -ENOMEM,
				     "M2MC packet pool PA 0x%llx outside 256MB lowmem\n",
				     (unsigned long long)m2mc->pkt_dma);

	memset(m2mc->pkt_cpu, 0, M2MC_DMA_POOL_SIZE);
	m2mc->dummy_pa = (u32)m2mc->pkt_dma + M2MC_DUMMY_OFF;

	m2mc_hw_reset(m2mc);

	m2mc->irq = platform_get_irq_optional(pdev, 0);
	if (m2mc->irq > 0) {
		ret = devm_request_irq(dev, m2mc->irq, bcm7429_m2mc_isr,
				       IRQF_SHARED, "bcm7429-m2mc", m2mc);
		if (ret) {
			dev_warn(dev, "failed to request M2MC IRQ %d (%d); using polling\n",
				 m2mc->irq, ret);
			m2mc->irq = 0;
		} else {
			gfx_l2_wr(m2mc, GFX_L2_MASK_CLEAR, GFX_L2_M2MC_BIT);
		}
	}

	m2mc->ready = true;
	platform_set_drvdata(pdev, m2mc);
	WRITE_ONCE(g_m2mc, m2mc);

	dev_info(dev,
		 "BCM7429 M2MC 2D engine ready (rev=0x%02x, irq=%d, pool_pa=0x%08x, max_batch=%u)\n",
		 rev, m2mc->irq, (u32)m2mc->pkt_dma, BCM7429_M2MC_MAX_BATCH);
	return 0;
}

static void bcm7429_m2mc_remove(struct platform_device *pdev)
{
	struct bcm7429_m2mc_dev *m2mc = platform_get_drvdata(pdev);

	if (m2mc) {
		mutex_lock(&m2mc->hw_lock);
		WRITE_ONCE(m2mc->ready, false);
		if (m2mc->irq > 0)
			gfx_l2_wr(m2mc, GFX_L2_MASK_SET, GFX_L2_M2MC_BIT);
		WRITE_ONCE(g_m2mc, NULL);
		mutex_unlock(&m2mc->hw_lock);
	}
}

static const struct of_device_id bcm7429_m2mc_of_match[] = {
	{ .compatible = "brcm,bcm7429-m2mc" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm7429_m2mc_of_match);

static struct platform_driver bcm7429_m2mc_driver = {
	.probe		= bcm7429_m2mc_probe,
	.remove		= bcm7429_m2mc_remove,
	.driver		= {
		.name		= "bcm7429-m2mc",
		.of_match_table	= bcm7429_m2mc_of_match,
	},
};
module_platform_driver(bcm7429_m2mc_driver);

MODULE_DESCRIPTION("Broadcom BCM7429B0 M2MC 2D Hardware Blitter & Compositor Arbiter");
MODULE_LICENSE("GPL");
