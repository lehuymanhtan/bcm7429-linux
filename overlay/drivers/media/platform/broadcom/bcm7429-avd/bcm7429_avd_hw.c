// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM7429B0 AVD0/SVD0 Low-Level Hardware Engine, RAVE Feeder & Detiler
 *
 * Implements:
 *  - CLKGEN / SUN_TOP_CTRL / SVD0 reset and DDR3 PCACHE_MODE/stripe setup
 *  - ARCompact ELF firmware loader (DecOuter, DecInner, DecBase) via request_firmware()
 *  - Host-to-ARC mailbox over SVD0_0_CPU_INTR (L2 bit 2) with polling fallback
 *  - Zero-demux circular XPT_RAVE_CX0 CDB/ITB streaming feeder with on-the-fly
 *    H.264 slice EPB (00 00 03 -> 00 00) stripping and 0x21 PTS tag injection
 *  - HIM DeliveryQueue / ReleaseQueue (HIM offset 0x30) management
 *  - Fast cached 32-bit word Broadcom 128B Striped NV12 -> NV12 / YUV420 / YUYV detilers
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/swab.h>
#include <linux/unaligned.h>

#ifdef CONFIG_MIPS
#include <asm/addrspace.h>
#include <asm/cpu-info.h>
#endif

#include "bcm7429_avd.h"

static bool avd_fw_debug;
module_param_named(fw_debug, avd_fw_debug, bool, 0644);
MODULE_PARM_DESC(fw_debug, "Enable AVD0 ARC firmware debug ring log (default: false)");

/* ==================== Memory & Cache Helpers ==================== */

void __iomem *bcm7429_avd_pa_to_uc(struct bcm7429_avd_dev *dev, u32 pa)
{
	if (pa < (u32)dev->mem_pa ||
	    (pa - (u32)dev->mem_pa) >= (u32)dev->mem_size)
		return NULL;
	return dev->mem_uc + (pa - (u32)dev->mem_pa);
}

void *bcm7429_avd_pa_to_cached(struct bcm7429_avd_dev *dev, u32 pa)
{
	if (pa < (u32)dev->mem_pa ||
	    (pa - (u32)dev->mem_pa) >= (u32)dev->mem_size)
		return NULL;
	return (u8 *)dev->mem_cached + (pa - (u32)dev->mem_pa);
}

void bcm7429_avd_cache_inv(struct bcm7429_avd_dev *dev, u32 pa, u32 size)
{
	unsigned long off, start_off, end_off, aligned_size;

	if (!size || pa < (u32)dev->mem_pa ||
	    (pa - (u32)dev->mem_pa) >= (u32)dev->mem_size)
		return;

	off = pa - (u32)dev->mem_pa;
	if (size > (u32)dev->mem_size - off)
		size = (u32)dev->mem_size - off;

	/* Align to 64-byte BMIPS5000 L1/L2 cache line boundaries */
	start_off = off & ~63UL;
	end_off = ALIGN(off + size, 64UL);
	if (end_off > (unsigned long)dev->mem_size)
		end_off = (unsigned long)dev->mem_size;
	aligned_size = end_off - start_off;

#ifdef CONFIG_MIPS
	dma_cache_inv((unsigned long)CKSEG0ADDR(dev->mem_pa + start_off),
		      aligned_size);
#else
	(void)aligned_size;
#endif
}

void bcm7429_avd_cache_wback(struct bcm7429_avd_dev *dev, u32 pa, u32 size)
{
	unsigned long off, start_off, end_off, aligned_size;

	if (!size || pa < (u32)dev->mem_pa ||
	    (pa - (u32)dev->mem_pa) >= (u32)dev->mem_size)
		return;

	off = pa - (u32)dev->mem_pa;
	if (size > (u32)dev->mem_size - off)
		size = (u32)dev->mem_size - off;

	start_off = off & ~63UL;
	end_off = ALIGN(off + size, 64UL);
	if (end_off > (unsigned long)dev->mem_size)
		end_off = (unsigned long)dev->mem_size;
	aligned_size = end_off - start_off;

#ifdef CONFIG_MIPS
	dma_cache_wback_inv((unsigned long)CKSEG0ADDR(dev->mem_pa + start_off),
			    aligned_size);
#else
	(void)aligned_size;
#endif
}

/* ==================== HIM Indirect Access ==================== */

static inline u32 him_rd_word(struct bcm7429_avd_dev *dev, u32 word_idx)
{
	avd_wr(dev, AVD_HIM_ADDR, word_idx);
	return avd_rd(dev, AVD_HIM_DATA);
}

static inline void him_wr_word(struct bcm7429_avd_dev *dev, u32 word_idx, u32 val)
{
	avd_wr(dev, AVD_HIM_ADDR, word_idx);
	avd_wr(dev, AVD_HIM_DATA, val);
}

static inline u8 him_rd_u8(struct bcm7429_avd_dev *dev, u32 byte_off)
{
	u32 w = him_rd_word(dev, byte_off >> 2);

	return (u8)((w >> ((byte_off & 3U) * 8U)) & 0xffU);
}

static inline void him_wr_u8(struct bcm7429_avd_dev *dev, u32 byte_off, u8 v)
{
	u32 widx = byte_off >> 2;
	u32 shift = (byte_off & 3U) * 8U;
	u32 w = him_rd_word(dev, widx);

	w = (w & ~(0xffU << shift)) | ((u32)v << shift);
	him_wr_word(dev, widx, w);
}

/* ==================== Hardware Interrupt & Mailbox ==================== */

irqreturn_t bcm7429_avd_isr(int irq, void *priv)
{
	struct bcm7429_avd_dev *dev = priv;
	u32 status, mask, active;

	status = avd_rd(dev, AVD_INTR2_CPU_STATUS);
	mask = avd_rd(dev, AVD_INTR2_CPU_MASK_STATUS);
	active = status & ~mask;

	if (!active)
		return IRQ_NONE;

	avd_wr(dev, AVD_INTR2_CPU_CLEAR, active);

	if (active & AVD_INTR2_MBX_BIT)
		complete(&dev->mbx_done);

	return IRQ_HANDLED;
}

static int avd_send_fw_cmd(struct bcm7429_avd_dev *dev, const u32 *in_cmd,
			   u32 *out_rsp, int nwords, const char *name)
{
	u32 mbox_pa = (u32)dev->mem_pa + AVD_MBOX_OFF;
	void __iomem *mbox = bcm7429_avd_pa_to_uc(dev, mbox_pa);
	u32 rsp_pa = 0;
	unsigned long deadline;
	int i;

	if (!mbox)
		return -EFAULT;

	reinit_completion(&dev->mbx_done);

	/* Clear pending L2 interrupts and enable mailbox reply IRQ if available */
	avd_wr(dev, AVD_INTR2_CPU_MASK_SET, ~AVD_INTR2_MBX_BIT);
	avd_wr(dev, AVD_INTR2_CPU_CLEAR, 0xffffffffU);
	if (dev->irq > 0)
		avd_wr(dev, AVD_INTR2_CPU_MASK_CLEAR, AVD_INTR2_MBX_BIT);
	else
		avd_wr(dev, AVD_INTR2_CPU_MASK_SET, 0xffffffffU);

	avd_wr(dev, AVD_MBX_FW_TO_HOST, 0);

	for (i = 0; i < AVD_MBOX_WORDS; i++)
		__raw_writel((i < nwords) ? in_cmd[i] : 0U, mbox + i * 4);
	wmb();

	avd_wr(dev, AVD_MBX_HOST_TO_FW, mbox_pa);

	/* Wait for IRQ completion first, then poll until 1500 ms deadline */
	if (dev->irq > 0)
		wait_for_completion_timeout(&dev->mbx_done, msecs_to_jiffies(250));

	deadline = jiffies + msecs_to_jiffies(1500);
	do {
		rsp_pa = avd_rd(dev, AVD_MBX_FW_TO_HOST);
		if (rsp_pa)
			break;
		usleep_range(500, 1500);
	} while (time_before(jiffies, deadline));

	if (!rsp_pa) {
		dev_err(dev->dev,
			"FW cmd %s timeout! OLP=0x%06x ILP=0x%06x BLD=0x%06x\n",
			name, avd_rd(dev, AVD_OLP_PC),
			avd_rd(dev, AVD_ILP_PC), avd_rd(dev, AVD_BLD_PC));
		return -ETIMEDOUT;
	}

	{
		void __iomem *rsp_va = bcm7429_avd_pa_to_uc(dev, rsp_pa);

		if (!rsp_va) {
			dev_err(dev->dev, "FW cmd %s invalid rsp_pa=0x%08x\n",
				name, rsp_pa);
			avd_wr(dev, AVD_MBX_FW_TO_HOST, 0);
			return -EIO;
		}
		rmb();
		for (i = 0; i < AVD_MBOX_WORDS; i++)
			out_rsp[i] = __raw_readl(rsp_va + i * 4);
		avd_wr(dev, AVD_MBX_FW_TO_HOST, 0);
	}

	if (out_rsp[0] != (in_cmd[0] | 0x80000000U) || out_rsp[1] != 0) {
		dev_err(dev->dev, "FW cmd %s failed: rsp0=0x%08x status=%u\n",
			name, out_rsp[0], out_rsp[1]);
		return -EIO;
	}

	dev_dbg(dev->dev, "FW cmd %s OK\n", name);
	return 0;
}

/* ==================== Reset & ARCompact Firmware Boot ==================== */

static void avd_sun_write(struct bcm7429_avd_dev *dev, u32 off, u32 val)
{
	if (dev->sun_regmap) {
		regmap_write(dev->sun_regmap, off, val);
	} else if (dev->sun_mmio) {
		__raw_writel(val, dev->sun_mmio + off);
		wmb();
	}
}

static void avd_wait_reg_clear(struct bcm7429_avd_dev *dev, u32 off, u32 mask)
{
	int i;

	for (i = 0; i < 200; i++) {
		if ((avd_rd(dev, off) & mask) != mask)
			return;
		udelay(2);
	}
}

static void avd_svd0_chip_reset(struct bcm7429_avd_dev *dev)
{
	u32 stripe_width_cfg = 0x00000011U; /* 128B stripe, multiple=1 */
	u32 stripe_h_cfg = 0x0000000aU;     /* bank=1, 32-bit DDR */
	u32 mem_cfg = (avd_rd(dev, AVD_PCACHE_MODE) & ~0x0fU) | 0x00000005U;

	if (avd_rd(dev, AVD_BUS_QUIESCE) == 1U)
		avd_wr(dev, AVD_BUS_QUIESCE, 0);
	avd_wr(dev, AVD_GISB_BRIDGE_CTRL, 0);

	/* Halt all ARC cores */
	avd_wr(dev, AVD_OLP_CTRL, 1);
	avd_wr(dev, AVD_OLP_DEBUG, 1);
	avd_wr(dev, AVD_ILP_CTRL, 1);
	avd_wr(dev, AVD_ILP_DEBUG, 1);
	if (dev->is_svd) {
		avd_wr(dev, AVD_BLD_CTRL, 1);
		avd_wr(dev, AVD_BLD_DEBUG, 1);
	}

	/* Sub-block soft resets */
	avd_wr(dev, 0x0000272cU, avd_rd(dev, 0x0000272cU) | 1U);
	avd_wait_reg_clear(dev, 0x0000272cU, 1U);
	avd_wr(dev, 0x00000c14U, avd_rd(dev, 0x00000c14U) | 0x10000U);
	avd_wait_reg_clear(dev, 0x00000c14U, 0x10000U);
	avd_wr(dev, 0x0000cc14U, avd_rd(dev, 0x0000cc14U) | 0x10000U);
	avd_wait_reg_clear(dev, 0x0000cc14U, 0x10000U);
	avd_wr(dev, 0x00000100U, avd_rd(dev, 0x00000100U) | 1U);
	avd_wait_reg_clear(dev, 0x00000100U, 1U);
	avd_wr(dev, 0x00160020U, avd_rd(dev, 0x00160020U) | 1U);
	avd_wait_reg_clear(dev, 0x00160020U, 1U);

	if (dev->is_svd) {
		avd_wr(dev, 0x00100100U, avd_rd(dev, 0x00100100U) | 1U);
		avd_wait_reg_clear(dev, 0x00100100U, 1U);
		avd_wr(dev, 0x00070020U, avd_rd(dev, 0x00070020U) | 4U);
		avd_wait_reg_clear(dev, 0x00070020U, 4U);
		avd_wr(dev, 0x00100c14U, avd_rd(dev, 0x00100c14U) | 0x10000U);
		avd_wait_reg_clear(dev, 0x00100c14U, 0x10000U);
	}

	/* Bracket SUN_TOP_CTRL SVD0 reset pulse with bus quiesce */
	avd_wr(dev, AVD_BUS_QUIESCE, 1);
	avd_sun_write(dev, SUN_SW_INIT_0_SET, SUN_SW_INIT_SVD0_BIT);
	udelay(60);
	avd_sun_write(dev, SUN_SW_INIT_0_CLEAR, SUN_SW_INIT_SVD0_BIT);
	udelay(60);
	avd_wr(dev, AVD_BUS_QUIESCE, 0);

	/* Program BCM7429B0 32-bit DDR3 stripe & PCACHE_MODE geometry */
	avd_wr(dev, AVD_FW_EXTRA_CFG, 0);
	avd_wr(dev, AVD_ILP_STRIPE_W, stripe_width_cfg);
	avd_wr(dev, AVD_ILP_STRIPE_H, stripe_h_cfg);
	if (dev->is_svd) {
		avd_wr(dev, AVD_BLD_STRIPE_W, stripe_width_cfg);
		avd_wr(dev, AVD_BLD_STRIPE_H, stripe_h_cfg);
	}
	avd_wr(dev, AVD_PCACHE_MODE, mem_cfg);
}

static int avd_load_arc_elf(struct bcm7429_avd_dev *dev, const char *name_brcm,
			    const char *name_alt, u32 dst_off_in_mem,
			    u32 code_sz, u32 max_sz)
{
	const struct firmware *fw = NULL;
	const u8 *buf;
	size_t fsz;
	u32 e_shoff, data_base = 0;
	u16 e_shentsz, e_shnum;
	void __iomem *dst_base;
	int i, copied = 0, ret;

	ret = request_firmware(&fw, name_brcm, dev->dev);
	if (ret) {
		ret = request_firmware(&fw, name_alt, dev->dev);
		if (ret) {
			dev_err(dev->dev,
				"Failed to load firmware '%s' (or '%s'): %d\n",
				name_brcm, name_alt, ret);
			return ret;
		}
	}

	buf = fw->data;
	fsz = fw->size;
	if (fsz < 52 || memcmp(buf, "\x7f" "ELF", 4) != 0) {
		dev_err(dev->dev, "Invalid ELF header in %s\n", name_brcm);
		release_firmware(fw);
		return -EINVAL;
	}

	e_shoff = get_unaligned_le32(buf + 32);
	e_shentsz = get_unaligned_le16(buf + 46);
	e_shnum = get_unaligned_le16(buf + 48);

	if (e_shentsz < 40 || e_shoff >= fsz ||
	    (size_t)e_shnum * e_shentsz > fsz - e_shoff) {
		dev_err(dev->dev, "Corrupt ELF section table in %s\n", name_brcm);
		release_firmware(fw);
		return -EINVAL;
	}

	dst_base = dev->mem_uc + dst_off_in_mem;

	/* First pass: locate lowest non-executable PROGBITS data virtual base */
	for (i = 1; i < e_shnum; i++) {
		const u8 *sh = buf + e_shoff + (size_t)i * e_shentsz;
		u32 sh_type = get_unaligned_le32(sh + 4);
		u32 sh_flags = get_unaligned_le32(sh + 8);
		u32 sh_addr = get_unaligned_le32(sh + 12);

		if (sh_type == 1 && (sh_flags & 2) && !(sh_flags & 4) &&
		    sh_addr < 0x30000000U) {
			if (data_base == 0 || sh_addr < data_base)
				data_base = sh_addr;
		}
	}

	/* Second pass: copy PROGBITS | ALLOC sections to uncached firmware DRAM */
	for (i = 1; i < e_shnum; i++) {
		const u8 *sh = buf + e_shoff + (size_t)i * e_shentsz;
		u32 sh_type = get_unaligned_le32(sh + 4);
		u32 sh_flags = get_unaligned_le32(sh + 8);
		u32 sh_addr = get_unaligned_le32(sh + 12);
		u32 sh_off = get_unaligned_le32(sh + 16);
		u32 sh_sz = get_unaligned_le32(sh + 20);
		u32 dst_off, k;
		const u8 *src;
		void __iomem *d;

		if (sh_type != 1 || !(sh_flags & 2) || sh_sz == 0 ||
		    sh_addr >= 0x30000000U)
			continue;

		dst_off = (sh_flags & 4) ? sh_addr : (code_sz + (sh_addr - data_base));
		if (dst_off > max_sz || sh_sz > max_sz - dst_off ||
		    sh_off > fsz || sh_sz > fsz - sh_off) {
			dev_err(dev->dev,
				"ELF section out of bounds in %s (off=0x%x sz=0x%x)\n",
				name_brcm, dst_off, sh_sz);
			release_firmware(fw);
			return -EINVAL;
		}

		src = buf + sh_off;
		d = dst_base + dst_off;
		for (k = 0; k + 4 <= sh_sz; k += 4)
			__raw_writel(get_unaligned_le32(src + k), d + k);
		for (; k < sh_sz; k++)
			__raw_writeb(src[k], d + k);
		copied++;
	}

	wmb();
	release_firmware(fw);
	dev_dbg(dev->dev, "Loaded ARC ELF %s (%d sections)\n", name_brcm, copied);
	return 0;
}

int bcm7429_avd_hw_ensure_booted(struct bcm7429_avd_dev *dev)
{
	u32 cmd[AVD_MBOX_WORDS];
	u32 rsp[AVD_MBOX_WORDS];
	u32 fw_pa = (u32)dev->mem_pa + AVD_FW_OFF;
	u32 clk_pm, clk_en;
	unsigned long deadline;
	bool booted = false;
	u32 i;
	int ret;

	if (dev->fw_booted)
		return 0;

	/* 1. Ungate SVD0 clocks in CLKGEN */
	clk_pm = __raw_readl(dev->clk_mmio + CLKGEN_SVD0_PM_CTRL);
	__raw_writel(clk_pm & ~3U, dev->clk_mmio + CLKGEN_SVD0_PM_CTRL);
	clk_en = __raw_readl(dev->clk_mmio + CLKGEN_SVD0_CLKS);
	__raw_writel(clk_en | 0x1fU, dev->clk_mmio + CLKGEN_SVD0_CLKS);
	wmb();

	dev->is_svd = (avd_rd(dev, AVD_CORE_REV_ID) & AVD_CORE_SVD_FLAG) != 0;

	/* 2. Reset SVD0 and program DDR3 stripe geometry */
	avd_svd0_chip_reset(dev);

	/* 3. Zero firmware and general context DRAM (uncached) */
	for (i = 0; i < AVD_FW_SIZE; i += 4)
		__raw_writel(0, dev->mem_uc + AVD_FW_OFF + i);
	for (i = 0; i < AVD_GEN_MEM_SZ; i += 4)
		__raw_writel(0, dev->mem_uc + AVD_GEN_MEM_OFF + i);
	wmb();

	/* 4. Load the 3 static ARCompact firmware ELFs via request_firmware() */
	ret = avd_load_arc_elf(dev, "brcm/BXVD_IMG_ELF_DecOuter.elf",
			       "BXVD_IMG_ELF_DecOuter.elf",
			       AVD_FW_OFF + AVD_OUTER_OFF,
			       AVD_OUTER_CODE, AVD_OUTER_SZ);
	if (ret)
		return ret;

	ret = avd_load_arc_elf(dev, "brcm/BXVD_IMG_ELF_DecInner.elf",
			       "BXVD_IMG_ELF_DecInner.elf",
			       AVD_FW_OFF + AVD_INNER_OFF,
			       AVD_INNER_CODE, AVD_INNER_SZ);
	if (ret)
		return ret;

	if (dev->is_svd) {
		ret = avd_load_arc_elf(dev, "brcm/BXVD_IMG_ELF_DecBase.elf",
				       "BXVD_IMG_ELF_DecBase.elf",
				       AVD_FW_OFF + AVD_BASE_OFF,
				       AVD_BASE_CODE, AVD_BASE_SZ);
		if (ret)
			return ret;
	}

	/* 5. Program ARC code base/limit & GISB bridge base */
	avd_wr(dev, AVD_OLP_CODE_BASE, fw_pa + AVD_OUTER_OFF);
	avd_wr(dev, AVD_OLP_CODE_LIMIT, fw_pa + AVD_OUTER_OFF + AVD_OUTER_SZ);
	avd_wr(dev, AVD_ILP_CODE_BASE, fw_pa + AVD_INNER_OFF);
	avd_wr(dev, AVD_ILP_CODE_LIMIT, fw_pa + AVD_INNER_OFF + AVD_INNER_SZ);
	avd_wr(dev, AVD_OLP_GISB_BASE, BCM7429_BREG_PHYS_BASE);
	avd_wr(dev, AVD_ILP_GISB_BASE, BCM7429_BREG_PHYS_BASE);
	if (dev->is_svd) {
		avd_wr(dev, AVD_BLD_CODE_BASE, fw_pa + AVD_BASE_OFF);
		avd_wr(dev, AVD_BLD_CODE_LIMIT, fw_pa + AVD_BASE_OFF + AVD_BASE_SZ);
		avd_wr(dev, AVD_BLD_GISB_BASE, BCM7429_BREG_PHYS_BASE);
	}

	/* 6. Release OLP ARC and wait for boot status == 9 */
	avd_wr(dev, AVD_INTR2_CPU_MASK_SET, 0xffffffffU);
	avd_wr(dev, AVD_INTR2_CPU_CLEAR, 0xffffffffU);
	avd_wr(dev, AVD_MBX_FW_TO_HOST, 0);
	avd_wr(dev, AVD_FW_BOOT_STATUS, 0xffffffffU);
	avd_wr(dev, AVD_MBX_HOST_TO_FW, AVD_ARC_CLOCK_HZ);

	avd_wr(dev, AVD_OLP_CTRL, 1);
	avd_wr(dev, AVD_OLP_PC, 0);
	avd_wr(dev, AVD_OLP_DEBUG, 0);

	deadline = jiffies + msecs_to_jiffies(2000);
	do {
		if (avd_rd(dev, AVD_FW_BOOT_STATUS) == AVD_FW_BOOT_READY_VAL) {
			booted = true;
			break;
		}
		usleep_range(2000, 5000);
	} while (time_before(jiffies, deadline));

	if (!booted) {
		dev_err(dev->dev, "AVD0 OLP ARC boot failed (status=0x%08x)\n",
			avd_rd(dev, AVD_FW_BOOT_STATUS));
		return -ETIMEDOUT;
	}

	/* 7. Send HOST_CMD_INIT (0x73760001) */
	memset(cmd, 0, sizeof(cmd));
	cmd[0] = AVD_CMD_INIT;
	cmd[1] = 0x00000000U; /* Big-Endian 32-bit CDB words */
	cmd[2] = 0x00000001U; /* 128B stripe width */
	cmd[3] = 0x00000001U; /* stripe multiple = 1 (odd-multiple of 64) */
	cmd[4] = 0x00603300U; /* BCM7429 RevK0 chip rev cfg */
	cmd[5] = 0x00080004U; /* mem cfg */
	cmd[6] = 0x00404004U; /* RevK0 misc flags */
	cmd[7] = RAVE_CX0_STRIDE;
	cmd[8] = 0x002234c8U;
	cmd[9] = 0x002234b0U;

	ret = avd_send_fw_cmd(dev, cmd, rsp, 10, "INIT");
	if (ret)
		return ret;

	dev_info(dev->dev, "AVD0/SVD0 ARC FW ready: ver=0x%08x (HIM v%u, is_svd=%d)\n",
		 rsp[2], (rsp[2] >> 8) & 0xffU, dev->is_svd);

	if (avd_fw_debug) {
		void __iomem *dbg_va = dev->mem_uc + AVD_DBGLOG_OFF;

		for (i = 0; i < AVD_DBGLOG_SZ; i += 4)
			__raw_writel(0, dbg_va + i);
		__raw_writel(2, dbg_va + 0);
		__raw_writel(2, dbg_va + 4);
		wmb();

		memset(cmd, 0, sizeof(cmd));
		cmd[0] = AVD_CMD_DBG_LOG_CONTROL;
		cmd[1] = 1;
		cmd[2] = (u32)dev->mem_pa + AVD_DBGLOG_OFF;
		cmd[3] = AVD_DBGLOG_SZ;
		avd_send_fw_cmd(dev, cmd, rsp, 4, "DBGLOG_EN");
	}

	dev->fw_booted = true;
	return 0;
}

int bcm7429_avd_hw_open_channel(struct bcm7429_avd_dev *dev)
{
	u32 cmd[AVD_MBOX_WORDS];
	u32 rsp[AVD_MBOX_WORDS];
	u32 base = (u32)dev->mem_pa;
	int ret;

	if (dev->ch_opened)
		return 0;

	memset(cmd, 0, sizeof(cmd));
	cmd[0] = AVD_CMD_DEC_CHANNEL_OPEN;
	cmd[1] = 0; /* channel 0 */
	cmd[2] = 0; /* HD mode */
	cmd[3] = 0; /* normal video */
	cmd[4] = base + AVD_GEN_MEM_OFF;
	cmd[5] = AVD_GEN_MEM_SZ;
	cmd[6] = base + AVD_PIC_POOL_OFF;
	cmd[7] = AVD_PIC_ATOM_SZ;
	cmd[8] = AVD_PIC_ATOM_CNT;
	cmd[9] = base + AVD_CAB_BIN_OFF;
	cmd[10] = AVD_CAB_BIN_SZ;
	cmd[14] = base + AVD_CAB_WL_OFF;
	cmd[15] = AVD_CAB_WL_SZ;
	cmd[16] = base + AVD_CAB_MISC_OFF;
	cmd[17] = AVD_CAB_MISC_SZ;
	cmd[18] = base + AVD_DIR_MEM_OFF;
	cmd[19] = AVD_DIR_MEM_SZ;

	ret = avd_send_fw_cmd(dev, cmd, rsp, 24, "CH_OPEN");
	if (ret)
		return ret;

	dev->dq_pa = rsp[2];
	dev->rq_pa = rsp[3];
	dev->him_err_cnt = rsp[5];
	dev->him_dq_rd = rsp[7];
	dev->him_dq_wr = rsp[8];
	dev->him_rq_rd = rsp[9];
	dev->him_rq_wr = rsp[10]; /* Silicon-verified: ARC reads 0x30 (rsp[10]) */
	dev->ch_opened = true;

	dev_dbg(dev->dev,
		"CH_OPEN OK: DQ=0x%08x RQ=0x%08x HIM(dq_rd=0x%x dq_wr=0x%x rq_rd=0x%x rq_wr=0x%x)\n",
		dev->dq_pa, dev->rq_pa, dev->him_dq_rd, dev->him_dq_wr,
		dev->him_rq_rd, dev->him_rq_wr);
	return 0;
}

void bcm7429_avd_hw_reset_rave(struct bcm7429_avd_dev *dev)
{
	u32 cdb_pa = (u32)dev->mem_pa + AVD_CDB_OFF;
	u32 itb_pa = (u32)dev->mem_pa + AVD_ITB_OFF;
	u32 off;

	for (off = 0; off < RAVE_CX0_STRIDE; off += 4)
		rave_wr(dev, off, 0);
	rave_wr(dev, RAVE_CX_OVFL_CLEAR, 1);

	rave_wr(dev, RAVE_CX0_CDB_BASE, cdb_pa);
	rave_wr(dev, RAVE_CX0_CDB_END, cdb_pa + AVD_CDB_SZ - 1U);
	rave_wr(dev, RAVE_CX0_CDB_WRAP, 0);
	rave_wr(dev, RAVE_CX0_CDB_READ, cdb_pa);
	rave_wr(dev, RAVE_CX0_CDB_WRITE, cdb_pa);
	rave_wr(dev, RAVE_CX0_CDB_VALID, cdb_pa);
	rave_wr(dev, RAVE_CX0_CDB_THRESH, 0x03000100U);

	rave_wr(dev, RAVE_CX0_ITB_BASE, itb_pa);
	rave_wr(dev, RAVE_CX0_ITB_END, itb_pa + AVD_ITB_SZ - 1U);
	rave_wr(dev, RAVE_CX0_ITB_WRAP, 0);
	rave_wr(dev, RAVE_CX0_ITB_READ, itb_pa);
	rave_wr(dev, RAVE_CX0_ITB_WRITE, itb_pa);
	rave_wr(dev, RAVE_CX0_ITB_VALID, itb_pa);
	rave_wr(dev, RAVE_CX0_ITB_CFG, 0x34U); /* AVC / MPEG-2 */

	dev->cdb_wr = 0;
	dev->itb_wr = 0;
	dev->cdb_wrapped = false;
	dev->itb_wrapped = false;
}

int bcm7429_avd_hw_start_channel(struct bcm7429_avd_dev *dev, u32 avd_proto)
{
	u32 cmd[AVD_MBOX_WORDS];
	u32 rsp[AVD_MBOX_WORDS];
	int ret;

	if (dev->ch_started)
		return 0;

	bcm7429_avd_hw_reset_rave(dev);

	memset(cmd, 0, sizeof(cmd));
	cmd[0] = AVD_CMD_DEC_CHANNEL_START;
	cmd[1] = avd_proto;          /* AVD_PROTO_* */
	cmd[2] = 0;                  /* decode flags */
	cmd[3] = 0xffU;              /* STC free-run */
	cmd[4] = 0;                  /* channel 0 */
	cmd[5] = (u32)dev->rave_phys;/* XPT_RAVE_CX0 (0x10220000) */
	cmd[6] = 0;

	ret = avd_send_fw_cmd(dev, cmd, rsp, 7, "CH_START");
	if (ret)
		return ret;

	dev->ch_started = true;
	return 0;
}

void bcm7429_avd_hw_stop_channel(struct bcm7429_avd_dev *dev)
{
	u32 cmd[AVD_MBOX_WORDS];
	u32 rsp[AVD_MBOX_WORDS];

	if (!dev->ch_started)
		return;

	memset(cmd, 0, sizeof(cmd));
	cmd[0] = AVD_CMD_DEC_CHANNEL_STOP;
	cmd[1] = 0;
	if (avd_send_fw_cmd(dev, cmd, rsp, 2, "CH_STOP")) {
		/* Force full reboot on next start if firmware became unresponsive */
		dev->fw_booted = false;
		dev->ch_opened = false;
	}
	dev->ch_started = false;
}

void bcm7429_avd_hw_close_channel(struct bcm7429_avd_dev *dev)
{
	u32 cmd[AVD_MBOX_WORDS];
	u32 rsp[AVD_MBOX_WORDS];

	if (!dev->ch_opened)
		return;

	bcm7429_avd_hw_stop_channel(dev);

	memset(cmd, 0, sizeof(cmd));
	cmd[0] = AVD_CMD_DEC_CHANNEL_CLOSE;
	cmd[1] = 0;
	if (avd_send_fw_cmd(dev, cmd, rsp, 2, "CH_CLOSE"))
		dev->fw_booted = false;

	dev->ch_opened = false;
}

/* ==================== HIM DeliveryQueue / ReleaseQueue ==================== */

bool bcm7429_avd_dq_pop(struct bcm7429_avd_dev *dev, u32 *out_ppb_pa)
{
	void __iomem *dq_va;
	u8 dq_rd, dq_wr;
	u32 ppb_pa;

	if (!dev->ch_opened)
		return false;

	dq_rd = him_rd_u8(dev, dev->him_dq_rd);
	dq_wr = him_rd_u8(dev, dev->him_dq_wr);
	if (dq_rd == dq_wr)
		return false;

	dq_va = bcm7429_avd_pa_to_uc(dev, dev->dq_pa);
	if (!dq_va)
		return false;

	rmb();
	ppb_pa = __raw_readl(dq_va + (dq_rd & 63U) * 4U);
	him_wr_u8(dev, dev->him_dq_rd, (u8)((dq_rd + 1U) & 63U));
	*out_ppb_pa = ppb_pa;
	return true;
}

void bcm7429_avd_rq_push(struct bcm7429_avd_dev *dev, u32 ppb_pa)
{
	void __iomem *rq_va;
	u8 rq_wr;

	if (!dev->ch_opened || !ppb_pa)
		return;

	rq_va = bcm7429_avd_pa_to_uc(dev, dev->rq_pa);
	if (!rq_va)
		return;

	rq_wr = him_rd_u8(dev, dev->him_rq_wr);
	__raw_writel(ppb_pa, rq_va + (rq_wr & 63U) * 4U);
	wmb();
	him_wr_u8(dev, dev->him_rq_wr, (u8)((rq_wr + 1U) & 63U));
}

void bcm7429_avd_drain_and_release_dq(struct bcm7429_avd_dev *dev)
{
	u32 ppb_pa;
	int guard = 64;

	while (guard-- > 0 && bcm7429_avd_dq_pop(dev, &ppb_pa))
		bcm7429_avd_rq_push(dev, ppb_pa);
}

/* ==================== Circular XPT_RAVE_CX0 Streaming Feeder ==================== */

static u32 rave_cdb_free(struct bcm7429_avd_dev *dev)
{
	u32 cdb_pa = (u32)dev->mem_pa + AVD_CDB_OFF;
	u32 rd_pa = rave_rd(dev, RAVE_CX0_CDB_READ);
	u32 rd_off = (rd_pa >= cdb_pa && rd_pa < cdb_pa + AVD_CDB_SZ) ?
		     (rd_pa - cdb_pa) : 0;
	u32 used = (dev->cdb_wr >= rd_off) ?
		   (dev->cdb_wr - rd_off) : (AVD_CDB_SZ - (rd_off - dev->cdb_wr));
	const u32 guard = 4096U;

	return (used + guard >= AVD_CDB_SZ) ? 0U : (AVD_CDB_SZ - guard - used);
}

static u32 rave_itb_free(struct bcm7429_avd_dev *dev)
{
	u32 itb_pa = (u32)dev->mem_pa + AVD_ITB_OFF;
	u32 rd_pa = rave_rd(dev, RAVE_CX0_ITB_READ);
	u32 rd_off = (rd_pa >= itb_pa && rd_pa < itb_pa + AVD_ITB_SZ) ?
		     (rd_pa - itb_pa) : 0;
	u32 used = (dev->itb_wr >= rd_off) ?
		   (dev->itb_wr - rd_off) : (AVD_ITB_SZ - (rd_off - dev->itb_wr));
	const u32 guard = 1024U;

	return (used + guard >= AVD_ITB_SZ) ? 0U : (AVD_ITB_SZ - guard - used);
}

bool bcm7429_avd_rave_itb_caught_up(struct bcm7429_avd_dev *dev)
{
	u32 itb_pa = (u32)dev->mem_pa + AVD_ITB_OFF;
	u32 rd_pa = rave_rd(dev, RAVE_CX0_ITB_READ);
	u32 wr_pa = itb_pa + dev->itb_wr;

	return rd_pa == wr_pa;
}

static void rave_commit(struct bcm7429_avd_dev *dev,
			u32 cdb_start, u32 cdb_len,
			u32 itb_start, u32 itb_len)
{
	u32 cdb_pa = (u32)dev->mem_pa + AVD_CDB_OFF;
	u32 itb_pa = (u32)dev->mem_pa + AVD_ITB_OFF;

	if (cdb_len > 0) {
		if (cdb_start + cdb_len <= AVD_CDB_SZ) {
			bcm7429_avd_cache_wback(dev, cdb_pa + cdb_start, cdb_len);
		} else {
			u32 part1 = AVD_CDB_SZ - cdb_start;

			bcm7429_avd_cache_wback(dev, cdb_pa + cdb_start, part1);
			bcm7429_avd_cache_wback(dev, cdb_pa, cdb_len - part1);
		}
	}

	if (itb_len > 0) {
		if (itb_start + itb_len <= AVD_ITB_SZ) {
			bcm7429_avd_cache_wback(dev, itb_pa + itb_start, itb_len);
		} else {
			u32 part1 = AVD_ITB_SZ - itb_start;

			bcm7429_avd_cache_wback(dev, itb_pa + itb_start, part1);
			bcm7429_avd_cache_wback(dev, itb_pa, itb_len - part1);
		}
	}

	/* Commit CDB pointers strictly BEFORE ITB pointers */
	if (cdb_len > 0) {
		if (dev->cdb_wrapped)
			rave_wr(dev, RAVE_CX0_CDB_WRAP, cdb_pa + AVD_CDB_SZ - 1U);
		rave_wr(dev, RAVE_CX0_CDB_WRITE, cdb_pa + dev->cdb_wr);
		rave_wr(dev, RAVE_CX0_CDB_VALID,
			(dev->cdb_wr == 0) ?
			(cdb_pa + AVD_CDB_SZ - 1U) : (cdb_pa + dev->cdb_wr - 1U));
	}

	if (itb_len > 0) {
		if (dev->itb_wrapped)
			rave_wr(dev, RAVE_CX0_ITB_WRAP, itb_pa + AVD_ITB_SZ - 1U);
		rave_wr(dev, RAVE_CX0_ITB_WRITE, itb_pa + dev->itb_wr);
		rave_wr(dev, RAVE_CX0_ITB_VALID,
			(dev->itb_wr == 0) ?
			(itb_pa + AVD_ITB_SZ - 1U) : (itb_pa + dev->itb_wr - 1U));
	}
}

static inline void rave_emit_itb(struct bcm7429_avd_dev *dev,
				 u32 w0, u32 w1, u32 w2, u32 w3)
{
	u32 *dst = (u32 *)((u8 *)dev->mem_cached + AVD_ITB_OFF + dev->itb_wr);

	dst[0] = w0;
	dst[1] = w1;
	dst[2] = w2;
	dst[3] = w3;

	dev->itb_wr += 16U;
	if (dev->itb_wr >= AVD_ITB_SZ) {
		dev->itb_wr = 0;
		dev->itb_wrapped = true;
	}
}

static inline void cdb_push_byte(struct bcm7429_avd_dev *dev, u8 b,
				 u32 *word, u32 *cnt, u32 *written)
{
	*word = (*word << 8) | b;
	if (++(*cnt) == 4U) {
		*(u32 *)((u8 *)dev->mem_cached + AVD_CDB_OFF + dev->cdb_wr) = *word;
		dev->cdb_wr += 4U;
		if (dev->cdb_wr >= AVD_CDB_SZ) {
			dev->cdb_wr = 0;
			dev->cdb_wrapped = true;
		}
		*written += 4U;
		*word = 0;
		*cnt = 0;
	}
}

/*
 * Feeds a single 00 00 01 <SC> unit (H.264, MPEG-1/2, MPEG-4 Part 2, VC-1 AP)
 * into circular CDB/ITB. When strip_epb is true, strips 00 00 03 -> 00 00
 * emulation-prevention bytes (required for H.264 VCL slices and VC-1 AP frames).
 */
static int rave_feed_sc_unit(struct bcm7429_avd_dev *dev,
			     const u8 *unit, size_t unit_len,
			     bool strip_epb, bool emit_pts, u32 pts_tag)
{
	u32 cdb_pa = (u32)dev->mem_pa + AVD_CDB_OFF;
	u32 max_cdb_need = ALIGN((u32)unit_len, 4U);
	u32 itb_need = emit_pts ? 48U : 32U;
	u32 cdb_start, itb_start, base_pa;
	u32 word = 0, cnt = 0, cdb_written = 0;
	u8 sc;
	size_t i;

	if (unit_len < 4)
		return 0;

	/* Oversized single unit guard (> CDB ring capacity) */
	if (max_cdb_need + 4096U >= AVD_CDB_SZ) {
		dev_warn_ratelimited(dev->dev,
				     "Dropping oversized ES unit (%zu bytes > CDB)\n",
				     unit_len);
		return 0;
	}

	if (rave_cdb_free(dev) < max_cdb_need + 64U ||
	    rave_itb_free(dev) < itb_need + 64U)
		return -EAGAIN;

	sc = unit[3];
	cdb_start = dev->cdb_wr;
	itb_start = dev->itb_wr;
	base_pa = cdb_pa + cdb_start; /* Always 4-byte aligned */

	/* Stream 00 00 01 <SC> directly as Big-Endian 32-bit word */
	cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 0x01, &word, &cnt, &cdb_written);
	cdb_push_byte(dev, sc, &word, &cnt, &cdb_written);

	if (strip_epb) {
		i = 4;
		while (i < unit_len) {
			if (i + 2 < unit_len &&
			    unit[i] == 0x00 && unit[i + 1] == 0x00 &&
			    unit[i + 2] == 0x03) {
				cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
				cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
				i += 3;
			} else {
				cdb_push_byte(dev, unit[i++], &word, &cnt, &cdb_written);
			}
		}
	} else {
		for (i = 4; i < unit_len; i++)
			cdb_push_byte(dev, unit[i], &word, &cnt, &cdb_written);
	}

	/* Pad 0..3 trailing zero bytes so CDB stays 4-byte aligned */
	while (cnt != 0)
		cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);

	/* Emit BaseAddr (0x20) + optional PTS (0x21) + StartCode (0x00, off=3) */
	rave_emit_itb(dev, 0x20000000U, base_pa, 0, 0);
	if (emit_pts)
		rave_emit_itb(dev, 0x21000000U, pts_tag, 0, 0);
	rave_emit_itb(dev, 0x00000001U,
		      ((u32)sc << 24) | (3U << 16) | 0x000000ffU, 0, 0);

	rave_commit(dev, cdb_start, cdb_written, itb_start, itb_need);
	return 0;
}

/*
 * Feeds a raw VC-1 AP frame that omitted its 00 00 01 0d frame start code
 * by prepending 00 00 01 0d and stripping 00 00 03 emulation-prevention bytes.
 */
static int rave_feed_vc1_raw_frame(struct bcm7429_avd_dev *dev,
				   const u8 *frame, size_t frame_len,
				   bool emit_pts, u32 pts_tag)
{
	u32 cdb_pa = (u32)dev->mem_pa + AVD_CDB_OFF;
	u32 max_cdb_need = ALIGN((u32)frame_len + 4U, 4U);
	u32 itb_need = emit_pts ? 48U : 32U;
	u32 cdb_start, itb_start, base_pa;
	u32 word = 0, cnt = 0, cdb_written = 0;
	size_t i = 0;

	if (!frame_len)
		return 0;

	if (max_cdb_need + 4096U >= AVD_CDB_SZ) {
		dev_warn_ratelimited(dev->dev,
				     "Dropping oversized VC-1 frame (%zu bytes > CDB)\n",
				     frame_len);
		return 0;
	}

	if (rave_cdb_free(dev) < max_cdb_need + 64U ||
	    rave_itb_free(dev) < itb_need + 64U)
		return -EAGAIN;

	cdb_start = dev->cdb_wr;
	itb_start = dev->itb_wr;
	base_pa = cdb_pa + cdb_start;

	cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 0x01, &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 0x0d, &word, &cnt, &cdb_written);

	while (i < frame_len) {
		if (i + 2 < frame_len &&
		    frame[i] == 0x00 && frame[i + 1] == 0x00 &&
		    frame[i + 2] == 0x03) {
			cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
			cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
			i += 3;
		} else {
			cdb_push_byte(dev, frame[i++], &word, &cnt, &cdb_written);
		}
	}

	while (cnt != 0)
		cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);

	rave_emit_itb(dev, 0x20000000U, base_pa, 0, 0);
	if (emit_pts)
		rave_emit_itb(dev, 0x21000000U, pts_tag, 0, 0);
	rave_emit_itb(dev, 0x00000001U,
		      (0x0dU << 24) | (3U << 16) | 0x000000ffU, 0, 0);

	rave_commit(dev, cdb_start, cdb_written, itb_start, itb_need);
	return 0;
}

/*
 * Feeds one H.263 frame starting with 22-bit PSC (00 00 80..83).
 * Silicon-verified on BCM7429B0: emit 0x20 BaseAddr + 0x21 PTS + 0x00 SC
 * with sc=0x00 at offset 3 (immediately after 00 00 8x).
 */
static int rave_feed_h263_frame(struct bcm7429_avd_dev *dev,
				const u8 *frame, size_t frame_len,
				bool emit_pts, u32 pts_tag)
{
	u32 cdb_pa = (u32)dev->mem_pa + AVD_CDB_OFF;
	u32 max_cdb_need = ALIGN((u32)frame_len, 4U);
	u32 itb_need = emit_pts ? 48U : 32U;
	u32 cdb_start, itb_start, base_pa;
	u32 word = 0, cnt = 0, cdb_written = 0;
	size_t i;

	if (frame_len < 4)
		return 0;

	if (max_cdb_need + 4096U >= AVD_CDB_SZ) {
		dev_warn_ratelimited(dev->dev,
				     "Dropping oversized H.263 frame (%zu bytes > CDB)\n",
				     frame_len);
		return 0;
	}

	if (rave_cdb_free(dev) < max_cdb_need + 64U ||
	    rave_itb_free(dev) < itb_need + 64U)
		return -EAGAIN;

	cdb_start = dev->cdb_wr;
	itb_start = dev->itb_wr;
	base_pa = cdb_pa + cdb_start; /* Always 4-byte aligned */

	for (i = 0; i < frame_len; i++)
		cdb_push_byte(dev, frame[i], &word, &cnt, &cdb_written);
	while (cnt != 0)
		cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);

	rave_emit_itb(dev, 0x20000000U, base_pa, 0, 0);
	if (emit_pts)
		rave_emit_itb(dev, 0x21000000U, pts_tag, 0, 0);
	rave_emit_itb(dev, 0x00000001U,
		      (0x00U << 24) | (3U << 16) | 0x000000ffU, 0, 0);

	rave_commit(dev, cdb_start, cdb_written, itb_start, itb_need);
	return 0;
}

/*
 * Feeds one raw VP8 frame wrapped in Broadcom's 10-byte BCMV header:
 *   'B','C','M','V', be32(frame_len + 10), 0x00, 0x00, <raw VP8 frame>
 * Silicon-verified 100% SHA-256 bit-exact on BCM7429B0 with 0x20 + 0x21 ITB.
 */
static int rave_feed_vp8_frame(struct bcm7429_avd_dev *dev,
			       const u8 *frame, size_t frame_len,
			       u32 pts_tag)
{
	u32 cdb_pa = (u32)dev->mem_pa + AVD_CDB_OFF;
	u32 total_len = (u32)frame_len + 10U;
	u32 max_cdb_need = ALIGN(total_len, 4U);
	const u32 itb_need = 32U;
	u32 cdb_start, itb_start, base_pa;
	u32 word = 0, cnt = 0, cdb_written = 0;
	size_t i;

	if (frame_len < 3)
		return 0;

	if (max_cdb_need + 4096U >= AVD_CDB_SZ) {
		dev_warn_ratelimited(dev->dev,
				     "Dropping oversized VP8 frame (%zu bytes > CDB)\n",
				     frame_len);
		return 0;
	}

	if (rave_cdb_free(dev) < max_cdb_need + 64U ||
	    rave_itb_free(dev) < itb_need + 64U)
		return -EAGAIN;

	cdb_start = dev->cdb_wr;
	itb_start = dev->itb_wr;
	base_pa = cdb_pa + cdb_start; /* Always 4-byte aligned */

	/* 10-byte BCMV frame header */
	cdb_push_byte(dev, 'B', &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 'C', &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 'M', &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 'V', &word, &cnt, &cdb_written);
	cdb_push_byte(dev, (u8)((total_len >> 24) & 0xffU), &word, &cnt, &cdb_written);
	cdb_push_byte(dev, (u8)((total_len >> 16) & 0xffU), &word, &cnt, &cdb_written);
	cdb_push_byte(dev, (u8)((total_len >> 8) & 0xffU), &word, &cnt, &cdb_written);
	cdb_push_byte(dev, (u8)(total_len & 0xffU), &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);
	cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);

	for (i = 0; i < frame_len; i++)
		cdb_push_byte(dev, frame[i], &word, &cnt, &cdb_written);
	while (cnt != 0)
		cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);

	rave_emit_itb(dev, 0x20000000U, base_pa, 0, 0);
	rave_emit_itb(dev, 0x21000000U, pts_tag, 0, 0);

	rave_commit(dev, cdb_start, cdb_written, itb_start, itb_need);
	return 0;
}

static ssize_t find_sc3(const u8 *buf, size_t len, size_t from)
{
	size_t i;

	for (i = from; i + 3 < len; i++) {
		if (buf[i] == 0x00 && buf[i + 1] == 0x00 && buf[i + 2] == 0x01)
			return (ssize_t)i;
	}
	return -1;
}

static ssize_t find_h263_psc(const u8 *buf, size_t len, size_t from)
{
	size_t i;

	for (i = from; i + 3 < len; i++) {
		if (buf[i] == 0x00 && buf[i + 1] == 0x00 &&
		    (buf[i + 2] & 0xfcU) == 0x80U)
			return (ssize_t)i;
	}
	return -1;
}

static u32 avd_peek_pts_tag(const struct bcm7429_avd_ctx *ctx)
{
	u32 tag = ctx->next_pts_tag + 1U;

	if (tag == 0 || tag > 0x7fffffffU)
		tag = 1U;
	return tag;
}

static u32 avd_record_pts(struct bcm7429_avd_ctx *ctx,
			  struct vb2_v4l2_buffer *vbuf)
{
	u32 tag = ++ctx->next_pts_tag;
	struct bcm7429_avd_ts_entry entry;

	if (tag == 0 || tag > 0x7fffffffU) {
		ctx->next_pts_tag = 1;
		tag = 1;
	}

	entry.tag = tag;
	entry.timestamp = vbuf->vb2_buf.timestamp;
	entry.timecode = vbuf->timecode;
	entry.flags = vbuf->flags &
		      (V4L2_BUF_FLAG_TIMECODE | V4L2_BUF_FLAG_TSTAMP_SRC_MASK);

	ctx->ts_ring[tag & AVD_TS_RING_MASK] = entry;
	ctx->ts_fifo[ctx->ts_fifo_wr & AVD_TS_RING_MASK] = entry;
	ctx->ts_fifo_wr++;
	if (ctx->ts_fifo_wr - ctx->ts_fifo_rd > AVD_TS_RING_SIZE)
		ctx->ts_fifo_rd = ctx->ts_fifo_wr - AVD_TS_RING_SIZE;

	return tag;
}

/*
 * Feeds a coded V4L2 OUTPUT buffer into circular RAVE CDB/ITB starting at
 * ctx->cur_src_off. Supports H.264, MPEG-1/2, MPEG-4 Part 2, VC-1 AP, VP8,
 * and H.263. Returns 0 when entire buffer is consumed, or -EAGAIN if CDB/ITB
 * temporarily lacks space (ctx->cur_src_off preserves progress).
 */
int bcm7429_avd_rave_feed_buf(struct bcm7429_avd_dev *dev,
			      struct bcm7429_avd_ctx *ctx,
			      const u8 *buf, size_t len,
			      struct vb2_v4l2_buffer *vbuf)
{
	size_t pos = ctx->cur_src_off;

	/* VP8: one raw compressed frame per V4L2 OUTPUT buffer -> BCMV header */
	if (ctx->avd_proto == AVD_PROTO_VP8) {
		u32 pts_tag = avd_peek_pts_tag(ctx);
		int ret;

		ret = rave_feed_vp8_frame(dev, buf, len, pts_tag);
		if (ret == -EAGAIN)
			return -EAGAIN;

		if (len >= 3) {
			avd_record_pts(ctx, vbuf);
			ctx->frames_in_flight++;
		}
		ctx->cur_src_off = 0;
		ctx->cur_src_pts_emitted = false;
		return 0;
	}

	/* H.263: scan 22-bit PSC (00 00 80..83) boundaries */
	if (ctx->avd_proto == AVD_PROTO_H263) {
		while (pos + 3 < len) {
			ssize_t psc0, psc1;
			size_t frame_end;
			bool emit_pts = !ctx->cur_src_pts_emitted;
			u32 pts_tag = emit_pts ? avd_peek_pts_tag(ctx) : 0;
			int ret;

			psc0 = find_h263_psc(buf, len, pos);
			if (psc0 < 0)
				break;

			psc1 = find_h263_psc(buf, len, (size_t)psc0 + 3);
			frame_end = (psc1 < 0) ? len : (size_t)psc1;

			ret = rave_feed_h263_frame(dev, buf + psc0,
						   frame_end - (size_t)psc0,
						   emit_pts, pts_tag);
			if (ret == -EAGAIN) {
				ctx->cur_src_off = (size_t)psc0;
				return -EAGAIN;
			}

			if (emit_pts) {
				avd_record_pts(ctx, vbuf);
				ctx->cur_src_pts_emitted = true;
				ctx->frames_in_flight++;
			}

			if (psc1 < 0)
				break;
			pos = (size_t)psc1;
		}

		ctx->cur_src_off = 0;
		ctx->cur_src_pts_emitted = false;
		return 0;
	}

	/* Start-code codecs: H.264, MPEG-1, MPEG-2, MPEG-4 Part 2, VC-1 AP */
	if (ctx->avd_proto == AVD_PROTO_VC1_AP && pos == 0 &&
	    find_sc3(buf, len, 0) < 0) {
		/* Container-packetized VC-1 AP frame lacking 00 00 01 0d prefix */
		u32 pts_tag = avd_peek_pts_tag(ctx);
		int ret;

		ret = rave_feed_vc1_raw_frame(dev, buf, len, true, pts_tag);
		if (ret == -EAGAIN)
			return -EAGAIN;

		avd_record_pts(ctx, vbuf);
		ctx->frames_in_flight++;
		ctx->cur_src_off = 0;
		ctx->cur_src_pts_emitted = false;
		return 0;
	}

	while (pos + 3 < len) {
		ssize_t sc0, sc1;
		size_t unit_end;
		u8 sc;
		bool is_pic_sc = false;
		bool strip_epb = false;
		bool emit_pts = false;
		u32 pts_tag = 0;
		int ret;

		sc0 = find_sc3(buf, len, pos);
		if (sc0 < 0)
			break;

		sc1 = find_sc3(buf, len, (size_t)sc0 + 3);
		unit_end = (sc1 < 0) ? len : (size_t)sc1;

		/* Trim single leading 0x00 belonging to next 4-byte 00 00 00 01 */
		if (sc1 >= 0 && unit_end > (size_t)sc0 + 4 &&
		    buf[unit_end - 1] == 0x00)
			unit_end--;

		sc = buf[sc0 + 3];
		switch (ctx->avd_proto) {
		case AVD_PROTO_H264: {
			u8 nal_type = sc & 0x1fU;

			if (nal_type >= 1 && nal_type <= 5) {
				is_pic_sc = true;
				strip_epb = true;
			}
			break;
		}
		case AVD_PROTO_MPEG1:
		case AVD_PROTO_MPEG2:
			is_pic_sc = (sc == 0x00U);
			break;
		case AVD_PROTO_MPEG4:
			is_pic_sc = (sc == 0xb6U);
			break;
		case AVD_PROTO_VC1_AP:
			is_pic_sc = (sc == 0x0dU || sc == 0x0cU);
			strip_epb = (sc == 0x0dU || sc == 0x0cU || sc == 0x0bU);
			break;
		default:
			break;
		}

		if (!ctx->cur_src_pts_emitted && is_pic_sc) {
			emit_pts = true;
			pts_tag = avd_peek_pts_tag(ctx);
		}

		ret = rave_feed_sc_unit(dev, buf + sc0, unit_end - (size_t)sc0,
					strip_epb, emit_pts, pts_tag);
		if (ret == -EAGAIN) {
			ctx->cur_src_off = (size_t)sc0;
			return -EAGAIN;
		}

		if (emit_pts) {
			avd_record_pts(ctx, vbuf);
			ctx->cur_src_pts_emitted = true;
			ctx->frames_in_flight++;
		}

		if (sc1 < 0)
			break;
		pos = (size_t)sc1;
	}

	ctx->cur_src_off = 0;
	ctx->cur_src_pts_emitted = false;
	return 0;
}

int bcm7429_avd_rave_feed_eos(struct bcm7429_avd_dev *dev,
			      struct bcm7429_avd_ctx *ctx)
{
	static const u8 h264_aud[] = { 0x00, 0x00, 0x01, 0x09, 0x10 };
	static const u8 h264_eoseq[] = { 0x00, 0x00, 0x01, 0x0a };
	static const u8 h264_eostr[] = { 0x00, 0x00, 0x01, 0x0b, 0x00, 0x00, 0x00, 0x00 };
	static const u8 mpeg_eos[] = { 0x00, 0x00, 0x01, 0xb7 };
	static const u8 mpeg4_eos[] = { 0x00, 0x00, 0x01, 0xb1 };
	static const u8 vc1_eos[] = { 0x00, 0x00, 0x01, 0x0a };
	static const u8 h263_eos[] = { 0x00, 0x00, 0x80, 0x02 };
	static const u8 bcmv_eos[] = {
		0x42, 0x43, 0x4d, 0x56, 0x00, 0x00, 0x00, 0x0e,
		0x00, 0xff, 0x00, 0x00, 0x00, 0x00
	};
	u32 cdb_pa = (u32)dev->mem_pa + AVD_CDB_OFF;
	u32 itb_start, last_cdb_pa;

	if (rave_cdb_free(dev) < 256U || rave_itb_free(dev) < 256U)
		return -EAGAIN;

	switch (ctx->avd_proto) {
	case AVD_PROTO_H264:
		rave_feed_sc_unit(dev, h264_aud, sizeof(h264_aud), false, false, 0);
		rave_feed_sc_unit(dev, h264_eoseq, sizeof(h264_eoseq), false, false, 0);
		rave_feed_sc_unit(dev, h264_eostr, sizeof(h264_eostr), false, false, 0);
		break;
	case AVD_PROTO_MPEG1:
	case AVD_PROTO_MPEG2:
		rave_feed_sc_unit(dev, mpeg_eos, sizeof(mpeg_eos), false, false, 0);
		break;
	case AVD_PROTO_MPEG4:
		rave_feed_sc_unit(dev, mpeg4_eos, sizeof(mpeg4_eos), false, false, 0);
		rave_feed_sc_unit(dev, mpeg4_eos, sizeof(mpeg4_eos), false, false, 0);
		break;
	case AVD_PROTO_VC1_AP:
		rave_feed_sc_unit(dev, vc1_eos, sizeof(vc1_eos), false, false, 0);
		break;
	case AVD_PROTO_H263:
		rave_feed_h263_frame(dev, h263_eos, sizeof(h263_eos), false, 0);
		break;
	case AVD_PROTO_VP8: {
		u32 cdb_start = dev->cdb_wr;
		u32 word = 0, cnt = 0, cdb_written = 0;
		u32 base_pa = cdb_pa + cdb_start;
		size_t i;

		itb_start = dev->itb_wr;
		for (i = 0; i < sizeof(bcmv_eos); i++)
			cdb_push_byte(dev, bcmv_eos[i], &word, &cnt, &cdb_written);
		while (cnt != 0)
			cdb_push_byte(dev, 0x00, &word, &cnt, &cdb_written);

		rave_emit_itb(dev, 0x20000000U, base_pa, 0, 0);
		rave_emit_itb(dev, 0x21000000U, avd_peek_pts_tag(ctx), 0, 0);
		rave_commit(dev, cdb_start, cdb_written, itb_start, 32U);
		break;
	}
	default:
		break;
	}

	itb_start = dev->itb_wr;
	last_cdb_pa = (dev->cdb_wr >= 4U) ?
		      (cdb_pa + dev->cdb_wr - 4U) : (cdb_pa + AVD_CDB_SZ - 4U);

	rave_emit_itb(dev, 0x20000000U, last_cdb_pa, 0, 0);
	rave_emit_itb(dev, 0x70000000U, 0x00000001U, 0, 0);
	rave_commit(dev, 0, 0, itb_start, 32U);
	return 0;
}

/* ==================== Broadcom 128B Striped NV12 Detilers ==================== */

static void detile_luma_plane(const u8 *luma_src, u32 luma_sh,
			      u32 crop_x, u32 crop_y, u32 out_w, u32 out_h,
			      u8 *dst_y, u32 dst_bpl)
{
	const u32 stripe_w = 128U;
	const u32 col_stride = luma_sh * stripe_w;
	u32 y;

	for (y = 0; y < out_h; y++) {
		u32 sy = crop_y + y;
		u8 *dy = dst_y + (size_t)y * dst_bpl;
		u32 sx = crop_x;
		u32 rem = out_w;

		while (rem > 0) {
			u32 col = sx >> 7;
			u32 in_col = sx & 127U;
			u32 chunk = stripe_w - in_col;
			const u8 *row = luma_src + col * col_stride + sy * stripe_w;

			if (chunk > rem)
				chunk = rem;

			if (((in_col | (uintptr_t)dy) & 3U) == 0 && chunk >= 4U) {
				const u32 *s32 = (const u32 *)(row + in_col);
				u32 *d32 = (u32 *)dy;
				u32 n4 = chunk >> 2;
				u32 i;

				for (i = 0; i < n4; i++)
					d32[i] = swab32(s32[i]);

				dy += n4 << 2;
				in_col += n4 << 2;
				sx += n4 << 2;
				rem -= n4 << 2;
				chunk &= 3U;
			}

			while (chunk-- > 0) {
				*dy++ = row[in_col ^ 3U];
				in_col++;
				sx++;
				rem--;
			}
		}
	}
}

static void detile_chroma_nv12(const u8 *chroma_src, u32 chroma_sh,
			       u32 crop_x, u32 crop_y, u32 out_w, u32 out_h,
			       u8 *dst_uv, u32 dst_bpl)
{
	const u32 stripe_w = 128U;
	const u32 col_stride = chroma_sh * stripe_w;
	u32 out_ch = out_h >> 1;
	u32 crop_cy = crop_y >> 1;
	u32 crop_cx = crop_x & ~1U;
	u32 w_even = out_w & ~1U;
	u32 y;

	for (y = 0; y < out_ch; y++) {
		u32 cy = crop_cy + y;
		u8 *duv = dst_uv + (size_t)y * dst_bpl;
		u32 sx = crop_cx;
		u32 rem = w_even;

		while (rem > 0) {
			u32 col = sx >> 7;
			u32 in_col = sx & 127U;
			u32 chunk = stripe_w - in_col;
			const u8 *row = chroma_src + col * col_stride + cy * stripe_w;

			if (chunk > rem)
				chunk = rem;

			if (((in_col | (uintptr_t)duv) & 3U) == 0 && chunk >= 4U) {
				const u32 *s32 = (const u32 *)(row + in_col);
				u32 *d32 = (u32 *)duv;
				u32 n4 = chunk >> 2;
				u32 i;

				for (i = 0; i < n4; i++)
					d32[i] = swab32(s32[i]);

				duv += n4 << 2;
				in_col += n4 << 2;
				sx += n4 << 2;
				rem -= n4 << 2;
				chunk &= 3U;
			}

			while (chunk-- > 0) {
				*duv++ = row[in_col ^ 3U];
				in_col++;
				sx++;
				rem--;
			}
		}
	}
}

static void detile_chroma_yuv420(const u8 *chroma_src, u32 chroma_sh,
				 u32 crop_x, u32 crop_y, u32 out_w, u32 out_h,
				 u8 *dst_u, u8 *dst_v, u32 uv_bpl)
{
	const u32 stripe_w = 128U;
	const u32 col_stride = chroma_sh * stripe_w;
	u32 out_ch = out_h >> 1;
	u32 crop_cy = crop_y >> 1;
	u32 crop_cx = crop_x & ~1U;
	u32 w_even = out_w & ~1U;
	u32 y;

	for (y = 0; y < out_ch; y++) {
		u32 cy = crop_cy + y;
		u8 *du = dst_u + (size_t)y * uv_bpl;
		u8 *dv = dst_v + (size_t)y * uv_bpl;
		u32 sx = crop_cx;
		u32 rem = w_even;

		while (rem > 0) {
			u32 col = sx >> 7;
			u32 in_col = sx & 127U;
			u32 chunk = stripe_w - in_col;
			const u8 *row = chroma_src + col * col_stride + cy * stripe_w;

			if (chunk > rem)
				chunk = rem;

			if ((in_col & 3U) == 0 && chunk >= 8U) {
				const u32 *c32 = (const u32 *)(row + in_col);
				u32 n8 = chunk >> 3;
				u32 i;

				for (i = 0; i < n8; i++) {
					u32 cw0 = c32[i * 2];     /* Cb0 Cr0 Cb1 Cr1 */
					u32 cw1 = c32[i * 2 + 1]; /* Cb2 Cr2 Cb3 Cr3 */
					u32 uw = (cw0 >> 24)
					       | (cw0 & 0x0000ff00U)
					       | ((cw1 >> 8) & 0x00ff0000U)
					       | ((cw1 << 16) & 0xff000000U);
					u32 vw = ((cw0 >> 16) & 0x000000ffU)
					       | ((cw0 << 8) & 0x0000ff00U)
					       | (cw1 & 0x00ff0000U)
					       | (cw1 << 24);

					put_unaligned_le32(uw, du);
					put_unaligned_le32(vw, dv);
					du += 4;
					dv += 4;
				}
				in_col += n8 << 3;
				sx += n8 << 3;
				rem -= n8 << 3;
				chunk &= 7U;
			}

			while (chunk >= 2U) {
				*du++ = row[in_col ^ 3U];
				*dv++ = row[(in_col + 1U) ^ 3U];
				in_col += 2U;
				sx += 2U;
				rem -= 2U;
				chunk -= 2U;
			}
		}
	}
}

static void detile_yuyv(const u8 *luma_src, const u8 *chroma_src,
			u32 luma_sh, u32 chroma_sh,
			u32 crop_x, u32 crop_y, u32 out_w, u32 out_h,
			u8 *dst_yuyv, u32 dst_bpl)
{
	const u32 stripe_w = 128U;
	const u32 luma_col_stride = luma_sh * stripe_w;
	const u32 chroma_col_stride = chroma_sh * stripe_w;
	const u32 sx0 = crop_x & ~3U;
	const u32 w_even = out_w & ~1U;
	u32 y;

	for (y = 0; y < out_h; y++) {
		u32 sy = crop_y + y;
		u32 cy = sy >> 1;
		u8 *dst = dst_yuyv + (size_t)y * dst_bpl;
		u32 sx = sx0;
		u32 rem = w_even;

		while (rem > 0) {
			u32 col = sx >> 7;
			u32 in_col = sx & 127U;
			u32 chunk = stripe_w - in_col;
			const u32 *l32;
			const u32 *c32;
			u32 n4, i;

			if (chunk > rem)
				chunk = rem;

			l32 = (const u32 *)(luma_src + col * luma_col_stride +
					    sy * stripe_w + in_col);
			c32 = (const u32 *)(chroma_src + col * chroma_col_stride +
					    cy * stripe_w + in_col);
			n4 = chunk >> 2;

			for (i = 0; i < n4; i++) {
				u32 lw = l32[i]; /* 0xY0_Y1_Y2_Y3 */
				u32 cw = c32[i]; /* 0xCb0_Cr0_Cb1_Cr1 */
				u32 p0 = (lw >> 24)
				       | ((cw >> 16) & 0x0000ff00U)
				       | (lw & 0x00ff0000U)
				       | ((cw << 8) & 0xff000000U);
				u32 p1 = ((lw >> 8) & 0x000000ffU)
				       | (cw & 0x0000ff00U)
				       | ((lw << 16) & 0x00ff0000U)
				       | (cw << 24);

				put_unaligned_le32(p0, dst);
				put_unaligned_le32(p1, dst + 4);
				dst += 8;
			}
			if (chunk & 2U) {
				u32 lw = l32[n4];
				u32 cw = c32[n4];
				u32 p0 = (lw >> 24)
				       | ((cw >> 16) & 0x0000ff00U)
				       | (lw & 0x00ff0000U)
				       | ((cw << 8) & 0xff000000U);

				put_unaligned_le32(p0, dst);
				dst += 4;
			}
			sx += chunk;
			rem -= chunk;
		}
	}
}

/* ==================== M2MC 2D Hardware Destriping Engine ==================== */

static bool use_m2mc = true;
module_param(use_m2mc, bool, 0644);
MODULE_PARM_DESC(use_m2mc, "Use M2MC 2D hardware destriping when available (default: true)");

#define M2MC_PKT_GRP_ALL		0x7ff2U
#define M2MC_PKT_STRIDE			512U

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

static inline u32 m2mc_rd(struct bcm7429_avd_dev *dev, u32 off)
{
	return __raw_readl(dev->m2mc_mmio + off);
}

static inline void m2mc_wr(struct bcm7429_avd_dev *dev, u32 off, u32 val)
{
	__raw_writel(val, dev->m2mc_mmio + off);
	wmb();
}

static void m2mc_hw_reset(struct bcm7429_avd_dev *dev)
{
	int i;

	m2mc_wr(dev, M2MC_GFX_RGR_SW_RESET_0, 2U);
	m2mc_wr(dev, M2MC_GFX_RGR_SW_RESET_0, 0U);
	m2mc_wr(dev, M2MC_SW_RESET_WAIT, 1U);
	for (i = 0; i < 10000; i++) {
		if (m2mc_rd(dev, M2MC_BLIT_STATUS) == 0U)
			break;
		udelay(1);
	}
	m2mc_wr(dev, M2MC_GFX_RGR_SW_RESET_0, 2U);
	m2mc_wr(dev, M2MC_GFX_RGR_SW_RESET_0, 0U);
	m2mc_wr(dev, M2MC_GFX_L2_CLEAR, M2MC_GFX_L2_M2MC_BIT);
}

irqreturn_t bcm7429_avd_m2mc_isr(int irq, void *priv)
{
	struct bcm7429_avd_dev *dev = priv;
	u32 stat;

	if (!dev->m2mc_mmio)
		return IRQ_NONE;

	stat = m2mc_rd(dev, M2MC_GFX_L2_STATUS);
	if (!(stat & M2MC_GFX_L2_M2MC_BIT))
		return IRQ_NONE;

	m2mc_wr(dev, M2MC_GFX_L2_CLEAR, M2MC_GFX_L2_M2MC_BIT);
	if (m2mc_rd(dev, M2MC_LIST_STATUS) & 2U)
		complete(&dev->m2mc_done);
	return IRQ_HANDLED;
}

void bcm7429_avd_m2mc_init(struct bcm7429_avd_dev *dev)
{
	u32 rev;

	dev->m2mc_ready = false;
	if (!dev->m2mc_mmio || dev->mem_size < AVD_M2MC_STAGE_OFF + AVD_M2MC_STAGE_SZ)
		return;

	/* Ungate M2MC clocks and ensure GFX SRAM is powered up */
	if (dev->clk_mmio) {
		__raw_writel(__raw_readl(dev->clk_mmio + CLKGEN_GFX_M2MC_SRAM) & ~0x1U,
			     dev->clk_mmio + CLKGEN_GFX_M2MC_SRAM);
		__raw_writel(__raw_readl(dev->clk_mmio + CLKGEN_GFX_M2MC_CLKS) | 0x1fU,
			     dev->clk_mmio + CLKGEN_GFX_M2MC_CLKS);
		wmb();
		udelay(10);
	}

	rev = m2mc_rd(dev, M2MC_REVISION);
	if (!rev || rev == 0xffffffffU) {
		dev_warn(dev->dev, "M2MC revision 0x%08x invalid; using CPU detiler\n", rev);
		return;
	}

	m2mc_hw_reset(dev);
	if (dev->m2mc_irq > 0)
		m2mc_wr(dev, M2MC_GFX_L2_MASK_CLEAR, M2MC_GFX_L2_M2MC_BIT);

	dev->m2mc_ready = true;
	dev_info(dev->dev, "M2MC 2D hardware destriper ready (rev=0x%02x, irq=%d)\n",
		 rev, dev->m2mc_irq);
}

static void m2mc_state_init(struct bcm7429_m2mc_state *st, u32 dummy_pa)
{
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
	st->out_fmt_def2 = 0x00000000U;

	st->blend_color_op = 0x00000201U;
	st->blend_alpha_op = 0x00000205U;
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

static void m2mc_emit_pkt(struct bcm7429_avd_dev *dev, u32 pkt_slot,
			  const struct bcm7429_m2mc_state *st, u32 next_pa)
{
	u32 __iomem *p = (u32 __iomem *)(dev->mem_uc + AVD_M2MC_PKT_OFF +
					 pkt_slot * M2MC_PKT_STRIDE);
	const u32 *src = (const u32 *)st;
	u32 i;

	__raw_writel(next_pa, &p[0]);
	__raw_writel(M2MC_PKT_GRP_ALL, &p[1]);
	for (i = 0; i < sizeof(*st) / sizeof(u32); i++)
		__raw_writel(src[i], &p[2 + i]);
}

static int m2mc_run_list(struct bcm7429_avd_dev *dev, u32 first_pkt_pa)
{
	unsigned long deadline;

	wmb();
	m2mc_wr(dev, M2MC_GFX_L2_CLEAR, M2MC_GFX_L2_M2MC_BIT);
	reinit_completion(&dev->m2mc_done);

	/* Stop previous list so LIST_STATUS resets before latching FIRST_PKT */
	m2mc_wr(dev, M2MC_LIST_CTRL, 0U);
	(void)m2mc_rd(dev, M2MC_LIST_STATUS);
	m2mc_wr(dev, M2MC_LIST_FIRST_PKT, first_pkt_pa);
	m2mc_wr(dev, M2MC_LIST_CTRL, 6U);

	if (dev->m2mc_irq > 0) {
		if (!wait_for_completion_timeout(&dev->m2mc_done,
						 msecs_to_jiffies(50))) {
			if (!((m2mc_rd(dev, M2MC_LIST_STATUS) & 2U) &&
			      m2mc_rd(dev, M2MC_BLIT_STATUS) == 0U)) {
				dev_warn_ratelimited(dev->dev,
						     "M2MC IRQ timeout (LSTAT=0x%x BSTAT=0x%x)\n",
						     m2mc_rd(dev, M2MC_LIST_STATUS),
						     m2mc_rd(dev, M2MC_BLIT_STATUS));
				m2mc_hw_reset(dev);
				return -ETIMEDOUT;
			}
		}
	}

	deadline = jiffies + msecs_to_jiffies(50);
	while (!((m2mc_rd(dev, M2MC_LIST_STATUS) & 2U) &&
		 m2mc_rd(dev, M2MC_BLIT_STATUS) == 0U)) {
		if (time_after(jiffies, deadline)) {
			dev_warn_ratelimited(dev->dev,
					     "M2MC poll timeout (LSTAT=0x%x BSTAT=0x%x)\n",
					     m2mc_rd(dev, M2MC_LIST_STATUS),
					     m2mc_rd(dev, M2MC_BLIT_STATUS));
			m2mc_hw_reset(dev);
			return -ETIMEDOUT;
		}
		usleep_range(100, 250);
	}

	return 0;
}

static int bcm7429_avd_m2mc_detile(struct bcm7429_avd_dev *dev,
				   u32 luma_pa, u32 chroma_pa,
				   u32 luma_sh, u32 chroma_sh,
				   u32 crop_x, u32 crop_y,
				   u32 out_w, u32 out_h,
				   u32 pixfmt, u32 dst_pa, u32 dst_bpl)
{
	u32 pkt0_pa = (u32)dev->mem_pa + AVD_M2MC_PKT_OFF;
	u32 pkt1_pa = pkt0_pa + M2MC_PKT_STRIDE;
	u32 pkt2_pa = pkt0_pa + 2U * M2MC_PKT_STRIDE;
	u32 dummy_pa = (u32)dev->mem_pa + AVD_M2MC_DUMMY_OFF;
	struct bcm7429_m2mc_state st;
	u32 uv_w = out_w >> 1;
	u32 uv_h = out_h >> 1;
	u32 cx = crop_x & ~1U;
	u32 cy = crop_y & ~1U;

	switch (pixfmt) {
	case V4L2_PIX_FMT_NV12:
		/* Packet 0: Striped Y8 -> Linear Y8 */
		m2mc_state_init(&st, dummy_pa);
		st.src_addr_0 = luma_pa;
		st.src_stride_0 = 128U;
		st.src_fmt_def1 = 0x000f0800U;
		st.src_fmt_def3 = 0x00211600U;
		st.out_addr_0 = dst_pa;
		st.out_stride_0 = dst_bpl;
		st.out_fmt_def1 = 0x00000800U;
		st.out_fmt_def3 = 0x00001600U;
		st.blit_header = 0x00004000U;
		st.blit_src_tl = (cy << 16) | cx;
		st.blit_src_sz = (out_w << 16) | out_h;
		st.blit_src_tl_1 = st.blit_src_tl;
		st.blit_src_sz_1 = st.blit_src_sz;
		st.blit_stripe_hw_0 = (luma_sh << 16) | 1U;
		st.blit_stripe_hw_1 = (chroma_sh << 16) | 1U;
		st.blit_dst_sz = st.blit_src_sz;
		st.blit_out_sz = st.blit_src_sz;
		m2mc_emit_pkt(dev, 0, &st, pkt1_pa);

		/* Packet 1: Striped Cb8_Cr8 -> Linear NV12 [Cb,Cr] */
		m2mc_state_init(&st, dummy_pa);
		st.src_addr_0 = chroma_pa;
		st.src_stride_0 = 128U;
		st.src_fmt_def1 = 0x000f0088U;
		st.src_fmt_def2 = 0x00000800U;
		st.src_fmt_def3 = 0x00211800U;
		st.out_addr_0 = dst_pa + dst_bpl * out_h;
		st.out_stride_0 = dst_bpl;
		st.out_fmt_def1 = 0x00000088U;
		st.out_fmt_def2 = 0x00000008U;
		st.out_fmt_def3 = 0x00001800U;
		st.blit_header = 0x00004000U;
		st.blit_src_tl = ((cy >> 1) << 16) | (cx >> 1);
		st.blit_src_sz = (uv_w << 16) | uv_h;
		st.blit_src_tl_1 = st.blit_src_tl;
		st.blit_src_sz_1 = st.blit_src_sz;
		st.blit_stripe_hw_0 = (chroma_sh << 16) | 1U;
		st.blit_stripe_hw_1 = (chroma_sh << 16) | 1U;
		st.blit_dst_sz = st.blit_src_sz;
		st.blit_out_sz = st.blit_src_sz;
		m2mc_emit_pkt(dev, 1, &st, 1U);

		return m2mc_run_list(dev, pkt0_pa);

	case V4L2_PIX_FMT_YUV420: {
		u32 uv_bpl = dst_bpl >> 1;
		u32 u_pa = dst_pa + dst_bpl * out_h;
		u32 v_pa = u_pa + uv_bpl * uv_h;

		/* Packet 0: Striped Y8 -> Linear Y8 */
		m2mc_state_init(&st, dummy_pa);
		st.src_addr_0 = luma_pa;
		st.src_stride_0 = 128U;
		st.src_fmt_def1 = 0x000f0800U;
		st.src_fmt_def3 = 0x00211600U;
		st.out_addr_0 = dst_pa;
		st.out_stride_0 = dst_bpl;
		st.out_fmt_def1 = 0x00000800U;
		st.out_fmt_def3 = 0x00001600U;
		st.blit_header = 0x00004000U;
		st.blit_src_tl = (cy << 16) | cx;
		st.blit_src_sz = (out_w << 16) | out_h;
		st.blit_src_tl_1 = st.blit_src_tl;
		st.blit_src_sz_1 = st.blit_src_sz;
		st.blit_stripe_hw_0 = (luma_sh << 16) | 1U;
		st.blit_stripe_hw_1 = (chroma_sh << 16) | 1U;
		st.blit_dst_sz = st.blit_src_sz;
		st.blit_out_sz = st.blit_src_sz;
		m2mc_emit_pkt(dev, 0, &st, pkt1_pa);

		/* Packet 1: Striped Cb8_Cr8 -> Linear U (Cb8) */
		m2mc_state_init(&st, dummy_pa);
		st.src_addr_0 = chroma_pa;
		st.src_stride_0 = 128U;
		st.src_fmt_def1 = 0x000f0088U;
		st.src_fmt_def2 = 0x00000800U;
		st.src_fmt_def3 = 0x00211800U;
		st.out_addr_0 = u_pa;
		st.out_stride_0 = uv_bpl;
		st.out_fmt_def1 = 0x00000080U;
		st.out_fmt_def3 = 0x00001a00U;
		st.blit_header = 0x00004000U;
		st.blit_src_tl = ((cy >> 1) << 16) | (cx >> 1);
		st.blit_src_sz = (uv_w << 16) | uv_h;
		st.blit_src_tl_1 = st.blit_src_tl;
		st.blit_src_sz_1 = st.blit_src_sz;
		st.blit_stripe_hw_0 = (chroma_sh << 16) | 1U;
		st.blit_stripe_hw_1 = (chroma_sh << 16) | 1U;
		st.blit_dst_sz = st.blit_src_sz;
		st.blit_out_sz = st.blit_src_sz;
		m2mc_emit_pkt(dev, 1, &st, pkt2_pa);

		/* Packet 2: Striped Cb8_Cr8 -> Linear V (Cr8) */
		st.out_addr_0 = v_pa;
		st.out_fmt_def1 = 0x00000008U;
		st.out_fmt_def3 = 0x00001c00U;
		m2mc_emit_pkt(dev, 2, &st, 1U);

		return m2mc_run_list(dev, pkt0_pa);
	}

	case V4L2_PIX_FMT_YUYV: {
		u32 out_sw = (out_w > 120U) ? 120U : (out_w & ~1U);

		/* Single dual-plane destripe + 4:2:0 -> 4:2:2 YUYV packet */
		m2mc_state_init(&st, dummy_pa);
		st.src_addr_0 = luma_pa;
		st.src_stride_0 = 128U;
		st.src_addr_1 = chroma_pa;
		st.src_stride_1 = 128U;
		st.src_fmt_def1 = 0x000f0800U;
		st.src_fmt_def3 = 0x00211600U;
		st.src1_fmt_def1 = 0x000f0088U;
		st.src1_fmt_def2 = 0x00000800U;
		st.src1_fmt_def3 = 0x00211800U;
		st.out_addr_0 = dst_pa;
		st.out_stride_0 = dst_bpl;
		st.out_fmt_def1 = 0x00048888U;
		st.out_fmt_def2 = 0x00100818U;
		st.blit_header = 0x80004000U;
		st.blit_src_tl = (cy << 16) | cx;
		st.blit_src_sz = (out_w << 16) | out_h;
		st.blit_src_tl_1 = ((cy >> 1) << 16) | (cx >> 1);
		st.blit_src_sz_1 = (uv_w << 16) | uv_h;
		st.blit_stripe_hw_0 = (luma_sh << 16) | 1U;
		st.blit_stripe_hw_1 = (chroma_sh << 16) | 1U;
		st.blit_dst_sz = st.blit_src_sz;
		st.blit_out_sz = st.blit_src_sz;
		st.blit_in_stripe_w = out_sw << 16;
		st.blit_in_stripe_w_1 = (out_sw >> 1) << 16;
		st.blit_out_stripe_w = out_sw;
		st.blit_stripe_ovl = 4U;
		st.blit_stripe_ovl_1 = 4U;
		st.blit_ctrl = (out_w > 128U) ? 0x00010000U : 0x00000000U;
		st.scaler_ctrl = 0x00000016U;
		st.h_step = 0x00100000U;
		st.h1_init_phase = 0x00fc0000U; /* -0.25: centered chroma */
		st.h1_step = 0x00080000U;
		st.v_step = 0x00100000U;
		st.v1_step = 0x00080000U;
		m2mc_emit_pkt(dev, 0, &st, 1U);

		return m2mc_run_list(dev, pkt0_pa);
	}

	default:
		return -EINVAL;
	}
}

void bcm7429_avd_detile_frame(struct bcm7429_avd_dev *dev,
			      u32 luma_pa, u32 chroma_pa,
			      u32 luma_sh, u32 chroma_sh,
			      u32 crop_x, u32 crop_y,
			      u32 out_w, u32 out_h,
			      u32 pixfmt, u8 *dst, dma_addr_t dst_pa,
			      u32 dst_bpl, u32 dst_size)
{
	u32 n_stripes, luma_bytes, chroma_bytes;
	const u8 *luma_c, *chroma_c;

	if (!dst || !dst_size)
		return;

	/* Fast path: M2MC 2D hardware destriping (zero-copy into CMA capture buf) */
	if (use_m2mc && dev->m2mc_ready && !(out_w & 1U) && !(out_h & 1U) &&
	    !(dst_bpl & 1U)) {
		if (dst_pa && dst_pa + dst_size <= 0x10000000ULL) {
			dma_sync_single_for_device(dev->dev, dst_pa, dst_size,
						   DMA_FROM_DEVICE);
			if (bcm7429_avd_m2mc_detile(dev, luma_pa, chroma_pa,
						    luma_sh, chroma_sh,
						    crop_x, crop_y,
						    out_w, out_h, pixfmt,
						    (u32)dst_pa, dst_bpl) == 0) {
				dma_sync_single_for_cpu(dev->dev, dst_pa, dst_size,
							DMA_FROM_DEVICE);
				return;
			}
		} else if (dst_size <= AVD_M2MC_STAGE_SZ) {
			u32 stage_pa = (u32)dev->mem_pa + AVD_M2MC_STAGE_OFF;
			void *stage_va = (u8 *)dev->mem_cached + AVD_M2MC_STAGE_OFF;

			bcm7429_avd_cache_inv(dev, stage_pa, dst_size);
			if (bcm7429_avd_m2mc_detile(dev, luma_pa, chroma_pa,
						    luma_sh, chroma_sh,
						    crop_x, crop_y,
						    out_w, out_h, pixfmt,
						    stage_pa, dst_bpl) == 0) {
				bcm7429_avd_cache_inv(dev, stage_pa, dst_size);
				memcpy(dst, stage_va, dst_size);
				return;
			}
		}
	}

	/* Fallback path: cached CPU 32-bit word detiling */
	n_stripes = (crop_x + out_w + 127U) >> 7;
	luma_bytes = n_stripes * luma_sh * 128U;
	chroma_bytes = n_stripes * chroma_sh * 128U;
	luma_c = bcm7429_avd_pa_to_cached(dev, luma_pa);
	chroma_c = bcm7429_avd_pa_to_cached(dev, chroma_pa);

	if (!luma_c || !chroma_c)
		return;

	/* Invalidate MIPS32 L1/L2 cache lines before cached word detiling */
	bcm7429_avd_cache_inv(dev, luma_pa, luma_bytes);
	bcm7429_avd_cache_inv(dev, chroma_pa, chroma_bytes);

	switch (pixfmt) {
	case V4L2_PIX_FMT_NV12:
		detile_luma_plane(luma_c, luma_sh, crop_x, crop_y, out_w, out_h,
				  dst, dst_bpl);
		detile_chroma_nv12(chroma_c, chroma_sh, crop_x, crop_y,
				   out_w, out_h,
				   dst + (size_t)dst_bpl * out_h, dst_bpl);
		break;
	case V4L2_PIX_FMT_YUV420: {
		u32 uv_bpl = dst_bpl >> 1;
		u8 *dst_u = dst + (size_t)dst_bpl * out_h;
		u8 *dst_v = dst_u + (size_t)uv_bpl * (out_h >> 1);

		detile_luma_plane(luma_c, luma_sh, crop_x, crop_y, out_w, out_h,
				  dst, dst_bpl);
		detile_chroma_yuv420(chroma_c, chroma_sh, crop_x, crop_y,
				     out_w, out_h, dst_u, dst_v, uv_bpl);
		break;
	}
	case V4L2_PIX_FMT_YUYV:
		detile_yuyv(luma_c, chroma_c, luma_sh, chroma_sh,
			    crop_x, crop_y, out_w, out_h, dst, dst_bpl);
		break;
	default:
		break;
	}
}
