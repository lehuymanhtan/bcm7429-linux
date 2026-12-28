// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM7429 AUD_FMM (BF + SRC + DP + HIFIDAC + HDMI MAI) ALSA PCM Driver
 * for Broadcom BCM7429B0 STB
 *
 * Drives simultaneous uncompressed stereo PCM DMA output to:
 *   - HDMI TX MAI audio packetizer (via AUD_FMM_SRC 1 -> MAI)
 *   - Analog RCA L/R stereo output (via AUD_FMM_SRC 0 -> HIFIDAC0)
 * Zero DSP firmware required.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#include "bcm7429_audio_init.h"

#define BCM7429_AUD_MMIO_BASE	0x10400000U
#define BCM7429_AUD_MMIO_SIZE	0x00500000U /* Covers 0x10400000..0x108fffff */

#define BCM7429_MAX_RING_BYTES	(256 * 1024)
#define BCM7429_POLL_NS		(2 * NSEC_PER_MSEC) /* 2 ms hrtimer DMA feed/pointer update */

struct bcm7429_audio {
	struct snd_card *card;
	struct snd_pcm *pcm;
	struct snd_pcm_substream *substream;
	void __iomem *mmio;

	spinlock_t lock;
	struct hrtimer timer;
	bool running;
	bool hw_inited;

	dma_addr_t ring_pa;
	u32 ring_bytes;
	u32 last_rd_off;

	/* Hardware write pointer tracking (bit 31 = wrap toggle) */
	u32 wr_off;
	u32 wr_wrap;
	snd_pcm_uframes_t committed_appl_ptr;

	/* Cumulative frame counter for exact period_elapsed reporting */
	u64 played_frames;
	u64 next_period_frame;
	u32 period_frames;
};

static inline u32 aud_r32(struct bcm7429_audio * chip, u32 pa)
{
	return __raw_readl(chip->mmio + (pa - BCM7429_AUD_MMIO_BASE));
}

static inline void aud_w32(struct bcm7429_audio *chip, u32 pa, u32 val)
{
	__raw_writel(val, chip->mmio + (pa - BCM7429_AUD_MMIO_BASE));
}

static inline void aud_rmw32(struct bcm7429_audio *chip, u32 pa, u32 mask_and, u32 mask_or)
{
	aud_w32(chip, pa, (aud_r32(chip, pa) & mask_and) | mask_or);
}

static void bcm7429_audio_hw_init_once(struct bcm7429_audio *chip)
{
	size_t i;

	if (chip->hw_inited)
		return;

	/* Program CLKGEN audio clocks, SUN_TOP_CTRL aio reset, and AUD_FMM datapath */
	for (i = 0; i < ARRAY_SIZE(bcm7429_aud_init_ops); i++) {
		u8 op  = bcm7429_aud_init_ops[i].op;
		u32 r  = bcm7429_aud_init_ops[i].reg;
		u32 a1 = bcm7429_aud_init_ops[i].a1;
		u32 a2 = bcm7429_aud_init_ops[i].a2;

		if (op == 1U)
			aud_w32(chip, r, a1);
		else
			aud_rmw32(chip, r, ~a1, a2);

		if (r == 0x10404318U || r == 0x1040431cU || r == 0x10880004U)
			udelay(200);
	}

	/* Ensure HDMI TX Audio InfoFrame + MAI audio packetizer are enabled */
	for (i = 0; i < ARRAY_SIZE(bcm7429_hdmi_audio_en); i++)
		aud_w32(chip, bcm7429_hdmi_audio_en[i].reg, bcm7429_hdmi_audio_en[i].val);

	chip->hw_inited = true;
}

static void bcm7429_audio_set_rate(struct bcm7429_audio *chip, u32 rate)
{
	u32 num = 1, den = 1, scale = 0x01000000U;
	bool found = false;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(bcm7429_src_rates); i++) {
		if (bcm7429_src_rates[i].rate == rate) {
			num   = bcm7429_src_rates[i].num;
			den   = bcm7429_src_rates[i].den;
			scale = bcm7429_src_rates[i].scale;
			found = true;
			break;
		}
	}

	if (!found && rate > 0) {
		num = rate;
		den = 48000U;
		while (!(num & 1U) && !(den & 1U)) {
			num >>= 1;
			den >>= 1;
		}
		while ((num % 3U) == 0 && (den % 3U) == 0) {
			num /= 3U;
			den /= 3U;
		}
		while ((num % 5U) == 0 && (den % 5U) == 0) {
			num /= 5U;
			den /= 5U;
		}
		scale = 0x01000000U / (den ? den : 1U);
	}

	/* SRC 0 -> HIFIDAC (Analog RCA L/R) */
	aud_w32(chip, 0x108a2ae0U, num);
	aud_w32(chip, 0x108a2ae4U, den);
	aud_w32(chip, 0x108a2ae8U, scale);
	aud_rmw32(chip, 0x108a2800U, ~0x7U, 0x6U);

	/* SRC 1 -> MAI (HDMI Audio) */
	aud_w32(chip, 0x108a2aecU, num);
	aud_w32(chip, 0x108a2af0U, den);
	aud_w32(chip, 0x108a2af4U, scale);
	aud_rmw32(chip, 0x108a2804U, ~0x7U, 0x6U);
}

/* Push newly written ALSA appl_ptr samples to AUD_FMM_BF WRADDR (lock held) */
static void bcm7429_audio_feed_hw_locked(struct bcm7429_audio *chip,
					 struct snd_pcm_runtime *runtime)
{
	snd_pcm_uframes_t appl_ptr = READ_ONCE(runtime->control->appl_ptr);
	snd_pcm_sframes_t delta = appl_ptr - chip->committed_appl_ptr;
	u32 bytes;

	if (delta < 0)
		delta += runtime->boundary;
	if (delta <= 0)
		return;

	if ((snd_pcm_uframes_t)delta > runtime->buffer_size)
		delta = runtime->buffer_size;

	bytes = frames_to_bytes(runtime, delta);
	if (!bytes)
		return;

	wmb();
	chip->wr_off += bytes;
	while (chip->wr_off >= chip->ring_bytes) {
		chip->wr_off -= chip->ring_bytes;
		chip->wr_wrap ^= 1U;
	}
	chip->committed_appl_ptr = appl_ptr;

	aud_w32(chip, 0x108a0804U, (chip->wr_wrap << 31) | ((u32)chip->ring_pa + chip->wr_off));
	aud_w32(chip, 0x108a0244U, 0x00000001U);
}

static u32 bcm7429_audio_update_rd_locked(struct bcm7429_audio *chip)
{
	u32 rd_pa = aud_r32(chip, 0x108a0800U) & 0x7fffffffU;
	u32 rd_off = chip->last_rd_off;
	u32 diff_bytes;

	if (rd_pa >= (u32)chip->ring_pa && rd_pa < (u32)chip->ring_pa + chip->ring_bytes)
		rd_off = rd_pa - (u32)chip->ring_pa;

	/* Align to 4-byte stereo 16-bit frame */
	rd_off &= ~3U;

	if (rd_off >= chip->last_rd_off)
		diff_bytes = rd_off - chip->last_rd_off;
	else
		diff_bytes = chip->ring_bytes - chip->last_rd_off + rd_off;

	chip->last_rd_off = rd_off;
	chip->played_frames += (diff_bytes >> 2);
	return rd_off;
}

static enum hrtimer_restart bcm7429_audio_timer_cb(struct hrtimer *t)
{
	struct bcm7429_audio *chip = container_of(t, struct bcm7429_audio, timer);
	struct snd_pcm_substream *substream;
	unsigned long flags;
	bool elapsed = false;

	spin_lock_irqsave(&chip->lock, flags);
	substream = chip->substream;
	if (!chip->running || !substream || !substream->runtime) {
		spin_unlock_irqrestore(&chip->lock, flags);
		return HRTIMER_NORESTART;
	}

	bcm7429_audio_feed_hw_locked(chip, substream->runtime);
	bcm7429_audio_update_rd_locked(chip);

	if (chip->played_frames >= chip->next_period_frame) {
		elapsed = true;
		while (chip->played_frames >= chip->next_period_frame)
			chip->next_period_frame += chip->period_frames;
	}
	spin_unlock_irqrestore(&chip->lock, flags);

	if (elapsed)
		snd_pcm_period_elapsed(substream);

	hrtimer_forward_now(t, ns_to_ktime(BCM7429_POLL_NS));
	return HRTIMER_RESTART;
}

static const struct snd_pcm_hardware bcm7429_pcm_hw = {
	.info = (SNDRV_PCM_INFO_MMAP |
		 SNDRV_PCM_INFO_MMAP_VALID |
		 SNDRV_PCM_INFO_INTERLEAVED |
		 SNDRV_PCM_INFO_BLOCK_TRANSFER),
	.formats =		SNDRV_PCM_FMTBIT_S16_LE,
	.rates =		(SNDRV_PCM_RATE_8000_192000 | SNDRV_PCM_RATE_KNOT),
	.rate_min =		8000,
	.rate_max =		192000,
	.channels_min =		2,
	.channels_max =		2,
	.buffer_bytes_max =	BCM7429_MAX_RING_BYTES,
	.period_bytes_min =	1024,
	.period_bytes_max =	64 * 1024,
	.periods_min =		2,
	.periods_max =		64,
};

static int bcm7429_pcm_open(struct snd_pcm_substream *substream)
{
	struct bcm7429_audio *chip = snd_pcm_substream_chip(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	int err;

	runtime->hw = bcm7429_pcm_hw;

	/* AUD_FMM_BF ENDADDR requires 256-byte alignment */
	err = snd_pcm_hw_constraint_step(runtime, 0, SNDRV_PCM_HW_PARAM_BUFFER_BYTES, 256);
	if (err < 0)
		return err;

	err = snd_pcm_hw_constraint_step(runtime, 0, SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 64);
	if (err < 0)
		return err;

	err = snd_pcm_hw_constraint_integer(runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (err < 0)
		return err;

	chip->substream = substream;
	return 0;
}

static int bcm7429_pcm_close(struct snd_pcm_substream *substream)
{
	struct bcm7429_audio *chip = snd_pcm_substream_chip(substream);
	unsigned long flags;

	hrtimer_cancel(&chip->timer);
	spin_lock_irqsave(&chip->lock, flags);
	chip->running = false;
	chip->substream = NULL;
	spin_unlock_irqrestore(&chip->lock, flags);
	return 0;
}

static int bcm7429_pcm_prepare(struct snd_pcm_substream *substream)
{
	struct bcm7429_audio *chip = snd_pcm_substream_chip(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	unsigned long flags;
	u32 ring_pa, ring_sz;

	hrtimer_cancel(&chip->timer);

	spin_lock_irqsave(&chip->lock, flags);
	chip->running = false;

	bcm7429_audio_hw_init_once(chip);

	/* Re-assert HDMI Audio InfoFrame + MAI enable in case fbdev changed video mode */
	for (size_t i = 0; i < ARRAY_SIZE(bcm7429_hdmi_audio_en); i++)
		aud_w32(chip, bcm7429_hdmi_audio_en[i].reg, bcm7429_hdmi_audio_en[i].val);

	/* Stop channels 0 & 1 before reprogramming ringbuffer addresses */
	aud_w32(chip, 0x108a00c0U, 0x00000000U);
	aud_w32(chip, 0x108a00c4U, 0x00000000U);
	aud_w32(chip, 0x108a0048U, 0x81002820U);
	aud_w32(chip, 0x108a004cU, 0x81006820U);

	bcm7429_audio_set_rate(chip, runtime->rate);

	ring_pa = (u32)runtime->dma_addr;
	ring_sz = snd_pcm_lib_buffer_bytes(substream);

	chip->ring_pa           = ring_pa;
	chip->ring_bytes        = ring_sz;
	chip->last_rd_off       = 0;
	chip->wr_off            = 0;
	chip->wr_wrap           = 0;
	chip->committed_appl_ptr = 0;
	chip->played_frames     = 0;
	chip->period_frames     = runtime->period_size;
	chip->next_period_frame = runtime->period_size;

	/* Program RINGBUF_0 (SRC 0 -> HIFIDAC RCA) */
	aud_w32(chip, 0x108a00fcU, 0x00000000U);
	aud_w32(chip, 0x108a0800U, ring_pa);
	aud_w32(chip, 0x108a0804U, ring_pa);
	aud_w32(chip, 0x108a0808U, ring_pa);
	aud_w32(chip, 0x108a080cU, ring_pa + ring_sz - 1U);
	aud_w32(chip, 0x108a0810U, ring_sz / 2U);
	aud_w32(chip, 0x108a0814U, 0x00000000U);
	aud_w32(chip, 0x108a0818U, 0x00000000U);
	aud_w32(chip, 0x108a081cU, 0x80000000U);
	aud_w32(chip, 0x108a0820U, 0x00000000U);
	aud_w32(chip, 0x108a0824U, 0x00000000U);
	aud_w32(chip, 0x108a0828U, 0x00000000U);
	aud_w32(chip, 0x108a082cU, 0x00000000U);
	aud_w32(chip, 0x108a0084U, 0x000000e4U);

	/* Program RINGBUF_1 (shared ringbuffer -> SRC 1 -> HDMI MAI) */
	aud_w32(chip, 0x108a0100U, 0x00000001U);
	aud_w32(chip, 0x108a0830U, ring_pa);
	aud_w32(chip, 0x108a0834U, ring_pa);
	aud_w32(chip, 0x108a0838U, ring_pa);
	aud_w32(chip, 0x108a083cU, ring_pa + ring_sz - 1U);
	aud_w32(chip, 0x108a0840U, ring_sz / 2U);
	aud_w32(chip, 0x108a0844U, 0x00000000U);
	aud_w32(chip, 0x108a0848U, 0x00000000U);
	aud_w32(chip, 0x108a084cU, 0x80000000U);
	aud_w32(chip, 0x108a0850U, 0x00000000U);
	aud_w32(chip, 0x108a0854U, 0x00000000U);
	aud_w32(chip, 0x108a0858U, 0x00000000U);
	aud_w32(chip, 0x108a085cU, 0x00000000U);
	aud_w32(chip, 0x108a0088U, 0x000000e4U);

	spin_unlock_irqrestore(&chip->lock, flags);
	return 0;
}

static int bcm7429_pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct bcm7429_audio *chip = snd_pcm_substream_chip(substream);
	unsigned long flags;

	spin_lock_irqsave(&chip->lock, flags);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		aud_w32(chip, 0x108a0048U, 0x81002821U);
		aud_w32(chip, 0x108a00c0U, 0x00000001U);
		aud_w32(chip, 0x108a004cU, 0x81006821U);
		aud_w32(chip, 0x108a00c4U, 0x00000001U);
		bcm7429_audio_feed_hw_locked(chip, substream->runtime);
		aud_w32(chip, 0x108a0244U, 0x00000001U);
		chip->running = true;
		hrtimer_start(&chip->timer, ns_to_ktime(BCM7429_POLL_NS), HRTIMER_MODE_REL);
		break;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		chip->running = false;
		aud_w32(chip, 0x108a00c0U, 0x00000000U);
		aud_w32(chip, 0x108a00c4U, 0x00000000U);
		break;

	default:
		spin_unlock_irqrestore(&chip->lock, flags);
		return -EINVAL;
	}
	spin_unlock_irqrestore(&chip->lock, flags);
	return 0;
}

static snd_pcm_uframes_t bcm7429_pcm_pointer(struct snd_pcm_substream *substream)
{
	struct bcm7429_audio *chip = snd_pcm_substream_chip(substream);
	unsigned long flags;
	u32 rd_off;

	spin_lock_irqsave(&chip->lock, flags);
	if (chip->running)
		bcm7429_audio_feed_hw_locked(chip, substream->runtime);
	rd_off = bcm7429_audio_update_rd_locked(chip);
	spin_unlock_irqrestore(&chip->lock, flags);

	return bytes_to_frames(substream->runtime, rd_off);
}

static int bcm7429_pcm_ack(struct snd_pcm_substream *substream)
{
	struct bcm7429_audio *chip = snd_pcm_substream_chip(substream);
	unsigned long flags;

	spin_lock_irqsave(&chip->lock, flags);
	if (chip->running)
		bcm7429_audio_feed_hw_locked(chip, substream->runtime);
	spin_unlock_irqrestore(&chip->lock, flags);
	return 0;
}

static const struct snd_pcm_ops bcm7429_pcm_ops = {
	.open =		bcm7429_pcm_open,
	.close =	bcm7429_pcm_close,
	.prepare =	bcm7429_pcm_prepare,
	.trigger =	bcm7429_pcm_trigger,
	.pointer =	bcm7429_pcm_pointer,
	.ack =		bcm7429_pcm_ack,
};

static int bcm7429_audio_probe(struct platform_device *pdev)
{
	struct snd_card *card;
	struct snd_pcm *pcm;
	struct bcm7429_audio *chip;
	int err;

	err = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(28));
	if (err)
		dev_warn(&pdev->dev, "28-bit DMA mask returned %d, continuing\n", err);

	err = snd_card_new(&pdev->dev, 0, "BCM7429Audio", THIS_MODULE,
			   sizeof(*chip), &card);
	if (err < 0)
		return err;

	chip = card->private_data;
	chip->card = card;
	spin_lock_init(&chip->lock);
	hrtimer_init(&chip->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	chip->timer.function = bcm7429_audio_timer_cb;

	chip->mmio = devm_ioremap(&pdev->dev, BCM7429_AUD_MMIO_BASE, BCM7429_AUD_MMIO_SIZE);
	if (!chip->mmio) {
		snd_card_free(card);
		return -ENOMEM;
	}

	err = snd_pcm_new(card, "BCM7429 HDMI/DAC PCM", 0, 1, 0, &pcm);
	if (err < 0) {
		snd_card_free(card);
		return err;
	}

	pcm->private_data = chip;
	chip->pcm = pcm;
	strscpy(pcm->name, "BCM7429 HDMI + RCA Audio", sizeof(pcm->name));

	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &bcm7429_pcm_ops);
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_DEV, &pdev->dev,
				       64 * 1024, BCM7429_MAX_RING_BYTES);

	strscpy(card->driver, "bcm7429_audio", sizeof(card->driver));
	strscpy(card->shortname, "BCM7429 HDMI+DAC", sizeof(card->shortname));
	strscpy(card->longname, "Broadcom BCM7429 AUD_FMM HDMI & HiFiDAC Audio",
		sizeof(card->longname));

	platform_set_drvdata(pdev, card);

	err = snd_card_register(card);
	if (err < 0) {
		snd_card_free(card);
		return err;
	}

	dev_info(&pdev->dev, "Registered ALSA card '%s' (HDMI MAI + RCA HiFiDAC)\n",
		 card->shortname);
	return 0;
}

static void bcm7429_audio_remove(struct platform_device *pdev)
{
	struct snd_card *card = platform_get_drvdata(pdev);
	struct bcm7429_audio *chip = card->private_data;

	hrtimer_cancel(&chip->timer);
	snd_card_free(card);
}

static const struct of_device_id bcm7429_audio_of_match[] = {
	{ .compatible = "brcm,bcm7429-audio" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, bcm7429_audio_of_match);

static struct platform_driver bcm7429_audio_driver = {
	.probe  = bcm7429_audio_probe,
	.remove = bcm7429_audio_remove,
	.driver = {
		.name           = "bcm7429-audio",
		.of_match_table = bcm7429_audio_of_match,
	},
};
module_platform_driver(bcm7429_audio_driver);

MODULE_DESCRIPTION("Broadcom BCM7429 AUD_FMM HDMI & HiFiDAC ALSA PCM Driver");
MODULE_LICENSE("GPL");
