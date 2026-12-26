// SPDX-License-Identifier: GPL-2.0
/*
 * Audio path of the Spreadtrum SCX30G family (SC7727S)
 *
 * Memory <-DMA-> VBC (two buffers of 160 samples per channel) <-> AUD (sigma
 * delta converters) <-> private link to the PMIC, where sc2723-codec takes
 * over.  The parts are only ever used together, so one driver has them all.
 *
 * DMA channels 25 to 28 are used directly: the ring needs linked lists, which
 * only the last eight channels can do.
 *
 * The VBC's equaliser, compressor, side tone and mixing stay off, and
 * the voice call path belongs to the modem.
 *
 * From sound/soc/sprd/dai/, dma_r4p0.c and __sprd_audio_sc8830.h of the
 * vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <sound/pcm_params.h>
#include <sound/soc.h>

#include <soc/sprd/glb.h>

/* AP_AHB */
#define AHB_EB			0x0000
#define   DMA_EB		BIT(5)
/* AON_APB */
#define APB_EB0			0x0000
#define   VBC_EB		BIT(19)
#define   AUD_EB		BIT(18)
#define   AUDIF_EB		BIT(17)
#define APB_RST0		0x0008
#define   VBC_SOFT_RST		BIT(20)
#define   AUD_SOFT_RST		(BIT(19) | BIT(18))
#define SINDRV_CTRL		0x0018
#define   SINDRV_ENA		BIT(0)		/* 26 MHz for the PMIC */
#define VBC_CTRL		0x0020
#define   AUDIF_CKG_AUTO_EN	BIT(20)
#define   VBC_OWNER		GENMASK(19, 4)	/* 0: this processor */
#define WPROT_EN(sys)		(0x3040 + (sys) * 4)
#define   WPROT_VBC		BIT(6)

/* AUD */
#define AUD_TOP_CTL		0x00
#define   DAC_EN		(BIT(0) | BIT(2))
#define   ADC_EN		(BIT(1) | BIT(3))
#define AUD_DAC_CTL		0x0c
#define   DAC_RATE		GENMASK(3, 0)
#define   DAC_MUTE_EN		BIT(15)
#define AUD_SDM_CTL0		0x10
#define   SDM_DODVL		GENMASK(11, 8)
#define   SDM_DODVL_7		(7 << 8)
#define AUD_ADC_CTL		0x18
#define   ADC_RATE		GENMASK(3, 0)

/* VBC */
#define VBDA0			0x00
#define VBDA1			0x04
#define VBAD0			0x08
#define VBAD1			0x0c
#define VBBUFFSIZE		0x10
#define   VBBUFFSIZE_160	(159 << 8 | 159)
#define VBDABUFFDTA		0x18
#define   RAMSW_NUMB		BIT(9)
#define   RAMSW_EN		BIT(10)
#define   VBAD_DMA_EN		(BIT(11) | BIT(12))
#define   VBDA_DMA_EN		(BIT(13) | BIT(14))
#define   VBENABLE		BIT(15)
#define VBIISSEL		0x3c
#define   VBIISSEL_DA_LRCK	BIT(14)
#define VBCHNEN			0xc8
#define   VBCHNEN_DA		(BIT(0) | BIT(1))
#define   VBCHNEN_AD		(BIT(2) | BIT(3))
#define VBC_FRAMES		160

/* DMA */
#define DMA_FRAG_WAIT		0x0004
#define DMA_INT_MSK_STS		0x0014
#define DMA_CHN(n)		(0x1000 + 0x40 * ((n) - 1))
#define   CHN_PAUSE		0x00
#define     PAUSE_EN		BIT(0)
#define     PAUSE_STS		BIT(16)
#define   CHN_REQ		0x04
#define   CHN_CFG		0x08
#define     CFG_EN		BIT(0)
#define     CFG_LLIST		BIT(4)
#define     CFG_PRIORITY_1	(1 << 12)
#define   CHN_INT		0x0c
#define     INT_BLOCK_EN	BIT(1)
#define     INT_CLR		(0x1f << 24)
#define   CHN_SRC		0x10
#define   CHN_DES		0x14
#define   CHN_FRAG_LEN		0x18
#define     FRAG_16BIT		(1 << 30 | 1 << 28)
#define     FRAG_FIX_DES	BIT(21)
#define     FRAG_FIX_EN		BIT(20)
#define   CHN_LLIST_PTR		0x30
#define DMA_REQ_CID(uid)	(0x2000 + 4 * ((uid) - 1))

/* one node of the ring: registers CHN_SRC and up, padded in front */
struct sprd_dma_node {
	__le32 pad[4];
	__le32 src, des, frag_len, blk_len, trsc_len, step, wrap_ptr, wrap_to;
	__le32 llist_ptr, frag_step, src_blk_step, des_blk_step;
};

struct sprd_audio_stream {
	u8 chan[2], uid[2];		/* left, right */
	u16 fifo[2];
	u32 vbc_channels, vbc_dma;
};

static const struct sprd_audio_stream sprd_audio_streams[] = {
	[SNDRV_PCM_STREAM_PLAYBACK] = {
		.chan = { 25, 26 }, .uid = { 29, 30 }, .fifo = { VBDA0, VBDA1 },
		.vbc_channels = VBCHNEN_DA, .vbc_dma = VBDA_DMA_EN,
	},
	[SNDRV_PCM_STREAM_CAPTURE] = {
		.chan = { 27, 28 }, .uid = { 31, 32 }, .fifo = { VBAD0, VBAD1 },
		.vbc_channels = VBCHNEN_AD, .vbc_dma = VBAD_DMA_EN,
	},
};

struct sprd_audio {
	struct device *dev;
	void __iomem *aud, *vbc, *dma;
	phys_addr_t vbc_phys;
	struct regmap *ahb, *aon;
	int irq;
	struct mutex power_lock;
	unsigned int users;
	spinlock_t lock;		/* registers both streams change */
	unsigned int running;
	struct snd_pcm_substream *substream[2];
};

struct sprd_audio_ring {
	struct sprd_dma_node *nodes;
	dma_addr_t phys;
};

#define NODES_PER_CHAN		(PAGE_SIZE / sizeof(struct sprd_dma_node))

static const struct snd_pcm_hardware sprd_audio_hardware = {
	.info			= SNDRV_PCM_INFO_MMAP |
				  SNDRV_PCM_INFO_MMAP_VALID |
				  SNDRV_PCM_INFO_INTERLEAVED |
				  SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME,
	.formats		= SNDRV_PCM_FMTBIT_S16_LE,
	.period_bytes_min	= VBC_FRAMES * 4,
	.period_bytes_max	= VBC_FRAMES * 4 * 48,
	.periods_min		= 2,
	.periods_max		= NODES_PER_CHAN,
	.buffer_bytes_max	= VBC_FRAMES * 4 * 192,
};

static void sprd_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/* ---- power, shared by both directions ---- */

static void sprd_audio_reset(struct sprd_audio *audio, u32 bits)
{
	sprd_glb_set(audio->aon, APB_RST0, bits);
	udelay(10);
	sprd_glb_clr(audio->aon, APB_RST0, bits);
}

/* old samples would be heard at the start */
static void sprd_audio_clear_buffers(struct sprd_audio *audio)
{
	int buf, i;

	sprd_update(audio->vbc + VBCHNEN, 0, VBCHNEN_DA);
	sprd_update(audio->vbc + VBDABUFFDTA, 0, RAMSW_EN);
	for (buf = 1; buf >= 0; buf--) {
		sprd_update(audio->vbc + VBDABUFFDTA, RAMSW_NUMB,
			    buf ? RAMSW_NUMB : 0);
		for (i = 0; i < VBC_FRAMES; i++) {
			writel(0, audio->vbc + VBDA0);
			writel(0, audio->vbc + VBDA1);
		}
	}
	sprd_update(audio->vbc + VBDABUFFDTA, RAMSW_EN, 0);
	sprd_update(audio->vbc + VBCHNEN, VBCHNEN_DA, 0);
}

static void sprd_audio_power_on(struct sprd_audio *audio)
{
	int sys;

	/* take the VBC from the modem processors, which do not run */
	for (sys = 1; sys <= 3; sys++)
		regmap_update_bits(audio->aon, WPROT_EN(sys), WPROT_VBC,
				   WPROT_VBC);
	regmap_update_bits(audio->aon, WPROT_EN(0), WPROT_VBC, 0);
	regmap_update_bits(audio->aon, VBC_CTRL,
			   VBC_OWNER | AUDIF_CKG_AUTO_EN, AUDIF_CKG_AUTO_EN);

	sprd_glb_set(audio->ahb, AHB_EB, DMA_EB);
	sprd_glb_set(audio->aon, APB_EB0, VBC_EB | AUD_EB);
	sprd_glb_clr(audio->aon, APB_EB0, AUDIF_EB);	/* automatic */
	regmap_update_bits(audio->aon, SINDRV_CTRL, SINDRV_ENA, SINDRV_ENA);
	sprd_audio_reset(audio, VBC_SOFT_RST | AUD_SOFT_RST);

	writel(0, audio->dma + DMA_FRAG_WAIT);
	writel(VBBUFFSIZE_160, audio->vbc + VBBUFFSIZE);
	sprd_update(audio->vbc + VBIISSEL, 0, VBIISSEL_DA_LRCK);
	sprd_audio_clear_buffers(audio);
	sprd_update(audio->aud + AUD_DAC_CTL, DAC_MUTE_EN, 0);
	sprd_update(audio->aud + AUD_SDM_CTL0, SDM_DODVL, SDM_DODVL_7);
}

static void sprd_audio_power_off(struct sprd_audio *audio)
{
	sprd_audio_reset(audio, VBC_SOFT_RST);
	regmap_update_bits(audio->aon, VBC_CTRL, AUDIF_CKG_AUTO_EN, 0);
	sprd_glb_clr(audio->aon, APB_EB0, VBC_EB | AUD_EB);
	sprd_glb_clr(audio->ahb, AHB_EB, DMA_EB);
}

/* ---- sample rates ---- */

static const unsigned int dac_rates[] = {	/* the index is the code */
	96000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 0, 8000,
};

static const unsigned int playback_rates[] = {
	8000, 11025, 16000, 22050, 32000, 44100, 48000, 96000,
};

static const unsigned int capture_rates[] = {	/* multiples of 4000 */
	8000, 16000, 32000, 48000,
};

static const struct snd_pcm_hw_constraint_list rate_lists[] = {
	{ .count = ARRAY_SIZE(playback_rates), .list = playback_rates },
	{ .count = ARRAY_SIZE(capture_rates), .list = capture_rates },
};

/* ---- DAI ---- */

static int sprd_audio_startup(struct snd_pcm_substream *substream,
			      struct snd_soc_dai *dai)
{
	struct sprd_audio *audio = snd_soc_dai_get_drvdata(dai);
	int ret;

	ret = snd_pcm_hw_constraint_list(substream->runtime, 0,
					 SNDRV_PCM_HW_PARAM_RATE,
					 &rate_lists[substream->stream]);
	if (ret < 0)
		return ret;

	mutex_lock(&audio->power_lock);
	if (!audio->users++)
		sprd_audio_power_on(audio);
	mutex_unlock(&audio->power_lock);
	return 0;
}

static void sprd_audio_shutdown(struct snd_pcm_substream *substream,
				struct snd_soc_dai *dai)
{
	struct sprd_audio *audio = snd_soc_dai_get_drvdata(dai);
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;

	mutex_lock(&audio->power_lock);
	sprd_update(audio->aud + AUD_TOP_CTL, playback ? DAC_EN : ADC_EN, 0);
	if (!--audio->users)
		sprd_audio_power_off(audio);
	else if (playback && !audio->running)
		sprd_audio_clear_buffers(audio);
	mutex_unlock(&audio->power_lock);
}

static int sprd_audio_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params,
				struct snd_soc_dai *dai)
{
	struct sprd_audio *audio = snd_soc_dai_get_drvdata(dai);
	unsigned int code, rate = params_rate(params);

	mutex_lock(&audio->power_lock);
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		for (code = 0; code < ARRAY_SIZE(dac_rates) - 1; code++)
			if (dac_rates[code] == rate)
				break;
		sprd_update(audio->aud + AUD_DAC_CTL, DAC_RATE, code);
		sprd_update(audio->aud + AUD_TOP_CTL, 0, DAC_EN);
	} else {
		sprd_update(audio->aud + AUD_ADC_CTL, ADC_RATE, rate / 4000);
		sprd_update(audio->aud + AUD_TOP_CTL, 0, ADC_EN);
	}
	mutex_unlock(&audio->power_lock);
	return 0;
}

static const struct snd_soc_dai_ops sprd_audio_dai_ops = {
	.startup	= sprd_audio_startup,
	.shutdown	= sprd_audio_shutdown,
	.hw_params	= sprd_audio_hw_params,
};

static struct snd_soc_dai_driver sprd_audio_dai = {
	.name = "scx30g-vbc",
	.playback = {
		.stream_name	= "VBC Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_8000_96000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name	= "VBC Capture",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &sprd_audio_dai_ops,
};

/* ---- PCM ---- */

static struct sprd_audio *sprd_pcm_audio(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = substream->private_data;

	return snd_soc_dai_get_drvdata(rtd->cpu_dai);
}

static int sprd_pcm_open(struct snd_pcm_substream *substream)
{
	struct sprd_audio *audio = sprd_pcm_audio(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct sprd_audio_ring *ring;
	int ret;

	snd_soc_set_runtime_hwparams(substream, &sprd_audio_hardware);
	/* the VBC asks for whole buffers only */
	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_SIZE,
					 VBC_FRAMES);
	if (ret >= 0)
		ret = snd_pcm_hw_constraint_integer(runtime,
						    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;

	ring = kzalloc(sizeof(*ring), GFP_KERNEL);
	if (!ring)
		return -ENOMEM;
	ring->nodes = dma_alloc_coherent(audio->dev, 2 * PAGE_SIZE,
					 &ring->phys, GFP_KERNEL);
	if (!ring->nodes) {
		kfree(ring);
		return -ENOMEM;
	}
	runtime->private_data = ring;
	return 0;
}

static int sprd_pcm_close(struct snd_pcm_substream *substream)
{
	struct sprd_audio *audio = sprd_pcm_audio(substream);
	struct sprd_audio_ring *ring = substream->runtime->private_data;

	dma_free_coherent(audio->dev, 2 * PAGE_SIZE, ring->nodes, ring->phys);
	kfree(ring);
	return 0;
}

static int sprd_pcm_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params)
{
	return snd_pcm_lib_malloc_pages(substream, params_buffer_bytes(params));
}

static int sprd_pcm_hw_free(struct snd_pcm_substream *substream)
{
	/* the handler may still hold the substream */
	synchronize_irq(sprd_pcm_audio(substream)->irq);
	return snd_pcm_lib_free_pages(substream);
}

static int sprd_pcm_prepare(struct snd_pcm_substream *substream)
{
	const struct sprd_audio_stream *s =
		&sprd_audio_streams[substream->stream];
	struct sprd_audio *audio = sprd_pcm_audio(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct sprd_audio_ring *ring = runtime->private_data;
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	u32 period = frames_to_bytes(runtime, runtime->period_size);
	u32 frag = FRAG_16BIT | FRAG_FIX_EN | (playback ? FRAG_FIX_DES : 0) |
		   VBC_FRAMES * 2;
	unsigned int ch, i;

	for (ch = 0; ch < 2; ch++) {
		struct sprd_dma_node *node = ring->nodes + ch * NODES_PER_CHAN;
		dma_addr_t phys = ring->phys + ch * PAGE_SIZE;
		void __iomem *chn = audio->dma + DMA_CHN(s->chan[ch]);
		u32 fifo = audio->vbc_phys + s->fifo[ch];
		u32 mem = runtime->dma_addr + ch * 2;

		for (i = 0; i < runtime->periods; i++, mem += period) {
			node[i].src = cpu_to_le32(playback ? mem : fifo);
			node[i].des = cpu_to_le32(playback ? fifo : mem);
			node[i].frag_len = cpu_to_le32(frag);
			node[i].blk_len = cpu_to_le32(period / 2);
			node[i].trsc_len = cpu_to_le32(period / 2);
			/* every other sample belongs to this channel */
			node[i].step = cpu_to_le32(playback ? 4 : 4 << 16);
			node[i].llist_ptr = cpu_to_le32(phys + 16 +
				(i + 1) % runtime->periods * sizeof(*node));
		}

		writel(0, chn + CHN_PAUSE);
		writel(0, chn + CHN_REQ);
		writel(CFG_PRIORITY_1 | CFG_LLIST, chn + CHN_CFG);
		/* for the position before the first node is loaded */
		writel(le32_to_cpu(node[0].src), chn + CHN_SRC);
		writel(le32_to_cpu(node[0].des), chn + CHN_DES);
		for (i = CHN_FRAG_LEN; i < 0x40; i += 4)
			writel(0, chn + i);
		writel(phys + 16, chn + CHN_LLIST_PTR);
		/* the right channel comes last, so it reports */
		writel(INT_CLR | (ch ? INT_BLOCK_EN : 0), chn + CHN_INT);
		writel(s->chan[ch], audio->dma + DMA_REQ_CID(s->uid[ch]));
	}
	return 0;
}

static void sprd_dma_stop(struct sprd_audio *audio, int n)
{
	void __iomem *chn = audio->dma + DMA_CHN(n);
	u32 val;

	if (!(readl(chn + CHN_CFG) & CFG_EN))
		return;
	writel(PAUSE_EN, chn + CHN_PAUSE);
	if (readl_poll_timeout_atomic(chn + CHN_PAUSE, val, val & PAUSE_STS, 1,
				      1000))
		dev_warn_ratelimited(audio->dev, "DMA channel %d hangs\n", n);
	sprd_update(chn + CHN_CFG, CFG_EN, 0);
	writel(0, chn + CHN_PAUSE);
	sprd_update(chn + CHN_INT, 0, INT_CLR);
}

static int sprd_pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	const struct sprd_audio_stream *s =
		&sprd_audio_streams[substream->stream];
	struct sprd_audio *audio = sprd_pcm_audio(substream);
	unsigned long flags;
	int ch, ret = 0;

	spin_lock_irqsave(&audio->lock, flags);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		audio->substream[substream->stream] = substream;
		for (ch = 0; ch < 2; ch++)
			sprd_update(audio->dma + DMA_CHN(s->chan[ch]) + CHN_CFG,
				    0, CFG_EN);
		sprd_update(audio->vbc + VBCHNEN, 0, s->vbc_channels);
		sprd_update(audio->vbc + VBDABUFFDTA, 0, s->vbc_dma);
		if (!audio->running)
			sprd_update(audio->vbc + VBDABUFFDTA, 0, VBENABLE);
		audio->running |= BIT(substream->stream);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		/*
		 * The vendor driver never turns capture channels off while
		 * the VBC runs ("Not close ad chan"), so neither do we.
		 */
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
			sprd_update(audio->vbc + VBCHNEN, s->vbc_channels, 0);
		sprd_update(audio->vbc + VBDABUFFDTA, s->vbc_dma, 0);
		audio->running &= ~BIT(substream->stream);
		if (!audio->running)
			sprd_update(audio->vbc + VBDABUFFDTA, VBENABLE, 0);
		for (ch = 0; ch < 2; ch++)
			sprd_dma_stop(audio, s->chan[ch]);
		audio->substream[substream->stream] = NULL;
		break;
	default:
		ret = -EINVAL;
	}
	spin_unlock_irqrestore(&audio->lock, flags);
	return ret;
}

static irqreturn_t sprd_audio_irq(int irq, void *data)
{
	struct sprd_audio *audio = data;
	struct snd_pcm_substream *substream;
	u32 status, bit;
	int dir;

	/* off means that the registers have no clock, and no interrupt */
	if (!audio->running)
		return IRQ_NONE;
	status = readl(audio->dma + DMA_INT_MSK_STS);
	for (dir = 0; dir < 2; dir++) {
		bit = sprd_audio_streams[dir].chan[1];
		if (!(status & BIT(bit - 1)))
			continue;
		sprd_update(audio->dma + DMA_CHN(bit) + CHN_INT, 0, INT_CLR);
		substream = READ_ONCE(audio->substream[dir]);
		if (substream)
			snd_pcm_period_elapsed(substream);
	}
	return status ? IRQ_HANDLED : IRQ_NONE;
}

static snd_pcm_uframes_t sprd_pcm_pointer(struct snd_pcm_substream *substream)
{
	const struct sprd_audio_stream *s =
		&sprd_audio_streams[substream->stream];
	struct sprd_audio *audio = sprd_pcm_audio(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	snd_pcm_uframes_t pos;
	u32 addr;

	addr = readl(audio->dma + DMA_CHN(s->chan[1]) +
		     (playback ? CHN_SRC : CHN_DES));
	pos = bytes_to_frames(runtime, addr - 2 - runtime->dma_addr);
	return pos < runtime->buffer_size ? pos : 0;
}

static const struct snd_pcm_ops sprd_pcm_ops = {
	.open		= sprd_pcm_open,
	.close		= sprd_pcm_close,
	.ioctl		= snd_pcm_lib_ioctl,
	.hw_params	= sprd_pcm_hw_params,
	.hw_free	= sprd_pcm_hw_free,
	.prepare	= sprd_pcm_prepare,
	.trigger	= sprd_pcm_trigger,
	.pointer	= sprd_pcm_pointer,
};

static int sprd_pcm_new(struct snd_soc_pcm_runtime *rtd)
{
	return snd_pcm_lib_preallocate_pages_for_all(rtd->pcm,
			SNDRV_DMA_TYPE_DEV, rtd->cpu_dai->dev,
			sprd_audio_hardware.buffer_bytes_max,
			sprd_audio_hardware.buffer_bytes_max);
}

static const struct snd_soc_component_driver sprd_audio_component = {
	.name		= "sprd-scx30g-audio",
	.ops		= &sprd_pcm_ops,
	.pcm_new	= sprd_pcm_new,
};

/* ---- */

static void __iomem *sprd_audio_map(struct platform_device *pdev, int i,
				    phys_addr_t *phys)
{
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, i);
	void __iomem *base = devm_ioremap_resource(&pdev->dev, res);

	if (!IS_ERR(base) && phys)
		*phys = res->start;
	return base;
}

static int sprd_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sprd_audio *audio;
	int ret;

	audio = devm_kzalloc(dev, sizeof(*audio), GFP_KERNEL);
	if (!audio)
		return -ENOMEM;
	audio->dev = dev;
	mutex_init(&audio->power_lock);
	spin_lock_init(&audio->lock);

	audio->aud = sprd_audio_map(pdev, 0, NULL);
	if (IS_ERR(audio->aud))
		return PTR_ERR(audio->aud);
	audio->vbc = sprd_audio_map(pdev, 1, &audio->vbc_phys);
	if (IS_ERR(audio->vbc))
		return PTR_ERR(audio->vbc);
	audio->dma = sprd_audio_map(pdev, 2, NULL);
	if (IS_ERR(audio->dma))
		return PTR_ERR(audio->dma);
	audio->ahb = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "sprd,syscon-ap-ahb");
	if (IS_ERR(audio->ahb))
		return PTR_ERR(audio->ahb);
	audio->aon = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "sprd,syscon-aon-apb");
	if (IS_ERR(audio->aon))
		return PTR_ERR(audio->aon);

	ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	audio->irq = platform_get_irq(pdev, 0);
	if (audio->irq < 0)
		return audio->irq;
	ret = devm_request_irq(dev, audio->irq, sprd_audio_irq, 0,
			       dev_name(dev), audio);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, audio);
	return devm_snd_soc_register_component(dev, &sprd_audio_component,
					       &sprd_audio_dai, 1);
}

static const struct of_device_id sprd_audio_of_match[] = {
	{ .compatible = "sprd,scx30g-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_audio_of_match);

static struct platform_driver sprd_audio_driver = {
	.probe	= sprd_audio_probe,
	.driver	= {
		.name		= "sprd-scx30g-audio",
		.of_match_table	= sprd_audio_of_match,
	},
};
module_platform_driver(sprd_audio_driver);

MODULE_DESCRIPTION("Spreadtrum SCX30G audio path");
MODULE_LICENSE("GPL v2");
