// SPDX-License-Identifier: GPL-2.0
/*
 * Audio part of the Spreadtrum SC2723 PMIC
 *
 * Two DACs drive a mono speaker amplifier (class AB, straight from the
 * battery), an earpiece amplifier and class G headphones; two ADCs take the
 * built-in, a second and a headset microphone, and a stereo line input that
 * phones use for FM radio.  Samples come over a private
 * link from the SoC, whose sprd-scx30g-audio driver also sets the rate.
 *
 * Sequences and waits from sound/soc/sprd/codec/sprd/v4 of the vendor 3.10
 * kernel.  Not here: feeding microphones or line-in straight to an output,
 * class D, sounding the alarm on overvoltage.
 *
 * Boards tell a plug and a pressed headset button by two GPIOs.  What kind of
 * plug and which button, only the voltage at the headset microphone tells.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <sound/jack.h>
#include <sound/soc.h>
#include <sound/tlv.h>

/* PMIC globals */
#define MODULE_EN		0x800
#define   MODULE_EN_AUD		BIT(4)
#define   MODULE_EN_HDT		BIT(5)
#define CLK_EN			0x804
#define   CLK_EN_AUD		(BIT(1) | BIT(0))	/* 6.5 MHz, link */
#define   CLK_EN_HDT		(BIT(4) | BIT(3))
#define RTC_CLK_EN		0x808
#define   RTC_CLK_EN_AUD	BIT(4)
#define ARM_RST			0x80c
#define   ARM_RST_AUD		GENMASK(11, 9)
#define AUD_SLP_CTRL		0x8a4
#define XTL_WAIT_CTRL		0x8e8
#define   XTL_EN		BIT(8)
#define AUDIO_CTRL0		0x8fc
#define   CLK_6P5M_TX_INV	BIT(1)
#define CHIP_ID_LOW		0x93c

/* the link's receiver */
#define AUDIF_CTRL		0x400
#define   AUDIF_ADSYNC_REUSE	BIT(4)

#define ANA_PMU0		0x600
#define   PA_SW_EN		BIT(15)
#define   PA_LDO_EN		BIT(14)
#define   PA_EN			BIT(13)
#define   OVP_LDO		BIT(11)
#define   LDOCG_EN		10
#define   VB_EN			9
#define   VBO_EN		8
#define   HEADMICBIAS_EN	7
#define   HEADMIC_SLEEP		BIT(6)	/* bias at low power, no recording */
#define ANA_PMU1		0x604
#define   BG_EN			15
#define   BG_IBIAS_EN		14
#define   VCM_EN		13
#define   VCM_BUF_EN		12
#define   SEL_VCMI		BIT(11)
#define   VCMI_FAST_EN		BIT(10)
#define   MICBIAS_EN		9
#define   AUXMICBIAS_EN		8
#define   LDOCG_LOAD		GENMASK(3, 1)	/* how it follows the load */
#define   HDT_POWER		BIT(0)
#define ANA_PMU3		0x60c
#define   PA_AB_I		GENMASK(13, 11)
#define ANA_PMU5		0x614
#define   PA_OVP_V		GENMASK(15, 13)
#define   PA_OVP_4V96		(3 << 13)
#define ANA_PMU6		0x618
#define ANA_CDC0		0x61c
#define   ADC_CLK_EN		BIT(15)
#define   ADC_CLK_RST		BIT(14)
#define   DAC_CLK_EN		11
#define   DRV_CLK_EN		8
#define ANA_CDC1		0x620
#define   ADCPGAL_EN		12		/* 2 bits */
#define   ADCPGAR_BYP		GENMASK(11, 10)
#define   ADCPGAR_BYP_HEADMIC	(2 << 10)
#define   ADCPGAR_EN		8		/* 2 bits */
#define   ADC_IBUF_PD		7
#define   ADCL_PD		5
#define   ADCR_PD		3
#define ANA_CDC2		0x624
#define   DACL_EN		15
#define   DACR_EN		14
#define   DACBUF_I_S		BIT(13)
#define   DACDC_RMV_S		GENMASK(11, 10)
#define   HPL_EN		8
#define   HPR_EN		7
#define   DIFF_EN		BIT(6)
#define   EAR_EN		5
#define   AOL_EN		4
#define ANA_CDC3		0x628
#define   CG_REF_EN		BIT(15)
#define   CG_CHP_EN		BIT(14)
#define   CG_HP_EN		GENMASK(13, 12)
#define   CG_CHP_OSC		GENMASK(9, 7)
#define   CG_CHP_OSC_1		(1 << 7)
#define   CG_LPW		GENMASK(6, 5)
#define   CG_HP_MODE		BIT(3)
#define   CG_HPCAL_EN		BIT(2)
#define ANA_CDC4		0x62c
#define   PA_D_EN		BIT(15)
#define   PA_DTRI_F		GENMASK(14, 13)
#define   PA_DTRI_F_1		(1 << 13)
#define   PA_DEMI_EN		BIT(12)
#define ANA_CDC5		0x630		/* what feeds the ADCs */
#define ANA_CDC6		0x634		/* what feeds the speaker */
#define ANA_CDC7		0x638		/* earpiece and headphones */
#define   HP_CG			GENMASK(11, 10)
#define ANA_CDC8		0x63c
#define ANA_CDC9		0x640
#define ANA_CDC10		0x644
#define ANA_CDC11		0x648
#define ANA_CDC12		0x64c
#define ANA_CDC13		0x650
#define ANA_CDC14		0x654
#define   CG_GAIN		GENMASK(15, 7)
#define   CG_GAIN_0DB		(0x10 << 10 | 7 << 7)
#define ANA_HDT0		0x668
#define   HDT_V2ADC_EN		BIT(15)
#define   HDT_ADC_SEL		GENMASK(14, 11)
#define   HDT_ADC_HEADMIC	(1 << 11)
#define   HDT_INS_PD		BIT(10)
#define   HDT_INS_VREF		GENMASK(9, 8)	/* 0: 2.7 V */
#define   HDT_PD		BIT(7)
#define   HDT_SDET		GENMASK(6, 5)
#define   HDT_SDET_2V5		(1 << 5)
#define   HDT_BUTTON		GENMASK(4, 1)
#define   HDT_BUTTON_0V95	(1 << 1)
#define ANA_HDT1		0x66c
#define   HEAD_L_INT_PU_PD	BIT(14)
#define ANA_STS0		0x674
#define   CG_HP_DVLD		BIT(12)		/* calibration failed */
#define DANGL			0x680
#define DANGR			0x684
#define DIG_CFG0		0x68c
#define   AUDIFA_ADCR_EN	12
#define   AUDIFA_DACR_EN	11
#define   AUDIFA_ADCL_EN	10
#define   AUDIFA_DACL_EN	9

#define HEADSET_BUTTONS		3
#define PLUG_SETTLE_MS		70
#define BUTTON_SETTLE_MS	20

struct sc2723_codec {
	struct regmap *map;
	bool first_revision;

	/* headset socket; without the GPIO, there is no jack */
	struct snd_soc_component *component;
	struct gpio_desc *plug_gpio, *button_gpio;
	struct iio_channel *mic_adc;
	u32 mic_min, button_max[HEADSET_BUTTONS];
	struct snd_soc_jack jack;
	struct delayed_work plug_work, button_work;
	bool plugged, mic;	/* plug_work only */
};

static struct sc2723_codec *sc2723_widget(struct snd_soc_dapm_widget *w)
{
	return snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
}

/* ---- power ---- */

static int sc2723_power_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct regmap *map = sc2723_widget(w)->map;

	if (SND_SOC_DAPM_EVENT_OFF(event)) {
		regmap_update_bits(map, ANA_PMU0, OVP_LDO | HEADMIC_SLEEP,
				   HEADMIC_SLEEP);
		regmap_update_bits(map, CLK_EN, CLK_EN_AUD, 0);
		return regmap_update_bits(map, RTC_CLK_EN, RTC_CLK_EN_AUD, 0);
	}

	regmap_update_bits(map, CLK_EN, CLK_EN_AUD, CLK_EN_AUD);
	regmap_update_bits(map, AUDIO_CTRL0, CLK_6P5M_TX_INV, CLK_6P5M_TX_INV);
	regmap_update_bits(map, AUDIF_CTRL, AUDIF_ADSYNC_REUSE, 0);
	regmap_update_bits(map, RTC_CLK_EN, RTC_CLK_EN_AUD, RTC_CLK_EN_AUD);
	regmap_update_bits(map, XTL_WAIT_CTRL, XTL_EN, XTL_EN);
	regmap_write(map, AUD_SLP_CTRL, 0);	/* stay on in deep sleep */
	regmap_update_bits(map, ANA_PMU1, SEL_VCMI | VCMI_FAST_EN,
			   SEL_VCMI | VCMI_FAST_EN);
	return regmap_update_bits(map, ANA_PMU0, OVP_LDO | HEADMIC_SLEEP,
				  OVP_LDO);
}

static int sc2723_adc_clk_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct regmap *map = sc2723_widget(w)->map;

	if (SND_SOC_DAPM_EVENT_OFF(event))
		return regmap_update_bits(map, ANA_CDC0, ADC_CLK_EN, 0);

	regmap_update_bits(map, ANA_CDC0, ADC_CLK_EN, ADC_CLK_EN);
	regmap_update_bits(map, ANA_CDC0, ADC_CLK_RST, ADC_CLK_RST);
	return regmap_update_bits(map, ANA_CDC0, ADC_CLK_RST, 0);
}

/* the right amplifier settles only through its bypass */
static int sc2723_settle_adcr(struct regmap *map)
{
	regmap_update_bits(map, ANA_CDC1, ADCPGAR_BYP, ADCPGAR_BYP_HEADMIC);
	msleep(100);
	return regmap_update_bits(map, ANA_CDC1, ADCPGAR_BYP, 0);
}

static int sc2723_adcr_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	return sc2723_settle_adcr(sc2723_widget(w)->map);
}

/* ---- outputs ---- */

static int sc2723_speaker_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct regmap *map = sc2723_widget(w)->map;

	if (SND_SOC_DAPM_EVENT_OFF(event)) {
		regmap_update_bits(map, ANA_PMU0, PA_EN | PA_LDO_EN, 0);
		usleep_range(2000, 2500);
		return regmap_update_bits(map, ANA_PMU0, PA_SW_EN, 0);
	}

	regmap_update_bits(map, ANA_PMU3, PA_AB_I, 0);
	regmap_update_bits(map, ANA_PMU5, PA_OVP_V, PA_OVP_4V96);
	regmap_write(map, ANA_PMU6, 0);		/* overcurrent protection on */
	regmap_update_bits(map, ANA_CDC2, DACBUF_I_S | DACDC_RMV_S,
			   DACBUF_I_S | DACDC_RMV_S);
	regmap_update_bits(map, ANA_CDC4, PA_D_EN | PA_DTRI_F | PA_DEMI_EN,
			   PA_DTRI_F_1 | PA_DEMI_EN);
	regmap_update_bits(map, ANA_PMU0, PA_SW_EN | PA_LDO_EN, PA_SW_EN);
	msleep(20);
	return regmap_update_bits(map, ANA_PMU0, PA_EN, PA_EN);
}

/* before the headphone drivers go on, and after they went off */
static int sc2723_classg_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct sc2723_codec *codec = sc2723_widget(w);
	struct regmap *map = codec->map;
	bool on = SND_SOC_DAPM_EVENT_ON(event);

	if (on)
		regmap_update_bits(map, ANA_CDC3, CG_LPW | CG_CHP_OSC,
				   CG_CHP_OSC_1);
	regmap_update_bits(map, ANA_CDC3, CG_REF_EN, on ? CG_REF_EN : 0);
	regmap_update_bits(map, ANA_PMU0, BIT(LDOCG_EN),
			   on ? BIT(LDOCG_EN) : 0);
	regmap_update_bits(map, ANA_CDC3, CG_CHP_EN, on ? CG_CHP_EN : 0);
	regmap_update_bits(map, ANA_PMU1, LDOCG_LOAD, on ? LDOCG_LOAD : 0);
	if (codec->first_revision) {
		regmap_write(map, DANGL, on ? 0xffff : 0);
		regmap_write(map, DANGR, on ? 0xffff : 0);
	}
	if (on) {
		regmap_update_bits(map, ANA_HDT1, HEAD_L_INT_PU_PD,
				   HEAD_L_INT_PU_PD);
		regmap_update_bits(map, ANA_CDC13, CG_GAIN, CG_GAIN_0DB);
		regmap_update_bits(map, ANA_CDC14, CG_GAIN, CG_GAIN_0DB);
		msleep(30);
	}
	return 0;
}

/* after the headphone drivers went on, and before they go off */
static int sc2723_headphone_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct regmap *map = sc2723_widget(w)->map;
	unsigned int val;

	if (SND_SOC_DAPM_EVENT_OFF(event)) {
		regmap_update_bits(map, ANA_CDC7, HP_CG, 0);
		regmap_update_bits(map, ANA_CDC3, CG_HP_EN, 0);
		msleep(20);
		regmap_update_bits(map, ANA_CDC3, CG_HPCAL_EN | CG_HP_MODE, 0);
		return regmap_update_bits(map, ANA_CDC2, DIFF_EN, 0);
	}

	regmap_update_bits(map, ANA_CDC2, DIFF_EN, DIFF_EN);
	regmap_update_bits(map, ANA_CDC3, CG_HPCAL_EN | CG_HP_MODE,
			   CG_HPCAL_EN);
	msleep(20);
	regmap_update_bits(map, ANA_CDC3, CG_HP_EN, CG_HP_EN);
	msleep(40);
	if (!regmap_read(map, ANA_STS0, &val) && (val & CG_HP_DVLD))
		dev_warn(component->dev, "headphone calibration failed\n");
	return regmap_update_bits(map, ANA_CDC7, HP_CG, HP_CG);
}

/* ---- controls ---- */

static const DECLARE_TLV_DB_SCALE(spk_tlv, -2400, 300, 1);
static const DECLARE_TLV_DB_SCALE(hp_tlv, -3600, 300, 1);
static const DECLARE_TLV_DB_SCALE(dac_tlv, -350, 50, 1);
static const DECLARE_TLV_DB_SCALE(adc_tlv, -600, 75, 0);
static const DECLARE_TLV_DB_SCALE(boost_tlv, 0, 600, 0);

static const struct snd_kcontrol_new sc2723_controls[] = {
	SOC_DOUBLE_TLV("DAC Playback Volume", ANA_CDC10, 13, 10, 7, 0, dac_tlv),
	SOC_SINGLE_TLV("Speaker Playback Volume", ANA_CDC11, 12, 15, 0,
		       spk_tlv),
	SOC_DOUBLE_TLV("Headphone Playback Volume", ANA_CDC12, 8, 4, 15, 0,
		       hp_tlv),
	SOC_SINGLE_TLV("Earpiece Playback Volume", ANA_CDC12, 12, 15, 0,
		       hp_tlv),
	SOC_DOUBLE_TLV("Capture Volume", ANA_CDC9, 4, 10, 63, 0, adc_tlv),
	SOC_SINGLE_TLV("Main Mic Boost Volume", ANA_CDC8, 14, 3, 0, boost_tlv),
	SOC_SINGLE_TLV("Aux Mic Boost Volume", ANA_CDC8, 12, 3, 0, boost_tlv),
	SOC_SINGLE_TLV("Headset Mic Boost Volume", ANA_CDC8, 10, 3, 0,
		       boost_tlv),
	SOC_SINGLE_TLV("Line Boost Volume", ANA_CDC8, 8, 3, 0, boost_tlv),
};

static const struct snd_kcontrol_new speaker_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new headphone_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new earpiece_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_kcontrol_new adcl_mixer[] = {
	SOC_DAPM_SINGLE("Main Mic Switch", ANA_CDC5, 10, 1, 0),
	SOC_DAPM_SINGLE("Aux Mic Switch", ANA_CDC5, 9, 1, 0),
	SOC_DAPM_SINGLE("Headset Mic Switch", ANA_CDC5, 8, 1, 0),
	SOC_DAPM_SINGLE("Line Left Switch", ANA_CDC5, 7, 1, 0),
	SOC_DAPM_SINGLE("Line Right Switch", ANA_CDC5, 6, 1, 0),
};

static const struct snd_kcontrol_new adcr_mixer[] = {
	SOC_DAPM_SINGLE("Main Mic Switch", ANA_CDC5, 15, 1, 0),
	SOC_DAPM_SINGLE("Aux Mic Switch", ANA_CDC5, 14, 1, 0),
	SOC_DAPM_SINGLE("Headset Mic Switch", ANA_CDC5, 13, 1, 0),
	SOC_DAPM_SINGLE("Line Left Switch", ANA_CDC5, 12, 1, 0),
	SOC_DAPM_SINGLE("Line Right Switch", ANA_CDC5, 11, 1, 0),
};

#define ON_OFF		(SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD)

static const struct snd_soc_dapm_widget sc2723_widgets[] = {
	/* supplies come up in the order of their numbers */
	SND_SOC_DAPM_SUPPLY_S("VB", 1, ANA_PMU0, VB_EN, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("BG", 2, ANA_PMU1, BG_EN, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("BG IBIAS", 3, ANA_PMU1, BG_IBIAS_EN, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("VCM", 4, ANA_PMU1, VCM_EN, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("VCM BUF", 5, ANA_PMU1, VCM_BUF_EN, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("VBO", 5, ANA_PMU0, VBO_EN, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("Power", 6, SND_SOC_NOPM, 0, 0,
			      sc2723_power_event, ON_OFF),
	SND_SOC_DAPM_SUPPLY_S("DAC Clock", 7, ANA_CDC0, DAC_CLK_EN, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("Driver Clock", 8, ANA_CDC0, DRV_CLK_EN, 0, NULL,
			      0),
	SND_SOC_DAPM_SUPPLY_S("ADC Buffer", 7, ANA_CDC1, ADC_IBUF_PD, 1, NULL,
			      0),
	SND_SOC_DAPM_SUPPLY_S("ADC Clock", 8, SND_SOC_NOPM, 0, 0,
			      sc2723_adc_clk_event, ON_OFF),
	SND_SOC_DAPM_SUPPLY_S("Main Mic Bias", 9, ANA_PMU1, MICBIAS_EN, 0,
			      NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("Aux Mic Bias", 9, ANA_PMU1, AUXMICBIAS_EN, 0,
			      NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("Headset Mic Bias", 9, ANA_PMU0, HEADMICBIAS_EN,
			      0, NULL, 0),

	/* playback */
	SND_SOC_DAPM_AIF_IN("Link DACL", "Playback", 0, DIG_CFG0,
			    AUDIFA_DACL_EN, 0),
	SND_SOC_DAPM_AIF_IN("Link DACR", "Playback", 1, DIG_CFG0,
			    AUDIFA_DACR_EN, 0),
	SND_SOC_DAPM_DAC("DACL", NULL, ANA_CDC2, DACL_EN, 0),
	SND_SOC_DAPM_DAC("DACR", NULL, ANA_CDC2, DACR_EN, 0),

	SND_SOC_DAPM_SWITCH("Speaker", SND_SOC_NOPM, 0, 0, &speaker_switch),
	SND_SOC_DAPM_SWITCH("Headphone", SND_SOC_NOPM, 0, 0,
			    &headphone_switch),
	SND_SOC_DAPM_SWITCH("Earpiece", SND_SOC_NOPM, 0, 0, &earpiece_switch),

	SND_SOC_DAPM_PGA_S("Speaker DACL", 1, ANA_CDC6, 13, 0, NULL, 0),
	SND_SOC_DAPM_PGA_S("Speaker DACR", 1, ANA_CDC6, 12, 0, NULL, 0),
	SND_SOC_DAPM_PGA_S("Speaker Driver", 2, ANA_CDC2, AOL_EN, 0, NULL, 0),
	SND_SOC_DAPM_PGA_S("Speaker Amp", 3, SND_SOC_NOPM, 0, 0,
			   sc2723_speaker_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_PGA_S("Earpiece DACL", 1, ANA_CDC7, 13, 0, NULL, 0),
	SND_SOC_DAPM_PGA_S("Earpiece Driver", 2, ANA_CDC2, EAR_EN, 0, NULL, 0),

	SND_SOC_DAPM_PGA_S("Class G", 1, SND_SOC_NOPM, 0, 0,
			   sc2723_classg_event, ON_OFF),
	SND_SOC_DAPM_PGA_S("Headphone DACL", 1, ANA_CDC7, 7, 0, NULL, 0),
	SND_SOC_DAPM_PGA_S("Headphone DACR", 1, ANA_CDC7, 2, 0, NULL, 0),
	SND_SOC_DAPM_PGA_S("HPL Driver", 2, ANA_CDC2, HPL_EN, 0, NULL, 0),
	SND_SOC_DAPM_PGA_S("HPR Driver", 2, ANA_CDC2, HPR_EN, 0, NULL, 0),
	SND_SOC_DAPM_PGA_S("Headphone Amp", 3, SND_SOC_NOPM, 0, 0,
			   sc2723_headphone_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),

	/* capture */
	SND_SOC_DAPM_MIXER("ADCL Mixer", SND_SOC_NOPM, 0, 0, adcl_mixer,
			   ARRAY_SIZE(adcl_mixer)),
	SND_SOC_DAPM_MIXER("ADCR Mixer", SND_SOC_NOPM, 0, 0, adcr_mixer,
			   ARRAY_SIZE(adcr_mixer)),
	SND_SOC_DAPM_REG(snd_soc_dapm_pga, "ADCL PGA", ANA_CDC1, ADCPGAL_EN, 3,
			 3, 0),
	SND_SOC_DAPM_REG(snd_soc_dapm_pga, "ADCR PGA", ANA_CDC1, ADCPGAR_EN, 3,
			 3, 0),
	SND_SOC_DAPM_ADC("ADCL", NULL, ANA_CDC1, ADCL_PD, 1),
	SND_SOC_DAPM_ADC_E("ADCR", NULL, ANA_CDC1, ADCR_PD, 1,
			   sc2723_adcr_event, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_AIF_OUT("Link ADCL", "Capture", 0, DIG_CFG0,
			     AUDIFA_ADCL_EN, 0),
	SND_SOC_DAPM_AIF_OUT("Link ADCR", "Capture", 1, DIG_CFG0,
			     AUDIFA_ADCR_EN, 0),

	SND_SOC_DAPM_OUTPUT("SPK"),
	SND_SOC_DAPM_OUTPUT("EAR"),
	SND_SOC_DAPM_OUTPUT("HPL"),
	SND_SOC_DAPM_OUTPUT("HPR"),
	SND_SOC_DAPM_INPUT("MIC"),
	SND_SOC_DAPM_INPUT("AUXMIC"),
	SND_SOC_DAPM_INPUT("HEADMIC"),
	SND_SOC_DAPM_INPUT("AIL"),
	SND_SOC_DAPM_INPUT("AIR"),
};

static const struct snd_soc_dapm_route sc2723_routes[] = {
	{ "BG", NULL, "VB" },
	{ "BG IBIAS", NULL, "BG" },
	{ "VCM", NULL, "BG IBIAS" },
	{ "VCM BUF", NULL, "VCM" },
	{ "VBO", NULL, "VB" },
	{ "Power", NULL, "VCM BUF" },
	{ "Power", NULL, "VBO" },
	{ "DAC Clock", NULL, "Power" },
	{ "Driver Clock", NULL, "Power" },
	{ "ADC Buffer", NULL, "Power" },
	{ "ADC Clock", NULL, "ADC Buffer" },
	{ "Main Mic Bias", NULL, "VCM" },
	{ "Aux Mic Bias", NULL, "VCM" },
	{ "Headset Mic Bias", NULL, "VCM" },

	{ "Link DACL", NULL, "DAC Clock" },
	{ "Link DACR", NULL, "DAC Clock" },
	{ "DACL", NULL, "Link DACL" },
	{ "DACR", NULL, "Link DACR" },

	{ "Speaker DACL", NULL, "DACL" },
	{ "Speaker DACR", NULL, "DACR" },
	{ "Speaker", "Switch", "Speaker DACL" },
	{ "Speaker", "Switch", "Speaker DACR" },
	{ "Speaker Driver", NULL, "Speaker" },
	{ "Speaker Driver", NULL, "Driver Clock" },
	{ "Speaker Amp", NULL, "Speaker Driver" },
	{ "SPK", NULL, "Speaker Amp" },

	{ "Earpiece DACL", NULL, "DACL" },
	{ "Earpiece", "Switch", "Earpiece DACL" },
	{ "Earpiece Driver", NULL, "Earpiece" },
	{ "Earpiece Driver", NULL, "Driver Clock" },
	{ "EAR", NULL, "Earpiece Driver" },

	{ "Headphone DACL", NULL, "DACL" },
	{ "Headphone DACR", NULL, "DACR" },
	{ "Headphone", "Switch", "Headphone DACL" },
	{ "Headphone", "Switch", "Headphone DACR" },
	{ "Class G", NULL, "Headphone" },
	{ "HPL Driver", NULL, "Class G" },
	{ "HPR Driver", NULL, "Class G" },
	{ "HPL Driver", NULL, "Driver Clock" },
	{ "HPR Driver", NULL, "Driver Clock" },
	{ "Headphone Amp", NULL, "HPL Driver" },
	{ "Headphone Amp", NULL, "HPR Driver" },
	{ "HPL", NULL, "Headphone Amp" },
	{ "HPR", NULL, "Headphone Amp" },

	{ "MIC", NULL, "Main Mic Bias" },
	{ "AUXMIC", NULL, "Aux Mic Bias" },
	{ "HEADMIC", NULL, "Headset Mic Bias" },
	{ "ADCL Mixer", "Main Mic Switch", "MIC" },
	{ "ADCR Mixer", "Main Mic Switch", "MIC" },
	{ "ADCL Mixer", "Aux Mic Switch", "AUXMIC" },
	{ "ADCR Mixer", "Aux Mic Switch", "AUXMIC" },
	{ "ADCL Mixer", "Headset Mic Switch", "HEADMIC" },
	{ "ADCR Mixer", "Headset Mic Switch", "HEADMIC" },
	{ "ADCL Mixer", "Line Left Switch", "AIL" },
	{ "ADCR Mixer", "Line Left Switch", "AIL" },
	{ "ADCL Mixer", "Line Right Switch", "AIR" },
	{ "ADCR Mixer", "Line Right Switch", "AIR" },
	{ "ADCL PGA", NULL, "ADCL Mixer" },
	{ "ADCR PGA", NULL, "ADCR Mixer" },
	{ "ADCL", NULL, "ADCL PGA" },
	{ "ADCR", NULL, "ADCR PGA" },
	{ "Link ADCL", NULL, "ADCL" },
	{ "Link ADCR", NULL, "ADCR" },
	{ "Link ADCL", NULL, "ADC Clock" },
	{ "Link ADCR", NULL, "ADC Clock" },
};

/* ---- headset socket ---- */

static const int sc2723_buttons[HEADSET_BUTTONS] = {
	SND_JACK_BTN_0, SND_JACK_BTN_1, SND_JACK_BTN_2,
};

static const int sc2723_button_keys[HEADSET_BUTTONS] = {
	KEY_MEDIA, KEY_VOLUMEUP, KEY_VOLUMEDOWN,
};

#define JACK_BUTTONS	(SND_JACK_BTN_0 | SND_JACK_BTN_1 | SND_JACK_BTN_2)

static void sc2723_headset_bias(struct sc2723_codec *codec, bool on)
{
	struct snd_soc_dapm_context *dapm =
		snd_soc_component_get_dapm(codec->component);

	/* buttons need the bias, also while nobody records */
	if (on)
		snd_soc_dapm_force_enable_pin(dapm, "Headset Mic Bias");
	else
		snd_soc_dapm_disable_pin(dapm, "Headset Mic Bias");
	snd_soc_dapm_sync(dapm);
}

/* voltage at the microphone contact, or an error */
static int sc2723_headset_measure(struct sc2723_codec *codec, int wait_ms)
{
	struct snd_soc_dapm_context *dapm =
		snd_soc_component_get_dapm(codec->component);
	struct regmap *map = codec->map;
	int i, val, sum = 0, ret = 0;

	regmap_update_bits(map, ANA_HDT0, HDT_V2ADC_EN | HDT_ADC_SEL,
			   HDT_V2ADC_EN | HDT_ADC_HEADMIC);
	/* playing or recording may start or stop at any time */
	snd_soc_dapm_force_enable_pin(dapm, "Power");
	snd_soc_dapm_sync(dapm);
	msleep(wait_ms);
	for (i = 0; i < 50 && ret >= 0; i++) {
		ret = iio_read_channel_raw(codec->mic_adc, &val);
		sum += val;
	}
	snd_soc_dapm_disable_pin(dapm, "Power");
	snd_soc_dapm_sync(dapm);
	regmap_update_bits(map, ANA_HDT0, HDT_V2ADC_EN | HDT_ADC_SEL, 0);
	return ret < 0 ? ret : sum / 50;
}

static void sc2723_plug_work(struct work_struct *work)
{
	struct sc2723_codec *codec = container_of(work, struct sc2723_codec,
						  plug_work.work);
	struct device *dev = codec->component->dev;
	bool plugged = gpiod_get_value_cansleep(codec->plug_gpio) > 0;
	int level;

	if (!codec->component->card->instantiated) {
		mod_delayed_work(system_freezable_wq, &codec->plug_work, HZ);
		return;
	}
	if (plugged == codec->plugged)
		return;
	if (!plugged) {
		if (codec->mic) {
			disable_irq(gpiod_to_irq(codec->button_gpio));
			cancel_delayed_work_sync(&codec->button_work);
			sc2723_headset_bias(codec, false);
		}
		codec->plugged = codec->mic = false;
		snd_soc_jack_report(&codec->jack, 0,
				    SND_JACK_HEADSET | JACK_BUTTONS);
		return;
	}

	sc2723_headset_bias(codec, true);
	regmap_update_bits(codec->map, ANA_PMU1, HDT_POWER, HDT_POWER);
	regmap_update_bits(codec->map, ANA_HDT0, HDT_INS_PD | HDT_PD |
			   HDT_INS_VREF | HDT_SDET | HDT_BUTTON,
			   HDT_SDET_2V5 | HDT_BUTTON_0V95);
	level = sc2723_headset_measure(codec, 150);
	if (level >= 0 && level < codec->mic_min)
		level = sc2723_headset_measure(codec, 150);
	/* pulled out again: the interrupt has queued this work once more */
	if (gpiod_get_value_cansleep(codec->plug_gpio) <= 0) {
		sc2723_headset_bias(codec, false);
		return;
	}
	codec->plugged = true;
	codec->mic = level >= (int)codec->mic_min;
	dev_info(dev, "plug with%s microphone (%d)\n",
		 codec->mic ? "" : "out", level);
	snd_soc_jack_report(&codec->jack, codec->mic ? SND_JACK_HEADSET :
			    SND_JACK_HEADPHONE, SND_JACK_HEADSET);
	if (codec->mic)
		enable_irq(gpiod_to_irq(codec->button_gpio));
	else
		sc2723_headset_bias(codec, false);
}

static void sc2723_button_work(struct work_struct *work)
{
	struct sc2723_codec *codec = container_of(work, struct sc2723_codec,
						  button_work.work);
	int i, level;

	if (gpiod_get_value_cansleep(codec->button_gpio) <= 0) {
		if (codec->jack.status & JACK_BUTTONS) {
			snd_soc_jack_report(&codec->jack, 0, JACK_BUTTONS);
			sc2723_settle_adcr(codec->map);
		}
		return;
	}
	if (codec->jack.status & JACK_BUTTONS)
		return;
	level = sc2723_headset_measure(codec, 1);
	/* a plug that leaves the socket looks like a button, too */
	if (level < 0 || gpiod_get_value_cansleep(codec->button_gpio) <= 0 ||
	    gpiod_get_value_cansleep(codec->plug_gpio) <= 0)
		return;
	dev_dbg(codec->component->dev, "button %d\n", level);
	for (i = 0; i < HEADSET_BUTTONS; i++)
		if (level <= codec->button_max[i])
			break;
	if (i < HEADSET_BUTTONS)
		snd_soc_jack_report(&codec->jack, sc2723_buttons[i],
				    JACK_BUTTONS);
}

static irqreturn_t sc2723_plug_irq(int irq, void *data)
{
	struct sc2723_codec *codec = data;

	pm_wakeup_event(codec->component->dev, 2000);
	mod_delayed_work(system_freezable_wq, &codec->plug_work,
			 msecs_to_jiffies(PLUG_SETTLE_MS));
	return IRQ_HANDLED;
}

static irqreturn_t sc2723_button_irq(int irq, void *data)
{
	struct sc2723_codec *codec = data;

	mod_delayed_work(system_freezable_wq, &codec->button_work,
			 msecs_to_jiffies(BUTTON_SETTLE_MS));
	return IRQ_HANDLED;
}

static int sc2723_jack_probe(struct sc2723_codec *codec)
{
	struct snd_soc_component *component = codec->component;
	int i, ret;

	if (!codec->plug_gpio)
		return 0;
	ret = snd_soc_card_jack_new(component->card, "Headset",
				    SND_JACK_HEADSET | JACK_BUTTONS,
				    &codec->jack, NULL, 0);
	if (ret)
		return ret;
	for (i = 0; i < HEADSET_BUTTONS; i++)
		snd_jack_set_key(codec->jack.jack, sc2723_buttons[i],
				 sc2723_button_keys[i]);

	regmap_update_bits(codec->map, MODULE_EN, MODULE_EN_HDT, MODULE_EN_HDT);
	regmap_update_bits(codec->map, CLK_EN, CLK_EN_HDT, CLK_EN_HDT);
	codec->plugged = codec->mic = false;

	irq_set_status_flags(gpiod_to_irq(codec->button_gpio), IRQ_NOAUTOEN);
	ret = request_irq(gpiod_to_irq(codec->button_gpio), sc2723_button_irq,
			  IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
			  "headset-button", codec);
	if (ret)
		return ret;
	ret = request_irq(gpiod_to_irq(codec->plug_gpio), sc2723_plug_irq,
			  IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
			  "headset-plug", codec);
	if (ret) {
		free_irq(gpiod_to_irq(codec->button_gpio), codec);
		return ret;
	}
	mod_delayed_work(system_freezable_wq, &codec->plug_work, 0);
	return 0;
}

static void sc2723_jack_remove(struct sc2723_codec *codec)
{
	if (!codec->plug_gpio)
		return;
	free_irq(gpiod_to_irq(codec->plug_gpio), codec);
	cancel_delayed_work_sync(&codec->plug_work);
	free_irq(gpiod_to_irq(codec->button_gpio), codec);
	cancel_delayed_work_sync(&codec->button_work);
	regmap_update_bits(codec->map, CLK_EN, CLK_EN_HDT, 0);
	regmap_update_bits(codec->map, MODULE_EN, MODULE_EN_HDT, 0);
}

static int sc2723_component_probe(struct snd_soc_component *component)
{
	struct sc2723_codec *codec = snd_soc_component_get_drvdata(component);
	struct regmap *map = codec->map;
	unsigned int id;
	int ret;

	/* registers need this clock; volumes may be set while nothing plays */
	ret = regmap_update_bits(map, MODULE_EN, MODULE_EN_AUD, MODULE_EN_AUD);
	if (!ret)
		ret = regmap_update_bits(map, ARM_RST, ARM_RST_AUD,
					 ARM_RST_AUD);
	usleep_range(10, 20);
	if (!ret)
		ret = regmap_update_bits(map, ARM_RST, ARM_RST_AUD, 0);
	if (!ret)
		ret = regmap_read(map, CHIP_ID_LOW, &id);
	if (ret)
		return ret;
	codec->first_revision = !(id & 0xfff);
	snd_soc_component_init_regmap(component, map);

	/* 0 dB everywhere, headphones and earpiece quieter, 18 dB for mics */
	regmap_write(map, ANA_CDC10, 7 << 13 | 7 << 10);
	regmap_write(map, ANA_CDC11, 8 << 12);
	regmap_write(map, ANA_CDC12, 10 << 12 | 8 << 8 | 8 << 4);
	regmap_write(map, ANA_CDC9, 24 << 10 | 24 << 4);
	ret = regmap_write(map, ANA_CDC8, 3 << 14 | 3 << 12 | 3 << 10);
	if (ret)
		return ret;
	codec->component = component;
	return sc2723_jack_probe(codec);
}

static void sc2723_component_remove(struct snd_soc_component *component)
{
	struct sc2723_codec *codec = snd_soc_component_get_drvdata(component);

	sc2723_jack_remove(codec);
	codec->component = NULL;
	regmap_update_bits(codec->map, MODULE_EN, MODULE_EN_AUD, 0);
	component->regmap = NULL;	/* it belongs to the PMIC driver */
}

static const struct snd_soc_component_driver sc2723_component = {
	.probe			= sc2723_component_probe,
	.remove			= sc2723_component_remove,
	.controls		= sc2723_controls,
	.num_controls		= ARRAY_SIZE(sc2723_controls),
	.dapm_widgets		= sc2723_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(sc2723_widgets),
	.dapm_routes		= sc2723_routes,
	.num_dapm_routes	= ARRAY_SIZE(sc2723_routes),
	.use_pmdown_time	= 1,
	.non_legacy_dai_naming	= 1,
};

static struct snd_soc_dai_driver sc2723_dai = {
	.name = "sc2723-hifi",
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_8000_96000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name	= "Capture",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_8000_96000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
};

static int sc2723_parse_socket(struct device *dev, struct sc2723_codec *codec)
{
	int ret;

	INIT_DELAYED_WORK(&codec->plug_work, sc2723_plug_work);
	INIT_DELAYED_WORK(&codec->button_work, sc2723_button_work);
	codec->plug_gpio = devm_gpiod_get_optional(dev, "headset-plug",
						   GPIOD_IN);
	if (IS_ERR_OR_NULL(codec->plug_gpio))
		return PTR_ERR_OR_ZERO(codec->plug_gpio);
	codec->button_gpio = devm_gpiod_get(dev, "headset-button", GPIOD_IN);
	if (IS_ERR(codec->button_gpio))
		return PTR_ERR(codec->button_gpio);
	codec->mic_adc = devm_iio_channel_get(dev, "headset-mic");
	if (IS_ERR(codec->mic_adc))
		return PTR_ERR(codec->mic_adc);
	ret = device_property_read_u32(dev, "sprd,headset-mic-min",
				       &codec->mic_min);
	if (ret)
		return ret;
	return device_property_read_u32_array(dev, "sprd,headset-button-max",
					      codec->button_max,
					      HEADSET_BUTTONS);
}

static int sc2723_codec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc2723_codec *codec;
	int ret;

	codec = devm_kzalloc(dev, sizeof(*codec), GFP_KERNEL);
	if (!codec)
		return -ENOMEM;
	codec->map = dev_get_regmap(dev->parent, NULL);
	if (!codec->map)
		return -ENODEV;
	ret = sc2723_parse_socket(dev, codec);
	if (ret) {
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "headset socket: %d\n", ret);
		return ret;
	}
	platform_set_drvdata(pdev, codec);
	return devm_snd_soc_register_component(dev, &sc2723_component,
					       &sc2723_dai, 1);
}

static int __maybe_unused sc2723_codec_resume(struct device *dev)
{
	struct sc2723_codec *codec = dev_get_drvdata(dev);

	/* the plug may have changed meanwhile */
	if (codec->component && codec->plug_gpio)
		mod_delayed_work(system_freezable_wq, &codec->plug_work, 0);
	return 0;
}

static SIMPLE_DEV_PM_OPS(sc2723_codec_pm_ops, NULL, sc2723_codec_resume);

static const struct of_device_id sc2723_codec_of_match[] = {
	{ .compatible = "sprd,sc2723-codec" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2723_codec_of_match);

static struct platform_driver sc2723_codec_driver = {
	.probe	= sc2723_codec_probe,
	.driver	= {
		.name		= "sc2723-codec",
		.of_match_table	= sc2723_codec_of_match,
		.pm		= &sc2723_codec_pm_ops,
	},
};
module_platform_driver(sc2723_codec_driver);

MODULE_DESCRIPTION("Spreadtrum SC2723 PMIC audio codec");
MODULE_LICENSE("GPL");
