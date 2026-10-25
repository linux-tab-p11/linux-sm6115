// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020, Linaro Limited

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/bitops.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <linux/soundwire/sdw.h>
#include <sound/jack.h>
#include <linux/input-event-codes.h>
#include "qdsp6/q6afe.h"
#include "common.h"
#include "usb_offload_utils.h"
#include "sdw.h"

#define MI2S_BCLK_RATE		1536000

struct sm8250_snd_data {
	bool stream_prepared[AFE_PORT_MAX];
	/* LPASS clock each CPU DAI has turned on, and its direction */
	int dai_clk_id[AFE_PORT_MAX];
	int dai_clk_dir[AFE_PORT_MAX];
	struct snd_soc_card *card;
	struct snd_soc_jack jack;
	struct snd_soc_jack usb_offload_jack;
	bool usb_offload_jack_setup;
	struct snd_soc_jack dp_jack;
	bool jack_setup;
};

static int sm8250_snd_init(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	switch (cpu_dai->id) {
	case DISPLAY_PORT_RX:
		return qcom_snd_dp_jack_setup(rtd, &data->dp_jack, 0);
	case USB_RX:
		return qcom_snd_usb_offload_jack_setup(rtd, &data->usb_offload_jack,
						       &data->usb_offload_jack_setup);
	case RX_CODEC_DMA_RX_0:
		/*
		 * The RX macro digital gain goes up to +40 dB. Userspace that
		 * maps full volume to the top of the range (PipeWire, PulseAudio)
		 * would clip there, so stop the interpolator gains at 0 dB.
		 */
		snd_soc_limit_volume(rtd->card, "RX_RX0 Digital Volume", 84);
		snd_soc_limit_volume(rtd->card, "RX_RX1 Digital Volume", 84);
		snd_soc_limit_volume(rtd->card, "RX_RX2 Digital Volume", 84);
		fallthrough;
	default:
		return qcom_snd_wcd_jack_setup(rtd, &data->jack, &data->jack_setup);
	}
}

static void sm8250_snd_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	if (cpu_dai->id == USB_RX)
		qcom_snd_usb_offload_jack_remove(rtd,
						 &data->usb_offload_jack_setup);

}

static bool sm8250_is_tdm(struct snd_soc_dai *cpu_dai)
{
	return cpu_dai->id >= PRIMARY_TDM_RX_0 &&
	       cpu_dai->id <= QUINARY_TDM_TX_7;
}

/*
 * Turn on an LPASS clock of a CPU DAI, and remember it: the DSP keeps any
 * clock it was asked for running, and with it stays awake, until it is
 * turned off again in sm8250_snd_shutdown().
 */
static int sm8250_set_dai_clk(struct snd_soc_dai *cpu_dai, int clk_id,
			      unsigned int freq, int dir)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(cpu_dai->component->card);
	int ret;

	ret = snd_soc_dai_set_sysclk(cpu_dai, clk_id, freq, dir);
	if (!ret) {
		data->dai_clk_id[cpu_dai->id] = clk_id;
		data->dai_clk_dir[cpu_dai->id] = dir;
	}

	return ret;
}

/* Turn the clock of a CPU DAI off, unless another DAI still uses it */
static void sm8250_put_dai_clk(struct snd_soc_dai *cpu_dai)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(cpu_dai->component->card);
	int clk_id = data->dai_clk_id[cpu_dai->id];
	int i;

	if (!clk_id)
		return;

	data->dai_clk_id[cpu_dai->id] = 0;
	for (i = 0; i < AFE_PORT_MAX; i++)
		if (data->dai_clk_id[i] == clk_id)
			return;

	snd_soc_dai_set_sysclk(cpu_dai, clk_id, 0,
			       data->dai_clk_dir[cpu_dai->id]);
}

/*
 * A codec with a single rate and format, like a voice processor streaming
 * its own output, imposes them on the back end.
 */
static void sm8250_codec_fixed_params(struct snd_soc_pcm_runtime *rtd,
				      struct snd_interval *rate,
				      struct snd_interval *channels,
				      struct snd_mask *fmt)
{
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	const struct snd_soc_pcm_stream *stream;
	unsigned int r;

	stream = &codec_dai->driver->playback;
	if (!stream->formats)
		stream = &codec_dai->driver->capture;

	if (!is_power_of_2(stream->rates) || stream->rates & SNDRV_PCM_RATE_KNOT ||
	    hweight64(stream->formats) != 1)
		return;

	r = snd_pcm_rate_bit_to_rate(stream->rates);
	if (!r)
		return;

	rate->min = rate->max = r;
	channels->min = channels->max = stream->channels_max;
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, (__force snd_pcm_format_t)__ffs64(stream->formats));
}

static int sm8250_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct qcom_snd_tdm_slot_cfg cpu_cfg = {}, codec_cfg = {};

	rate->min = rate->max = 48000;
	channels->min = channels->max = 2;
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S16_LE);

	sm8250_codec_fixed_params(rtd, rate, channels, fmt);

	/* A TDM link uses its slots: one channel per active slot */
	if (sm8250_is_tdm(cpu_dai) &&
	    !qcom_snd_get_dai_tdm_slots(rtd, &cpu_cfg, &codec_cfg) &&
	    cpu_cfg.slots) {
		unsigned int mask = (cpu_dai->id & 1) ? cpu_cfg.tx_mask :
							cpu_cfg.rx_mask;

		channels->min = channels->max = hweight32(mask) ?: cpu_cfg.slots;
		/* 16-bit samples, in slots of any width */
	}

	return 0;
}

/*
 * Configure a TDM link from the slots described for its CPU and codec DAIs:
 * the slots, the channel to slot mapping (byte offsets in the frame) and
 * the bit clock of the TDM interface.
 */
static int sm8250_tdm_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct qcom_snd_tdm_slot_cfg cpu_cfg = {}, codec_cfg = {};
	unsigned int offsets[8], channels = params_channels(params), i;
	int clk_id, ret;

	ret = qcom_snd_get_dai_tdm_slots(rtd, &cpu_cfg, &codec_cfg);
	if (ret)
		return ret == -ENOENT ? 0 : ret;
	if (!cpu_cfg.slots)
		return 0;

	ret = qcom_snd_apply_dai_tdm_slots_cfg(rtd, &cpu_cfg, &codec_cfg);
	if (ret)
		return ret;

	channels = min_t(unsigned int, channels, ARRAY_SIZE(offsets));
	for (i = 0; i < channels; i++)
		offsets[i] = i * cpu_cfg.slot_width / 8;

	if (cpu_dai->id & 1)
		ret = snd_soc_dai_set_channel_map(cpu_dai, channels, offsets,
						  0, NULL);
	else
		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL, channels,
						  offsets);
	if (ret)
		return ret;

	/* The bit clocks of the TDM groups (16 ports each) follow each other */
	clk_id = Q6AFE_LPASS_CLK_ID_PRI_TDM_IBIT +
		 2 * ((cpu_dai->id - PRIMARY_TDM_RX_0) / 16);

	return sm8250_set_dai_clk(cpu_dai, clk_id,
				  params_rate(params) * cpu_cfg.slots *
				  cpu_cfg.slot_width,
				  SNDRV_PCM_STREAM_PLAYBACK);
}

static int sm8250_snd_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	if (sm8250_is_tdm(cpu_dai))
		return sm8250_tdm_hw_params(substream, params);

	switch (cpu_dai->id) {
	case SECONDARY_MI2S_TX:
		/*
		 * The codec drives the bit clock and frame sync, LPASS still
		 * needs its external bit clock enabled at the stream rate
		 */
		return sm8250_set_dai_clk(cpu_dai,
					  Q6AFE_LPASS_CLK_ID_SEC_MI2S_EBIT,
					  params_rate(params) *
					  params_channels(params) *
					  params_physical_width(params),
					  SNDRV_PCM_STREAM_CAPTURE);
	default:
		return 0;
	}
}

static int sm8250_snd_startup(struct snd_pcm_substream *substream)
{
	unsigned int fmt = SND_SOC_DAIFMT_BP_FP;
	unsigned int codec_dai_fmt = SND_SOC_DAIFMT_BC_FC;
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		sm8250_set_dai_clk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case SECONDARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		sm8250_set_dai_clk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case TERTIARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		sm8250_set_dai_clk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case QUINARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		sm8250_set_dai_clk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_QUI_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case SENARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_SEN_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case LPI_MI2S_RX_0:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		sm8250_set_dai_clk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_INT0_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case SECONDARY_MI2S_TX:
		/* Capture from a codec providing the clocks */
		fmt = SND_SOC_DAIFMT_BC_FC | SND_SOC_DAIFMT_NB_NF |
		      SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, SND_SOC_DAIFMT_CBP_CFP |
				    SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S);
		break;
	case LPI_MI2S_TX_3:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		sm8250_set_dai_clk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_INT3_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_CAPTURE);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	default:
		break;
	}

	return qcom_snd_sdw_startup(substream);
}

static void sm8250_snd_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	sm8250_put_dai_clk(snd_soc_rtd_to_cpu(rtd, 0));
	qcom_snd_sdw_shutdown(substream);
}

static int sm8250_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	return qcom_snd_sdw_prepare(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sm8250_snd_hw_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return qcom_snd_sdw_hw_free(substream, &data->stream_prepared[cpu_dai->id]);
}

static const struct snd_soc_ops sm8250_be_ops = {
	.startup = sm8250_snd_startup,
	.hw_params = sm8250_snd_hw_params,
	.shutdown = sm8250_snd_shutdown,
	.hw_free = sm8250_snd_hw_free,
	.prepare = sm8250_snd_prepare,
};

static void sm8250_add_be_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1) {
			link->init = sm8250_snd_init;
			link->exit = sm8250_snd_exit;
			link->be_hw_params_fixup = sm8250_be_hw_params_fixup;
			link->ops = &sm8250_be_ops;
		}
	}
}

static int sm8250_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct sm8250_snd_data *data;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc_obj(dev, *card);
	if (!card)
		return -ENOMEM;

	card->owner = THIS_MODULE;
	/* Allocate the private data */
	data = devm_kzalloc_obj(dev, *data);
	if (!data)
		return -ENOMEM;

	card->dev = dev;
	dev_set_drvdata(dev, card);
	snd_soc_card_set_drvdata(card, data);
	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	card->driver_name = of_device_get_match_data(dev);
	sm8250_add_be_ops(card);
	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id snd_sm8250_dt_match[] = {
	{ .compatible = "fairphone,fp4-sndcard", .data = "sm7225" },
	{ .compatible = "fairphone,fp5-sndcard", .data = "qcm6490" },
	{ .compatible = "lenovo,j606l-sndcard", .data = "sm4250" },
	{ .compatible = "motorola,dubai-sndcard", .data = "sm7325" },
	{ .compatible = "qcom,qrb2210-sndcard", .data = "qcm2290" },
	{ .compatible = "qcom,qrb4210-rb2-sndcard", .data = "sm4250" },
	{ .compatible = "qcom,qrb5165-rb5-sndcard", .data = "sm8250" },
	{ .compatible = "qcom,sdm660-sndcard", .data = "sdm660" },
	{ .compatible = "qcom,sm8250-sndcard", .data = "sm8250" },
	{}
};

MODULE_DEVICE_TABLE(of, snd_sm8250_dt_match);

static struct platform_driver snd_sm8250_driver = {
	.probe  = sm8250_platform_probe,
	.driver = {
		.name = "snd-sm8250",
		.of_match_table = snd_sm8250_dt_match,
	},
};
module_platform_driver(snd_sm8250_driver);
MODULE_AUTHOR("Srinivas Kandagatla <srinivas.kandagatla@linaro.org");
MODULE_DESCRIPTION("SM8250 ASoC Machine Driver");
MODULE_LICENSE("GPL");
