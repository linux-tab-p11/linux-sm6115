// SPDX-License-Identifier: GPL-2.0-only
/*
 * Everest Semiconductor ES7210 four channel ADC
 *
 * Minimal support for the ES7210 as an auxiliary device feeding the TDM input
 * of a voice processor, which provides the clocks: the ADC is configured at
 * probe for 4 channels on one TDM line and only started and stopped with the
 * capture.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define ES7210_RESET		0x00
#define ES7210_CLK_ON_OFF	0x01
#define ES7210_POWER_DOWN	0x06
#define ES7210_ADC34_HPF	0x0b
#define ES7210_ADC12_MUTE	0x14
#define ES7210_ADC34_MUTE	0x15
#define ES7210_ANALOG_SYS	0x40
#define ES7210_CHIP_ID1		0x3d
#define ES7210_CHIP_ID0		0x3e
#define ES7210_MIC12_POWER	0x4b
#define ES7210_MIC34_POWER	0x4c
#define ES7210_MAX_REG		0x4e

struct es7210_reg_seq {
	u8 reg;
	u8 val;
};

/* Configuration of the TB-J606L vendor kernel, after the reset */
static const struct es7210_reg_seq es7210_init[] = {
	{ 0x00, 0x32 }, { 0x0d, 0x09 }, { 0x09, 0x20 }, { 0x0a, 0x20 },
	{ 0x23, 0x2a }, { 0x22, 0x0a }, { 0x21, 0x2a }, { 0x20, 0x0a },
	{ 0x08, 0x14 }, { 0x11, 0x63 }, { 0x12, 0x01 }, { 0x40, 0xc3 },
	{ 0x41, 0x70 }, { 0x42, 0x70 }, { 0x1b, 0xb9 }, { 0x1c, 0xb9 },
	{ 0x1d, 0xb9 }, { 0x1e, 0xb9 }, { 0x43, 0x10 }, { 0x44, 0x10 },
	{ 0x45, 0x10 }, { 0x46, 0x10 }, { 0x47, 0x08 }, { 0x48, 0x08 },
	{ 0x49, 0x08 }, { 0x4a, 0x08 }, { 0x07, 0x20 }, { 0x02, 0x41 },
	{ 0x06, 0x00 }, { 0x4b, 0x0f }, { 0x4c, 0x0f }, { 0x00, 0x71 },
	{ 0x00, 0x41 },
};

static const struct es7210_reg_seq es7210_start[] = {
	{ ES7210_ADC12_MUTE, 0x03 }, { ES7210_ADC34_MUTE, 0x03 },
	{ ES7210_POWER_DOWN, 0x00 }, { ES7210_CLK_ON_OFF, 0x20 },
	{ ES7210_ANALOG_SYS, 0x42 }, { ES7210_ADC34_HPF, 0x02 },
	{ ES7210_MIC12_POWER, 0x00 }, { ES7210_MIC34_POWER, 0x00 },
	{ ES7210_ADC12_MUTE, 0x00 }, { ES7210_ADC34_MUTE, 0x00 },
};

static const struct es7210_reg_seq es7210_stop[] = {
	{ ES7210_ADC12_MUTE, 0x03 }, { ES7210_ADC34_MUTE, 0x03 },
	{ ES7210_POWER_DOWN, 0x00 }, { ES7210_MIC12_POWER, 0xff },
	{ ES7210_MIC34_POWER, 0xff }, { ES7210_ADC34_HPF, 0xd0 },
	{ ES7210_ANALOG_SYS, 0x80 }, { ES7210_CLK_ON_OFF, 0x7f },
	{ ES7210_POWER_DOWN, 0x07 },
};

static int es7210_write_seq(struct regmap *regmap,
			    const struct es7210_reg_seq *seq, unsigned int n)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = regmap_write(regmap, seq[i].reg, seq[i].val);
		if (ret)
			return ret;
	}

	return 0;
}

static int es7210_adc_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct regmap *regmap = dev_get_regmap(component->dev, NULL);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		return es7210_write_seq(regmap, es7210_start,
					ARRAY_SIZE(es7210_start));
	case SND_SOC_DAPM_PRE_PMD:
		return es7210_write_seq(regmap, es7210_stop,
					ARRAY_SIZE(es7210_stop));
	}

	return 0;
}

static const struct snd_soc_dapm_widget es7210_widgets[] = {
	SND_SOC_DAPM_INPUT("AIN1"),
	SND_SOC_DAPM_INPUT("AIN2"),
	SND_SOC_DAPM_INPUT("AIN3"),
	SND_SOC_DAPM_INPUT("AIN4"),
	SND_SOC_DAPM_ADC_E("ADC", NULL, SND_SOC_NOPM, 0, 0, es7210_adc_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
};

static const struct snd_soc_dapm_route es7210_routes[] = {
	{ "ADC", NULL, "AIN1" },
	{ "ADC", NULL, "AIN2" },
	{ "ADC", NULL, "AIN3" },
	{ "ADC", NULL, "AIN4" },
};

static const struct snd_soc_component_driver es7210_component = {
	.dapm_widgets = es7210_widgets,
	.num_dapm_widgets = ARRAY_SIZE(es7210_widgets),
	.dapm_routes = es7210_routes,
	.num_dapm_routes = ARRAY_SIZE(es7210_routes),
	.endianness = 1,
};

static const struct regmap_config es7210_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = ES7210_MAX_REG,
	.cache_type = REGCACHE_NONE,
};

static int es7210_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct regmap *regmap;
	unsigned int id1, id0;
	int ret;

	regmap = devm_regmap_init_i2c(i2c, &es7210_regmap);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = regmap_read(regmap, ES7210_CHIP_ID1, &id1);
	if (!ret)
		ret = regmap_read(regmap, ES7210_CHIP_ID0, &id0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the chip id\n");
	if (id1 != 0x72 || id0 != 0x10)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip id %02x%02x\n", id1, id0);

	ret = regmap_write(regmap, ES7210_RESET, 0xff);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = es7210_write_seq(regmap, es7210_init, ARRAY_SIZE(es7210_init));
	if (!ret)
		ret = es7210_write_seq(regmap, es7210_stop,
				       ARRAY_SIZE(es7210_stop));
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure the ADC\n");

	return devm_snd_soc_register_component(dev, &es7210_component, NULL, 0);
}

static const struct of_device_id es7210_of_match[] = {
	{ .compatible = "everest,es7210" },
	{ }
};
MODULE_DEVICE_TABLE(of, es7210_of_match);

static const struct i2c_device_id es7210_i2c_id[] = {
	{ "es7210" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, es7210_i2c_id);

static struct i2c_driver es7210_driver = {
	.driver = {
		.name = "es7210",
		.of_match_table = es7210_of_match,
	},
	.probe = es7210_probe,
	.id_table = es7210_i2c_id,
};
module_i2c_driver(es7210_driver);

MODULE_DESCRIPTION("Everest Semiconductor ES7210 ADC driver");
MODULE_AUTHOR("Daniele Baracchi <daniele.baracchi@gmail.com>");
MODULE_LICENSE("GPL");
