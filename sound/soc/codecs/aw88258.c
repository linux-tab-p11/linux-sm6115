// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW88258 smart power amplifier
 *
 * The amplifier is configured by a register list from an Awinic ACF file,
 * which also sets its I2S/TDM format and slot: the driver only powers the
 * amplifier up and down with the audio stream.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define AW88258_ID_REG			0x00
#define AW88258_SYSST_REG		0x01
#define AW88258_SYSINT_REG		0x02
#define AW88258_SYSINTM_REG		0x03
#define AW88258_SYSCTRL_REG		0x04
#define AW88258_SYSCTRL2_REG		0x05
#define AW88258_I2SCTRL1_REG		0x06
#define AW88258_I2SCTRL2_REG		0x07
#define AW88258_HAGCCFG4_REG		0x0c
#define AW88258_MAX_REG			0x7f

#define AW88258_CHIP_ID			0x1852

#define AW88258_SYSST_PLLS		BIT(0)
#define AW88258_SYSST_CLKS		BIT(4)
#define AW88258_SYSINTM_DEFAULT		0xefbf
#define AW88258_SYSCTRL_PWDN		BIT(0)
#define AW88258_SYSCTRL2_HMUTE		BIT(4)
/* Attenuation: steps of 6 dB in the high nibble, of 0.5 dB in the low one */
#define AW88258_HAGCCFG4_VOL		GENMASK(15, 8)
/* Channel of the received slot pair: 1 left, 2 right, 3 average */
#define AW88258_I2SCTRL1_CHSEL		GENMASK(11, 10)
/* Received TDM slots, one bit each */
#define AW88258_I2SCTRL2_RXSLOTS	GENMASK(11, 8)
#define AW88258_VOL_STEPS_6DB		12
#define AW88258_VOL_MAX			191

#define AW88258_FW_NAME			"aw88258_acf.bin"

/* ACF file: a header, then a table of device sections */
#define AW_ACF_ID			0x0a15f908
#define AW_ACF_HDR_SIZE			80
#define AW_ACF_SEC_SIZE			24
#define AW_ACF_SEC_DEVICE		1
#define AW_ACF_SEC_REG			4

struct aw88258 {
	struct device *dev;
	struct regmap *regmap;
	const char *fw_name;
	u32 dev_index;

	struct mutex lock;		/* serializes configuration and power */
	u8 *regs;			/* register list, 4 bytes per entry */
	size_t regs_len;
	bool configured;
	bool powered;
	int attenuation;		/* in 0.5 dB steps, negative: as in the ACF */
	int chsel;			/* negative: as in the ACF */
	int rx_slots;			/* negative: as in the ACF */
};

static unsigned int aw88258_att_to_reg(int att)
{
	return FIELD_PREP(AW88258_HAGCCFG4_VOL,
			  (att / AW88258_VOL_STEPS_6DB) << 4 |
			  att % AW88258_VOL_STEPS_6DB);
}

static int aw88258_reg_to_att(unsigned int val)
{
	val = FIELD_GET(AW88258_HAGCCFG4_VOL, val);

	return min_t(int, (val >> 4) * AW88258_VOL_STEPS_6DB + (val & 0xf),
		     AW88258_VOL_MAX);
}

/*
 * Only the status registers change behind the driver's back: caching the
 * rest keeps mute and volume changes to a single write, as reads on the
 * shared I2C bus are what the GSI occasionally stalls.
 */
static bool aw88258_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case AW88258_ID_REG:
	case AW88258_SYSST_REG:
	case AW88258_SYSINT_REG:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config aw88258_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = AW88258_MAX_REG,
	.volatile_reg = aw88258_volatile_reg,
	.cache_type = REGCACHE_MAPLE,
	.val_format_endian = REGMAP_ENDIAN_BIG,
};

/*
 * Find the register list of the first profile of our device: a device
 * section (its index in the first info word) holds a table of sub
 * sections, relative to it, the first register one being the default
 * profile.
 */
static int aw88258_parse_acf(struct aw88258 *aw, const struct firmware *fw)
{
	const u8 *d = fw->data;
	u32 entry_size, entry_num, sh_offset, i, j;

	if (fw->size < AW_ACF_HDR_SIZE || get_unaligned_le32(d) != AW_ACF_ID)
		return -EINVAL;

	entry_size = get_unaligned_le32(d + 52);
	entry_num = get_unaligned_le32(d + 56);
	sh_offset = get_unaligned_le32(d + 60);
	if (entry_size != AW_ACF_SEC_SIZE || sh_offset > fw->size ||
	    entry_num > (fw->size - sh_offset) / entry_size)
		return -EINVAL;

	for (i = 0; i < entry_num; i++) {
		const u8 *sec = d + sh_offset + i * entry_size;
		u32 dev_off = get_unaligned_le32(sec + 4);

		if (get_unaligned_le32(sec) != AW_ACF_SEC_DEVICE ||
		    get_unaligned_le32(sec + 12) != aw->dev_index)
			continue;

		/* The sub section table is right at the device section */
		for (j = 0; dev_off + (j + 1) * AW_ACF_SEC_SIZE <= fw->size; j++) {
			const u8 *sub = d + dev_off + j * AW_ACF_SEC_SIZE;
			u32 off = dev_off + get_unaligned_le32(sub + 4);
			u32 size = get_unaligned_le32(sub + 8);

			if (get_unaligned_le32(sub) != AW_ACF_SEC_REG)
				break;
			if (!size || size % 4 || off > fw->size ||
			    size > fw->size - off)
				return -EINVAL;

			aw->regs = devm_kmemdup(aw->dev, d + off, size,
						GFP_KERNEL);
			if (!aw->regs)
				return -ENOMEM;
			aw->regs_len = size;
			return 0;
		}
		break;
	}

	return -ENOENT;
}

/* Write the register list, keeping the amplifier powered down and muted */
static int aw88258_configure(struct aw88258 *aw)
{
	const struct firmware *fw;
	size_t i;
	int ret;

	if (!aw->regs) {
		ret = request_firmware(&fw, aw->fw_name, aw->dev);
		if (ret)
			return dev_err_probe(aw->dev, ret, "cannot load %s\n",
					     aw->fw_name);
		ret = aw88258_parse_acf(aw, fw);
		release_firmware(fw);
		if (ret) {
			dev_err(aw->dev, "no registers for device %u in %s: %d\n",
				aw->dev_index, aw->fw_name, ret);
			return ret;
		}
	}

	for (i = 0; i < aw->regs_len; i += 4) {
		unsigned int reg = get_unaligned_le16(aw->regs + i);
		unsigned int val = get_unaligned_le16(aw->regs + i + 2);

		switch (reg) {
		case AW88258_SYSINTM_REG:
			val = AW88258_SYSINTM_DEFAULT;
			break;
		case AW88258_SYSCTRL_REG:
			val |= AW88258_SYSCTRL_PWDN;
			break;
		case AW88258_SYSCTRL2_REG:
			val |= AW88258_SYSCTRL2_HMUTE;
			break;
		case AW88258_I2SCTRL1_REG:
			if (aw->chsel < 0)
				aw->chsel = FIELD_GET(AW88258_I2SCTRL1_CHSEL, val);
			val &= ~AW88258_I2SCTRL1_CHSEL;
			val |= FIELD_PREP(AW88258_I2SCTRL1_CHSEL, aw->chsel);
			break;
		case AW88258_I2SCTRL2_REG:
			if (aw->rx_slots < 0)
				aw->rx_slots = FIELD_GET(AW88258_I2SCTRL2_RXSLOTS, val);
			val &= ~AW88258_I2SCTRL2_RXSLOTS;
			val |= FIELD_PREP(AW88258_I2SCTRL2_RXSLOTS, aw->rx_slots);
			break;
		case AW88258_HAGCCFG4_REG:
			if (aw->attenuation < 0)
				aw->attenuation = aw88258_reg_to_att(val);
			val &= ~AW88258_HAGCCFG4_VOL;
			val |= aw88258_att_to_reg(aw->attenuation);
			break;
		}

		ret = regmap_write(aw->regmap, reg, val);
		if (ret)
			return ret;
	}

	aw->configured = true;
	return 0;
}

/* Returns -ENOLCK if the PLL does not lock, another error if I2C fails */
static int aw88258_try_power_on(struct aw88258 *aw)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(100);
	unsigned int sysst;
	int ret;

	ret = regmap_clear_bits(aw->regmap, AW88258_SYSCTRL_REG,
				AW88258_SYSCTRL_PWDN);
	if (ret)
		return ret;

	/* Let the amplifier power up before polling it */
	usleep_range(10000, 11000);

	/* The PLL locks on the I2S/TDM clocks */
	for (;;) {
		ret = regmap_read(aw->regmap, AW88258_SYSST_REG, &sysst);
		if (ret)
			return ret;
		if ((sysst & (AW88258_SYSST_PLLS | AW88258_SYSST_CLKS)) ==
		    (AW88258_SYSST_PLLS | AW88258_SYSST_CLKS))
			break;
		if (time_after(jiffies, timeout)) {
			dev_err(aw->dev, "no clock lock, status %#06x\n", sysst);
			regmap_set_bits(aw->regmap, AW88258_SYSCTRL_REG,
					AW88258_SYSCTRL_PWDN);
			return -ENOLCK;
		}
		usleep_range(5000, 6000);
	}

	return 0;
}

static int aw88258_power_on(struct aw88258 *aw)
{
	int tries = 0, ret;

	/*
	 * A transfer on the shared I2C bus can fail while the bus recovers
	 * from a stall: start over rather than fail the stream.
	 */
	do {
		ret = aw88258_try_power_on(aw);
	} while (ret && ret != -ENOLCK && ++tries < 3);

	if (ret && ret != -ENOLCK)
		dev_err(aw->dev, "cannot power on: %d\n", ret);

	return ret;
}

static void aw88258_power_off(struct aw88258 *aw)
{
	regmap_set_bits(aw->regmap, AW88258_SYSCTRL2_REG,
			AW88258_SYSCTRL2_HMUTE);
	regmap_set_bits(aw->regmap, AW88258_SYSCTRL_REG, AW88258_SYSCTRL_PWDN);
}

/*
 * The amplifier is powered by DAPM, which keeps it on for pmdown_time after
 * a stream stops: back to back streams only toggle the mute.
 */
static int aw88258_pa_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aw88258 *aw = snd_soc_component_get_drvdata(component);
	int ret = 0;

	mutex_lock(&aw->lock);
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		if (!aw->configured)
			ret = aw88258_configure(aw);
		if (!ret)
			ret = aw88258_power_on(aw);
		aw->powered = !ret;
		break;
	case SND_SOC_DAPM_PRE_PMD:
		aw88258_power_off(aw);
		aw->powered = false;
		break;
	}
	mutex_unlock(&aw->lock);

	return ret;
}

static int aw88258_mute(struct snd_soc_dai *dai, int mute, int stream)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(dai->component);
	int ret = 0;

	mutex_lock(&aw->lock);
	if (aw->powered)
		ret = regmap_assign_bits(aw->regmap, AW88258_SYSCTRL2_REG,
					 AW88258_SYSCTRL2_HMUTE, mute);
	mutex_unlock(&aw->lock);

	return ret;
}

/* The format and TDM slot come from the register list */
static int aw88258_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	return 0;
}

static int aw88258_set_tdm_slot(struct snd_soc_dai *dai, unsigned int tx_mask,
				unsigned int rx_mask, int slots, int slot_width)
{
	return 0;
}

static const struct snd_soc_dai_ops aw88258_dai_ops = {
	.set_fmt = aw88258_set_fmt,
	.set_tdm_slot = aw88258_set_tdm_slot,
	.mute_stream = aw88258_mute,
	.mute_unmute_on_trigger = false,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver aw88258_dai = {
	.name = "aw88258-aif",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 8,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &aw88258_dai_ops,
};

static int aw88258_volume_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw88258 *aw = snd_soc_component_get_drvdata(component);

	mutex_lock(&aw->lock);
	ucontrol->value.integer.value[0] =
		AW88258_VOL_MAX - max(aw->attenuation, 0);
	mutex_unlock(&aw->lock);

	return 0;
}

static int aw88258_volume_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw88258 *aw = snd_soc_component_get_drvdata(component);
	long val = ucontrol->value.integer.value[0];
	int att, ret = 0;

	if (val < 0 || val > AW88258_VOL_MAX)
		return -EINVAL;

	att = AW88258_VOL_MAX - val;

	mutex_lock(&aw->lock);
	if (att != aw->attenuation) {
		aw->attenuation = att;
		if (aw->configured)
			ret = regmap_update_bits(aw->regmap,
						 AW88258_HAGCCFG4_REG,
						 AW88258_HAGCCFG4_VOL,
						 aw88258_att_to_reg(att));
		if (!ret)
			ret = 1;
	}
	mutex_unlock(&aw->lock);

	return ret;
}

/*
 * What the amplifier plays: which TDM slots it receives and which channel
 * of them. The ACF gives each amplifier its own slots and channel, set up
 * for a four channel stream; a stereo stream fills only the first two
 * slots. Lets userspace choose, for example to follow the rotation of the
 * device.
 */
static int *aw88258_field(struct aw88258 *aw, unsigned int reg)
{
	return reg == AW88258_I2SCTRL1_REG ? &aw->chsel : &aw->rx_slots;
}

static int aw88258_field_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw88258 *aw = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	mutex_lock(&aw->lock);
	ucontrol->value.integer.value[0] = max(*aw88258_field(aw, mc->reg), 0);
	mutex_unlock(&aw->lock);

	return 0;
}

static int aw88258_field_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw88258 *aw = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	unsigned int mask = mc->reg == AW88258_I2SCTRL1_REG ?
			    AW88258_I2SCTRL1_CHSEL : AW88258_I2SCTRL2_RXSLOTS;
	long val = ucontrol->value.integer.value[0];
	int *field = aw88258_field(aw, mc->reg);
	int ret = 0;

	if (val < 0 || val > mc->max)
		return -EINVAL;

	mutex_lock(&aw->lock);
	if (val != *field) {
		*field = val;
		if (aw->configured)
			ret = regmap_update_bits(aw->regmap, mc->reg, mask,
						 field_prep(mask, val));
		if (!ret)
			ret = 1;
	}
	mutex_unlock(&aw->lock);

	return ret;
}

static const DECLARE_TLV_DB_SCALE(aw88258_volume_tlv, -9550, 50, 0);

static const struct snd_kcontrol_new aw88258_controls[] = {
	SOC_SINGLE_EXT_TLV("Playback Volume", SND_SOC_NOPM, 0, AW88258_VOL_MAX,
			   0, aw88258_volume_get, aw88258_volume_put,
			   aw88258_volume_tlv),
	SOC_SINGLE_EXT("Channel", AW88258_I2SCTRL1_REG, 0, 3, 0,
		       aw88258_field_get, aw88258_field_put),
	SOC_SINGLE_EXT("RX Slots", AW88258_I2SCTRL2_REG, 0, 15, 0,
		       aw88258_field_get, aw88258_field_put),
};

static const struct snd_soc_dapm_widget aw88258_widgets[] = {
	SND_SOC_DAPM_AIF_IN("AIF IN", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("PA", SND_SOC_NOPM, 0, 0, NULL, 0,
			       aw88258_pa_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route aw88258_routes[] = {
	{ "PA", NULL, "AIF IN" },
	{ "SPK", NULL, "PA" },
};

static const struct snd_soc_component_driver aw88258_component = {
	.controls = aw88258_controls,
	.num_controls = ARRAY_SIZE(aw88258_controls),
	.dapm_widgets = aw88258_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aw88258_widgets),
	.dapm_routes = aw88258_routes,
	.num_dapm_routes = ARRAY_SIZE(aw88258_routes),
	.endianness = 1,
};

static int aw88258_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *reset;
	struct aw88258 *aw;
	unsigned int id;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	aw->dev = dev;
	mutex_init(&aw->lock);
	aw->attenuation = -1;
	aw->chsel = -1;
	aw->rx_slots = -1;
	i2c_set_clientdata(client, aw);

	aw->regmap = devm_regmap_init_i2c(client, &aw88258_regmap_config);
	if (IS_ERR(aw->regmap))
		return PTR_ERR(aw->regmap);

	/* The reset line can be shared by several amplifiers: just release it */
	reset = devm_gpiod_get_optional(dev, "reset",
					GPIOD_OUT_LOW |
					GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "cannot get reset\n");
	if (reset)
		usleep_range(2000, 3000);

	ret = regmap_read(aw->regmap, AW88258_ID_REG, &id);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the chip ID\n");
	if (id != AW88258_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "unknown chip ID %#06x\n",
				     id);

	ret = device_property_read_u32(dev, "awinic,audio-channel",
				       &aw->dev_index);
	if (ret)
		return dev_err_probe(dev, ret, "missing awinic,audio-channel\n");

	aw->fw_name = AW88258_FW_NAME;
	device_property_read_string(dev, "firmware-name", &aw->fw_name);

	/* Powered down and muted until a stream starts */
	aw88258_power_off(aw);

	return devm_snd_soc_register_component(dev, &aw88258_component,
					       &aw88258_dai, 1);
}

static const struct i2c_device_id aw88258_i2c_id[] = {
	{ "aw88258" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw88258_i2c_id);

static const struct of_device_id aw88258_of_match[] = {
	{ .compatible = "awinic,aw88258" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw88258_of_match);

static struct i2c_driver aw88258_driver = {
	.driver = {
		.name = "aw88258",
		.of_match_table = aw88258_of_match,
	},
	.probe = aw88258_probe,
	.id_table = aw88258_i2c_id,
};
module_i2c_driver(aw88258_driver);

MODULE_DESCRIPTION("Awinic AW88258 smart power amplifier driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(AW88258_FW_NAME);
