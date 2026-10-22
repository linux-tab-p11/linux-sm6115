// SPDX-License-Identifier: GPL-2.0-only
/*
 * Backlight driver for the SG Micro SGM37604A 4-string white LED driver
 *
 * The brightness is set over I2C as a 12-bit code; the PWM input is not
 * used. Driving HWEN low shuts the device down and resets its registers.
 */

#include <linux/backlight.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/regmap.h>

#define SGM37604A_RESET			0x01
#define SGM37604A_ENABLE		0x10
#define SGM37604A_BRT_CTRL		0x11
#define SGM37604A_BRT_MSB		0x19
#define SGM37604A_BRT_LSB		0x1a
#define SGM37604A_MAX_CURRENT		0x1b
#define SGM37604A_FLAGS			0x1f

#define SGM37604A_ENABLE_DEVICE		BIT(0)
#define SGM37604A_ENABLE_LEDS		GENMASK(4, 1)
#define SGM37604A_BRT_MODE		GENMASK(6, 5)
#define SGM37604A_BRT_MODE_I2C		0
#define SGM37604A_BRT_RAMP		BIT(4)

#define SGM37604A_MAX_BRIGHTNESS	4095

struct sgm37604a {
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;
	bool powered;
};

static const struct regmap_config sgm37604a_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM37604A_FLAGS,
};

static int sgm37604a_power_on(struct sgm37604a *sgm)
{
	int ret;

	if (sgm->enable_gpio) {
		gpiod_set_value_cansleep(sgm->enable_gpio, 1);
		/* The registers are reset while HWEN is low */
		usleep_range(1000, 2000);
	}

	ret = regmap_write(sgm->regmap, SGM37604A_ENABLE,
			   SGM37604A_ENABLE_LEDS | SGM37604A_ENABLE_DEVICE);
	if (ret)
		return ret;

	return regmap_update_bits(sgm->regmap, SGM37604A_BRT_CTRL,
				  SGM37604A_BRT_MODE | SGM37604A_BRT_RAMP,
				  FIELD_PREP(SGM37604A_BRT_MODE,
					     SGM37604A_BRT_MODE_I2C));
}

static int sgm37604a_update_status(struct backlight_device *bl)
{
	struct sgm37604a *sgm = bl_get_data(bl);
	unsigned int brightness = backlight_get_brightness(bl);
	int ret;

	/*
	 * With HWEN low the device is off and does not answer: there is
	 * nothing to do to keep it dark
	 */
	if (!brightness && !sgm->powered && sgm->enable_gpio)
		return 0;

	if (brightness && !sgm->powered) {
		ret = sgm37604a_power_on(sgm);
		if (ret) {
			dev_err(&bl->dev, "failed to power on: %d\n", ret);
			return ret;
		}
		sgm->powered = true;
	}

	/* The LED current only changes when the MSBs are written */
	ret = regmap_write(sgm->regmap, SGM37604A_BRT_LSB, brightness & 0xf);
	if (ret) {
		dev_err(&bl->dev, "failed to set brightness %u: %d\n",
			brightness, ret);
		return ret;
	}

	ret = regmap_write(sgm->regmap, SGM37604A_BRT_MSB, brightness >> 4);
	if (ret) {
		dev_err(&bl->dev, "failed to set brightness %u: %d\n",
			brightness, ret);
		return ret;
	}

	if (!brightness && sgm->powered && sgm->enable_gpio) {
		gpiod_set_value_cansleep(sgm->enable_gpio, 0);
		sgm->powered = false;
	}

	return 0;
}

static int sgm37604a_get_brightness(struct backlight_device *bl)
{
	struct sgm37604a *sgm = bl_get_data(bl);
	unsigned int lsb, msb;
	int ret;

	if (!sgm->powered)
		return 0;

	ret = regmap_read(sgm->regmap, SGM37604A_BRT_LSB, &lsb);
	if (ret)
		return ret;

	ret = regmap_read(sgm->regmap, SGM37604A_BRT_MSB, &msb);
	if (ret)
		return ret;

	return msb << 4 | (lsb & 0xf);
}

static const struct backlight_ops sgm37604a_backlight_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = sgm37604a_update_status,
	.get_brightness = sgm37604a_get_brightness,
};

static int sgm37604a_probe(struct i2c_client *client)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_LINEAR,
		.max_brightness = SGM37604A_MAX_BRIGHTNESS,
	};
	struct device *dev = &client->dev;
	struct backlight_device *bl;
	struct sgm37604a *sgm;
	u32 brightness;
	int ret;

	sgm = devm_kzalloc(dev, sizeof(*sgm), GFP_KERNEL);
	if (!sgm)
		return -ENOMEM;

	sgm->regmap = devm_regmap_init_i2c(client, &sgm37604a_regmap_config);
	if (IS_ERR(sgm->regmap))
		return dev_err_probe(dev, PTR_ERR(sgm->regmap),
				     "failed to init regmap\n");

	/* Keep the backlight on if the bootloader left it on */
	sgm->enable_gpio = devm_gpiod_get_optional(dev, "enable",
						   GPIOD_ASIS);
	if (IS_ERR(sgm->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(sgm->enable_gpio),
				     "failed to get enable GPIO\n");

	if (!device_property_read_u32(dev, "max-brightness", &brightness))
		props.max_brightness = min_t(u32, brightness, SGM37604A_MAX_BRIGHTNESS);

	props.brightness = props.max_brightness;
	if (!device_property_read_u32(dev, "default-brightness", &brightness))
		props.brightness = min_t(u32, brightness, props.max_brightness);

	bl = devm_backlight_device_register(dev, client->name, dev, sgm,
					    &sgm37604a_backlight_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl),
				     "failed to register backlight\n");

	ret = backlight_update_status(bl);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set brightness\n");

	return 0;
}

static const struct i2c_device_id sgm37604a_ids[] = {
	{ "sgm37604a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sgm37604a_ids);

static const struct of_device_id sgm37604a_of_match[] = {
	{ .compatible = "sgmicro,sgm37604a" },
	{ }
};
MODULE_DEVICE_TABLE(of, sgm37604a_of_match);

static struct i2c_driver sgm37604a_driver = {
	.driver = {
		.name = "sgm37604a",
		.of_match_table = sgm37604a_of_match,
	},
	.probe = sgm37604a_probe,
	.id_table = sgm37604a_ids,
};
module_i2c_driver(sgm37604a_driver);

MODULE_DESCRIPTION("SG Micro SGM37604A backlight driver");
MODULE_LICENSE("GPL");
