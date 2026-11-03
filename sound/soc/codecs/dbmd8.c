// SPDX-License-Identifier: GPL-2.0-only
/*
 * DSP Group DBMD8 voice processor
 *
 * The DBMD8 receives the microphones from an ADC on its TDM port, runs the
 * echo cancellation and noise reduction in its own firmware and streams the
 * result, 16 kHz stereo in 32-bit slots, as the I2S bit clock and frame sync
 * provider. It is controlled over SPI: the boot loader takes binary commands
 * and the firmware, the firmware then takes ASCII register commands
 * ("RRRwVVVV" writes, "RRRr" reads, "RRRWVVVVVVVV" 32-bit writes).
 *
 * The firmware is loaded on the first capture, then the chip sleeps between
 * captures. The configuration and the use case are the ones of the Lenovo
 * Tab P11 (TB-J606L), with two microphones and acoustic echo cancellation.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define DBMD8_CHIP_ID		0xdb80
#define DBMD8_POWER_ON_MS	1000	/* from the LDO to the reset */
#define DBMD8_CHUNK		32768
#define DBMD8_STREAM_SETTLE_MS	500

#define DBMD8_SPEED_BOOT	5000000
#define DBMD8_SPEED_ASRP	3000000
#define DBMD8_SPEED_CMD		1000000

/* Delay entries of the configuration: 0x8aab00XX waits XX ms */
#define DBMD8_DELAY(ms)		(0x8aab0000 | (ms))
#define DBMD8_IS_DELAY(c)	(((c) >> 16) == 0x8aab)

struct dbmd8 {
	struct device *dev;
	struct spi_device *spi;
	struct regulator *vdd;
	struct gpio_desc *reset;
	struct gpio_desc *wakeup;
	const char *fw_name;
	const char *asrp_name;
	u8 *buf;			/* DMA safe bounce buffer */
	ktime_t powered;
	bool booted;
	bool streaming;
	struct mutex lock;
};

/* Register writes after the firmware starts */
static const u32 dbmd8_va_config[] = {
	0x80290020, 0x801b0020, 0x80091800, 0x80221001, 0x80330076,
	0x80230000, 0x801a0013, 0x80159494, 0x80104002, DBMD8_DELAY(0x40),
	0x800c2710, 0x80240a48, 0x80250267, DBMD8_DELAY(0x64), 0x80250000,
	0x80240000,
};

/* uc_melon_ga_2mic_aec_16k: TDM from the ADC, I2S to the SoC, AEC/NR */
static const char * const dbmd8_usecase[] = {
	"031w0000", "036w9012", "005W80800000", "007W0080405d", "005W80800004",
	"007W00002064", "005W80800006", "007W103f003f", "005W8080000a",
	"007W00000005", "304w2000", "304w4000", "038w003a", "00fw4405",
	"107w0001", "109w0400", "109w0501", "10aw0000", "10bw059f", "034w0003",
	"031w0000", "037w9010", "005W80804000", "007W00804052", "005W80804004",
	"007W00641064", "005W80804006", "007W101f003f", "005W8080400a",
	"007W00000055", "01fw0000", "011w0e10", "011w1eee", "011w22ee",
	"011w3ee3", "011w4eee", "011w5e10", "011w6eee", "011w7eee", "013wffff",
	"024w0a48", "025w0267", "016w8d8b",
	/*
	 * Detection mode, then buffering (streaming). The stock driver starts
	 * the ADC in between and switches about 200 ms later; without the
	 * pause the stream sometimes did not start
	 */
	"00dw0000", "005r", "031w0304", "", "00dw0000", "005r", "", "", "", "",
	"305w0000",
	"038r", "038w0000", "038r", "00dw0000", "005r", "031w0304", "00dw0000",
	"005r",
};

static const char * const dbmd8_stop_cmds[] = {
	"038w003a", "00dw0000", "031w0304", "00dw0000",
};

static int dbmd8_write(struct dbmd8 *dbmd8, const void *data, size_t len,
		       u32 speed)
{
	struct spi_transfer t = {
		.tx_buf = dbmd8->buf,
		.speed_hz = speed,
	};
	size_t max = min_t(size_t, DBMD8_CHUNK,
			   spi_max_transfer_size(dbmd8->spi));
	int ret;

	while (len) {
		t.len = min(len, max);
		memcpy(dbmd8->buf, data, t.len);
		ret = spi_sync_transfer(dbmd8->spi, &t, 1);
		if (ret)
			return ret;
		data += t.len;
		len -= t.len;
	}

	return 0;
}

/* Full duplex, clocking out zeros: the controller may not do rx only */
static int dbmd8_read(struct dbmd8 *dbmd8, void *data, size_t len, u32 speed)
{
	struct spi_transfer t = {
		.tx_buf = dbmd8->buf,
		.rx_buf = dbmd8->buf,
		.len = len,
		.speed_hz = speed,
	};
	int ret;

	memset(dbmd8->buf, 0, len);
	ret = spi_sync_transfer(dbmd8->spi, &t, 1);
	if (!ret)
		memcpy(data, dbmd8->buf, len);

	return ret;
}

/* Boot loader command, with an optional answer */
static int dbmd8_boot_cmd(struct dbmd8 *dbmd8, const u8 *cmd, size_t len,
			  u8 *ans, size_t ans_len, u32 speed)
{
	int ret;

	ret = dbmd8_write(dbmd8, cmd, len, speed);
	if (ret || !ans_len)
		return ret;

	usleep_range(5000, 6000);
	return dbmd8_read(dbmd8, ans, ans_len, speed);
}

static bool trace;
module_param(trace, bool, 0644);
MODULE_PARM_DESC(trace, "Log the register commands and the wakeup line");

/* ASCII register command; a read returns the value */
static int __dbmd8_cmd(struct dbmd8 *dbmd8, const char *cmd)
{
	size_t len = strlen(cmd);
	char val_str[5];
	unsigned int tries;
	u8 ans[5];
	u16 val;
	int ret;

	if (!len) {
		msleep(45);
		return 0;
	}

	/* The stock driver leaves about 2 ms between commands */
	ret = dbmd8_write(dbmd8, cmd, len, DBMD8_SPEED_CMD);
	usleep_range(2000, 2200);
	if (ret || cmd[len - 1] != 'r')
		return ret;

	/*
	 * Busy, for instance right after a long configuration, the chip
	 * answers zeros for a while: read the answer again
	 */
	for (tries = 0; tries < 5; tries++) {
		if (tries)
			msleep(10);

		ret = dbmd8_read(dbmd8, ans, sizeof(ans), DBMD8_SPEED_CMD);
		if (ret)
			return ret;

		/* The first byte is a leftover of the command */
		memcpy(val_str, ans + 1, 4);
		val_str[4] = 0;
		if (!kstrtou16(val_str, 16, &val))
			return val;
	}

	dev_err(dbmd8->dev, "bad answer to %s: %*ph\n", cmd, 4, ans + 1);
	return -EINVAL;
}

static int dbmd8_cmd(struct dbmd8 *dbmd8, const char *cmd)
{
	int ret = __dbmd8_cmd(dbmd8, cmd);

	if (trace)
		dev_info(dbmd8->dev, "cmd %s -> %d (%04x)\n", cmd, ret,
			 ret > 0 ? ret : 0);
	return ret;
}

static int dbmd8_write_reg(struct dbmd8 *dbmd8, unsigned int reg,
			   unsigned int val)
{
	char cmd[9];

	snprintf(cmd, sizeof(cmd), "%03xw%04x", reg, val);
	return dbmd8_cmd(dbmd8, cmd);
}

static int dbmd8_read_reg(struct dbmd8 *dbmd8, unsigned int reg)
{
	char cmd[5];

	snprintf(cmd, sizeof(cmd), "%03xr", reg);
	return dbmd8_cmd(dbmd8, cmd);
}

static int dbmd8_cmds(struct dbmd8 *dbmd8, const char * const *cmds,
		      unsigned int n)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = dbmd8_cmd(dbmd8, cmds[i]);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/* Idle use case: TDM lines reset, 73.7 MHz master clock */
static int dbmd8_idle(struct dbmd8 *dbmd8)
{
	static const u16 regs[][2] = {
		{ 0x31, 0 }, { 0x37, 0 }, { 0x36, 0 }, { 0x31, 1 },
		{ 0x37, 0 }, { 0x36, 0 }, { 0x23, 0 },
	};
	static const u16 clear[] = { 0x34, 0x27, 0x26, 0x25, 0x24 };
	unsigned int i;
	int ret;

	ret = dbmd8_write_reg(dbmd8, 0x31, 0x0001);
	if (ret)
		return ret;
	msleep(120);

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = dbmd8_write_reg(dbmd8, regs[i][0], regs[i][1]);
		if (ret)
			return ret;
	}

	for (i = 0; i < ARRAY_SIZE(clear); i++) {
		ret = dbmd8_read_reg(dbmd8, clear[i]);
		if (ret > 0)
			ret = dbmd8_write_reg(dbmd8, clear[i], 0);
		if (ret < 0)
			return ret;
	}

	ret = dbmd8_write_reg(dbmd8, 0x10, 0xa000);
	msleep(45);

	return ret;
}

static void dbmd8_wake(struct dbmd8 *dbmd8)
{
	if (trace)
		dev_info(dbmd8->dev, "wake\n");
	gpiod_set_value_cansleep(dbmd8->wakeup, 1);
	msleep(50);
}

static int dbmd8_sleep(struct dbmd8 *dbmd8)
{
	if (trace)
		dev_info(dbmd8->dev, "sleep\n");
	gpiod_set_value_cansleep(dbmd8->wakeup, 0);
	msleep(25);

	return dbmd8_write_reg(dbmd8, 0x01, 0x0006);
}

static int dbmd8_power_cycle(struct dbmd8 *dbmd8)
{
	int ret;

	gpiod_set_value_cansleep(dbmd8->reset, 1);
	regulator_disable(dbmd8->vdd);
	msleep(200);

	ret = regulator_enable(dbmd8->vdd);
	if (ret)
		return ret;
	dbmd8->powered = ktime_get();

	return 0;
}

static int dbmd8_load(struct dbmd8 *dbmd8, const struct firmware *fw)
{
	static const u8 id_cmd[] = { 0x5a, 0x07, 0x74, 0x00, 0x00, 0x03 };
	static const u8 clear_crc[] = { 0x5a, 0x0f };
	static const u8 checksum[] = { 0x00, 0x00, 0x5a, 0x0e };
	static const u8 run[] = { 0x00, 0x00, 0x5a, 0x0b };
	s64 wait;
	u8 ans[7];
	int ret;

	/* The 32 kHz clock and the chip need time after the power up */
	wait = DBMD8_POWER_ON_MS - ktime_ms_delta(ktime_get(), dbmd8->powered);
	if (wait > 0)
		msleep(wait);

	gpiod_set_value_cansleep(dbmd8->wakeup, 0);
	gpiod_set_value_cansleep(dbmd8->reset, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(dbmd8->reset, 0);
	msleep(90);

	ret = dbmd8_boot_cmd(dbmd8, id_cmd, sizeof(id_cmd), ans, sizeof(ans),
			     DBMD8_SPEED_BOOT);
	if (ret)
		return ret;
	if (get_unaligned_le16(ans + 3) != DBMD8_CHIP_ID) {
		dev_err(dbmd8->dev, "unexpected chip id: %*ph\n", 7, ans);
		return -ENODEV;
	}

	ret = dbmd8_boot_cmd(dbmd8, clear_crc, sizeof(clear_crc), NULL, 0,
			     DBMD8_SPEED_BOOT);
	if (ret)
		return ret;

	/* The image ends with its checksum */
	ret = dbmd8_write(dbmd8, fw->data, fw->size - 4, DBMD8_SPEED_BOOT);
	if (ret)
		return ret;

	ret = dbmd8_boot_cmd(dbmd8, checksum, sizeof(checksum), ans,
			     sizeof(ans), DBMD8_SPEED_BOOT);
	if (ret)
		return ret;
	if (memcmp(ans + 3, fw->data + fw->size - 4, 4)) {
		dev_err(dbmd8->dev, "firmware checksum %*ph, expected %*ph\n",
			4, ans + 3, 4, fw->data + fw->size - 4);
		return -EIO;
	}

	ret = dbmd8_boot_cmd(dbmd8, run, sizeof(run), NULL, 0,
			     DBMD8_SPEED_BOOT);
	if (ret)
		return ret;
	fsleep(10000);

	ret = dbmd8_read_reg(dbmd8, 0x19);
	if (ret < 0)
		return ret;
	dev_info(dbmd8->dev, "firmware %04x running\n", ret);

	return 0;
}

static int dbmd8_boot(struct dbmd8 *dbmd8)
{
	const struct firmware *fw;
	unsigned int i;
	int ret;

	ret = request_firmware(&fw, dbmd8->fw_name, dbmd8->dev);
	if (ret)
		return ret;
	if (fw->size <= 4) {
		ret = -EINVAL;
		goto out;
	}

	ret = dbmd8_load(dbmd8, fw);
	if (ret) {
		/* Start again from a powered off chip, whatever its state */
		dev_warn(dbmd8->dev, "boot failed (%d), power cycling\n", ret);
		ret = dbmd8_power_cycle(dbmd8);
		if (!ret)
			ret = dbmd8_load(dbmd8, fw);
		if (ret)
			goto out;
	}

	for (i = 0; i < ARRAY_SIZE(dbmd8_va_config); i++) {
		u32 c = dbmd8_va_config[i];

		if (DBMD8_IS_DELAY(c))
			msleep(c & 0xffff);
		else
			ret = dbmd8_write_reg(dbmd8, (c >> 16) & 0xfff,
					      c & 0xffff);
		if (ret)
			goto out;
	}

	ret = dbmd8_idle(dbmd8);
	if (!ret)
		ret = dbmd8_sleep(dbmd8);
	if (!ret)
		dbmd8->booted = true;
out:
	release_firmware(fw);
	return ret;
}

/* Echo cancellation and noise reduction parameters, through the boot loader */
static int dbmd8_load_asrp(struct dbmd8 *dbmd8)
{
	static const u8 checksum[] = { 0x00, 0x00, 0x5a, 0x0e };
	static const u8 run[] = { 0x00, 0x00, 0x5a, 0x0b };
	const struct firmware *fw;
	u8 hdr[12] = { 0x00, 0x00 };
	u8 ans[7];
	int ret;

	ret = request_firmware(&fw, dbmd8->asrp_name, dbmd8->dev);
	if (ret)
		return ret;
	if (fw->size <= 12) {
		ret = -EINVAL;
		goto out;
	}

	/* Already at the speed of the boot loader */
	ret = dbmd8_write(dbmd8, "00fw4404", 8, DBMD8_SPEED_ASRP);
	if (ret)
		goto out;
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(dbmd8->wakeup, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(dbmd8->wakeup, 0);

	memcpy(hdr + 2, fw->data, 10);
	ret = dbmd8_write(dbmd8, hdr, sizeof(hdr), DBMD8_SPEED_ASRP);
	if (!ret)
		ret = dbmd8_write(dbmd8, fw->data + 10, fw->size - 12,
				  DBMD8_SPEED_ASRP);
	if (ret)
		goto out;
	fsleep(12000);

	ret = dbmd8_boot_cmd(dbmd8, checksum, sizeof(checksum), ans,
			     sizeof(ans), DBMD8_SPEED_ASRP);
	if (!ret)
		ret = dbmd8_boot_cmd(dbmd8, run, sizeof(run), NULL, 0,
				     DBMD8_SPEED_ASRP);
	fsleep(15000);
out:
	release_firmware(fw);
	return ret;
}

static int dbmd8_start(struct dbmd8 *dbmd8)
{
	int ret;

	guard(mutex)(&dbmd8->lock);

	if (dbmd8->streaming)
		return 0;

	if (!dbmd8->booted) {
		ret = dbmd8_boot(dbmd8);
		if (ret) {
			dev_err(dbmd8->dev, "boot failed: %d\n", ret);
			return ret;
		}
	}

	dbmd8_wake(dbmd8);
	dbmd8_read_reg(dbmd8, 0x19);
	ret = dbmd8_read_reg(dbmd8, 0x01);
	if (ret < 0)
		goto err;
	dev_dbg(dbmd8->dev, "awake, mode %04x\n", ret);

	ret = dbmd8_write_reg(dbmd8, 0x0c, 0x7530);
	if (ret)
		goto err;
	dbmd8_read_reg(dbmd8, 0x23);
	/* 98 MHz master clock */
	ret = dbmd8_write_reg(dbmd8, 0x10, 0xf000);
	if (ret)
		goto err;
	msleep(45);
	ret = dbmd8_write_reg(dbmd8, 0x1e, 0x1010);
	if (ret)
		goto err;
	msleep(45);
	dbmd8_read_reg(dbmd8, 0x19);
	dbmd8_read_reg(dbmd8, 0x34);

	ret = dbmd8_load_asrp(dbmd8);
	if (ret)
		goto err;
	ret = dbmd8_read_reg(dbmd8, 0x19);
	if (ret < 0)
		goto err;
	dbmd8_read_reg(dbmd8, 0x101);
	dbmd8_read_reg(dbmd8, 0x120);

	ret = dbmd8_cmds(dbmd8, dbmd8_usecase, ARRAY_SIZE(dbmd8_usecase));
	if (ret)
		goto err;

	/* The I2S clocks are stable only some time after the switch */
	msleep(DBMD8_STREAM_SETTLE_MS);

	dbmd8->streaming = true;
	return 0;
err:
	dev_err(dbmd8->dev, "use case failed: %d\n", ret);
	/* Boot again next time */
	dbmd8->booted = false;
	return ret;
}

static void dbmd8_stop(struct dbmd8 *dbmd8)
{
	int ret;

	guard(mutex)(&dbmd8->lock);

	if (!dbmd8->streaming)
		return;
	dbmd8->streaming = false;

	ret = dbmd8_cmds(dbmd8, dbmd8_stop_cmds, ARRAY_SIZE(dbmd8_stop_cmds));
	if (!ret)
		ret = dbmd8_idle(dbmd8);
	if (!ret)
		ret = dbmd8_sleep(dbmd8);
	if (ret) {
		dev_err(dbmd8->dev, "stop failed: %d\n", ret);
		dbmd8->booted = false;
	}
}

static const struct snd_soc_dapm_widget dbmd8_widgets[] = {
	/* The microphone path, from the ADC on the TDM port */
	SND_SOC_DAPM_PGA("DSP", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_AIF_OUT("AIF", "Capture", 0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route dbmd8_routes[] = {
	{ "AIF", NULL, "DSP" },
};

static const struct snd_soc_component_driver dbmd8_component = {
	.dapm_widgets = dbmd8_widgets,
	.num_dapm_widgets = ARRAY_SIZE(dbmd8_widgets),
	.dapm_routes = dbmd8_routes,
	.num_dapm_routes = ARRAY_SIZE(dbmd8_routes),
};

static int dbmd8_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	/* The firmware is the bit clock and frame sync provider, in I2S */
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP ||
	    (fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;

	return 0;
}

/*
 * The SoC side of the link is a clock consumer, whose interface may already
 * expect the clocks when it is prepared: start the stream before that.
 */
static int dbmd8_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params,
			   struct snd_soc_dai *dai)
{
	return dbmd8_start(snd_soc_dai_get_drvdata(dai));
}

static int dbmd8_hw_free(struct snd_pcm_substream *substream,
			 struct snd_soc_dai *dai)
{
	dbmd8_stop(snd_soc_dai_get_drvdata(dai));

	return 0;
}

static const struct snd_soc_dai_ops dbmd8_dai_ops = {
	.set_fmt = dbmd8_set_fmt,
	.hw_params = dbmd8_hw_params,
	.hw_free = dbmd8_hw_free,
};

static struct snd_soc_dai_driver dbmd8_dai = {
	.name = "dbmd8",
	.capture = {
		.stream_name = "Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_16000,
		.formats = SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &dbmd8_dai_ops,
};

static void dbmd8_disable(void *data)
{
	struct dbmd8 *dbmd8 = data;

	gpiod_set_value_cansleep(dbmd8->reset, 1);
	regulator_disable(dbmd8->vdd);
}

static int dbmd8_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct dbmd8 *dbmd8;
	int ret;

	dbmd8 = devm_kzalloc(dev, sizeof(*dbmd8), GFP_KERNEL);
	if (!dbmd8)
		return -ENOMEM;

	dbmd8->dev = dev;
	dbmd8->spi = spi;
	spi_set_drvdata(spi, dbmd8);

	ret = devm_mutex_init(dev, &dbmd8->lock);
	if (ret)
		return ret;

	dbmd8->buf = devm_kmalloc(dev, DBMD8_CHUNK, GFP_KERNEL);
	if (!dbmd8->buf)
		return -ENOMEM;

	dbmd8->fw_name = "dbmd8_va_fw.bin";
	dbmd8->asrp_name = "dbmd8_asrp.bin";
	of_property_read_string_index(dev->of_node, "firmware-name", 0,
				      &dbmd8->fw_name);
	of_property_read_string_index(dev->of_node, "firmware-name", 1,
				      &dbmd8->asrp_name);

	dbmd8->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(dbmd8->vdd))
		return dev_err_probe(dev, PTR_ERR(dbmd8->vdd),
				     "failed to get the supply\n");

	/* In reset and asleep until the first capture */
	dbmd8->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(dbmd8->reset))
		return dev_err_probe(dev, PTR_ERR(dbmd8->reset),
				     "failed to get the reset gpio\n");

	dbmd8->wakeup = devm_gpiod_get(dev, "wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(dbmd8->wakeup))
		return dev_err_probe(dev, PTR_ERR(dbmd8->wakeup),
				     "failed to get the wakeup gpio\n");

	/* Powered from now on, so that the first boot does not wait */
	ret = regulator_enable(dbmd8->vdd);
	if (ret)
		return ret;
	dbmd8->powered = ktime_get();

	ret = devm_add_action_or_reset(dev, dbmd8_disable, dbmd8);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &dbmd8_component,
					       &dbmd8_dai, 1);
}

static const struct of_device_id dbmd8_of_match[] = {
	{ .compatible = "dspg,dbmd8" },
	{ }
};
MODULE_DEVICE_TABLE(of, dbmd8_of_match);

static const struct spi_device_id dbmd8_spi_id[] = {
	{ "dbmd8" },
	{ }
};
MODULE_DEVICE_TABLE(spi, dbmd8_spi_id);

static struct spi_driver dbmd8_driver = {
	.driver = {
		.name = "dbmd8",
		.of_match_table = dbmd8_of_match,
	},
	.probe = dbmd8_probe,
	.id_table = dbmd8_spi_id,
};
module_spi_driver(dbmd8_driver);

MODULE_DESCRIPTION("DSP Group DBMD8 voice processor driver");
MODULE_AUTHOR("Daniele Baracchi <daniele.baracchi@gmail.com>");
MODULE_LICENSE("GPL");
