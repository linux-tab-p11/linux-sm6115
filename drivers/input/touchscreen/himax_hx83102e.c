// SPDX-License-Identifier: GPL-2.0
/*
 * Himax HX83102E touchscreen and active pen driver
 *
 * The HX83102E is a TDDI (touch and display driver integration) chip with
 * no flash: its firmware is loaded into SRAM over SPI every time the panel
 * is powered on. The touch part is reset along with the panel, so the
 * driver follows the panel as a DRM panel follower.
 *
 * Based on the Himax vendor driver (himax83102p) shipped by Lenovo for the
 * Tab P11 (TB-J606).
 */

#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#define HX_FW_NAME			"Himax_firmware.bin"

/* SPI framing */
#define HX_SPI_WRITE			0xf2
#define HX_SPI_READ			0xf3
#define HX_SPI_HDR_LEN			2

/* Bus registers */
#define HX_REG_AHB_ADDR			0x00
#define HX_REG_AHB_RDATA		0x08
#define HX_REG_AHB_ACCESS		0x0c
#define HX_REG_INCR4			0x0d
#define HX_REG_CONTI			0x13
#define HX_REG_EVENT_STACK		0x30
#define HX_REG_PSW_LB			0x31
#define HX_REG_PSW_UB			0x32

#define HX_AHB_ACCESS_READ		0x00
#define HX_CONTI_EN			0x31
#define HX_INCR4_EN			0x10
#define HX_INCR4_AUTO_ADD_4		0x01
#define HX_PSW_LB_SAFE			0x27
#define HX_PSW_UB_SAFE			0x95

/* AHB addresses */
#define HX_ADDR_SYSTEM_RESET		0x90000018
#define HX_ADDR_RELOAD_TO_ACTIVE	0x90000048
#define HX_ADDR_CTRL_FW_ISR		0x9000005c
#define HX_ADDR_CS_CENTRAL_STATE	0x900000a8
#define HX_ADDR_IC_ID			0x900000d0
#define HX_ADDR_TCON_RST		0x80020020
#define HX_ADDR_RELOAD_STATUS		0x80050000
#define HX_ADDR_RELOAD_CRC32		0x80050018
#define HX_ADDR_RELOAD_FROM		0x80050020
#define HX_ADDR_RELOAD_CMD_BEAT		0x80050028
#define HX_ADDR_FW_VER			0x10007004
#define HX_ADDR_2ND_RELOAD		0x100072c0
#define HX_ADDR_SET_FRAME		0x10007294
#define HX_ADDR_RAW_OUT_SEL		0x100072ec
#define HX_ADDR_FLASH_RELOAD		0x10007f00
#define HX_ADDR_SORTING_MODE		0x10007f04
#define HX_ADDR_USB_DETECT		0x10007f38
#define HX_ADDR_OVL_HANDSHAKE		0x10007ffc

#define HX_DATA_SYSTEM_RESET		0x00000055
#define HX_DATA_FW_STOP			0x000000a5
#define HX_DATA_RELOAD_TO_ACTIVE	0x000000ec
#define HX_DATA_ACTIVE			0x000001ec
#define HX_DATA_SAFE_MODE		0x0c
#define HX_DATA_USB_IN			0xa55aa55a
#define HX_DATA_2ND_RELOAD_DONE		0x000072c0
#define HX_DATA_OVL_CLEAR		0xa55a5aa5
#define HX_DATA_OVL_REQUEST		0x11111111
#define HX_DATA_OVL_REPLY		0x22222222
#define HX_DATA_OVL_FAULT		0x222222ff
#define HX_IC_ID_HX83102E		0x83102e

/* Firmware image: partition table, 16 bytes per entry */
#define HX_FW_PART_TABLE		0x10400
#define HX_FW_PART_SIZE			16
#define HX_DSRAM_SIZE			0x8000
#define HX_MAX_WRITE_LEN		0x10000
#define HX_MAX_READ_LEN			256

/* Touch report */
#define HX_MAX_POINTS			10
#define HX_POINT_CNT_IDX		52
#define HX_TOUCH_INFO_LEN		56
#define HX_PEN_INFO_LEN			12
#define HX_EVENT_LEN			(HX_TOUCH_INFO_LEN + HX_PEN_INFO_LEN)
#define HX_EVENT_STACK_LEN		128
#define HX_MAX_PRESSURE			200
#define HX_PEN_MAX_PRESSURE		4095
#define HX_PEN_MAX_TILT			60
/*
 * The controller reports the pen in display pixels (about 0.12 mm), so slow
 * strokes show one-pixel steps. The pen axes are reported in 1/16 pixel and
 * filtered, which rebuilds the position between the steps.
 */
#define HX_PEN_SUBPIXEL			16
/* Frames held while a tip contact is being confirmed (20 ms at 200 Hz, x4) */
#define HX_PEN_HELD			16

/* Exception events: the touch info is filled with one of these values */
#define HX_EXCP_EB			0xeb
#define HX_EXCP_EC			0xec
#define HX_EXCP_EE			0xee
#define HX_EXCP_ED			0xed

#define HX_RETRY			5
/* Least time between two recoveries of the whole controller */
#define HX_RECOVER_INTERVAL		(3 * HZ)
#define HX_START_TRIES			3
#define HX_START_RECOVERIES		3

struct himax_ts {
	struct spi_device *spi;
	struct gpio_desc *reset_gpio;
	struct input_dev *input;
	struct input_dev *pen;
	struct touchscreen_properties prop;
	struct touchscreen_properties pen_prop;	/* in 1/HX_PEN_SUBPIXEL pixel */
	const char *fw_name;
	struct drm_panel_follower panel_follower;
	struct notifier_block psy_nb;
	const struct firmware *fw;

	struct workqueue_struct *wq;
	struct work_struct pm_work;
	struct work_struct recovery_work;
	struct delayed_work panel_recover_work;
	unsigned long recover_time;
	unsigned int start_recoveries;
	bool recovering;
	struct work_struct usb_work;
	struct delayed_work pen_leave_work;

	struct mutex lock;		/* serializes chip access */
	u8 *tx_buf;
	u8 *rx_buf;

	u32 max_x;
	u32 max_y;
	u32 res_x;		/* units per mm, 0 if unknown */
	u32 res_y;
	bool panel_on;
	bool active;
	bool usb_present;
	bool pen_btn[2];
	unsigned long pen_btn_up_since[2];
	unsigned long pen_btn_down_since[2];
	unsigned long pen_last_seen;
	bool pen_touching;
	struct himax_pen_filter {
		s64 pos;	/* 1/HX_PEN_SUBPIXEL pixel, Q8 */
		s64 speed;	/* same units per second */
	} pen_filter[2];
	struct himax_pen_edge {
		u32 pixel;	/* last reported pixel */
		s32 edge;	/* last pixel edge crossed, 1/HX_PEN_SUBPIXEL px */
		s32 speed;	/* 1/HX_PEN_SUBPIXEL px per frame, Q8 */
		u32 frame;	/* frame of the last crossing */
	} pen_edge[2];
	u32 pen_frame;
	bool pen_filter_init;
	ktime_t pen_filter_time;
	u32 pen_raw_x;		/* last unfiltered position, in pixels */
	u32 pen_raw_y;
	/* Tip-down frames held until the contact is confirmed */
	u8 pen_held[HX_PEN_HELD][HX_PEN_INFO_LEN];
	unsigned int pen_held_count;
	ktime_t pen_held_since;
};

/*
 * While the pen hovers, its data cannot always be decoded: the button bits
 * are missing for ~100 ms at rest and up to ~2 s while the pen moves
 * (firmware of the TB-J606L), and the whole pen can be missing for a frame. A held button then turns into a burst of
 * press/release events, which apps see as the eraser toggling. While one
 * button is held, the other one also shows up pressed for 13-63 ms at times.
 *
 * Report a press immediately, since a pressed bit is reliable, but a release
 * only once the button has stayed up for pen_btn_release_ms while hovering,
 * or pen_btn_release_touch_ms with the tip down; report a press while the
 * other button is held only once it has lasted pen_btn_both_ms. While the
 * pen moves the gaps are much longer than at rest: up to ~2 s, most of them
 * around the tip touching or leaving the screen (see below). The tip down data is more reliable, but the
 * first frames after the tip touches the screen can miss the buttons too:
 * keep debouncing there, or apps that pick the tool when the tip goes down
 * see the button released. Report the pen leaving only once it has been
 * missing for pen_leave_ms.
 */
static unsigned int pen_btn_release_ms = 1200;
module_param(pen_btn_release_ms, uint, 0644);
MODULE_PARM_DESC(pen_btn_release_ms,
		 "Pen button release debounce while hovering, in ms (0 to disable)");

static unsigned int pen_btn_release_touch_ms = 800;
module_param(pen_btn_release_touch_ms, uint, 0644);
MODULE_PARM_DESC(pen_btn_release_touch_ms,
		 "Pen button release debounce with the tip down, in ms (0 to disable)");

static bool pen_btn_restart_touch = true;
module_param(pen_btn_restart_touch, bool, 0644);
MODULE_PARM_DESC(pen_btn_restart_touch,
		 "Restart a pending pen button release when the tip touches the screen");

static unsigned int pen_btn_both_ms = 80;
module_param(pen_btn_both_ms, uint, 0644);
MODULE_PARM_DESC(pen_btn_both_ms,
		 "Time a button must stay pressed while the other one is held before it is reported, in ms (0 to disable)");

static bool pen_dump;
module_param(pen_dump, bool, 0644);
MODULE_PARM_DESC(pen_dump,
		 "Log the raw pen data of every coordinates frame (debugging)");

static unsigned int pen_leave_ms = 50;
module_param(pen_leave_ms, uint, 0644);
MODULE_PARM_DESC(pen_leave_ms,
		 "Time the pen must be missing before it is reported out of range, in ms");

/*
 * While hovering, the controller sometimes reports the tip down for up to
 * about 40 ms, with the pressure ramping up to about 290 and often the
 * position converging from far away: spurious strokes.
 * Hold a contact until the pressure reaches pen_touch_pressure or it lasts
 * pen_touch_ms, then report it from its first frame; drop it if the tip goes
 * up before.
 */
static unsigned int pen_touch_pressure = 350;
module_param(pen_touch_pressure, uint, 0644);
MODULE_PARM_DESC(pen_touch_pressure,
		 "Pressure confirming a tip contact at once (0 to report all contacts)");

static unsigned int pen_touch_ms = 50;
module_param(pen_touch_ms, uint, 0644);
MODULE_PARM_DESC(pen_touch_ms,
		 "Duration confirming a lighter tip contact, in ms");

/*
 * One Euro filter (Casiez et al., CHI 2012) on the pen position: a low-pass
 * filter whose cutoff rises with the speed, smoothing slow strokes without
 * lagging behind fast ones. The controller frames arrive in bursts, so the
 * filter assumes a fixed sample period unless pen_filter_dt_us is 0.
 */
static unsigned int pen_filter_mincutoff_mhz = 500;
module_param(pen_filter_mincutoff_mhz, uint, 0644);
MODULE_PARM_DESC(pen_filter_mincutoff_mhz,
		 "Pen filter cutoff at rest, in mHz (0 to disable the filter)");

static unsigned int pen_filter_beta = 100;
module_param(pen_filter_beta, uint, 0644);
MODULE_PARM_DESC(pen_filter_beta,
		 "Pen filter cutoff increase with the speed, in mHz per mm/s");

/*
 * Hovering, the controller updates one axis per frame by jumps of 5-6 mm,
 * which the filter takes for speed: use a lower beta, lag matters less there
 */
static unsigned int pen_filter_hover_beta = 20;
module_param(pen_filter_hover_beta, uint, 0644);
MODULE_PARM_DESC(pen_filter_hover_beta,
		 "Pen filter cutoff increase with the speed while hovering, in mHz per mm/s");

/*
 * With the tip down, rebuild the position from the pixel edges crossed: at a
 * crossing the tip is exactly on the edge, and in between it moves at the
 * speed of the last crossings, within the reported pixel. Unlike the filter,
 * this does not lag behind, which would cut the curves of handwriting.
 */
static bool pen_edges = true;
module_param(pen_edges, bool, 0644);
MODULE_PARM_DESC(pen_edges,
		 "Rebuild the pen position from pixel edges with the tip down (else filter it)");

static unsigned int pen_filter_dt_us = 5000;
module_param(pen_filter_dt_us, uint, 0644);
MODULE_PARM_DESC(pen_filter_dt_us,
		 "Pen sample period assumed by the filter, in us (0 to measure it)");

/* Bus access */

static int himax_bus_write(struct himax_ts *ts, u8 reg, const void *data,
			   size_t len)
{
	ts->tx_buf[0] = HX_SPI_WRITE;
	ts->tx_buf[1] = reg;
	if (len)
		memcpy(ts->tx_buf + HX_SPI_HDR_LEN, data, len);

	return spi_write(ts->spi, ts->tx_buf, len + HX_SPI_HDR_LEN);
}

static int himax_bus_write_u8(struct himax_ts *ts, u8 reg, u8 val)
{
	return himax_bus_write(ts, reg, &val, 1);
}

static int himax_bus_read(struct himax_ts *ts, u8 reg, void *data, size_t len)
{
	struct spi_transfer xfer[2] = {
		{ .tx_buf = ts->tx_buf, .len = 3 },
		{ .rx_buf = ts->rx_buf, .len = len },
	};
	int ret;

	if (len > HX_MAX_READ_LEN)
		return -EINVAL;

	ts->tx_buf[0] = HX_SPI_READ;
	ts->tx_buf[1] = reg;
	ts->tx_buf[2] = 0;

	ret = spi_sync_transfer(ts->spi, xfer, ARRAY_SIZE(xfer));
	if (ret)
		return ret;

	memcpy(data, ts->rx_buf, len);
	return 0;
}

static int himax_burst_enable(struct himax_ts *ts, bool auto_add_4)
{
	int ret;

	ret = himax_bus_write_u8(ts, HX_REG_CONTI, HX_CONTI_EN);
	if (ret)
		return ret;

	return himax_bus_write_u8(ts, HX_REG_INCR4,
				  HX_INCR4_EN |
				  (auto_add_4 ? HX_INCR4_AUTO_ADD_4 : 0));
}

static int himax_read_reg(struct himax_ts *ts, u32 addr, void *data,
			  size_t len)
{
	__le32 addr_le = cpu_to_le32(addr);
	int ret;

	ret = himax_burst_enable(ts, len > 4);
	if (ret)
		return ret;

	ret = himax_bus_write(ts, HX_REG_AHB_ADDR, &addr_le, sizeof(addr_le));
	if (ret)
		return ret;

	ret = himax_bus_write_u8(ts, HX_REG_AHB_ACCESS, HX_AHB_ACCESS_READ);
	if (ret)
		return ret;

	ret = himax_bus_read(ts, HX_REG_AHB_RDATA, data, len);
	if (ret)
		return ret;

	return len > 4 ? himax_burst_enable(ts, false) : 0;
}

static int himax_read_u32(struct himax_ts *ts, u32 addr, u32 *val)
{
	__le32 data;
	int ret;

	ret = himax_read_reg(ts, addr, &data, sizeof(data));
	if (!ret)
		*val = le32_to_cpu(data);

	return ret;
}

static int himax_write_reg(struct himax_ts *ts, u32 addr, const u8 *data,
			   size_t len)
{
	size_t chunk;
	int ret;

	ret = himax_burst_enable(ts, len > 4);
	if (ret)
		return ret;

	while (len) {
		chunk = min_t(size_t, len, HX_MAX_WRITE_LEN);

		put_unaligned_le32(addr, ts->tx_buf + HX_SPI_HDR_LEN);
		memcpy(ts->tx_buf + HX_SPI_HDR_LEN + 4, data, chunk);
		ts->tx_buf[0] = HX_SPI_WRITE;
		ts->tx_buf[1] = HX_REG_AHB_ADDR;

		ret = spi_write(ts->spi, ts->tx_buf,
				HX_SPI_HDR_LEN + 4 + chunk);
		if (ret)
			return ret;

		addr += chunk;
		data += chunk;
		len -= chunk;
		if (len)
			udelay(100);
	}

	return 0;
}

static int himax_write_u32(struct himax_ts *ts, u32 addr, u32 val)
{
	u8 data[4];

	put_unaligned_le32(val, data);
	return himax_write_reg(ts, addr, data, sizeof(data));
}

/* Write a value until it reads back */
static int himax_write_u32_verify(struct himax_ts *ts, u32 addr, u32 val)
{
	u32 rd = 0;
	int i, ret;

	for (i = 0; i < HX_RETRY; i++) {
		ret = himax_write_u32(ts, addr, val);
		if (!ret)
			ret = himax_read_u32(ts, addr, &rd);
		if (!ret && rd == val)
			return 0;
		usleep_range(1000, 1100);
	}

	return ret ?: -EIO;
}

/* Chip control */

static void himax_set_reset(struct himax_ts *ts, bool asserted)
{
	gpiod_set_value_cansleep(ts->reset_gpio, asserted);
}

static void himax_pin_reset(struct himax_ts *ts)
{
	himax_set_reset(ts, true);
	usleep_range(5000, 5100);
	himax_set_reset(ts, false);
	usleep_range(5000, 5100);
}

static void himax_interface_on(struct himax_ts *ts)
{
	u8 conti, incr4, dummy[4];
	int i;

	/* A dummy read wakes the bus up */
	himax_bus_read(ts, HX_REG_AHB_RDATA, dummy, sizeof(dummy));

	for (i = 0; i < 10; i++) {
		himax_bus_write_u8(ts, HX_REG_CONTI, HX_CONTI_EN);
		himax_bus_write_u8(ts, HX_REG_INCR4, HX_INCR4_EN);

		if (!himax_bus_read(ts, HX_REG_CONTI, &conti, 1) &&
		    !himax_bus_read(ts, HX_REG_INCR4, &incr4, 1) &&
		    conti == HX_CONTI_EN && incr4 == HX_INCR4_EN)
			return;

		usleep_range(1000, 1100);
	}
}

static int himax_reload_to_active(struct himax_ts *ts)
{
	u32 val = 0;
	int i;

	for (i = 0; i < HX_RETRY; i++) {
		himax_write_u32(ts, HX_ADDR_RELOAD_TO_ACTIVE,
				HX_DATA_RELOAD_TO_ACTIVE);
		usleep_range(1000, 1100);
		if (!himax_read_u32(ts, HX_ADDR_RELOAD_TO_ACTIVE, &val) &&
		    (val & 0xffff) == HX_DATA_ACTIVE)
			return 0;
	}

	dev_warn(&ts->spi->dev, "reload to active failed: %08x\n", val);
	return -EIO;
}

/* Stop the firmware and enter the safe mode, to access the SRAM */
static int himax_sense_off(struct himax_ts *ts)
{
	u32 state;
	int i;

	himax_write_u32(ts, HX_ADDR_CTRL_FW_ISR, HX_DATA_FW_STOP);
	usleep_range(10000, 11000);

	for (i = 0; i <= HX_RETRY; i++) {
		himax_bus_write_u8(ts, HX_REG_PSW_LB, HX_PSW_LB_SAFE);
		himax_bus_write_u8(ts, HX_REG_PSW_UB, HX_PSW_UB_SAFE);

		if (!himax_read_u32(ts, HX_ADDR_CS_CENTRAL_STATE, &state) &&
		    (state & 0xff) == HX_DATA_SAFE_MODE) {
			/* Reset TCON */
			himax_write_u32(ts, HX_ADDR_TCON_RST, 0);
			usleep_range(1000, 1100);
			return 0;
		}

		usleep_range(5000, 5100);
		himax_set_reset(ts, true);
		msleep(20);
		himax_set_reset(ts, false);
		msleep(50);
	}

	return -EIO;
}

/* Start the firmware loaded in SRAM */
static void himax_sense_on(struct himax_ts *ts)
{
	himax_interface_on(ts);
	himax_write_u32(ts, HX_ADDR_CTRL_FW_ISR, 0);
	usleep_range(10000, 11000);
	himax_pin_reset(ts);
	himax_reload_to_active(ts);
}

static int himax_detect(struct himax_ts *ts)
{
	u8 dummy;
	u32 id = 0;
	int ret, i;

	himax_pin_reset(ts);

	ret = himax_bus_read(ts, HX_REG_CONTI, &dummy, 1);
	if (ret) {
		dev_err(&ts->spi->dev, "SPI read failed: %d\n", ret);
		return ret;
	}

	ret = himax_sense_off(ts);
	if (ret) {
		dev_err(&ts->spi->dev, "cannot enter the safe mode\n");
		return ret;
	}

	for (i = 0; i < HX_RETRY; i++) {
		ret = himax_read_u32(ts, HX_ADDR_IC_ID, &id);
		if (!ret && (id >> 8) == HX_IC_ID_HX83102E)
			return 0;
	}

	dev_err(&ts->spi->dev, "unknown IC ID %08x\n", id);
	return -ENODEV;
}

/* Firmware loading */

/* CRC computed by the chip over a SRAM region */
static int himax_hw_crc(struct himax_ts *ts, u32 addr, size_t len, u32 *crc)
{
	u32 status;
	int i, ret;

	ret = himax_write_u32(ts, HX_ADDR_RELOAD_FROM, addr);
	if (ret)
		return ret;

	ret = himax_write_u32(ts, HX_ADDR_RELOAD_CMD_BEAT,
			      0x00990000 | ((len / 4) & 0xffff));
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = himax_read_u32(ts, HX_ADDR_RELOAD_STATUS, &status);
		if (ret)
			return ret;
		if (!(status & BIT(0)))
			return himax_read_u32(ts, HX_ADDR_RELOAD_CRC32, crc);
		usleep_range(1000, 1100);
	}

	return -ETIMEDOUT;
}

/*
 * Write a firmware section to SRAM. The sections embed their CRC, so the
 * CRC of a correctly written section is 0.
 */
static int himax_write_section(struct himax_ts *ts, u32 addr, const u8 *data,
			       size_t len)
{
	u32 crc = ~0;
	int i, ret = 0;

	for (i = 0; i < 3; i++) {
		ret = himax_write_reg(ts, addr, data, len);
		if (!ret)
			ret = himax_hw_crc(ts, addr, len, &crc);
		if (!ret && !crc)
			return 0;
	}

	dev_err(&ts->spi->dev, "section %08x: write failed (%d, crc %08x)\n",
		addr, ret, crc);
	return ret ?: -EIO;
}

struct himax_fw_part {
	u32 sram_addr;
	u32 size;
	u32 offset;
	bool overlay;
};

/* The configuration sections are merged into one DSRAM block */
static int himax_write_config(struct himax_ts *ts, const struct firmware *fw,
			      const struct himax_fw_part *parts, int nparts)
{
	u32 base = U32_MAX, top = 0, sw_crc, hw_crc = 0;
	size_t len;
	u8 *buf;
	int i, i_min = -1, i_max = -1, ret = -EIO;

	for (i = 1; i < nparts; i++) {
		if (parts[i].overlay)
			continue;
		if (parts[i].sram_addr < base) {
			base = parts[i].sram_addr;
			i_min = i;
		}
		if (parts[i].sram_addr > top) {
			top = parts[i].sram_addr;
			i_max = i;
		}
	}

	if (i_min < 0)
		return 0;

	len = ALIGN(top - base + parts[i_max].size, 16);
	if (len > HX_DSRAM_SIZE)
		return -EINVAL;

	buf = kzalloc(len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	for (i = 1; i < nparts; i++) {
		u32 addr = ALIGN_DOWN(parts[i].sram_addr, 4);

		if (parts[i].overlay)
			continue;
		if (addr < base || addr - base + parts[i].size > len)
			goto out;
		memcpy(buf + addr - base, fw->data + parts[i].offset,
		       parts[i].size);
	}

	/* CRC32C, without final inversion */
	sw_crc = crc32c(~0, buf, len);

	for (i = 0; i < 4; i++) {
		ret = himax_write_reg(ts, parts[i_min].sram_addr, buf, len);
		if (!ret)
			ret = himax_hw_crc(ts, parts[i_min].sram_addr, len,
					   &hw_crc);
		if (!ret && hw_crc == sw_crc)
			goto out;
	}

	dev_err(&ts->spi->dev, "config: write failed (%d, crc %08x != %08x)\n",
		ret, hw_crc, sw_crc);
	ret = ret ?: -EIO;
out:
	kfree(buf);
	return ret;
}

static int himax_wait_u32(struct himax_ts *ts, u32 addr, u32 val,
			  int tries, unsigned int delay_us)
{
	u32 rd;
	int i;

	for (i = 0; i < tries; i++) {
		if (!himax_read_u32(ts, addr, &rd) && rd == val)
			return 0;
		usleep_range(delay_us, delay_us + delay_us / 10);
	}

	return -ETIMEDOUT;
}

/*
 * Start the firmware. The overlay section is loaded when the running
 * firmware asks for it, through a handshake word in SRAM.
 */
static int himax_start_fw(struct himax_ts *ts, const struct firmware *fw,
			  const struct himax_fw_part *ovl)
{
	struct device *dev = &ts->spi->dev;
	u32 reply = HX_DATA_OVL_REPLY;
	int ret;

	if (ovl) {
		ret = himax_write_u32_verify(ts, HX_ADDR_OVL_HANDSHAKE,
					     HX_DATA_OVL_CLEAR);
		if (ret)
			dev_warn(dev, "cannot clear the overlay handshake\n");
	}

	himax_write_u32(ts, HX_ADDR_FLASH_RELOAD, 0);
	himax_write_u32(ts, HX_ADDR_RAW_OUT_SEL, 0);
	himax_write_u32(ts, HX_ADDR_SORTING_MODE, 0);
	himax_write_u32(ts, HX_ADDR_2ND_RELOAD, 0);

	himax_sense_on(ts);

	if (ovl) {
		ret = himax_wait_u32(ts, HX_ADDR_OVL_HANDSHAKE,
				     HX_DATA_OVL_REQUEST, 31, 1000);
		if (ret) {
			dev_err(dev, "no overlay request from the firmware\n");
			reply = HX_DATA_OVL_FAULT;
		} else if (himax_write_section(ts, ovl->sram_addr,
					       fw->data + ovl->offset,
					       ovl->size)) {
			reply = HX_DATA_OVL_FAULT;
		}

		ret = himax_write_u32_verify(ts, HX_ADDR_OVL_HANDSHAKE, reply);
		if (ret)
			dev_warn(dev, "cannot reply to the overlay request\n");
	}

	ret = himax_wait_u32(ts, HX_ADDR_2ND_RELOAD, HX_DATA_2ND_RELOAD_DONE,
			     30, 10000);
	if (ret)
		dev_err(dev, "firmware did not start\n");

	return reply == HX_DATA_OVL_FAULT ? -EIO : ret;
}

static int himax_load_fw(struct himax_ts *ts, const struct firmware *fw)
{
	struct device *dev = &ts->spi->dev;
	struct himax_fw_part parts[16];
	const struct himax_fw_part *ovl = NULL;
	const u8 *entry;
	int nparts, i, ret;

	if (fw->size < HX_FW_PART_TABLE + HX_FW_PART_SIZE)
		return -EINVAL;

	nparts = fw->data[HX_FW_PART_TABLE + 12];
	if (nparts < 1 || nparts > ARRAY_SIZE(parts) ||
	    HX_FW_PART_TABLE + nparts * HX_FW_PART_SIZE > fw->size)
		return -EINVAL;

	for (i = 0; i < nparts; i++) {
		entry = fw->data + HX_FW_PART_TABLE + i * HX_FW_PART_SIZE;
		parts[i].sram_addr = get_unaligned_le32(entry);
		parts[i].size = get_unaligned_le32(entry + 4);
		parts[i].offset = get_unaligned_le32(entry + 8);
		parts[i].overlay = i && entry[14] == 0x88 && entry[15] == 0x77;

		if (parts[i].offset > fw->size ||
		    parts[i].size > fw->size - parts[i].offset)
			return -EINVAL;
		if (parts[i].overlay && parts[i].size)
			ovl = &parts[i];
	}

	himax_write_u32(ts, HX_ADDR_SYSTEM_RESET, HX_DATA_SYSTEM_RESET);

	ret = himax_sense_off(ts);
	if (ret) {
		dev_err(dev, "cannot stop the firmware\n");
		return ret;
	}

	ret = himax_write_section(ts, parts[0].sram_addr,
				  fw->data + parts[0].offset, parts[0].size);
	if (ret)
		return ret;

	ret = himax_write_config(ts, fw, parts, nparts);
	if (ret)
		return ret;

	ret = himax_start_fw(ts, fw, ovl);
	if (ret)
		return ret;

	/* N frames back to 1, for the normal mode */
	return himax_write_u32(ts, HX_ADDR_SET_FRAME, 1);
}

static void himax_set_usb(struct himax_ts *ts)
{
	u32 val = ts->usb_present ? HX_DATA_USB_IN : 0;

	if (himax_write_u32_verify(ts, HX_ADDR_USB_DETECT, val))
		dev_warn(&ts->spi->dev, "cannot set the USB state\n");
}

/* Load the firmware and start the chip; the IRQ must be disabled */
static int himax_start(struct himax_ts *ts)
{
	u8 ver[4];
	int ret;

	mutex_lock(&ts->lock);

	ret = himax_load_fw(ts, ts->fw);
	if (ret) {
		dev_err(&ts->spi->dev, "firmware load failed: %d\n", ret);
		goto out;
	}

	himax_set_usb(ts);

	if (!himax_read_reg(ts, HX_ADDR_FW_VER, ver, sizeof(ver)))
		dev_dbg(&ts->spi->dev, "firmware version %*ph\n",
			(int)sizeof(ver), ver);
out:
	mutex_unlock(&ts->lock);
	return ret;
}

/* Reporting */

/*
 * Smoothing factor of a first order low-pass filter, Q16:
 * r / (1 + r) with r = 2 * pi * cutoff * dt, here r = k / 10^12
 */
static u32 himax_pen_alpha(u32 cutoff_mhz, u32 dt_us)
{
	u64 k = 6283ULL * cutoff_mhz * dt_us;

	return mul_u64_u64_div_u64(k, 1 << 16, k + 1000000000000ULL);
}

/* Filters one axis; in and out in 1/HX_PEN_SUBPIXEL pixel */
static u32 himax_pen_filter_axis(struct himax_pen_filter *f, u32 in,
				 u32 res, u32 dt_us, u32 beta, bool init)
{
	s64 z = (s64)in << 8;
	s64 speed, mm_s;
	u32 cutoff;

	if (init) {
		f->pos = z;
		f->speed = 0;
		return in;
	}

	/* Speed, itself low-pass filtered at 1 Hz */
	speed = div_s64((z - f->pos) * 1000000, dt_us);
	f->speed += (speed - f->speed) * himax_pen_alpha(1000, dt_us) >> 16;

	/* in mm/s: Q8, HX_PEN_SUBPIXEL per pixel, res pixels per mm */
	mm_s = div_s64(abs(f->speed), 256 * HX_PEN_SUBPIXEL * res);
	cutoff = min_t(u64, pen_filter_mincutoff_mhz + (u64)beta * mm_s,
		       1000000);
	f->pos += (z - f->pos) * himax_pen_alpha(cutoff, dt_us) >> 16;

	return max_t(s64, 0, (f->pos + 128) >> 8);
}

/* Frames after which a pixel is held without extrapolating (200 ms) */
#define HX_PEN_EDGE_MAX_FRAMES		40

/* One axis from its pixel edges; out in 1/HX_PEN_SUBPIXEL pixel */
static u32 himax_pen_edge_axis(struct himax_pen_edge *e, u32 pixel,
			       u32 frame, bool init)
{
	const s32 half = HX_PEN_SUBPIXEL / 2;
	s32 center = pixel * HX_PEN_SUBPIXEL;
	s32 pos;
	u32 n;

	if (init) {
		e->pixel = pixel;
		e->edge = center;
		e->speed = 0;
		e->frame = frame;
		return center;
	}

	if (pixel != e->pixel) {
		s32 edge = pixel > e->pixel ? center - half : center + half;

		n = frame - e->frame;
		/* Speed from two consecutive edges only, not from jumps */
		if (n && abs(edge - e->edge) <= HX_PEN_SUBPIXEL * 3 / 2)
			e->speed = (edge - e->edge) * 256 / (s32)n;
		else
			e->speed = 0;
		e->edge = edge;
		e->frame = frame;
		e->pixel = pixel;
	}

	n = frame - e->frame;
	pos = e->edge;
	if (n <= HX_PEN_EDGE_MAX_FRAMES)
		pos += e->speed * (s32)n / 256;
	return max(clamp(pos, center - half, center + half), 0);
}

/* Called with ts->lock held */
static void himax_pen_filter(struct himax_ts *ts, u32 *x, u32 *y, bool hover)
{
	ktime_t now = ktime_get();
	bool init = !ts->pen_filter_init;
	u32 dt_us = pen_filter_dt_us;
	u32 beta = hover ? pen_filter_hover_beta : pen_filter_beta;

	if (!hover && pen_edges) {
		ts->pen_frame++;
		*x = min_t(u32, himax_pen_edge_axis(&ts->pen_edge[0], *x,
						     ts->pen_frame, init),
			   ts->pen_prop.max_x);
		*y = min_t(u32, himax_pen_edge_axis(&ts->pen_edge[1], *y,
						     ts->pen_frame, init),
			   ts->pen_prop.max_y);
		ts->pen_filter_init = true;
		return;
	}

	*x *= HX_PEN_SUBPIXEL;
	*y *= HX_PEN_SUBPIXEL;
	if (!pen_filter_mincutoff_mhz)
		return;

	if (!dt_us)
		dt_us = clamp_t(s64, ktime_us_delta(now, ts->pen_filter_time),
				1000, 100000);
	ts->pen_filter_time = now;
	ts->pen_filter_init = true;

	*x = min(himax_pen_filter_axis(&ts->pen_filter[0], *x,
				       ts->res_x ?: 8, dt_us, beta, init),
		 ts->pen_prop.max_x);
	*y = min(himax_pen_filter_axis(&ts->pen_filter[1], *y,
				       ts->res_y ?: 8, dt_us, beta, init),
		 ts->pen_prop.max_y);
}

/*
 * Called with ts->lock held, before the tip goes up: the filtered position
 * lags behind, so end the stroke where the tip actually left the screen.
 */
static void himax_pen_end_stroke(struct himax_ts *ts)
{
	struct input_dev *pen = ts->pen;

	if (!test_bit(BTN_TOUCH, pen->key))
		return;
	touchscreen_report_pos(pen, &ts->pen_prop,
			       ts->pen_raw_x * HX_PEN_SUBPIXEL,
			       ts->pen_raw_y * HX_PEN_SUBPIXEL, false);
	input_sync(pen);
}

/* Called with ts->lock held */
static void himax_pen_leave(struct himax_ts *ts)
{
	struct input_dev *pen = ts->pen;

	/* A new stroke starts from the first position, not the last one */
	ts->pen_filter_init = false;
	ts->pen_held_count = 0;
	himax_pen_end_stroke(ts);
	ts->pen_btn[0] = ts->pen_btn[1] = false;
	ts->pen_btn_up_since[0] = ts->pen_btn_up_since[1] = 0;
	ts->pen_btn_down_since[0] = ts->pen_btn_down_since[1] = 0;
	ts->pen_touching = false;

	if (!test_bit(BTN_TOOL_PEN, pen->key))
		return;

	input_report_key(pen, BTN_STYLUS, 0);
	input_report_key(pen, BTN_STYLUS2, 0);
	input_report_key(pen, BTN_TOUCH, 0);
	input_report_abs(pen, ABS_PRESSURE, 0);
	input_report_abs(pen, ABS_DISTANCE, 0);
	input_report_key(pen, BTN_TOOL_PEN, 0);
	input_sync(pen);
}

static void himax_pen_leave_work(struct work_struct *work)
{
	struct himax_ts *ts = container_of(to_delayed_work(work),
					   struct himax_ts, pen_leave_work);

	mutex_lock(&ts->lock);
	/* Unless the pen came back in the meantime */
	if (!time_before(jiffies, ts->pen_last_seen +
				  msecs_to_jiffies(pen_leave_ms)))
		himax_pen_leave(ts);
	mutex_unlock(&ts->lock);
}

static void himax_release_contacts(struct himax_ts *ts)
{
	int i;

	for (i = 0; i < HX_MAX_POINTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	cancel_delayed_work_sync(&ts->pen_leave_work);
	mutex_lock(&ts->lock);
	himax_pen_leave(ts);
	mutex_unlock(&ts->lock);
}

static void himax_report_touch(struct himax_ts *ts, const u8 *buf)
{
	unsigned int x, y, w;
	int i;

	for (i = 0; i < HX_MAX_POINTS; i++) {
		x = get_unaligned_be16(buf + i * 4);
		y = get_unaligned_be16(buf + i * 4 + 2);
		w = buf[HX_MAX_POINTS * 4 + i];

		input_mt_slot(ts->input, i);
		if (x > ts->max_x || y > ts->max_y) {
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER,
						   false);
			continue;
		}

		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, w);
		input_report_abs(ts->input, ABS_MT_WIDTH_MAJOR, w);
		input_report_abs(ts->input, ABS_MT_PRESSURE, w);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static bool himax_pen_btn(struct himax_ts *ts, int idx, bool raw, bool hover)
{
	unsigned int delay_ms = hover ? pen_btn_release_ms :
					pen_btn_release_touch_ms;
	bool prev = ts->pen_btn[idx];

	if (raw && !prev && ts->pen_btn[!idx] && pen_btn_both_ms) {
		/* Pressed while the other one is held: confirm it first */
		if (!ts->pen_btn_down_since[idx])
			ts->pen_btn_down_since[idx] = jiffies ?: 1;
		if (time_before(jiffies, ts->pen_btn_down_since[idx] +
					 msecs_to_jiffies(pen_btn_both_ms)))
			return false;
	}
	ts->pen_btn_down_since[idx] = 0;

	if (raw || !prev) {
		ts->pen_btn_up_since[idx] = 0;
		return raw;
	}

	if (!ts->pen_btn_up_since[idx])
		ts->pen_btn_up_since[idx] = jiffies ?: 1;

	if (time_before(jiffies, ts->pen_btn_up_since[idx] +
				 msecs_to_jiffies(delay_ms)))
		return true;

	ts->pen_btn_up_since[idx] = 0;
	return false;
}

/* Reports one pen frame, in range */
static void himax_report_pen_frame(struct himax_ts *ts, const u8 *buf)
{
	struct input_dev *pen = ts->pen;
	u32 x = get_unaligned_be16(buf);
	u32 y = get_unaligned_be16(buf + 2);
	unsigned int pressure = get_unaligned_be16(buf + 4);
	bool hover = buf[7];

	/*
	 * The filter must not carry the hovering track into a stroke, nor
	 * lag at its end: restart it when the tip goes down or up, and end
	 * the stroke on the actual last position.
	 */
	if (hover == ts->pen_touching) {
		if (hover)
			himax_pen_end_stroke(ts);
		ts->pen_filter_init = false;
	}
	ts->pen_raw_x = x;
	ts->pen_raw_y = y;

	/*
	 * The button data is missing longest around the tip touching or
	 * leaving the screen: a pending release starts over then (when the
	 * tip touches, only with pen_btn_restart_touch, since a release just
	 * before a stroke then lasts into it).
	 */
	if (hover == ts->pen_touching &&
	    (hover || pen_btn_restart_touch)) {
		if (ts->pen_btn_up_since[0])
			ts->pen_btn_up_since[0] = jiffies ?: 1;
		if (ts->pen_btn_up_since[1])
			ts->pen_btn_up_since[1] = jiffies ?: 1;
	}
	ts->pen_touching = !hover;

	ts->pen_btn[0] = himax_pen_btn(ts, 0, buf[8], hover);
	ts->pen_btn[1] = himax_pen_btn(ts, 1, buf[9], hover);

	himax_pen_filter(ts, &x, &y, hover);
	touchscreen_report_pos(pen, &ts->pen_prop, x, y, false);
	input_report_abs(pen, ABS_TILT_X, (s8)buf[6]);
	input_report_abs(pen, ABS_TILT_Y, (s8)buf[10]);
	input_report_key(pen, BTN_STYLUS, ts->pen_btn[0]);
	input_report_key(pen, BTN_STYLUS2, ts->pen_btn[1]);
	input_report_key(pen, BTN_TOOL_PEN, 1);
	input_report_key(pen, BTN_TOUCH, !hover);
	input_report_abs(pen, ABS_DISTANCE, hover);
	input_report_abs(pen, ABS_PRESSURE, hover ? 0 :
			 min_t(unsigned int, pressure, HX_PEN_MAX_PRESSURE));
	input_sync(pen);
}

static void himax_report_pen(struct himax_ts *ts, const u8 *buf)
{
	struct input_dev *pen = ts->pen;
	u32 x = get_unaligned_be16(buf);
	u32 y = get_unaligned_be16(buf + 2);
	unsigned int pressure = get_unaligned_be16(buf + 4);
	bool hover = buf[7];
	unsigned int i;

	if (x > ts->max_x || y > ts->max_y) {
		/* Out of range: no more frames may follow, use a timer */
		if (!test_bit(BTN_TOOL_PEN, pen->key))
			return;
		if (pen_leave_ms)
			schedule_delayed_work(&ts->pen_leave_work,
					      msecs_to_jiffies(pen_leave_ms));
		else
			himax_pen_leave(ts);
		return;
	}

	ts->pen_last_seen = jiffies;

	if (hover || ts->pen_touching || !pen_touch_pressure) {
		/* A contact not confirmed is dropped */
		ts->pen_held_count = 0;
		himax_report_pen_frame(ts, buf);
		return;
	}

	/* Tip down while not yet in contact: hold it until confirmed */
	if (!ts->pen_held_count)
		ts->pen_held_since = ktime_get();
	if (ts->pen_held_count < HX_PEN_HELD)
		memcpy(ts->pen_held[ts->pen_held_count++], buf,
		       HX_PEN_INFO_LEN);
	if (pressure < pen_touch_pressure &&
	    ktime_ms_delta(ktime_get(), ts->pen_held_since) < pen_touch_ms &&
	    ts->pen_held_count < HX_PEN_HELD)
		return;

	for (i = 0; i < ts->pen_held_count; i++)
		himax_report_pen_frame(ts, ts->pen_held[i]);
	ts->pen_held_count = 0;
}

static bool himax_all_equal(const u8 *buf, size_t len, u8 val)
{
	size_t i;

	for (i = 0; i < len; i++)
		if (buf[i] != val)
			return false;
	return true;
}

/* Called with ts->lock held */
static void himax_handle_event(struct himax_ts *ts, const u8 *buf)
{
	u8 sum = 0, sel, discard[HX_EVENT_STACK_LEN - HX_EVENT_LEN];
	int i;

	/*
	 * Right after the firmware starts, the controller may raise an
	 * interrupt with an empty event stack. All zeros pass the checksum
	 * and would read as ten contacts at the origin, left down until the
	 * next real frame: drop it, as the vendor driver does. A frame
	 * without contacts has their coordinates set to 0xffff instead.
	 */
	if (himax_all_equal(buf, HX_TOUCH_INFO_LEN, 0))
		return;

	for (i = 0; i < HX_EVENT_LEN; i++)
		sum += buf[i];

	if (sum) {
		/* The touch info is filled with an exception code */
		if (himax_all_equal(buf, HX_TOUCH_INFO_LEN, HX_EXCP_EB) ||
		    himax_all_equal(buf, HX_TOUCH_INFO_LEN, HX_EXCP_EC) ||
		    himax_all_equal(buf, HX_TOUCH_INFO_LEN, HX_EXCP_EE)) {
			dev_warn(&ts->spi->dev, "exception %02x, reloading\n",
				 buf[0]);
			queue_work(ts->wq, &ts->recovery_work);
		} else if (himax_all_equal(buf, HX_TOUCH_INFO_LEN,
					   HX_EXCP_ED)) {
			himax_reload_to_active(ts);
		}
		return;
	}

	/* Raw data output selected: not a coordinates frame */
	sel = buf[HX_POINT_CNT_IDX] >> 4;
	if (sel && sel != 0xf) {
		himax_bus_read(ts, HX_REG_EVENT_STACK, discard,
			       sizeof(discard));
		return;
	}

	himax_report_touch(ts, buf);
	if (pen_dump)
		dev_info(&ts->spi->dev, "pen %*ph | %*ph\n", HX_PEN_INFO_LEN,
			 buf + HX_TOUCH_INFO_LEN,
			 HX_TOUCH_INFO_LEN - HX_POINT_CNT_IDX,
			 buf + HX_POINT_CNT_IDX);
	if (ts->pen)
		himax_report_pen(ts, buf + HX_TOUCH_INFO_LEN);
}

static irqreturn_t himax_irq(int irq, void *dev_id)
{
	struct himax_ts *ts = dev_id;
	u8 buf[HX_EVENT_LEN];

	mutex_lock(&ts->lock);
	if (!himax_bus_read(ts, HX_REG_EVENT_STACK, buf, sizeof(buf)))
		himax_handle_event(ts, buf);
	mutex_unlock(&ts->lock);

	return IRQ_HANDLED;
}

/* Power management, following the panel */

static void himax_pm_work(struct work_struct *work)
{
	struct himax_ts *ts = container_of(work, struct himax_ts, pm_work);
	bool panel_on = READ_ONCE(ts->panel_on);

	if (!ts->fw || panel_on == ts->active)
		return;

	if (panel_on) {
		int i, ret = -EIO;

		for (i = 0; i < HX_START_TRIES; i++) {
			ret = himax_start(ts);
			if (!ret || !READ_ONCE(ts->panel_on))
				break;
			msleep(50);
		}
		if (ret) {
			/*
			 * The firmware does not start when the display part
			 * of the controller is hung: have the panel
			 * initialized again, which comes back here.
			 */
			if (READ_ONCE(ts->panel_on) &&
			    ts->panel_follower.panel &&
			    ts->start_recoveries < HX_START_RECOVERIES) {
				ts->start_recoveries++;
				schedule_delayed_work(&ts->panel_recover_work,
						      HX_RECOVER_INTERVAL);
			} else {
				dev_err(&ts->spi->dev,
					"giving up on the firmware\n");
			}
			return;
		}
		ts->start_recoveries = 0;
		/* As the vendor driver does after a resume */
		mutex_lock(&ts->lock);
		himax_reload_to_active(ts);
		mutex_unlock(&ts->lock);
		ts->active = true;
		enable_irq(ts->spi->irq);
	} else {
		disable_irq(ts->spi->irq);
		ts->active = false;
		himax_release_contacts(ts);
	}
}

/* Restart the touch part alone: load its firmware again */
static void himax_reload(struct himax_ts *ts)
{
	if (!ts->active)
		return;

	disable_irq(ts->spi->irq);
	himax_release_contacts(ts);
	himax_start(ts);
	enable_irq(ts->spi->irq);
}

/*
 * The exception codes report a hang of the controller, whose display part
 * stops too: the screen stays black with the backlight on, and reloading
 * the touch firmware alone does not bring it back. Have the panel power
 * cycled through the display pipeline; the panel follower callbacks then
 * stop and restart the touch part. Not on the touch workqueue: the
 * follower callbacks flush it.
 */
static void himax_panel_recover_work(struct work_struct *work)
{
	struct himax_ts *ts = container_of(work, struct himax_ts,
					   panel_recover_work.work);
	int ret;

	ts->recover_time = jiffies;
	dev_warn(&ts->spi->dev, "controller hung, initializing the panel again\n");
	WRITE_ONCE(ts->recovering, true);
	ret = drm_panel_recover(ts->panel_follower.panel);
	WRITE_ONCE(ts->recovering, false);
	if (ret == -EOPNOTSUPP)
		himax_reload(ts);
}

static void himax_recovery_work(struct work_struct *work)
{
	struct himax_ts *ts = container_of(work, struct himax_ts,
					   recovery_work);
	unsigned long delay = 0;

	if (!ts->active)
		return;

	if (!ts->panel_follower.panel) {
		himax_reload(ts);
		return;
	}

	/*
	 * The controller keeps reporting exceptions until it is reset: one
	 * recovery at a time, and not right after the previous one. An
	 * exception that follows a recovery still needs its own, or the
	 * screen stays black.
	 */
	if (ts->recover_time &&
	    time_before(jiffies, ts->recover_time + HX_RECOVER_INTERVAL))
		delay = ts->recover_time + HX_RECOVER_INTERVAL - jiffies;
	schedule_delayed_work(&ts->panel_recover_work, delay);
}

static int himax_panel_enabled(struct drm_panel_follower *follower)
{
	struct himax_ts *ts = container_of(follower, struct himax_ts,
					   panel_follower);

	WRITE_ONCE(ts->panel_on, true);
	queue_work(ts->wq, &ts->pm_work);
	return 0;
}

/* Stop before the panel goes down */
static int himax_panel_disabling(struct drm_panel_follower *follower)
{
	struct himax_ts *ts = container_of(follower, struct himax_ts,
					   panel_follower);

	WRITE_ONCE(ts->panel_on, false);
	queue_work(ts->wq, &ts->pm_work);
	flush_work(&ts->pm_work);
	/* A new chance to recover each time the screen is turned on */
	if (!READ_ONCE(ts->recovering))
		ts->start_recoveries = 0;
	return 0;
}

static const struct drm_panel_follower_funcs himax_panel_follower_funcs = {
	.panel_enabled = himax_panel_enabled,
	.panel_disabling = himax_panel_disabling,
};

/* Charger noise mode */

static void himax_usb_work(struct work_struct *work)
{
	struct himax_ts *ts = container_of(work, struct himax_ts, usb_work);
	bool present;

	/*
	 * Any external supply online: the charger (pmi632-charger) and the
	 * Type-C source (tcpm) are named after their drivers, not "usb".
	 */
	present = power_supply_is_system_supplied() > 0;
	if (present == ts->usb_present)
		return;

	ts->usb_present = present;
	if (ts->active) {
		mutex_lock(&ts->lock);
		himax_set_usb(ts);
		mutex_unlock(&ts->lock);
	}
}

static int himax_psy_notifier(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct himax_ts *ts = container_of(nb, struct himax_ts, psy_nb);
	struct power_supply *psy = data;

	if (event == PSY_EVENT_PROP_CHANGED &&
	    psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		queue_work(ts->wq, &ts->usb_work);

	return NOTIFY_DONE;
}

static void himax_fw_loaded(const struct firmware *fw, void *context)
{
	struct himax_ts *ts = context;

	if (!fw) {
		dev_err(&ts->spi->dev, "cannot load %s\n", ts->fw_name);
		return;
	}

	ts->fw = fw;
	queue_work(ts->wq, &ts->usb_work);
	queue_work(ts->wq, &ts->pm_work);
}

/* Probe */

static int himax_input_init(struct himax_ts *ts)
{
	struct device *dev = &ts->spi->dev;
	int ret;

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "himax-touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_Y);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	ts->max_x = ts->prop.max_x;
	ts->max_y = ts->prop.max_y;
	if (!ts->max_x || !ts->max_y) {
		dev_err(dev, "missing touchscreen-size-x/y\n");
		return -EINVAL;
	}

	/* Required by libinput for the pen, which is a tablet tool */
	if (!device_property_read_u32(dev, "touchscreen-x-mm", &ts->res_x) &&
	    ts->res_x)
		ts->res_x = DIV_ROUND_CLOSEST(ts->max_x + 1, ts->res_x);
	if (!device_property_read_u32(dev, "touchscreen-y-mm", &ts->res_y) &&
	    ts->res_y)
		ts->res_y = DIV_ROUND_CLOSEST(ts->max_y + 1, ts->res_y);
	input_abs_set_res(ts->input, ABS_MT_POSITION_X, ts->res_x);
	input_abs_set_res(ts->input, ABS_MT_POSITION_Y, ts->res_y);

	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0,
			     HX_MAX_PRESSURE, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_WIDTH_MAJOR, 0,
			     HX_MAX_PRESSURE, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0,
			     HX_MAX_PRESSURE, 0, 0);

	ret = input_mt_init_slots(ts->input, HX_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ts->pen = devm_input_allocate_device(dev);
	if (!ts->pen)
		return -ENOMEM;

	ts->pen->name = "himax-pen";
	ts->pen->id.bustype = BUS_SPI;
	__set_bit(INPUT_PROP_DIRECT, ts->pen->propbit);
	input_set_capability(ts->pen, EV_KEY, BTN_TOUCH);
	input_set_capability(ts->pen, EV_KEY, BTN_TOOL_PEN);
	input_set_capability(ts->pen, EV_KEY, BTN_STYLUS);
	input_set_capability(ts->pen, EV_KEY, BTN_STYLUS2);
	/* Same axes as the touchscreen, in 1/HX_PEN_SUBPIXEL pixel */
	ts->pen_prop = ts->prop;
	ts->pen_prop.max_x = (ts->max_x + 1) * HX_PEN_SUBPIXEL - 1;
	ts->pen_prop.max_y = (ts->max_y + 1) * HX_PEN_SUBPIXEL - 1;
	input_set_abs_params(ts->pen, ABS_X, 0, ts->pen_prop.max_x, 0, 0);
	input_set_abs_params(ts->pen, ABS_Y, 0, ts->pen_prop.max_y, 0, 0);
	input_abs_set_res(ts->pen, ABS_X, ts->res_x * HX_PEN_SUBPIXEL);
	input_abs_set_res(ts->pen, ABS_Y, ts->res_y * HX_PEN_SUBPIXEL);
	input_set_abs_params(ts->pen, ABS_PRESSURE, 0, HX_PEN_MAX_PRESSURE,
			     0, 0);
	input_set_abs_params(ts->pen, ABS_DISTANCE, 0, 1, 0, 0);
	input_set_abs_params(ts->pen, ABS_TILT_X, -HX_PEN_MAX_TILT,
			     HX_PEN_MAX_TILT, 0, 0);
	input_set_abs_params(ts->pen, ABS_TILT_Y, -HX_PEN_MAX_TILT,
			     HX_PEN_MAX_TILT, 0, 0);

	return input_register_device(ts->pen);
}

static int himax_parse_dt(struct himax_ts *ts)
{
	struct device *dev = &ts->spi->dev;

	if (ts->spi->irq <= 0) {
		dev_err(dev, "missing interrupt\n");
		return -EINVAL;
	}

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return PTR_ERR(ts->reset_gpio);

	ts->fw_name = HX_FW_NAME;
	device_property_read_string(dev, "firmware-name", &ts->fw_name);

	return 0;
}

/* Stop everything that can queue work or touch the IRQ */
static void himax_shutdown_events(struct himax_ts *ts)
{
	power_supply_unreg_notifier(&ts->psy_nb);
	cancel_delayed_work_sync(&ts->panel_recover_work);
	if (ts->panel_follower.panel) {
		drm_panel_remove_follower(&ts->panel_follower);
		ts->panel_follower.panel = NULL;
	}
	cancel_delayed_work_sync(&ts->pen_leave_work);
	flush_workqueue(ts->wq);
	/* The works flushed above may have asked for a recovery */
	cancel_delayed_work_sync(&ts->panel_recover_work);
}

static void himax_cleanup(void *data)
{
	struct himax_ts *ts = data;

	if (ts->wq) {
		himax_shutdown_events(ts);
		destroy_workqueue(ts->wq);
	}
	release_firmware(ts->fw);
	kfree(ts->tx_buf);
	kfree(ts->rx_buf);
}

static int himax_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct himax_ts *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->panel_on = true;
	mutex_init(&ts->lock);
	INIT_WORK(&ts->pm_work, himax_pm_work);
	INIT_WORK(&ts->recovery_work, himax_recovery_work);
	INIT_DELAYED_WORK(&ts->panel_recover_work, himax_panel_recover_work);
	INIT_WORK(&ts->usb_work, himax_usb_work);
	INIT_DELAYED_WORK(&ts->pen_leave_work, himax_pen_leave_work);
	ts->panel_follower.funcs = &himax_panel_follower_funcs;
	ts->psy_nb.notifier_call = himax_psy_notifier;
	spi_set_drvdata(spi, ts);

	ret = devm_add_action_or_reset(dev, himax_cleanup, ts);
	if (ret)
		return ret;

	/* DMA-safe transfer buffers */
	ts->tx_buf = kmalloc(HX_SPI_HDR_LEN + 4 + HX_MAX_WRITE_LEN, GFP_KERNEL);
	ts->rx_buf = kmalloc(HX_MAX_READ_LEN, GFP_KERNEL);
	if (!ts->tx_buf || !ts->rx_buf)
		return -ENOMEM;

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ret = himax_parse_dt(ts);
	if (ret)
		return ret;

	ret = himax_detect(ts);
	if (ret)
		return ret;

	ret = himax_input_init(ts);
	if (ret)
		return ret;

	ts->wq = alloc_ordered_workqueue("himax-hx83102e", 0);
	if (!ts->wq)
		return -ENOMEM;

	/* Enabled once the firmware runs */
	ret = devm_request_threaded_irq(dev, spi->irq, NULL, himax_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"himax-hx83102e", ts);
	if (ret)
		return ret;

	ret = power_supply_reg_notifier(&ts->psy_nb);
	if (ret)
		return ret;

	/* Without a panel to follow, the touchscreen stays on */
	if (drm_is_panel_follower(dev)) {
		ret = drm_panel_add_follower(dev, &ts->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret, "cannot follow the panel\n");
	}

	/* The firmware is on the vendor partition, which may not be mounted */
	return request_firmware_nowait(THIS_MODULE, FW_ACTION_UEVENT,
				       ts->fw_name, dev, GFP_KERNEL, ts,
				       himax_fw_loaded);
}

static void himax_remove(struct spi_device *spi)
{
	struct himax_ts *ts = spi_get_drvdata(spi);

	/* Before the IRQ is freed */
	himax_shutdown_events(ts);
	if (ts->active)
		disable_irq(spi->irq);
}

static const struct of_device_id himax_of_match[] = {
	{ .compatible = "himax,hx83102e" },
	{ }
};
MODULE_DEVICE_TABLE(of, himax_of_match);

static const struct spi_device_id himax_spi_ids[] = {
	{ "hx83102e" },
	{ }
};
MODULE_DEVICE_TABLE(spi, himax_spi_ids);

static struct spi_driver himax_driver = {
	.driver = {
		.name = "himax-hx83102e",
		.of_match_table = himax_of_match,
	},
	.probe = himax_probe,
	.remove = himax_remove,
	.id_table = himax_spi_ids,
};
module_spi_driver(himax_driver);

MODULE_DESCRIPTION("Himax HX83102E touchscreen driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(HX_FW_NAME);
