// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.

#define CREATE_TRACE_POINTS
#include <trace/events/qcom_geni_i2c.h>

#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/dma/qcom-gpi-dma.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/soc/qcom/geni-se.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#define SE_I2C_TX_TRANS_LEN		0x26c
#define SE_I2C_RX_TRANS_LEN		0x270
#define SE_I2C_SCL_COUNTERS		0x278

#define SE_I2C_ERR  (M_CMD_OVERRUN_EN | M_ILLEGAL_CMD_EN | M_CMD_FAILURE_EN |\
			M_GP_IRQ_1_EN | M_GP_IRQ_3_EN | M_GP_IRQ_4_EN)
#define SE_I2C_ABORT		BIT(1)

/* M_CMD OP codes for I2C */
#define I2C_WRITE		0x1
#define I2C_READ		0x2
#define I2C_WRITE_READ		0x3
#define I2C_ADDR_ONLY		0x4
#define I2C_BUS_CLEAR		0x6
#define I2C_STOP_ON_BUS		0x7
/* M_CMD params for I2C */
#define PRE_CMD_DELAY		BIT(0)
#define TIMESTAMP_BEFORE	BIT(1)
#define STOP_STRETCH		BIT(2)
#define TIMESTAMP_AFTER		BIT(3)
#define POST_COMMAND_DELAY	BIT(4)
#define IGNORE_ADD_NACK		BIT(6)
#define READ_FINISHED_WITH_ACK	BIT(7)
#define BYPASS_ADDR_PHASE	BIT(8)
#define SLV_ADDR_MSK		GENMASK(15, 9)
#define SLV_ADDR_SHFT		9
/* I2C SCL COUNTER fields */
#define HIGH_COUNTER_MSK	GENMASK(29, 20)
#define HIGH_COUNTER_SHFT	20
#define LOW_COUNTER_MSK		GENMASK(19, 10)
#define LOW_COUNTER_SHFT	10
#define CYCLE_COUNTER_MSK	GENMASK(9, 0)

#define I2C_PACK_TX		BIT(0)
#define I2C_PACK_RX		BIT(1)

enum geni_i2c_err_code {
	GP_IRQ0,
	ADDR_NACK,
	DATA_NACK,
	GP_IRQ2,
	BUS_PROTO,
	ARB_LOST,
	GP_IRQ5,
	GENI_OVERRUN,
	GENI_ILLEGAL_CMD,
	GENI_ABORT_DONE,
	GENI_TIMEOUT,
};

#define DM_I2C_CB_ERR		((BIT(ADDR_NACK) | BIT(BUS_PROTO) | BIT(ARB_LOST)) \
									<< 5)

#define I2C_AUTO_SUSPEND_DELAY	250
#define PACKING_BYTES_PW	4

#define ABORT_TIMEOUT		HZ
#define CANCEL_TIMEOUT		HZ
#define XFER_TIMEOUT		HZ
#define RST_TIMEOUT		HZ

#define GENI_SE_CLK_32MHZ	(32 * HZ_PER_MHZ)
#define GENI_SE_CLK_19P2MHZ	19200000UL

struct geni_i2c_desc {
	bool no_dma_support;
	unsigned int tx_fifo_depth;
	int (*resources_init)(struct geni_se *se);
	int (*set_rate)(struct geni_se *se, unsigned long freq);
	int (*power_on)(struct geni_se *se);
	int (*power_off)(struct geni_se *se);
};

#define QCOM_I2C_MIN_NUM_OF_MSGS_MULTI_DESC	2

/**
 * struct geni_i2c_gpi_multi_desc_xfer - Structure for multi transfer support
 *
 * @msg_idx_cnt: Current message index being processed in the transfer
 * @unmap_msg_cnt: Number of messages that have been unmapped
 * @irq_cnt: Number of transfer completion interrupts received
 * @dma_buf: Array of virtual addresses for DMA-safe buffers
 * @dma_addr: Array of DMA addresses corresponding to the buffers
 */
struct geni_i2c_gpi_multi_desc_xfer {
	u32 msg_idx_cnt;
	u32 unmap_msg_cnt;
	u32 irq_cnt;
	void **dma_buf;
	dma_addr_t *dma_addr;
};

struct geni_i2c_dev {
	struct geni_se se;
	u32 tx_wm;
	int irq;
	int err;
	struct i2c_adapter adap;
	struct completion done;
	struct completion abort_done;
	struct completion cancel_done;
	struct completion tx_reset_done;
	struct completion rx_reset_done;
	struct i2c_msg *cur;
	int cur_wr;
	int cur_rd;
	spinlock_t lock;
	u32 clk_freq_out;
	const struct geni_i2c_clk_fld *clk_fld;
	u32 clk_idx;
	void *dma_buf;
	size_t xfer_len;
	dma_addr_t dma_addr;
	struct dma_chan *tx_c;
	struct dma_chan *rx_c;
	bool no_dma;
	bool gpi_mode;
	bool gpi_dead;
	void *gpi_bounce;
	dma_addr_t gpi_bounce_dma;
	bool gpi_dump_next;
	struct pm_qos_request pm_qos;
	bool icc_kept;
	bool is_tx_multi_desc_xfer;
	u32 num_msgs;
	struct geni_i2c_gpi_multi_desc_xfer i2c_multi_desc_config;
	const struct geni_i2c_desc *dev_data;
	struct i2c_bus_recovery_info rinfo;
};

struct geni_i2c_err_log {
	int err;
	const char *msg;
};

static const struct geni_i2c_err_log gi2c_log[] = {
	[GP_IRQ0] = {-EIO, "Unknown I2C err GP_IRQ0"},
	[ADDR_NACK] = {-ENXIO, "NACK: target device unresponsive, check its power/reset-ln"},
	[DATA_NACK] = {-EIO, "Data NACK: TX transfer NACK"},
	[GP_IRQ2] = {-EIO, "Unknown I2C err GP IRQ2"},
	[BUS_PROTO] = {-EPROTO, "Bus proto err, noisy/unexpected start/stop"},
	[ARB_LOST] = {-EAGAIN, "Bus arbitration lost, clock line undriveable"},
	[GP_IRQ5] = {-EIO, "Unknown I2C err GP IRQ5"},
	[GENI_OVERRUN] = {-EIO, "Cmd overrun, check GENI cmd-state machine"},
	[GENI_ILLEGAL_CMD] = {-EIO, "Illegal cmd, check GENI cmd-state machine"},
	[GENI_ABORT_DONE] = {-ETIMEDOUT, "Abort after timeout successful"},
	[GENI_TIMEOUT] = {-ETIMEDOUT, "I2C TXN timed out"},
};

struct geni_i2c_clk_fld {
	u32	clk_freq_out;
	u8	clk_div;
	u8	t_high_cnt;
	u8	t_low_cnt;
	u8	t_cycle_cnt;
};

/*
 * Hardware uses the underlying formula to calculate time periods of
 * SCL clock cycle. Firmware uses some additional cycles excluded from the
 * below formula and it is confirmed that the time periods are within
 * specification limits.
 *
 * time of high period of SCL: t_high = (t_high_cnt * clk_div) / source_clock
 * time of low period of SCL: t_low = (t_low_cnt * clk_div) / source_clock
 * time of full period of SCL: t_cycle = (t_cycle_cnt * clk_div) / source_clock
 * clk_freq_out = t / t_cycle
 * source_clock = 19.2 MHz
 */
static const struct geni_i2c_clk_fld geni_i2c_clk_map_19p2mhz[] = {
	{ I2C_MAX_STANDARD_MODE_FREQ, 7, 10, 12, 26 },
	{ I2C_MAX_FAST_MODE_FREQ, 2,  5, 11, 22 },
	{ I2C_MAX_FAST_MODE_PLUS_FREQ, 1, 2,  8, 18 },
	{}
};

/* source_clock = 32 MHz */
static const struct geni_i2c_clk_fld geni_i2c_clk_map_32mhz[] = {
	{ I2C_MAX_STANDARD_MODE_FREQ, 12, 9, 10, 26 },
	{ I2C_MAX_FAST_MODE_FREQ, 4, 3, 9, 19 },
	{ I2C_MAX_FAST_MODE_PLUS_FREQ, 2, 3, 5, 15 },
	{}
};

static int geni_i2c_clk_map_idx(struct geni_i2c_dev *gi2c)
{
	const struct geni_i2c_clk_fld *itr;
	unsigned long req_freq, res_freq;
	int ret;

	/*
	 * Use 32 MHz only if already selected, otherwise use 19.2 MHz.
	 * Preferring 32 MHz merely because DFS supports it breaks I2C
	 * transfers on X1E80100 CRD.
	 */
	if (clk_get_rate(gi2c->se.clk) == GENI_SE_CLK_32MHZ) {
		req_freq = GENI_SE_CLK_32MHZ;
		itr = geni_i2c_clk_map_32mhz;
	} else {
		req_freq = GENI_SE_CLK_19P2MHZ;
		itr = geni_i2c_clk_map_19p2mhz;
	}

	ret = geni_se_clk_freq_match(&gi2c->se, req_freq, &gi2c->clk_idx,
				     &res_freq, true);
	if (ret)
		return dev_err_probe(gi2c->se.dev, ret,
				     "Failed to find SE source clock %lu Hz\n",
				     req_freq);
	if (res_freq != req_freq) {
		dev_err(gi2c->se.dev, "Unsupported SE source clock %lu Hz\n",
			res_freq);
		return -EINVAL;
	}

	while (itr->clk_freq_out != 0) {
		if (itr->clk_freq_out == gi2c->clk_freq_out) {
			gi2c->clk_fld = itr;
			dev_dbg(gi2c->se.dev,
				"I2C clk selected: freq: %u Hz, clk_idx: %u\n",
				gi2c->clk_freq_out, gi2c->clk_idx);
			return 0;
		}
		itr++;
	}

	dev_err(gi2c->se.dev, "Unsupported I2C output frequency %u Hz\n", gi2c->clk_freq_out);

	return -EINVAL;
}

static int qcom_geni_i2c_conf(struct geni_se *se, unsigned long freq)
{
	struct geni_i2c_dev *gi2c = dev_get_drvdata(se->dev);
	const struct geni_i2c_clk_fld *itr = gi2c->clk_fld;
	u32 val;

	writel_relaxed(gi2c->clk_idx, gi2c->se.base + SE_GENI_CLK_SEL);

	val = (itr->clk_div << CLK_DIV_SHFT) | SER_CLK_EN;
	writel_relaxed(val, gi2c->se.base + GENI_SER_M_CLK_CFG);

	val = itr->t_high_cnt << HIGH_COUNTER_SHFT;
	val |= itr->t_low_cnt << LOW_COUNTER_SHFT;
	val |= itr->t_cycle_cnt;
	writel_relaxed(val, gi2c->se.base + SE_I2C_SCL_COUNTERS);
	trace_geni_i2c_bus_setup(gi2c->se.dev, gi2c->clk_freq_out,
				 itr->clk_div, itr->t_high_cnt,
				 itr->t_low_cnt, itr->t_cycle_cnt);
	return 0;
}

static void geni_i2c_err_misc(struct geni_i2c_dev *gi2c)
{
	u32 m_cmd = readl_relaxed(gi2c->se.base + SE_GENI_M_CMD0);
	u32 m_stat = readl_relaxed(gi2c->se.base + SE_GENI_M_IRQ_STATUS);
	u32 geni_s = readl_relaxed(gi2c->se.base + SE_GENI_STATUS);
	u32 geni_ios = readl_relaxed(gi2c->se.base + SE_GENI_IOS);
	u32 dma = readl_relaxed(gi2c->se.base + SE_GENI_DMA_MODE_EN);
	u32 rx_st, tx_st;

	if (dma) {
		rx_st = readl_relaxed(gi2c->se.base + SE_DMA_RX_IRQ_STAT);
		tx_st = readl_relaxed(gi2c->se.base + SE_DMA_TX_IRQ_STAT);
	} else {
		rx_st = readl_relaxed(gi2c->se.base + SE_GENI_RX_FIFO_STATUS);
		tx_st = readl_relaxed(gi2c->se.base + SE_GENI_TX_FIFO_STATUS);
	}
	dev_dbg(gi2c->se.dev, "DMA:%d tx_stat:0x%x, rx_stat:0x%x, irq-stat:0x%x\n",
		dma, tx_st, rx_st, m_stat);
	dev_dbg(gi2c->se.dev, "m_cmd:0x%x, geni_status:0x%x, geni_ios:0x%x\n",
		m_cmd, geni_s, geni_ios);
}

static void geni_i2c_err(struct geni_i2c_dev *gi2c, int err)
{
	if (!gi2c->err)
		gi2c->err = gi2c_log[err].err;
	if (gi2c->cur)
		dev_dbg(gi2c->se.dev, "len:%d, slv-addr:0x%x, RD/WR:%d\n",
			gi2c->cur->len, gi2c->cur->addr, gi2c->cur->flags);

	trace_geni_i2c_err(gi2c->se.dev, gi2c_log[err].err, gi2c_log[err].msg);

	switch (err) {
	case GENI_ABORT_DONE:
	case ADDR_NACK:
	case DATA_NACK:
	case GENI_TIMEOUT:
		dev_dbg(gi2c->se.dev, "%s\n", gi2c_log[err].msg);
		break;
	default:
		dev_err(gi2c->se.dev, "%s\n", gi2c_log[err].msg);
		geni_i2c_err_misc(gi2c);
		break;
	}
}

static void geni_i2c_check_addr_data_nack(struct geni_i2c_dev *gi2c)
{
	if (!readl_relaxed(gi2c->se.base + SE_GENI_M_GP_LENGTH))
		geni_i2c_err(gi2c, ADDR_NACK);
	else if (!(gi2c->cur->flags & I2C_M_RD))
		geni_i2c_err(gi2c, DATA_NACK);
}

static irqreturn_t geni_i2c_irq(int irq, void *dev)
{
	struct geni_i2c_dev *gi2c = dev;
	void __iomem *base = gi2c->se.base;
	int j, p;
	u32 m_stat;
	u32 rx_st;
	u32 dm_tx_st;
	u32 dm_rx_st;
	u32 dma;
	u32 val;
	struct i2c_msg *cur;

	spin_lock(&gi2c->lock);
	m_stat = readl_relaxed(base + SE_GENI_M_IRQ_STATUS);
	rx_st = readl_relaxed(base + SE_GENI_RX_FIFO_STATUS);
	dm_tx_st = readl_relaxed(base + SE_DMA_TX_IRQ_STAT);
	dm_rx_st = readl_relaxed(base + SE_DMA_RX_IRQ_STAT);
	dma = readl_relaxed(base + SE_GENI_DMA_MODE_EN);
	cur = gi2c->cur;

	trace_geni_i2c_irq(gi2c->se.dev, m_stat, rx_st, dm_tx_st, dm_rx_st);

	if (!cur ||
	    m_stat & (M_CMD_FAILURE_EN | M_CMD_ABORT_EN) ||
	    dm_rx_st & (DM_I2C_CB_ERR)) {
		if (m_stat & M_GP_IRQ_1_EN)
			geni_i2c_check_addr_data_nack(gi2c);
		if (m_stat & M_GP_IRQ_3_EN)
			geni_i2c_err(gi2c, BUS_PROTO);
		if (m_stat & M_GP_IRQ_4_EN)
			geni_i2c_err(gi2c, ARB_LOST);
		if (m_stat & M_CMD_OVERRUN_EN)
			geni_i2c_err(gi2c, GENI_OVERRUN);
		if (m_stat & M_ILLEGAL_CMD_EN)
			geni_i2c_err(gi2c, GENI_ILLEGAL_CMD);
		if (m_stat & M_CMD_ABORT_EN)
			geni_i2c_err(gi2c, GENI_ABORT_DONE);
		if (m_stat & M_GP_IRQ_0_EN)
			geni_i2c_err(gi2c, GP_IRQ0);

		/* Disable the TX Watermark interrupt to stop TX */
		if (!dma)
			writel_relaxed(0, base + SE_GENI_TX_WATERMARK_REG);
	} else if (dma) {
		dev_dbg(gi2c->se.dev, "i2c dma tx:0x%x, dma rx:0x%x\n",
			dm_tx_st, dm_rx_st);
	} else if (cur->flags & I2C_M_RD &&
		   m_stat & (M_RX_FIFO_WATERMARK_EN | M_RX_FIFO_LAST_EN)) {
		u32 rxcnt = rx_st & RX_FIFO_WC_MSK;

		for (j = 0; j < rxcnt; j++) {
			p = 0;
			val = readl_relaxed(base + SE_GENI_RX_FIFOn);
			while (gi2c->cur_rd < cur->len && p < sizeof(val)) {
				cur->buf[gi2c->cur_rd++] = val & 0xff;
				val >>= 8;
				p++;
			}
			if (gi2c->cur_rd == cur->len)
				break;
		}
	} else if (!(cur->flags & I2C_M_RD) &&
		   m_stat & M_TX_FIFO_WATERMARK_EN) {
		for (j = 0; j < gi2c->tx_wm; j++) {
			u32 temp;

			val = 0;
			p = 0;
			while (gi2c->cur_wr < cur->len && p < sizeof(val)) {
				temp = cur->buf[gi2c->cur_wr++];
				val |= temp << (p * 8);
				p++;
			}
			writel_relaxed(val, base + SE_GENI_TX_FIFOn);
			/* TX Complete, Disable the TX Watermark interrupt */
			if (gi2c->cur_wr == cur->len) {
				writel_relaxed(0, base + SE_GENI_TX_WATERMARK_REG);
				break;
			}
		}
	}

	if (m_stat)
		writel_relaxed(m_stat, base + SE_GENI_M_IRQ_CLEAR);

	if (dma && dm_tx_st)
		writel_relaxed(dm_tx_st, base + SE_DMA_TX_IRQ_CLR);
	if (dma && dm_rx_st)
		writel_relaxed(dm_rx_st, base + SE_DMA_RX_IRQ_CLR);

	/* if this is err with done-bit not set, handle that through timeout. */
	if (m_stat & M_CMD_DONE_EN ||
	    dm_tx_st & TX_DMA_DONE ||
	    dm_rx_st & RX_DMA_DONE)
		complete(&gi2c->done);
	if (m_stat & M_CMD_CANCEL_EN)
		complete(&gi2c->cancel_done);
	if (m_stat & M_CMD_ABORT_EN)
		complete(&gi2c->abort_done);
	if (dm_tx_st & TX_RESET_DONE)
		complete(&gi2c->tx_reset_done);
	if (dm_rx_st & RX_RESET_DONE)
		complete(&gi2c->rx_reset_done);

	spin_unlock(&gi2c->lock);

	return IRQ_HANDLED;
}

static void geni_i2c_abort_xfer(struct geni_i2c_dev *gi2c)
{
	unsigned long time_left = ABORT_TIMEOUT;
	unsigned long flags;

	reinit_completion(&gi2c->abort_done);

	spin_lock_irqsave(&gi2c->lock, flags);
	geni_se_abort_m_cmd(&gi2c->se);
	spin_unlock_irqrestore(&gi2c->lock, flags);

	time_left = wait_for_completion_timeout(&gi2c->abort_done, time_left);
	if (!time_left)
		dev_err(gi2c->se.dev, "Timeout abort_m_cmd\n");
}

static void geni_i2c_cancel_xfer(struct geni_i2c_dev *gi2c)
{
	unsigned long time_left = msecs_to_jiffies(CANCEL_TIMEOUT);
	unsigned long flags;

	reinit_completion(&gi2c->cancel_done);

	spin_lock_irqsave(&gi2c->lock, flags);
	if (!gi2c->err)
		geni_i2c_err(gi2c, GENI_TIMEOUT);
	gi2c->cur = NULL;
	geni_se_cancel_m_cmd(&gi2c->se);
	spin_unlock_irqrestore(&gi2c->lock, flags);

	time_left = wait_for_completion_timeout(&gi2c->cancel_done, time_left);
	if (!time_left) {
		dev_err(gi2c->se.dev, "Timeout cancel_m_cmd\n");
		geni_i2c_abort_xfer(gi2c);
	}
}

static void geni_i2c_rx_fsm_rst(struct geni_i2c_dev *gi2c)
{
	unsigned long time_left = RST_TIMEOUT;

	reinit_completion(&gi2c->rx_reset_done);
	writel_relaxed(1, gi2c->se.base + SE_DMA_RX_FSM_RST);

	time_left = wait_for_completion_timeout(&gi2c->rx_reset_done, time_left);
	if (!time_left)
		dev_err(gi2c->se.dev, "Timeout resetting RX_FSM\n");
}

static void geni_i2c_tx_fsm_rst(struct geni_i2c_dev *gi2c)
{
	unsigned long time_left = RST_TIMEOUT;

	reinit_completion(&gi2c->tx_reset_done);
	writel_relaxed(1, gi2c->se.base + SE_DMA_TX_FSM_RST);

	time_left = wait_for_completion_timeout(&gi2c->tx_reset_done, time_left);
	if (!time_left)
		dev_err(gi2c->se.dev, "Timeout resetting TX_FSM\n");
}

static void geni_i2c_rx_msg_cleanup(struct geni_i2c_dev *gi2c,
				     struct i2c_msg *cur)
{
	gi2c->cur_rd = 0;
	if (gi2c->dma_buf) {
		if (gi2c->err && gi2c->err != gi2c_log[ADDR_NACK].err)
			geni_i2c_rx_fsm_rst(gi2c);
		geni_se_rx_dma_unprep(&gi2c->se, gi2c->dma_addr, gi2c->xfer_len);
		i2c_put_dma_safe_msg_buf(gi2c->dma_buf, cur, !gi2c->err);
	}
}

static void geni_i2c_tx_msg_cleanup(struct geni_i2c_dev *gi2c,
				     struct i2c_msg *cur)
{
	gi2c->cur_wr = 0;
	if (gi2c->dma_buf) {
		if (gi2c->err && gi2c->err != gi2c_log[ADDR_NACK].err)
			geni_i2c_tx_fsm_rst(gi2c);
		geni_se_tx_dma_unprep(&gi2c->se, gi2c->dma_addr, gi2c->xfer_len);
		i2c_put_dma_safe_msg_buf(gi2c->dma_buf, cur, !gi2c->err);
	}
}

static int geni_i2c_rx_one_msg(struct geni_i2c_dev *gi2c, struct i2c_msg *msg,
				u32 m_param)
{
	dma_addr_t rx_dma = 0;
	unsigned long time_left;
	void *dma_buf;
	struct geni_se *se = &gi2c->se;
	size_t len = msg->len;
	struct i2c_msg *cur;

	dma_buf = gi2c->no_dma ? NULL : i2c_get_dma_safe_msg_buf(msg, 32);
	if (dma_buf)
		geni_se_select_mode(se, GENI_SE_DMA);
	else
		geni_se_select_mode(se, GENI_SE_FIFO);

	writel_relaxed(len, se->base + SE_I2C_RX_TRANS_LEN);
	geni_se_setup_m_cmd(se, I2C_READ, m_param);

	if (dma_buf && geni_se_rx_dma_prep(se, dma_buf, len, &rx_dma)) {
		geni_se_select_mode(se, GENI_SE_FIFO);
		i2c_put_dma_safe_msg_buf(dma_buf, msg, false);
		dma_buf = NULL;
	} else {
		gi2c->xfer_len = len;
		gi2c->dma_addr = rx_dma;
		gi2c->dma_buf = dma_buf;
	}

	cur = gi2c->cur;
	time_left = wait_for_completion_timeout(&gi2c->done, XFER_TIMEOUT);
	if (!time_left || (gi2c->err && gi2c->err != gi2c_log[ADDR_NACK].err))
		geni_i2c_cancel_xfer(gi2c);

	geni_i2c_rx_msg_cleanup(gi2c, cur);

	return gi2c->err;
}

static int geni_i2c_tx_one_msg(struct geni_i2c_dev *gi2c, struct i2c_msg *msg,
				u32 m_param)
{
	dma_addr_t tx_dma = 0;
	unsigned long time_left;
	void *dma_buf;
	struct geni_se *se = &gi2c->se;
	size_t len = msg->len;
	struct i2c_msg *cur;

	dma_buf = gi2c->no_dma ? NULL : i2c_get_dma_safe_msg_buf(msg, 32);
	if (dma_buf)
		geni_se_select_mode(se, GENI_SE_DMA);
	else
		geni_se_select_mode(se, GENI_SE_FIFO);

	writel_relaxed(len, se->base + SE_I2C_TX_TRANS_LEN);
	geni_se_setup_m_cmd(se, I2C_WRITE, m_param);

	if (dma_buf && geni_se_tx_dma_prep(se, dma_buf, len, &tx_dma)) {
		geni_se_select_mode(se, GENI_SE_FIFO);
		i2c_put_dma_safe_msg_buf(dma_buf, msg, false);
		dma_buf = NULL;
	} else {
		gi2c->xfer_len = len;
		gi2c->dma_addr = tx_dma;
		gi2c->dma_buf = dma_buf;
	}

	if (!dma_buf) /* Get FIFO IRQ */
		writel_relaxed(1, se->base + SE_GENI_TX_WATERMARK_REG);

	cur = gi2c->cur;
	time_left = wait_for_completion_timeout(&gi2c->done, XFER_TIMEOUT);
	if (!time_left || (gi2c->err && gi2c->err != gi2c_log[ADDR_NACK].err))
		geni_i2c_cancel_xfer(gi2c);

	geni_i2c_tx_msg_cleanup(gi2c, cur);

	return gi2c->err;
}

static void i2c_gpi_cb_result(void *cb, const struct dmaengine_result *result)
{
	struct geni_i2c_dev *gi2c = cb;
	struct geni_i2c_gpi_multi_desc_xfer *tx_multi_xfer;

	if (result->result != DMA_TRANS_NOERROR) {
		dev_err(gi2c->se.dev, "DMA txn failed:%d\n", result->result);
		gi2c->err = -EIO;
	} else if (result->residue) {
		dev_dbg(gi2c->se.dev, "DMA xfer has pending: %d\n", result->residue);
	}

	if (gi2c->is_tx_multi_desc_xfer) {
		tx_multi_xfer = &gi2c->i2c_multi_desc_config;
		tx_multi_xfer->irq_cnt++;
	}

	complete(&gi2c->done);
}

/*
 * The GSI can use transfer TREs it fetched from the ring before they were
 * rewritten, so it may read or write the buffer of an earlier transfer.
 * With per-transfer DMA mappings that buffer is no longer mapped and the
 * access is an SMMU fault that hangs the system (the downstream kernel maps
 * these buffers with "fastmap", which leaves them in place for a while).
 * Messages that fit use slots of a buffer that stays mapped instead.
 */
#define GPI_BOUNCE_SLOTS	16
#define GPI_BOUNCE_SLOT_SIZE	256

static bool geni_i2c_gpi_is_bounce(struct geni_i2c_dev *gi2c, void *buf)
{
	return gi2c->gpi_bounce && buf >= gi2c->gpi_bounce &&
	       buf < gi2c->gpi_bounce + GPI_BOUNCE_SLOTS * GPI_BOUNCE_SLOT_SIZE;
}

static void geni_i2c_gpi_unmap(struct geni_i2c_dev *gi2c, struct i2c_msg *msg,
			       void *tx_buf, dma_addr_t tx_addr,
			       void *rx_buf, dma_addr_t rx_addr)
{
	if (tx_buf && !geni_i2c_gpi_is_bounce(gi2c, tx_buf)) {
		dma_unmap_single(gi2c->se.dev->parent, tx_addr, msg->len, DMA_TO_DEVICE);
		i2c_put_dma_safe_msg_buf(tx_buf, msg, !gi2c->err);
	}

	if (rx_buf && geni_i2c_gpi_is_bounce(gi2c, rx_buf)) {
		if (!gi2c->err)
			memcpy(msg->buf, rx_buf, msg->len);
	} else if (rx_buf) {
		dma_unmap_single(gi2c->se.dev->parent, rx_addr, msg->len, DMA_FROM_DEVICE);
		i2c_put_dma_safe_msg_buf(rx_buf, msg, !gi2c->err);
	}
}

/**
 * geni_i2c_gpi_multi_desc_unmap() - Unmaps DMA buffers post multi message TX transfers
 * @gi2c: I2C dev handle
 * @msgs: Array of I2C  messages
 * @peripheral: Pointer to gpi_i2c_config
 */
static void geni_i2c_gpi_multi_desc_unmap(struct geni_i2c_dev *gi2c, struct i2c_msg msgs[],
					  struct gpi_i2c_config *peripheral)
{
	u32 msg_xfer_cnt, wr_idx = 0;
	struct geni_i2c_gpi_multi_desc_xfer *tx_multi_xfer = &gi2c->i2c_multi_desc_config;

	msg_xfer_cnt = gi2c->err ? tx_multi_xfer->msg_idx_cnt : tx_multi_xfer->irq_cnt;

	/* Unmap the processed DMA buffers based on the received interrupt count */
	for (; tx_multi_xfer->unmap_msg_cnt < msg_xfer_cnt; tx_multi_xfer->unmap_msg_cnt++) {
		wr_idx = tx_multi_xfer->unmap_msg_cnt;
		geni_i2c_gpi_unmap(gi2c, &msgs[wr_idx],
				   tx_multi_xfer->dma_buf[wr_idx],
				   tx_multi_xfer->dma_addr[wr_idx],
				   NULL, 0);

		if (tx_multi_xfer->unmap_msg_cnt == gi2c->num_msgs - 1) {
			kfree(tx_multi_xfer->dma_buf);
			kfree(tx_multi_xfer->dma_addr);
			break;
		}
	}
}

/**
 * geni_i2c_gpi_multi_xfer_timeout_handler() - Handles multi message transfer timeout
 * @dev: Pointer to the corresponding dev node
 * @multi_xfer: Pointer to the geni_i2c_gpi_multi_desc_xfer
 * @transfer_timeout_msecs: Timeout value in milliseconds
 * @transfer_comp: Completion object of the transfer
 *
 * This function waits for the completion of each processed transfer messages
 * based on the interrupts generated upon transfer completion.
 *
 * Return: On success returns 0, -ETIMEDOUT on timeout.
 */
static int geni_i2c_gpi_multi_xfer_timeout_handler(struct device *dev,
						   struct geni_i2c_gpi_multi_desc_xfer *multi_xfer,
						   u32 transfer_timeout_msecs,
						   struct completion *transfer_comp)
{
	int i;
	u32 time_left;

	for (i = 0; i < multi_xfer->msg_idx_cnt - 1; i++) {
		reinit_completion(transfer_comp);

		if (multi_xfer->msg_idx_cnt != multi_xfer->irq_cnt) {
			time_left = wait_for_completion_timeout(transfer_comp,
								transfer_timeout_msecs);
			if (!time_left) {
				dev_err(dev, "%s: Transfer timeout\n", __func__);
				return -ETIMEDOUT;
			}
		}
	}
	return 0;
}

static int geni_i2c_gpi(struct geni_i2c_dev *gi2c, struct i2c_msg msgs[],
			struct dma_slave_config *config, dma_addr_t *dma_addr_p,
			void **buf, unsigned int op, struct dma_chan *dma_chan)
{
	struct gpi_i2c_config *peripheral;
	unsigned int flags;
	void *dma_buf = NULL;
	dma_addr_t addr = 0;
	enum dma_data_direction map_dirn;
	enum dma_transfer_direction dma_dirn;
	struct dma_async_tx_descriptor *desc;
	int ret;
	struct geni_i2c_gpi_multi_desc_xfer *gi2c_gpi_xfer;
	dma_cookie_t cookie;
	u32 msg_idx;

	peripheral = config->peripheral_config;
	gi2c_gpi_xfer = &gi2c->i2c_multi_desc_config;
	msg_idx = gi2c_gpi_xfer->msg_idx_cnt;

	/*
	 * Skip TX DMA mapping for a read message (I2C_M_RD) to avoid
	 * programming an extra TX DMA TRE that would cause an unintended
	 * write cycle on the I2C bus before the actual read operation.
	 */
	if (op == I2C_WRITE && msgs[msg_idx].flags & I2C_M_RD) {
		peripheral->multi_msg = true;
		goto skip_tx_dma_map;
	}

	if (op == I2C_WRITE)
		map_dirn = DMA_TO_DEVICE;
	else
		map_dirn = DMA_FROM_DEVICE;

	if (gi2c->gpi_bounce && msg_idx < GPI_BOUNCE_SLOTS &&
	    msgs[msg_idx].len <= GPI_BOUNCE_SLOT_SIZE) {
		dma_buf = gi2c->gpi_bounce + msg_idx * GPI_BOUNCE_SLOT_SIZE;
		addr = gi2c->gpi_bounce_dma + msg_idx * GPI_BOUNCE_SLOT_SIZE;
		if (op == I2C_WRITE)
			memcpy(dma_buf, msgs[msg_idx].buf, msgs[msg_idx].len);
		goto skip_tx_dma_map;
	}

	dma_buf = i2c_get_dma_safe_msg_buf(&msgs[msg_idx], 1);
	if (!dma_buf) {
		ret = -ENOMEM;
		goto out;
	}

	addr = dma_map_single(gi2c->se.dev->parent, dma_buf,
			      msgs[msg_idx].len, map_dirn);
	if (dma_mapping_error(gi2c->se.dev->parent, addr)) {
		i2c_put_dma_safe_msg_buf(dma_buf, &msgs[msg_idx], false);
		ret = -ENOMEM;
		goto out;
	}

skip_tx_dma_map:
	if (gi2c->is_tx_multi_desc_xfer) {
		flags = DMA_CTRL_ACK;

		/* BEI bit to be cleared for last TRE */
		if (msg_idx == gi2c->num_msgs - 1)
			flags |= DMA_PREP_INTERRUPT;
	} else {
		flags = DMA_PREP_INTERRUPT | DMA_CTRL_ACK;
	}

	/* set the length as message for rx txn */
	peripheral->rx_len = msgs[msg_idx].len;
	peripheral->op = op;

	ret = dmaengine_slave_config(dma_chan, config);
	if (ret) {
		dev_err(gi2c->se.dev, "dma config error: %d for op:%d\n", ret, op);
		goto err_config;
	}

	peripheral->set_config = 0;
	peripheral->multi_msg = true;

	if (op == I2C_WRITE)
		dma_dirn = DMA_MEM_TO_DEV;
	else
		dma_dirn = DMA_DEV_TO_MEM;

	desc = dmaengine_prep_slave_single(dma_chan, addr, msgs[msg_idx].len,
					   dma_dirn, flags);
	if (!desc && !(flags & DMA_PREP_INTERRUPT)) {
		/* Retry with interrupt if not enough TREs */
		flags |= DMA_PREP_INTERRUPT;
		desc = dmaengine_prep_slave_single(dma_chan, addr, msgs[msg_idx].len,
						   dma_dirn, flags);
	}

	if (!desc) {
		dev_err(gi2c->se.dev, "prep_slave_sg failed\n");
		ret = -EIO;
		goto err_config;
	}

	desc->callback_result = i2c_gpi_cb_result;
	desc->callback_param = gi2c;

	if (!((msgs[msg_idx].flags & I2C_M_RD) && op == I2C_WRITE))
		gi2c_gpi_xfer->msg_idx_cnt++;

	cookie = dmaengine_submit(desc);
	if (dma_submit_error(cookie)) {
		dev_err(gi2c->se.dev,
			"%s: dmaengine_submit failed (%d)\n", __func__, cookie);
		ret = -EINVAL;
		goto err_config;
	}

	if (gi2c->is_tx_multi_desc_xfer) {
		gi2c_gpi_xfer->dma_buf[msg_idx] = dma_buf;
		gi2c_gpi_xfer->dma_addr[msg_idx] = addr;

		dma_async_issue_pending(gi2c->tx_c);

		if ((msg_idx == (gi2c->num_msgs - 1)) || flags & DMA_PREP_INTERRUPT) {
			ret = geni_i2c_gpi_multi_xfer_timeout_handler(gi2c->se.dev, gi2c_gpi_xfer,
								      XFER_TIMEOUT, &gi2c->done);
			if (ret) {
				dev_err(gi2c->se.dev,
					"I2C multi write msg transfer timeout: %d\n",
					ret);
				gi2c->err = ret;
				return ret;
			}
		}
	} else {
		/* Non multi descriptor message transfer */
		*buf = dma_buf;
		*dma_addr_p = addr;
	}
	return 0;

err_config:
	/* Avoid DMA unmap as the write operation skipped DMA mapping */
	if (dma_buf && !geni_i2c_gpi_is_bounce(gi2c, dma_buf)) {
		dma_unmap_single(gi2c->se.dev->parent, addr,
				 msgs[msg_idx].len, map_dirn);
		i2c_put_dma_safe_msg_buf(dma_buf, &msgs[msg_idx], false);
	}

out:
	gi2c->err = ret;
	return ret;
}

/*
 * The GSI can stall a transfer, which only a channel reset recovers: give
 * up after ten times the time on the wire and at least 50 ms, not a second.
 */
static unsigned long geni_i2c_gpi_timeout(struct geni_i2c_dev *gi2c,
					  struct i2c_msg *msg)
{
	unsigned int us = (msg->len + 1) * 9 * 10 *
			  DIV_ROUND_UP(USEC_PER_SEC, gi2c->clk_freq_out);

	return usecs_to_jiffies(us + 50 * USEC_PER_MSEC);
}

/* State of the serial engine, which the GSI drives in GPI mode */
static void geni_i2c_dump_se(struct geni_i2c_dev *gi2c, const char *when)
{
	void __iomem *base = gi2c->se.base;

	dev_err(gi2c->se.dev,
		"SE %s: status %08x m_irq %08x s_irq %08x ios %08x m_cmd0 %08x gp_len %08x gsi_ev %08x m_en %08x s_en %08x\n",
		when, readl(base + SE_GENI_STATUS),
		readl(base + SE_GENI_M_IRQ_STATUS),
		readl(base + SE_GENI_S_IRQ_STATUS), readl(base + SE_GENI_IOS),
		readl(base + SE_GENI_M_CMD0), readl(base + SE_GENI_M_GP_LENGTH),
		readl(base + SE_GSI_EVENT_EN), readl(base + SE_GENI_M_IRQ_EN),
		readl(base + SE_GENI_S_IRQ_EN));
}

static int geni_i2c_gpi_xfer(struct geni_i2c_dev *gi2c, struct i2c_msg msgs[], int num)
{
	struct dma_slave_config config = {};
	struct gpi_i2c_config peripheral = {};
	int i, ret = 0;
	unsigned long time_left;
	dma_addr_t tx_addr, rx_addr;
	void *tx_buf = NULL, *rx_buf = NULL;
	struct geni_i2c_gpi_multi_desc_xfer *tx_multi_xfer;
	const struct geni_i2c_clk_fld *itr = gi2c->clk_fld;

	if (gi2c->gpi_dead)
		return -EIO;

	if (gi2c->gpi_dump_next) {
		geni_i2c_dump_se(gi2c, "after recovery");
		gi2c->gpi_dump_next = false;
	}

	config.peripheral_config = &peripheral;
	config.peripheral_size = sizeof(peripheral);

	peripheral.pack_enable = I2C_PACK_TX | I2C_PACK_RX;
	peripheral.cycle_count = itr->t_cycle_cnt;
	peripheral.high_count = itr->t_high_cnt;
	peripheral.low_count = itr->t_low_cnt;
	peripheral.clk_div = itr->clk_div;
	/*
	 * Start every transfer with the CONFIG0 TRE. On SM6115, without it,
	 * the GSI occasionally misses the end of a write to a target other
	 * than the previous transfer's: the serial engine completes the write
	 * and holds SCL low, waiting for the read GO TRE that the GSI never
	 * issues, until the transfer times out.
	 */
	peripheral.set_config = 1;
	peripheral.multi_msg = false;

	trace_geni_i2c_bus_setup(gi2c->se.dev, gi2c->clk_freq_out,
				 itr->clk_div, itr->t_high_cnt,
				 itr->t_low_cnt, itr->t_cycle_cnt);

	gi2c->num_msgs = num;
	gi2c->is_tx_multi_desc_xfer = false;

	tx_multi_xfer = &gi2c->i2c_multi_desc_config;
	memset(tx_multi_xfer, 0, sizeof(struct geni_i2c_gpi_multi_desc_xfer));

	/*
	 * If number of write messages are two and higher then
	 * configure hardware for multi descriptor transfers with BEI.
	 */
	if (num >= QCOM_I2C_MIN_NUM_OF_MSGS_MULTI_DESC) {
		gi2c->is_tx_multi_desc_xfer = true;
		for (i = 0; i < num; i++) {
			if (msgs[i].flags & I2C_M_RD) {
				/*
				 * Multi descriptor transfer with BEI
				 * support is enabled for write transfers.
				 * TODO: Add BEI optimization support for
				 * read transfers later.
				 */
				gi2c->is_tx_multi_desc_xfer = false;
				break;
			}
		}
	}

	if (gi2c->is_tx_multi_desc_xfer) {
		tx_multi_xfer->dma_buf = kcalloc(num, sizeof(void *), GFP_KERNEL);
		tx_multi_xfer->dma_addr = kzalloc_objs(dma_addr_t, num);
		if (!tx_multi_xfer->dma_buf || !tx_multi_xfer->dma_addr) {
			ret = -ENOMEM;
			goto err;
		}
	}

	for (i = 0; i < num; i++) {
		gi2c->cur = &msgs[i];
		gi2c->err = 0;
		reinit_completion(&gi2c->done);
		/* buffers of this message only: a read leaves no TX buffer */
		tx_buf = NULL;
		rx_buf = NULL;
		dev_dbg(gi2c->se.dev, "msg[%d].len:%d\n", i, gi2c->cur->len);

		peripheral.stretch = 0;
		if (i < num - 1)
			peripheral.stretch = 1;

		peripheral.addr = msgs[i].addr;
		if (i > 0 && (!(msgs[i].flags & I2C_M_RD)))
			peripheral.multi_msg = false;

		ret =  geni_i2c_gpi(gi2c, msgs, &config,
				    &tx_addr, &tx_buf, I2C_WRITE, gi2c->tx_c);
		if (ret)
			goto err;

		if (msgs[i].flags & I2C_M_RD) {
			ret =  geni_i2c_gpi(gi2c, msgs, &config,
					    &rx_addr, &rx_buf, I2C_READ, gi2c->rx_c);
			if (ret)
				goto err;

			dma_async_issue_pending(gi2c->rx_c);
		}

		if (!gi2c->is_tx_multi_desc_xfer) {
			dma_async_issue_pending(gi2c->tx_c);
			time_left = wait_for_completion_timeout(&gi2c->done,
								geni_i2c_gpi_timeout(gi2c, &msgs[i]));
			if (!time_left) {
				dev_err(gi2c->se.dev, "%s:I2C timeout: msg %d/%d addr 0x%02x flags 0x%04x len %u\n",
					__func__, i, num, msgs[i].addr, msgs[i].flags, msgs[i].len);
				geni_i2c_dump_se(gi2c, "at timeout");
				gi2c->err = -ETIMEDOUT;
			}
		}

		if (gi2c->err) {
			ret = gi2c->err;
			goto err;
		}

		if (!gi2c->is_tx_multi_desc_xfer)
			geni_i2c_gpi_unmap(gi2c, &msgs[i], tx_buf, tx_addr, rx_buf, rx_addr);
		else if (tx_multi_xfer->unmap_msg_cnt != tx_multi_xfer->irq_cnt)
			geni_i2c_gpi_multi_desc_unmap(gi2c, msgs, &peripheral);
	}

	return num;

err:
	dev_err(gi2c->se.dev, "GPI transfer failed: %d\n", ret);
	gi2c->gpi_dump_next = true;
	/*
	 * Terminating either channel resets both. If that fails the DMA may
	 * still read or write this transfer's buffers: keep them mapped (leak
	 * them) and stop using the DMA, rather than let it hit unmapped memory.
	 */
	if (dmaengine_terminate_sync(gi2c->rx_c) ||
	    dmaengine_terminate_sync(gi2c->tx_c)) {
		dev_err(gi2c->se.dev,
			"GPI DMA did not recover: disabling transfers on this bus\n");
		gi2c->gpi_dead = true;
		return ret;
	}
	if (gi2c->is_tx_multi_desc_xfer)
		geni_i2c_gpi_multi_desc_unmap(gi2c, msgs, &peripheral);
	else
		geni_i2c_gpi_unmap(gi2c, &msgs[i], tx_buf, tx_addr, rx_buf, rx_addr);

	return ret;
}

static int geni_i2c_fifo_xfer(struct geni_i2c_dev *gi2c,
			      struct i2c_msg msgs[], int num)
{
	int i, ret = 0;

	for (i = 0; i < num; i++) {
		u32 m_param = i < (num - 1) ? STOP_STRETCH : 0;

		m_param |= ((msgs[i].addr << SLV_ADDR_SHFT) & SLV_ADDR_MSK);

		gi2c->cur = &msgs[i];
		gi2c->err = 0;
		reinit_completion(&gi2c->done);
		if (msgs[i].flags & I2C_M_RD)
			ret = geni_i2c_rx_one_msg(gi2c, &msgs[i], m_param);
		else
			ret = geni_i2c_tx_one_msg(gi2c, &msgs[i], m_param);

		if (ret)
			return ret;
	}

	return num;
}

/*
 * A target that stops in the middle of a byte holds SDA low until it gets
 * the rest of its clocks: every transfer then fails with arbitration lost,
 * and the serial engine can not clock the bus out of it on its own.
 */
static void geni_i2c_recover(struct geni_i2c_dev *gi2c)
{
	struct i2c_bus_recovery_info *bri = &gi2c->rinfo;
	int scl = -1, sda = -1;
	int ret;

	/* With the pins taken from the serial engine, who holds the bus? */
	if (bri->pinctrl && !pinctrl_select_state(bri->pinctrl, bri->pins_gpio)) {
		udelay(5);
		scl = gpiod_get_value_cansleep(bri->scl_gpiod);
		if (bri->sda_gpiod)
			sda = gpiod_get_value_cansleep(bri->sda_gpiod);
		pinctrl_select_state(bri->pinctrl, bri->pins_default);
	}

	ret = i2c_recover_bus(&gi2c->adap);
	dev_warn(gi2c->se.dev,
		 "bus recovery: %d (SCL %d, SDA %d with the pins released)\n",
		 ret, scl, sda);
}

static int geni_i2c_xfer_msgs(struct geni_i2c_dev *gi2c,
			      struct i2c_msg msgs[], int num)
{
	if (gi2c->gpi_mode)
		return geni_i2c_gpi_xfer(gi2c, msgs, num);

	return geni_i2c_fifo_xfer(gi2c, msgs, num);
}

static int geni_i2c_xfer(struct i2c_adapter *adap,
			 struct i2c_msg msgs[],
			 int num)
{
	struct geni_i2c_dev *gi2c = i2c_get_adapdata(adap);
	int ret;

	ret = pm_runtime_get_sync(gi2c->se.dev);
	if (ret < 0) {
		dev_err(gi2c->se.dev, "error turning SE resources:%d\n", ret);
		pm_runtime_put_noidle(gi2c->se.dev);
		/* Set device in suspended since resume failed */
		pm_runtime_set_suspended(gi2c->se.dev);
		return ret;
	}

	ret = gi2c->dev_data->set_rate(&gi2c->se, gi2c->clk_freq_out);
	if (ret)
		goto out_pm;

	ret = geni_i2c_xfer_msgs(gi2c, msgs, num);
	if (ret == -EAGAIN && adap->bus_recovery_info) {
		geni_i2c_recover(gi2c);
		gi2c->err = 0;
		ret = geni_i2c_xfer_msgs(gi2c, msgs, num);
	}

out_pm:
	pm_runtime_put_autosuspend(gi2c->se.dev);
	gi2c->cur = NULL;
	gi2c->err = 0;
	return ret;
}

static u32 geni_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | (I2C_FUNC_SMBUS_EMUL & ~I2C_FUNC_SMBUS_QUICK);
}

static const struct i2c_algorithm geni_i2c_algo = {
	.xfer = geni_i2c_xfer,
	.functionality = geni_i2c_func,
};

static void release_gpi_dma(struct geni_i2c_dev *gi2c)
{
	if (gi2c->gpi_bounce)
		dma_free_coherent(gi2c->se.dev->parent,
				  GPI_BOUNCE_SLOTS * GPI_BOUNCE_SLOT_SIZE,
				  gi2c->gpi_bounce, gi2c->gpi_bounce_dma);
	gi2c->gpi_bounce = NULL;

	if (gi2c->rx_c)
		dma_release_channel(gi2c->rx_c);

	if (gi2c->tx_c)
		dma_release_channel(gi2c->tx_c);
}

static int setup_gpi_dma(struct geni_i2c_dev *gi2c)
{
	int ret;

	geni_se_select_mode(&gi2c->se, GENI_GPI_DMA);
	gi2c->tx_c = dma_request_chan(gi2c->se.dev, "tx");
	if (IS_ERR(gi2c->tx_c)) {
		ret = dev_err_probe(gi2c->se.dev, PTR_ERR(gi2c->tx_c),
				    "Failed to get tx DMA ch\n");
		goto err_tx;
	}

	gi2c->rx_c = dma_request_chan(gi2c->se.dev, "rx");
	if (IS_ERR(gi2c->rx_c)) {
		ret = dev_err_probe(gi2c->se.dev, PTR_ERR(gi2c->rx_c),
				    "Failed to get rx DMA ch\n");
		goto err_rx;
	}

	gi2c->gpi_bounce = dma_alloc_coherent(gi2c->se.dev->parent,
					      GPI_BOUNCE_SLOTS * GPI_BOUNCE_SLOT_SIZE,
					      &gi2c->gpi_bounce_dma, GFP_KERNEL);
	if (!gi2c->gpi_bounce)
		dev_warn(gi2c->se.dev, "no persistent GPI buffer, mapping every transfer\n");

	dev_dbg(gi2c->se.dev, "Grabbed GPI dma channels\n");
	return 0;

err_rx:
	dma_release_channel(gi2c->tx_c);
err_tx:
	return ret;
}

static int geni_i2c_init(struct geni_i2c_dev *gi2c)
{
	u32 proto, tx_depth;
	bool fifo_disable;
	int ret;

	ret = pm_runtime_resume_and_get(gi2c->se.dev);
	if (ret < 0) {
		dev_err(gi2c->se.dev, "error turning on device :%d\n", ret);
		return ret;
	}

	proto = geni_se_read_proto(&gi2c->se);
	if (proto == GENI_SE_INVALID_PROTO) {
		ret = geni_load_se_firmware(&gi2c->se, GENI_SE_I2C);
		if (ret) {
			dev_err_probe(gi2c->se.dev, ret, "i2c firmware load failed ret: %d\n", ret);
			goto err;
		}
	} else if (proto != GENI_SE_I2C) {
		ret = dev_err_probe(gi2c->se.dev, -ENXIO, "Invalid proto %d\n", proto);
		goto err;
	}

	if (gi2c->dev_data->no_dma_support) {
		fifo_disable = false;
		gi2c->no_dma = true;
	} else {
		fifo_disable = readl_relaxed(gi2c->se.base + GENI_IF_DISABLE_RO) & FIFO_IF_DISABLE;
	}

	if (fifo_disable) {
		/* FIFO is disabled, so we can only use GPI DMA */
		gi2c->gpi_mode = true;
		ret = setup_gpi_dma(gi2c);
		if (ret)
			goto err;

		dev_dbg(gi2c->se.dev, "Using GPI DMA mode for I2C\n");
	} else {
		gi2c->gpi_mode = false;
		tx_depth = geni_se_get_tx_fifo_depth(&gi2c->se);

		/* I2C Master Hub Serial Elements doesn't have the HW_PARAM_0 register */
		if (!tx_depth && gi2c->se.core_clk)
			tx_depth = gi2c->dev_data->tx_fifo_depth;

		if (!tx_depth) {
			ret = dev_err_probe(gi2c->se.dev, -EINVAL,
					    "Invalid TX FIFO depth\n");
			goto err;
		}

		gi2c->tx_wm = tx_depth - 1;
		geni_se_init(&gi2c->se, gi2c->tx_wm, tx_depth);
		geni_se_config_packing(&gi2c->se, BITS_PER_BYTE,
				       PACKING_BYTES_PW, true, true, true);

		dev_dbg(gi2c->se.dev, "i2c fifo/se-dma mode. fifo depth:%d\n", tx_depth);
	}

err:
	pm_runtime_put(gi2c->se.dev);
	return ret;
}

static int geni_i2c_resources_init(struct geni_se *se)
{
	struct geni_i2c_dev *gi2c = dev_get_drvdata(se->dev);
	int ret;

	ret = geni_se_resources_init(&gi2c->se);
	if (ret)
		return ret;

	ret = geni_i2c_clk_map_idx(gi2c);
	if (ret)
		return ret;

	return geni_icc_set_bw_ab(&gi2c->se, GENI_DEFAULT_BW, GENI_DEFAULT_BW,
				  Bps_to_icc(gi2c->clk_freq_out));
}

static int geni_i2c_probe(struct platform_device *pdev)
{
	struct geni_i2c_dev *gi2c;
	int ret;
	struct device *dev = &pdev->dev;

	gi2c = devm_kzalloc(dev, sizeof(*gi2c), GFP_KERNEL);
	if (!gi2c)
		return -ENOMEM;

	gi2c->se.dev = dev;
	gi2c->se.wrapper = dev_get_drvdata(dev->parent);
	gi2c->se.base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gi2c->se.base))
		return PTR_ERR(gi2c->se.base);

	gi2c->dev_data = device_get_match_data(&pdev->dev);
	if (!gi2c->dev_data)
		return -EINVAL;

	ret = device_property_read_u32(dev, "clock-frequency",
				       &gi2c->clk_freq_out);
	if (ret) {
		dev_info(dev, "Bus frequency not specified, default to 100kHz.\n");
		gi2c->clk_freq_out = I2C_MAX_STANDARD_MODE_FREQ;
	}

	if (has_acpi_companion(dev))
		ACPI_COMPANION_SET(&gi2c->adap.dev, ACPI_COMPANION(dev));

	gi2c->irq = platform_get_irq(pdev, 0);
	if (gi2c->irq < 0)
		return gi2c->irq;

	gi2c->adap.algo = &geni_i2c_algo;
	init_completion(&gi2c->done);
	init_completion(&gi2c->abort_done);
	init_completion(&gi2c->cancel_done);
	init_completion(&gi2c->tx_reset_done);
	init_completion(&gi2c->rx_reset_done);
	spin_lock_init(&gi2c->lock);
	platform_set_drvdata(pdev, gi2c);

	ret = gi2c->dev_data->resources_init(&gi2c->se);
	if (ret)
		return ret;

	/*
	 * Bandwidth votes limited to the active set cost nothing while the
	 * application processors sleep: keep them across runtime suspend, so
	 * that resuming does not wait for three round trips to the RPM (about
	 * 16 ms on SM6115). Devices that report events, like an HID keyboard,
	 * expect their report to be read promptly after they raise the
	 * interrupt.
	 */
	gi2c->icc_kept = gi2c->dev_data->power_on == geni_se_resources_activate &&
			 geni_icc_active_only(&gi2c->se);

	/* Keep interrupts disabled initially to allow for low-power modes */
	ret = devm_request_irq(dev, gi2c->irq, geni_i2c_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), gi2c);
	if (ret)
		return ret;

	i2c_set_adapdata(&gi2c->adap, gi2c);
	gi2c->adap.dev.parent = dev;
	gi2c->adap.dev.of_node = dev->of_node;
	strscpy(gi2c->adap.name, "Geni-I2C", sizeof(gi2c->adap.name));

	pm_runtime_set_suspended(dev);
	pm_runtime_set_autosuspend_delay(dev, I2C_AUTO_SUSPEND_DELAY);
	pm_runtime_use_autosuspend(dev);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = geni_i2c_init(gi2c);
	if (ret < 0)
		return ret;

	/* Bus recovery needs the pins as GPIOs: see geni_i2c_recover() */
	if (device_property_present(dev, "scl-gpios")) {
		gi2c->rinfo.recover_bus = i2c_generic_scl_recovery;
		gi2c->adap.bus_recovery_info = &gi2c->rinfo;
	}

	ret = i2c_add_adapter(&gi2c->adap);
	if (ret) {
		release_gpi_dma(gi2c);
		return dev_err_probe(dev, ret, "Error adding i2c adapter\n");
	}

	dev_dbg(dev, "Geni-I2C adaptor successfully added\n");

	return 0;
}

static void geni_i2c_remove(struct platform_device *pdev)
{
	struct geni_i2c_dev *gi2c = platform_get_drvdata(pdev);

	i2c_del_adapter(&gi2c->adap);
	release_gpi_dma(gi2c);
	if (cpu_latency_qos_request_active(&gi2c->pm_qos))
		cpu_latency_qos_remove_request(&gi2c->pm_qos);
}

static void geni_i2c_shutdown(struct platform_device *pdev)
{
	struct geni_i2c_dev *gi2c = platform_get_drvdata(pdev);

	/* Make client i2c transfers start failing */
	i2c_mark_adapter_suspended(&gi2c->adap);
}

/*
 * While the controller is in use, keep the CPUs out of the idle states that
 * take longer to leave than a transfer takes on the wire: on SM6115 leaving
 * the power collapse takes about 700 us, and waiting for the completion
 * interrupt in it made each transfer last several times longer. Resuming
 * waits for the RPM to acknowledge the bandwidth votes, so the request
 * starts before powering on.
 *
 * The request also keeps the application processors from sleeping as a
 * whole while the controller is powered, which is what makes it safe to
 * vote for bandwidth in the active set only (see geni_i2c_probe()).
 */
#define GENI_I2C_CPU_LATENCY_US		100

static int __maybe_unused geni_i2c_runtime_suspend(struct device *dev)
{
	int ret = 0;
	struct geni_i2c_dev *gi2c = dev_get_drvdata(dev);

	disable_irq(gi2c->irq);

	if (gi2c->icc_kept)
		ret = geni_se_resources_off(&gi2c->se);
	else if (gi2c->dev_data->power_off)
		ret = gi2c->dev_data->power_off(&gi2c->se);
	if (ret) {
		enable_irq(gi2c->irq);
		return ret;
	}

	if (cpu_latency_qos_request_active(&gi2c->pm_qos))
		cpu_latency_qos_remove_request(&gi2c->pm_qos);

	return 0;
}

static int __maybe_unused geni_i2c_runtime_resume(struct device *dev)
{
	int ret = 0;
	struct geni_i2c_dev *gi2c = dev_get_drvdata(dev);

	cpu_latency_qos_add_request(&gi2c->pm_qos, GENI_I2C_CPU_LATENCY_US);

	if (gi2c->icc_kept)
		ret = geni_se_resources_on(&gi2c->se);
	else if (gi2c->dev_data->power_on)
		ret = gi2c->dev_data->power_on(&gi2c->se);
	if (ret) {
		cpu_latency_qos_remove_request(&gi2c->pm_qos);
		return ret;
	}

	enable_irq(gi2c->irq);

	return 0;
}

static int __maybe_unused geni_i2c_suspend_noirq(struct device *dev)
{
	struct geni_i2c_dev *gi2c = dev_get_drvdata(dev);
	int ret;

	i2c_mark_adapter_suspended(&gi2c->adap);

	ret = pm_runtime_force_suspend(dev);
	if (ret)
		i2c_mark_adapter_resumed(&gi2c->adap);

	return ret;
}

static int __maybe_unused geni_i2c_resume_noirq(struct device *dev)
{
	struct geni_i2c_dev *gi2c = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;

	i2c_mark_adapter_resumed(&gi2c->adap);
	return 0;
}

static const struct dev_pm_ops geni_i2c_pm_ops = {
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(geni_i2c_suspend_noirq, geni_i2c_resume_noirq)
	SET_RUNTIME_PM_OPS(geni_i2c_runtime_suspend, geni_i2c_runtime_resume,
									NULL)
};

static const struct geni_i2c_desc geni_i2c = {
	.resources_init = geni_i2c_resources_init,
	.set_rate = qcom_geni_i2c_conf,
	.power_on = geni_se_resources_activate,
	.power_off = geni_se_resources_deactivate,
};

static const struct geni_i2c_desc i2c_master_hub = {
	.no_dma_support = true,
	.tx_fifo_depth = 16,
	.resources_init = geni_i2c_resources_init,
	.set_rate = qcom_geni_i2c_conf,
	.power_on = geni_se_resources_activate,
	.power_off = geni_se_resources_deactivate,
};

static const struct geni_i2c_desc sa8255p_geni_i2c = {
	.resources_init = geni_se_domain_attach,
	.set_rate = geni_se_set_perf_opp,
};

#ifdef CONFIG_ACPI
static const struct acpi_device_id geni_i2c_acpi_match[] = {
	{ "QCOM0220", (kernel_ulong_t)&geni_i2c},
	{ "QCOM0411", (kernel_ulong_t)&geni_i2c},
	{ }
};
MODULE_DEVICE_TABLE(acpi, geni_i2c_acpi_match);
#endif

static const struct of_device_id geni_i2c_dt_match[] = {
	{ .compatible = "qcom,geni-i2c", .data = &geni_i2c },
	{ .compatible = "qcom,geni-i2c-master-hub", .data = &i2c_master_hub },
	{ .compatible = "qcom,sa8255p-geni-i2c", .data = &sa8255p_geni_i2c },
	{}
};
MODULE_DEVICE_TABLE(of, geni_i2c_dt_match);

static struct platform_driver geni_i2c_driver = {
	.probe  = geni_i2c_probe,
	.remove = geni_i2c_remove,
	.shutdown = geni_i2c_shutdown,
	.driver = {
		.name = "geni_i2c",
		.pm = &geni_i2c_pm_ops,
		.of_match_table = geni_i2c_dt_match,
		.acpi_match_table = ACPI_PTR(geni_i2c_acpi_match),
	},
};

module_platform_driver(geni_i2c_driver);

MODULE_DESCRIPTION("I2C Controller Driver for GENI based QUP cores");
MODULE_LICENSE("GPL v2");
