// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-340-stats.c
 *
 * Qualcomm MSM Camera Subsystem - TFE (VFE 340) statistics
 *
 * A META_CAPTURE video node per TFE returns the statistics of each frame of
 * the pixel path (V4L2_META_FMT_QCOM_ISP_STATS, &struct camss_stats_tfe):
 * the Bayer histogram (BHist), the exposure and white balance Bayer grids
 * (AEC BG, AWB BG), the focus statistics (BF) and the fine Bayer grid of the
 * tintless correction (TL BG). The write engines of the modules store them right
 * into the buffer, at the offsets of their sections; the driver fills the
 * header when both groups of statistics of the frame are done.
 */

#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <uapi/linux/qcom-camss-config.h>

#include "camss.h"
#include "camss-vfe.h"

/* Bayer histogram (CLC_STATS_BHIST) */
#define TFE_BHIST_MODULE_CFG		0x1c60
#define		TFE_BHIST_MODULE_CFG_EN		BIT(0)
#define TFE_BHIST_ROI_CFG_0		0x1c68
#define		TFE_BHIST_ROI_X			GENMASK(12, 0)
#define		TFE_BHIST_ROI_Y			GENMASK(28, 16)
#define TFE_BHIST_ROI_CFG_1		0x1c6c
#define		TFE_BHIST_ROI_HALF_WIDTH	GENMASK(11, 0)
#define		TFE_BHIST_ROI_HALF_HEIGHT	GENMASK(27, 16)
#define TFE_BHIST_CFG			0x1c70

/* Bayer grids of the exposure and of the white balance */
#define TFE_AWB_BG_BASE			0x2260
#define TFE_AEC_BG_BASE			0x2460
#define TFE_BG_MODULE_CFG(b)		((b) + 0x00)
#define		TFE_BG_MODULE_CFG_EN		BIT(0)
#define TFE_BG_CFG(b)			((b) + 0x04)
#define TFE_BG_ROI_CFG(b)		((b) + 0x08)
#define		TFE_BG_ROI_HALF_X		GENMASK(15, 4)
#define		TFE_BG_ROI_HALF_Y		GENMASK(31, 20)
#define TFE_BG_GRID_CFG(b)		((b) + 0x0c)
#define		TFE_BG_GRID_REGIONS_X		GENMASK(15, 11)
#define		TFE_BG_GRID_REGIONS_Y		GENMASK(31, 27)
#define TFE_BG_REGION_CFG(b)		((b) + 0x10)
#define		TFE_BG_REGION_WIDTH		GENMASK(15, 7)
#define		TFE_BG_REGION_HEIGHT		GENMASK(31, 23)
#define TFE_BG_THRESHOLD_CFG(b, n)	((b) + 0x14 + 4 * (n))
#define		TFE_BG_THRESHOLD_MAX		0x00ff00ff

/*
 * Bayer grid of the tintless correction (CLC_STATS_TINTLESS_BG). Unlike the
 * AEC and AWB grids it takes the corner in pixels and up to 32x32 regions.
 */
#define TFE_TL_BG_MODULE_CFG		0x1e60
#define		TFE_TL_BG_MODULE_CFG_EN		BIT(0)
#define TFE_TL_BG_ROI_CFG		0x1e68
#define		TFE_TL_BG_ROI_X			GENMASK(12, 1)
#define		TFE_TL_BG_ROI_Y			GENMASK(28, 17)
#define TFE_TL_BG_GRID_CFG		0x1e6c
#define		TFE_TL_BG_GRID_REGIONS_X	GENMASK(4, 0)
#define		TFE_TL_BG_GRID_REGIONS_Y	GENMASK(20, 16)
#define TFE_TL_BG_REGION_CFG		0x1e70
#define		TFE_TL_BG_REGION_WIDTH		GENMASK(8, 0)
#define		TFE_TL_BG_REGION_HEIGHT		GENMASK(24, 16)
#define TFE_TL_BG_THRESHOLD_CFG(n)	(0x1e74 + 4 * (n))
/* Leave out the pixels close to the saturation, at 8 bits */
#define		TFE_TL_BG_THRESHOLD		0x00f000f0
#define TFE_TL_BG_CFG			0x1e7c

/* Write engines of the statistics */
/*
 * Focus statistics (BF26). The FIR, coring and shifts are the default
 * configuration of the stock camera stack (TFENode::HardcodeSettingsBAFStats
 * packed by TFEBFStats26Titan5x), the rest differs from it:
 * - the luma conversion weighs the Bayer channels with signed 12 bit Q11
 *   coefficients: the stock default (0, -0.01, 0) leaves a luma of rounding
 *   noise, R / 4 + G / 2 + B / 4 instead;
 * - the IIR filters add their feedback terms (y = b0 x + b1 x1 + b2 x2 +
 *   a1 y1 + a2 y2, Q14): the stock default diverges, and its pass band is
 *   too low to follow the focus. Band-pass filters at pi / 4 (r = 0.7,
 *   horizontal, after the FIR low-pass) and pi / 3 (r = 0.6, vertical)
 *   instead, unity gain at the centre.
 * The vertical filter breaks (outputs about 40 times the luma) on grids
 * wider than about 1024 pixels.
 */
#define TFE_BAF_MODULE_CFG		0x2060
#define		TFE_BAF_MODULE_CFG_EN		BIT(0)
#define TFE_BAF_ROI_X_CFG		0x20f0
#define TFE_BAF_ROI_WIDTH_CFG		0x20f4
#define TFE_BAF_ROI_Y_CFG		0x20f8
#define TFE_BAF_ROI_HEIGHT_CFG		0x20fc
#define		TFE_BAF_ROI_START		GENMASK(12, 0)
#define		TFE_BAF_ROI_REGIONS		GENMASK(18, 16)
#define		TFE_BAF_ROI_SIZE		GENMASK(9, 0)
#define TFE_BAF_ACTIVE_START		0x210c
#define TFE_BAF_ACTIVE_END		0x2110
#define		TFE_BAF_ACTIVE_X		GENMASK(12, 0)
#define		TFE_BAF_ACTIVE_Y		GENMASK(29, 16)
/* Margins of the filters around the grid */
#define TFE_BAF_MARGIN_X		24
#define TFE_BAF_MARGIN_Y		8
#define TFE_BAF_MAX_GRID_WIDTH		1024

static const struct {
	u16 reg;
	u32 val;
} tfe_baf_defaults[] = {
	{ 0x2058, 0 },			/* LUT banks */
	{ 0x205c, 0 },
	{ 0x2064, 0x04000200 },		/* luma conversion: R 0.25, G 0.5 */
	{ 0x2068, 0x00000200 },		/* B 0.25 */
	{ 0x206c, 0x013f3e3f },		/* H FIR: -1 -2 -1 1 5 8 10 8 5 1 -1 -2 -1 */
	{ 0x2070, 0x080a0805 },
	{ 0x2074, 0x3e3f0105 },
	{ 0x2078, 0x3f000000 },
	{ 0x207c, 0x00001092 },		/* H IIR: b0 0.2589, b1 0 */
	{ 0x2080, 0x0000ef6e },		/* b2 -0.2589 */
	{ 0x2084, 0xe0a43f5b },		/* a1 0.9899, a2 -0.49 */
	{ 0x2090, 0x000014b1 },		/* V IIR: b0 0.3233, b1 0 */
	{ 0x2094, 0x0000eb4f },		/* b2 -0.3233 */
	{ 0x2098, 0xe8f62666 },		/* a1 0.6, a2 -0.36 */
	{ 0x20a8, 0x0000000d },		/* output shifts: H -3, V 0 */
	{ 0x20ac, 0x00010000 },		/* H coring */
	{ 0x20b0, 0x10410400 },
	{ 0x20b4, 0x10410410 },
	{ 0x20b8, 0x10410410 },
	{ 0x20bc, 0x00000410 },
	{ 0x20c0, 0x00010000 },		/* V coring */
	{ 0x20c4, 0x10410400 },
	{ 0x20c8, 0x10410410 },
	{ 0x20cc, 0x10410410 },
	{ 0x20d0, 0x00000410 },
	{ 0x20d4, 0x00000010 },		/* coring gains */
	{ 0x20d8, 0x00000010 },
	{ 0x20dc, 0 },
	{ 0x20e0, 0 },
	{ 0x20e4, 0 },
	{ 0x20e8, 0 },
	{ 0x20ec, 0 },
	{ 0x2100, 0 },
	{ 0x2104, 0 },
	{ 0x2108, 0 },
};
/* Luma conversion, FIR and IIR filters on */
#define TFE_BAF_MODULE_CFG_DEFAULT	0x00231100

#define BUS_REG(a)			(0xa00 + (a))
#define TFE_BUS_CLIENT_CFG(c)		BUS_REG(0x200 + (c) * 0x100)
#define		TFE_BUS_CLIENT_CFG_EN		BIT(0)
#define		TFE_BUS_CLIENT_CFG_MODE_FRAME	BIT(16)
#define TFE_BUS_IMAGE_ADDR(c)		BUS_REG(0x204 + (c) * 0x100)
#define TFE_BUS_FRAME_INCR(c)		BUS_REG(0x208 + (c) * 0x100)
#define TFE_BUS_IMAGE_CFG_0(c)		BUS_REG(0x20c + (c) * 0x100)
#define TFE_BUS_IMAGE_CFG_1(c)		BUS_REG(0x210 + (c) * 0x100)
#define TFE_BUS_IMAGE_CFG_2(c)		BUS_REG(0x214 + (c) * 0x100)
#define TFE_BUS_PACKER_CFG(c)		BUS_REG(0x218 + (c) * 0x100)
#define		TFE_BUS_PACKER_CFG_FMT_PLAIN64	0xa
#define TFE_BUS_IRQ_SUBSAMPLE_CFG_0(c)	BUS_REG(0x230 + (c) * 0x100)
#define TFE_BUS_IRQ_SUBSAMPLE_CFG_1(c)	BUS_REG(0x234 + (c) * 0x100)
#define TFE_BUS_FRAMEDROP_CFG_0(c)	BUS_REG(0x238 + (c) * 0x100)
#define TFE_BUS_FRAMEDROP_CFG_1(c)	BUS_REG(0x23c + (c) * 0x100)

#define TFE_CLI_STATS_TL_BG		2
#define TFE_CLI_STATS_BHIST		3
#define TFE_CLI_STATS_AWB_BG		4
#define TFE_CLI_STATS_AEC_BG		5
#define TFE_CLI_STATS_BAF		6

/* Write engine groups that end a frame of statistics */
#define TFE_STATS_GROUP_HDR		BIT(2)	/* BHist, TL BG */
#define TFE_STATS_GROUP_BG		BIT(3)	/* AEC BG, AWB BG */
#define TFE_STATS_GROUP_BAF		BIT(4)
#define TFE_STATS_GROUPS		(TFE_STATS_GROUP_HDR | TFE_STATS_GROUP_BG | \
					 TFE_STATS_GROUP_BAF)

#define TFE_STATS_BUF_SIZE		sizeof(struct camss_stats_tfe)

/* The write engines align their addresses down to 4096 bytes */
static_assert(offsetof(struct camss_stats_tfe, bhist) % 4096 == 0);
static_assert(offsetof(struct camss_stats_tfe, aec_bg) % 4096 == 0);
static_assert(offsetof(struct camss_stats_tfe, awb_bg) % 4096 == 0);
static_assert(offsetof(struct camss_stats_tfe, baf) % 4096 == 0);
static_assert(offsetof(struct camss_stats_tfe, tl_bg) % 4096 == 0);

struct tfe_stats_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head queue;
	dma_addr_t addr;
};

struct tfe_stats {
	struct vfe_device *vfe;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* video device and queue */
	struct media_pad pad;

	/* Under vfe->output_lock */
	struct list_head pending;
	struct tfe_stats_buffer *active;	/* being written */
	bool running;
	u32 groups_done;
	u32 sequence;

	/* Geometry of the grids */
	u16 bg_x, bg_y, bg_width, bg_height;
	u16 baf_x, baf_y, baf_width, baf_height;
	u16 tl_x, tl_y, tl_width, tl_height;

	/* Where the statistics go without a buffer */
	void *scratch;
	dma_addr_t scratch_addr;
};

static struct tfe_stats *tfe_stats(struct vfe_device *vfe)
{
	return vfe->stats;
}

static void tfe_stats_client_start(struct vfe_device *vfe, unsigned int client, u32 size)
{
	writel_relaxed(0, vfe->base + TFE_BUS_IMAGE_CFG_0(client));
	writel_relaxed(0, vfe->base + TFE_BUS_IMAGE_CFG_1(client));
	writel_relaxed(size, vfe->base + TFE_BUS_IMAGE_CFG_2(client));
	writel_relaxed(0, vfe->base + TFE_BUS_FRAME_INCR(client));
	writel_relaxed(TFE_BUS_PACKER_CFG_FMT_PLAIN64, vfe->base + TFE_BUS_PACKER_CFG(client));
	writel_relaxed(0, vfe->base + TFE_BUS_FRAMEDROP_CFG_0(client));
	writel_relaxed(1, vfe->base + TFE_BUS_FRAMEDROP_CFG_1(client));
	writel_relaxed(0, vfe->base + TFE_BUS_IRQ_SUBSAMPLE_CFG_0(client));
	writel_relaxed(1, vfe->base + TFE_BUS_IRQ_SUBSAMPLE_CFG_1(client));
	writel_relaxed(TFE_BUS_CLIENT_CFG_EN | TFE_BUS_CLIENT_CFG_MODE_FRAME,
		       vfe->base + TFE_BUS_CLIENT_CFG(client));
}

/* Point the write engines at the sections of a buffer */
static void tfe_stats_set_addr(struct vfe_device *vfe, dma_addr_t addr)
{
	writel_relaxed(addr + offsetof(struct camss_stats_tfe, bhist),
		       vfe->base + TFE_BUS_IMAGE_ADDR(TFE_CLI_STATS_BHIST));
	writel_relaxed(addr + offsetof(struct camss_stats_tfe, aec_bg),
		       vfe->base + TFE_BUS_IMAGE_ADDR(TFE_CLI_STATS_AEC_BG));
	writel_relaxed(addr + offsetof(struct camss_stats_tfe, awb_bg),
		       vfe->base + TFE_BUS_IMAGE_ADDR(TFE_CLI_STATS_AWB_BG));
	writel_relaxed(addr + offsetof(struct camss_stats_tfe, baf),
		       vfe->base + TFE_BUS_IMAGE_ADDR(TFE_CLI_STATS_BAF));
	writel_relaxed(addr + offsetof(struct camss_stats_tfe, tl_bg),
		       vfe->base + TFE_BUS_IMAGE_ADDR(TFE_CLI_STATS_TL_BG));
}

static struct tfe_stats_buffer *tfe_stats_take(struct tfe_stats *stats)
{
	struct tfe_stats_buffer *buf;

	buf = list_first_entry_or_null(&stats->pending, struct tfe_stats_buffer, queue);
	if (buf)
		list_del(&buf->queue);

	return buf;
}

/*
 * The address of the write engines takes effect at the register update, for
 * the next frame: arm a buffer at the end of each frame.
 */
static void tfe_stats_arm(struct vfe_device *vfe, struct tfe_stats *stats)
{
	stats->active = tfe_stats_take(stats);
	tfe_stats_set_addr(vfe, stats->active ? stats->active->addr : stats->scratch_addr);
}

static void tfe_stats_bg_program(struct vfe_device *vfe, u32 base, struct tfe_stats *stats)
{
	writel_relaxed(0, vfe->base + TFE_BG_CFG(base));
	writel_relaxed(FIELD_PREP(TFE_BG_ROI_HALF_X, stats->bg_x / 2) |
		       FIELD_PREP(TFE_BG_ROI_HALF_Y, stats->bg_y / 2),
		       vfe->base + TFE_BG_ROI_CFG(base));
	writel_relaxed(FIELD_PREP(TFE_BG_GRID_REGIONS_X, CAMSS_STATS_BG_GRID_WIDTH - 1) |
		       FIELD_PREP(TFE_BG_GRID_REGIONS_Y, CAMSS_STATS_BG_GRID_HEIGHT - 1),
		       vfe->base + TFE_BG_GRID_CFG(base));
	writel_relaxed(FIELD_PREP(TFE_BG_REGION_WIDTH, stats->bg_width - 1) |
		       FIELD_PREP(TFE_BG_REGION_HEIGHT, stats->bg_height - 1),
		       vfe->base + TFE_BG_REGION_CFG(base));
	writel_relaxed(TFE_BG_THRESHOLD_MAX, vfe->base + TFE_BG_THRESHOLD_CFG(base, 0));
	writel_relaxed(TFE_BG_THRESHOLD_MAX, vfe->base + TFE_BG_THRESHOLD_CFG(base, 1));
	writel_relaxed(TFE_BG_MODULE_CFG_EN, vfe->base + TFE_BG_MODULE_CFG(base));
}

static void tfe_stats_tl_bg_program(struct vfe_device *vfe, struct tfe_stats *stats)
{
	writel_relaxed(0, vfe->base + TFE_TL_BG_CFG);
	writel_relaxed(FIELD_PREP(TFE_TL_BG_ROI_X, stats->tl_x / 2) |
		       FIELD_PREP(TFE_TL_BG_ROI_Y, stats->tl_y / 2),
		       vfe->base + TFE_TL_BG_ROI_CFG);
	writel_relaxed(FIELD_PREP(TFE_TL_BG_GRID_REGIONS_X, CAMSS_STATS_TL_GRID_WIDTH - 1) |
		       FIELD_PREP(TFE_TL_BG_GRID_REGIONS_Y, CAMSS_STATS_TL_GRID_HEIGHT - 1),
		       vfe->base + TFE_TL_BG_GRID_CFG);
	writel_relaxed(FIELD_PREP(TFE_TL_BG_REGION_WIDTH, stats->tl_width - 1) |
		       FIELD_PREP(TFE_TL_BG_REGION_HEIGHT, stats->tl_height - 1),
		       vfe->base + TFE_TL_BG_REGION_CFG);
	writel_relaxed(TFE_TL_BG_THRESHOLD, vfe->base + TFE_TL_BG_THRESHOLD_CFG(0));
	writel_relaxed(TFE_TL_BG_THRESHOLD, vfe->base + TFE_TL_BG_THRESHOLD_CFG(1));
	writel_relaxed(TFE_TL_BG_MODULE_CFG_EN, vfe->base + TFE_TL_BG_MODULE_CFG);
}

static void tfe_stats_baf_program(struct vfe_device *vfe, struct tfe_stats *stats)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tfe_baf_defaults); i++)
		writel_relaxed(tfe_baf_defaults[i].val, vfe->base + tfe_baf_defaults[i].reg);

	writel_relaxed(FIELD_PREP(TFE_BAF_ROI_START, stats->baf_x) |
		       FIELD_PREP(TFE_BAF_ROI_REGIONS, CAMSS_STATS_BAF_GRID_WIDTH - 1),
		       vfe->base + TFE_BAF_ROI_X_CFG);
	writel_relaxed(FIELD_PREP(TFE_BAF_ROI_SIZE, stats->baf_width - 1),
		       vfe->base + TFE_BAF_ROI_WIDTH_CFG);
	writel_relaxed(FIELD_PREP(TFE_BAF_ROI_START, stats->baf_y) |
		       FIELD_PREP(TFE_BAF_ROI_REGIONS, CAMSS_STATS_BAF_GRID_HEIGHT - 1),
		       vfe->base + TFE_BAF_ROI_Y_CFG);
	writel_relaxed(FIELD_PREP(TFE_BAF_ROI_SIZE, stats->baf_height - 1),
		       vfe->base + TFE_BAF_ROI_HEIGHT_CFG);

	/* The filters run over the grid and its margins */
	writel_relaxed(FIELD_PREP(TFE_BAF_ACTIVE_X, stats->baf_x - TFE_BAF_MARGIN_X) |
		       FIELD_PREP(TFE_BAF_ACTIVE_Y, stats->baf_y - TFE_BAF_MARGIN_Y),
		       vfe->base + TFE_BAF_ACTIVE_START);
	writel_relaxed(FIELD_PREP(TFE_BAF_ACTIVE_X, stats->baf_x + TFE_BAF_MARGIN_X - 1 +
				  stats->baf_width * CAMSS_STATS_BAF_GRID_WIDTH) |
		       FIELD_PREP(TFE_BAF_ACTIVE_Y, stats->baf_y + TFE_BAF_MARGIN_Y - 1 +
				  stats->baf_height * CAMSS_STATS_BAF_GRID_HEIGHT),
		       vfe->base + TFE_BAF_ACTIVE_END);

	writel_relaxed(TFE_BAF_MODULE_CFG_DEFAULT | TFE_BAF_MODULE_CFG_EN,
		       vfe->base + TFE_BAF_MODULE_CFG);
}

/**
 * vfe_340_stats_start - Start the statistics with the pixel path
 * @vfe: VFE device
 *
 * Called with vfe->output_lock held.
 */
void vfe_340_stats_start(struct vfe_device *vfe)
{
	struct tfe_stats *stats = tfe_stats(vfe);
	struct v4l2_mbus_framefmt *fmt = &vfe->line[VFE_LINE_PIX].fmt[MSM_VFE_PAD_SINK];
	unsigned int w = fmt->width, h = fmt->height;

	if (!stats)
		return;

	/* Regions of even sizes, at least 10 pixels wide, centred */
	stats->bg_width = clamp_t(unsigned int, (w / CAMSS_STATS_BG_GRID_WIDTH) & ~1U, 10, 512);
	stats->bg_height = clamp_t(unsigned int, (h / CAMSS_STATS_BG_GRID_HEIGHT) & ~1U, 2, 512);
	stats->bg_x = ((w - stats->bg_width * CAMSS_STATS_BG_GRID_WIDTH) / 2) & ~1U;
	stats->bg_y = ((h - stats->bg_height * CAMSS_STATS_BG_GRID_HEIGHT) / 2) & ~1U;

	tfe_stats_bg_program(vfe, TFE_AEC_BG_BASE, stats);
	tfe_stats_bg_program(vfe, TFE_AWB_BG_BASE, stats);

	/* Focus grid over the centre half, regions of even sizes */
	stats->baf_width = clamp_t(unsigned int,
				   (min(w / 2, TFE_BAF_MAX_GRID_WIDTH) /
				    CAMSS_STATS_BAF_GRID_WIDTH) & ~1U, 8, 1024);
	stats->baf_height = clamp_t(unsigned int, (h / (2 * CAMSS_STATS_BAF_GRID_HEIGHT)) & ~1U,
				    8, 512);
	stats->baf_x = max_t(unsigned int, 2 * TFE_BAF_MARGIN_X,
			     ((w - stats->baf_width * CAMSS_STATS_BAF_GRID_WIDTH) / 2) & ~1U);
	stats->baf_y = max_t(unsigned int, 2 * TFE_BAF_MARGIN_Y,
			     ((h - stats->baf_height * CAMSS_STATS_BAF_GRID_HEIGHT) / 2) & ~1U);
	tfe_stats_baf_program(vfe, stats);

	/* Tintless grid over the whole frame, regions of even sizes */
	stats->tl_width = clamp_t(unsigned int, (w / CAMSS_STATS_TL_GRID_WIDTH) & ~1U, 10, 512);
	stats->tl_height = clamp_t(unsigned int, (h / CAMSS_STATS_TL_GRID_HEIGHT) & ~1U, 2, 512);
	stats->tl_x = ((w - stats->tl_width * CAMSS_STATS_TL_GRID_WIDTH) / 2) & ~1U;
	stats->tl_y = ((h - stats->tl_height * CAMSS_STATS_TL_GRID_HEIGHT) / 2) & ~1U;
	tfe_stats_tl_bg_program(vfe, stats);

	writel_relaxed(0, vfe->base + TFE_BHIST_ROI_CFG_0);
	writel_relaxed(FIELD_PREP(TFE_BHIST_ROI_HALF_WIDTH, w / 2 - 1) |
		       FIELD_PREP(TFE_BHIST_ROI_HALF_HEIGHT, h / 2 - 1),
		       vfe->base + TFE_BHIST_ROI_CFG_1);
	writel_relaxed(0, vfe->base + TFE_BHIST_CFG);
	writel_relaxed(TFE_BHIST_MODULE_CFG_EN, vfe->base + TFE_BHIST_MODULE_CFG);

	stats->groups_done = 0;
	stats->sequence = 0;
	stats->running = true;
	tfe_stats_arm(vfe, stats);

	tfe_stats_client_start(vfe, TFE_CLI_STATS_BHIST,
			       sizeof_field(struct camss_stats_tfe, bhist));
	tfe_stats_client_start(vfe, TFE_CLI_STATS_AEC_BG,
			       sizeof_field(struct camss_stats_tfe, aec_bg));
	tfe_stats_client_start(vfe, TFE_CLI_STATS_AWB_BG,
			       sizeof_field(struct camss_stats_tfe, awb_bg));
	tfe_stats_client_start(vfe, TFE_CLI_STATS_BAF,
			       sizeof_field(struct camss_stats_tfe, baf));
	tfe_stats_client_start(vfe, TFE_CLI_STATS_TL_BG,
			       sizeof_field(struct camss_stats_tfe, tl_bg));
}

static void tfe_stats_return(struct tfe_stats_buffer *buf, enum vb2_buffer_state state)
{
	if (buf)
		vb2_buffer_done(&buf->vb.vb2_buf, state);
}

/**
 * vfe_340_stats_stop - Stop the statistics with the pixel path
 * @vfe: VFE device
 *
 * Called with vfe->output_lock held.
 */
void vfe_340_stats_stop(struct vfe_device *vfe)
{
	struct tfe_stats *stats = tfe_stats(vfe);

	if (!stats || !stats->running)
		return;

	writel_relaxed(0, vfe->base + TFE_BUS_CLIENT_CFG(TFE_CLI_STATS_BHIST));
	writel_relaxed(0, vfe->base + TFE_BUS_CLIENT_CFG(TFE_CLI_STATS_AEC_BG));
	writel_relaxed(0, vfe->base + TFE_BUS_CLIENT_CFG(TFE_CLI_STATS_AWB_BG));
	writel_relaxed(0, vfe->base + TFE_BUS_CLIENT_CFG(TFE_CLI_STATS_BAF));
	writel_relaxed(0, vfe->base + TFE_BUS_CLIENT_CFG(TFE_CLI_STATS_TL_BG));
	writel_relaxed(0, vfe->base + TFE_TL_BG_MODULE_CFG);
	writel_relaxed(0, vfe->base + TFE_BAF_MODULE_CFG);
	writel_relaxed(0, vfe->base + TFE_BHIST_MODULE_CFG);
	writel_relaxed(0, vfe->base + TFE_BG_MODULE_CFG(TFE_AEC_BG_BASE));
	writel(0, vfe->base + TFE_BG_MODULE_CFG(TFE_AWB_BG_BASE));

	stats->running = false;

	/* Back to the queue: it may still serve the next run */
	if (stats->active)
		list_add(&stats->active->queue, &stats->pending);
	stats->active = NULL;
}

/**
 * vfe_340_stats_frame_done - The write engines of statistics are done
 * @vfe: VFE device
 * @groups: groups of write engines done, as bits of the bus interrupt status
 *
 * Called from the interrupt handler. When both groups of a frame are done
 * the buffer they wrote is complete: arm the next one.
 */
void vfe_340_stats_frame_done(struct vfe_device *vfe, u32 groups)
{
	struct tfe_stats *stats = tfe_stats(vfe);
	struct tfe_stats_buffer *done = NULL;
	struct camss_stats_tfe *data;

	if (!stats)
		return;

	spin_lock(&vfe->output_lock);

	if (!stats->running)
		goto out;

	stats->groups_done |= groups & TFE_STATS_GROUPS;
	if (stats->groups_done != TFE_STATS_GROUPS)
		goto out;

	stats->groups_done = 0;
	done = stats->active;
	tfe_stats_arm(vfe, stats);
	vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);

	if (done) {
		data = vb2_plane_vaddr(&done->vb.vb2_buf, 0);
		/* The first frame starts before the modules take their settings */
		data->flags = stats->sequence ? CAMSS_STATS_FL_BHIST | CAMSS_STATS_FL_AEC_BG |
						CAMSS_STATS_FL_AWB_BG | CAMSS_STATS_FL_BAF |
						CAMSS_STATS_FL_TL_BG : 0;
		data->sequence = stats->sequence;
		data->bg_x = stats->bg_x;
		data->bg_y = stats->bg_y;
		data->bg_region_width = stats->bg_width;
		data->bg_region_height = stats->bg_height;
		data->baf_x = stats->baf_x;
		data->baf_y = stats->baf_y;
		data->baf_region_width = stats->baf_width;
		data->baf_region_height = stats->baf_height;
		data->tl_x = stats->tl_x;
		data->tl_y = stats->tl_y;
		data->tl_region_width = stats->tl_width;
		data->tl_region_height = stats->tl_height;
		done->vb.sequence = stats->sequence;
		done->vb.vb2_buf.timestamp = ktime_get_ns();
		vb2_set_plane_payload(&done->vb.vb2_buf, 0, TFE_STATS_BUF_SIZE);
	}
	stats->sequence++;

out:
	spin_unlock(&vfe->output_lock);

	tfe_stats_return(done, VB2_BUF_STATE_DONE);
}

/* vb2 */

static int tfe_stats_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
				 unsigned int *num_planes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	if (*num_planes)
		return *num_planes == 1 && sizes[0] >= TFE_STATS_BUF_SIZE ? 0 : -EINVAL;

	*num_planes = 1;
	sizes[0] = TFE_STATS_BUF_SIZE;
	return 0;
}

static int tfe_stats_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct tfe_stats_buffer *buf = container_of(vbuf, struct tfe_stats_buffer, vb);

	if (vb2_plane_size(vb, 0) < TFE_STATS_BUF_SIZE || !vb2_plane_vaddr(vb, 0))
		return -EINVAL;

	buf->addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	return 0;
}

static void tfe_stats_buf_queue(struct vb2_buffer *vb)
{
	struct tfe_stats *stats = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct tfe_stats_buffer *buf = container_of(vbuf, struct tfe_stats_buffer, vb);
	struct vfe_device *vfe = stats->vfe;
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	list_add_tail(&buf->queue, &stats->pending);
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

static int tfe_stats_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	return 0;
}

static void tfe_stats_stop_streaming(struct vb2_queue *vq)
{
	struct tfe_stats *stats = vb2_get_drv_priv(vq);
	struct vfe_device *vfe = stats->vfe;
	struct tfe_stats_buffer *buf, *tmp;
	LIST_HEAD(ret);
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	/* The engines go on, into the scratch buffer */
	if (stats->running) {
		tfe_stats_set_addr(vfe, stats->scratch_addr);
		vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
	}
	if (stats->active)
		list_add_tail(&stats->active->queue, &ret);
	stats->active = NULL;
	list_splice_tail_init(&stats->pending, &ret);
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	list_for_each_entry_safe(buf, tmp, &ret, queue) {
		list_del(&buf->queue);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops tfe_stats_vb2_ops = {
	.queue_setup = tfe_stats_queue_setup,
	.buf_prepare = tfe_stats_buf_prepare,
	.buf_queue = tfe_stats_buf_queue,
	.start_streaming = tfe_stats_start_streaming,
	.stop_streaming = tfe_stats_stop_streaming,
};

/* V4L2 */

static int tfe_stats_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm Camera Subsystem", sizeof(cap->card));
	return 0;
}

static int tfe_stats_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = V4L2_META_FMT_QCOM_ISP_STATS;
	return 0;
}

static int tfe_stats_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.meta.dataformat = V4L2_META_FMT_QCOM_ISP_STATS;
	f->fmt.meta.buffersize = TFE_STATS_BUF_SIZE;
	return 0;
}

static const struct v4l2_ioctl_ops tfe_stats_ioctl_ops = {
	.vidioc_querycap = tfe_stats_querycap,
	.vidioc_enum_fmt_meta_cap = tfe_stats_enum_fmt,
	.vidioc_g_fmt_meta_cap = tfe_stats_g_fmt,
	.vidioc_s_fmt_meta_cap = tfe_stats_g_fmt,
	.vidioc_try_fmt_meta_cap = tfe_stats_g_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations tfe_stats_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/**
 * vfe_340_stats_register - Register the statistics video node of a TFE
 * @vfe: VFE device
 * @v4l2_dev: V4L2 device
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_340_stats_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev)
{
	struct device *dev = vfe->camss->dev;
	struct tfe_stats *stats;
	struct video_device *vdev;
	struct vb2_queue *q;
	int ret;

	stats = devm_kzalloc(dev, sizeof(*stats), GFP_KERNEL);
	if (!stats)
		return -ENOMEM;

	stats->scratch = dmam_alloc_coherent(dev, TFE_STATS_BUF_SIZE, &stats->scratch_addr,
					     GFP_KERNEL);
	if (!stats->scratch)
		return -ENOMEM;

	stats->vfe = vfe;
	mutex_init(&stats->lock);
	INIT_LIST_HEAD(&stats->pending);

	q = &stats->queue;
	q->type = V4L2_BUF_TYPE_META_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = stats;
	q->buf_struct_size = sizeof(struct tfe_stats_buffer);
	q->ops = &tfe_stats_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &stats->lock;
	q->dev = dev;
	ret = vb2_queue_init(q);
	if (ret)
		goto error;

	vdev = &stats->vdev;
	snprintf(vdev->name, sizeof(vdev->name), "msm_vfe%d_stats", vfe->id);
	vdev->fops = &tfe_stats_fops;
	vdev->ioctl_ops = &tfe_stats_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = v4l2_dev;
	vdev->lock = &stats->lock;
	vdev->queue = q;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_META_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, stats);

	stats->pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &stats->pad);
	if (ret)
		goto error;

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto error_entity;

	vfe->stats = stats;
	return 0;

error_entity:
	media_entity_cleanup(&vdev->entity);
error:
	mutex_destroy(&stats->lock);
	return ret;
}

/**
 * vfe_340_stats_unregister - Unregister the statistics video node
 * @vfe: VFE device
 */
void vfe_340_stats_unregister(struct vfe_device *vfe)
{
	struct tfe_stats *stats = tfe_stats(vfe);

	if (!stats)
		return;

	vb2_video_unregister_device(&stats->vdev);
	media_entity_cleanup(&stats->vdev.entity);
	mutex_destroy(&stats->lock);
	vfe->stats = NULL;
}
