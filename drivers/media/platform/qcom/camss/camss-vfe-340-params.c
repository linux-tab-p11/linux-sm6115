// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-340-params.c
 *
 * Qualcomm MSM Camera Subsystem - TFE (VFE 340) ISP parameters
 *
 * A META_OUTPUT video node per TFE takes buffers in the generic v4l2-isp
 * parameters format (V4L2_META_FMT_QCOM_ISP_PARAMS) with the blocks of
 * <uapi/linux/media/qcom/camss-config.h> that belong to the TFE. A queued buffer
 * updates the configuration right away: while the pixel path streams the new
 * values reach the hardware at the next frame, otherwise when it starts.
 */

#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/log2.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-vmalloc.h>
#include <uapi/linux/media/qcom/camss-config.h>

#include "camss.h"
#include "camss-vfe.h"

/* Lens shading (CLC_LENS_ROLL_OFF) */
#define TFE_LSC_DMI_CFG			0x1808
#define		TFE_LSC_DMI_CFG_AUTO_INC	BIT(20)
#define TFE_LSC_DMI_LUT_CFG		0x180c
#define TFE_LSC_DMI_DATA		0x1810
#define TFE_LSC_DMI_LUT_BANK_CFG	0x1858
#define TFE_LSC_MODULE_LUT_BANK_CFG	0x185c
#define TFE_LSC_MODULE_CFG		0x1860
#define		TFE_LSC_MODULE_CFG_EN		BIT(0)
#define		TFE_LSC_MODULE_CFG_NUM_SUBBLOCKS GENMASK(13, 12)
#define		TFE_LSC_MODULE_CFG_LX_START	GENMASK(19, 16)
#define		TFE_LSC_MODULE_CFG_LY_START	GENMASK(23, 20)
#define		TFE_LSC_MODULE_CFG_BX_START	GENMASK(26, 24)
#define		TFE_LSC_MODULE_CFG_BY_START	GENMASK(30, 28)
#define TFE_LSC_GRID_CFG_0		0x1868
#define		TFE_LSC_GRID_CFG_0_NUM_BLOCKS_X	GENMASK(3, 0)
#define		TFE_LSC_GRID_CFG_0_NUM_BLOCKS_Y	GENMASK(7, 4)
#define TFE_LSC_GRID_CFG_1		0x186c
#define		TFE_LSC_GRID_CFG_1_BLOCK_WIDTH	GENMASK(10, 0)
#define		TFE_LSC_GRID_CFG_1_BLOCK_HEIGHT	GENMASK(25, 16)
#define TFE_LSC_GRID_CFG_2		0x1870
#define		TFE_LSC_GRID_CFG_2_SUB_WIDTH	GENMASK(10, 0)
#define		TFE_LSC_GRID_CFG_2_INV_SUB_WIDTH GENMASK(28, 12)
#define TFE_LSC_GRID_CFG_3		0x1874
#define		TFE_LSC_GRID_CFG_3_SUB_HEIGHT	GENMASK(9, 0)
#define		TFE_LSC_GRID_CFG_3_INV_SUB_HEIGHT GENMASK(28, 12)
#define TFE_LSC_RIGHT_GRID_CFG		0x1878
#define		TFE_LSC_RIGHT_GRID_CFG_BX_D1	GENMASK(10, 0)
#define		TFE_LSC_RIGHT_GRID_CFG_BY_E1	GENMASK(25, 16)
#define TFE_LSC_STRIPE_CFG		0x187c
#define		TFE_LSC_STRIPE_CFG_BY_INIT_E1	GENMASK(19, 0)
#define TFE_LSC_PEDESTAL_CFG(n)		(0x1880 + 4 * (n))
#define		TFE_LSC_PEDESTAL_CFG_VAL	GENMASK(31, 20)

/* Phase detection pixels taken by the CAMIF of the pixel path */
#define TFE_CAMIF_MODULE_CFG		0x260
#define		TFE_CAMIF_MODULE_CFG_PDAF_OUT	BIT(9)
#define		TFE_CAMIF_MODULE_CFG_PDAF_EN	BIT(13)
#define TFE_CAMIF_PDAF_CROP_W		0x268
#define TFE_CAMIF_PDAF_CROP_H		0x26c
#define		TFE_CAMIF_PDAF_CROP_FIRST	GENMASK(12, 0)
#define		TFE_CAMIF_PDAF_CROP_LAST	GENMASK(28, 16)
#define TFE_CAMIF_LINE_SKIP		0x270
#define TFE_CAMIF_PIXEL_SKIP		0x274
#define TFE_CAMIF_PERIOD		0x278
#define		TFE_CAMIF_PERIOD_LINE		GENMASK(4, 0)
#define		TFE_CAMIF_PERIOD_PIXEL		GENMASK(12, 8)
/* The only period that works */
#define TFE_CAMIF_PDAF_PERIOD		16

/* The mesh has 16x12 blocks between its 17x13 nodes */
#define TFE_LSC_BLOCKS_X		(CAMSS_LSC_MESH_WIDTH_V3_5 - 1)
#define TFE_LSC_BLOCKS_Y		(CAMSS_LSC_MESH_HEIGHT_V3_5 - 1)

#define TFE_PARAMS_BUF_SIZE		v4l2_isp_buffer_size(CAMSS_PARAMS_TFE_MAX_PAYLOAD)

struct tfe_params_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head queue;
};

struct tfe_params {
	struct vfe_device *vfe;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* video device and queue */
	struct media_pad pad;

	/* Buffers waiting for the worker, under @queue_lock */
	spinlock_t queue_lock;
	struct list_head pending;
	struct work_struct work;

	/* Kernel copy of the buffer being parsed, owned by the worker */
	struct v4l2_isp_buffer *scratch;

	/* Configuration, under vfe->output_lock */
	struct camss_params_lsc_v3_5 lsc;
	bool lsc_valid;
	bool lsc_enable;
	u8 lsc_bank;
	bool lsc_bank_pending;

	struct camss_params_pdaf pdaf;
	bool pdaf_valid;
	bool pdaf_enable;
	bool pdaf_active;	/* RDI2 streams the PD pixels */
};

static struct tfe_params *tfe_params(struct vfe_device *vfe)
{
	return vfe->params;
}

/*
 * Geometry of the mesh interpolation for an image of @width x @height Bayer
 * pixels: each of the 16x12 blocks is split in 2^n sub-blocks per side, and
 * the mesh, a bit larger than the image, is centred on it.
 */
struct tfe_lsc_grid {
	unsigned int sub_shift;
	unsigned int sub_width;
	unsigned int sub_height;
	unsigned int x_offset;
	unsigned int y_offset;
};

static void tfe_lsc_grid(unsigned int width, unsigned int height,
			 struct tfe_lsc_grid *grid)
{
	unsigned int w = width / 2, h = height / 2;
	int shift;

	/* Smallest sub-blocks that fit the hardware limits */
	for (shift = 3; shift >= 0; shift--) {
		unsigned int sub = 1 << shift;
		unsigned int sw, sh, bw, bh;
		int extra_x, extra_y, x_off;

		sw = DIV_ROUND_UP(DIV_ROUND_UP(w, TFE_LSC_BLOCKS_X), sub);
		sh = DIV_ROUND_UP(DIV_ROUND_UP(h, TFE_LSC_BLOCKS_Y), sub);
		bw = sw * sub;
		bh = sh * sub;
		extra_x = bw * TFE_LSC_BLOCKS_X - w;
		extra_y = bh * TFE_LSC_BLOCKS_Y - h;

		if (extra_y >= (int)bh || extra_x >= (int)bw || sh < 9 ||
		    sw < 9 || bw < 18 || bh < 9)
			continue;

		x_off = (extra_x + 1) / 2;
		if ((int)bw - x_off < 18)
			continue;
		if (sw + (x_off / sw) * sw - x_off < 9)
			continue;

		grid->sub_shift = shift;
		grid->sub_width = sw;
		grid->sub_height = sh;
		grid->x_offset = (extra_x + 1) >> 1;
		grid->y_offset = (extra_y + 1) >> 1;
		return;
	}

	/* Not reached for the sizes the TFE takes; keep a usable default */
	grid->sub_shift = 0;
	grid->sub_width = DIV_ROUND_UP(w, TFE_LSC_BLOCKS_X);
	grid->sub_height = DIV_ROUND_UP(h, TFE_LSC_BLOCKS_Y);
	grid->x_offset = 0;
	grid->y_offset = 0;
}

static void tfe_lsc_write_lut(struct vfe_device *vfe, unsigned int lut,
			      const u16 *lo, const u16 *hi)
{
	writel(lut, vfe->base + TFE_LSC_DMI_LUT_CFG);
	writel(TFE_LSC_DMI_CFG_AUTO_INC, vfe->base + TFE_LSC_DMI_CFG);
	for (unsigned int i = 0; i < CAMSS_LSC_MESH_SIZE_V3_5; i++)
		writel((lo[i] & 0x1fff) | (hi[i] & 0x1fff) << 13,
		       vfe->base + TFE_LSC_DMI_DATA);
}

/*
 * Program the lens shading of the pixel path. With vfe->output_lock held and
 * the TFE powered: the tables go to the bank the module isn't using, which
 * it switches to at the next register update. The geometry registers are
 * double buffered as well.
 */
static void tfe_lsc_program(struct vfe_device *vfe, struct tfe_params *params,
			    bool streaming)
{
	const struct camss_params_lsc_v3_5 *lsc = &params->lsc;
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct v4l2_mbus_framefmt *fmt = &line->fmt[MSM_VFE_PAD_SINK];
	unsigned int bw, bh, sub, bx, by, lx, ly, bx_d1, by_e1, inv_w, inv_h;
	struct tfe_lsc_grid grid;
	u32 pedestal;
	u8 bank;

	if (!params->lsc_valid || !params->lsc_enable) {
		writel(0, vfe->base + TFE_LSC_MODULE_CFG);
		return;
	}

	/*
	 * While streaming, load the bank the module isn't using. If a switch
	 * hasn't reached the hardware yet, that is still the pending one.
	 */
	if (!streaming)
		bank = 0;
	else if (params->lsc_bank_pending)
		bank = params->lsc_bank;
	else
		bank = !params->lsc_bank;
	params->lsc_bank = bank;
	params->lsc_bank_pending = streaming;

	tfe_lsc_grid(fmt->width, fmt->height, &grid);
	sub = 1 << grid.sub_shift;
	bw = clamp(grid.sub_width, 9U, 0x800U);
	bh = clamp(grid.sub_height, 9U, 0x400U);
	inv_w = clamp(0x100000 / bw, 0x200U, 0x1c71cU);
	inv_h = clamp(0x100000 / bh, 0x400U, 0x1c71cU);
	bx = grid.x_offset / bw;
	by = grid.y_offset / bh;
	lx = min(bx / sub, 0xfU);
	ly = min(by / sub, 0xfU);
	bx_d1 = min(grid.x_offset - bx * bw, 0x7ffU);
	by_e1 = min(grid.y_offset - by * bh, 0x3ffU);
	/* 12-bit black level */
	pedestal = FIELD_PREP(TFE_LSC_PEDESTAL_CFG_VAL, lsc->black_level >> 4);

	writel(FIELD_PREP(TFE_LSC_GRID_CFG_0_NUM_BLOCKS_X, TFE_LSC_BLOCKS_X - 1) |
	       FIELD_PREP(TFE_LSC_GRID_CFG_0_NUM_BLOCKS_Y, TFE_LSC_BLOCKS_Y - 1),
	       vfe->base + TFE_LSC_GRID_CFG_0);
	writel(FIELD_PREP(TFE_LSC_GRID_CFG_1_BLOCK_WIDTH, min(bw * sub - 1, 0x7ffU)) |
	       FIELD_PREP(TFE_LSC_GRID_CFG_1_BLOCK_HEIGHT, min(bh * sub - 1, 0x3ffU)),
	       vfe->base + TFE_LSC_GRID_CFG_1);
	writel(FIELD_PREP(TFE_LSC_GRID_CFG_2_SUB_WIDTH, bw - 1) |
	       FIELD_PREP(TFE_LSC_GRID_CFG_2_INV_SUB_WIDTH, inv_w),
	       vfe->base + TFE_LSC_GRID_CFG_2);
	writel(FIELD_PREP(TFE_LSC_GRID_CFG_3_SUB_HEIGHT, bh - 1) |
	       FIELD_PREP(TFE_LSC_GRID_CFG_3_INV_SUB_HEIGHT, inv_h),
	       vfe->base + TFE_LSC_GRID_CFG_3);
	writel(FIELD_PREP(TFE_LSC_RIGHT_GRID_CFG_BX_D1, bx_d1) |
	       FIELD_PREP(TFE_LSC_RIGHT_GRID_CFG_BY_E1, by_e1),
	       vfe->base + TFE_LSC_RIGHT_GRID_CFG);
	writel(FIELD_PREP(TFE_LSC_STRIPE_CFG_BY_INIT_E1, min(by_e1 * inv_h, 0xfffffU)),
	       vfe->base + TFE_LSC_STRIPE_CFG);
	writel(pedestal, vfe->base + TFE_LSC_PEDESTAL_CFG(0));
	writel(pedestal, vfe->base + TFE_LSC_PEDESTAL_CFG(1));

	/*
	 * The DMI port only takes data with the module enabled: enable it
	 * (still on the current bank) before loading the tables.
	 */
	writel(TFE_LSC_MODULE_CFG_EN |
	       FIELD_PREP(TFE_LSC_MODULE_CFG_NUM_SUBBLOCKS, grid.sub_shift) |
	       FIELD_PREP(TFE_LSC_MODULE_CFG_LX_START, lx) |
	       FIELD_PREP(TFE_LSC_MODULE_CFG_LY_START, ly) |
	       FIELD_PREP(TFE_LSC_MODULE_CFG_BX_START, min(bx & (sub - 1), 7U)) |
	       FIELD_PREP(TFE_LSC_MODULE_CFG_BY_START, min(by & (sub - 1), 7U)),
	       vfe->base + TFE_LSC_MODULE_CFG);

	writel(bank, vfe->base + TFE_LSC_DMI_LUT_BANK_CFG);
	tfe_lsc_write_lut(vfe, 1, lsc->gain[0], lsc->gain[1]);
	tfe_lsc_write_lut(vfe, 2, lsc->gain[3], lsc->gain[2]);
	writel(0, vfe->base + TFE_LSC_DMI_LUT_CFG);

	writel(bank, vfe->base + TFE_LSC_MODULE_LUT_BANK_CFG);
}

/*
 * Program the PD pixel selection of the CAMIF. With vfe->output_lock held and
 * the TFE powered; the registers take effect at the register update of the
 * pixel path. The output is on only while RDI2 takes the PD pixels.
 */
static void tfe_pdaf_program(struct vfe_device *vfe, struct tfe_params *params)
{
	const struct camss_params_pdaf *pd = &params->pdaf;
	u32 cfg = readl(vfe->base + TFE_CAMIF_MODULE_CFG);
	u32 en = TFE_CAMIF_MODULE_CFG_PDAF_OUT | TFE_CAMIF_MODULE_CFG_PDAF_EN;

	if (!params->pdaf_valid || !params->pdaf_enable || !params->pdaf_active) {
		writel(cfg & ~en, vfe->base + TFE_CAMIF_MODULE_CFG);
		return;
	}

	writel(FIELD_PREP(TFE_CAMIF_PDAF_CROP_FIRST, pd->x_first) |
	       FIELD_PREP(TFE_CAMIF_PDAF_CROP_LAST, pd->x_last),
	       vfe->base + TFE_CAMIF_PDAF_CROP_W);
	writel(FIELD_PREP(TFE_CAMIF_PDAF_CROP_FIRST, pd->y_first) |
	       FIELD_PREP(TFE_CAMIF_PDAF_CROP_LAST, pd->y_last),
	       vfe->base + TFE_CAMIF_PDAF_CROP_H);
	writel(pd->line_pattern, vfe->base + TFE_CAMIF_LINE_SKIP);
	writel(pd->pixel_pattern, vfe->base + TFE_CAMIF_PIXEL_SKIP);
	writel(FIELD_PREP(TFE_CAMIF_PERIOD_LINE, TFE_CAMIF_PDAF_PERIOD - 1) |
	       FIELD_PREP(TFE_CAMIF_PERIOD_PIXEL, TFE_CAMIF_PDAF_PERIOD - 1),
	       vfe->base + TFE_CAMIF_PERIOD);
	writel(cfg | en, vfe->base + TFE_CAMIF_MODULE_CFG);
}

/**
 * vfe_340_params_pdaf - Start or stop the PD pixels of the CAMIF
 * @vfe: VFE device
 * @active: RDI2 streams the PD pixels
 *
 * Called with vfe->output_lock held, when the RDI2 output starts or stops.
 * While the pixel path streams the change needs its register update.
 */
void vfe_340_params_pdaf(struct vfe_device *vfe, bool active)
{
	struct tfe_params *params = tfe_params(vfe);

	if (!params)
		return;

	params->pdaf_active = active;
	tfe_pdaf_program(vfe, params);
	if (vfe->line[VFE_LINE_PIX].output.state == VFE_OUTPUT_ON)
		vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
}

/**
 * vfe_340_params_start - Program the ISP parameters when the pixel path starts
 * @vfe: VFE device
 *
 * Called with vfe->output_lock held.
 */
void vfe_340_params_start(struct vfe_device *vfe)
{
	struct tfe_params *params = tfe_params(vfe);

	if (params) {
		tfe_lsc_program(vfe, params, false);
		tfe_pdaf_program(vfe, params);
	}
}

/**
 * vfe_340_params_reg_update_done - The pixel path took the register update
 * @vfe: VFE device
 *
 * Called from the interrupt handler.
 */
void vfe_340_params_reg_update_done(struct vfe_device *vfe)
{
	struct tfe_params *params = tfe_params(vfe);

	if (!params)
		return;

	spin_lock(&vfe->output_lock);
	params->lsc_bank_pending = false;
	spin_unlock(&vfe->output_lock);
}

/* Parameter blocks */

static const struct v4l2_isp_params_block_type_info tfe_params_type_info[] = {
	[CAMSS_PARAMS_LSC_V3_5] = { sizeof(struct camss_params_lsc_v3_5) },
	[CAMSS_PARAMS_PDAF] = { sizeof(struct camss_params_pdaf) },
};

static bool tfe_pdaf_valid(const struct camss_params_pdaf *pd)
{
	return pd->x_first <= pd->x_last && pd->x_last <= 0x1fff &&
	       pd->y_first <= pd->y_last && pd->y_last <= 0x1fff &&
	       pd->line_pattern && pd->pixel_pattern;
}

static void tfe_params_parse(struct tfe_params *params, struct vb2_buffer *vb)
{
	struct vfe_device *vfe = params->vfe;
	struct device *dev = vfe->camss->dev;
	struct v4l2_isp_buffer *buf = params->scratch;
	struct vfe_output *output = &vfe->line[VFE_LINE_PIX].output;
	unsigned int offset = 0, remaining;
	unsigned long flags;
	void *src;
	int ret;

	ret = v4l2_isp_params_validate_buffer_size(dev, vb, TFE_PARAMS_BUF_SIZE);
	if (ret)
		goto error;

	src = vb2_plane_vaddr(vb, 0);
	if (!src)
		goto error;

	/* Never validate the buffer userspace keeps mapped: work on a copy */
	memcpy(buf, src, vb2_get_plane_payload(vb, 0));
	ret = v4l2_isp_params_validate_buffer(dev, vb, buf, tfe_params_type_info,
					      ARRAY_SIZE(tfe_params_type_info));
	if (ret)
		goto error;

	spin_lock_irqsave(&vfe->output_lock, flags);

	remaining = buf->data_size;
	while (remaining >= sizeof(struct v4l2_isp_block_header)) {
		const struct v4l2_isp_block_header *hdr =
			(const struct v4l2_isp_block_header *)&buf->data[offset];

		if (hdr->type == CAMSS_PARAMS_LSC_V3_5) {
			if (hdr->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
				params->lsc_enable = false;
			} else {
				memcpy(&params->lsc, hdr, sizeof(params->lsc));
				params->lsc_valid = true;
				params->lsc_enable = true;
			}

			/* The TFE is powered while the pixel path streams */
			if (output->state == VFE_OUTPUT_ON) {
				tfe_lsc_program(vfe, params, true);
				vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
			}
		}

		if (hdr->type == CAMSS_PARAMS_PDAF) {
			const struct camss_params_pdaf *pd =
				(const struct camss_params_pdaf *)hdr;

			if (hdr->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
				params->pdaf_enable = false;
			} else if (tfe_pdaf_valid(pd)) {
				params->pdaf = *pd;
				params->pdaf_valid = true;
				params->pdaf_enable = true;
			} else {
				dev_dbg(dev, "invalid PDAF parameters\n");
			}

			if (output->state == VFE_OUTPUT_ON) {
				tfe_pdaf_program(vfe, params);
				vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
			}
		}

		offset += hdr->size;
		remaining -= hdr->size;
	}

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
	return;

error:
	vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
}

static void tfe_params_work(struct work_struct *work)
{
	struct tfe_params *params = container_of(work, struct tfe_params, work);
	struct tfe_params_buffer *buf;
	unsigned long flags;

	for (;;) {
		spin_lock_irqsave(&params->queue_lock, flags);
		buf = list_first_entry_or_null(&params->pending,
					       struct tfe_params_buffer, queue);
		if (buf)
			list_del(&buf->queue);
		spin_unlock_irqrestore(&params->queue_lock, flags);

		if (!buf)
			break;

		buf->vb.sequence = 0;
		tfe_params_parse(params, &buf->vb.vb2_buf);
	}
}

/* vb2 */

static int tfe_params_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
				  unsigned int *num_planes, unsigned int sizes[],
				  struct device *alloc_devs[])
{
	if (*num_planes)
		return *num_planes == 1 && sizes[0] >= TFE_PARAMS_BUF_SIZE ? 0 : -EINVAL;

	*num_planes = 1;
	sizes[0] = TFE_PARAMS_BUF_SIZE;
	return 0;
}

static void tfe_params_buf_queue(struct vb2_buffer *vb)
{
	struct tfe_params *params = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct tfe_params_buffer *buf = container_of(vbuf, struct tfe_params_buffer, vb);
	unsigned long flags;

	spin_lock_irqsave(&params->queue_lock, flags);
	list_add_tail(&buf->queue, &params->pending);
	spin_unlock_irqrestore(&params->queue_lock, flags);

	schedule_work(&params->work);
}

static int tfe_params_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	return 0;
}

static void tfe_params_stop_streaming(struct vb2_queue *vq)
{
	struct tfe_params *params = vb2_get_drv_priv(vq);
	struct tfe_params_buffer *buf, *tmp;
	unsigned long flags;

	/* Queued parameters still apply */
	flush_work(&params->work);

	spin_lock_irqsave(&params->queue_lock, flags);
	list_for_each_entry_safe(buf, tmp, &params->pending, queue) {
		list_del(&buf->queue);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irqrestore(&params->queue_lock, flags);
}

static const struct vb2_ops tfe_params_vb2_ops = {
	.queue_setup = tfe_params_queue_setup,
	.buf_queue = tfe_params_buf_queue,
	.start_streaming = tfe_params_start_streaming,
	.stop_streaming = tfe_params_stop_streaming,
};

/* V4L2 */

static int tfe_params_querycap(struct file *file, void *fh,
			       struct v4l2_capability *cap)
{
	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm Camera Subsystem", sizeof(cap->card));
	return 0;
}

static int tfe_params_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = V4L2_META_FMT_QCOM_ISP_PARAMS;
	return 0;
}

static int tfe_params_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.meta.dataformat = V4L2_META_FMT_QCOM_ISP_PARAMS;
	f->fmt.meta.buffersize = TFE_PARAMS_BUF_SIZE;
	return 0;
}

static const struct v4l2_ioctl_ops tfe_params_ioctl_ops = {
	.vidioc_querycap = tfe_params_querycap,
	.vidioc_enum_fmt_meta_out = tfe_params_enum_fmt,
	.vidioc_g_fmt_meta_out = tfe_params_g_fmt,
	.vidioc_s_fmt_meta_out = tfe_params_g_fmt,
	.vidioc_try_fmt_meta_out = tfe_params_g_fmt,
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

static const struct v4l2_file_operations tfe_params_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/**
 * vfe_340_params_register - Register the ISP parameters video node of a TFE
 * @vfe: VFE device
 * @v4l2_dev: V4L2 device
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_340_params_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev)
{
	struct device *dev = vfe->camss->dev;
	struct tfe_params *params;
	struct video_device *vdev;
	struct vb2_queue *q;
	int ret;

	params = devm_kzalloc(dev, sizeof(*params), GFP_KERNEL);
	if (!params)
		return -ENOMEM;

	params->scratch = devm_kzalloc(dev, TFE_PARAMS_BUF_SIZE, GFP_KERNEL);
	if (!params->scratch)
		return -ENOMEM;

	params->vfe = vfe;
	mutex_init(&params->lock);
	spin_lock_init(&params->queue_lock);
	INIT_LIST_HEAD(&params->pending);
	INIT_WORK(&params->work, tfe_params_work);

	q = &params->queue;
	q->type = V4L2_BUF_TYPE_META_OUTPUT;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = params;
	q->buf_struct_size = sizeof(struct tfe_params_buffer);
	q->ops = &tfe_params_vb2_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &params->lock;
	q->dev = dev;
	ret = vb2_queue_init(q);
	if (ret)
		goto error;

	vdev = &params->vdev;
	snprintf(vdev->name, sizeof(vdev->name), "msm_vfe%d_params", vfe->id);
	vdev->fops = &tfe_params_fops;
	vdev->ioctl_ops = &tfe_params_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = v4l2_dev;
	vdev->lock = &params->lock;
	vdev->queue = q;
	vdev->vfl_dir = VFL_DIR_TX;
	vdev->device_caps = V4L2_CAP_META_OUTPUT | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, params);

	params->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&vdev->entity, 1, &params->pad);
	if (ret)
		goto error;

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto error_entity;

	vfe->params = params;
	return 0;

error_entity:
	media_entity_cleanup(&vdev->entity);
error:
	mutex_destroy(&params->lock);
	return ret;
}

/**
 * vfe_340_params_unregister - Unregister the ISP parameters video node
 * @vfe: VFE device
 */
void vfe_340_params_unregister(struct vfe_device *vfe)
{
	struct tfe_params *params = tfe_params(vfe);

	if (!params)
		return;

	vb2_video_unregister_device(&params->vdev);
	media_entity_cleanup(&params->vdev.entity);
	cancel_work_sync(&params->work);
	mutex_destroy(&params->lock);
	vfe->params = NULL;
}
