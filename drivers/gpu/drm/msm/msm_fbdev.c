// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include <linux/fb.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_fbdev_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_file.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_prime.h>

#include "msm_drv.h"
#include "msm_gem.h"
#include "msm_kms.h"

static bool fbdev = true;
MODULE_PARM_DESC(fbdev, "Enable fbdev compat layer");
module_param(fbdev, bool, 0600);

/*
 * fbdev funcs, to implement legacy fbdev interface on top of drm driver
 */

FB_GEN_DEFAULT_DEFERRED_SYSMEM_OPS(msm_fbdev,
				   drm_fb_helper_damage_range,
				   drm_fb_helper_damage_area)

static int msm_fbdev_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	struct drm_fb_helper *helper = (struct drm_fb_helper *)info->par;
	struct drm_gem_object *bo = msm_framebuffer_bo(helper->fb, 0);

	return drm_gem_prime_mmap(bo, vma);
}

static void msm_fbdev_fb_destroy(struct fb_info *info)
{
	struct drm_fb_helper *helper = (struct drm_fb_helper *)info->par;
	struct drm_gem_object *bo = msm_framebuffer_bo(helper->fb, 0);

	DBG();

	drm_fb_helper_fini(helper);

	msm_gem_put_vaddr(bo);

	drm_client_buffer_delete(helper->buffer);
	drm_client_release(&helper->client);
}

static const struct fb_ops msm_fb_ops = {
	.owner = THIS_MODULE,
	__FB_DEFAULT_DEFERRED_OPS_RDWR(msm_fbdev),
	DRM_FB_HELPER_DEFAULT_OPS,
	__FB_DEFAULT_DEFERRED_OPS_DRAW(msm_fbdev),
	.fb_mmap = msm_fbdev_mmap,
	.fb_destroy = msm_fbdev_fb_destroy,
};

static int msm_fbdev_fb_dirty(struct drm_fb_helper *helper,
			      struct drm_clip_rect *clip)
{
	struct drm_device *dev = helper->dev;
	int ret;

	/* Call damage handlers only if necessary */
	if (!(clip->x1 < clip->x2 && clip->y1 < clip->y2))
		return 0;

	if (helper->fb->funcs->dirty) {
		ret = helper->fb->funcs->dirty(helper->fb, NULL, 0, 0, clip, 1);
		if (drm_WARN_ONCE(dev, ret, "Dirty helper failed: ret=%d\n", ret))
			return ret;
	}

	return 0;
}

/*
 * The bootloader leaves its splash image in the framebuffer described by a
 * simple-framebuffer node, in reserved memory. Start the fbdev buffer with
 * it, so that the picture stays the same when this driver takes over from
 * simpledrm instead of going black until userspace draws. A "rotation" of
 * 180 in the node says that the bootloader scans the buffer upside down.
 */
static bool msm_fbdev_copy_splash(void *dst, u32 pitch, u32 width, u32 height,
				  u32 fourcc)
{
	struct device_node *np;
	struct resource res;
	u32 w, h, stride, rotation = 0, x, y;
	const char *format;
	bool copied = false;
	void *src;

	if (fourcc != DRM_FORMAT_XRGB8888)
		return false;

	np = of_find_compatible_node(NULL, NULL, "simple-framebuffer");
	if (!np)
		return false;

	if (of_address_to_resource(np, 0, &res) ||
	    of_property_read_u32(np, "width", &w) ||
	    of_property_read_u32(np, "height", &h) ||
	    of_property_read_u32(np, "stride", &stride) ||
	    of_property_read_string(np, "format", &format))
		goto out;

	of_property_read_u32(np, "rotation", &rotation);

	if (w != width || h != height || stride < w * 4 ||
	    (rotation != 0 && rotation != 180) ||
	    resource_size(&res) < (resource_size_t)stride * h ||
	    (strcmp(format, "a8r8g8b8") && strcmp(format, "x8r8g8b8")))
		goto out;

	src = memremap(res.start, resource_size(&res), MEMREMAP_WC);
	if (!src)
		goto out;

	for (y = 0; y < h; y++) {
		if (!rotation) {
			memcpy(dst + y * pitch, src + y * stride, w * 4);
			continue;
		}

		u32 *d = dst + y * pitch;
		const u32 *s = src + (h - 1 - y) * stride;

		for (x = 0; x < w; x++)
			d[x] = s[w - 1 - x];
	}

	memunmap(src);
	copied = true;
out:
	of_node_put(np);
	return copied;
}

struct msm_fbdev_splash {
	struct work_struct work;
	struct drm_fb_helper *helper;
};

static void msm_fbdev_splash_work(struct work_struct *work)
{
	struct msm_fbdev_splash *splash =
		container_of(work, struct msm_fbdev_splash, work);
	struct drm_device *dev = splash->helper->dev;

	drm_fb_helper_restore_fbdev_mode_unlocked(splash->helper, false);
	drm_dev_put(dev);
	kfree(splash);
}

/*
 * Without fbcon, or until a deferred fbcon takes over at the first console
 * output, nothing sets a mode on the fbdev buffer, and the display stays off
 * until userspace commits: show the splash right away. The commit gives way
 * to a DRM master, if one is already there.
 */
static void msm_fbdev_show_splash(struct drm_fb_helper *helper)
{
	struct msm_fbdev_splash *splash;

	if (IS_ENABLED(CONFIG_FRAMEBUFFER_CONSOLE) &&
	    !IS_ENABLED(CONFIG_FRAMEBUFFER_CONSOLE_DEFERRED_TAKEOVER))
		return;

	splash = kzalloc(sizeof(*splash), GFP_KERNEL);
	if (!splash)
		return;

	splash->helper = helper;
	drm_dev_get(helper->dev);
	INIT_WORK(&splash->work, msm_fbdev_splash_work);
	schedule_work(&splash->work);
}

static const struct drm_fb_helper_funcs msm_fbdev_helper_funcs = {
	.fb_dirty = msm_fbdev_fb_dirty,
};

int msm_fbdev_driver_fbdev_probe(struct drm_fb_helper *helper,
				 struct drm_fb_helper_surface_size *sizes)
{
	struct drm_client_dev *client = &helper->client;
	struct drm_device *dev = client->dev;
	struct drm_file *file = client->file;
	struct msm_drm_private *priv = dev->dev_private;
	struct fb_info *fbi = helper->info;
	const struct drm_format_info *format;
	u32 fourcc, pitch, handle;
	u64 size;
	struct drm_gem_object *bo;
	struct drm_client_buffer *buffer;
	uint64_t paddr;
	int ret;

	DBG("create fbdev: %dx%d@%d (%dx%d)", sizes->surface_width,
			sizes->surface_height, sizes->surface_bpp,
			sizes->fb_width, sizes->fb_height);

	fourcc = drm_mode_legacy_fb_format(sizes->surface_bpp, sizes->surface_depth);
	format = drm_get_format_info(dev, fourcc, DRM_FORMAT_MOD_LINEAR);
	/* adreno needs pitch aligned to 32 pixels: */
	pitch = drm_format_info_min_pitch(format, 0, ALIGN(sizes->surface_width, 32));
	size = ALIGN(pitch * sizes->surface_height, PAGE_SIZE);

	/* allocate backing bo */
	DBG("allocating %llu bytes for fb %d", size, dev->primary->index);
	bo = msm_gem_new(dev, size, MSM_BO_SCANOUT | MSM_BO_WC | MSM_BO_STOLEN, NULL);
	if (IS_ERR(bo)) {
		drm_warn(dev, "could not allocate stolen bo\n");
		/* try regular bo: */
		bo = msm_gem_new(dev, size, MSM_BO_SCANOUT | MSM_BO_WC, NULL);
		if (IS_ERR(bo)) {
			drm_err(dev, "failed to allocate buffer object\n");
			return PTR_ERR(bo);
		}
	}

	msm_gem_object_set_name(bo, "stolenfb");

	ret = drm_gem_handle_create(file, bo, &handle);
	if (ret)
		goto err_drm_gem_object_put;

	buffer = drm_client_buffer_create(client, sizes->surface_width, sizes->surface_height,
					  fourcc, handle, pitch);
	if (IS_ERR(buffer)) {
		ret = PTR_ERR(buffer);
		goto err_drm_gem_handle_delete;
	}

	/*
	 * NOTE: if we can be guaranteed to be able to map buffer
	 * in panic (ie. lock-safe, etc) we could avoid pinning the
	 * buffer now:
	 */
	ret = msm_gem_get_and_pin_iova(bo, priv->kms->vm, &paddr);
	if (ret) {
		drm_err(dev, "failed to get buffer obj iova: %d\n", ret);
		goto err_drm_client_buffer_delete;
	}

	DBG("fbi=%p, dev=%p", fbi, dev);

	helper->funcs = &msm_fbdev_helper_funcs;
	helper->buffer = buffer;
	helper->fb = buffer->fb;

	fbi->fbops = &msm_fb_ops;
	fbi->flags |= FBINFO_VIRTFB; /* system memory */

	drm_fb_helper_fill_info(fbi, helper, sizes);

	fbi->screen_buffer = msm_gem_get_vaddr(bo);
	if (IS_ERR(fbi->screen_buffer)) {
		ret = PTR_ERR(fbi->screen_buffer);
		goto err_msm_gem_unpin;
	}
	fbi->screen_size = bo->size;
	fbi->fix.smem_start = paddr;
	fbi->fix.smem_len = bo->size;

	if (msm_fbdev_copy_splash(fbi->screen_buffer, pitch, sizes->surface_width,
				  sizes->surface_height, fourcc))
		msm_fbdev_show_splash(helper);

	DBG("par=%p, %dx%d", fbi->par, fbi->var.xres, fbi->var.yres);
	DBG("allocated %dx%d fb", buffer->fb->width, buffer->fb->height);

	/* The handle is only needed for creating the framebuffer. */
	drm_gem_handle_delete(file, handle);

	/* The framebuffer still holds a reference on the GEM object. */
	drm_gem_object_put(bo);

	return 0;

err_msm_gem_unpin:
	msm_gem_unpin_iova(bo, priv->kms->vm);
	msm_gem_vma_put(bo);
err_drm_client_buffer_delete:
	drm_client_buffer_delete(buffer);
err_drm_gem_handle_delete:
	drm_gem_handle_delete(file, handle);
err_drm_gem_object_put:
	drm_gem_object_put(bo);
	return ret;
}
