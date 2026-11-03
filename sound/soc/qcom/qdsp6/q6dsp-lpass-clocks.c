// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020, Linaro Limited

#include <linux/err.h>
#include <linux/init.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <dt-bindings/sound/qcom,q6dsp-lpass-ports.h>
#include "q6dsp-lpass-clocks.h"

#define Q6DSP_MAX_CLK_ID			105
#define Q6DSP_LPASS_CLK_ROOT_DEFAULT		0


struct q6dsp_clk {
	struct device *dev;
	int q6dsp_clk_id;
	int attributes;
	int rate;
	uint32_t handle;
	struct clk_hw hw;
};

#define to_q6dsp_clk(_hw) container_of(_hw, struct q6dsp_clk, hw)

struct q6dsp_cc {
	struct device *dev;
	struct q6dsp_clk *clks[Q6DSP_MAX_CLK_ID];
	const struct q6dsp_clk_desc *desc;
	struct work_struct consumers_work;
	bool restarted;
};

/*
 * Whether these clocks were registered before, by a previous binding: on the
 * first one the users are probed as usual, on the later ones (after a DSP
 * restart) they have to be bound again.
 */
static bool q6dsp_clocks_registered;

static int clk_q6dsp_prepare(struct clk_hw *hw)
{
	struct q6dsp_clk *clk = to_q6dsp_clk(hw);
	struct q6dsp_cc *cc = dev_get_drvdata(clk->dev);

	return cc->desc->lpass_set_clk(clk->dev, clk->q6dsp_clk_id, clk->attributes,
				     Q6DSP_LPASS_CLK_ROOT_DEFAULT, clk->rate);
}

static void clk_q6dsp_unprepare(struct clk_hw *hw)
{
	struct q6dsp_clk *clk = to_q6dsp_clk(hw);
	struct q6dsp_cc *cc = dev_get_drvdata(clk->dev);

	cc->desc->lpass_set_clk(clk->dev, clk->q6dsp_clk_id, clk->attributes,
			      Q6DSP_LPASS_CLK_ROOT_DEFAULT, 0);
}

static int clk_q6dsp_set_rate(struct clk_hw *hw, unsigned long rate,
			      unsigned long parent_rate)
{
	struct q6dsp_clk *clk = to_q6dsp_clk(hw);

	clk->rate = rate;

	return 0;
}

static unsigned long clk_q6dsp_recalc_rate(struct clk_hw *hw,
					   unsigned long parent_rate)
{
	struct q6dsp_clk *clk = to_q6dsp_clk(hw);

	return clk->rate;
}

static int clk_q6dsp_determine_rate(struct clk_hw *hw,
				    struct clk_rate_request *req)
{
	return 0;
}

static const struct clk_ops clk_q6dsp_ops = {
	.prepare	= clk_q6dsp_prepare,
	.unprepare	= clk_q6dsp_unprepare,
	.set_rate	= clk_q6dsp_set_rate,
	.determine_rate = clk_q6dsp_determine_rate,
	.recalc_rate	= clk_q6dsp_recalc_rate,
};

static int clk_vote_q6dsp_block(struct clk_hw *hw)
{
	struct q6dsp_clk *clk = to_q6dsp_clk(hw);
	struct q6dsp_cc *cc = dev_get_drvdata(clk->dev);

	return cc->desc->lpass_vote_clk(clk->dev, clk->q6dsp_clk_id,
				  clk_hw_get_name(&clk->hw), &clk->handle);
}

static void clk_unvote_q6dsp_block(struct clk_hw *hw)
{
	struct q6dsp_clk *clk = to_q6dsp_clk(hw);
	struct q6dsp_cc *cc = dev_get_drvdata(clk->dev);

	cc->desc->lpass_unvote_clk(clk->dev, clk->q6dsp_clk_id, clk->handle);
}

static const struct clk_ops clk_vote_q6dsp_ops = {
	.prepare	= clk_vote_q6dsp_block,
	.unprepare	= clk_unvote_q6dsp_block,
};


static struct clk_hw *q6dsp_of_clk_hw_get(struct of_phandle_args *clkspec,
					  void *data)
{
	struct q6dsp_cc *cc = data;
	unsigned int idx = clkspec->args[0];
	unsigned int attr = clkspec->args[1];

	if (idx >= Q6DSP_MAX_CLK_ID || attr > LPASS_CLK_ATTRIBUTE_COUPLE_DIVISOR) {
		dev_err(cc->dev, "Invalid clk specifier (%d, %d)\n", idx, attr);
		return ERR_PTR(-EINVAL);
	}

	if (cc->clks[idx]) {
		cc->clks[idx]->attributes = attr;
		return &cc->clks[idx]->hw;
	}

	return ERR_PTR(-ENOENT);
}

/*
 * This device lives below the APR services, which come and go with the DSP,
 * so fw_devlink links the users of these clocks (the LPASS codec macros and
 * the LPI pin controller) to the remoteproc device instead, which stays bound
 * across a DSP restart. The users then kept clocks without a provider and,
 * once the DSP was back, accessed their registers unclocked, which hangs the
 * bus. Link the users to this device: the driver core unbinds them before
 * these clocks go away. When the clocks come back, bind the users again and
 * the devices that depend on them (SoundWire, codecs, sound card).
 */
static bool q6dsp_clock_is_consumer(struct device_node *np, struct device *dev)
{
	struct of_phandle_iterator it;
	int err;

	of_for_each_phandle(&it, err, np, "clocks", "#clock-cells", 0) {
		if (it.node == dev->of_node) {
			of_node_put(it.node);
			return true;
		}
	}

	return false;
}

static void q6dsp_clock_consumers_work(struct work_struct *work)
{
	struct q6dsp_cc *cc = container_of(work, struct q6dsp_cc, consumers_work);
	struct device *dev = cc->dev;
	struct platform_device *pdev;
	struct device_node *np;
	bool rebound = false;

	for_each_node_with_property(np, "clocks") {
		if (!of_device_is_available(np) || !q6dsp_clock_is_consumer(np, dev))
			continue;

		pdev = of_find_device_by_node(np);
		if (!pdev)
			continue;

		if (cc->restarted && !device_is_bound(&pdev->dev)) {
			if (device_attach(&pdev->dev) > 0)
				rebound = true;
		}

		/* Also for a user still probing: the link activates when it binds */
		if (!device_link_add(&pdev->dev, dev, DL_FLAG_AUTOREMOVE_SUPPLIER))
			dev_warn(dev, "cannot link %s\n", dev_name(&pdev->dev));

		put_device(&pdev->dev);
	}

	if (rebound && bus_rescan_devices(&platform_bus_type))
		dev_dbg(dev, "rescan of the platform bus failed\n");
}

static void q6dsp_clock_cancel_work(void *data)
{
	struct q6dsp_cc *cc = data;

	cancel_work_sync(&cc->consumers_work);
}

int q6dsp_clock_dev_probe(struct platform_device *pdev)
{
	struct q6dsp_cc *cc;
	struct device *dev = &pdev->dev;
	const struct q6dsp_clk_init *q6dsp_clks;
	const struct q6dsp_clk_desc *desc;
	int i, ret;

	cc = devm_kzalloc(dev, sizeof(*cc), GFP_KERNEL);
	if (!cc)
		return -ENOMEM;

	desc = of_device_get_match_data(&pdev->dev);
	if (!desc)
		return -EINVAL;

	cc->desc = desc;
	cc->dev = dev;
	q6dsp_clks = desc->clks;

	/*
	 * Registering a clock can already prepare it: when the DSP restarts,
	 * the clocks of the LPASS codecs stay prepared, become orphans while
	 * this driver is unbound, and are reparented to the new clocks here.
	 * The clock ops need the driver data by then.
	 */
	dev_set_drvdata(dev, cc);

	for (i = 0; i < desc->num_clks; i++) {
		unsigned int id = q6dsp_clks[i].clk_id;
		struct clk_init_data init = {
			.name =  q6dsp_clks[i].name,
		};
		struct q6dsp_clk *clk;

		clk = devm_kzalloc(dev, sizeof(*clk), GFP_KERNEL);
		if (!clk)
			return -ENOMEM;

		clk->dev = dev;
		clk->q6dsp_clk_id = q6dsp_clks[i].q6dsp_clk_id;
		clk->rate = q6dsp_clks[i].rate;
		clk->hw.init = &init;

		if (clk->rate)
			init.ops = &clk_q6dsp_ops;
		else
			init.ops = &clk_vote_q6dsp_ops;

		cc->clks[id] = clk;

		ret = devm_clk_hw_register(dev, &clk->hw);
		if (ret)
			return ret;
	}

	ret = devm_of_clk_add_hw_provider(dev, q6dsp_of_clk_hw_get, cc);
	if (ret)
		return ret;

	cc->restarted = q6dsp_clocks_registered;
	q6dsp_clocks_registered = true;

	/* Once this device is bound: see q6dsp_clock_consumers_work() */
	INIT_WORK(&cc->consumers_work, q6dsp_clock_consumers_work);
	ret = devm_add_action(dev, q6dsp_clock_cancel_work, cc);
	if (ret)
		return ret;

	schedule_work(&cc->consumers_work);

	return 0;
}
EXPORT_SYMBOL_GPL(q6dsp_clock_dev_probe);
