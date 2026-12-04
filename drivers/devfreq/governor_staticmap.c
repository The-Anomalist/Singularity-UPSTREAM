// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "governor-static-map: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/clk.h>
#include <linux/devfreq.h>
#include "governor.h"

struct core_dev_map {
	unsigned int core_mhz;
	unsigned int target_freq;
};

struct static_map_gov {
	struct device		*dev;
	struct device_node	*of_node;
	struct clk		*dev_clk;
	unsigned long		dev_clk_cur_freq;
	struct notifier_block	clock_change_nb;
	struct core_dev_map	*freq_map;
	struct devfreq_governor	*gov;
	struct devfreq		*df;
	bool			mon_started;
	bool			notifier_registered;
	struct list_head	list;
	void			*orig_data;
	unsigned long		resume_freq;
};

static LIST_HEAD(static_map_list);
static DEFINE_MUTEX(static_map_lock);
static DEFINE_MUTEX(registration_lock);
static int static_use_cnt;

static struct static_map_gov *find_static_map_node(struct devfreq *df)
{
	struct static_map_gov *node, *found = NULL;

	mutex_lock(&static_map_lock);
	list_for_each_entry(node, &static_map_list, list)
		if (node->of_node == df->dev.parent->of_node) {
			found = node;
			break;
		}
	mutex_unlock(&static_map_lock);

	return found;
}

static unsigned long core_to_dev_freq(struct static_map_gov *d,
		unsigned long coref)
{
	struct core_dev_map *map = d->freq_map;
	unsigned long freq = 0;

	if (!map || !coref)
		goto out;

	/* Start with the first non-zero freq map entry */
	map++;
	while (map->core_mhz && map->core_mhz != coref)
		map++;
	if (!map->core_mhz)
		map--;
	freq = map->target_freq;

out:
	pr_debug("core freq: %lu -> target: %lu\n", coref, freq);
	return freq;
}

#define NUM_COLS	2
static struct core_dev_map *init_core_dev_map(struct device *dev,
					struct device_node *of_node,
					char *prop_name)
{
	int len, nf, i, j;
	u32 data;
	struct core_dev_map *tbl;
	int ret;

	if (!of_node)
		of_node = dev->of_node;

	if (!of_find_property(of_node, prop_name, &len))
		return NULL;
	if (len <= 0 || len % sizeof(data))
		return NULL;

	len /= sizeof(data);

	if (len % NUM_COLS || len < 2 * NUM_COLS)
		return NULL;
	nf = len / NUM_COLS;

	tbl = devm_kcalloc(dev, nf + 1, sizeof(*tbl),
			   GFP_KERNEL);
	if (!tbl)
		return NULL;

	for (i = 0, j = 0; i < nf; i++, j += 2) {
		ret = of_property_read_u32_index(of_node, prop_name, j,
				&data);
		if (ret) {
			dev_err(dev,
				"Couldn't read the core-dev freq table %d\n",
									ret);
			return NULL;
		}
		if ((!i && data) ||
		    (i && data <= tbl[i - 1].core_mhz)) {
			dev_err(dev,
				"Invalid static-map clock entry %d: %u\n",
				i, data);
			return NULL;
		}

		tbl[i].core_mhz = data;

		ret = of_property_read_u32_index(of_node, prop_name, j + 1,
				&data);
		if (ret) {
			dev_err(dev,
				"Couldn't read the core-dev freq table %d\n",
									ret);
			return NULL;
		}
		tbl[i].target_freq = data;
		pr_debug("Entry%d DEV:%u, Target:%u\n", i, tbl[i].core_mhz,
				tbl[i].target_freq);
	}
	tbl[i].core_mhz = 0;

	return tbl;
}
static int devfreq_static_map_get_freq(struct devfreq *df,
					unsigned long *freq)
{
	struct static_map_gov *gov_node = df->data;

	*freq = core_to_dev_freq(gov_node, gov_node->dev_clk_cur_freq);

	return 0;
}
static int devfreq_clock_change_notify_cb(
		struct notifier_block *nb,
		unsigned long action, void *ptr)
{
	struct clk_notifier_data *data = ptr;
	struct static_map_gov *d;
	struct devfreq *df;
	int ret;

	if (action != POST_RATE_CHANGE)
		return NOTIFY_OK;

	if (!data || IS_ERR_VALUE(data->new_rate))
		return NOTIFY_OK;

	d = container_of(nb, struct static_map_gov,
			 clock_change_nb);

	df = READ_ONCE(d->df);
	if (!df)
		return NOTIFY_OK;

	mutex_lock(&df->lock);

	if (df->governor_data_detached || df->data != d)
		goto unlock;

	d->dev_clk_cur_freq = data->new_rate / 1000;

	ret = update_devfreq(df);
	if (ret == -EAGAIN)
		df->governor_update_pending = true;
	if (ret)
		dev_err_ratelimited(d->dev,
			"Unable to update freq on request %d\n", ret);

unlock:
	mutex_unlock(&df->lock);
	return NOTIFY_OK;
}

static int devfreq_static_map_ev_handler(
		struct devfreq *df,
		unsigned int event, void *data)
{
	struct static_map_gov *d;
	unsigned long previous;
	int ret = 0;

	d = find_static_map_node(df);
	if (!d)
		return -ENODEV;

	switch (event) {
	case DEVFREQ_GOV_START:
		mutex_lock(&df->lock);
		if (d->df) {
			mutex_unlock(&df->lock);
			return -EBUSY;
		}

		d->clock_change_nb.notifier_call =
			devfreq_clock_change_notify_cb;
		d->orig_data = df->data;
		df->data = d;
		df->governor_data_detached = true;
		WRITE_ONCE(d->df, df);
		mutex_unlock(&df->lock);

		ret = clk_notifier_register(d->dev_clk,
					    &d->clock_change_nb);

		mutex_lock(&df->lock);
		if (ret) {
			df->data = d->orig_data;
			d->orig_data = NULL;
			WRITE_ONCE(d->df, NULL);
		} else {
			d->notifier_registered = true;
			df->governor_data_detached = false;
		}
		mutex_unlock(&df->lock);
		break;

	case DEVFREQ_GOV_STOP:
		if (d->notifier_registered) {
			ret = clk_notifier_unregister(d->dev_clk,
						      &d->clock_change_nb);
			if (ret)
				return ret;
			d->notifier_registered = false;
		}

		mutex_lock(&df->lock);
		df->governor_data_detached = true;
		df->data = d->orig_data;
		d->orig_data = NULL;
		d->resume_freq = 0;
		WRITE_ONCE(d->df, NULL);
		mutex_unlock(&df->lock);
		break;

	case DEVFREQ_GOV_SUSPEND:
		if (d->notifier_registered) {
			ret = clk_notifier_unregister(d->dev_clk,
						      &d->clock_change_nb);
			if (ret)
				return ret;
			d->notifier_registered = false;
		}

		mutex_lock(&df->lock);
		d->resume_freq = d->dev_clk_cur_freq;
		d->dev_clk_cur_freq = 0;
		ret = update_devfreq(df);
		if (ret)
			d->dev_clk_cur_freq = d->resume_freq;
		mutex_unlock(&df->lock);

		if (ret) {
			int restore;

			restore = clk_notifier_register(d->dev_clk,
							&d->clock_change_nb);
			if (!restore)
				d->notifier_registered = true;
			else
				dev_err(d->dev,
					"Notifier recovery failed: %d\n",
					restore);
		}
		break;

	case DEVFREQ_GOV_RESUME:
		if (!d->notifier_registered) {
			ret = clk_notifier_register(d->dev_clk,
						    &d->clock_change_nb);
			if (ret)
				return ret;
			d->notifier_registered = true;
		}

		mutex_lock(&df->lock);
		previous = d->dev_clk_cur_freq;
		d->dev_clk_cur_freq = d->resume_freq;
		ret = update_devfreq(df);
		if (ret)
			d->dev_clk_cur_freq = previous;
		else
			d->resume_freq = 0;
		mutex_unlock(&df->lock);

		if (ret) {
			int restore;

			restore = clk_notifier_unregister(d->dev_clk,
							  &d->clock_change_nb);
			if (!restore)
				d->notifier_registered = false;
			else
				dev_err(d->dev,
					"Notifier rollback failed: %d\n",
					restore);
		}
		break;

	default:
		break;
	}

	return ret;
}
static struct devfreq_governor devfreq_gov_static_map = {
	.name = "static_map",
	.get_target_freq = devfreq_static_map_get_freq,
	.event_handler = devfreq_static_map_ev_handler,
};

static void static_map_put_node(void *data)
{
	of_node_put(data);
}

static int gov_static_map_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct static_map_gov *d, *existing;
	int ret;
	const char *dev_clk_name;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;

	ret = of_property_read_string(dev->of_node, "qcom,dev_clk",
							&dev_clk_name);
	if (ret) {
		dev_err(&pdev->dev,
			"Failed to read device clock name %d\n", ret);
		return ret;
	}
	d->dev_clk = devm_clk_get(dev, dev_clk_name);
	if (IS_ERR(d->dev_clk))
		return PTR_ERR(d->dev_clk);

	d->of_node = of_parse_phandle(dev->of_node, "qcom,target-dev", 0);
	if (!d->of_node) {
		dev_err(dev, "Couldn't find a target device.\n");
		ret = -ENODEV;
		return ret;
	}

	ret = devm_add_action_or_reset(dev, static_map_put_node,
				       d->of_node);
	if (ret)
		return ret;

	d->freq_map = init_core_dev_map(dev, NULL, "qcom,core-dev-table");
	if (!d->freq_map) {
		dev_err(dev, "Couldn't find the core-dev freq table!\n");
		return -EINVAL;
	}
	INIT_LIST_HEAD(&d->list);
	mutex_lock(&registration_lock);

	mutex_lock(&static_map_lock);
	list_for_each_entry(existing, &static_map_list, list) {
		if (existing->of_node == d->of_node) {
			mutex_unlock(&static_map_lock);
			mutex_unlock(&registration_lock);
			return -EEXIST;
		}
	}

	list_add_tail(&d->list, &static_map_list);
	mutex_unlock(&static_map_lock);
	d->gov = &devfreq_gov_static_map;
	if (!static_use_cnt)
		ret = devfreq_add_governor(&devfreq_gov_static_map);
	if (ret)
		dev_err(dev, "Failed to add governor %d\n", ret);
	if (!ret) {
		static_use_cnt++;
	} else {
		mutex_lock(&static_map_lock);
		list_del_init(&d->list);
		mutex_unlock(&static_map_lock);
	}
	mutex_unlock(&registration_lock);

	return ret;
}

static const struct of_device_id static_map_match_table[] = {
	{ .compatible = "qcom,static-map"},
	{}
};

static struct platform_driver gov_static_map_driver = {
	.probe = gov_static_map_probe,
	.driver = {
		.name = "static-map",
		.of_match_table = static_map_match_table,
		.suppress_bind_attrs = true,
	},
};

module_platform_driver(gov_static_map_driver);
MODULE_DESCRIPTION("STATIC MAP GOVERNOR FOR DDR");
MODULE_LICENSE("GPL v2");
