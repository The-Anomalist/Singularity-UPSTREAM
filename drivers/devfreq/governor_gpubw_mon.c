// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/devfreq.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/msm_adreno_devfreq.h>
#include <linux/of_platform.h>
#include <linux/slab.h>

#include "devfreq_trace.h"
#include "governor.h"

#define MIN_BUSY                1000
#define LONG_FLOOR              10

/*
 * Keep GPU busmon sampling short enough to react within a frame window.
 * 50 seconds effectively freezes AB adaptation for bursty workloads.
 */
#define HIST                    5
#define TARGET                  80
#define CAP                     75
#define WAIT_THRESHOLD          5
/* AB vote is in multiple of BW_STEP Mega bytes */
#define BW_STEP                 64

static void _update_cutoff(struct devfreq_msm_adreno_tz_data *priv,
					unsigned int norm_max)
{
	int i;

	priv->bus.max = norm_max;
	for (i = 0; i < priv->bus.num; i++) {
		priv->bus.up[i] = div_u64((u64)priv->bus.p_up[i] * norm_max, 100);
		priv->bus.down[i] = div_u64((u64)priv->bus.p_down[i] * norm_max, 100);
	}
}

static inline int devfreq_get_freq_level(struct devfreq *devfreq,
	unsigned long freq)
{
	int lev;

	for (lev = 0; lev < devfreq->profile->max_state; lev++)
		if (freq == devfreq->profile->freq_table[lev])
			return lev;

	return -EINVAL;
}

static ssize_t cur_ab_show(struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *bus_profile = container_of(
					(df->profile),
					struct msm_busmon_extended_profile,
					profile);

	ssize_t ret;

	mutex_lock(&df->lock);
	ret = scnprintf(buf, PAGE_SIZE, "%llu\n",
			bus_profile->ab_mbytes);
	mutex_unlock(&df->lock);

	return ret;
}

static ssize_t sampling_interval_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *bus_profile = container_of(
					(df->profile),
					struct msm_busmon_extended_profile,
					profile);

	ssize_t ret;

	mutex_lock(&df->lock);
	ret = scnprintf(buf, PAGE_SIZE, "%d\n",
			bus_profile->sampling_ms);
	mutex_unlock(&df->lock);

	return ret;
}

static ssize_t sampling_interval_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf, size_t count)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *bus_profile = container_of(
					(df->profile),
					struct msm_busmon_extended_profile,
					profile);
	u32 value;
	int ret;

	ret = kstrtou32(buf, 0, &value);
	if (ret)
		return ret;

	mutex_lock(&df->lock);
	bus_profile->sampling_ms = value;
	mutex_unlock(&df->lock);

	return count;
}

static DEVICE_ATTR_RW(sampling_interval);
static DEVICE_ATTR_RO(cur_ab);

static const struct device_attribute *gpubw_attr_list[] = {
	&dev_attr_sampling_interval,
	&dev_attr_cur_ab,
	NULL
};

static int devfreq_gpubw_get_target(struct devfreq *df,
		unsigned long *freq)
{

	struct devfreq_msm_adreno_tz_data *priv = df->data;
	struct msm_busmon_extended_profile *bus_profile = container_of(
			(df->profile),
			struct msm_busmon_extended_profile,
			profile);
	struct devfreq_dev_status *stats = &df->last_status;
	struct xstats b = { 0 };
	int result;
	int level = 0;
	int act_level;
	int norm_max_cycles;
	int norm_cycles;
	int wait_active_percent;
	int gpu_percent;
	/*
	 * Normalized AB should at max usage be the gpu_bimc frequency in MHz.
	 * Start with a reasonable value and let the system push it up to max.
	 */
	static int norm_ab_max = 300;
	int norm_ab;
	unsigned long ab_mbytes = 0;

	if (!priv)
		return -EINVAL;

	{
		void *old_private = stats->private_data;

		stats->private_data = &b;
		result = devfreq_update_stats(df);
		stats->private_data = old_private;
	}

	if (result)
		return result;

	*freq = stats->current_frequency;

	level = devfreq_get_freq_level(df, *freq);
	if (level < 0)
		return level;

	if (!priv->bus.num || !priv->bus.index ||
	    !priv->bus.up || !priv->bus.down)
		return -EINVAL;

	priv->bus.total_time += stats->total_time;
	priv->bus.gpu_time += stats->busy_time;
	priv->bus.ram_time += b.ram_time;
	priv->bus.ram_wait += b.ram_wait;

	if (!priv->bus.total_time ||
	    priv->bus.total_time < bus_profile->sampling_ms)
		return result;

	norm_max_cycles = div64_u64(priv->bus.ram_time * 100,
				    priv->bus.total_time);
	norm_cycles = div64_u64((priv->bus.ram_time + priv->bus.ram_wait) * 100,
				priv->bus.total_time);

	if (priv->bus.ram_wait == 0)
		wait_active_percent = 0;
	else if (priv->bus.ram_time == 0)
		wait_active_percent = 100;
	else
		wait_active_percent = div64_u64(priv->bus.ram_wait * 100,
						priv->bus.ram_time);

	gpu_percent = div64_u64(priv->bus.gpu_time * 100,
				priv->bus.total_time);

	/*
	 * If there's a new high watermark, update the cutoffs and send the
	 * FAST hint, provided that we are using a floating watermark.
	 * Otherwise check the current value against the current
	 * cutoffs.
	 */
	if (norm_max_cycles > priv->bus.max && priv->bus.floating) {
		_update_cutoff(priv, norm_max_cycles);
		bus_profile->flag = DEVFREQ_FLAG_FAST_HINT;
	} else {
		/* GPU votes for IB not AB so don't under vote the system */
		norm_cycles = (100 * norm_cycles) / TARGET;
		act_level = priv->bus.index[level] + b.mod;
		act_level = (act_level < 0) ? 0 : act_level;
		act_level = (act_level >= priv->bus.num) ?
		(priv->bus.num - 1) : act_level;
		if (wait_active_percent > WAIT_THRESHOLD ||
				(norm_cycles > priv->bus.up[act_level] &&
				 gpu_percent > CAP))
			bus_profile->flag = DEVFREQ_FLAG_FAST_HINT;
		else if (norm_cycles < priv->bus.down[act_level] && level)
			bus_profile->flag = DEVFREQ_FLAG_SLOW_HINT;
	}

	/* Calculate the AB vote based on bus width if defined */
	if (priv->bus.width) {
		norm_ab = div64_u64(priv->bus.ram_time * 100,
				    priv->bus.total_time);
		/* Calculate AB in Mega Bytes and roundup in BW_STEP */
		ab_mbytes = ((u64)norm_ab * priv->bus.width *
			     1000000ULL) >> 20;
		bus_profile->ab_mbytes = roundup(ab_mbytes, BW_STEP);
	} else if (bus_profile->flag) {
		/* Re-calculate the AB percentage for a new IB vote */
		norm_ab = div64_u64(priv->bus.ram_time * 100,
				    priv->bus.total_time);
		if (norm_ab > norm_ab_max)
			norm_ab_max = norm_ab;
		bus_profile->percent_ab = (100 * norm_ab) / norm_ab_max;
	}

	priv->bus.total_time = 0;
	priv->bus.gpu_time = 0;
	priv->bus.ram_time = 0;
	priv->bus.ram_wait = 0;

	return result;
}

static void gpubw_free_tables(
		struct devfreq_msm_adreno_tz_data *priv)
{
	kfree(priv->bus.up);
	kfree(priv->bus.down);
	kfree(priv->bus.p_up);
	kfree(priv->bus.p_down);

	priv->bus.up = NULL;
	priv->bus.down = NULL;
	priv->bus.p_up = NULL;
	priv->bus.p_down = NULL;
}

static int gpubw_start(struct devfreq *devfreq)
{
	struct devfreq_msm_adreno_tz_data *priv;

	struct msm_busmon_extended_profile *bus_profile = container_of(
					(devfreq->profile),
					struct msm_busmon_extended_profile,
					profile);
	unsigned int t1, t2 = 2 * HIST;
	int i, ret;


	priv = bus_profile->private_data;

	if (!priv || !priv->bus.num || !priv->bus.ib ||
	    !priv->bus.index ||
	    !priv->bus.ib[priv->bus.num - 1])
		return -EINVAL;

	if (priv->bus.up || priv->bus.down ||
	    priv->bus.p_up || priv->bus.p_down)
		return -EBUSY;

	priv->bus.up = kcalloc(priv->bus.num,
				sizeof(*priv->bus.up), GFP_KERNEL);
	priv->bus.down = kcalloc(priv->bus.num,
				sizeof(*priv->bus.down), GFP_KERNEL);
	priv->bus.p_up = kcalloc(priv->bus.num,
				sizeof(*priv->bus.p_up), GFP_KERNEL);
	priv->bus.p_down = kcalloc(priv->bus.num,
				sizeof(*priv->bus.p_down), GFP_KERNEL);

	if (!priv->bus.up || !priv->bus.down ||
	    !priv->bus.p_up || !priv->bus.p_down) {
		ret = -ENOMEM;
		goto free_tables;
	}

	/* Set up the cut-over percentages for the bus calculation. */
	for (i = 0; i < priv->bus.num; i++) {
		t1 = div64_u64(100ULL * priv->bus.ib[i],
				priv->bus.ib[priv->bus.num - 1]);
		priv->bus.p_up[i] = t1 > HIST ?
					t1 - HIST : 0;
		priv->bus.p_down[i] = t2 > 2 * HIST ?
					t2 - 2 * HIST : 0;
		t2 = t1;
	}
	/* Set the upper-most and lower-most bounds correctly. */
	priv->bus.p_down[0] = 0;
	if (priv->bus.num > 1)
		priv->bus.p_down[1] =
			max_t(s32, priv->bus.p_down[1], 2 * HIST);
	if (priv->bus.num >= 1)
		priv->bus.p_up[priv->bus.num - 1] = 100;
	_update_cutoff(priv, priv->bus.max);

	mutex_lock(&devfreq->lock);
	bus_profile->sampling_ms = LONG_FLOOR;
	mutex_unlock(&devfreq->lock);

	for (i = 0; gpubw_attr_list[i] != NULL; i++) {
		ret = device_create_file(&devfreq->dev,
					 gpubw_attr_list[i]);
		if (ret)
			goto remove_attrs;
	}

	mutex_lock(&devfreq->lock);
	devfreq->data = priv;
	devfreq->governor_data_detached = false;
	mutex_unlock(&devfreq->lock);
	return 0;

remove_attrs:
	while (i--)
		device_remove_file(&devfreq->dev,
				   gpubw_attr_list[i]);
free_tables:
	gpubw_free_tables(priv);
	return ret;
}

static int gpubw_stop(struct devfreq *devfreq)
{
	struct devfreq_msm_adreno_tz_data *priv;
	int i;

	mutex_lock(&devfreq->lock);
	devfreq->governor_data_detached = true;
	priv = devfreq->data;
	mutex_unlock(&devfreq->lock);

	for (i = 0; gpubw_attr_list[i] != NULL; i++)
		device_remove_file(&devfreq->dev, gpubw_attr_list[i]);

	mutex_lock(&devfreq->lock);
	if (priv)
		gpubw_free_tables(priv);
	devfreq->data = NULL;
	mutex_unlock(&devfreq->lock);
	return 0;
}

static int devfreq_gpubw_event_handler(struct devfreq *devfreq,
				unsigned int event, void *data)
{
	int result = 0;
	struct device_node *node = devfreq->dev.parent->of_node;

	/*
	 * We want to restrict this governor be set only for
	 * gpu devfreq devices.
	 */
	if (!of_device_is_compatible(node, "qcom,kgsl-busmon"))
		return -EINVAL;

	if (event == DEVFREQ_GOV_START) {
		mutex_lock(&devfreq->lock);
		devfreq->governor_data_detached = true;
		mutex_unlock(&devfreq->lock);
		return gpubw_start(devfreq);
	}

	if (event == DEVFREQ_GOV_STOP)
		return gpubw_stop(devfreq);

	mutex_lock(&devfreq->lock);
	switch (event) {
	case DEVFREQ_GOV_RESUME:
		/* TODO ..... */
		/* ret = update_devfreq(devfreq); */
		break;
	case DEVFREQ_GOV_SUSPEND:
		{
			struct devfreq_msm_adreno_tz_data *priv = devfreq->data;
			if (priv) {
				priv->bus.total_time = 0;
				priv->bus.gpu_time = 0;
				priv->bus.ram_time = 0;
				priv->bus.ram_wait = 0;
			}
		}
		break;
	default:
		result = 0;
		break;
	}
	mutex_unlock(&devfreq->lock);
	return result;
}

static struct devfreq_governor devfreq_gpubw = {
	.name = "gpubw_mon",
	.get_target_freq = devfreq_gpubw_get_target,
	.event_handler = devfreq_gpubw_event_handler,
};

static int __init devfreq_gpubw_init(void)
{
	return devfreq_add_governor(&devfreq_gpubw);
}
subsys_initcall(devfreq_gpubw_init);

static void __exit devfreq_gpubw_exit(void)
{
	int ret;

	ret = devfreq_remove_governor(&devfreq_gpubw);
	if (ret)
		pr_err("%s: failed remove governor %d\n", __func__, ret);

}
module_exit(devfreq_gpubw_exit);

MODULE_DESCRIPTION("GPU bus bandwidth voting driver. Uses VBIF counters");
MODULE_LICENSE("GPL v2");
