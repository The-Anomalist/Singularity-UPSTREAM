// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015-2019, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "mem_lat: " fmt

#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/time.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/mutex.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/device.h>
#include <linux/of.h>
#include <linux/devfreq.h>
#include <linux/memlat.h>
#include "governor.h"
#include "governor_memlat.h"

#include <trace/events/power.h>

#define MEMLAT_INVALID_HOLD_MS 500
#define MEMLAT_INVALID_DECAY_MS 100

struct memlat_node {
	unsigned int ratio_ceil;
	unsigned int stall_floor;
	unsigned int wb_pct_thres;
	unsigned int wb_filter_ratio;
	unsigned int boost_pct;
	unsigned int boost_stall_floor;
	unsigned int boost_wb_pct;
	unsigned int pressure_stall_floor;
	unsigned int pressure_wb_floor;
	unsigned int min_freq_persist_pct;
	unsigned int perf_increase_pct;
	unsigned long prev_req_freq;
	unsigned long invalid_since;
	unsigned long invalid_last_decay;
	unsigned long invalid_vote;
	bool invalid_pending;
	bool mon_started;
	bool restoring_vote;
	bool already_zero;
	struct list_head list;
	void *orig_data;
	struct memlat_hwmon *hw;
	struct devfreq_governor *gov;
	const struct attribute_group *attr_grp;
	unsigned long resume_freq;
	u64 stall_valid, stall_invalid;
	u64 wb_valid, wb_invalid;
};

static LIST_HEAD(memlat_list);
static DEFINE_MUTEX(list_lock);

static int memlat_use_cnt;
static int compute_use_cnt;
static DEFINE_MUTEX(state_lock);

/*
 * Attribute callbacks take only df->lock, just like governor updates. Never
 * take event_lock here: STOP holds it while sysfs_remove_group() drains active
 * callbacks. The group exists only while df->data owns this memlat_node, and
 * removal drains all callbacks before STOP restores the original data.
 */
#define show_attr(name) \
static ssize_t show_##name(struct device *dev,				\
			struct device_attribute *attr, char *buf)	\
{									\
	struct devfreq *df = to_devfreq(dev);				\
	struct memlat_node *node;					\
	ssize_t ret;							\
									\
	mutex_lock(&df->lock);						\
	node = df->data;							\
	ret = scnprintf(buf, PAGE_SIZE, "%u\n", node->name);		\
	mutex_unlock(&df->lock);						\
	return ret;							\
}

#define store_attr(name, _min, _max) \
static ssize_t store_##name(struct device *dev,				\
			struct device_attribute *attr, const char *buf,	\
			size_t count)					\
{									\
	struct devfreq *df = to_devfreq(dev);				\
	struct memlat_node *node;					\
	unsigned int val;						\
	int ret;							\
									\
	ret = kstrtouint(buf, 10, &val);					\
	if (ret)							\
		return ret;						\
	val = max(val, _min);						\
	val = min(val, _max);						\
	mutex_lock(&df->lock);						\
	node = df->data;							\
	node->name = val;						\
	mutex_unlock(&df->lock);						\
	return count;							\
}

#define gov_attr(__attr, min, max)	\
show_attr(__attr)			\
store_attr(__attr, min, max)		\
static DEVICE_ATTR(__attr, 0644, show_##__attr, store_##__attr)

static ssize_t freq_map_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct memlat_node *node;
	struct core_dev_map *map;
	unsigned int cnt = 0;

	mutex_lock(&df->lock);
	node = df->data;
	map = node->hw->freq_map;

	cnt += scnprintf(buf, PAGE_SIZE, "Core freq (MHz)\tDevice BW\n");
	while (map->core_mhz && cnt < PAGE_SIZE) {
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "%15u\t%9u\n",
				 map->core_mhz, map->target_freq);
		map++;
	}
	if (cnt < PAGE_SIZE)
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "\n");

	mutex_unlock(&df->lock);
	return cnt;
}

static DEVICE_ATTR_RO(freq_map);

static unsigned long core_to_dev_freq(struct memlat_node *node,
		unsigned long coref)
{
	struct memlat_hwmon *hw = node->hw;
	struct core_dev_map *map = hw->freq_map;
	unsigned long freq = 0;

	if (!map || !map->core_mhz)
		goto out;

	while (map->core_mhz && map->core_mhz < coref)
		map++;
	if (!map->core_mhz)
		map--;
	freq = map->target_freq;

out:
	pr_debug("freq: %lu -> dev: %lu\n", coref, freq);
	return freq;
}

static struct memlat_node *find_memlat_node(struct devfreq *df)
{
	struct memlat_node *node, *found = NULL;

	mutex_lock(&list_lock);
	list_for_each_entry(node, &memlat_list, list)
		if (node->gov == df->governor &&
		    ((node->hw->dev &&
		      node->hw->dev == df->dev.parent) ||
		     (node->hw->of_node &&
		      node->hw->of_node == df->dev.parent->of_node))) {
			found = node;
			break;
		}
	mutex_unlock(&list_lock);

	return found;
}

static void memlat_reset_invalid(struct memlat_node *node)
{
	node->invalid_pending = false;
	node->invalid_since = 0;
	node->invalid_last_decay = 0;
	node->invalid_vote = 0;
}

static int start_monitor(struct devfreq *df)
{
	struct memlat_node *node = df->data;
	struct memlat_hwmon *hw = node->hw;
	struct device *dev = df->dev.parent;
	bool old_stop_polling;
	int ret;

	mutex_lock(&df->lock);

	old_stop_polling = df->stop_polling;
	node->mon_started = false;
	node->restoring_vote = false;
	node->resume_freq = 0;
	node->prev_req_freq = 0;
	node->already_zero = false;
	memlat_reset_invalid(node);

	if (hw->should_ignore_df_monitor)
		df->stop_polling = true;

	mutex_unlock(&df->lock);

	/*
	 * HW monitor lifecycle takes mons_lock.
	 * Never hold df->lock across these callbacks.
	 */
	ret = hw->start_hwmon(hw);
	if (ret) {
		mutex_lock(&df->lock);
		df->stop_polling = old_stop_polling;
		mutex_unlock(&df->lock);

		dev_err(dev, "Unable to start HW monitor! (%d)\n", ret);
		return ret;
	}

	mutex_lock(&df->lock);

	node->mon_started = true;
	if (hw->should_ignore_df_monitor)
		df->stop_polling = false;

	mutex_unlock(&df->lock);

	if (!hw->should_ignore_df_monitor)
		devfreq_monitor_start(df);

	return 0;
}

/* Revoke cached pressure even if polling will never produce another sample. */
static void memlat_invalidate(struct devfreq *df)
{
	struct memlat_node *node = df->data;
	struct memlat_hwmon *hw = node->hw;
	unsigned int i;

	mutex_lock(&df->lock);
	for (i = 0; i < hw->num_cores; i++)
		trace_memlat_dev_meas(dev_name(df->dev.parent),
				      hw->core_stats[i].id, 0, 0, 0, 0, 0, 0,
				      MEMLAT_RESET);
	mutex_unlock(&df->lock);
}

static void stop_monitor(struct devfreq *df)
{
	struct memlat_node *node = df->data;
	struct memlat_hwmon *hw = node->hw;

	mutex_lock(&df->lock);

	node->mon_started = false;
	node->restoring_vote = false;
	node->resume_freq = 0;
	node->prev_req_freq = 0;
	node->already_zero = false;
	memlat_reset_invalid(node);

	if (hw->should_ignore_df_monitor)
		df->stop_polling = true;

	mutex_unlock(&df->lock);

	if (!hw->should_ignore_df_monitor)
		devfreq_monitor_stop(df);

	hw->stop_hwmon(hw);
	memlat_invalidate(df);
}

static int gov_start(struct devfreq *df)
{
	int ret = 0;
	struct device *dev = df->dev.parent;
	struct memlat_node *node;
	struct memlat_hwmon *hw;

	node = find_memlat_node(df);
	if (!node) {
		dev_err(dev, "Unable to find HW monitor!\n");
		return -EPROBE_DEFER;
	}
	hw = node->hw;
	if (hw->df)
		return -EBUSY;

	mutex_lock(&df->lock);
	node->orig_data = df->data;
	df->data = node;
	df->governor_data_detached = false;
	hw->df = df;
	mutex_unlock(&df->lock);

	ret = start_monitor(df);
	if (ret)
		goto err_start;

	/* Creation may drain partially published files on failure. */
	ret = sysfs_create_group(&df->dev.kobj, node->attr_grp);
	if (ret)
		goto err_sysfs;

	return 0;

err_sysfs:
	stop_monitor(df);
err_start:
	mutex_lock(&df->lock);
	df->governor_data_detached = true;
	df->data = node->orig_data;
	node->orig_data = NULL;
	hw->df = NULL;
	mutex_unlock(&df->lock);
	return ret;
}

static int gov_suspend(struct devfreq *df)
{
	struct memlat_node *node = df->data;
	struct memlat_hwmon *hw = node->hw;
	unsigned long prev_freq;
	int ret;

	if (!hw->should_ignore_df_monitor)
		devfreq_monitor_suspend(df);

	mutex_lock(&df->lock);

	prev_freq = df->previous_freq;
	if (hw->should_ignore_df_monitor)
		df->stop_polling = true;
	node->mon_started = false;
	node->restoring_vote = false;
	node->resume_freq = 0;
	memlat_reset_invalid(node);

	ret = update_devfreq(df);
	if (ret) {
		node->mon_started = true;
		if (hw->should_ignore_df_monitor)
			df->stop_polling = false;
	} else {
		node->resume_freq = max(prev_freq, 1UL);
	}

	mutex_unlock(&df->lock);

	if (!ret && hw->reset_hwmon)
		hw->reset_hwmon(hw);
	if (!ret)
		memlat_invalidate(df);

	if (ret && !hw->should_ignore_df_monitor)
		devfreq_monitor_resume(df);

	return ret;
}

static int gov_resume(struct devfreq *df)
{
	struct memlat_node *node = df->data;
	struct memlat_hwmon *hw = node->hw;
	int ret;

	if (hw->reset_hwmon)
		hw->reset_hwmon(hw);

	mutex_lock(&df->lock);

	node->restoring_vote = true;
	ret = update_devfreq(df);
	node->restoring_vote = false;
	if (!ret) {
		node->resume_freq = 0;
		memlat_reset_invalid(node);
		node->prev_req_freq = df->previous_freq;
		node->mon_started = true;
		if (hw->should_ignore_df_monitor)
			df->stop_polling = false;
	}

	mutex_unlock(&df->lock);

	if (!ret && !hw->should_ignore_df_monitor)
		devfreq_monitor_resume(df);

	return ret;
}

static void gov_stop(struct devfreq *df)
{
	struct memlat_node *node = df->data;
	struct memlat_hwmon *hw = node->hw;

	/* Drain callbacks without df->lock or any HW monitor lock held. */
	sysfs_remove_group(&df->dev.kobj, node->attr_grp);
	stop_monitor(df);

	mutex_lock(&df->lock);
	df->governor_data_detached = true;
	df->data = node->orig_data;
	node->orig_data = NULL;
	hw->df = NULL;
	mutex_unlock(&df->lock);
}

static int devfreq_memlat_get_freq(struct devfreq *df,
					unsigned long *freq)
{
	int i, lat_dev = 0, peak_dev = 0;
	struct memlat_node *node = df->data;
	struct memlat_hwmon *hw = node->hw;
	unsigned long max_freq = 0, peak_core_freq = 0;
	unsigned long ratio;
	unsigned int dyn_boost_pct = 0;
	bool valid_sample_seen = false;
	unsigned int dyn_persist_pct = node->min_freq_persist_pct;
	bool pressure_seen = false;

	/* Restore the saved vote only during explicit resume. */
	if (!node->mon_started) {
		*freq = node->restoring_vote ? node->resume_freq : 0;
		return 0;
	}

	hw->get_cnt(hw);

	for (i = 0; i < hw->num_cores; i++) {
		bool stall_valid;
		unsigned int valid;

		ratio = hw->core_stats[i].inst_count;

		if (hw->core_stats[i].mem_count)
			ratio /= hw->core_stats[i].mem_count;

		/* Idle intervals still release the devfreq vote below, but have
		 * no active execution window on which to classify CPU pressure.
		 */
		valid = (hw->core_stats[i].sample_valid && hw->core_stats[i].freq ?
			 MEMLAT_SAMPLE_VALID : 0) |
			(hw->core_stats[i].stall_valid ? MEMLAT_STALL_VALID : 0) |
			(hw->core_stats[i].wb_valid ? MEMLAT_WB_VALID : 0) |
			(hw->stall_is_backend ? MEMLAT_STALL_BACKEND : 0);
		/* Policy writes can re-evaluate the same snapshot. Never refresh
		 * TITAN's timestamp or sample statistics on such a replay.
		 */
		if (hw->new_sample) {
			struct dev_stats *s = &hw->core_stats[i];

			if (s->stall_valid)
				node->stall_valid++;
			else
				node->stall_invalid++;
			if (s->wb_valid)
				node->wb_valid++;
			else
				node->wb_invalid++;
			trace_memlat_dev_meas(dev_name(df->dev.parent), s->id,
					      s->inst_count, s->mem_count, s->freq,
					      s->stall_pct, s->wb_pct,
					      min_t(unsigned long, ratio, U32_MAX),
					      valid);
		}

		if (!hw->core_stats[i].sample_valid)
			continue;

		valid_sample_seen = true;

		if (!hw->core_stats[i].freq)
			continue;

		if (hw->core_stats[i].freq > peak_core_freq) {
			peak_core_freq = hw->core_stats[i].freq;
			peak_dev = i;
		}

		/*
		 * Backend resource stalls are not memory stalls. Qualify this
		 * proxy with measured cache misses, never low IPC alone.
		 */
		stall_valid = hw->core_stats[i].stall_valid &&
			(!hw->stall_is_backend ||
			 (hw->core_stats[i].mem_count &&
			  hw->core_stats[i].inst_count &&
			  ratio <= node->ratio_ceil));

		if (((ratio <= node->ratio_ceil &&
		      (!stall_valid ||
			  hw->core_stats[i].stall_pct >= node->stall_floor)) ||
		      (hw->core_stats[i].wb_valid &&
		      hw->core_stats[i].wb_pct >= node->wb_pct_thres
		      && ratio <= node->wb_filter_ratio))
		      && (hw->core_stats[i].freq > max_freq)) {
			lat_dev = i;
			max_freq = hw->core_stats[i].freq;
		}

		if (node->boost_pct) {
			unsigned int stall_boost = 0, wb_boost = 0;

			if (stall_valid &&
			    hw->core_stats[i].stall_pct > node->boost_stall_floor) {
				stall_boost = mult_frac(node->boost_pct,
						hw->core_stats[i].stall_pct -
						node->boost_stall_floor,
						max_t(unsigned int, 1,
						100 - node->boost_stall_floor));
			}

			if (hw->core_stats[i].wb_valid &&
			    hw->core_stats[i].wb_pct > node->boost_wb_pct) {
				wb_boost = mult_frac(node->boost_pct,
						hw->core_stats[i].wb_pct -
						node->boost_wb_pct,
						max_t(unsigned int, 1,
						100 - node->boost_wb_pct));
			}

			dyn_boost_pct = max3(dyn_boost_pct, stall_boost, wb_boost);
		}

		/*
		 * Evaluate stall and writeback pressure independently.
		 * Only valid measurements may extend vote persistence.
		 */
		{
			unsigned int stall_extra = 0;
			unsigned int wb_extra = 0;

			if (stall_valid &&
			    hw->core_stats[i].stall_pct >=
			    node->pressure_stall_floor) {
				pressure_seen = true;
				stall_extra = mult_frac(
					node->perf_increase_pct,
					hw->core_stats[i].stall_pct -
					node->pressure_stall_floor,
					max_t(unsigned int, 1,
					100 - node->pressure_stall_floor));
			}

			if (hw->core_stats[i].wb_valid &&
			    hw->core_stats[i].wb_pct >=
			    node->pressure_wb_floor) {
				pressure_seen = true;
				wb_extra = mult_frac(
					node->perf_increase_pct,
					hw->core_stats[i].wb_pct -
					node->pressure_wb_floor,
					max_t(unsigned int, 1,
					100 - node->pressure_wb_floor));
			}

			dyn_persist_pct = max(dyn_persist_pct,
				node->min_freq_persist_pct +
				max(stall_extra, wb_extra));
		}
	}

	if (!valid_sample_seen) {
		unsigned long now = jiffies;

		if (!node->invalid_pending) {
			node->invalid_pending = true;
			node->invalid_since = now;
			node->invalid_last_decay = now;
			node->invalid_vote = df->previous_freq;
		}

		if (time_after_eq(now, node->invalid_since +
				msecs_to_jiffies(MEMLAT_INVALID_HOLD_MS)) &&
		    time_after_eq(now, node->invalid_last_decay +
				msecs_to_jiffies(MEMLAT_INVALID_DECAY_MS))) {
			if (node->invalid_vote)
				node->invalid_vote -=
					max(1UL, node->invalid_vote / 4);
			node->invalid_last_decay = now;
		}

		*freq = node->invalid_vote;
		node->prev_req_freq = *freq;
		return 0;
	}

	memlat_reset_invalid(node);

	if (max_freq)
		max_freq = core_to_dev_freq(node, max_freq);

	/*
	 * If pressure is high but threshold filtering rejected all candidates,
	 * don't drop the vote to zero. Fall back to the highest observed core.
	 */
	if (!max_freq && dyn_boost_pct && peak_core_freq) {
		lat_dev = peak_dev;
		max_freq = core_to_dev_freq(node, peak_core_freq);
	}

	if (max_freq && dyn_boost_pct) {
		max_freq += mult_frac(max_freq, dyn_boost_pct, 100);
		if (df->max_freq)
			max_freq = min(max_freq, df->max_freq);
	}

	if (!max_freq && pressure_seen && node->prev_req_freq &&
	    dyn_persist_pct) {
		max_freq = mult_frac(node->prev_req_freq,
				     min(dyn_persist_pct, 95U), 100);
		if (df->max_freq)
			max_freq = min(max_freq, df->max_freq);
	}

	/* Identical replays from devfreq policy writes are not dwell events. */
	if ((max_freq || !node->already_zero) &&
	    (hw->new_sample || max_freq != node->prev_req_freq)) {
		trace_memlat_dev_update(dev_name(df->dev.parent),
					hw->core_stats[lat_dev].id,
					hw->core_stats[lat_dev].inst_count,
					hw->core_stats[lat_dev].mem_count,
					hw->core_stats[lat_dev].freq,
					max_freq);
	}

	node->already_zero = !max_freq;
	node->prev_req_freq = max_freq;

	*freq = max_freq;
	return 0;
}

gov_attr(ratio_ceil, 1U, 20000U);
gov_attr(stall_floor, 0U, 100U);
gov_attr(wb_pct_thres, 0U, 100U);
gov_attr(wb_filter_ratio, 0U, 50000U);
gov_attr(boost_pct, 0U, 100U);
gov_attr(boost_stall_floor, 0U, 100U);
gov_attr(boost_wb_pct, 0U, 100U);

static ssize_t pmu_stats_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct memlat_node *node;
	ssize_t len;

	mutex_lock(&df->lock);
	node = df->data;
	len = scnprintf(buf, PAGE_SIZE,
			"stall_valid=%llu stall_invalid=%llu wb_valid=%llu wb_invalid=%llu group_pmu_failures=%llu\n",
			node->stall_valid, node->stall_invalid,
			node->wb_valid, node->wb_invalid, node->hw->pmu_failures);
	mutex_unlock(&df->lock);
	return len;
}
static DEVICE_ATTR_RO(pmu_stats);

static struct attribute *memlat_dev_attr[] = {
	&dev_attr_pmu_stats.attr,
	&dev_attr_ratio_ceil.attr,
	&dev_attr_stall_floor.attr,
	&dev_attr_wb_pct_thres.attr,
	&dev_attr_wb_filter_ratio.attr,
	&dev_attr_boost_pct.attr,
	&dev_attr_boost_stall_floor.attr,
	&dev_attr_boost_wb_pct.attr,
	&dev_attr_freq_map.attr,
	NULL,
};

static struct attribute *compute_dev_attr[] = {
	&dev_attr_freq_map.attr,
	NULL,
};

static const struct attribute_group memlat_dev_attr_group = {
	.name = "mem_latency",
	.attrs = memlat_dev_attr,
};

static const struct attribute_group compute_dev_attr_group = {
	.name = "compute",
	.attrs = compute_dev_attr,
};

#define MIN_MS	0U
#define MAX_MS	500U
static int devfreq_memlat_ev_handler(struct devfreq *df,
					unsigned int event, void *data)
{
	int ret;
	unsigned int sample_ms;
	struct memlat_node *node;
	struct memlat_hwmon *hw;

	switch (event) {
	case DEVFREQ_GOV_START:
		sample_ms = df->profile->polling_ms;
		sample_ms = max(MIN_MS, sample_ms);
		sample_ms = min(MAX_MS, sample_ms);
		df->profile->polling_ms = sample_ms;

		ret = gov_start(df);
		if (ret)
			return ret;

		dev_dbg(df->dev.parent,
			"Enabled Memory Latency governor\n");
		break;

	case DEVFREQ_GOV_STOP:
		gov_stop(df);
		dev_dbg(df->dev.parent,
			"Disabled Memory Latency governor\n");
		break;

	case DEVFREQ_GOV_SUSPEND:
		ret = gov_suspend(df);
		if (ret) {
			dev_err(df->dev.parent,
				"Unable to suspend memlat governor (%d)\n",
				ret);
			return ret;
		}

		dev_dbg(df->dev.parent, "Suspended memlat governor\n");
		break;

	case DEVFREQ_GOV_RESUME:
		ret = gov_resume(df);
		if (ret) {
			dev_err(df->dev.parent,
				"Unable to resume memlat governor (%d)\n",
				ret);
			return ret;
		}

		dev_dbg(df->dev.parent, "Resumed memlat governor\n");
		break;

	case DEVFREQ_GOV_INTERVAL:
		node = df->data;
		hw = node->hw;
		sample_ms = *(unsigned int *)data;
		sample_ms = max(MIN_MS, sample_ms);
		sample_ms = min(MAX_MS, sample_ms);
		if (hw->request_update_ms)
			hw->request_update_ms(hw, sample_ms);
		if (!sample_ms)
			memlat_invalidate(df);
		if (!hw->should_ignore_df_monitor)
			devfreq_interval_update(df, &sample_ms);
		break;
	}

	return 0;
}

static struct devfreq_governor devfreq_gov_memlat = {
	.name = "mem_latency",
	.get_target_freq = devfreq_memlat_get_freq,
	.event_handler = devfreq_memlat_ev_handler,
};

/* Built-in devbw probes before devfreq registration, outside its locks. */
bool memlat_target_ready(struct device_node *target)
{
	struct memlat_node *node;
	bool ready = false;

	mutex_lock(&state_lock);
	mutex_lock(&list_lock);
	list_for_each_entry(node, &memlat_list, list) {
		if (memlat_use_cnt && node->gov == &devfreq_gov_memlat &&
		    node->hw->of_node == target) {
			ready = true;
			break;
		}
	}
	mutex_unlock(&list_lock);
	mutex_unlock(&state_lock);
	return ready;
}

static struct devfreq_governor devfreq_gov_compute = {
	.name = "compute",
	.get_target_freq = devfreq_memlat_get_freq,
	.event_handler = devfreq_memlat_ev_handler,
};

#define NUM_COLS	2

static int memlat_parse_ratio_ceil(struct device *dev, unsigned int *ratio)
{
	u32 value;
	int ret;

	if (!of_find_property(dev->of_node, "qcom,ratio-ceil", NULL))
		return 0;

	ret = of_property_read_u32(dev->of_node, "qcom,ratio-ceil", &value);
	if (ret)
		return ret;
	if (!value || value > 20000U)
		return -EINVAL;

	*ratio = value;
	return 0;
}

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

	if (len % NUM_COLS || len == 0)
		return NULL;
	nf = len / NUM_COLS;

	tbl = devm_kzalloc(dev, (nf + 1) * sizeof(struct core_dev_map),
			GFP_KERNEL);
	if (!tbl)
		return NULL;

	for (i = 0, j = 0; i < nf; i++, j += 2) {
		ret = of_property_read_u32_index(of_node, prop_name, j,
				&data);
		if (ret)
			return NULL;
		tbl[i].core_mhz = data / 1000;

		if (!tbl[i].core_mhz ||
		    (i && tbl[i].core_mhz <= tbl[i - 1].core_mhz)) {
			dev_err(dev, "Invalid CPU frequency map entry %d\n",
				i);
			return NULL;
		}

		ret = of_property_read_u32_index(of_node, prop_name, j + 1,
				&data);
		if (ret)
			return NULL;
		tbl[i].target_freq = data;
		pr_debug("Entry%d CPU:%u, Dev:%u\n", i, tbl[i].core_mhz,
				tbl[i].target_freq);
	}
	tbl[i].core_mhz = 0;

	return tbl;
}

static struct memlat_node *register_common(struct device *dev,
					   struct memlat_hwmon *hw,
					   struct devfreq_governor *gov,
					   const struct attribute_group *grp)
{
	struct memlat_node *node;
	struct device_node *of_child;
	int ret;

	if (!hw->dev && !hw->of_node)
		return ERR_PTR(-EINVAL);

	node = devm_kzalloc(dev, sizeof(*node), GFP_KERNEL);
	if (!node)
		return ERR_PTR(-ENOMEM);

	node->ratio_ceil = 10;
	/* Platform defaults must not depend on a userspace boot-time write. */
	ret = memlat_parse_ratio_ceil(dev, &node->ratio_ceil);
	if (ret) {
		dev_err(dev, "Invalid memlat ratio ceiling: %d\n", ret);
		return ERR_PTR(ret);
	}
	node->wb_pct_thres = 100;
	node->wb_filter_ratio = 25000;
	/* React early to memory stalls and writeback-heavy sequential I/O. */
	node->boost_pct = 60;
	node->boost_stall_floor = 16;
	node->boost_wb_pct = 16;
	node->pressure_stall_floor = 14;
	node->pressure_wb_floor = 14;
	node->min_freq_persist_pct = 92;
	node->perf_increase_pct = 50;
	node->hw = hw;
	node->gov = gov;
	node->attr_grp = grp;

	if (hw->get_child_of_node) {
		of_child = hw->get_child_of_node(dev);
		hw->freq_map = init_core_dev_map(dev, of_child,
					"qcom,core-dev-table");
		of_node_put(of_child);
	} else {
		hw->freq_map = init_core_dev_map(dev, NULL,
					"qcom,core-dev-table");
	}
	if (!hw->freq_map) {
		dev_err(dev, "Couldn't find the core-dev freq table!\n");
		return ERR_PTR(-EINVAL);
	}

	mutex_lock(&list_lock);
	list_add_tail(&node->list, &memlat_list);
	mutex_unlock(&list_lock);

	return node;
}

static void unregister_failed_memlat_node(struct memlat_node *node)
{
	mutex_lock(&list_lock);
	list_del_init(&node->list);
	mutex_unlock(&list_lock);
}

int register_compute(struct device *dev, struct memlat_hwmon *hw)
{
	struct memlat_node *node;
	int ret = 0;

	node = register_common(dev, hw, &devfreq_gov_compute,
			       &compute_dev_attr_group);
	if (IS_ERR(node)) {
		ret = PTR_ERR(node);
		goto out;
	}

	mutex_lock(&state_lock);
	if (!compute_use_cnt)
		ret = devfreq_add_governor(&devfreq_gov_compute);
	if (!ret)
		compute_use_cnt++;
	else
		unregister_failed_memlat_node(node);
	mutex_unlock(&state_lock);

out:
	if (!ret)
		dev_info(dev, "Compute governor registered.\n");
	else
		dev_err(dev, "Compute governor registration failed!\n");

	return ret;
}

int register_memlat(struct device *dev, struct memlat_hwmon *hw)
{
	struct memlat_node *node;
	int ret = 0;

	node = register_common(dev, hw, &devfreq_gov_memlat,
			       &memlat_dev_attr_group);
	if (IS_ERR(node)) {
		ret = PTR_ERR(node);
		goto out;
	}

	mutex_lock(&state_lock);
	if (!memlat_use_cnt)
		ret = devfreq_add_governor(&devfreq_gov_memlat);
	if (!ret)
		memlat_use_cnt++;
	else
		unregister_failed_memlat_node(node);
	mutex_unlock(&state_lock);

out:
	if (!ret)
		dev_info(dev, "Memory Latency governor registered.\n");
	else
		dev_err(dev, "Memory Latency governor registration failed!\n");

	return ret;
}

MODULE_DESCRIPTION("HW monitor based dev DDR bandwidth voting driver");
MODULE_LICENSE("GPL v2");
