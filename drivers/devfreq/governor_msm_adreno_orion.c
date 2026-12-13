// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2010-2020, The Linux Foundation. All rights reserved.
 */
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/devfreq.h>
#include <linux/math64.h>
#include <linux/spinlock.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/ftrace.h>
#include <linux/mm.h>
#include <linux/msm_adreno_devfreq.h>
#include <asm/cacheflush.h>
#include <soc/qcom/scm.h>
#include <soc/qcom/qtee_shmbridge.h>
#include <linux/of_platform.h>
#include "governor.h"

static DEFINE_SPINLOCK(tz_lock);
static DEFINE_SPINLOCK(sample_lock);
static DEFINE_SPINLOCK(suspend_lock);
/*
 * FLOOR is 5msec to capture up to 3 re-draws
 * per frame for 60fps content.
 */
#define FLOOR		        5000
/*
 * MIN_BUSY is 1 msec for the sample to be sent
 */
#define MIN_BUSY		1000
#define MAX_TZ_VERSION		0

/*
 * CEILING is 50msec, larger than any standard
 * frame length, but less than the idle timer.
 */
#define CEILING			50000
#define TZ_RESET_ID		0x3
#define TZ_UPDATE_ID		0x4
#define TZ_INIT_ID		0x6

#define TZ_RESET_ID_64          0x7
#define TZ_UPDATE_ID_64         0x8
#define TZ_INIT_ID_64           0x9

#define TZ_V2_UPDATE_ID_64         0xA
#define TZ_V2_INIT_ID_64           0xB
#define TZ_V2_INIT_CA_ID_64        0xC
#define TZ_V2_UPDATE_WITH_CA_ID_64 0xD

#define TAG "msm_adreno_orion: "

static u64 suspend_time;
static u64 suspend_start;
static unsigned long acc_total, acc_relative_busy;

static struct msm_adreno_extended_profile *partner_gpu_profile;
static void do_partner_start_event(struct work_struct *work);
static void do_partner_stop_event(struct work_struct *work);
static void do_partner_suspend_event(struct work_struct *work);
static void do_partner_resume_event(struct work_struct *work);

static struct workqueue_struct *workqueue;

/* A new frame is not a new burst; only rearm after a real submission gap. */
#define ORION_DEFAULT_SUBMIT_IDLE_MS	16
static u64 orion_last_submit_ns;

static inline u32 tz_sample_floor(struct devfreq_msm_adreno_tz_data *priv)
{
	return priv->tz_sample_floor ?: FLOOR;
}

static inline u32 tz_min_busy(struct devfreq_msm_adreno_tz_data *priv)
{
	return priv->tz_min_busy ?: MIN_BUSY;
}

static inline u32 tz_busy_ceiling(struct devfreq_msm_adreno_tz_data *priv)
{
	return priv->tz_busy_ceiling ?: CEILING;
}

static inline u32 tz_submit_boost_ms(struct devfreq_msm_adreno_tz_data *priv)
{
	return priv->submit_boost_ms ?: 8;
}

static inline u32 tz_submit_boost_step(struct devfreq_msm_adreno_tz_data *priv)
{
	return priv->submit_boost_step ?: 1;
}

/* Tuned below the controller struct definition; see orion_submit_idle_ms(). */
static u32 orion_submit_idle_ms(void);

static void tz_mark_submit_boost(struct devfreq_msm_adreno_tz_data *priv)
{
	u64 now = ktime_get_ns();
	u64 interval = (u64)tz_submit_boost_ms(priv) * NSEC_PER_MSEC;
	u64 idle_interval = max_t(u64, interval,
			(u64)orion_submit_idle_ms() * NSEC_PER_MSEC);
	bool new_burst = !orion_last_submit_ns ||
			now - orion_last_submit_ns >= idle_interval;

	/* A window of 0 ms disables submit boost entirely. */
	if (priv->submit_boost_ms == 0)
		return;

	orion_last_submit_ns = now;
	if (!new_burst || now - priv->last_submit_boost_ns < interval)
		return;

	priv->last_submit_boost_ns = now;
	priv->submit_boost_pending = true;
}

static int tz_apply_submit_boost(struct devfreq_msm_adreno_tz_data *priv,
		int level)
{
	u32 step = tz_submit_boost_step(priv);

	if (!priv->submit_boost_pending)
		return level;

	priv->submit_boost_pending = false;
	if (level <= 0 || step >= (u32)level)
		return 0;

	return level - step;
}


/*
 * Orion combines the firmware recommendation with a local, continuously
 * adapting controller. Measured work determines the sustained OPP; firmware
 * hints protect latency when demand rises. KGSL remains responsible for
 * enforcing the platform's thermal and user frequency constraints.
 *
 * Pwrlevel zero is the fastest OPP in KGSL's frequency table.  Keeping the
 * controller in pwrlevel space, rather than assuming evenly spaced clocks,
 * makes it work correctly with binned and thermally restricted tables.
 */
#define ORION_DEFAULT_UP_THRESHOLD	72
#define ORION_DEFAULT_DOWN_THRESHOLD	38
#define ORION_DEFAULT_BOOST_THRESHOLD	80
#define ORION_DEFAULT_DOWN_SAMPLES	3
#define ORION_DEFAULT_BOOST_SAMPLES	4
#define ORION_DEFAULT_UP_SAMPLES		1
#define ORION_DEFAULT_EWMA_WEIGHT	4
#define ORION_DEFAULT_TREND_THRESHOLD	12
#define ORION_DEFAULT_TREND_BOOST	20
#define ORION_DEFAULT_DOWN_STEPS	2

/* Store bounds for the KGSL-provided tuning values exposed through sysfs. */
#define ORION_PRIV_MS_MAX		10000
#define ORION_PRIV_CEILING_MS_MAX	100000
#define ORION_PRIV_BOOST_MS_MAX		1000
#define ORION_PRIV_STEP_MAX		16

struct orion_controller {
	u64 work_ewma;
	u64 previous_work;
	u32 load_ewma;
	u32 previous_load;
	u32 demand;
	u32 up_threshold;
	u32 down_threshold;
	u32 boost_threshold;
	u32 down_samples;
	u32 boost_samples;
	u32 low_load_samples;
	u32 boost_hold;
	u32 last_level;
	u32 tz_level;
	u32 target_level;
	u32 last_context_count;
	/* Software tuning values exposed through sysfs. */
	u32 ewma_weight;
	u32 trend_threshold;
	u32 trend_boost;
	u32 down_steps;
	u32 submit_idle_ms;
	u32 up_samples;
	u32 up_streak;
	struct devfreq *devfreq;
	/* Decision and transition accounting for orion_stats. */
	u64 stat_samples;
	u64 stat_up_transitions;
	u64 stat_down_transitions;
	u64 stat_boost_acquisitions;
	u64 stat_tz_decisions;
	u64 stat_software_decisions;
	bool initialized;
};

static struct orion_controller orion = {
	.up_threshold = ORION_DEFAULT_UP_THRESHOLD,
	.down_threshold = ORION_DEFAULT_DOWN_THRESHOLD,
	.boost_threshold = ORION_DEFAULT_BOOST_THRESHOLD,
	.down_samples = ORION_DEFAULT_DOWN_SAMPLES,
	.boost_samples = ORION_DEFAULT_BOOST_SAMPLES,
	.ewma_weight = ORION_DEFAULT_EWMA_WEIGHT,
	.trend_threshold = ORION_DEFAULT_TREND_THRESHOLD,
	.trend_boost = ORION_DEFAULT_TREND_BOOST,
	.down_steps = ORION_DEFAULT_DOWN_STEPS,
	.submit_idle_ms = ORION_DEFAULT_SUBMIT_IDLE_MS,
	.up_samples = ORION_DEFAULT_UP_SAMPLES,
};

static u32 orion_submit_idle_ms(void)
{
	return READ_ONCE(orion.submit_idle_ms);
}

static void orion_reset_controller(void)
{
	/* Reset accounting, not app-selected policy, across suspend/restart. */
	orion.work_ewma = 0;
	orion.previous_work = 0;
	orion.load_ewma = 0;
	orion.previous_load = 0;
	orion.demand = 0;
	orion.low_load_samples = 0;
	orion.boost_hold = 0;
	orion.last_level = 0;
	orion.tz_level = 0;
	orion.target_level = 0;
	orion.last_context_count = 0;
	orion.up_streak = 0;
	orion.stat_samples = 0;
	orion.stat_up_transitions = 0;
	orion.stat_down_transitions = 0;
	orion.stat_boost_acquisitions = 0;
	orion.stat_tz_decisions = 0;
	orion.stat_software_decisions = 0;
	orion.initialized = false;
	orion_last_submit_ns = 0;
}

static u32 orion_percent(u64 busy, u64 total)
{
	if (!total)
		return 0;

	return min_t(u64, 100, div64_u64(busy * 100, total));
}

/* Map utilization at the measured clock onto the descending OPP table. */
static int orion_demand_level(struct devfreq *devfreq, int current_level,
		u32 demand)
{
	u32 levels = devfreq->profile->max_state;
	u32 threshold = max_t(u32, 1, READ_ONCE(orion.up_threshold));
	u64 required;
	int level;

	if (levels < 2)
		return 0;

	required = (u64)devfreq->profile->freq_table[current_level] *
		min(demand, 100U);
	required = div_u64(required + threshold - 1, threshold);

	/* Choose the slowest OPP which can cover the estimated demand. */
	for (level = levels - 1; level > 0; level--)
		if (devfreq->profile->freq_table[level] >= required)
			return level;

	return 0;
}

static int orion_refine_target(struct devfreq *devfreq, int current_level,
		int tz_level,
		u64 busy, u64 total, int context_count)
{
	u32 load = orion_percent(busy, total);
	u32 up_threshold = max_t(u32, 1, READ_ONCE(orion.up_threshold));
	u32 down_threshold = READ_ONCE(orion.down_threshold);
	u32 down_samples = READ_ONCE(orion.down_samples);
	u32 weight = max_t(u32, 2, READ_ONCE(orion.ewma_weight));
	u32 trend_threshold = max_t(u32, 1, READ_ONCE(orion.trend_threshold));
	u32 trend_boost = max_t(u32, 1, READ_ONCE(orion.trend_boost));
	u32 down_steps = max_t(u32, 1, READ_ONCE(orion.down_steps));
	u32 up_samples = max_t(u32, 1, READ_ONCE(orion.up_samples));
	unsigned long current_freq =
		devfreq->profile->freq_table[current_level];
	u64 work = (u64)current_freq * load;
	u32 demand, trend;
	bool first_sample;
	int adaptive_level;
	int target;
	int max_level = devfreq->profile->max_state - 1;

	orion.stat_samples++;
	first_sample = !orion.initialized;
	if (!orion.initialized) {
		orion.work_ewma = work;
		orion.previous_work = work;
		orion.load_ewma = load;
		orion.previous_load = load;
		orion.last_level = tz_level;
		orion.initialized = true;
	} else {
		orion.work_ewma = (orion.work_ewma * (weight - 1) +
				  work) / weight;
		orion.load_ewma = (orion.load_ewma * (weight - 1) +
				  load) / weight;
	}

	/*
	 * Smooth clock-normalized work, not utilization from different OPPs.
	 * A utilization rise caused by lowering the clock is not a new burst.
	 * Active contexts are clients, not a measurement of queued GPU work.
	 */
	trend = work > orion.previous_work ?
		min_t(u64, 100, div64_u64(work - orion.previous_work,
					max(current_freq, 1UL))) : 0;
	demand = min_t(u64, 100,
		div64_u64(max(work, orion.work_ewma),
			  max(current_freq, 1UL)));
	if (trend >= trend_threshold)
		demand = min(100U, demand + trend / 2);

	adaptive_level = orion_demand_level(devfreq, current_level, demand);
	target = adaptive_level;

	/* Saturation or rising measured work acquires a bounded boost lease. */
	if (load >= READ_ONCE(orion.boost_threshold) || trend >= trend_boost) {
		orion.boost_hold = READ_ONCE(orion.boost_samples);
		orion.stat_boost_acquisitions++;
	} else if (orion.boost_hold) {
		orion.boost_hold--;
	}

	/*
	 * Require up_samples consecutive over-threshold samples before an
	 * up-boost lease is honored, mirroring the down-scale hysteresis.
	 */
	if (demand >= up_threshold) {
		if (orion.up_streak < up_samples)
			orion.up_streak++;
	} else {
		orion.up_streak = 0;
	}
	if ((demand >= up_threshold && orion.up_streak >= up_samples) ||
	    orion.boost_hold)
		target = min(target, tz_level);

	/*
	 * Qualify a downscale whenever a slower OPP can cover sustained work
	 * with the configured utilization headroom, not only below 38% load.
	 */
	if (adaptive_level > current_level && !orion.boost_hold) {
		if (orion.low_load_samples < down_samples)
			orion.low_load_samples++;
	} else {
		orion.low_load_samples = 0;
	}

	if (target > current_level) {
		if (orion.boost_hold ||
		    orion.low_load_samples < down_samples)
			target = current_level;
		else {
			/* Very light work can shed more OPPs; normal descent is one. */
			int steps = demand <= down_threshold ? down_steps : 1;

			target = min(target, current_level + steps);
			orion.low_load_samples = 0;
		}
	}

	target = clamp(target, 0, max_level);
	if (!first_sample) {
		if (target > orion.last_level)
			orion.stat_up_transitions++;
		else if (target < orion.last_level)
			orion.stat_down_transitions++;
	}
	orion.previous_load = load;
	orion.previous_work = work;
	orion.demand = demand;
	orion.last_context_count = max(context_count, 0);
	orion.tz_level = tz_level;
	orion.target_level = target;
	orion.last_level = target;
	return target;
}

#define ORION_TUNABLE(_name, _field, _min, _max)\
static ssize_t orion_##_name##_show(struct device *dev,\
		struct device_attribute *attr, char *buf)\
{\
	return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(orion._field));\
} \
static ssize_t orion_##_name##_store(struct device *dev,\
		struct device_attribute *attr, const char *buf, size_t count)\
{\
	unsigned int value;\
	int ret = kstrtouint(buf, 0, &value);\
\
	if (ret)\
		return ret;\
	if (value < (_min) || value > (_max))\
		return -EINVAL;\
	WRITE_ONCE(orion._field, value);\
	return count;\
} \
static DEVICE_ATTR_RW(orion_##_name)

ORION_TUNABLE(up_threshold, up_threshold, 1, 100);
ORION_TUNABLE(down_threshold, down_threshold, 0, 99);
ORION_TUNABLE(boost_threshold, boost_threshold, 1, 100);
ORION_TUNABLE(down_samples, down_samples, 1, 20);
ORION_TUNABLE(boost_samples, boost_samples, 0, 20);
ORION_TUNABLE(ewma_weight, ewma_weight, 2, 16);
ORION_TUNABLE(trend_threshold, trend_threshold, 1, 100);
ORION_TUNABLE(trend_boost, trend_boost, 1, 100);
ORION_TUNABLE(down_steps, down_steps, 1, 4);
ORION_TUNABLE(submit_idle_ms, submit_idle_ms, 4, 100);
ORION_TUNABLE(up_samples, up_samples, 1, 10);

/*
 * The KGSL tuning values live in the private profile data, not in the
 * controller.  They are reachable through the devfreq instance captured
 * at tz_start; access returns -ENODEV while the GPU is stopped.
 */
static struct devfreq_msm_adreno_tz_data *orion_priv(void)
{
	struct devfreq *devfreq = READ_ONCE(orion.devfreq);

	return devfreq ? devfreq->data : NULL;
}

#define ORION_PRIV_U32_ATTR(_name, _field, _min, _max) \
static ssize_t orion_##_name##_show(struct device *dev, \
		struct device_attribute *attr, char *buf) \
{ \
	struct devfreq_msm_adreno_tz_data *priv = orion_priv(); \
	\
	if (!priv) \
		return -ENODEV; \
	return scnprintf(buf, PAGE_SIZE, "%u\n", priv->_field); \
} \
static ssize_t orion_##_name##_store(struct device *dev, \
		struct device_attribute *attr, const char *buf, size_t count) \
{ \
	struct devfreq_msm_adreno_tz_data *priv = orion_priv(); \
	unsigned int value; \
	int ret = kstrtouint(buf, 0, &value); \
	\
	if (ret) \
		return ret; \
	if (!priv) \
		return -ENODEV; \
	if (value < (_min) || value > (_max)) \
		return -EINVAL; \
	priv->_field = value; \
	return count; \
} \
static DEVICE_ATTR_RW(orion_##_name)

/* 0 disables the submit boost; nonzero values are applied by KGSL. */
ORION_PRIV_U32_ATTR(tz_sample_floor, tz_sample_floor, 1, ORION_PRIV_MS_MAX);
ORION_PRIV_U32_ATTR(tz_min_busy, tz_min_busy, 1, ORION_PRIV_MS_MAX);
ORION_PRIV_U32_ATTR(tz_busy_ceiling, tz_busy_ceiling,
			1, ORION_PRIV_CEILING_MS_MAX);
ORION_PRIV_U32_ATTR(submit_boost_ms, submit_boost_ms,
			0, ORION_PRIV_BOOST_MS_MAX);
ORION_PRIV_U32_ATTR(submit_boost_step, submit_boost_step, 1, ORION_PRIV_STEP_MAX);

static ssize_t disable_busy_time_burst_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct devfreq_msm_adreno_tz_data *priv = orion_priv();

	if (!priv)
		return -ENODEV;
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			priv->disable_busy_time_burst);
}

static ssize_t disable_busy_time_burst_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct devfreq_msm_adreno_tz_data *priv = orion_priv();
	bool value;
	int ret = kstrtobool(buf, &value);

	if (ret)
		return ret;
	if (!priv)
		return -ENODEV;
	priv->disable_busy_time_burst = value;
	return count;
}
static DEVICE_ATTR_RW(disable_busy_time_burst);

/*
 * Context-aware enablement is owned by KGSL: tz_init clears it when CA
 * initialization fails and the TZ update entry reads it live, so report
 * the current value instead of caching one.
 */
static ssize_t ctxt_aware_enable_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct devfreq_msm_adreno_tz_data *priv = orion_priv();

	if (!priv)
		return -ENODEV;
	return scnprintf(buf, PAGE_SIZE, "%d\n", priv->ctxt_aware_enable);
}
static DEVICE_ATTR_RO(ctxt_aware_enable);

static ssize_t orion_stats_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE,
		"samples=%llu up=%llu down=%llu boosts=%llu tz=%llu sw=%llu\n",
		(unsigned long long)orion.stat_samples,
		(unsigned long long)orion.stat_up_transitions,
		(unsigned long long)orion.stat_down_transitions,
		(unsigned long long)orion.stat_boost_acquisitions,
		(unsigned long long)orion.stat_tz_decisions,
		(unsigned long long)orion.stat_software_decisions);
}
static DEVICE_ATTR_RO(orion_stats);

static ssize_t orion_reset_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned int value;
	int ret = kstrtouint(buf, 0, &value);

	if (ret)
		return ret;
	if (value != 1)
		return -EINVAL;

	/* Reset accounting and statistics, keeping app-selected policy. */
	orion_reset_controller();
	return count;
}
static DEVICE_ATTR_WO(orion_reset);

static ssize_t orion_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE,
		"load=%u ewma=%u tz=%u target=%u low=%u hold=%u ctx=%u demand=%u\n",
		orion.previous_load, orion.load_ewma, orion.tz_level,
		orion.target_level, orion.low_load_samples, orion.boost_hold,
		orion.last_context_count, orion.demand);
}
static DEVICE_ATTR_RO(orion_state);

/*
 * Returns GPU suspend time in millisecond.
 */
static u64 suspend_time_ms(void)
{
	u64 suspend_sampling_time;
	u64 time_diff = 0;

	if (suspend_start == 0)
		return 0;

	suspend_sampling_time = (u64)ktime_to_ms(ktime_get());
	time_diff = suspend_sampling_time - suspend_start;
	/* Update the suspend_start sample again */
	suspend_start = suspend_sampling_time;
	return time_diff;
}

static ssize_t gpu_load_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	unsigned long sysfs_busy_perc = 0;
	/*
	 * Average out the samples taken since last read
	 * This will keep the average value in sync with
	 * with the client sampling duration.
	 */
	spin_lock(&sample_lock);
	if (acc_total)
		sysfs_busy_perc = (acc_relative_busy * 100) / acc_total;

	/* Reset the parameters */
	acc_total = 0;
	acc_relative_busy = 0;
	spin_unlock(&sample_lock);
	return snprintf(buf, PAGE_SIZE, "%lu\n", sysfs_busy_perc);
}

/*
 * Returns the time in ms for which gpu was in suspend state
 * since last time the entry is read.
 */
static ssize_t suspend_time_show(struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	u64 time_diff = 0;

	spin_lock(&suspend_lock);
	time_diff = suspend_time_ms();
	/*
	 * Adding the previous suspend time also as the gpu
	 * can go and come out of suspend states in between
	 * reads also and we should have the total suspend
	 * since last read.
	 */
	time_diff += suspend_time;
	suspend_time = 0;
	spin_unlock(&suspend_lock);

	return snprintf(buf, PAGE_SIZE, "%llu\n", time_diff);
}

static DEVICE_ATTR_RO(gpu_load);

static DEVICE_ATTR_RO(suspend_time);

static const struct device_attribute *adreno_tz_attr_list[] = {
		&dev_attr_gpu_load,
		&dev_attr_suspend_time,
		&dev_attr_orion_up_threshold,
		&dev_attr_orion_down_threshold,
		&dev_attr_orion_boost_threshold,
		&dev_attr_orion_down_samples,
		&dev_attr_orion_boost_samples,
		&dev_attr_orion_ewma_weight,
		&dev_attr_orion_trend_threshold,
		&dev_attr_orion_trend_boost,
		&dev_attr_orion_down_steps,
		&dev_attr_orion_submit_idle_ms,
		&dev_attr_orion_up_samples,
		&dev_attr_orion_tz_sample_floor,
		&dev_attr_orion_tz_min_busy,
		&dev_attr_orion_tz_busy_ceiling,
		&dev_attr_orion_submit_boost_ms,
		&dev_attr_orion_submit_boost_step,
		&dev_attr_disable_busy_time_burst,
		&dev_attr_ctxt_aware_enable,
		&dev_attr_orion_stats,
		&dev_attr_orion_reset,
		&dev_attr_orion_state,
		NULL
};

static void compute_work_load(struct devfreq_dev_status *stats,
		struct devfreq_msm_adreno_tz_data *priv,
		struct devfreq *devfreq)
{
	u64 busy;

	spin_lock(&sample_lock);
	/*
	 * Keep collecting the stats till the client
	 * reads it. Average of all samples and reset
	 * is done when the entry is read
	 */
	acc_total += stats->total_time;
	busy = (u64)stats->busy_time * stats->current_frequency;
	do_div(busy, devfreq->profile->freq_table[0]);
	acc_relative_busy += busy;

	spin_unlock(&sample_lock);
}

/* Trap into the TrustZone, and call funcs there. */
static int __secure_tz_reset_entry2(unsigned int *scm_data, u32 size_scm_data,
					bool is_64)
{
	int ret;
	/* sync memory before sending the commands to tz */
	__iowmb();

	if (!is_64) {
		struct scm_desc desc = {
			.args[0] = scm_data[0],
			.args[1] = scm_data[1],
			.arginfo = SCM_ARGS(2),
		};
		spin_lock(&tz_lock);
		ret = scm_call2_atomic(SCM_SIP_FNID(SCM_SVC_IO, TZ_RESET_ID),
			&desc);
		spin_unlock(&tz_lock);
	} else {
		struct scm_desc desc = {0};

		desc.arginfo = 0;
		ret = scm_call2(SCM_SIP_FNID(SCM_SVC_DCVS,
				 TZ_RESET_ID_64), &desc);
	}
	return ret;
}

static int __secure_tz_update_entry3(unsigned int *scm_data, u32 size_scm_data,
		int *val, u32 size_val, struct devfreq_msm_adreno_tz_data *priv)
{
	int ret;
	/* sync memory before sending the commands to tz */
	__iowmb();

	if (!priv->is_64) {
		struct scm_desc desc = {
			.args[0] = scm_data[0],
			.args[1] = scm_data[1],
			.args[2] = scm_data[2],
			.arginfo = SCM_ARGS(3),
		};
		spin_lock(&tz_lock);
		ret = scm_call2_atomic(SCM_SIP_FNID(SCM_SVC_IO, TZ_UPDATE_ID),
			&desc);
		spin_unlock(&tz_lock);
		*val = ret;
	} else {
		unsigned int cmd_id;
		struct scm_desc desc = {0};

		desc.args[0] = scm_data[0];
		desc.args[1] = scm_data[1];
		desc.args[2] = scm_data[2];

		if (!priv->ctxt_aware_enable) {
			desc.arginfo = SCM_ARGS(3);
			cmd_id =  TZ_V2_UPDATE_ID_64;
		} else {
			/* Add context count infomration to update*/
			desc.args[3] = scm_data[3];
			desc.arginfo = SCM_ARGS(4);
			cmd_id =  TZ_V2_UPDATE_WITH_CA_ID_64;
		}
			ret = scm_call2(SCM_SIP_FNID(SCM_SVC_DCVS, cmd_id),
						&desc);
			*val = desc.ret[0];
	}
	return ret;
}

static int tz_init_ca(struct devfreq_msm_adreno_tz_data *priv)
{
	unsigned int tz_ca_data[2];
	struct scm_desc desc = {0};
	u8 *tz_buf;
	int ret;
	struct qtee_shm shm;

	/* Set data for TZ */
	tz_ca_data[0] = priv->bin.ctxt_aware_target_pwrlevel;
	tz_ca_data[1] = priv->bin.ctxt_aware_busy_penalty;

	if (!qtee_shmbridge_is_enabled()) {
		tz_buf = kzalloc(PAGE_ALIGN(sizeof(tz_ca_data)), GFP_KERNEL);
		if (!tz_buf)
			return -ENOMEM;
		desc.args[0] = virt_to_phys(tz_buf);
	} else {
		ret = qtee_shmbridge_allocate_shm(
				PAGE_ALIGN(sizeof(tz_ca_data)), &shm);
		if (ret)
			return -ENOMEM;
		tz_buf = shm.vaddr;
		desc.args[0] = shm.paddr;
	}

	memcpy(tz_buf, tz_ca_data, sizeof(tz_ca_data));
	/* Ensure memcpy completes execution */
	mb();
	dmac_flush_range(tz_buf,
		tz_buf + PAGE_ALIGN(sizeof(tz_ca_data)));

	desc.args[1] = sizeof(tz_ca_data);
	desc.arginfo = SCM_ARGS(2, SCM_RW, SCM_VAL);

	ret = scm_call2(SCM_SIP_FNID(SCM_SVC_DCVS,
			TZ_V2_INIT_CA_ID_64),
			&desc);
	if (!qtee_shmbridge_is_enabled())
		kzfree(tz_buf);
	else
		qtee_shmbridge_free_shm(&shm);

	return ret;
}

static int tz_init(struct devfreq_msm_adreno_tz_data *priv,
			unsigned int *tz_pwrlevels, u32 size_pwrlevels,
			unsigned int *version, u32 size_version)
{
	int ret;
	/* Make sure all CMD IDs are avaialble */
	if (scm_is_call_available(SCM_SVC_DCVS, TZ_INIT_ID_64) &&
			scm_is_call_available(SCM_SVC_DCVS, TZ_UPDATE_ID_64) &&
			scm_is_call_available(SCM_SVC_DCVS, TZ_RESET_ID_64)) {
		struct scm_desc desc = {0};
		u8 *tz_buf;
		struct qtee_shm shm;

		if (!qtee_shmbridge_is_enabled()) {
			tz_buf = kzalloc(PAGE_ALIGN(size_pwrlevels),
						GFP_KERNEL);
			if (!tz_buf)
				return -ENOMEM;
			desc.args[0] = virt_to_phys(tz_buf);
		} else {
			ret = qtee_shmbridge_allocate_shm(
					PAGE_ALIGN(size_pwrlevels), &shm);
			if (ret)
				return -ENOMEM;
			tz_buf = shm.vaddr;
			desc.args[0] = shm.paddr;
		}

		memcpy(tz_buf, tz_pwrlevels, size_pwrlevels);
		/* Ensure memcpy completes execution */
		mb();
		dmac_flush_range(tz_buf, tz_buf + PAGE_ALIGN(size_pwrlevels));

		desc.args[1] = size_pwrlevels;
		desc.arginfo = SCM_ARGS(2, SCM_RW, SCM_VAL);

		ret = scm_call2(SCM_SIP_FNID(SCM_SVC_DCVS, TZ_V2_INIT_ID_64),
				&desc);
		*version = desc.ret[0];
		if (!ret)
			priv->is_64 = true;
		if (!qtee_shmbridge_is_enabled())
			kzfree(tz_buf);
		else
			qtee_shmbridge_free_shm(&shm);
	} else
		ret = -EINVAL;

	 /* Initialize context aware feature, if enabled. */
	if (!ret && priv->ctxt_aware_enable) {
		if (priv->is_64 &&
			(scm_is_call_available(SCM_SVC_DCVS,
				TZ_V2_INIT_CA_ID_64)) &&
			(scm_is_call_available(SCM_SVC_DCVS,
				TZ_V2_UPDATE_WITH_CA_ID_64))) {
			ret = tz_init_ca(priv);
			/*
			 * If context aware feature initialization fails,
			 * just print an error message and return
			 * success as normal DCVS will still work.
			 */
			if (ret) {
				pr_err(TAG "tz: context aware DCVS init failed\n");
				priv->ctxt_aware_enable = false;
				return 0;
			}
		} else {
			pr_warn(TAG "tz: context aware DCVS not supported\n");
			priv->ctxt_aware_enable = false;
		}
	}

	return ret;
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

/*
 * Orion is an independent, demand-driven GPU governor.  TrustZone provides
 * the OPP direction from measured busy time and context count; Orion retains
 * the sample window so short idle gaps do not cause needless transitions.
 */
static int tz_get_target_freq(struct devfreq *devfreq, unsigned long *freq)
{
	int result = 0;
	struct devfreq_msm_adreno_tz_data *priv = devfreq->data;
	struct devfreq_dev_status *stats = &devfreq->last_status;
	int val = 0, level = 0, current_level;
	u64 sample_busy, sample_total;
	unsigned int scm_data[4];
	int context_count = 0;

	/* keeps stats.private_data == NULL   */
	result = devfreq_update_stats(devfreq);
	if (result) {
		pr_err(TAG "get_status failed %d\n", result);
		return result;
	}

	*freq = stats->current_frequency;
	priv->bin.total_time += stats->total_time;
	priv->bin.busy_time += stats->busy_time;

	if (stats->private_data)
		context_count =  *((int *)stats->private_data);

	/* Update the GPU load statistics */
	compute_work_load(stats, priv, devfreq);

	level = devfreq_get_freq_level(devfreq, stats->current_frequency);
	if (level < 0) {
		pr_err(TAG "bad freq %ld\n", stats->current_frequency);
		return level;
	}

	current_level = level;

	/*
	 * Do not waste CPU cycles running this algorithm if
	 * the GPU just started, or if less than FLOOR time
	 * has passed since the last run.  A mostly idle completed window is
	 * still useful: it feeds Orion's downscale hysteresis without paying for
	 * a TrustZone transaction.
	 */
	if (stats->total_time == 0 ||
		priv->bin.total_time < tz_sample_floor(priv)) {
		level = tz_apply_submit_boost(priv, level);
		*freq = devfreq->profile->freq_table[level];
		return 0;
	}

	if ((unsigned int)priv->bin.busy_time < tz_min_busy(priv)) {
		sample_total = priv->bin.total_time;
		sample_busy = priv->bin.busy_time;
		priv->bin.total_time = 0;
		priv->bin.busy_time = 0;
		level = orion_refine_target(devfreq, current_level, level,
					    sample_busy, sample_total, context_count);
		level = tz_apply_submit_boost(priv, level);
		*freq = devfreq->profile->freq_table[level];
		return 0;
	}

	/*
	 * If there is an extended block of busy processing,
	 * increase frequency.  Otherwise run the normal algorithm.
	 */
	if (!priv->tz_available) {
		val = 0;
		orion.stat_software_decisions++;
	} else if (!priv->disable_busy_time_burst &&
			priv->bin.busy_time > tz_busy_ceiling(priv)) {
		/* Local burst escalation, decided without TrustZone. */
		val = -1 * level;
		orion.stat_software_decisions++;
	} else {
		scm_data[0] = level;
		scm_data[1] = priv->bin.total_time;
		/* Busy time already measures work; panel Hz is not GPU demand. */
		scm_data[2] = priv->bin.busy_time;
		scm_data[3] = context_count;
		orion.stat_tz_decisions++;
		result = __secure_tz_update_entry3(scm_data, sizeof(scm_data),
					&val, sizeof(val), priv);
		if (result < 0)
			val = 0;
	}
	sample_total = priv->bin.total_time;
	sample_busy = priv->bin.busy_time;
	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;

	/*
	 * If the decision is to move to a different level, make sure the GPU
	 * frequency changes.
	 */
	if (val) {
		level += val;
		level = max(level, 0);
		level = min_t(int, level, devfreq->profile->max_state - 1);
	}
	level = tz_apply_submit_boost(priv, level);

	/*
	 * Estimate sustained work locally and use TrustZone's performance hint
	 * only while measured demand needs latency protection.
	 */
	level = orion_refine_target(devfreq, current_level, level,
				    sample_busy, sample_total, context_count);
	*freq = devfreq->profile->freq_table[level];
	return 0;
}

static int tz_notify(struct notifier_block *nb, unsigned long type, void *devp)
{
	int result = 0;
	struct devfreq *devfreq = devp;

	switch (type) {
	case ADRENO_DEVFREQ_NOTIFY_IDLE:
	case ADRENO_DEVFREQ_NOTIFY_RETIRE:
		mutex_lock(&devfreq->lock);
		result = update_devfreq(devfreq);
		mutex_unlock(&devfreq->lock);
		/* Nofifying partner bus governor if any */
		if (partner_gpu_profile && partner_gpu_profile->bus_devfreq) {
			mutex_lock(&partner_gpu_profile->bus_devfreq->lock);
			update_devfreq(partner_gpu_profile->bus_devfreq);
			mutex_unlock(&partner_gpu_profile->bus_devfreq->lock);
		}
		break;
	case ADRENO_DEVFREQ_NOTIFY_SUBMIT:
		mutex_lock(&devfreq->lock);
		if (devfreq_governor_is_ready(devfreq) && devfreq->data)
			tz_mark_submit_boost(devfreq->data);
		result = update_devfreq(devfreq);
		mutex_unlock(&devfreq->lock);
		if (partner_gpu_profile && partner_gpu_profile->bus_devfreq) {
			mutex_lock(&partner_gpu_profile->bus_devfreq->lock);
			update_devfreq(partner_gpu_profile->bus_devfreq);
			mutex_unlock(&partner_gpu_profile->bus_devfreq->lock);
		}
		break;
	default:
		break;
	}
	return notifier_from_errno(result);
}

static int tz_start(struct devfreq *devfreq)
{
	struct devfreq_msm_adreno_tz_data *priv;
	unsigned int tz_pwrlevels[MSM_ADRENO_MAX_PWRLEVELS + 1];
	int i, out, ret;
	unsigned int version = 0;
	struct msm_adreno_extended_profile *gpu_profile;

	if (partner_gpu_profile)
		return -EEXIST;

	gpu_profile = container_of(devfreq->profile,
			struct msm_adreno_extended_profile,
			profile);

	/*
	 * Assuming that we have only one instance of the adreno device
	 * connected to this governor,
	 * can safely restore the pointer to the governor private data
	 * from the container of the device profile
	 */
	devfreq->data = gpu_profile->private_data;
	partner_gpu_profile = gpu_profile;
	WRITE_ONCE(orion.devfreq, devfreq);

	priv = devfreq->data;
	orion_reset_controller();
	priv->submit_boost_pending = false;
	priv->last_submit_boost_ns = 0;
	priv->nb.notifier_call = tz_notify;

	out = 1;
	if (devfreq->profile->max_state > 9) {
		pr_info(TAG "using software governor path for expanded GPU table\n");
		priv->tz_available = false;
		ret = 0;
	} else {
		for (i = 0; i < devfreq->profile->max_state; i++)
			tz_pwrlevels[out++] = devfreq->profile->freq_table[i];
		tz_pwrlevels[0] = i;
		ret = tz_init(priv, tz_pwrlevels, sizeof(tz_pwrlevels), &version,
				sizeof(version));
	}

	INIT_WORK(&gpu_profile->partner_start_event_ws,
					do_partner_start_event);
	INIT_WORK(&gpu_profile->partner_stop_event_ws,
					do_partner_stop_event);
	INIT_WORK(&gpu_profile->partner_suspend_event_ws,
					do_partner_suspend_event);
	INIT_WORK(&gpu_profile->partner_resume_event_ws,
					do_partner_resume_event);

	if (ret != 0 || version > MAX_TZ_VERSION) {
		pr_warn(TAG "tz_init failed, using software governor path\n");
		priv->tz_available = false;
		ret = 0;
	} else if (devfreq->profile->max_state <= 9) {
		priv->tz_available = true;
	}

	for (i = 0; adreno_tz_attr_list[i] != NULL; i++)
		device_create_file(&devfreq->dev, adreno_tz_attr_list[i]);

	return kgsl_devfreq_add_notifier(devfreq->dev.parent, &priv->nb);
}

static int tz_stop(struct devfreq *devfreq)
{
	int i;
	struct devfreq_msm_adreno_tz_data *priv = devfreq->data;

	kgsl_devfreq_del_notifier(devfreq->dev.parent, &priv->nb);

	for (i = 0; adreno_tz_attr_list[i] != NULL; i++)
		device_remove_file(&devfreq->dev, adreno_tz_attr_list[i]);

	flush_workqueue(workqueue);

	/* leaving the governor and cleaning the pointer to private data */
	devfreq->data = NULL;
	partner_gpu_profile = NULL;
	WRITE_ONCE(orion.devfreq, NULL);
	return 0;
}

static int tz_suspend(struct devfreq *devfreq)
{
	struct devfreq_msm_adreno_tz_data *priv = devfreq->data;
	unsigned int scm_data[2] = {0, 0};

	if (priv->tz_available)
		__secure_tz_reset_entry2(scm_data, sizeof(scm_data), priv->is_64);

	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;
	priv->submit_boost_pending = false;
	priv->last_submit_boost_ns = 0;
	orion_reset_controller();
	return 0;
}

static int tz_handler(struct devfreq *devfreq, unsigned int event, void *data)
{
	int result;
	struct msm_adreno_extended_profile *gpu_profile;
	struct device_node *node = devfreq->dev.parent->of_node;

	/*
	 * We want to restrict this governor be set only for
	 * gpu devfreq devices.
	 */
	if (!of_device_is_compatible(node, "qcom,kgsl-3d0"))
		return -EINVAL;

	gpu_profile = container_of((devfreq->profile),
		struct msm_adreno_extended_profile, profile);

	switch (event) {
	case DEVFREQ_GOV_START:
		result = tz_start(devfreq);
		break;

	case DEVFREQ_GOV_STOP:
		/* Queue the stop work before the TZ is stopped */
		if (partner_gpu_profile && partner_gpu_profile->bus_devfreq)
			queue_work(workqueue,
				&gpu_profile->partner_stop_event_ws);
		spin_lock(&suspend_lock);
		suspend_start = 0;
		spin_unlock(&suspend_lock);
		result = tz_stop(devfreq);
		break;

	case DEVFREQ_GOV_SUSPEND:
		result = tz_suspend(devfreq);
		if (!result) {
			spin_lock(&suspend_lock);
			/* Collect the start sample for suspend time */
			suspend_start = (u64)ktime_to_ms(ktime_get());
			spin_unlock(&suspend_lock);
		}
		break;

	case DEVFREQ_GOV_RESUME:
		spin_lock(&suspend_lock);
		suspend_time += suspend_time_ms();
		/* Reset the suspend_start when gpu resumes */
		suspend_start = 0;
		spin_unlock(&suspend_lock);
		/* fallthrough */
	case DEVFREQ_GOV_INTERVAL:
		/* fallthrough, this governor doesn't use polling */
	default:
		result = 0;
		break;
	}

	if (!result && partner_gpu_profile && partner_gpu_profile->bus_devfreq)
		switch (event) {
		case DEVFREQ_GOV_START:
			queue_work(workqueue,
					&gpu_profile->partner_start_event_ws);
			break;
		case DEVFREQ_GOV_SUSPEND:
			queue_work(workqueue,
					&gpu_profile->partner_suspend_event_ws);
			break;
		case DEVFREQ_GOV_RESUME:
			queue_work(workqueue,
					&gpu_profile->partner_resume_event_ws);
			break;
		}

	return result;
}

static void _do_partner_event(struct work_struct *work, unsigned int event)
{
	struct devfreq *bus_devfreq;

	if (partner_gpu_profile == NULL)
		return;

	bus_devfreq = partner_gpu_profile->bus_devfreq;

	if (bus_devfreq)
		devfreq_governor_event(bus_devfreq, "gpubw_mon", event);
}

static void do_partner_start_event(struct work_struct *work)
{
	_do_partner_event(work, DEVFREQ_GOV_START);
}

static void do_partner_stop_event(struct work_struct *work)
{
	_do_partner_event(work, DEVFREQ_GOV_STOP);
}

static void do_partner_suspend_event(struct work_struct *work)
{
	_do_partner_event(work, DEVFREQ_GOV_SUSPEND);
}

static void do_partner_resume_event(struct work_struct *work)
{
	_do_partner_event(work, DEVFREQ_GOV_RESUME);
}


static struct devfreq_governor msm_adreno_orion = {
	.name = "orion",
	.get_target_freq = tz_get_target_freq,
	.event_handler = tz_handler,
};

static int __init msm_adreno_orion_init(void)
{
	workqueue = create_freezable_workqueue("governor_msm_adreno_orion_wq");

	if (workqueue == NULL)
		return -ENOMEM;

	return devfreq_add_governor(&msm_adreno_orion);
}
subsys_initcall(msm_adreno_orion_init);

static void __exit msm_adreno_orion_exit(void)
{
	int ret = devfreq_remove_governor(&msm_adreno_orion);

	if (ret)
		pr_err(TAG "failed to remove governor %d\n", ret);

	if (workqueue != NULL)
		destroy_workqueue(workqueue);
}

module_exit(msm_adreno_orion_exit);

MODULE_LICENSE("GPL v2");
