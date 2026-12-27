// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014-2018, 2019, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "arm-memlat-mon: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/slab.h>
#include <linux/irq.h>
#include <linux/cpu_pm.h>
#include <linux/cpu.h>
#include <linux/of_fdt.h>
#include "governor.h"
#include "governor_memlat.h"
#include <linux/perf_event.h>
#include <linux/of_device.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/refcount.h>
#include <linux/smp.h>
#include <linux/soc/qcom/llcc-pmu.h>
#ifdef CONFIG_ARM64
#include <asm/cputype.h>
#include <asm/sysreg.h>
#endif

#include <trace/events/power.h>

enum common_ev_idx {
	INST_IDX,
	CYC_IDX,
	STALL_IDX,
	NUM_COMMON_EVS
};
#define INST_EV		0x08
#define CYC_EV		0x11

enum mon_type {
	MEMLAT_CPU_GRP,
	MEMLAT_MON,
	COMPUTE_MON,
	NUM_MON_TYPES
};

/*
 * Identical events within a CPU group share one pinned perf event.
 * Ownership is serialized by the group's mons_lock.
 * Each consumer retains its own sampling baseline.
 */
struct memlat_shared_event {
	struct list_head node;
	struct perf_event *pevent;
	unsigned int event_id;
	int cpu;
	refcount_t users;
	u64 sample_total;
	u64 sample_enabled;
	u64 sample_running;
	bool sample_cached;
	bool error_reported;
};

struct event_data {
	struct memlat_shared_event *shared;
	struct perf_event *pevent;
	u64 prev_count;
	u64 prev_enabled;
	u64 prev_running;
	unsigned long last_delta;
	bool baseline_valid;
	bool valid;
	bool unsupported;
	bool failure_reported;
};

struct cpu_data {
	struct event_data common_evs[NUM_COMMON_EVS];
	unsigned long freq;
	unsigned long stall_pct;
	bool stall_valid;
};

/**
 * struct memlat_mon - A specific consumer of cpu_grp generic counters.
 *
 * @is_active:			Whether or not this mon is currently running
 *				memlat.
 * @cpus:			CPUs this mon votes on behalf of. Must be a
 *				subset of @cpu_grp's CPUs. If no CPUs provided,
 *				defaults to using all of @cpu_grp's CPUs.
 * @miss_ev_id:			The event code corresponding to the @miss_ev
 *				perf event. Will be 0 for compute.
 * @access_ev_id:		The event code corresponding to the @access_ev
 *				perf event. Optional - only needed for writeback
 *				percent.
 * @wb_ev_id:			The event code corresponding to the @wb_ev perf
 *				event. Optional - only needed for writeback
 *				percent.
 * @miss_ev:			The cache miss event consumer for this
 *				mon. Will be NULL for compute.
 * @access_ev:			The cache access event consumer for this
 *				mon. Optional - only needed for writeback
 *				percent.
 * @wb_ev:			The cache writeback event consumer for this
 *				mon. Optional - only needed for writeback
 *				percent.
 * @requested_update_ms:	The mon's desired polling rate. The lowest
 *				@requested_update_ms of all mons determines
 *				@cpu_grp's update_ms.
 * @hw:				The memlat_hwmon struct corresponding to this
 *				mon's specific memlat instance.
 * @cpu_grp:			The cpu_grp who owns this mon.
 */
struct memlat_mon {
	bool			is_active;
	cpumask_t		cpus;
	unsigned int		miss_ev_id;
	unsigned int		access_ev_id;
	unsigned int		wb_ev_id;
	unsigned int		requested_update_ms;
	struct event_data	*miss_ev;
	struct event_data	*access_ev;
	struct event_data	*wb_ev;
	struct memlat_hwmon	hw;
	struct dev_stats	*snapshot;
	spinlock_t		snapshot_lock;
	unsigned long		snapshot_valid_until;
	bool			snapshot_valid;
	bool			snapshot_pending;
	u64			snapshot_failures;

	struct memlat_cpu_grp	*cpu_grp;
};

/**
 * struct memlat_cpu_grp - A coordinator of both HW reads and devfreq updates
 * for one or more memlat_mons.
 *
 * @cpus:			The CPUs this cpu_grp will read events from.
 * @common_ev_ids:		The event codes of the events all mons need.
 * @cpus_data:			The cpus data array of length #cpus. Includes
 *				event_data of all the events all mons need as
 *				well as common computed cpu data like freq.
 * @last_update_ts:		Used to avoid redundant reads.
 * @last_ts_delta_us:		The time difference between the most recent
 *				update and the one before that. Used to compute
 *				effective frequency.
 * @work:			The delayed_work used for handling updates.
 * @update_ms:			The frequency with which @work triggers.
 * @num_mons:		The number of @mons for this cpu_grp.
 * @num_inited_mons:	The number of @mons who have probed.
 * @num_active_mons:	The number of @mons currently running
 *				memlat.
 * @mons:			All of the memlat_mon structs representing
 *				the different voters who share this cpu_grp.
 * @mons_lock:		A lock used to protect the @mons.
 */
struct memlat_cpu_grp {
	struct list_head shared_events;
	cpumask_t		cpus;
	unsigned int		common_ev_ids[NUM_COMMON_EVS];
	bool			check_common_events;
	bool			stall_is_backend;
	cpumask_t		optional_retry;
	unsigned long		retry_after;
	u64			allocation_failures;
	struct cpu_data		*cpus_data;
	ktime_t			last_update_ts;
	unsigned long		last_ts_delta_us;

	struct delayed_work	work;
	unsigned int		update_ms;

	unsigned int		num_mons;
	unsigned int		num_inited_mons;
	unsigned int		num_active_mons;
	struct memlat_mon	*mons;
	struct mutex		mons_lock;
};

struct memlat_mon_spec {
	enum mon_type type;
};

static inline unsigned int memlat_cpu_index(
		const struct cpumask *mask, unsigned int cpu)
{
	unsigned int member, index = 0;

	for_each_cpu(member, mask) {
		if (member == cpu)
			break;
		index++;
	}

	return index;
}

#define to_cpu_data(cpu_grp, cpu) \
	(&cpu_grp->cpus_data[memlat_cpu_index(&cpu_grp->cpus, cpu)])
#define to_common_evs(cpu_grp, cpu) \
	(cpu_grp->cpus_data[memlat_cpu_index(&cpu_grp->cpus, cpu)].common_evs)
#define to_devstats(mon, cpu) \
	(&mon->hw.core_stats[memlat_cpu_index(&mon->cpus, cpu)])
#define to_mon(hwmon) container_of(hwmon, struct memlat_mon, hw)

static struct workqueue_struct *memlat_wq;
static void reset_group_baselines(struct memlat_cpu_grp *cpu_grp);
static void retry_optional_events(struct memlat_cpu_grp *cpu_grp);
static void delete_event(struct memlat_cpu_grp *cpu_grp,
			 struct event_data *event);

static inline void read_event(struct memlat_cpu_grp *cpu_grp,
			      struct event_data *event)
{
	struct memlat_shared_event *shared = event->shared;
	u64 total, enabled, running;
	u64 count_delta, enabled_delta, running_delta;

	lockdep_assert_held(&cpu_grp->mons_lock);

	event->last_delta = 0;
	event->valid = false;

	if (!shared) {
		event->baseline_valid = false;
		return;
	}
	if (!cpu_online(shared->cpu)) {
		event->baseline_valid = false;
		return;
	}

	/*
	 * Read each physical perf event at most once per group update.
	 * Consumers retain independent cumulative baselines.
	 */
	if (!shared->sample_cached) {
		int state = READ_ONCE(shared->pevent->state);

		/*
		 * Report pinned scheduling errors once per observed
		 * error episode. Idle and inactive events are normal.
		 */
		if (state == PERF_EVENT_STATE_ERROR) {
			if (!shared->error_reported) {
				cpu_grp->allocation_failures++;
				pr_warn_ratelimited(
					"PMU scheduling error: CPU%d event 0x%x\n",
					shared->cpu, shared->event_id);
				shared->error_reported = true;
			}
		} else {
			shared->error_reported = false;
		}

		shared->sample_total =
			perf_event_read_value(shared->pevent,
					      &shared->sample_enabled,
					      &shared->sample_running);
		shared->sample_cached = true;
	}
	if (READ_ONCE(shared->pevent->state) == PERF_EVENT_STATE_ERROR) {
		event->baseline_valid = false;
		return;
	}

	total = shared->sample_total;
	enabled = shared->sample_enabled;
	running = shared->sample_running;

	if (!event->baseline_valid ||
	    total < event->prev_count ||
	    enabled < event->prev_enabled ||
	    running < event->prev_running)
		goto baseline;

	count_delta = total - event->prev_count;
	enabled_delta = enabled - event->prev_enabled;
	running_delta = running - event->prev_running;

	/*
	 * These counters are pinned. Reject incomplete scheduling
	 * rather than extrapolating unrelated counter intervals.
	 */
	if (enabled_delta && running_delta &&
	    running_delta == enabled_delta &&
	    count_delta <= ULONG_MAX) {
		event->last_delta = count_delta;
		event->valid = true;
	}

baseline:
	event->prev_count = total;
	event->prev_enabled = enabled;
	event->prev_running = running;
	event->baseline_valid = true;
}

static void reset_event_baseline(struct event_data *event)
{
	event->prev_count = 0;
	event->prev_enabled = 0;
	event->prev_running = 0;
	event->last_delta = 0;
	event->baseline_valid = false;
	event->valid = false;
}

/* A pinned event can enter ERROR after installation (e.g. on CPU online). */
static bool optional_failed(struct memlat_cpu_grp *grp,
			    struct event_data *event, unsigned int cpu)
{
	if (!event->pevent ||
	    READ_ONCE(event->pevent->state) != PERF_EVENT_STATE_ERROR)
		return false;
	cpumask_set_cpu(cpu, &grp->optional_retry);
	grp->retry_after = jiffies + msecs_to_jiffies(5000);
	return true;
}

static void update_counts(struct memlat_cpu_grp *cpu_grp)
{
	struct memlat_shared_event *shared;
	unsigned int cpu, i;
	struct memlat_mon *mon;
	ktime_t now = ktime_get();
	unsigned long delta = ktime_us_delta(now, cpu_grp->last_update_ts);

	lockdep_assert_held(&cpu_grp->mons_lock);

	/* Freezer/suspend gaps must not publish a pre-suspend rate window. */
	if (delta > max_t(unsigned long, 100000,
			  (unsigned long)cpu_grp->update_ms * 3000)) {
		reset_group_baselines(cpu_grp);
		delta = 1;
	}

	list_for_each_entry(shared, &cpu_grp->shared_events, node)
		shared->sample_cached = false;

	/* A same-tick restart/update must not turn into a divide-by-zero. */
	delta = max(delta, 1UL);

	cpu_grp->last_ts_delta_us = delta;
	cpu_grp->last_update_ts = now;

	for_each_cpu(cpu, &cpu_grp->cpus) {
		struct cpu_data *cpu_data = to_cpu_data(cpu_grp, cpu);
		struct event_data *common_evs = cpu_data->common_evs;

		for (i = 0; i < NUM_COMMON_EVS; i++)
			read_event(cpu_grp, &common_evs[i]);
		if (optional_failed(cpu_grp, &common_evs[STALL_IDX], cpu))
			delete_event(cpu_grp, &common_evs[STALL_IDX]);

		cpu_data->stall_valid =
			common_evs[STALL_IDX].valid &&
			common_evs[CYC_IDX].valid &&
			common_evs[CYC_IDX].last_delta;

		if (!cpu_data->stall_valid)
			common_evs[STALL_IDX].last_delta = 0;

		cpu_data->freq = common_evs[CYC_IDX].last_delta / delta;
		if (cpu_data->stall_valid)
			cpu_data->stall_pct = min_t(unsigned long, 100,
				mult_frac(100,
					 common_evs[STALL_IDX].last_delta,
					 common_evs[CYC_IDX].last_delta));
		else
			cpu_data->stall_pct = 0;

		/*
		 * Reuse the common counters: measuring execution throughput must
		 * not consume another pinned PMU slot or read the counters again.
		 * Keep validity explicit, including baseline-only/unscheduled
		 * samples, rather than making a missing measurement look idle.
		 */
		trace_memlat_cpu_sample(cpu,
			common_evs[INST_IDX].last_delta,
			common_evs[CYC_IDX].last_delta, delta,
			common_evs[INST_IDX].valid |
			(common_evs[CYC_IDX].valid << 1) |
			(cpu_data->stall_valid << 2));
	}

	for (i = 0; i < cpu_grp->num_mons; i++) {
		mon = &cpu_grp->mons[i];

		if (!mon->is_active || !mon->miss_ev)
			continue;

		for_each_cpu(cpu, &mon->cpus) {
			unsigned int mon_idx =
				memlat_cpu_index(&mon->cpus, cpu);
			if (!mon->requested_update_ms) {
				mon->miss_ev[mon_idx].baseline_valid = false;
				mon->miss_ev[mon_idx].valid = false;

				if (mon->wb_ev && mon->access_ev) {
					mon->wb_ev[mon_idx].baseline_valid = false;
					mon->wb_ev[mon_idx].valid = false;
					mon->access_ev[mon_idx].baseline_valid = false;
					mon->access_ev[mon_idx].valid = false;
				}
				continue;
			}

			read_event(cpu_grp, &mon->miss_ev[mon_idx]);

			if (mon->wb_ev_id && mon->access_ev_id) {
				read_event(cpu_grp, &mon->wb_ev[mon_idx]);
				read_event(cpu_grp, &mon->access_ev[mon_idx]);
				if (optional_failed(cpu_grp, &mon->wb_ev[mon_idx], cpu) ||
				    optional_failed(cpu_grp, &mon->access_ev[mon_idx], cpu)) {
					delete_event(cpu_grp, &mon->wb_ev[mon_idx]);
					delete_event(cpu_grp, &mon->access_ev[mon_idx]);
				}
			}
		}
	}
}

static void publish_snapshot(struct memlat_hwmon *hw)
{
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;
	unsigned int cpu;
	unsigned long flags;

	spin_lock_irqsave(&mon->snapshot_lock, flags);

	for_each_cpu(cpu, &mon->cpus) {
		struct cpu_data *cpu_data = to_cpu_data(cpu_grp, cpu);
		struct event_data *common_evs = cpu_data->common_evs;
		unsigned int mon_idx =
			memlat_cpu_index(&mon->cpus, cpu);
		struct dev_stats *devstats = &mon->snapshot[mon_idx];

		devstats->id = cpu;

		devstats->sample_valid = common_evs[CYC_IDX].valid &&
			(!mon->miss_ev ||
			 (common_evs[INST_IDX].valid &&
			  mon->miss_ev[mon_idx].valid));
		devstats->freq = cpu_data->freq;
		devstats->stall_valid = cpu_data->stall_valid && hw->use_stall;
		devstats->stall_pct = devstats->stall_valid ?
			cpu_data->stall_pct : 0;
		devstats->inst_count = common_evs[INST_IDX].last_delta;

		if (mon->miss_ev)
			devstats->mem_count =
				mon->miss_ev[mon_idx].last_delta;
		else {
			devstats->inst_count = 0;
			devstats->mem_count = 1;
		}

		devstats->wb_valid =
			mon->access_ev && mon->wb_ev &&
			mon->access_ev[mon_idx].valid &&
			mon->wb_ev[mon_idx].valid &&
			mon->access_ev[mon_idx].last_delta;

		if (devstats->wb_valid)
			devstats->wb_pct = min_t(unsigned long, 100,
				mult_frac(100, mon->wb_ev[mon_idx].last_delta,
					  mon->access_ev[mon_idx].last_delta));
		else
			devstats->wb_pct = 0;
	}

	/*
	 * Permit scheduling jitter, but do not retain measurements
	 * indefinitely when polling stops.
	 */
	mon->snapshot_valid_until = jiffies +
		msecs_to_jiffies(max_t(unsigned int, 100,
				      cpu_grp->update_ms * 3));
	mon->snapshot_valid = true;
	mon->snapshot_pending = true;
	mon->snapshot_failures = cpu_grp->allocation_failures;

	spin_unlock_irqrestore(&mon->snapshot_lock, flags);
}

static unsigned long get_cnt(struct memlat_hwmon *hw)
{
	struct memlat_mon *mon = to_mon(hw);
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&mon->snapshot_lock, flags);
	memcpy(hw->core_stats, mon->snapshot,
	       hw->num_cores * sizeof(*hw->core_stats));
	hw->new_sample = mon->snapshot_pending;
	hw->pmu_failures = mon->snapshot_failures;
	mon->snapshot_pending = false;

	if (!mon->snapshot_valid ||
	    time_after_eq(jiffies, mon->snapshot_valid_until)) {
		for (i = 0; i < hw->num_cores; i++) {
			hw->core_stats[i].sample_valid = false;
			hw->core_stats[i].stall_valid = false;
			hw->core_stats[i].wb_valid = false;
		}
	}
	spin_unlock_irqrestore(&mon->snapshot_lock, flags);

	return 0;
}

static void clear_snapshot(struct memlat_mon *mon)
{
	unsigned long flags;
	unsigned int cpu;

	spin_lock_irqsave(&mon->snapshot_lock, flags);

	mon->snapshot_valid = false;
	mon->snapshot_pending = false;
	mon->snapshot_valid_until = 0;

	memset(mon->snapshot, 0,
	       mon->hw.num_cores * sizeof(*mon->snapshot));

	for_each_cpu(cpu, &mon->cpus)
		mon->snapshot[memlat_cpu_index(&mon->cpus, cpu)].id = cpu;

	spin_unlock_irqrestore(&mon->snapshot_lock, flags);
}


static void delete_event(struct memlat_cpu_grp *cpu_grp,
			 struct event_data *event)
{
	lockdep_assert_held(&cpu_grp->mons_lock);

	reset_event_baseline(event);
	if (event->shared) {
		struct memlat_shared_event *shared = event->shared;

		event->shared = NULL;
		event->pevent = NULL;

		if (refcount_dec_and_test(&shared->users)) {
			list_del(&shared->node);
			perf_event_release_kernel(shared->pevent);
			kfree(shared);
		}
	}
}

static struct perf_event_attr *alloc_attr(void)
{
	struct perf_event_attr *attr;

	attr = kzalloc(sizeof(struct perf_event_attr), GFP_KERNEL);
	if (!attr)
		return attr;

	attr->type = PERF_TYPE_RAW;
	attr->size = sizeof(struct perf_event_attr);
	attr->pinned = 1;
	attr->exclude_idle = 1;

	return attr;
}

static int memlat_event_type(struct memlat_cpu_grp *grp, unsigned int id)
{
	/* Kona v2: raw dispatch can select the CPU PMU before LLCC probes. */
	if (grp->check_common_events && id == QCOM_LLCC_MISS_EVENT)
		return qcom_llcc_pmu_type();
	return PERF_TYPE_RAW;
}

static int set_event(struct memlat_cpu_grp *cpu_grp,
		     struct event_data *ev, int cpu,
		     unsigned int event_id,
		     struct perf_event_attr *attr)
{
	struct memlat_shared_event *shared;
	struct perf_event *pevent;
	int type;

	lockdep_assert_held(&cpu_grp->mons_lock);

	if (!event_id)
		return 0;

	if (WARN_ON_ONCE(ev->shared || ev->pevent))
		return -EBUSY;

	/* One type per ID within a group; reset the reused attr each time. */
	type = memlat_event_type(cpu_grp, event_id);
	if (type < 0)
		return type;
	attr->type = type;
	list_for_each_entry(shared, &cpu_grp->shared_events, node) {
		if (shared->cpu != cpu || shared->event_id != event_id)
			continue;

		refcount_inc(&shared->users);
		ev->shared = shared;
		ev->pevent = shared->pevent;
		return 0;
	}

	shared = kzalloc(sizeof(*shared), GFP_KERNEL);
	if (!shared)
		return -ENOMEM;

	attr->config = event_id;
	pevent = perf_event_create_kernel_counter(attr, cpu, NULL,
						 NULL, NULL);
	if (IS_ERR(pevent)) {
		kfree(shared);
		return PTR_ERR(pevent);
	}
	/*
	 * This vendor perf core can share by type/config alone. A profiler
	 * with different scheduling or privilege filters is not our counter.
	 * Drop only our reference; never reconfigure another consumer.
	 */
	if (pevent->attr.pinned != attr->pinned ||
	    pevent->attr.exclude_idle != attr->exclude_idle ||
	    pevent->attr.exclude_user != attr->exclude_user ||
	    pevent->attr.exclude_kernel != attr->exclude_kernel ||
	    pevent->attr.exclude_hv != attr->exclude_hv ||
	    pevent->attr.sample_period != attr->sample_period) {
		perf_event_release_kernel(pevent);
		kfree(shared);
		return -EBUSY;
	}
	if (READ_ONCE(pevent->state) == PERF_EVENT_STATE_ERROR) {
		perf_event_release_kernel(pevent);
		kfree(shared);
		return -EBUSY;
	}

	shared->cpu = cpu;
	shared->event_id = event_id;
	shared->pevent = pevent;
	refcount_set(&shared->users, 1);

	list_add_tail(&shared->node, &cpu_grp->shared_events);

	ev->shared = shared;
	ev->pevent = pevent;
	perf_event_enable(pevent);

	return 0;
}

static int init_common_evs(struct memlat_cpu_grp *cpu_grp,
			   struct perf_event_attr *attr)
{
	unsigned int cpu, i;
	int ret = 0;

	for_each_cpu(cpu, &cpu_grp->cpus) {
		struct event_data *common_evs = to_common_evs(cpu_grp, cpu);

		/* Required counters precede all optional pressure counters. */
		for (i = 0; i < STALL_IDX; i++) {
			ret = set_event(cpu_grp, &common_evs[i], cpu,
					cpu_grp->common_ev_ids[i], attr);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static void free_common_evs(struct memlat_cpu_grp *cpu_grp)
{
	unsigned int cpu, i;

	for_each_cpu(cpu, &cpu_grp->cpus) {
		struct event_data *common_evs = to_common_evs(cpu_grp, cpu);

		for (i = 0; i < NUM_COMMON_EVS; i++)
			delete_event(cpu_grp, &common_evs[i]);
	}
}

static void memlat_monitor_work(struct work_struct *work)
{
	int err;
	struct memlat_cpu_grp *cpu_grp =
		container_of(work, struct memlat_cpu_grp, work.work);
	struct memlat_mon *mon;
	unsigned int i;

	mutex_lock(&cpu_grp->mons_lock);
	if (!cpu_grp->num_active_mons || !cpu_grp->update_ms)
		goto unlock_out;
	retry_optional_events(cpu_grp);
	update_counts(cpu_grp);
	for (i = 0; i < cpu_grp->num_mons; i++) {
		struct devfreq *df;

		mon = &cpu_grp->mons[i];

		if (!mon->is_active || !mon->requested_update_ms)
			continue;

		publish_snapshot(&mon->hw);

		df = mon->hw.df;
		mutex_lock(&df->lock);

		if (READ_ONCE(df->dev_suspended) ||
		    df->stop_polling) {
			mutex_unlock(&df->lock);
			continue;
		}

		err = update_devfreq(df);
		if (err)
			dev_err(mon->hw.dev, "Memlat update failed: %d\n", err);
		mutex_unlock(&df->lock);
	}

	queue_delayed_work(memlat_wq, &cpu_grp->work,
			   msecs_to_jiffies(cpu_grp->update_ms));

unlock_out:
	mutex_unlock(&cpu_grp->mons_lock);
}

static void free_mon_events(struct memlat_mon *mon)
{
	unsigned int cpu;

	for_each_cpu(cpu, &mon->cpus) {
		unsigned int idx = memlat_cpu_index(&mon->cpus, cpu);

		if (mon->miss_ev)
			delete_event(mon->cpu_grp, &mon->miss_ev[idx]);
		if (mon->access_ev)
			delete_event(mon->cpu_grp, &mon->access_ev[idx]);
		if (mon->wb_ev)
			delete_event(mon->cpu_grp, &mon->wb_ev[idx]);
	}
}

/*
 * Raw perf event creation does NOT validate PMCEID in this kernel. Check
 * architectural optional events on the actual target CPU, not the PMU's
 * representative CPU (Kona exposes one PMU across heterogeneous cores).
 * The remote callback only reads registers; allocation remains sleepable.
 */
struct memlat_event_check {
	unsigned int id;
	bool supported;
};

#ifdef CONFIG_ARM64
static void memlat_check_common_event(void *info)
{
	struct memlat_event_check *check = info;
	u64 events;

	/*
	 * Kryo 5xx Silver: STALL_BACKEND_LD_CACHE, validated with dependent
	 * memory loads on SM8250. Not advertised by architectural PMCEID.
	 * Never apply this implementation-defined event to an Arm big core.
	 */
	if (check->id == 0xe9) {
		check->supported = (read_cpuid_id() & MIDR_CPU_MODEL_MASK) ==
			MIDR_KRYO5S;
		return;
	}
	events = check->id < 32 ? read_sysreg(pmceid0_el0) :
				 read_sysreg(pmceid1_el0);

	check->supported = events & BIT_ULL(check->id & 31);
}
#endif

static int memlat_common_event_supported(unsigned int cpu, unsigned int id)
{
	struct memlat_event_check check = { .id = id };
#ifdef CONFIG_ARM64
	int ret;

	if (!id || (id >= 64 && id != 0xe9))
		return false;

	cpus_read_lock();
	ret = smp_call_function_single(cpu, memlat_check_common_event,
				       &check, 1);
	cpus_read_unlock();
	if (ret)
		return ret;
#endif
	return check.supported;
}

static void set_optional_event(struct memlat_cpu_grp *cpu_grp,
			       struct event_data *event, unsigned int cpu,
			       unsigned int id, struct perf_event_attr *attr)
{
	int ret;

	if (!id || event->shared || event->unsupported)
		return;
	if (!cpu_online(cpu)) {
		cpumask_set_cpu(cpu, &cpu_grp->optional_retry);
		return;
	}
	ret = cpu_grp->check_common_events ?
		memlat_common_event_supported(cpu, id) : 1;
	if (ret < 0) {
		cpumask_set_cpu(cpu, &cpu_grp->optional_retry);
		return;
	}
	if (!ret) {
		event->unsupported = true;
		pr_info_ratelimited("CPU%u optional event 0x%x unavailable\n",
				    cpu, id);
		return;
	}

	ret = set_event(cpu_grp, event, cpu, id, attr);
	if (!ret && event->pevent &&
	    READ_ONCE(event->pevent->state) == PERF_EVENT_STATE_ERROR) {
		delete_event(cpu_grp, event);
		ret = -EBUSY;
	}
	if (ret) {
		cpu_grp->allocation_failures++;
		if (!event->failure_reported)
			pr_warn_ratelimited("CPU%u optional event 0x%x failed: %d\n",
					    cpu, id, ret);
	}
	event->failure_reported = !!ret;
	if (ret == -ENODEV || ret == -EBUSY || ret == -EAGAIN ||
	    ret == -ENOMEM || ret == -ENOSPC) {
		cpumask_set_cpu(cpu, &cpu_grp->optional_retry);
		cpu_grp->retry_after = jiffies + msecs_to_jiffies(5000);
	}
}

static bool memlat_stall_needed(struct memlat_cpu_grp *cpu_grp)
{
	unsigned int i;

	lockdep_assert_held(&cpu_grp->mons_lock);
	for (i = 0; i < cpu_grp->num_mons; i++)
		if (cpu_grp->mons[i].is_active &&
		    cpu_grp->mons[i].hw.use_stall)
			return true;
	return false;
}

static void free_optional_events(struct memlat_cpu_grp *cpu_grp)
{
	unsigned int cpu, i;

	for_each_cpu(cpu, &cpu_grp->cpus)
		delete_event(cpu_grp, &to_common_evs(cpu_grp, cpu)[STALL_IDX]);

	for (i = 0; i < cpu_grp->num_mons; i++) {
		struct memlat_mon *mon = &cpu_grp->mons[i];

		if (!mon->is_active)
			continue;
		for_each_cpu(cpu, &mon->cpus) {
			unsigned int idx = memlat_cpu_index(&mon->cpus, cpu);

			if (mon->access_ev)
				delete_event(cpu_grp, &mon->access_ev[idx]);
			if (mon->wb_ev)
				delete_event(cpu_grp, &mon->wb_ev[idx]);
		}
	}
}

static void init_optional_events(struct memlat_cpu_grp *cpu_grp,
				 struct perf_event_attr *attr)
{
	unsigned int cpu, i;
	bool need_stall = memlat_stall_needed(cpu_grp);

	if (!cpu_grp->num_active_mons)
		return;
	for_each_cpu(cpu, &cpu_grp->cpus) {
		if (cpu_online(cpu))
			cpumask_clear_cpu(cpu, &cpu_grp->optional_retry);
		if (need_stall)
			set_optional_event(cpu_grp,
					   &to_common_evs(cpu_grp, cpu)[STALL_IDX],
					   cpu, cpu_grp->common_ev_ids[STALL_IDX],
					   attr);
	}

	for (i = 0; i < cpu_grp->num_mons; i++) {
		struct memlat_mon *mon = &cpu_grp->mons[i];

		if (!mon->is_active || !mon->access_ev || !mon->wb_ev)
			continue;
		for_each_cpu(cpu, &mon->cpus) {
			unsigned int idx = memlat_cpu_index(&mon->cpus, cpu);

			if (mon->wb_ev[idx].unsupported)
				continue;
			set_optional_event(cpu_grp, &mon->access_ev[idx], cpu,
					   mon->access_ev_id, attr);
			if (!mon->access_ev[idx].pevent)
				continue;
			set_optional_event(cpu_grp, &mon->wb_ev[idx], cpu,
					   mon->wb_ev_id, attr);
			/* A partial ratio must not strand a pinned counter. */
			if (!mon->wb_ev[idx].pevent)
				delete_event(cpu_grp, &mon->access_ev[idx]);
		}
	}
}

static void retry_optional_events(struct memlat_cpu_grp *cpu_grp)
{
	struct perf_event_attr *attr;

	/*
	 * Use existing work after hotplug or transient slot pressure. Avoid
	 * repeated allocation at polling cadence or retrying unsupported IDs.
	 */
	if (!cpumask_intersects(&cpu_grp->optional_retry, cpu_online_mask))
		return;
	if (cpu_grp->retry_after &&
	    !time_after_eq(jiffies, cpu_grp->retry_after))
		return;
	cpu_grp->retry_after = 0;
	attr = alloc_attr();
	if (!attr)
		return;
	init_optional_events(cpu_grp, attr);
	kfree(attr);
}

static void set_update_ms(struct memlat_cpu_grp *cpu_grp);

static int start_hwmon(struct memlat_hwmon *hw)
{
	int ret = 0;
	unsigned int cpu;
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;
	bool should_init_cpu_grp;
	struct perf_event_attr *attr = alloc_attr();

	if (!attr)
		return -ENOMEM;

	mutex_lock(&cpu_grp->mons_lock);
	if (mon->is_active) {
		ret = -EBUSY;
		goto unlock_out;
	}

	should_init_cpu_grp = !cpu_grp->num_active_mons;
	cpu_grp->retry_after = 0;
	cpumask_clear(&cpu_grp->optional_retry);
	/*
	 * A newly started required monitor takes precedence over optional
	 * counters already running for another consumer in this group.
	 */
	free_optional_events(cpu_grp);
	if (should_init_cpu_grp) {
		ret = init_common_evs(cpu_grp, attr);
		if (ret)
			goto rollback;

		/* Start the rate window when counters start, not at probe time. */
		cpu_grp->last_update_ts = ktime_get();
	}

	if (mon->miss_ev) {
		for_each_cpu(cpu, &mon->cpus) {
			unsigned int idx = memlat_cpu_index(&mon->cpus, cpu);

			ret = set_event(cpu_grp, &mon->miss_ev[idx], cpu,
					mon->miss_ev_id, attr);
			if (ret)
				goto rollback;
		}
	}

	clear_snapshot(mon);
	mon->is_active = true;
	cpu_grp->num_active_mons++;
	init_optional_events(cpu_grp, attr);

	mon->requested_update_ms = hw->df->profile->polling_ms;
	set_update_ms(cpu_grp);

	goto unlock_out;

rollback:
	cpu_grp->allocation_failures++;
	free_mon_events(mon);
	if (should_init_cpu_grp)
		free_common_evs(cpu_grp);
	else
		init_optional_events(cpu_grp, attr);

unlock_out:
	mutex_unlock(&cpu_grp->mons_lock);
	kfree(attr);

	return ret;
}

static void stop_hwmon(struct memlat_hwmon *hw)
{
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;

	mutex_lock(&cpu_grp->mons_lock);
	if (!mon->is_active) {
		mutex_unlock(&cpu_grp->mons_lock);
		return;
	}

	mon->is_active = false;
	cpu_grp->num_active_mons--;
	free_mon_events(mon);
	if (!memlat_stall_needed(cpu_grp)) {
		unsigned int cpu;

		for_each_cpu(cpu, &cpu_grp->cpus)
			delete_event(cpu_grp,
				     &to_common_evs(cpu_grp, cpu)[STALL_IDX]);
	}

	clear_snapshot(mon);

	set_update_ms(cpu_grp);

	if (!cpu_grp->num_active_mons)
		free_common_evs(cpu_grp);
	else
		cpu_grp->retry_after = 0;
	mutex_unlock(&cpu_grp->mons_lock);
}

/**
 * We should set update_ms to the lowest requested_update_ms of all of the
 * active mons, or 0 (i.e. stop polling) if ALL active mons have 0.
 * This is expected to be called with cpu_grp->mons_lock taken.
 */
static void reset_group_baselines(struct memlat_cpu_grp *cpu_grp)
{
	struct memlat_shared_event *shared;
	unsigned int cpu, i;

	lockdep_assert_held(&cpu_grp->mons_lock);

	list_for_each_entry(shared, &cpu_grp->shared_events, node)
		shared->sample_cached = false;

	for_each_cpu(cpu, &cpu_grp->cpus) {
		struct cpu_data *data = to_cpu_data(cpu_grp, cpu);

		for (i = 0; i < NUM_COMMON_EVS; i++)
			reset_event_baseline(&data->common_evs[i]);

		data->freq = 0;
		data->stall_pct = 0;
		data->stall_valid = false;
	}

	for (i = 0; i < cpu_grp->num_mons; i++) {
		struct memlat_mon *mon = &cpu_grp->mons[i];

		if (!mon->is_active)
			continue;

		clear_snapshot(mon);

		for_each_cpu(cpu, &mon->cpus) {
			unsigned int idx =
				memlat_cpu_index(&mon->cpus, cpu);

			if (mon->miss_ev)
				reset_event_baseline(&mon->miss_ev[idx]);
			if (mon->access_ev)
				reset_event_baseline(&mon->access_ev[idx]);
			if (mon->wb_ev)
				reset_event_baseline(&mon->wb_ev[idx]);
		}
	}

	cpu_grp->last_update_ts = ktime_get();
	cpu_grp->last_ts_delta_us = 0;
}

static void reset_hwmon(struct memlat_hwmon *hw)
{
	struct memlat_cpu_grp *cpu_grp = to_mon(hw)->cpu_grp;

	mutex_lock(&cpu_grp->mons_lock);
	reset_group_baselines(cpu_grp);
	mutex_unlock(&cpu_grp->mons_lock);
}

static void set_update_ms(struct memlat_cpu_grp *cpu_grp)
{
	struct memlat_mon *mon;
	unsigned int i, new_update_ms = UINT_MAX;

	lockdep_assert_held(&cpu_grp->mons_lock);

	for (i = 0; i < cpu_grp->num_mons; i++) {
		mon = &cpu_grp->mons[i];
		if (mon->is_active && mon->requested_update_ms)
			new_update_ms =
				min(new_update_ms, mon->requested_update_ms);
	}

	if (new_update_ms == UINT_MAX)
		new_update_ms = 0;

	if (!new_update_ms) {
		cancel_delayed_work(&cpu_grp->work);
	} else if (new_update_ms != cpu_grp->update_ms) {
		if (!cpu_grp->update_ms)
			reset_group_baselines(cpu_grp);

		mod_delayed_work(memlat_wq, &cpu_grp->work,
				 msecs_to_jiffies(new_update_ms));
	}

	cpu_grp->update_ms = new_update_ms;
}

static void request_update_ms(struct memlat_hwmon *hw, unsigned int update_ms)
{
	struct devfreq *df = hw->df;
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;

	mutex_lock(&df->lock);
	df->profile->polling_ms = update_ms;
	mutex_unlock(&df->lock);

	mutex_lock(&cpu_grp->mons_lock);
	if (!update_ms || !mon->requested_update_ms) {
		unsigned int cpu;

		clear_snapshot(mon);

		for_each_cpu(cpu, &mon->cpus) {
			unsigned int idx =
				memlat_cpu_index(&mon->cpus, cpu);

			if (mon->miss_ev) {
				mon->miss_ev[idx].baseline_valid = false;
				mon->miss_ev[idx].valid = false;
			}
			if (mon->access_ev) {
				mon->access_ev[idx].baseline_valid = false;
				mon->access_ev[idx].valid = false;
			}
			if (mon->wb_ev) {
				mon->wb_ev[idx].baseline_valid = false;
				mon->wb_ev[idx].valid = false;
			}
		}
	}
	mon->requested_update_ms = update_ms;
	set_update_ms(cpu_grp);
	mutex_unlock(&cpu_grp->mons_lock);
}

static int get_mask_from_dev_handle(struct platform_device *pdev,
					cpumask_t *mask)
{
	struct device *dev = &pdev->dev;
	struct device_node *dev_phandle;
	struct device *cpu_dev;
	int cpu, i = 0;
	int ret = -ENOENT;

	dev_phandle = of_parse_phandle(dev->of_node, "qcom,cpulist", i++);
	while (dev_phandle) {
		for_each_possible_cpu(cpu) {
			cpu_dev = get_cpu_device(cpu);
			if (cpu_dev && cpu_dev->of_node == dev_phandle) {
				cpumask_set_cpu(cpu, mask);
				ret = 0;
				break;
			}
		}
		of_node_put(dev_phandle);
		dev_phandle = of_parse_phandle(dev->of_node,
						"qcom,cpulist", i++);
	}

	return ret;
}

static struct device_node *parse_child_nodes(struct device *dev)
{
	struct device_node *of_child;
	int ddr_type_of = -1;
	int ddr_type = of_fdt_get_ddrtype();
	int ret;

	for_each_child_of_node(dev->of_node, of_child) {
		ret = of_property_read_u32(of_child, "qcom,ddr-type",
							&ddr_type_of);
		if (!ret && (ddr_type == ddr_type_of)) {
			dev_dbg(dev,
				"ddr-type = %d, is matching DT entry\n",
				ddr_type_of);
			return of_child;
		}
	}
	return NULL;
}

#define DEFAULT_UPDATE_MS 100
static int memlat_cpu_grp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct memlat_cpu_grp *cpu_grp;
	int ret = 0;
	unsigned int event_id, num_cpus, num_mons;

	cpu_grp = devm_kzalloc(dev, sizeof(*cpu_grp), GFP_KERNEL);
	if (!cpu_grp)
		return -ENOMEM;

	if (get_mask_from_dev_handle(pdev, &cpu_grp->cpus)) {
		dev_err(dev, "No CPUs specified.\n");
		return -ENODEV;
	}

	num_mons = of_get_available_child_count(dev->of_node);

	if (!num_mons) {
		dev_err(dev, "No mons provided.\n");
		return -ENODEV;
	}

	cpu_grp->num_mons = num_mons;
	cpu_grp->num_inited_mons = 0;

	cpu_grp->mons =
		devm_kzalloc(dev, num_mons * sizeof(*cpu_grp->mons),
			     GFP_KERNEL);
	if (!cpu_grp->mons)
		return -ENOMEM;

	ret = of_property_read_u32(dev->of_node, "qcom,inst-ev", &event_id);
	if (ret) {
		dev_dbg(dev, "Inst event not specified. Using def:0x%x\n",
			INST_EV);
		event_id = INST_EV;
	}
	cpu_grp->common_ev_ids[INST_IDX] = event_id;

	ret = of_property_read_u32(dev->of_node, "qcom,cyc-ev", &event_id);
	if (ret) {
		dev_dbg(dev, "Cyc event not specified. Using def:0x%x\n",
			CYC_EV);
		event_id = CYC_EV;
	}
	cpu_grp->common_ev_ids[CYC_IDX] = event_id;
	cpu_grp->check_common_events = of_property_read_bool(dev->of_node,
							     "qcom,pmu-common-events");
	cpu_grp->stall_is_backend = of_property_read_bool(dev->of_node,
							  "qcom,stall-is-backend");

	ret = of_property_read_u32(dev->of_node, "qcom,stall-ev", &event_id);
	if (ret)
		dev_dbg(dev, "Stall event not specified. Skipping.\n");
	else
		cpu_grp->common_ev_ids[STALL_IDX] = event_id;

	num_cpus = cpumask_weight(&cpu_grp->cpus);
	cpu_grp->cpus_data =
		devm_kzalloc(dev, num_cpus * sizeof(*cpu_grp->cpus_data),
			     GFP_KERNEL);
	if (!cpu_grp->cpus_data)
		return -ENOMEM;

	INIT_LIST_HEAD(&cpu_grp->shared_events);
	mutex_init(&cpu_grp->mons_lock);
	INIT_DEFERRABLE_WORK(&cpu_grp->work, &memlat_monitor_work);
	cpu_grp->update_ms = 0;

	dev_set_drvdata(dev, cpu_grp);

	return 0;
}

static DEFINE_MUTEX(memlat_probe_lock);

static int memlat_mon_probe(struct platform_device *pdev, bool is_compute)
{
	struct device *dev = &pdev->dev;
	int ret = 0;
	struct memlat_cpu_grp *cpu_grp;
	struct memlat_mon *mon;
	struct memlat_hwmon *hw;
	unsigned int event_id, num_cpus, cpu;

	mutex_lock(&memlat_probe_lock);

	if (!memlat_wq)
		memlat_wq = create_freezable_workqueue("memlat_wq");

	if (!memlat_wq) {
		dev_err(dev, "Couldn't create memlat workqueue.\n");
		ret = -ENOMEM;
		goto unlock_probe;
	}

	cpu_grp = dev_get_drvdata(dev->parent);
	if (!cpu_grp) {
		dev_err(dev, "Mon initialized without cpu_grp.\n");
		ret = -ENODEV;
		goto unlock_probe;
	}

	mutex_lock(&cpu_grp->mons_lock);
	if (cpu_grp->num_inited_mons >= cpu_grp->num_mons) {
		ret = -EINVAL;
		mutex_unlock(&cpu_grp->mons_lock);
		goto unlock_probe;
	}

	mon = &cpu_grp->mons[cpu_grp->num_inited_mons];

	/* A previous failed probe may have left stale devres pointers. */
	memset(mon, 0, sizeof(*mon));
	mon->is_active = false;
	mon->requested_update_ms = 0;
	mon->cpu_grp = cpu_grp;

	if (get_mask_from_dev_handle(pdev, &mon->cpus)) {
		cpumask_copy(&mon->cpus, &cpu_grp->cpus);
	} else {
		if (!cpumask_subset(&mon->cpus, &cpu_grp->cpus)) {
			dev_err(dev,
				"Mon CPUs must be a subset of cpu_grp CPUs. mon=%*pbl cpu_grp=%*pbl\n",
				mon->cpus, cpu_grp->cpus);
			ret = -EINVAL;
			goto unlock_out;
		}
	}

	num_cpus = cpumask_weight(&mon->cpus);

	hw = &mon->hw;
	hw->of_node = of_parse_phandle(dev->of_node, "qcom,target-dev", 0);
	if (!hw->of_node) {
		dev_err(dev, "Couldn't find a target device.\n");
		ret = -ENODEV;
		goto unlock_out;
	}
	hw->dev = dev;
	hw->num_cores = num_cpus;
	hw->should_ignore_df_monitor = true;
	hw->core_stats = devm_kzalloc(dev, num_cpus * sizeof(*(hw->core_stats)),
				      GFP_KERNEL);
	if (!hw->core_stats) {
		ret = -ENOMEM;
		goto unlock_out;
	}

	mon->snapshot = devm_kcalloc(dev, num_cpus,
				    sizeof(*mon->snapshot), GFP_KERNEL);
	if (!mon->snapshot) {
		ret = -ENOMEM;
		goto unlock_out;
	}

	spin_lock_init(&mon->snapshot_lock);
	clear_snapshot(mon);

	for_each_cpu(cpu, &mon->cpus)
		to_devstats(mon, cpu)->id = cpu;

	hw->start_hwmon = &start_hwmon;
	hw->stop_hwmon = &stop_hwmon;
	hw->get_cnt = &get_cnt;
	hw->reset_hwmon = &reset_hwmon;
	/* Kona's new measurements must not retune other memlat consumers. */
	hw->use_stall = !cpu_grp->check_common_events ||
		of_property_read_bool(dev->of_node, "qcom,stall-telemetry");
	hw->stall_is_backend = cpu_grp->stall_is_backend && hw->use_stall;
	if (of_get_child_count(dev->of_node))
		hw->get_child_of_node = &parse_child_nodes;
	hw->request_update_ms = &request_update_ms;

	/*
	 * Compute mons rely solely on common events.
	 */
	if (is_compute) {
		mon->miss_ev_id = 0;
		mon->access_ev_id = 0;
		mon->wb_ev_id = 0;
	} else {
		mon->miss_ev =
			devm_kzalloc(dev, num_cpus * sizeof(*mon->miss_ev),
				     GFP_KERNEL);
		if (!mon->miss_ev) {
			ret = -ENOMEM;
			goto unlock_out;
		}

		ret = of_property_read_u32(dev->of_node, "qcom,cachemiss-ev",
						&event_id);
		if (ret) {
			dev_err(dev, "Cache miss event missing for mon: %d\n",
					ret);
			ret = -EINVAL;
			goto unlock_out;
		}
		mon->miss_ev_id = event_id;
		if (memlat_event_type(cpu_grp, event_id) == -EPROBE_DEFER) {
			ret = -EPROBE_DEFER;
			goto unlock_out;
		}

		ret = of_property_read_u32(dev->of_node, "qcom,access-ev",
					   &event_id);
		if (ret)
			dev_dbg(dev, "Access event not specified. Skipping.\n");
		else
			mon->access_ev_id = event_id;

		ret = of_property_read_u32(dev->of_node, "qcom,wb-ev",
					   &event_id);
		if (ret)
			dev_dbg(dev, "WB event not specified. Skipping.\n");
		else
			mon->wb_ev_id = event_id;

		if (mon->wb_ev_id && mon->access_ev_id) {
			mon->access_ev =
				devm_kzalloc(dev, num_cpus *
					     sizeof(*mon->access_ev),
					     GFP_KERNEL);
			mon->wb_ev =
				devm_kzalloc(dev, num_cpus *
					     sizeof(*mon->wb_ev), GFP_KERNEL);
			if (!mon->access_ev || !mon->wb_ev) {
				cpu_grp->allocation_failures++;
				mon->access_ev = NULL;
				mon->wb_ev = NULL;
				mon->access_ev_id = 0;
				mon->wb_ev_id = 0;
				dev_warn(dev, "No memory for optional WB counters\n");
			}
		}

	}

	/*
	 * Publish the fully initialized slot before registration.
	 * Governor registration may synchronously start the monitor.
	 * The probe mutex prevents another probe from reusing this slot.
	 */
	cpu_grp->num_inited_mons++;
	mutex_unlock(&cpu_grp->mons_lock);

	if (is_compute)
		ret = register_compute(dev, hw);
	else
		ret = register_memlat(dev, hw);

	if (ret) {
		mutex_lock(&cpu_grp->mons_lock);
		cpu_grp->num_inited_mons--;
		of_node_put(mon->hw.of_node);
		mon->hw.of_node = NULL;
		mutex_unlock(&cpu_grp->mons_lock);
	}

	goto unlock_probe;

unlock_out:
	of_node_put(mon->hw.of_node);
	mon->hw.of_node = NULL;
	mutex_unlock(&cpu_grp->mons_lock);
unlock_probe:
	mutex_unlock(&memlat_probe_lock);
	return ret;
}

static int arm_memlat_mon_driver_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret = 0;
	const struct memlat_mon_spec *spec = of_device_get_match_data(dev);
	enum mon_type type = NUM_MON_TYPES;

	if (spec)
		type = spec->type;

	switch (type) {
	case MEMLAT_CPU_GRP:
		ret = memlat_cpu_grp_probe(pdev);
		if (ret)
			break;

		if (of_get_available_child_count(dev->of_node))
			of_platform_populate(dev->of_node, NULL, NULL, dev);
		break;
	case MEMLAT_MON:
		ret = memlat_mon_probe(pdev, false);
		break;
	case COMPUTE_MON:
		ret = memlat_mon_probe(pdev, true);
		break;
	default:
		/*
		 * This should never happen.
		 */
		dev_err(dev, "Invalid memlat mon type specified: %u\n", type);
		return -EINVAL;
	}

	if (ret) {
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "Failure to probe memlat device: %d\n", ret);
		return ret;
	}

	return 0;
}

static const struct memlat_mon_spec spec[] = {
	[0] = { MEMLAT_CPU_GRP },
	[1] = { MEMLAT_MON },
	[2] = { COMPUTE_MON },
};

static const struct of_device_id memlat_match_table[] = {
	{ .compatible = "qcom,arm-memlat-cpugrp", .data = &spec[0] },
	{ .compatible = "qcom,arm-memlat-mon", .data = &spec[1] },
	{ .compatible = "qcom,arm-compute-mon", .data = &spec[2] },
	{}
};

static struct platform_driver arm_memlat_mon_driver = {
	.probe = arm_memlat_mon_driver_probe,
	.driver = {
		.name = "arm-memlat-mon",
		.of_match_table = memlat_match_table,
		.suppress_bind_attrs = true,
	},
};

module_platform_driver(arm_memlat_mon_driver);
