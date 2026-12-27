// SPDX-License-Identifier: GPL-2.0
/*
 * cpufreq_titan.c - TITAN: interconnect-aware CPU frequency governor
 *
 * TITAN is an optional cpufreq governor for Qualcomm SM8250-class platforms.
 * It is fully independent of schedutil and Atlas: it defines neither
 * schedutil_cpu_util() nor cpufreq_default_governor(), and it is registered
 * through the ordinary cpufreq governor interface (fs_initcall).
 *
 * Design thesis: frequency should track the *actual* system bottleneck.
 *
 *   R1 compute-bound        frequency tracks CPU utilization demand.
 *   R2 interconnect-bound   CPU frequency is not the lever; TITAN classifies
 *                           interconnect pressure from the ARM memlat
 *                           telemetry tracepoints (memlat_cpu_sample,
 *                           memlat_dev_meas, memlat_dev_update), damps
 *                           upward ramps when raising frequency no longer
 *                           reduces memory stall, and defers to the BW
 *                           vote domain.
 *   R3 GPU-bound            while the Adreno GPU is active, CPU frequency is
 *                           held at a bounded "feed the GPU" level derived
 *                           from kgsl devfreq notifications: SUBMIT work
 *                           edges plus rate-limited RETIRE liveness ticks.
 *
 * All modifiers are either derived from measured telemetry or bounded,
 * sysfs-tunable OPP-step additions (index domain) - never multiplicative
 * factors.  Telemetry is consume-only: TITAN casts no ICC/BW/GPU votes.
 *
 * Telemetry handling rules (fail-safe):
 *   - Invalid or missing samples never mean "idle/no pressure"; TITAN holds
 *     the last valid interpretation and decays it toward neutral over a
 *     bounded interval.
 *   - Samples older than 3x the memlat update interval (~300 ms) are stale.
 *   - Missing tracepoints (register returns -ENOSYS when CONFIG_TRACEPOINTS
 *     is off, or the emitter is absent) disable the memlat inputs; TITAN
 *     then behaves as a conservative util-driven governor.
 *   - GPU notifier absent => GPU modifier inert; TITAN functions normally.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include "sched.h"

#include <linux/sched/cpufreq.h>
#include <trace/events/power.h>
#include <linux/sched/sysctl.h>

#include <linux/device.h>
#include <linux/memlat.h>
#include <linux/seqlock.h>
#include <linux/hrtimer.h>
#include <linux/irq_work.h>
#include <linux/kthread.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/msm_adreno_devfreq.h>

/*
 * TITAN_OPP_SCAN_MAX bounds the OPP-step-count tunables (bounded_headroom,
 * drain_boost): a boost may advance at most this many table entries.  The
 * table walks in titan_step_up()/titan_level_pct() themselves are O(table
 * size) and atomic-safe (no sleeping); the SM8250 CPU OPP tables are far
 * below this bound in any case.
 */
#define TITAN_OPP_SCAN_MAX	32

/* Damping ring capacity (diminishing-returns history, §6.3). */
#define TITAN_DAMP_RING_SIZE	8

/*
 * Telemetry staleness reference: 3x the memlat monitor update interval
 * (update_ms defaults to 100 ms, arm-memlat-mon.c).  A sample older than
 * this is expired and must not drive a decision (§9).
 */
#define TITAN_TELEMETRY_STALE_NS	(300ULL * NSEC_PER_MSEC)

/*
 * DDR saturation detector debounce (§1 findings, fix design §2).
 * Bounded internal constants, NOT sysfs tunables: saturation is a
 * property of one physical DDR domain (global), while tunables are
 * per-policy on this platform, and the state machine runs in the
 * global tracepoint probe, which cannot reach per-policy tunables.
 * Precedent: TITAN_TELEMETRY_STALE_NS above and the GPU bind retry
 * policy below.
 *
 * TITAN_BW_SAT_HYST_PCT: deassert band below the OPP ceiling, in
 * percent.  At the 13732 MB/s kebab ceiling the band is 2059 MB/s
 * (deassert below 11673), which straddles both top-rung gaps of
 * ddr_bw_opp_table (13732-12207 = 1525, 12207-10437 = 1770;
 * kona.dtsi:1035-1050), so oscillation between adjacent top rungs can
 * never flap the published state.
 *
 * TITAN_BW_SAT_DWELL: consecutive at/above-capacity events required
 * before the first assert. The dwell counts EVENTS, not wall-clock time: the
 * decision path polls faster than the tracepoint cadence and would
 * complete dwell windows incorrectly (F1.2).
 */
#define TITAN_BW_SAT_HYST_PCT		15U
#define TITAN_BW_SAT_DWELL		3U

/* memlat_cpu_sample valid bits (include/trace/events/power.h:733-734). */
#define TITAN_MEMLAT_VALID_INST		(1U << 0)
#define TITAN_MEMLAT_VALID_CYCLES	(1U << 1)

/*
 * IPC advisory band for the per-CPU memory-pressure hint.  memlat_cpu_sample
 * carries no stall value (§13.1 #3), so a low IPC (instructions well below
 * cycles) with a non-trivial instruction count is treated as a memory-stall
 * *hint* only - never as a precise measurement (sequential PMU reads,
 * §13.1 #2).  The inst threshold keeps idle/low-activity CPUs from
 * generating false hints.
 */
#define TITAN_IPC_HINT_SHIFT		1	/* hint when inst*2 < cycles */
#define TITAN_IPC_HINT_MIN_INST		100000UL

/* GPU bind retry policy (lazy, bounded; §4.4). */
#define TITAN_GPU_BIND_MAX_RETRIES	3
#define TITAN_GPU_BIND_RETRY_MS		1000

/* Safety-net re-evaluation period (§5: bounded, self-requeuing). */
#define TITAN_SAFETY_PERIOD_NS		(100ULL * NSEC_PER_MSEC)

/* Tunable bounds. */
#define TITAN_PCT_MAX			100U
#define TITAN_DAMP_WINDOW_MIN		2U
#define TITAN_GPU_WINDOW_MIN_NS		(10ULL * NSEC_PER_MSEC)
#define TITAN_GPU_WINDOW_MAX_NS		(5ULL * NSEC_PER_SEC)
#define TITAN_BOOST_STEPS_MAX		8U

enum titan_ipi_level {
	TITAN_IPI_LOW	= 0,
	TITAN_IPI_MED	= 1,
	TITAN_IPI_HIGH	= 2,
};

enum titan_regime {
	TITAN_REGIME_R1_COMPUTE		= 0,
	TITAN_REGIME_R2_INTERCONNECT	= 1,
	TITAN_REGIME_R3_GPU		= 2,
};

/*
 * Two-state GPU model (hardening §2, findings-02).  Verified kgsl
 * semantics: the RETIRE notification is a rate-limited liveness tick
 * emitted only from work-coupled sources (kgsl_pwrscale.c:337-361,
 * 5 ms KGSL_GOVERNOR_CALL_INTERVAL); SUBMIT is a throttled work edge
 * (kgsl_pwrscale.c:228-236); IDLE is never dispatched.  The former
 * third state (RETIRE_STALL) was removed: tick expiry at an episode
 * end is indistinguishable from natural drain (empty drawqueue ->
 * active_cnt 0 -> NAP cancels the tick chain), so a "CPU is not
 * feeding the GPU fast enough" boost had no falsifiable trigger and
 * fired +1 OPP on every GPU-idle transition.
 */
enum titan_gpu_state {
	TITAN_GPU_IDLE		= 0,
	TITAN_GPU_ACTIVE	= 1,
};

/* One (cpu_freq, stall_pct) observation for the damping ring, stamped
 * with the memlat telemetry age it consumed (ts_ns = latest_dev_ts at
 * push time, 0 = never written).  Entries expire with their telemetry:
 * see the staleness guard in titan_damp_cap().
 */
struct titan_damp_entry {
	u32 freq;
	u32 stall_pct;
	u64 ts_ns;
};

struct titan_tunables {
	struct gov_attr_set	attr_set;

	/* Rate limiting (Atlas parity). */
	unsigned int		up_rate_limit_us;
	unsigned int		down_rate_limit_us;

	/* IPI classification thresholds (percent, 0-100). */
	unsigned int		ipi_stall_med;
	unsigned int		ipi_stall_high;
	unsigned int		ipi_wb_high;
	unsigned int		ipi_ratio_ceil;

	/*
	 * Cap level for a saturated BW domain, expressed as a percentage of
	 * valid OPP table entries (0-100).  Documented deviation from the
	 * §11.1 summary table: §6.2/§6.4(b) list not_a_bottleneck_level as a
	 * tunable but §11.1 omitted it; implemented as the 12th tunable in
	 * percent-of-table form so it adapts to multi-level OPP tables
	 * (memory #557/#560 off-by-one lesson).
	 */
	unsigned int		not_a_bottleneck_level;

	/* Bounded OPP-step modifiers (index domain). */
	unsigned int		bounded_headroom;
	unsigned int		drain_boost;
	unsigned int		feed_level;

	/* GPU window for ACTIVE/IDLE inference. */
	u64			gpu_active_window_ns;

	/* Damping ring occupancy (<= TITAN_DAMP_RING_SIZE). */
	unsigned int		damp_window;
};

struct titan_policy {
	struct cpufreq_policy	*policy;
	struct titan_tunables	*tunables;
	struct list_head	tunables_hook;

	/* Push-path state (mirrors sugov_policy field-for-field). */
	raw_spinlock_t		update_lock;	/* Serialize policy updates */
	u64			last_freq_update_time;
	s64			min_rate_limit_ns;
	s64			up_rate_delay_ns;
	s64			down_rate_delay_ns;
	unsigned int		next_freq;
	u64			request_generation;
	unsigned int		cached_raw_freq;
	unsigned int		prev_cached_raw_freq;

	/* The next fields are only needed if fast switch cannot be used: */
	struct			irq_work irq_work;
	struct			kthread_work work;
	struct			mutex work_lock;
	struct			kthread_worker worker;
	struct task_struct	*thread;

	bool			limits_changed;
	bool			need_freq_update;

	/* Damping ring (§6.3). */
	struct titan_damp_entry damp_ring[TITAN_DAMP_RING_SIZE];
	raw_spinlock_t		damp_lock;
	unsigned int		damp_idx;
	unsigned int		damp_count;

	/* Safety-net re-evaluation timer (§5). */
	struct hrtimer		safety_timer;

	/*
	 * Input stamps of the most recent decision, consumed by the safety
	 * timer to detect expiring inputs (§5): the freshest memlat sample
	 * timestamp behind the last decision (0 = the last decision consumed
	 * no telemetry) and the GPU-derived state at the last decision.  The
	 * timer re-evaluates only when one of these has moved since, so it
	 * is a bounded safety net, never a sampling loop.
	 */
	u64			timer_tel_ts;
	enum titan_gpu_state	timer_gpu_state;
	bool			telemetry_registered;
	bool			in_r2;
	u64			r2_entries;
	u64			r2_exits;
	const char		*r2_reason;

	/* Read-only observability counters (§11.2). */
	u64			stat_decisions;
	u64			stat_pushes_fast;
	u64			stat_pushes_target;
	u64			stat_fast_rejects;
	u64			stat_regime_r1;
	u64			stat_regime_r2;
	u64			stat_regime_r3;
	u64			stat_ipi_low;
	u64			stat_ipi_med;
	u64			stat_ipi_high;
	u64			stat_damp_caps;
	u64			stat_stale_events;
	u64			stat_gpu_modifier;
	u64			memlat_last_ts;
	u64			gpu_last_ts;
};

struct titan_cpu {
	struct update_util_data	update_util;
	struct titan_policy	*titan_policy;
	unsigned int		cpu;

	u64			last_update;
	unsigned long		util;
	unsigned long		max;

	struct sched_walt_cpu_load walt_load;

	/* memlat_cpu_sample cache (types match the tracepoint payload). */
	unsigned long		memlat_inst;
	unsigned long		memlat_cycles;
	unsigned long		memlat_interval_us;
	unsigned int		memlat_valid;
	u64			memlat_ts;
	bool			memlat_fresh;	/* holds a valid interpretation */

	/*
	 * memlat_dev_meas cache: per-core interconnect pressure view.  The
	 * tracepoint is emitted per monitored core (governor_memlat.c:435-441)
	 * with dev_id == Linux CPU number (arm-memlat-mon.c:400/482/1095), so
	 * no policy-list fan-out is needed: each policy's decision path reads
	 * its own CPUs' entries.  Types match the tracepoint payload.
	 */
	u64			dev_meas_ts;
	u32			dev_stall_pct;
	u32			dev_wb_pct;
	u32			dev_ratio;
	u32			dev_valid;
};

static DEFINE_PER_CPU(struct titan_cpu, titan_cpu);
/* Other policies can keep both probes live across a policy restart. */
static DEFINE_SEQLOCK(titan_sample_lock);
static DEFINE_PER_CPU(struct titan_tunables *, cached_tunables);
static struct titan_tunables *global_tunables;
static DEFINE_MUTEX(global_tunables_lock);

/* Scheduler-sample staleness, set at init like Atlas (WALT window based). */
static unsigned int titan_stale_ns;

/* ------------------------------------------------------------------------- */
/* Telemetry caches: memlat tracepoint probes                                 */
/* ------------------------------------------------------------------------- */
/*
 * All three probes run in preempt-disabled SRCU tracepoint context (4.19
 * tracepoint.h:242-332): cache values + timestamps only.  Never sleep, never
 * allocate, never retain the `name` pointer (the tracepoint core may free it
 * right after the probe returns).
 *
 * Cache layout (re-verified against the emitters; §5 findings:
 * hardening/findings-05-telemetry-consistency.md):
 *   - memlat_cpu_sample -> per-CPU cache in struct titan_cpu.  Remote write
 *     via per_cpu(); payload is published before a release-stored timestamp
 *     so a reader that acquire-loads a fresh timestamp observes a consistent
 *     sample. The sequence lock also covers a concurrent replacement.
 *   - memlat_dev_meas   -> per-CPU cache in struct titan_cpu.  Despite the
 *     name, this tracepoint is emitted per monitored core
 *     (governor_memlat.c:435-441) with dev_id == Linux CPU number
 *     (arm-memlat-mon.c:400/482/1095); the decision path aggregates over the
 *     policy's own CPUs, so no fan-out list is required.  Consumed for the
 *     DDR class only (titan_is_ddr_dev_name()): L3/LLCC measurements
 *     describe those bandwidth domains, not the CPU-frequency question.
 *   - memlat_dev_update -> per-device DDR vote slots.  The platform has
 *     three devfreq vote classes with incompatible numeric domains (L3 in
 *     Hz; LLCC and DDR in MHZ_TO_MBPS bandwidth numbers - the opp-hz cells
 *     hold bandwidth, not frequency), so only the DDR class enters TITAN's
 *     slot, and the cpu0/cpu4 DDR voters of the shared bus get separate
 *     slots (effective vote = max over fresh slots; see titan_bw_slots[]).
 *     A vote may legitimately be 0 (pressure released).
 */

/*
 * DDR vote block (memlat_dev_update).  A raw spinlock keeps the slot table,
 * ceiling and sample count consistent for readers.  It is taken with irqsave
 * at every site so lockdep sees one irq-safe usage; the decision path may
 * hold it while holding update_lock (also irqsave) - consistent order, no
 * nesting cycle (probes never take update_lock).
 *
 * Slot table (§5 F5.1/F5.3): the L3, LLCC and DDR devfreq classes carry
 * vote values in incompatible numeric domains - L3 votes are frequencies in
 * Hz (~9e8-1.6e9), LLCC and DDR votes are MHZ_TO_MBPS bandwidth numbers
 * (the opp-hz cells of the BW_OPP_ENTRY* macros hold bandwidth, not
 * frequency).  An unfiltered slot lets one L3 vote poison the DDR
 * saturation signal, so the probe filters by device-name substring and
 * stores DDR-class votes here only.  The cpu0 and cpu4 devbw-ddr target
 * nodes vote on the same physical DDR bus: separate slots, effective vote
 * = max over FRESH slots (never a sum - same domain, sum double-counts;
 * never last-write - one cluster's zero-transition emission would mask the
 * other cluster's live demand).  Slot 2 is a catch-all so a future DT
 * rename that still matches the class filter stays in the correct unit
 * domain instead of being dropped or mixed.  Per-slot timestamps let a
 * frozen slot age out independently instead of holding the effective vote
 * hostage.
 */
static DEFINE_RAW_SPINLOCK(titan_bw_lock);

#define TITAN_DDR_VOTE_SLOTS	3

struct titan_bw_vote_slot {
	u64 vote;		/* last DDR-class vote of this device */
	u64 ts;			/* emission time, ktime_get_ns() domain */
};

static struct titan_bw_vote_slot titan_bw_slots[TITAN_DDR_VOTE_SLOTS]
	__read_mostly;

/*
 * Published DDR saturation state (§1 fix design).  Written ONLY by the
 * dev_update probe (event cadence) and the resolve work under
 * titan_bw_lock; read by titan_bw_domain_saturated() (decision path)
 * and the read-only observability attributes.  The all-time vote
 * ratchet (F1.1) and the dead sample counter are removed.
 */
static struct {
	u64 capacity;		/* hardware OPP ceiling, MB/s; 0 = unresolved */
	bool asserted;		/* debounced published state */
	u32 dwell;		/* consecutive at/above-capacity events */
	u32 transitions;	/* published-state change count (cumulative) */
} titan_bw_sat __read_mostly;

/*
 * One-shot OPP ceiling resolution (§1 fix design §1).  Triggered by the
 * first DDR-class event, whose name proves the device exists; the
 * lookup itself sleeps (OPP table mutex) so it runs in workqueue
 * context only, never under titan_bw_lock (a raw spinlock) and never
 * in the atomic tracepoint probe.
 */
#define TITAN_BW_RESOLVE_NAME_LEN	128
static char titan_bw_resolve_name[TITAN_BW_RESOLVE_NAME_LEN];
static struct work_struct titan_bw_resolve_work;
static bool titan_bw_resolve_queued __read_mostly;

/* All callers hold titan_bw_lock. A fresh zero is a real release vote. */
static bool titan_bw_fresh_vote(u64 now, u64 *vote)
{
	unsigned int i;
	bool fresh = false;

	*vote = 0;
	for (i = 0; i < TITAN_DDR_VOTE_SLOTS; i++) {
		if (!titan_bw_slots[i].ts ||
		    now - titan_bw_slots[i].ts > TITAN_TELEMETRY_STALE_NS)
			continue;
		fresh = true;
		*vote = max(*vote, titan_bw_slots[i].vote);
	}
	return fresh;
}

static u64 titan_bw_release_floor(void)
{
	u64 capacity = titan_bw_sat.capacity;

	return capacity - mult_frac(capacity, TITAN_BW_SAT_HYST_PCT, 100);
}

/* Expire the old episode before replacing a slot. Otherwise the first
 * vote after silence can inherit a stale assertion or partial dwell.
 */
static void titan_bw_expire(u64 now)
{
	u64 vote;

	titan_bw_fresh_vote(now, &vote);
	if (vote < titan_bw_sat.capacity)
		titan_bw_sat.dwell = 0;
	if (titan_bw_sat.asserted && vote < titan_bw_release_floor()) {
		titan_bw_sat.asserted = false;
		titan_bw_sat.transitions++;
	}
}

/*
 * DDR saturation state machine (§1 fix design §2).  Called from the
 * dev_update probe under titan_bw_lock, on event cadence - never from
 * the decision path (F1.2).  Threshold logic lives here and nowhere
 * else; the decision path only consumes the published state.
 *
 * Assert: effective vote (max over fresh slots, §5 design) at or above
 * capacity for TITAN_BW_SAT_DWELL consecutive events.
 * Deassert: immediately below capacity - TITAN_BW_SAT_HYST_PCT band
 * (includes the zero-vote pressure-release event).  The asymmetry is
 * deliberate: under-assertion is the fail-safe direction, and pressure
 * release emits exactly one final zero-vote event after which no
 * further events arrive (governor_memlat.c:569), so a deassert dwell
 * would hold the saturated state forever.
 * Band-hold: a vote within [capacity - band, capacity) keeps the
 * published state (anti-chatter band) but breaks the dwell streak.
 */
static void titan_bw_sat_state_machine(u64 now)
{
	u64 capacity, vote;

	capacity = titan_bw_sat.capacity;
	if (!capacity)
		return;		/* unresolved: never claim (§9) */

	titan_bw_fresh_vote(now, &vote);

	if (vote >= capacity) {
		if (titan_bw_sat.dwell < TITAN_BW_SAT_DWELL)
			titan_bw_sat.dwell++;
		if (!titan_bw_sat.asserted &&
		    titan_bw_sat.dwell >= TITAN_BW_SAT_DWELL) {
			titan_bw_sat.asserted = true;
			titan_bw_sat.transitions++;
		}
	} else if (vote < titan_bw_release_floor()) {
		titan_bw_sat.dwell = 0;
		if (titan_bw_sat.asserted) {
			titan_bw_sat.asserted = false;
			titan_bw_sat.transitions++;
		}
	} else {
		/* Band-hold: keep the state, break the dwell streak. */
		titan_bw_sat.dwell = 0;
	}
}

/*
 * DDR-class device-name filter (§5 F5.2).  Trace names come from
 * dev_name(df->dev.parent) and are built by of_device_make_bus_id()
 * (drivers/of/platform.c:81-106), so they carry variable prefixes (bare
 * node name, %llx.%pOFn unit-address form, or parent:-prefixed forms).
 * Matching must therefore be substring based.  "llcc-ddr-lat" uniquely
 * identifies the two qcom,devbw-ddr target nodes of this platform; bare
 * "ddr-lat" must NOT be used - it also matches qcom,cpu4-cpu-ddr-latfloor,
 * a different domain.
 */
static bool titan_is_ddr_dev_name(const char *name)
{
	return name && strstr(name, "llcc-ddr-lat") != NULL;
}

/*
 * Map a DDR-class name to its vote slot: 0 = cpu0-cluster voter,
 * 1 = cpu4-cluster voter, 2 = catch-all for any other name matching the
 * class filter.  The dev_update dev_id is the latmon core id whose
 * measurement peaked, NOT the devfreq device (governor_memlat.c:569-576),
 * so the name is the only device identity in the event.
 */
static unsigned int titan_ddr_vote_slot(const char *name)
{
	if (strstr(name, "cpu0-llcc-ddr-lat"))
		return 0;
	if (strstr(name, "cpu4-llcc-ddr-lat"))
		return 1;
	return 2;
}

static void titan_memlat_cpu_probe(void *data, unsigned int cpu,
				   unsigned long inst, unsigned long cycles,
				   unsigned long interval_us,
				   unsigned int valid)
{
	struct titan_cpu *tc;
	unsigned long flags;

	if (cpu >= nr_cpu_ids)
		return;

	tc = &per_cpu(titan_cpu, cpu);

	write_seqlock_irqsave(&titan_sample_lock, flags);
	tc->memlat_inst = inst;
	tc->memlat_cycles = cycles;
	tc->memlat_interval_us = interval_us;
	tc->memlat_valid = valid;
	/* Release after the payload: readers acquire this timestamp first
	 * (titan_ipc_hint()), so a fresh ts orders the payload above.
	 */
	smp_store_release(&tc->memlat_ts, ktime_get_ns());
	write_sequnlock_irqrestore(&titan_sample_lock, flags);
}

static void titan_memlat_dev_probe(void *data, const char *name,
				   unsigned int dev_id, unsigned long inst,
				   unsigned long mem, unsigned long freq,
				   unsigned int stall, unsigned int wb,
				   unsigned int ratio, unsigned int valid)
{
	struct titan_cpu *tc;
	unsigned long flags;

	/*
	 * §5 F5.6: consume only the DDR class into the per-CPU stall/wb/ratio
	 * cache.  If memlat governors are attached to more than one class
	 * (e.g. L3 and DDR target devices), emissions for the same CPU from
	 * different devices would otherwise overwrite each other and the damp
	 * ring / IPI classification would consume an incoherent mix of
	 * domains.  L3/LLCC stall semantics belong to those bandwidth domains,
	 * not to CPU-frequency decisions.
	 */
	if (!titan_is_ddr_dev_name(name))
		return;

	if (dev_id >= nr_cpu_ids)
		return;

	tc = &per_cpu(titan_cpu, dev_id);

	write_seqlock_irqsave(&titan_sample_lock, flags);
	/* stall/wb are advisory percentages; clamp defensively (§9). */
	tc->dev_stall_pct = min_t(u32, stall, TITAN_PCT_MAX);
	tc->dev_wb_pct = min_t(u32, wb, TITAN_PCT_MAX);
	/*
	 * §5 F5.4: governor_memlat.c:415-419 leaves ratio as the RAW inst_count
	 * when mem_count == 0 - semantically meaningless and astronomically
	 * large.  The mem field is in-payload evidence of exactly that
	 * condition (mem == core_stats[].mem_count, the divisor).  Store the
	 * established "no information" sentinel so the min-aggregation in
	 * titan_next_freq() ignores it; storing 0 would pin the IPI
	 * classification at max pressure (ratio <= ceil reads as memory-
	 * intensive).
	 */
	tc->dev_ratio = inst && mem ? ratio : U32_MAX;
	tc->dev_valid = valid;
	/* Release the payload before readers acquire the timestamp. */
	smp_store_release(&tc->dev_meas_ts, valid & MEMLAT_SAMPLE_VALID ?
			  ktime_get_ns() : 0);
	write_sequnlock_irqrestore(&titan_sample_lock, flags);
	if (valid & MEMLAT_RESET) {
		unsigned int slot = titan_ddr_vote_slot(name);

		raw_spin_lock_irqsave(&titan_bw_lock, flags);
		titan_bw_slots[slot].ts = 0;
		titan_bw_expire(ktime_get_ns());
		raw_spin_unlock_irqrestore(&titan_bw_lock, flags);
	}
}

/*
 * Deferred OPP ceiling resolution (§1 fix design §1).  Runs in
 * workqueue context because dev_pm_opp_find_freq_floor() takes the OPP
 * table mutex (drivers/opp/core.c:481) and sleeps.
 *
 * The event name is dev_name(df->dev.parent) verbatim
 * (governor_memlat.c:570), so a platform-bus lookup finds exactly that
 * device; bus_find_device_by_name() takes a reference that must be
 * released (mirrors titan_gpu_bind_workfn).  Seeding ULONG_MAX and
 * taking the floor yields the highest *available* OPP of the device's
 * supported_hw-filtered table, written back in place (core.c:499-500);
 * dev_pm_opp_put() drops the reference the lookup took.  On kona both
 * DDR types top out at 13732 MB/s (kona.dtsi:1035-1050).
 *
 * Fail-safe (§9): any failure leaves the cached ceiling at 0 -
 * saturation is never claimed and TITAN runs fully util-driven.  The
 * one-shot trigger (queued flag) means the failure is logged at most
 * once per activation; no retry ladder (the triggering event already
 * proved the device and its OPP table exist - devfreq_devbw.c:685-718
 * adds the table before devfreq_add_device()).
 */
static void titan_bw_resolve_workfn(struct work_struct *work)
{
	struct device *dev;
	struct dev_pm_opp *opp;
	unsigned long rate = ULONG_MAX;
	unsigned long flags;
	u64 capacity;

	dev = bus_find_device_by_name(&platform_bus_type, NULL,
				      titan_bw_resolve_name);
	if (!dev) {
		pr_warn("titan: ddr lat '%s' vanished; saturation disabled\n",
			titan_bw_resolve_name);
		return;
	}

	opp = dev_pm_opp_find_freq_floor(dev, &rate);
	if (IS_ERR(opp)) {
		pr_warn("titan: OPP ceiling lookup failed for '%s' (%ld); saturation disabled\n",
			titan_bw_resolve_name, PTR_ERR(opp));
		put_device(dev);
		return;
	}

	capacity = rate;
	dev_pm_opp_put(opp);
	put_device(dev);

	raw_spin_lock_irqsave(&titan_bw_lock, flags);
	if (!titan_bw_sat.capacity) {
		titan_bw_sat.capacity = capacity;
		pr_info("titan: DDR capacity ceiling %llu MB/s\n", capacity);
	}
	raw_spin_unlock_irqrestore(&titan_bw_lock, flags);
}

static void titan_memlat_dev_update_probe(void *data, const char *name,
					  unsigned int dev_id,
					  unsigned long inst,
					  unsigned long mem,
					  unsigned long freq,
					  unsigned long vote)
{
	unsigned int slot;
	unsigned long flags;
	u64 now;
	bool queue_resolve;

	/*
	 * §5 F5.1: DDR class only.  L3 (Hz) and LLCC votes live in
	 * incompatible numeric domains; letting them into this slot would
	 * poison the saturation logic.
	 */
	if (!titan_is_ddr_dev_name(name))
		return;

	slot = titan_ddr_vote_slot(name);
	queue_resolve = false;

	raw_spin_lock_irqsave(&titan_bw_lock, flags);
	now = ktime_get_ns();
	titan_bw_expire(now);
	titan_bw_slots[slot].vote = vote;
	titan_bw_slots[slot].ts = now;

	/*
	 * One-shot ceiling-resolution trigger (§1 fix design §1): this
	 * event proves the device and its supported_hw-filtered OPP table
	 * exist, so hand its name to the deferred resolver.  Bounded name
	 * copy; a truncated name simply fails the lookup (fail-safe).  The
	 * lookup itself must NOT run here: the probe is atomic and the OPP
	 * API sleeps.
	 */
	if (!titan_bw_sat.capacity && !titan_bw_resolve_queued) {
		titan_bw_resolve_queued = true;
		snprintf(titan_bw_resolve_name,
			 sizeof(titan_bw_resolve_name), "%s", name);
		queue_resolve = true;
	}

	titan_bw_sat_state_machine(now);
	raw_spin_unlock_irqrestore(&titan_bw_lock, flags);

	if (queue_resolve)
		queue_work(system_unbound_wq, &titan_bw_resolve_work);
}

/*
 * Telemetry registration is refcounted across policies: the probes are
 * global, governor activity is per-policy.  The first start() registers, the
 * last stop() unregisters (§10.5) - no callback dispatch while no policy
 * runs TITAN, no dangling callbacks afterwards.  The 4.19 unregister calls
 * only publish the new probe list; the drain is the explicit
 * tracepoint_synchronize_unregister() inside titan_telemetry_put() (the
 * tracepoint.h contract requires it between the last unregistration and
 * the end of use), so after put() returns no probe can be running.
 *
 * A nonzero register return (e.g. -ENOSYS when CONFIG_TRACEPOINTS is off,
 * tracepoint.h:308-330) is NOT fatal: TITAN then runs without memlat
 * telemetry and falls back to conservative util-driven behavior (§9).
 */
static DEFINE_MUTEX(titan_telemetry_lock);
static bool titan_telemetry_active;
static unsigned int titan_telemetry_users;

static int titan_telemetry_get(void)
{
	int ret = 0;

	mutex_lock(&titan_telemetry_lock);

	if (!titan_telemetry_active) {
		/*
		 * Saturation detector lifecycle (§1): fresh state and a
		 * freshly initialized one-shot resolve work.  Re-init is
		 * safe because put() always cancels the work (sync) before
		 * the user count reaches zero again - same pattern as the
		 * GPU bind work (titan_gpu_get).
		 */
		INIT_WORK(&titan_bw_resolve_work, titan_bw_resolve_workfn);
		titan_bw_resolve_queued = false;

		ret = register_trace_memlat_cpu_sample(titan_memlat_cpu_probe,
						       NULL);
		if (ret)
			goto out;

		ret = register_trace_memlat_dev_meas(titan_memlat_dev_probe,
						     NULL);
		if (ret)
			goto out_unreg_cpu;

		ret = register_trace_memlat_dev_update(
				titan_memlat_dev_update_probe, NULL);
		if (ret)
			goto out_unreg_meas;

		titan_telemetry_active = true;
	}

	titan_telemetry_users++;
	goto out;

out_unreg_meas:
	unregister_trace_memlat_dev_meas(titan_memlat_dev_probe, NULL);
out_unreg_cpu:
	unregister_trace_memlat_cpu_sample(titan_memlat_cpu_probe, NULL);
	tracepoint_synchronize_unregister();
out:
	mutex_unlock(&titan_telemetry_lock);
	return ret;
}

static void titan_telemetry_put(void)
{
	mutex_lock(&titan_telemetry_lock);

	if (titan_telemetry_active && --titan_telemetry_users == 0) {
		unsigned long flags;

		unregister_trace_memlat_dev_update(titan_memlat_dev_update_probe,
						   NULL);
		unregister_trace_memlat_dev_meas(titan_memlat_dev_probe, NULL);
		unregister_trace_memlat_cpu_sample(titan_memlat_cpu_probe,
						   NULL);
		titan_telemetry_active = false;

		/*
		 * Drain the saturation detector (§1).  The unregister
		 * calls above only publish the new probe list: a probe
		 * already past its static-key check on another CPU can
		 * still complete (release_probes() frees via
		 * call_rcu_sched, kernel/tracepoint.c:110 - no grace
		 * period is waited inside unregister_trace_*()).  The
		 * probe body runs inside the call site's
		 * preempt_disable_notrace() region, so
		 * tracepoint_synchronize_unregister() (SRCU for rcuidle
		 * callers + synchronize_sched) guarantees no probe is
		 * in flight above before cancel_work_sync() drains the
		 * resolve work - otherwise a late probe could re-arm the
		 * work after the cancel.  Reset the transient detector
		 * state so the next activation re-resolves from scratch -
		 * a stale ceiling must never survive a governor switch.
		 * The cumulative transitions counter is kept (sysfs
		 * monotonic-counter convention, like the stat_* attrs).
		 */
		tracepoint_synchronize_unregister();
		cancel_work_sync(&titan_bw_resolve_work);
		raw_spin_lock_irqsave(&titan_bw_lock, flags);
		titan_bw_sat.capacity = 0;
		titan_bw_sat.asserted = false;
		titan_bw_sat.dwell = 0;
		memset(titan_bw_slots, 0, sizeof(titan_bw_slots));
		raw_spin_unlock_irqrestore(&titan_bw_lock, flags);
		titan_bw_resolve_queued = false;
	}

	mutex_unlock(&titan_telemetry_lock);
}

/* ------------------------------------------------------------------------- */
/* GPU workload awareness: KGSL devfreq notifier (consume-only)               */
/* ------------------------------------------------------------------------- */
/*
 * kgsl_devfreq_add_notifier()/kgsl_devfreq_del_notifier() are verified at
 * kgsl_pwrscale.c:957-991: both take struct device * plus a notifier_block,
 * both return int, and both dereference dev_get_drvdata() (-ENODEV while
 * kgsl probe has not run yet).  They funnel into the SRCU notifier chain:
 * register may sleep (notifier.c:425-443), unregister is SRCU-synchronized
 * (notifier.c:455-473) - after del returns, no in-flight callback can
 * exist, which makes stop()-time teardown ordering trivially safe.
 * ADRENO_DEVFREQ_NOTIFY_IDLE never fires (audit 03; only SUBMIT/RETIRE
 * dispatch sites exist), so GPU state is derived from event history
 * (architecture §4.4), not from an IDLE event.
 *
 * Event semantics (verified against kgsl_pwrscale.c):
 *   - SUBMIT (:1510): throttled submit edge (>=2 ms spacing / EOF /
 *     queued >=3), dispatched from the devfreq workqueue (:228-236).
 *   - RETIRE (:1499): liveness tick from the pwrscale update path while
 *     the GPU is awake.
 *
 * GPU state is consumed at decision time only (§4.4/§6.2): TITAN never
 * votes on GPU devfreq/ICC and never calls update_devfreq().  The notifier
 * records timestamps only - there is no policy fan-out; re-evaluation
 * rides the normal update_util hook events and the safety timer (§5).
 *
 * Lifecycle (§10.5): registered in titan_start(), unregistered in
 * titan_stop(), refcounted across policies (titan_gpu_get/put below).
 * Device discovery is lazy and bounded: adreno registers at device_initcall
 * (level 6) while a policy may select TITAN earlier or later;
 * TITAN_GPU_BIND_MAX_RETRIES retries, after which the GPU modifier stays
 * inert and TITAN functions normally (§9).
 */

#define TITAN_GPU_COMPAT	"qcom,kgsl-3d0"

struct titan_gpu {
	struct notifier_block	nb;
	struct device		*dev;		/* refcounted while bound */
	bool			bound;
	unsigned int		users;		/* policies running TITAN */

	/*
	 * Event history (ktime_get_ns; 0 = never).  No derived state is
	 * stored: classification is a pure function of these timestamps
	 * plus the tunable window (§4.4).  SUBMIT stamps a throttled work
	 * edge (kgsl_pwrscale.c:228-236); RETIRE stamps a rate-limited
	 * liveness tick from work-coupled sources (kgsl_pwrscale.c:337-361),
	 * NOT a drain event - the real retire path dispatches no notifier
	 * (kgsl_pwrscale.c:240-259).  Findings-02 §1.
	 */
	u64			last_submit_ts;
	u64			last_retire_ts;

	/* Lazy-bind bookkeeping. */
	u32			bind_retries;
	struct delayed_work	bind_work;
};

static struct titan_gpu titan_gpu;
static DEFINE_MUTEX(titan_gpu_lock);

/*
 * Notifier callback: workqueue (process) context, kept to timestamp writes.
 * The timestamp stores need no lock against readers: each is a single
 * aligned u64 (atomic on arm64, never torn).  A reader snapshotting across
 * two writer stores can observe a momentarily mixed pair; the derivation
 * takes a single-read snapshot so its classification is internally
 * consistent with the snapshot it read, and the residual race (a writer
 * landing after the snapshot) is bounded by the re-decision cadence
 * (scheduler hook or the 100 ms safety timer).  Findings-02 F2-c.
 * Never sleep; the payload (struct devfreq *) belongs to KGSL lifetime and
 * is only NULL-checked here.
 */
static int titan_gpu_notifier_cb(struct notifier_block *nb,
				 unsigned long action, void *payload)
{
	u64 now = ktime_get_ns();

	if (!payload)
		return NOTIFY_DONE;

	switch (action) {
	case ADRENO_DEVFREQ_NOTIFY_SUBMIT:
		titan_gpu.last_submit_ts = now;
		break;
	case ADRENO_DEVFREQ_NOTIFY_RETIRE:
		titan_gpu.last_retire_ts = now;
		break;
	default:
		/*
		 * IDLE is never dispatched by kgsl: the only notifier sites
		 * are the RETIRE tick (kgsl_pwrscale.c:1492-1501) and the
		 * SUBMIT work edge (:1503-1512).  Ignore unknown actions.
		 */
		return NOTIFY_DONE;
	}

	return NOTIFY_DONE;
}

/*
 * Pure derivation from event history (§4.4), called from decision context
 * (update_util hook, safety timer) with the tunable classification window.
 *
 * Both timestamps are loaded exactly once into a snapshot pair (F2-c):
 * the notifier writes them locklessly, and a second read could straddle
 * a writer and mix instants inside one decision.
 *
 * Semantics (findings-02 §1): SUBMIT stamps a throttled work edge
 * (kgsl_pwrscale.c:228-236); RETIRE stamps a rate-limited liveness tick
 * (<= 5 ms, kgsl_pwrscale.c:337-361) emitted only from work-coupled
 * sources - dispatcher cycles while inflight > 0, and the 16 ms
 * mid-frame sampler gated on state == ACTIVE plus a nonzero drawqueue
 * context count (kgsl_pwrscale.c:392-394).  At an episode end the queue
 * drains, active_cnt hits 0 and the NAP transition cancels the mid-frame
 * chain, so ticks stop at the last real work.  "A tick or submit inside
 * the window" is therefore a valid GPU-bound proxy; the window acts
 * purely as boundary grace at flow edges (the tick period is below every
 * legal window, so there is no discrimination inside a flow - F2-a).
 *
 * The former RETIRE_STALL state is gone (F2-b): tick expiry is
 * indistinguishable from a natural episode end - real CPU starvation
 * produces the same kgsl signal pattern (empty drawqueue -> mid-frame
 * gate closes -> ticks stop) - so the +1 OPP "feed the GPU" boost had
 * no falsifiable trigger and fired on every GPU-idle transition while
 * the device was powering down.
 */
static enum titan_gpu_state titan_gpu_derive_state(u64 now, u64 window_ns)
{
	u64 submit_ts = titan_gpu.last_submit_ts;
	u64 retire_ts = titan_gpu.last_retire_ts;
	u64 last_ts = max(submit_ts, retire_ts);

	if (!last_ts)
		return TITAN_GPU_IDLE;

	/* Events flowing inside the window: GPU work machinery was live. */
	if (now - last_ts <= window_ns)
		return TITAN_GPU_ACTIVE;

	return TITAN_GPU_IDLE;
}

static int titan_gpu_match(struct device *dev, void *data)
{
	if (dev->of_node &&
	    of_device_is_compatible(dev->of_node, TITAN_GPU_COMPAT))
		return 1;
	return 0;
}

/*
 * Lazy bind (process context, system_unbound_wq).  Both kgsl notifier calls
 * may sleep (SRCU chain, notifier.c:425-473), so they run here, never in
 * atomic context.  bus_find_device() returns a refcount-taken device: on
 * success the reference transfers to titan_gpu.dev (released in
 * titan_gpu_put()); on failure it is dropped here.
 */
static void titan_gpu_bind_workfn(struct work_struct *work)
{
	struct device *dev;
	bool retry;

	dev = bus_find_device(&platform_bus_type, NULL, NULL,
			      titan_gpu_match);

	mutex_lock(&titan_gpu_lock);

	/*
	 * Idempotence guard (F7-d): a concurrent titan_gpu_get() can
	 * re-queue this work while a previous binding is still live (the
	 * racing titan_gpu_put() has not torn it down yet).  Re-adding the
	 * notifier would hit notifier_chain_register()'s double-register
	 * WARN (notifier.c:24-27) and leak the device reference by
	 * overwriting titan_gpu.dev.  Drop the probe reference instead.
	 */
	if (titan_gpu.bound) {
		if (dev)
			put_device(dev);
		mutex_unlock(&titan_gpu_lock);
		return;
	}

	if (dev && kgsl_devfreq_add_notifier(dev, &titan_gpu.nb) == 0) {
		titan_gpu.dev = dev;		/* ownership transferred */
		titan_gpu.bound = true;
		dev = NULL;
	}

	if (dev)
		put_device(dev);		/* not found, or add failed */

	/*
	 * Bounded retry while a user is active and the device is not up yet
	 * (add_notifier -ENODEV means kgsl probe has not set drvdata).  The
	 * re-queue happens under the lock and checks the user count; a
	 * concurrent titan_gpu_put() cancel that catches this re-queue is
	 * repaired by titan_gpu_put()'s re-arm path (F7-d), so a new user
	 * that re-activates the block never loses its bind attempt.
	 */
	retry = !titan_gpu.bound && titan_gpu.users &&
		titan_gpu.bind_retries < TITAN_GPU_BIND_MAX_RETRIES;
	if (retry) {
		titan_gpu.bind_retries++;
		queue_delayed_work(system_unbound_wq, &titan_gpu.bind_work,
				   msecs_to_jiffies(TITAN_GPU_BIND_RETRY_MS));
	}

	mutex_unlock(&titan_gpu_lock);
}

/*
 * Refcounted lifecycle, called from titan_start()/titan_stop() (§10.5).
 * Binding is best-effort: get() never fails; a GPU that never appears
 * leaves the modifier inert (§9), never a start() failure.
 */
static void titan_gpu_get(void)
{
	mutex_lock(&titan_gpu_lock);

	if (titan_gpu.users++ == 0) {
		titan_gpu.nb.notifier_call = titan_gpu_notifier_cb;
		titan_gpu.bind_retries = 0;
		/*
		 * The bind work is initialized once at module registration
		 * (titan_register) and never re-initialized: a re-init on
		 * 0 -> 1 could race a concurrent titan_gpu_put() cancel
		 * that has not drained a pending retry work yet, and
		 * re-initializing a work still linked in a pool worklist
		 * is contractually invalid (INIT_LIST_HEAD,
		 * workqueue.h:243-253).  queue_delayed_work() alone is
		 * safe in every work state (no-op on pending, re-run on
		 * running - workfn is idempotent), so plain queueing is
		 * sufficient to (re-)arm the bind for this user.  The
		 * first attempt runs promptly (delay 0); retries are
		 * delayed.  Concurrent policy starts never duplicate the
		 * bind: only the 0 -> 1 transition queues here.
		 */
		queue_delayed_work(system_unbound_wq, &titan_gpu.bind_work,
				   0);
	}

	mutex_unlock(&titan_gpu_lock);
}

static void titan_gpu_put(void)
{
	mutex_lock(&titan_gpu_lock);
	if (--titan_gpu.users > 0) {
		mutex_unlock(&titan_gpu_lock);
		return;
	}
	mutex_unlock(&titan_gpu_lock);

	/*
	 * Last user gone: cancel any pending bind first (this also waits
	 * for a running bind_workfn to finish), then decide under the
	 * lock, re-checking the user count.
	 */
	cancel_delayed_work_sync(&titan_gpu.bind_work);

	mutex_lock(&titan_gpu_lock);
	if (titan_gpu.users == 0) {
		if (titan_gpu.bound) {
			/* SRCU-synchronized: no in-flight callback remains. */
			kgsl_devfreq_del_notifier(titan_gpu.dev, &titan_gpu.nb);
			put_device(titan_gpu.dev);
			titan_gpu.dev = NULL;
			titan_gpu.bound = false;
		}
		titan_gpu.bind_retries = 0;
		titan_gpu.last_submit_ts = 0;
		titan_gpu.last_retire_ts = 0;
	} else if (!titan_gpu.bound) {
		/*
		 * F7-d repair: a concurrent titan_gpu_get() re-activated
		 * the block (users 0 -> 1) in the window between the
		 * unlock above and this re-lock.  Its fresh queue may
		 * have been eaten by the cancel - cancel_delayed_work_sync()
		 * cancels whatever is pending at that moment, including a
		 * bind the new user just queued - which would leave the
		 * new user with no bind attempt and no way to re-trigger
		 * one (the retry chain lives inside workfn, which never
		 * runs).  Re-arm here: the cancel drained the work, so
		 * the queue is clean, and queue_delayed_work() on pending
		 * work is a no-op, so this can never double-bind.  If
		 * bound is true instead, the live binding is inherited by
		 * the new user and there is nothing to do (workfn's bound
		 * guard makes any stray re-run harmless).
		 */
		queue_delayed_work(system_unbound_wq, &titan_gpu.bind_work,
				   0);
	}
	mutex_unlock(&titan_gpu_lock);
}

/* ------------------------------------------------------------------------- */
/* Utilization sampling, IPI classification, BW saturation, damping ring      */
/* ------------------------------------------------------------------------- */

/*
 * Utilization sampling.
 *
 * cpu_util_freq() (sched.h:2244-2253) is the single entry point in this
 * tree: it dispatches to cpu_util_freq_walt() when CONFIG_SCHED_WALT is
 * set, else to the generic cpu_util().  The WALT variant also fills
 * tc->walt_load, whose rtgb_active flag is consumed at the commit point
 * (§6.2 drain_boost).  TITAN deliberately does NOT use
 * schedutil_cpu_util(): the base-demand mapping is TITAN's own (§6.4 P3).
 *
 * DEADLINE bandwidth is granted on every sample, Atlas-parity
 * (cpufreq_atlas.c:566-567): rq->dl.running_bw is unconditional in this
 * tree (sched.h:977, 741), so the conversion is inlined with the same
 * formula as the SCHEDUTIL-guarded cpu_bw_dl() helper (sched.h:2735-
 * 2738) without depending on CONFIG_CPU_FREQ_GOV_SCHEDUTIL.  The caller
 * holds rq->lock for the target CPU, which serializes this read (Atlas
 * precedent).
 */
static unsigned long titan_get_util(struct titan_cpu *tc)
{
	struct rq *rq = cpu_rq(tc->cpu);
	unsigned long util;

	tc->max = arch_scale_cpu_capacity(NULL, tc->cpu);

	util = cpu_util_freq(tc->cpu, &tc->walt_load);

	/* DEADLINE bandwidth must always be granted; clamp the sum. */
	util += (rq->dl.running_bw * SCHED_CAPACITY_SCALE) >> BW_SHIFT;

	return min(util, tc->max);
}

/*
 * Per-CPU memory-pressure hint from memlat_cpu_sample.
 *
 * The PMU reads are sequential, not an atomic group snapshot
 * (power.h:733-736; arm-memlat-mon.c:316-349), so inst/cycles can never
 * be treated as an exact measurement: this produces an advisory boolean
 * (IPC < 0.5 on a non-trivial sample) that only corroborates the
 * stall/ratio gates in titan_classify_ipi().  Low IPC alone is never
 * decisive - dependency-chain-bound or lock-heavy code also shows low
 * IPC without interconnect pressure.
 *
 * Freshness: the probe stores the payload before a release-stored
 * timestamp; the reader acquire-loads the timestamp first, so a fresh
 * timestamp guarantees a consistent (at worst momentarily mixed between
 * two valid samples) payload.  Mixing is benign for a boolean hint.
 */
static bool titan_ipc_hint(struct titan_cpu *tc, u64 now)
{
	/* Acquire pairs with the probe's release-store (see header). */
	u64 ts = smp_load_acquire(&tc->memlat_ts);

	if (!ts || now - ts > TITAN_TELEMETRY_STALE_NS)
		return false;

	if (!(tc->memlat_valid &
	      (TITAN_MEMLAT_VALID_INST | TITAN_MEMLAT_VALID_CYCLES)))
		return false;

	if (!tc->memlat_cycles ||
	    tc->memlat_inst < TITAN_IPC_HINT_MIN_INST)
		return false;

	return (tc->memlat_inst << TITAN_IPC_HINT_SHIFT) < tc->memlat_cycles;
}

/*
 * Interconnect Pressure Index (§6.2 step 2).
 *
 * Inputs: usable stall_pct/wb_pct/ratio aggregated over the policy's CPUs from
 * the cached memlat_dev_meas telemetry (max stall, max wb, min ratio),
 * plus the per-CPU IPC hint above.  Thresholds are tunables; defaults
 * fixed in Phase 4 by bounded reasoning (§13.2). Backend proxies are
 * corroborated before aggregation; none of these is DDR bus occupancy.
 *
 *   ipi_stall_med (15%): stall_pct is the fraction of cycles spent
 *     stalled (100 * stall_delta / cycles_delta): native load-cache
 *     stalls on Silver, a miss-corroborated backend proxy on Gold/Prime.
 *     Above roughly an eighth of cycles stalled, the
 *     interconnect already materially shapes performance; below that,
 *     frequency remains the dominant lever.
 *   ipi_stall_high (30%): beyond roughly a third of cycles stalled,
 *     raising CPU frequency cannot relieve the bottleneck - regime R2.
 *   ipi_wb_high (50%): writebacks above half of sampled cache accesses
 *     indicate dirty-data eviction traffic; combined with
 *     moderate stall it corroborates interconnect-bound behavior.
 *   ipi_ratio_ceil (10): mirrors governor_memlat's default ratio_ceil
 *     (governor_memlat.c:794), the platform's own memory-intensity gate
 *     (ratio = inst_count / mem_count; low = memory-intensive).
 */
static enum titan_ipi_level titan_classify_ipi(const struct titan_tunables *tun,
					       u32 stall_pct, u32 wb_pct,
					       u32 ratio, bool ipc_hint)
{
	if (stall_pct >= tun->ipi_stall_high ||
	    (wb_pct != U32_MAX && stall_pct >= tun->ipi_stall_med &&
	     wb_pct >= tun->ipi_wb_high) ||
	    (ipc_hint && stall_pct >= tun->ipi_stall_med &&
	     ratio <= tun->ipi_ratio_ceil))
		return TITAN_IPI_HIGH;

	if (stall_pct >= tun->ipi_stall_med || ratio <= tun->ipi_ratio_ceil)
		return TITAN_IPI_MED;

	return TITAN_IPI_LOW;
}

/*
 * A backend stall is a resource stall, not necessarily a memory stall.
 * The fallback needs same-core, valid cache-miss evidence at the existing
 * ratio ceiling. Low IPC alone is never evidence of interconnect pressure.
 */
static bool titan_stall_usable(const struct titan_tunables *tun,
			       u32 valid, u32 ratio)
{
	if (!(valid & MEMLAT_SAMPLE_VALID) || !(valid & MEMLAT_STALL_VALID))
		return false;
	return !(valid & MEMLAT_STALL_BACKEND) || ratio <= tun->ipi_ratio_ceil;
}

static enum titan_ipi_level
titan_classify_pressure(const struct titan_tunables *tun, u32 stall, u32 wb,
			u32 ratio, bool ipc_hint, bool have_stall)
{
	/* Even a zero user threshold cannot make an absent counter HIGH. */
	if (!have_stall)
		return ratio <= tun->ipi_ratio_ceil ?
			TITAN_IPI_MED : TITAN_IPI_LOW;
	return titan_classify_ipi(tun, stall, wb, ratio, ipc_hint);
}

static enum titan_regime titan_classify_regime(enum titan_ipi_level ipi,
					       enum titan_gpu_state gpu)
{
	if (gpu != TITAN_GPU_IDLE)
		return TITAN_REGIME_R3_GPU;
	if (ipi == TITAN_IPI_HIGH)
		return TITAN_REGIME_R2_INTERCONNECT;
	return TITAN_REGIME_R1_COMPUTE;
}

static void titan_record_r2(struct titan_policy *tp, enum titan_regime regime,
			    const char *reason)
{
	bool active = regime == TITAN_REGIME_R2_INTERCONNECT;

	if (active != tp->in_r2) {
		if (active)
			tp->r2_entries++;
		else
			tp->r2_exits++;
		tp->in_r2 = active;
	}
	tp->r2_reason = reason;
}

/*
 * BW vote-domain saturation (§6.2 IPI_HIGH branch; §1 findings).
 *
 * Capacity source: the hardware-filtered OPP ceiling of the DDR lat
 * target, resolved once per activation from the first DDR-class
 * memlat_dev_update event (titan_bw_resolve_workfn).  Read-only OPP
 * access through dev_pm_opp_find_freq_floor() replaces the removed
 * all-time vote ratchet (F1.1: it conflated "largest vote ever seen"
 * with "hardware capacity" and was path-dependent).
 *
 * Debounce: the state machine (titan_bw_sat_state_machine) runs in the
 * tracepoint probe on event cadence - the decision path polls faster
 * than the ~100 ms tracepoint cadence and must not advance detector
 * state (F1.2).  This reader only consumes the published state under
 * titan_bw_lock and re-checks slot freshness at decision time;
 * threshold logic lives in exactly one place.
 *
 * Fail-safe (§9): unresolved capacity or no fresh DDR vote reports
 * "not saturated" - TITAN never claims saturation from missing or
 * stale telemetry.  On stock configurations the memlat vote is
 * structurally capped below the OPP ceiling (findings-01 structural
 * gap note), so under-assertion is the expected steady state and the
 * util-driven R2 path remains fully functional with zero saturation
 * events. A performance-governed target emits no memlat vote events.
 */
static bool titan_bw_domain_saturated(u64 now)
{
	unsigned long flags;
	bool saturated;
	u64 vote;

	raw_spin_lock_irqsave(&titan_bw_lock, flags);
	/* A fresh low voter cannot keep another voter's stale HIGH alive. */
	saturated = titan_bw_sat.asserted && titan_bw_sat.capacity &&
		titan_bw_fresh_vote(now, &vote) && vote >= titan_bw_release_floor();
	raw_spin_unlock_irqrestore(&titan_bw_lock, flags);

	return saturated;
}

/*
 * Diminishing-returns ramp damping (§6.3) - TITAN's original mechanism.
 *
 * The ring records (frequency, stall_pct) observations taken at the
 * commit point, sourced from the cached memlat_dev_meas telemetry.  When
 * the most recent frequency raise inside the tunable window did NOT
 * reduce stall_pct, further raises are not paying off: frequency is not
 * the bottleneck.  The cap is the frequency at which the window observed
 * its lowest stall - the last point where the ramp still relieved memory
 * pressure.  The cap emerges from observed history: no multiplier, no
 * hidden constant.
 *
 * Two guards keep the mechanism from misfiring:
 *   - the window must hold at least damp_window observations (>= 2);
 *   - the window's lowest stall must be >= ipi_stall_med.  At low stall
 *     levels frequency remains the lever (regime R1) and the ramp must
 *     not be clamped - this protects sustained-compute workloads whose
 *     stall is small and flat.
 *
 * A third guard reconciles the ring with the telemetry staleness model
 * (§3 findings F3.1): every entry records the memlat_dev_meas timestamp
 * it consumed, and the cap is only consulted while ALL window entries
 * are still fresh under the same predicate the decision path applies to
 * live telemetry (ts && now - ts <= TITAN_TELEMETRY_STALE_NS).  A
 * window straddling a telemetry gap is incoherent evidence - pre-gap
 * history must never cap a decision in a new era - so any stale entry
 * disables the cap until the window refills.  Expiry is self-healing:
 * no era-boundary reset hook is needed, and the fail-safe direction is
 * "do not clamp", never "suppress on dead data".
 *
 * When the most recent raise was effective (stall decreased), or the
 * window contains no raise at all, no cap applies: TITAN keeps ramping
 * while boosts pay off.
 *
 * The ring is only ever touched from decision paths (update_util hook,
 * safety timer), serialized by the policy's update_lock; damp_lock
 * documents and enforces that invariant and keeps lockdep clean.
 */
static void titan_damp_push(struct titan_policy *tp, u32 freq, u32 stall_pct,
			    u64 ts_ns)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&tp->damp_lock, flags);

	tp->damp_ring[tp->damp_idx].freq = freq;
	tp->damp_ring[tp->damp_idx].stall_pct = stall_pct;
	tp->damp_ring[tp->damp_idx].ts_ns = ts_ns;
	tp->damp_idx = (tp->damp_idx + 1) % TITAN_DAMP_RING_SIZE;
	if (tp->damp_count < TITAN_DAMP_RING_SIZE)
		tp->damp_count++;

	raw_spin_unlock_irqrestore(&tp->damp_lock, flags);
}

/*
 * Return the target after applying the §6.3 cap (possibly unchanged).
 * The caller compares the result against its own candidate to account
 * stat_damp_caps.  @now is the decision-path clock read; window entries
 * expire with their telemetry (F3.1): any entry whose memlat timestamp
 * is no longer fresh under TITAN_TELEMETRY_STALE_NS invalidates the
 * whole window, because a cap must never rest on pre-gap history.
 */
static u32 titan_damp_cap(struct titan_policy *tp, u32 target,
			  const struct titan_tunables *tun, u64 now)
{
	unsigned int window, n, i, start;
	u32 best_freq, best_stall, prev_freq, prev_stall;
	bool have_raise, raise_effective;
	unsigned long flags;

	window = min_t(unsigned int, tun->damp_window, TITAN_DAMP_RING_SIZE);
	if (window < TITAN_DAMP_WINDOW_MIN || tp->damp_count < window)
		return target;

	raw_spin_lock_irqsave(&tp->damp_lock, flags);

	n = window;
	start = (tp->damp_idx + TITAN_DAMP_RING_SIZE - n) % TITAN_DAMP_RING_SIZE;

	/*
	 * Staleness reconciliation (§3): the identical freshness predicate
	 * the decision path applies to live dev_meas telemetry and to the
	 * BW vote slots.  The damp_count gate above guarantees the window
	 * lies inside the written region of the ring, so the only way an
	 * entry fails this check is genuine age (or ts == 0, kept total).
	 */
	for (i = 0; i < n; i++) {
		u64 ts = tp->damp_ring[(start + i) % TITAN_DAMP_RING_SIZE].ts_ns;

		if (!ts || now - ts > TITAN_TELEMETRY_STALE_NS) {
			raw_spin_unlock_irqrestore(&tp->damp_lock, flags);
			return target;
		}
	}

	/* Lowest-stall observation in the window (ties: most recent). */
	best_stall = tp->damp_ring[start].stall_pct;
	best_freq = tp->damp_ring[start].freq;
	for (i = 1; i < n; i++) {
		unsigned int idx = (start + i) % TITAN_DAMP_RING_SIZE;

		if (tp->damp_ring[idx].stall_pct <= best_stall) {
			best_stall = tp->damp_ring[idx].stall_pct;
			best_freq = tp->damp_ring[idx].freq;
		}
	}

	/* Most recent raise in the window: did it reduce stall? */
	have_raise = false;
	raise_effective = false;
	for (i = n - 1; i >= 1; i--) {
		unsigned int idx1 = (start + i) % TITAN_DAMP_RING_SIZE;
		unsigned int idx0 = (start + i - 1) % TITAN_DAMP_RING_SIZE;

		prev_freq = tp->damp_ring[idx0].freq;
		prev_stall = tp->damp_ring[idx0].stall_pct;

		if (tp->damp_ring[idx1].freq > prev_freq) {
			have_raise = true;
			raise_effective =
				tp->damp_ring[idx1].stall_pct < prev_stall;
			break;
		}
	}

	if (have_raise && !raise_effective &&
	    best_stall >= tun->ipi_stall_med && target > best_freq)
		target = best_freq;

	raw_spin_unlock_irqrestore(&tp->damp_lock, flags);

	return target;
}

/* ------------------------------------------------------------------------- */
/* OPP-table arithmetic and the decision pipeline (§6.2)                      */
/* ------------------------------------------------------------------------- */

/*
 * All frequency modifiers TITAN applies pass through two bounded helpers:
 *
 *   titan_step_up()   - advance N *valid* OPP-table entries above a
 *                       frequency (index-domain boosts: bounded_headroom,
 *                       drain_boost).
 *   titan_level_pct() - the frequency at the PTH valid table entry
 *                       (percent-of-table levels: feed_level,
 *                       not_a_bottleneck_level).
 *
 * Both walk policy->freq_table directly (no driver callbacks, no sleeping,
 * atomic-safe), skip CPUFREQ_ENTRY_INVALID holes and clamp at the table
 * ends - a boost beyond the top simply yields the top OPP.  Memory
 * #557/#560 (runtime_verified): Adreno-style multi-level OPP tables and
 * clamped ceilings must never produce off-by-one or out-of-table requests,
 * so every walk terminates on the CPUFREQ_TABLE_END sentinel and every
 * result is a real table frequency.  Tables that are not sorted ascending
 * (CPUFREQ_TABLE_UNSORTED or CPUFREQ_TABLE_SORTED_DESCENDING) disable the
 * arithmetic (input frequency / 0 returned): a descending table would
 * otherwise invert both helpers - step_up() would walk toward lower OPPs
 * and level_pct() would count percentiles from the top.  Boosts are
 * best-effort modifiers, never a correctness requirement.
 *
 * The final target is ALWAYS passed through cpufreq_driver_resolve_freq()
 * by the push path, which honours ->limits (userspace min/max, thermal
 * clamps) and the driver's own table clamping (§6.4 P7).
 */
static unsigned int titan_step_up(struct cpufreq_policy *policy,
				  unsigned int base, unsigned int steps)
{
	struct cpufreq_frequency_table *pos;
	unsigned int remaining = steps;

	if (!policy->freq_table || !steps || !base ||
	    policy->freq_table_sorted != CPUFREQ_TABLE_SORTED_ASCENDING)
		return base;

	/* First valid entry at or above base (ascending tables). */
	cpufreq_for_each_valid_entry(pos, policy->freq_table) {
		if (pos->frequency >= base)
			break;
	}
	if (pos->frequency == CPUFREQ_TABLE_END)
		return base;		/* base above table: leave to resolve */

	while (remaining) {
		struct cpufreq_frequency_table *next = pos + 1;

		/* Skip invalid holes; the END sentinel stops the walk. */
		while (next->frequency == CPUFREQ_ENTRY_INVALID)
			next++;

		if (next->frequency == CPUFREQ_TABLE_END)
			break;

		pos = next;
		remaining--;
	}

	return pos->frequency;
}

static unsigned int titan_level_pct(struct cpufreq_policy *policy,
				    unsigned int pct)
{
	struct cpufreq_frequency_table *pos;
	unsigned int count, target, seen = 0;

	if (!policy->freq_table || pct > TITAN_PCT_MAX ||
	    policy->freq_table_sorted != CPUFREQ_TABLE_SORTED_ASCENDING)
		return 0;

	count = cpufreq_table_count_valid_entries(policy);
	if (!count)
		return 0;

	/* 0-based index of the PTH valid entry, clamped into the table. */
	target = (count * pct) / 100;
	if (target >= count)
		target = count - 1;

	cpufreq_for_each_valid_entry(pos, policy->freq_table) {
		if (seen == target)
			return pos->frequency;
		seen++;
	}

	return 0;
}

/*
 * R1 baseline (§6.1/§6.2): frequency tracks CPU utilization demand
 * linearly across the policy's frequency range - the schedutil-parity
 * mapping (mult_frac(max_freq, util, max), get_next_freq precedent).
 * cpufreq_driver_resolve_freq() clamps into [policy->min, policy->max]
 * and onto a valid OPP, so no floor/ceiling constants are needed: the
 * dense SM8250 tables provide the low end (Atlas comment :1613-1619 -
 * skipping middle OPPs wastes the table).  TITAN's originality lives in
 * the bounded modifiers applied on top (§6.2), which stay interpretable
 * because the baseline carries no hidden constants.
 */
static unsigned int titan_base_demand(struct cpufreq_policy *policy,
				      unsigned long util, unsigned long max)
{
	if (!max)
		return 0;

	return mult_frac(policy->cpuinfo.max_freq, util, max);
}

/*
 * The §6.2 decision pipeline.  Called from the update_util hook under
 * tp->update_lock (atomic context: no sleeping anywhere below) and from
 * the safety timer (also atomic: hrtimer callback context).
 *
 * Stages:
 *   1. Aggregate scheduler samples across the policy (age-filtered,
 *      normalized per CPU before comparison - Atlas :929-936 lesson:
 *      mixing one CPU's numerator with another's denominator makes the
 *      result cpumask-order dependent).
 *   2. Aggregate fresh memlat telemetry (max stall, max wb, min ratio,
 *      any IPC hint) over the same CPUs.  No fresh telemetry -> §9
 *      fail-safe: util-driven baseline (IPI_LOW), never "idle".
 *   3. IPI classify -> bounded modifiers (headroom / saturation cap /
 *      drain boost / damping cap).
 *   4. Derive GPU state from event history -> feed cap / feed boost.
 *   5. Record the damping observation and the §11.2 counters.
 */
static unsigned int titan_next_freq(struct titan_policy *tp, u64 time,
				    unsigned int flags)
{
	struct cpufreq_policy *policy = tp->policy;
	const struct titan_tunables *tun = tp->tunables;
	u64 now = ktime_get_ns();
	unsigned long util = 0, max = 1;
	u32 stall = 0, wb = U32_MAX, ratio = U32_MAX;
	bool latency_sensitive = false;
	bool ipc_hint = false;
	bool have_telemetry = false;
	bool have_stall = false;
	bool unqualified = false;
	u64 stall_ts = 0;
	u64 latest_dev_ts = 0;
	enum titan_ipi_level ipi;
	enum titan_gpu_state gpu;
	enum titan_regime regime;
	unsigned int freq, level;
	unsigned int cpu;

	for_each_cpu(cpu, policy->cpus) {
		struct titan_cpu *tc = &per_cpu(titan_cpu, cpu);
		unsigned int seq;
		u64 dev_ts;
		s64 delta_ns;

		if (tc->titan_policy != tp)
			continue;

		/* Age stale scheduler samples (Atlas precedent :905-913). */
		delta_ns = time - tc->last_update;
		if (delta_ns > (s64)titan_stale_ns) {
			tp->stat_stale_events++;
			continue;
		}

		if (!tc->max)
			continue;

		/* Normalize per CPU before comparing (Atlas :929-936). */
		if (tc->util * max >= tc->max * util) {
			util = tc->util;
			max = tc->max;
		}

		if (tc->walt_load.rtgb_active)
			latency_sensitive = true;

		/* Fresh interconnect telemetry for this policy's CPUs. */
		if (!tp->telemetry_registered)
			continue;
		seq = read_seqbegin(&titan_sample_lock);
		dev_ts = smp_load_acquire(&tc->dev_meas_ts);
		if (dev_ts && now - dev_ts <= TITAN_TELEMETRY_STALE_NS) {
			u32 valid = READ_ONCE(tc->dev_valid);
			u32 dev_ratio = READ_ONCE(tc->dev_ratio);
			u32 dev_stall = READ_ONCE(tc->dev_stall_pct);
			u32 dev_wb = READ_ONCE(tc->dev_wb_pct);
			bool hint = titan_ipc_hint(tc, now);

			/* Skip a racing sample; never spin retrying in update_util. */
			if (read_seqretry(&titan_sample_lock, seq) ||
			    !(valid & MEMLAT_SAMPLE_VALID))
				continue;
			have_telemetry = true;
			latest_dev_ts = max(latest_dev_ts, dev_ts);
			if (titan_stall_usable(tun, valid, dev_ratio)) {
				have_stall = true;
				if (dev_stall > stall ||
				    (dev_stall == stall && dev_ts > stall_ts)) {
					stall = dev_stall;
					stall_ts = dev_ts;
				}
			} else if (valid & MEMLAT_STALL_VALID) {
				unqualified = true;
			}
			if (valid & MEMLAT_WB_VALID)
				wb = wb == U32_MAX ? dev_wb : max(wb, dev_wb);
			ratio = min(ratio, dev_ratio);
			if (hint)
				ipc_hint = true;
		}
	}

	if (!have_telemetry) {
		/* §9: missing telemetry means util-driven, never "idle". */
		stall = 0;
		wb = 0;
		ratio = U32_MAX;
		ipc_hint = false;
	}

	ipi = titan_classify_pressure(tun, stall, wb, ratio, ipc_hint, have_stall);

	freq = titan_base_demand(policy, util, max);

	gpu = titan_gpu_derive_state(now, tun->gpu_active_window_ns);
	if (gpu != TITAN_GPU_IDLE)
		tp->gpu_last_ts = max(titan_gpu.last_submit_ts,
				      titan_gpu.last_retire_ts);

	/* Dominant regime for observability (§11.2), independent of DDR dwell. */
	regime = titan_classify_regime(ipi, gpu);
	if (gpu != TITAN_GPU_IDLE)
		titan_record_r2(tp, regime, "gpu_active");
	else if (!have_telemetry)
		titan_record_r2(tp, regime, "no_fresh_sample");
	else if (!have_stall)
		titan_record_r2(tp, regime, unqualified ?
				"backend_uncorroborated" : "stall_unavailable");
	else if (ipi != TITAN_IPI_HIGH)
		titan_record_r2(tp, regime, "below_high");
	else if (stall >= tun->ipi_stall_high)
		titan_record_r2(tp, regime, "high_stall");
	else if (wb != U32_MAX && wb >= tun->ipi_wb_high)
		titan_record_r2(tp, regime, "stall_writeback");
	else
		titan_record_r2(tp, regime, "stall_ipc_ratio");

	switch (ipi) {
	case TITAN_IPI_LOW:
		break;
	case TITAN_IPI_MED:
		/* Bounded headroom while the pressure signal converges. */
		freq = titan_step_up(policy, freq, tun->bounded_headroom);
		break;
	case TITAN_IPI_HIGH:
		if (titan_bw_domain_saturated(now)) {
			/*
			 * DDR domain saturated (§6.2): CPU frequency above
			 * the mid-table level cannot relieve the bottleneck
			 * and only feeds more interconnect traffic.  Clamp
			 * to the tunable percent-of-table level.
			 */
			level = titan_level_pct(policy,
						tun->not_a_bottleneck_level);
			if (level && freq > level)
				freq = level;
		}
		if (latency_sensitive || (flags & SCHED_CPUFREQ_QOS_HINT))
			freq = titan_step_up(policy, freq, tun->drain_boost);
		{
			u32 capped = titan_damp_cap(tp, freq, tun, now);

			if (capped < freq)
				tp->stat_damp_caps++;
			freq = capped;
		}
		break;
	}

	switch (gpu) {
	case TITAN_GPU_ACTIVE:
		/* CPU is feeding an active GPU: cap at the feed level. */
		level = titan_level_pct(policy, tun->feed_level);
		if (level && freq > level) {
			freq = level;
			tp->stat_gpu_modifier++;
		}
		break;
	case TITAN_GPU_IDLE:
		break;
	}

	/*
	 * Damping observation at the commit point (§6.3).  Only pushed with
	 * fresh, usable stall telemetry: missing counters must not record 0 and
	 * evict real history.  The entry is stamped with the telemetry age
	 * it consumed (stall_ts) so titan_damp_cap() can expire it on
	 * the same 300 ms boundary as live telemetry (§3 F3.1).  The cap
	 * itself is only ever consulted in the IPI_HIGH branch, which
	 * requires fresh stall data to reach - so a cap application always
	 * coincides with current pressure.
	 */
	if (have_stall)
		titan_damp_push(tp, freq, stall, stall_ts);

	tp->stat_decisions++;
	switch (regime) {
	case TITAN_REGIME_R1_COMPUTE:
		tp->stat_regime_r1++;
		break;
	case TITAN_REGIME_R2_INTERCONNECT:
		tp->stat_regime_r2++;
		break;
	case TITAN_REGIME_R3_GPU:
		tp->stat_regime_r3++;
		break;
	}
	switch (ipi) {
	case TITAN_IPI_LOW:
		tp->stat_ipi_low++;
		break;
	case TITAN_IPI_MED:
		tp->stat_ipi_med++;
		break;
	case TITAN_IPI_HIGH:
		tp->stat_ipi_high++;
		break;
	}
	if (have_telemetry)
		tp->memlat_last_ts = latest_dev_ts;

	/*
	 * Record the safety timer's watch points (§5): the freshest telemetry
	 * sample this decision consumed (0 = none) and the GPU-derived state
	 * it saw.  The timer re-evaluates only when either has moved since,
	 * which catches input expiry (stale telemetry, GPU window lapse) and
	 * input changes no scheduler event will deliver (GPU state shifts
	 * driven purely by event-history age).
	 */
	tp->timer_tel_ts = have_telemetry ? latest_dev_ts : 0;
	tp->timer_gpu_state = gpu;

	return freq;
}

/************************ Frequency push path ***********************/
/*
 * Mirrors Atlas' push path (cpufreq_atlas.c:104-320, :1016-1063)
 * field-for-field: rate limiting, generation-stamped requests, raw-freq
 * caching with resolve-on-change, fast-switch reject rollback and the
 * deferred irq_work -> kthread_work slow path.  TITAN's additions are the
 * §11.2 observability counters only; no behavioral divergence.
 *
 * Locking: every function here runs under tp->update_lock.  The hook takes
 * it with a plain raw_spin_lock() because cpufreq_update_util() runs with
 * rq->lock held and interrupts off (Atlas precedent :838); titan_work(),
 * titan_limits() and the safety timer take the irqsave variant.  Ordering:
 * update_lock is the outermost lock of the decision path; titan_bw_lock and
 * damp_lock nest inside it; the tracepoint probes never take update_lock
 * (chunk-2 comment above), so no cycle exists.
 */

static bool titan_should_update_freq(struct titan_policy *tp, u64 time)
{
	s64 delta_ns;

	/*
	 * Since cpufreq_update_util() is called with rq->lock held for
	 * the @target_cpu, our per-CPU data is fully serialized.
	 *
	 * However, drivers cannot in general deal with cross-CPU
	 * requests, so while the decision below will work, our push may
	 * not on fast-switching platforms.  Hence stop here for remote
	 * requests if they aren't supported by the hardware, as
	 * calculating the frequency is pointless if we cannot in fact
	 * act on it.
	 *
	 * This is needed on the slow switching platforms too to prevent
	 * CPUs going offline from leaving stale IRQ work items behind.
	 */
	if (!cpufreq_this_cpu_can_update(tp->policy))
		return false;

	if (unlikely(READ_ONCE(tp->limits_changed))) {
		WRITE_ONCE(tp->limits_changed, false);
		tp->need_freq_update = true;

		/*
		 * The above limits_changed update must occur before the
		 * reads of policy limits in cpufreq_driver_resolve_freq()
		 * or a policy limits update might be missed, so use a
		 * memory barrier to ensure it.
		 *
		 * This pairs with the write memory barrier in titan_limits().
		 */
		smp_mb();

		return true;
	}

	/*
	 * No need to recalculate next_freq for min_rate_limit_ns at
	 * least.  However we might still decide to further rate limit
	 * once the frequency change direction is decided, according to
	 * the separate up/down rate limits.
	 */
	delta_ns = time - tp->last_freq_update_time;
	return delta_ns >= tp->min_rate_limit_ns;
}

static bool titan_up_down_rate_limit(struct titan_policy *tp, u64 time,
				     unsigned int next_freq)
{
	s64 delta_ns;

	delta_ns = time - tp->last_freq_update_time;

	if (next_freq > tp->next_freq &&
	    delta_ns < tp->up_rate_delay_ns)
		return true;

	if (next_freq < tp->next_freq &&
	    delta_ns < tp->down_rate_delay_ns)
		return true;

	return false;
}

static bool titan_update_next_freq(struct titan_policy *tp, u64 time,
				   unsigned int next_freq, bool force)
{
	if (!force && tp->next_freq == next_freq)
		return false;

	if (!force && titan_up_down_rate_limit(tp, time, next_freq)) {
		/* Restore cached freq as next_freq is not changed */
		tp->cached_raw_freq = tp->prev_cached_raw_freq;
		return false;
	}

	tp->next_freq = next_freq;
	tp->request_generation++;
	tp->last_freq_update_time = time;

	return true;
}

/*
 * Raw-frequency caching + resolution (Atlas get_next_freq tail,
 * cpufreq_atlas.c:344-368).  titan_next_freq() produces the raw demand
 * frequency in the kHz domain; this helper suppresses re-resolution when
 * the raw demand is unchanged (returning the previously resolved
 * request, which titan_update_next_freq() then no-ops) and otherwise maps
 * through cpufreq_driver_resolve_freq(), where policy min/max, ->limits
 * and thermal clamps are applied (drivers/cpufreq/cpufreq.c; §6.5).
 * need_freq_update forces re-resolution after a limits change or a
 * rejected request, so rejects stay retry-eligible without a sticky cache.
 */
static unsigned int titan_resolve_next_freq(struct titan_policy *tp,
					    unsigned int raw_freq)
{
	struct cpufreq_policy *policy = tp->policy;

	if (unlikely(!policy->cpuinfo.max_freq)) {
		tp->need_freq_update = true;
		return READ_ONCE(policy->cur);
	}

	if (raw_freq == tp->cached_raw_freq && !tp->need_freq_update)
		return tp->next_freq;

	tp->need_freq_update = false;
	tp->prev_cached_raw_freq = tp->cached_raw_freq;
	tp->cached_raw_freq = raw_freq;
	return cpufreq_driver_resolve_freq(policy, raw_freq);
}

static void titan_fast_switch(struct titan_policy *tp, u64 time,
			      unsigned int next_freq, bool force)
{
	struct cpufreq_policy *policy = tp->policy;
	unsigned int cpu;
	unsigned int prev_freq = tp->next_freq;
	u64 prev_update_time = tp->last_freq_update_time;

	if (!titan_update_next_freq(tp, time, next_freq, force))
		return;

	next_freq = cpufreq_driver_fast_switch(policy, next_freq);
	if (!next_freq) {
		/* A rejected request must remain eligible for a later retry. */
		tp->next_freq = prev_freq;
		tp->cached_raw_freq = tp->prev_cached_raw_freq;
		tp->last_freq_update_time = prev_update_time;
		tp->need_freq_update = true;
		tp->stat_fast_rejects++;
		return;
	}

	policy->cur = next_freq;
	tp->stat_pushes_fast++;

	if (trace_cpu_frequency_enabled()) {
		for_each_cpu(cpu, policy->cpus)
			trace_cpu_frequency(next_freq, cpu);
	}
}

static void titan_deferred_update(struct titan_policy *tp, u64 time,
				  unsigned int next_freq)
{
	if (!titan_update_next_freq(tp, time, next_freq, false))
		return;

	irq_work_queue(&tp->irq_work);
}

/*
 * Slow-path frequency application (Atlas sugov_work,
 * cpufreq_atlas.c:1016-1063).  Runs in kthread context: it may sleep, so
 * __cpufreq_driver_target() is called under work_lock there, never under
 * update_lock.  On driver rejection the request is rolled back only if no
 * newer one was stamped in the meantime (generation check).
 */
static void titan_work(struct kthread_work *work)
{
	struct titan_policy *tp = container_of(work, struct titan_policy, work);
	unsigned int freq;
	unsigned long flags;
	u64 generation;
	int ret;

	/*
	 * Hold tp->update_lock shortly to handle the case where freq is
	 * read here, and then updated by titan_deferred_update() just
	 * before this function releases the lock: we may otherwise miss
	 * queueing the new update.  Note: if a work was queued after the
	 * update_lock is released, titan_work() will just be called again
	 * by the kthread_work code; and the request will be proceeded
	 * before the titan thread sleeps.
	 */
	raw_spin_lock_irqsave(&tp->update_lock, flags);
	freq = tp->next_freq;
	generation = tp->request_generation;
	raw_spin_unlock_irqrestore(&tp->update_lock, flags);

	mutex_lock(&tp->work_lock);
	ret = __cpufreq_driver_target(tp->policy, freq, CPUFREQ_RELATION_L);
	if (ret) {
		raw_spin_lock_irqsave(&tp->update_lock, flags);
		if (tp->request_generation == generation) {
			tp->next_freq = READ_ONCE(tp->policy->cur);
			tp->need_freq_update = true;
		}
		raw_spin_unlock_irqrestore(&tp->update_lock, flags);
	} else {
		tp->stat_pushes_target++;
	}
	mutex_unlock(&tp->work_lock);
}

static void titan_irq_work(struct irq_work *irq_work)
{
	struct titan_policy *tp;

	tp = container_of(irq_work, struct titan_policy, irq_work);

	kthread_queue_work(&tp->worker, &tp->work);
}

/************************ Scheduler update_util hook ***********************/
/*
 * TITAN's single trigger (Atlas shared-path structure,
 * cpufreq_atlas.c:963-1014).  Runs from cpufreq_update_util() with
 * rq->lock held for the target CPU (sched.h:2583-2600): preemption
 * disabled, interrupts off.  update_lock is therefore taken with a plain
 * raw_spin_lock(), exactly as Atlas does (:838, :979); every nested lock
 * uses its irqsave variant consistently.
 *
 * SCHED_CPUFREQ_PL handling - deliberate divergence from Atlas/schedutil:
 * TITAN processes PL-flagged events as ordinary updates instead of
 * skipping them.  Rationale:
 *
 *  1. The Atlas/schedutil skip gates (cpufreq_atlas.c:836, :971) exist
 *     because their PL handling folds walt_load.pl into util behind
 *     tunables->pl (plus conservative_pl()); without that tunable the
 *     event carries no extra signal for them.  TITAN never folds
 *     walt_load.pl (§4.3, no pl tunable) - the hook has no PL-specific
 *     work to skip.
 *
 *  2. The PL event itself (core.c:2884-2893, gated by do_pl_notif()) is
 *     a fresh wake-time utilization signal raised immediately after task
 *     placement - precisely the app-launch response path (§12 scenario
 *     2).  Skipping it would leave tc->last_update stale on the just-
 *     woken CPU, and titan_next_freq()'s staleness filter could then
 *     discard the very sample the wakeup produced.
 *
 *  3. No double-counting risk: titan_get_util() re-reads live rq state on
 *     every call, so each event overwrites the per-CPU snapshot.  Event
 *     storms are bounded by the min_rate_limit and the up/down rate-limit
 *     gates in titan_should_update_freq()/titan_update_next_freq(),
 *     regardless of flags.
 *
 * SCHED_CPUFREQ_CONTINUE: the WALT cluster loop (walt.c:3505-3508) fires
 * once per policy CPU and marks all but the last with CONTINUE.  The
 * snapshot refresh happens unconditionally (cheap, and keeps every CPU's
 * last_update fresh for shared-policy staleness aging), while
 * recomputation and push happen only on the non-CONTINUE event - Atlas
 * parity (:1005-1010).  Single-CPU policies never see CONTINUE, so one
 * hook covers both topologies.
 *
 * Remaining flag matrix (exhaustive for this tree: the wrapper at
 * sched.h:2588-2591 drops every cpufreq_update_util() call lacking
 * SCHED_CPUFREQ_WALT, so only WALT producers can reach the hook):
 *
 *  - SCHED_CPUFREQ_IOWAIT: unreachable.  The only setter (fair.c:5589)
 *    passes IOWAIT without WALT and is dropped by the wrapper - the
 *    iowait boosts in Atlas (:641) and schedutil (:526) are dead code
 *    on this kernel.  TITAN has no IOWAIT handling to lose.
 *  - SCHED_CPUFREQ_INTERCLUSTER_MIG (walt.c:3491, :3498): deliberately
 *    ignored.  Atlas consumes it only to suppress its hispeed floor
 *    during inter-cluster migration (cpufreq_atlas.c:746, :769-770);
 *    TITAN has no hispeed/rtg util shaping (§4.3), so the flag carries
 *    no TITAN signal.
 *  - SCHED_CPUFREQ_QOS_HINT (walt.c:3500-3502): consumed in
 *    titan_next_freq() as a drain_boost trigger next to the cached
 *    rtgb_active state (:1585).
 *  - SCHED_CPUFREQ_EARLY_DET (core.c:3933-3935): processed as an
 *    ordinary update - a fresh tick-driven utilization signal.
 *  - SCHED_CPUFREQ_MIGRATION: load-tracking only (fair.c:3195, :3712),
 *    never passed to cpufreq_update_util() in this tree.
 */
static void titan_update_util(struct update_util_data *hook, u64 time,
			      unsigned int flags)
{
	struct titan_cpu *tc = container_of(hook, struct titan_cpu,
					    update_util);
	struct titan_policy *tp = tc->titan_policy;
	unsigned int next_f;

	raw_spin_lock(&tp->update_lock);

	/*
	 * Refresh this CPU's snapshot unconditionally: shared-policy
	 * aggregation (titan_next_freq) reads every policy CPU's cache,
	 * and last_update must reflect the newest event even when this
	 * event is only a CONTINUE continuation.
	 */
	tc->util = titan_get_util(tc);
	tc->last_update = time;

	if (titan_should_update_freq(tp, time) &&
	    !(flags & SCHED_CPUFREQ_CONTINUE)) {
		unsigned int raw_f = titan_next_freq(tp, time, flags);

		next_f = titan_resolve_next_freq(tp, raw_f);

		if (tp->policy->fast_switch_enabled)
			titan_fast_switch(tp, time, next_f, false);
		else
			titan_deferred_update(tp, time, next_f);
	}

	raw_spin_unlock(&tp->update_lock);
}

/************************ Policy limits and safety timer ****************/
/*
 * Policy limits change handling (Atlas sugov_limits,
 * cpufreq_atlas.c:1766-1806).  Called by the cpufreq core
 * (CPUFREQ_GOV_LIMITS) from process context after policy->min/max were
 * updated.  Two paths, mirroring Atlas:
 *
 *  - Slow switch: reapply the limits directly via
 *    cpufreq_policy_apply_limits().  That path may sleep (it reaches
 *    __cpufreq_driver_target() -> cpufreq_freq_transition_*, which takes
 *    the CPU hotplug lock), so it runs under work_lock only.  Atlas
 *    likewise does not hold update_lock across apply_limits() - their
 *    update_lock section exists solely for sugov_track_cycles(), which
 *    TITAN does not have.
 *
 *  - Fast switch: re-resolve the current frequency and re-push it with
 *    force=true, so the new limits take effect even when the target
 *    frequency is unchanged (Atlas precedent).
 *
 * Both paths end with the smp_wmb() + limits_changed handshake, pairing
 * with the barrier in titan_should_update_freq() exactly as in Atlas.
 */
static void titan_limits(struct cpufreq_policy *policy)
{
	struct titan_policy *tp = policy->governor_data;
	unsigned long flags;
	unsigned int freq;

	if (!policy->fast_switch_enabled) {
		mutex_lock(&tp->work_lock);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&tp->work_lock);
	} else {
		raw_spin_lock_irqsave(&tp->update_lock, flags);
		freq = policy->cur;

		/*
		 * cpufreq_driver_resolve_freq() has a clamp, so we do not need
		 * to do any sort of additional validation here.
		 */
		freq = cpufreq_driver_resolve_freq(policy, freq);
		tp->cached_raw_freq = freq;
		/* Reapply explicit limits even when the target is unchanged. */
		titan_fast_switch(tp, ktime_get_ns(), freq, true);
		raw_spin_unlock_irqrestore(&tp->update_lock, flags);
	}

	/*
	 * The limits_changed update below must take place before the updates
	 * of policy limits in cpufreq_set_policy() or a policy limits update
	 * might be missed, so use a memory barrier to ensure it.
	 *
	 * This pairs with the memory barrier in titan_should_update_freq().
	 */
	smp_wmb();

	WRITE_ONCE(tp->limits_changed, true);
}

/*
 * Safety-net re-evaluation timer (§5).
 *
 * TITAN has no TITAN-owned polling trigger: scheduler events drive all
 * normal decisions.  This bounded hrtimer exists only for the two input
 * transitions no scheduler event will ever deliver:
 *
 *  1. memlat telemetry going stale (or fresh telemetry arriving while no
 *     scheduler event has fired since the last decision).  On staleness
 *     the governor falls back to util-driven mode (§9) instead of acting
 *     on a pressure interpretation that is no longer measured.
 *
 *  2. the GPU-derived state shifting under pure event-history ageing
 *     (ACTIVE -> IDLE) when kgsl emits no further events - the RETIRE
 *     liveness tick is the only ageing signal and its expiry is
 *     invisible to the scheduler hook.
 *
 * The callback runs in hard IRQ context, so it touches only what is
 * hard IRQ-safe here: ktime_get_ns(), the pure GPU state derivation,
 * the per-CPU caches (written only under update_lock, which it takes),
 * titan_next_freq() - which reads caches and the vote block, never the
 * live rq - and the same rate-limited push path the hook uses.  It never
 * calls stune_util()/titan_get_util() (those need rq->lock, held by the
 * hook); it re-decides from the last cached snapshots instead.
 *
 * Boundedness: the callback re-evaluates only when one of the two watch
 * points recorded by the previous decision (timer_tel_ts,
 * timer_gpu_state) has moved, and otherwise just re-arms.  With a quiet
 * system the timer therefore costs one cache scan per 100 ms and nothing
 * else - it is a safety net, never a sampling loop.
 */
static enum hrtimer_restart titan_safety_timer_fn(struct hrtimer *timer)
{
	struct titan_policy *tp = container_of(timer, struct titan_policy,
					       safety_timer);
	struct cpufreq_policy *policy = tp->policy;
	const struct titan_tunables *tun = tp->tunables;
	enum titan_gpu_state gpu_now;
	unsigned int next_f, raw_f;
	unsigned long flags;
	u64 now;
	bool tel_changed, gpu_changed;
	bool has_fresh_cpu = false, has_fresh_tel = false;
	unsigned int cpu;

	now = ktime_get_ns();

	/* Pure function of the kgsl event timestamps - no locking needed. */
	gpu_now = titan_gpu_derive_state(now, tun->gpu_active_window_ns);

	raw_spin_lock_irqsave(&tp->update_lock, flags);

	for_each_cpu(cpu, policy->cpus) {
		struct titan_cpu *tc = &per_cpu(titan_cpu, cpu);
		u64 dev_ts;
		s64 delta_ns;

		if (tc->titan_policy != tp)
			continue;

		/* Same freshness comparison as titan_next_freq()'s filter. */
		delta_ns = now - tc->last_update;
		if (delta_ns <= (s64)titan_stale_ns)
			has_fresh_cpu = true;

		/* Acquire pairs with the dev_meas probe's release-store. */
		dev_ts = smp_load_acquire(&tc->dev_meas_ts);
		if (tp->telemetry_registered && dev_ts &&
		    now - dev_ts <= TITAN_TELEMETRY_STALE_NS)
			has_fresh_tel = true;
	}

	tel_changed = (tp->timer_tel_ts != 0) != has_fresh_tel;
	gpu_changed = (gpu_now != tp->timer_gpu_state);

	if (!tel_changed && !gpu_changed)
		goto out;

	/*
	 * No fresh scheduler sample anywhere in the policy: there is no
	 * demand information to re-decide from.  Hold the last decision
	 * (§9 fail-safe) rather than let the staleness filter collapse the
	 * aggregate utilisation to zero and drive the policy to its minimum.
	 */
	if (!has_fresh_cpu)
		goto out;

	/*
	 * Re-decide from the cached snapshots.  flags = 0: QOS_HINT is a
	 * transient event hint the hook applies when the next scheduler
	 * event arrives; the timer must not invent one.  The push goes
	 * through the same rate limiting and rollback machinery as
	 * hook-driven pushes, so a timer-driven raise can never bypass the
	 * up/down rate limits.
	 */
	raw_f = titan_next_freq(tp, now, 0);
	next_f = titan_resolve_next_freq(tp, raw_f);

	if (policy->fast_switch_enabled)
		titan_fast_switch(tp, now, next_f, false);
	else
		titan_deferred_update(tp, now, next_f);

out:
	raw_spin_unlock_irqrestore(&tp->update_lock, flags);

	hrtimer_forward_now(timer, ns_to_ktime(TITAN_SAFETY_PERIOD_NS));
	return HRTIMER_RESTART;
}

/* ------------------------------------------------------------------------- */
/* Tunables (gov_attr_set sysfs, Atlas pattern cpufreq_atlas.c:1071-1414)     */
/* ------------------------------------------------------------------------- */

static inline struct titan_tunables *to_titan_tunables(struct gov_attr_set *attr_set)
{
	return container_of(attr_set, struct titan_tunables, attr_set);
}

static void update_min_rate_limit_ns(struct titan_policy *tp)
{
	tp->min_rate_limit_ns = min(tp->up_rate_delay_ns,
				    tp->down_rate_delay_ns);
}

/*
 * Every tunable is bounded at the store: a misconfigured value can never
 * produce an unbounded frequency decision.  The "no arbitrary multipliers"
 * rule (§6.4) applies to misconfiguration as much as to the algorithm.
 */
#define TITAN_RATE_LIMIT_MAX_US		10000000U	/* 10 s */

static ssize_t up_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 to_titan_tunables(attr_set)->up_rate_limit_us);
}

static ssize_t down_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 to_titan_tunables(attr_set)->down_rate_limit_us);
}

static ssize_t up_rate_limit_us_store(struct gov_attr_set *attr_set,
				      const char *buf, size_t count)
{
	struct titan_tunables *tunables = to_titan_tunables(attr_set);
	struct titan_policy *tp;
	unsigned int value;

	if (kstrtouint(buf, 10, &value) || value > TITAN_RATE_LIMIT_MAX_US)
		return -EINVAL;

	tunables->up_rate_limit_us = value;

	list_for_each_entry(tp, &attr_set->policy_list, tunables_hook) {
		unsigned long flags;

		raw_spin_lock_irqsave(&tp->update_lock, flags);
		tp->up_rate_delay_ns = (u64)value * NSEC_PER_USEC;
		update_min_rate_limit_ns(tp);
		raw_spin_unlock_irqrestore(&tp->update_lock, flags);
	}

	return count;
}

static ssize_t down_rate_limit_us_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	struct titan_tunables *tunables = to_titan_tunables(attr_set);
	struct titan_policy *tp;
	unsigned int value;

	if (kstrtouint(buf, 10, &value) || value > TITAN_RATE_LIMIT_MAX_US)
		return -EINVAL;

	tunables->down_rate_limit_us = value;

	list_for_each_entry(tp, &attr_set->policy_list, tunables_hook) {
		unsigned long flags;

		raw_spin_lock_irqsave(&tp->update_lock, flags);
		tp->down_rate_delay_ns = (u64)value * NSEC_PER_USEC;
		update_min_rate_limit_ns(tp);
		raw_spin_unlock_irqrestore(&tp->update_lock, flags);
	}

	return count;
}

/*
 * Plain unsigned tunables: store parses, bounds-checks, caches.  No
 * per-policy side state is derived from them - every consumer reads
 * tp->tunables fresh at each decision - so no update_lock is needed here
 * (a torn read of an unsigned int is impossible on arm64, and any
 * interleaving of old/new values is a legitimate transient state).
 */
#define TITAN_TUNABLE(name, lo, hi)						\
static ssize_t name##_show(struct gov_attr_set *attr_set, char *buf)		\
{									\
	return scnprintf(buf, PAGE_SIZE, "%u\n",			\
			 to_titan_tunables(attr_set)->name);		\
}									\
static ssize_t name##_store(struct gov_attr_set *attr_set,			\
			    const char *buf, size_t count)			\
{									\
	struct titan_tunables *tunables = to_titan_tunables(attr_set);		\
	unsigned int value;							\
										\
	if (kstrtouint(buf, 10, &value) || value < (lo) || value > (hi))	\
		return -EINVAL;							\
										\
	tunables->name = value;							\
	return count;								\
}

TITAN_TUNABLE(ipi_stall_med, 0, 100)
TITAN_TUNABLE(ipi_stall_high, 0, 100)
TITAN_TUNABLE(ipi_wb_high, 0, 100)
TITAN_TUNABLE(ipi_ratio_ceil, 1, 20000)
TITAN_TUNABLE(not_a_bottleneck_level, 0, 100)
TITAN_TUNABLE(bounded_headroom, 0, TITAN_OPP_SCAN_MAX)
TITAN_TUNABLE(drain_boost, 0, TITAN_OPP_SCAN_MAX)
TITAN_TUNABLE(feed_level, 0, 100)
TITAN_TUNABLE(damp_window, 0, TITAN_DAMP_RING_SIZE)

/*
 * The GPU inference window is a u64 namespace value; stores clamp into the
 * supported range (§4.4) instead of rejecting, so a wild write degrades to
 * the nearest legal window rather than failing the write.
 */
static ssize_t gpu_active_window_ns_show(struct gov_attr_set *attr_set,
					 char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%llu\n",
			 to_titan_tunables(attr_set)->gpu_active_window_ns);
}

static ssize_t gpu_active_window_ns_store(struct gov_attr_set *attr_set,
					  const char *buf, size_t count)
{
	struct titan_tunables *tunables = to_titan_tunables(attr_set);
	u64 value;
	int ret;

	ret = kstrtoull(buf, 10, &value);
	if (ret)
		return ret;

	tunables->gpu_active_window_ns = clamp(value,
					       (u64)TITAN_GPU_WINDOW_MIN_NS,
					       (u64)TITAN_GPU_WINDOW_MAX_NS);
	return count;
}

/* ------------------------------------------------------------------------- */
/* Read-only observability (§11.2)                                             */
/* ------------------------------------------------------------------------- */
/*
 * On SM8250 the governor runs per-policy (have_governor_per_policy() is
 * true), so each attribute set holds exactly one policy hook.  The show
 * callbacks aggregate across attr_set->policy_list anyway, which is
 * correct for both topologies.  All counters are plain u64 fields updated
 * under update_lock (hook/timer) or in process context (init); reading
 * them unlocked here can only ever yield a momentarily stale value, which
 * is acceptable for observability. Pin list membership with a trylock:
 * the last put drains sysfs with global_tunables_lock already held.
 */

#define TITAN_STAT_SHOW(name, field)						\
static ssize_t name##_show(struct gov_attr_set *attr_set, char *buf)		\
{									\
	struct titan_policy *tp;						\
	u64 total = 0;								\
										\
	if (!mutex_trylock(&global_tunables_lock))				\
		return -EAGAIN;							\
	list_for_each_entry(tp, &attr_set->policy_list, tunables_hook)		\
		total += READ_ONCE(tp->field);					\
	mutex_unlock(&global_tunables_lock);					\
										\
	return scnprintf(buf, PAGE_SIZE, "%llu\n", total);			\
}

TITAN_STAT_SHOW(stat_decisions, stat_decisions)
TITAN_STAT_SHOW(stat_pushes_fast, stat_pushes_fast)
TITAN_STAT_SHOW(stat_pushes_target, stat_pushes_target)
TITAN_STAT_SHOW(stat_fast_rejects, stat_fast_rejects)
TITAN_STAT_SHOW(stat_regime_r1, stat_regime_r1)
TITAN_STAT_SHOW(stat_regime_r2, stat_regime_r2)
TITAN_STAT_SHOW(stat_regime_r3, stat_regime_r3)
TITAN_STAT_SHOW(stat_ipi_low, stat_ipi_low)
TITAN_STAT_SHOW(stat_ipi_med, stat_ipi_med)
TITAN_STAT_SHOW(stat_ipi_high, stat_ipi_high)
TITAN_STAT_SHOW(stat_damp_caps, stat_damp_caps)
TITAN_STAT_SHOW(stat_stale_events, stat_stale_events)
TITAN_STAT_SHOW(stat_gpu_modifier, stat_gpu_modifier)

/* Freshness stamps: newest observation across policies, not a sum. */
#define TITAN_STAT_TS_SHOW(name, field)						\
static ssize_t name##_show(struct gov_attr_set *attr_set, char *buf)		\
{									\
	struct titan_policy *tp;						\
	u64 newest = 0;							\
										\
	if (!mutex_trylock(&global_tunables_lock))				\
		return -EAGAIN;							\
	list_for_each_entry(tp, &attr_set->policy_list, tunables_hook)		\
		newest = max(newest, READ_ONCE(tp->field));			\
	mutex_unlock(&global_tunables_lock);					\
										\
	return scnprintf(buf, PAGE_SIZE, "%llu\n", newest);			\
}

TITAN_STAT_TS_SHOW(memlat_last_ts, memlat_last_ts)
TITAN_STAT_TS_SHOW(gpu_last_ts, gpu_last_ts)

static ssize_t r2_status_show(struct gov_attr_set *attr_set, char *buf)
{
	struct titan_policy *tp;
	ssize_t len = 0;

	if (!mutex_trylock(&global_tunables_lock))
		return -EAGAIN;
	list_for_each_entry(tp, &attr_set->policy_list, tunables_hook) {
		u64 ts = READ_ONCE(tp->timer_tel_ts);
		u64 age = ktime_get_ns() - ts;

		len += scnprintf(buf + len, PAGE_SIZE - len,
				 "cpu=%u entries=%llu exits=%llu reason=%s fresh=%u age_ms=%lld\n",
				 tp->policy->cpu, READ_ONCE(tp->r2_entries),
				 READ_ONCE(tp->r2_exits),
				 READ_ONCE(tp->r2_reason) ?: "waiting",
				 ts && age <= TITAN_TELEMETRY_STALE_NS,
				 ts ? (s64)div_u64(age, NSEC_PER_MSEC) : -1LL);
	}
	mutex_unlock(&global_tunables_lock);
	return len;
}

static ssize_t gpu_bound_show(struct gov_attr_set *attr_set, char *buf)
{
	bool bound;

	mutex_lock(&titan_gpu_lock);
	bound = titan_gpu.bound;
	mutex_unlock(&titan_gpu_lock);

	return scnprintf(buf, PAGE_SIZE, "%u\n", bound);
}

/*
 * DDR saturation observability (§1 fix design §3): global detector
 * state, not per-policy sums - mirrors gpu_bound's global scope.
 * Read-only; the state machine (probe cadence, under titan_bw_lock)
 * and the resolve work own all writes.
 */
static ssize_t ddr_capacity_show(struct gov_attr_set *attr_set, char *buf)
{
	u64 capacity;
	unsigned long flags;

	raw_spin_lock_irqsave(&titan_bw_lock, flags);
	capacity = titan_bw_sat.capacity;
	raw_spin_unlock_irqrestore(&titan_bw_lock, flags);

	return scnprintf(buf, PAGE_SIZE, "%llu\n", capacity);
}

static ssize_t ddr_sat_active_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 titan_bw_domain_saturated(ktime_get_ns()));
}

static const char *titan_bw_reason(u64 now)
{
	u64 vote;

	if (!titan_bw_sat.capacity)
		return "unresolved";
	if (!titan_bw_fresh_vote(now, &vote))
		return "no_fresh_vote";
	if (vote < titan_bw_release_floor())
		return "below_band";
	if (vote < titan_bw_sat.capacity)
		return titan_bw_sat.asserted ? "band_hold" : "below_ceiling";
	return titan_bw_sat.asserted ? "at_ceiling" : "dwell";
}

static ssize_t ddr_sat_reason_show(struct gov_attr_set *attr_set, char *buf)
{
	const char *reason;
	unsigned long flags;

	raw_spin_lock_irqsave(&titan_bw_lock, flags);
	reason = titan_bw_reason(ktime_get_ns());
	raw_spin_unlock_irqrestore(&titan_bw_lock, flags);
	return scnprintf(buf, PAGE_SIZE, "%s\n", reason);
}

static ssize_t ddr_sat_transitions_show(struct gov_attr_set *attr_set,
					char *buf)
{
	u32 transitions;
	unsigned long flags;

	raw_spin_lock_irqsave(&titan_bw_lock, flags);
	transitions = titan_bw_sat.transitions;
	raw_spin_unlock_irqrestore(&titan_bw_lock, flags);

	return scnprintf(buf, PAGE_SIZE, "%u\n", transitions);
}

/* Tunable attributes (read/write). */
static struct governor_attr up_rate_limit_us = __ATTR_RW(up_rate_limit_us);
static struct governor_attr down_rate_limit_us = __ATTR_RW(down_rate_limit_us);
static struct governor_attr ipi_stall_med = __ATTR_RW(ipi_stall_med);
static struct governor_attr ipi_stall_high = __ATTR_RW(ipi_stall_high);
static struct governor_attr ipi_wb_high = __ATTR_RW(ipi_wb_high);
static struct governor_attr ipi_ratio_ceil = __ATTR_RW(ipi_ratio_ceil);
static struct governor_attr not_a_bottleneck_level =
	__ATTR_RW(not_a_bottleneck_level);
static struct governor_attr bounded_headroom = __ATTR_RW(bounded_headroom);
static struct governor_attr drain_boost = __ATTR_RW(drain_boost);
static struct governor_attr feed_level = __ATTR_RW(feed_level);
static struct governor_attr gpu_active_window_ns =
	__ATTR_RW(gpu_active_window_ns);
static struct governor_attr damp_window = __ATTR_RW(damp_window);

/* Observability attributes (read-only). */
static struct governor_attr stat_decisions = __ATTR_RO(stat_decisions);
static struct governor_attr stat_pushes_fast = __ATTR_RO(stat_pushes_fast);
static struct governor_attr stat_pushes_target = __ATTR_RO(stat_pushes_target);
static struct governor_attr stat_fast_rejects = __ATTR_RO(stat_fast_rejects);
static struct governor_attr stat_regime_r1 = __ATTR_RO(stat_regime_r1);
static struct governor_attr stat_regime_r2 = __ATTR_RO(stat_regime_r2);
static struct governor_attr stat_regime_r3 = __ATTR_RO(stat_regime_r3);
static struct governor_attr stat_ipi_low = __ATTR_RO(stat_ipi_low);
static struct governor_attr stat_ipi_med = __ATTR_RO(stat_ipi_med);
static struct governor_attr stat_ipi_high = __ATTR_RO(stat_ipi_high);
static struct governor_attr stat_damp_caps = __ATTR_RO(stat_damp_caps);
static struct governor_attr stat_stale_events = __ATTR_RO(stat_stale_events);
static struct governor_attr stat_gpu_modifier = __ATTR_RO(stat_gpu_modifier);
static struct governor_attr memlat_last_ts = __ATTR_RO(memlat_last_ts);
static struct governor_attr r2_status = __ATTR_RO(r2_status);
static struct governor_attr gpu_last_ts = __ATTR_RO(gpu_last_ts);
static struct governor_attr gpu_bound = __ATTR_RO(gpu_bound);
static struct governor_attr ddr_capacity = __ATTR_RO(ddr_capacity);
static struct governor_attr ddr_sat_active = __ATTR_RO(ddr_sat_active);
static struct governor_attr ddr_sat_reason = __ATTR_RO(ddr_sat_reason);
static struct governor_attr ddr_sat_transitions =
	__ATTR_RO(ddr_sat_transitions);

/*
 * governor_attr release fn + kobj_type: mirrors Atlas
 * (cpufreq_atlas.c:1403-1414).  The release fn frees the tunables when
 * the kobject's last reference goes away (gov_attr_set_put() drops it
 * when the policy count reaches zero).
 */
static void titan_tunables_free(struct kobject *kobj)
{
	struct gov_attr_set *attr_set = container_of(kobj, struct gov_attr_set,
						     kobj);

	kfree(to_titan_tunables(attr_set));
}

static struct attribute *titan_attributes[] = {
	&up_rate_limit_us.attr,
	&down_rate_limit_us.attr,
	&ipi_stall_med.attr,
	&ipi_stall_high.attr,
	&ipi_wb_high.attr,
	&ipi_ratio_ceil.attr,
	&not_a_bottleneck_level.attr,
	&bounded_headroom.attr,
	&drain_boost.attr,
	&feed_level.attr,
	&gpu_active_window_ns.attr,
	&damp_window.attr,
	&stat_decisions.attr,
	&stat_pushes_fast.attr,
	&stat_pushes_target.attr,
	&stat_fast_rejects.attr,
	&stat_regime_r1.attr,
	&stat_regime_r2.attr,
	&stat_regime_r3.attr,
	&stat_ipi_low.attr,
	&stat_ipi_med.attr,
	&stat_ipi_high.attr,
	&stat_damp_caps.attr,
	&stat_stale_events.attr,
	&stat_gpu_modifier.attr,
	&memlat_last_ts.attr,
	&r2_status.attr,
	&gpu_last_ts.attr,
	&gpu_bound.attr,
	&ddr_capacity.attr,
	&ddr_sat_active.attr,
	&ddr_sat_reason.attr,
	&ddr_sat_transitions.attr,
	NULL
};

static struct kobj_type titan_tunables_ktype = {
	.default_attrs = titan_attributes,
	.sysfs_ops = &governor_sysfs_ops,
	.release = &titan_tunables_free,
};

/* ------------------------------------------------------------------------- */
/* Tunables lifecycle (Atlas pattern cpufreq_atlas.c:1486-1559)               */
/* ------------------------------------------------------------------------- */
/*
 * On this platform have_governor_per_policy() is true: every policy gets
 * its own tunables kobject, and user settings survive governor switches
 * through the per-CPU cached_tunables pointer (shared across a policy's
 * related CPUs, like Atlas).  The global_tunables path is kept for
 * completeness on platforms where per-policy mode is off.
 */

static struct titan_tunables *titan_tunables_alloc(struct titan_policy *tp)
{
	struct titan_tunables *tunables;

	tunables = kzalloc(sizeof(*tunables), GFP_KERNEL);
	if (tunables) {
		gov_attr_set_init(&tunables->attr_set, &tp->tunables_hook);
		if (!have_governor_per_policy())
			global_tunables = tunables;
	}
	return tunables;
}

static void titan_tunables_save(struct cpufreq_policy *policy,
				struct titan_tunables *tunables)
{
	int cpu;
	struct titan_tunables *cached = per_cpu(cached_tunables, policy->cpu);

	if (!have_governor_per_policy())
		return;

	if (!cached) {
		cached = kzalloc(sizeof(*tunables), GFP_KERNEL);
		if (!cached)
			return;

		for_each_cpu(cpu, policy->related_cpus)
			per_cpu(cached_tunables, cpu) = cached;
	}

	cached->up_rate_limit_us = tunables->up_rate_limit_us;
	cached->down_rate_limit_us = tunables->down_rate_limit_us;
	cached->ipi_stall_med = tunables->ipi_stall_med;
	cached->ipi_stall_high = tunables->ipi_stall_high;
	cached->ipi_wb_high = tunables->ipi_wb_high;
	cached->ipi_ratio_ceil = tunables->ipi_ratio_ceil;
	cached->not_a_bottleneck_level = tunables->not_a_bottleneck_level;
	cached->bounded_headroom = tunables->bounded_headroom;
	cached->drain_boost = tunables->drain_boost;
	cached->feed_level = tunables->feed_level;
	cached->gpu_active_window_ns = tunables->gpu_active_window_ns;
	cached->damp_window = tunables->damp_window;
}

static void titan_clear_global_tunables(void)
{
	if (!have_governor_per_policy())
		global_tunables = NULL;
}

static void titan_tunables_restore(struct cpufreq_policy *policy)
{
	struct titan_policy *tp = policy->governor_data;
	struct titan_tunables *tunables = tp->tunables;
	struct titan_tunables *cached = per_cpu(cached_tunables, policy->cpu);

	if (!cached)
		return;

	tunables->up_rate_limit_us = cached->up_rate_limit_us;
	tunables->down_rate_limit_us = cached->down_rate_limit_us;
	tunables->ipi_stall_med = cached->ipi_stall_med;
	tunables->ipi_stall_high = cached->ipi_stall_high;
	tunables->ipi_wb_high = cached->ipi_wb_high;
	tunables->ipi_ratio_ceil = cached->ipi_ratio_ceil;
	tunables->not_a_bottleneck_level = cached->not_a_bottleneck_level;
	tunables->bounded_headroom = cached->bounded_headroom;
	tunables->drain_boost = cached->drain_boost;
	tunables->feed_level = cached->feed_level;
	tunables->gpu_active_window_ns = cached->gpu_active_window_ns;
	tunables->damp_window = cached->damp_window;
}

/* ------------------------------------------------------------------------- */
/* Per-policy lifecycle (Atlas pattern cpufreq_atlas.c:1420-1485, 1561-1830)  */
/* ------------------------------------------------------------------------- */

/*
 * Forward declaration: titan_init() uses titan_gov.name as the kobject name
 * (Atlas precedent cpufreq_atlas.c:1418).  TITAN defines neither
 * schedutil_cpu_util() nor cpufreq_default_governor() - it is an optional
 * governor that must be explicitly selected and is never the platform
 * default ("If in doubt, say N.", architecture.md Kconfig block).
 */
static struct cpufreq_governor titan_gov;

static struct titan_policy *titan_policy_alloc(struct cpufreq_policy *policy)
{
	struct titan_policy *tp;

	tp = kzalloc(sizeof(*tp), GFP_KERNEL);
	if (!tp)
		return NULL;

	tp->policy = policy;
	raw_spin_lock_init(&tp->update_lock);
	raw_spin_lock_init(&tp->damp_lock);
	return tp;
}

static void titan_policy_free(struct titan_policy *tp)
{
	kfree(tp);
}

/*
 * Slow-path kthread (Atlas recipe cpufreq_atlas.c:1438-1485, mirrored
 * verbatim).  Only needed when fast switch is unavailable: SM8250's
 * qcom-cpufreq-hw supports fast_switch, so on this platform TITAN runs
 * entirely in hook-context fast pushes and the kthread is fallback-only.
 */
static int titan_kthread_create(struct titan_policy *tp)
{
	struct task_struct *thread;
	struct sched_param param = { .sched_priority = MAX_USER_RT_PRIO / 2 };
	struct cpufreq_policy *policy = tp->policy;
	int ret;

	/* kthread only required for slow path */
	if (policy->fast_switch_enabled)
		return 0;

	kthread_init_work(&tp->work, titan_work);
	kthread_init_worker(&tp->worker);
	thread = kthread_create(kthread_worker_fn, &tp->worker,
				"titan:%d",
				cpumask_first(policy->related_cpus));
	if (IS_ERR(thread)) {
		pr_err("failed to create titan thread: %ld\n", PTR_ERR(thread));
		return PTR_ERR(thread);
	}

	ret = sched_setscheduler_nocheck(thread, SCHED_FIFO, &param);
	if (ret) {
		kthread_stop(thread);
		pr_warn("%s: failed to set SCHED_FIFO\n", __func__);
		return ret;
	}

	tp->thread = thread;
	kthread_bind_mask(thread, policy->related_cpus);
	init_irq_work(&tp->irq_work, titan_irq_work);
	mutex_init(&tp->work_lock);

	wake_up_process(thread);

	return 0;
}

static void titan_kthread_stop(struct titan_policy *tp)
{
	/* kthread only required for slow path */
	if (tp->policy->fast_switch_enabled)
		return;

	kthread_flush_worker(&tp->worker);
	kthread_stop(tp->thread);
	mutex_destroy(&tp->work_lock);
}

static int titan_init(struct cpufreq_policy *policy)
{
	struct titan_policy *tp;
	struct titan_tunables *tunables;
	int ret = 0;

	/* State should be equivalent to EXIT */
	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

	tp = titan_policy_alloc(policy);
	if (!tp) {
		ret = -ENOMEM;
		goto disable_fast_switch;
	}

	ret = titan_kthread_create(tp);
	if (ret)
		goto free_tp;

	mutex_lock(&global_tunables_lock);

	if (global_tunables) {
		if (WARN_ON(have_governor_per_policy())) {
			ret = -EINVAL;
			goto stop_kthread;
		}
		policy->governor_data = tp;
		tp->tunables = global_tunables;

		gov_attr_set_get(&global_tunables->attr_set, &tp->tunables_hook);
		goto out;
	}

	tunables = titan_tunables_alloc(tp);
	if (!tunables) {
		ret = -ENOMEM;
		goto stop_kthread;
	}

	/* Rate limits: Atlas parity (cpufreq_atlas.c:1607-1610). */
	tunables->up_rate_limit_us =
		max(100U, cpufreq_policy_transition_delay_us(policy));
	tunables->down_rate_limit_us =
		max(1000U, cpufreq_policy_transition_delay_us(policy));

	/*
	 * Tunable defaults.  The IPI thresholds were settled in the design
	 * pass (chunk 4); the remaining values are conservative Phase-4
	 * placeholders pending desk validation (Phase 6): every modifier is
	 * at most a single OPP step or a mid-table level, so no default can
	 * produce an unbounded frequency decision (architecture.md §6.4).
	 */
	tunables->ipi_stall_med = 15;	/* percent: sampled memory-stall floor */
	tunables->ipi_stall_high = 30;	/* percent: hard interconnect-bound */
	tunables->ipi_wb_high = 50;	/* percent: writeback pressure */
	tunables->ipi_ratio_ceil = 10;	/* inst/mem ratio: memory-intensive */
	tunables->not_a_bottleneck_level = 50;	/* mid-table clamp under saturation */
	tunables->bounded_headroom = 1;	/* OPP steps, index domain */
	tunables->drain_boost = 1;	/* OPP steps, latency-sensitive drain */
	tunables->feed_level = 50;	/* mid-table GPU feed cap */
	/*
	 * 20 ms = 4x the verified 5 ms kgsl RETIRE liveness tick
	 * (KGSL_GOVERNOR_CALL_INTERVAL, kgsl_pwrscale.h:16; rate-limit
	 * gate at kgsl_pwrscale.c:348-352): the window must outlive
	 * several ticks so a single missed tick never flips ACTIVE ->
	 * IDLE.  Clamp 10 ms - 5 s at the sysfs store.  Caveat
	 * (findings-02 F2-a): the 10 ms floor sits below the 16 ms
	 * mid-frame sampling period, so a window under that can blink
	 * IDLE between mid-frame-only samples of a long single draw;
	 * the default covers the typical period (16 ms + <= 4 ms
	 * slack).
	 */
	tunables->gpu_active_window_ns = 20ULL * NSEC_PER_MSEC;
	tunables->damp_window = 4;	/* half the ring; >= TITAN_DAMP_WINDOW_MIN */

	policy->governor_data = tp;
	tp->tunables = tunables;

	/* Scheduler-sample staleness: Atlas parity (cpufreq_atlas.c:1644). */
	titan_stale_ns = sched_ravg_window + (sched_ravg_window >> 3);

	titan_tunables_restore(policy);

	ret = kobject_init_and_add(&tunables->attr_set.kobj, &titan_tunables_ktype,
				   get_governor_parent_kobj(policy), "%s",
				   titan_gov.name);
	if (ret)
		goto fail;

out:
	mutex_unlock(&global_tunables_lock);
	return 0;

fail:
	kobject_put(&tunables->attr_set.kobj);
	policy->governor_data = NULL;
	titan_clear_global_tunables();

stop_kthread:
	titan_kthread_stop(tp);
	mutex_unlock(&global_tunables_lock);

free_tp:
	titan_policy_free(tp);

disable_fast_switch:
	cpufreq_disable_fast_switch(policy);

	pr_err("initialization failed (error %d)\n", ret);
	return ret;
}

static void titan_exit(struct cpufreq_policy *policy)
{
	struct titan_policy *tp = policy->governor_data;
	struct titan_tunables *tunables = tp->tunables;
	unsigned int count;

	mutex_lock(&global_tunables_lock);

	/*
	 * Save BEFORE put() (F7-e): gov_attr_set_put() drops the last
	 * reference and kobject_put() frees the tunables synchronously in
	 * this tree (CONFIG_DEBUG_KOBJECT_RELEASE is not set, so the
	 * release runs inline: attr_set.c:69-83), and
	 * titan_tunables_save() reads a dozen tunable fields.  Saving
	 * after put() is a use-after-free whose garbage would be copied
	 * into the per-CPU cached_tunables and restored into the next
	 * TITAN instance (titan_init() -> titan_tunables_restore()).
	 * Atlas carries the same latent ordering
	 * (cpufreq_atlas.c:1685-1690); out of scope here.
	 *
	 * Unconditional save is behavior-preserving: save() no-ops when
	 * !have_governor_per_policy(), and in per-policy mode this policy
	 * is the attr_set's only user (usage_count == 1 before put), so
	 * the old "save when the last user leaves" gate always fired.
	 */
	titan_tunables_save(policy, tunables);

	count = gov_attr_set_put(&tunables->attr_set, &tp->tunables_hook);
	policy->governor_data = NULL;
	if (!count)
		titan_clear_global_tunables();

	mutex_unlock(&global_tunables_lock);

	titan_kthread_stop(tp);
	titan_policy_free(tp);
	cpufreq_disable_fast_switch(policy);
}

/*
 * Start ordering (§10.5):
 *   1. validate + rate delays + push-state reset (before any hook exists);
 *   2. per-CPU cache init (probes may write the cache fields the moment
 *      they are registered, so the caches must be live first);
 *   3. telemetry/GPU registration (refcounted, best-effort);
 *   4. update_util hooks (the only decision trigger);
 *   5. safety timer (armed last, cancelled first in stop()).
 */
static int titan_start(struct cpufreq_policy *policy)
{
	struct titan_policy *tp = policy->governor_data;
	unsigned long flags;
	unsigned int cpu;

	if (!policy->cpuinfo.max_freq)
		return -EINVAL;

	tp->up_rate_delay_ns =
		(u64)tp->tunables->up_rate_limit_us * NSEC_PER_USEC;
	tp->down_rate_delay_ns =
		(u64)tp->tunables->down_rate_limit_us * NSEC_PER_USEC;
	update_min_rate_limit_ns(tp);

	/* Push-path state: fresh start (Atlas parity cpufreq_atlas.c:1712-1718). */
	tp->last_freq_update_time	= 0;
	tp->next_freq			= 0;
	tp->request_generation		= 0;
	tp->limits_changed		= false;
	tp->need_freq_update		= false;
	tp->cached_raw_freq		= 0;
	tp->prev_cached_raw_freq	= 0;

	/* Damping ring and timer watch points (§5/§6.3): fresh history. */
	tp->damp_idx			= 0;
	tp->damp_count			= 0;
	tp->timer_tel_ts		= 0;
	tp->timer_gpu_state		= TITAN_GPU_IDLE;
	tp->memlat_last_ts		= 0;
	tp->r2_reason			= "waiting";

	for_each_cpu(cpu, policy->cpus) {
		struct titan_cpu *tc = &per_cpu(titan_cpu, cpu);

		write_seqlock_irqsave(&titan_sample_lock, flags);
		memset(tc, 0, sizeof(*tc));
		tc->cpu			= cpu;
		tc->titan_policy		= tp;
		write_sequnlock_irqrestore(&titan_sample_lock, flags);
	}

	/*
	 * Telemetry and GPU inputs are refcounted across policies (§10.5).
	 * Registration failure is NOT fatal: TITAN falls back to conservative
	 * util-driven operation (§9) and logs once.  The memlat tracepoints
	 * are static-key based, so with CONFIG_TRACEPOINTS=y registration
	 * succeeds even when the memlat driver is absent - the probes simply
	 * never fire and the staleness logic keeps decisions telemetry-free.
	 */
	tp->telemetry_registered = !titan_telemetry_get();
	if (!tp->telemetry_registered)
		pr_info("memlat telemetry unavailable, util-driven mode\n");

	titan_gpu_get();

	for_each_cpu(cpu, policy->cpus)
		cpufreq_add_update_util_hook(cpu,
					     &per_cpu(titan_cpu, cpu).update_util,
					     titan_update_util);

	/*
	 * Safety-net timer (§5): self-requeuing, watch-point gated, armed
	 * after the caches and hooks are live.  4.19 API: hrtimer_init() +
	 * .function assignment (no hrtimer_setup() in this tree).
	 */
	hrtimer_init(&tp->safety_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	tp->safety_timer.function = titan_safety_timer_fn;
	hrtimer_start(&tp->safety_timer,
		      ns_to_ktime(TITAN_SAFETY_PERIOD_NS), HRTIMER_MODE_REL);

	return 0;
}

static void titan_stop(struct cpufreq_policy *policy)
{
	struct titan_policy *tp = policy->governor_data;
	unsigned int cpu;

	for_each_cpu(cpu, policy->cpus)
		cpufreq_remove_update_util_hook(cpu);

	/*
	 * synchronize_sched() is the 4.19 API for draining the RCU-sched
	 * domain; the scheduler invokes update_util hooks from that domain
	 * (cpufreq_update_util() runs with rq->lock held, preemption off).
	 * Atlas uses the identical call (cpufreq_atlas.c:1758).  checkpatch's
	 * deprecation note targets >= 5.x, where synchronize_sched() became
	 * an alias of synchronize_rcu() - not applicable to this tree.
	 */
	synchronize_sched();

	/*
	 * Cancel the safety timer before tearing down the inputs it
	 * consumes; hrtimer_cancel() waits for a running callback, so after
	 * hook removal + synchronize_sched() + hrtimer_cancel() no decision
	 * path can run anymore.
	 */
	hrtimer_cancel(&tp->safety_timer);

	/*
	 * Telemetry: the unregister calls only publish the new probe list;
	 * titan_telemetry_put() drains in-flight probes with an explicit
	 * tracepoint_synchronize_unregister() before returning (4.19
	 * unregister_trace_*() waits no grace period itself).  GPU: kgsl's
	 * notifier chain is SRCU (kgsl_pwrscale.c:1235) and
	 * srcu_notifier_chain_unregister() ends with synchronize_srcu()
	 * (notifier.c:455-473), so the del_notifier inside titan_gpu_put()
	 * is the drain itself.  After both return, no probe/callback can be
	 * in flight.  titan_work() consumes neither: it only pushes an
	 * already-decided target, so draining the slow path below is
	 * order-independent with respect to the teardowns above.
	 */
	titan_record_r2(tp, TITAN_REGIME_R1_COMPUTE, "stopped");
	tp->timer_tel_ts = 0;
	if (tp->telemetry_registered) {
		titan_telemetry_put();
		tp->telemetry_registered = false;
	}
	titan_gpu_put();

	if (!policy->fast_switch_enabled) {
		irq_work_sync(&tp->irq_work);
		kthread_cancel_work_sync(&tp->work);
	}

	/*
	 * Defensive (F7-c): drop the per-CPU back-pointers now that every
	 * consumer is quiesced - hooks removed and drained, timer
	 * cancelled, telemetry/GPU torn down, slow path drained (none of
	 * those read tc->titan_policy anyway).  start() memsets the caches
	 * on re-init, so nothing needs the old values; clearing them
	 * removes the dangling-pointer class outright instead of relying on
	 * reader-quiescence reasoning for future code.
	 */
	for_each_cpu(cpu, policy->cpus)
		per_cpu(titan_cpu, cpu).titan_policy = NULL;
}

static struct cpufreq_governor titan_gov = {
	.name			= "titan",
	.owner			= THIS_MODULE,
	.dynamic_switching	= true,
	.init			= titan_init,
	.exit			= titan_exit,
	.start			= titan_start,
	.stop			= titan_stop,
	.limits			= titan_limits,
};

static int __init titan_register(void)
{
	/*
	 * One-time bind-work initialization (F7-d): the work is never
	 * re-initialized afterwards (titan_gpu_get() only queues it), so
	 * it must be live before the governor becomes selectable.  fs_initcall
	 * runs long before any policy can pick TITAN, and a static
	 * delayed_work is otherwise zeroed - queueing it uninitialized would
	 * run a NULL func and fire an unset timer.
	 */
	INIT_DEFERRABLE_WORK(&titan_gpu.bind_work, titan_gpu_bind_workfn);

	return cpufreq_register_governor(&titan_gov);
}
fs_initcall(titan_register);
