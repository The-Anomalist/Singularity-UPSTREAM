/* TITAN §9 validation harness - mid-extraction trimmed structs.
 *
 * struct titan_policy, struct titan_tunables and struct titan_cpu are
 * trimmed to EXACTLY the fields the extracted decision bodies touch.
 * Field names and types are copied verbatim from the committed source
 * (kernel/sched/cpufreq_titan.c @ titan/dev), so any rename or retype in
 * the source turns into a harness compile error instead of silent
 * divergence.  Fields the extracted code does not reference are
 * deliberately omitted.
 *
 * Included AFTER generated/titan_extracted_defs.inc (needs
 * struct titan_damp_entry + TITAN_DAMP_RING_SIZE) and BEFORE
 * generated/titan_extracted_funcs.inc.
 */
#ifndef TITAN_VALIDATION_STUBS_MID_H
#define TITAN_VALIDATION_STUBS_MID_H

/* Trimmed: titan_damp_cap() reads damp_window and ipi_stall_med;
 * titan_classify_ipi() reads the four IPI thresholds.  Source:
 * struct titan_tunables, cpufreq_titan.c:178-213. */
struct titan_tunables {
	/* IPI classification thresholds (percent, 0-100). */
	unsigned int		ipi_stall_med;
	unsigned int		ipi_stall_high;
	unsigned int		ipi_wb_high;
	unsigned int		ipi_ratio_ceil;

	/* Damping ring occupancy (<= TITAN_DAMP_RING_SIZE). */
	unsigned int		damp_window;
	u64 gpu_active_window_ns;
	unsigned int drain_boost, feed_level, bounded_headroom;
	unsigned int not_a_bottleneck_level;
};

struct cpufreq_policy { unsigned int cpus; };

/* Trimmed: titan_damp_push()/titan_damp_cap() touch only the ring and
 * its guard.  Source: struct titan_policy, cpufreq_titan.c:215-276
 * (damping ring block at :240-243). */
struct titan_policy {
	/* Damping ring (§6.3). */
	struct titan_damp_entry damp_ring[TITAN_DAMP_RING_SIZE];
	raw_spinlock_t		damp_lock;
	unsigned int		damp_idx;
	unsigned int		damp_count;
	struct cpufreq_policy *policy;
	struct titan_tunables *tunables;
	bool telemetry_registered, in_r2;
	u64 r2_entries, r2_exits;
	const char *r2_reason;
	u64 stat_regime_r1, stat_regime_r2, stat_regime_r3;
	u64 stat_ipi_high, stat_ipi_med, stat_ipi_low;
	u64 stat_gpu_modifier, stat_damp_caps, stat_stale_events, stat_decisions;
	u64 timer_tel_ts, memlat_last_ts, gpu_last_ts;
	enum titan_gpu_state timer_gpu_state;
};

/* Trimmed: titan_ipc_hint() reads only the memlat_cpu_sample cache.
 * Source: struct titan_cpu, cpufreq_titan.c:278-294. */
struct titan_cpu {
	/* memlat_cpu_sample cache (types match the tracepoint payload). */
	unsigned long		memlat_inst;
	unsigned long		memlat_cycles;
	unsigned int		memlat_valid;
	u64			memlat_ts;
	struct titan_policy *titan_policy;
	unsigned long util, max, memlat_interval_us;
	u64 last_update, dev_meas_ts;
	u32 dev_stall_pct, dev_wb_pct, dev_valid, dev_ratio;
	struct { bool rtgb_active; } walt_load;
};

/* Host services only. Execute the actual probes, lifecycle and decision body. */
#include <assert.h>
#define nr_cpu_ids 8
static struct titan_cpu titan_cpu[nr_cpu_ids];
static u64 clock_ns, titan_stale_ns = 20000000;
static raw_spinlock_t titan_bw_lock, titan_sample_lock;
#define ktime_get_ns() clock_ns
#define per_cpu(a, i) ((a)[i])
#define for_each_cpu(c, mask) for (c = 0; c < nr_cpu_ids; c++) if ((mask) & (1U << c))
#define READ_ONCE(v) (v)
#define smp_store_release(p, v) (*(p) = (v))
#define write_seqlock_irqsave raw_spin_lock_irqsave
#define write_sequnlock_irqrestore raw_spin_unlock_irqrestore
#define read_seqbegin(l) 0U
static bool sample_raced;
#define read_seqretry(l, s) ((void)(s), sample_raced)
#define SCHED_CPUFREQ_QOS_HINT 1U
/* Do not model the OPP table or hardware frequency changes. */
#define titan_base_demand(p, u, m) ((unsigned int)((u) * 1000 / (m)))
#define titan_step_up(p, f, steps) ((f) + (steps))
#define titan_level_pct(p, pct) ((pct) * 10U)

static bool titan_telemetry_active, titan_bw_resolve_queued;
static unsigned int titan_telemetry_users, hooks, fail_hook, drains, queued;
static char titan_bw_resolve_name[TITAN_BW_RESOLVE_NAME_LEN];
#define mutex_lock(m) ((void)0)
#define mutex_unlock(m) ((void)0)
#define INIT_WORK(w, fn) assert(!queued)
#define queue_work(q, w) (++queued)
#define tracepoint_synchronize_unregister() do { assert(!hooks); drains++; } while (0)
#define cancel_work_sync(w) do { assert(!hooks && drains); queued = 0; } while (0)
static int register_hook(unsigned int bit)
{
	assert(!(hooks & bit));
	if (fail_hook == bit)
		return -1;
	hooks |= bit;
	return 0;
}
#define register_trace_memlat_cpu_sample(fn, data) register_hook(1)
#define register_trace_memlat_dev_meas(fn, data) register_hook(2)
#define register_trace_memlat_dev_update(fn, data) register_hook(4)
#define unregister_trace_memlat_cpu_sample(fn, data) (hooks &= ~1U)
#define unregister_trace_memlat_dev_meas(fn, data) (hooks &= ~2U)
#define unregister_trace_memlat_dev_update(fn, data) (hooks &= ~4U)

#endif /* TITAN_VALIDATION_STUBS_MID_H */
