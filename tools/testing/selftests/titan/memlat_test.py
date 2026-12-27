#!/usr/bin/env python3
"""Execute current memlat C functions with deterministic perf/lifecycle faults.

This is a userspace model of kernel services, not a PMU or concurrency test.
No handwritten copy of a driver function is compiled. Every tested function
and driver structure is extracted from the current tree on each invocation.
"""
import hashlib
import json
import os
import re
from pathlib import Path
import subprocess
import sys

from extract import extract_enum, extract_function, extract_mult_frac, extract_struct

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[3]
OUT = Path(os.environ.get("TITAN_RESULTS_DIR", "/tmp/opencode/titan-validation"))

FUNCTIONS = [
    "memlat_cpu_index", "read_event", "reset_event_baseline", "optional_failed",
    "update_counts",
    "publish_snapshot", "get_cnt", "clear_snapshot", "delete_event",
    "alloc_attr", "memlat_event_type", "set_event", "init_common_evs", "free_common_evs",
    "free_mon_events", "memlat_check_common_event",
    "memlat_common_event_supported", "set_optional_event",
    "memlat_stall_needed", "free_optional_events", "init_optional_events", "retry_optional_events",
    "start_hwmon", "stop_hwmon", "reset_group_baselines", "reset_hwmon",
    "set_update_ms", "request_update_ms",
]
GOV_FUNCTIONS = [
    "core_to_dev_freq", "memlat_reset_invalid", "devfreq_memlat_get_freq",
    "memlat_invalidate", "gov_suspend", "gov_resume", "stop_monitor",
]

PRE = r"""
#define _GNU_SOURCE
#define CONFIG_ARM64 1
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <limits.h>
typedef uint64_t u64;
typedef int64_t s64;
typedef uint32_t u32;
typedef uint64_t ktime_t;
struct cpumask { unsigned long bits; };
typedef struct cpumask cpumask_t;
struct mutex { int held; };
typedef int spinlock_t;
struct work_struct { int unused; };
struct delayed_work { struct work_struct work; };
struct workqueue_struct { int unused; };
struct device;
struct device_node;
struct devfreq_profile { unsigned int polling_ms; };
struct devfreq {
    struct mutex lock;
    struct devfreq_profile *profile;
    void *data;
    bool stop_polling;
    unsigned long previous_freq, max_freq;
};
struct list_head { struct list_head *next, *prev; };
typedef struct { unsigned int refs; } refcount_t;
struct perf_event_attr {
    unsigned int type, size, pinned, exclude_idle, config;
    unsigned int exclude_user, exclude_kernel, exclude_hv;
    u64 sample_period;
};
struct perf_event {
    int state, cpu;
    unsigned int config;
    u64 total, enabled, running;
    bool occupies;
    struct perf_event_attr attr;
};
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define INIT_LIST_HEAD(h) ((h)->next = (h)->prev = (h))
#define list_for_each_entry(p, h, m) \
    for (p = container_of((h)->next, __typeof__(*p), m); &p->m != (h); \
         p = container_of(p->m.next, __typeof__(*p), m))
static void list_add_tail(struct list_head *n, struct list_head *h)
{
    n->prev = h->prev; n->next = h; h->prev->next = n; h->prev = n;
}
static void list_del(struct list_head *n) { n->prev->next = n->next; n->next->prev = n->prev; }
#define for_each_cpu(c, m) for (c = 0; c < 8; c++) if ((m)->bits & (1UL << c))
#define cpumask_set_cpu(c, m) ((m)->bits |= 1UL << (c))
#define cpumask_clear(m) ((m)->bits = 0)
#define cpumask_clear_cpu(c, m) ((m)->bits &= ~(1UL << (c)))
#define cpumask_intersects(a, b) (!!((a)->bits & (b)->bits))
static cpumask_t online = { 255 };
#define cpu_online_mask (&online)
#define cpu_online(c) (!!(online.bits & (1UL << (c))))
#define mutex_lock(m) do { assert(!(m)->held); (m)->held = 1; } while (0)
#define mutex_unlock(m) do { assert((m)->held); (m)->held = 0; } while (0)
#define lockdep_assert_held(m) assert((m)->held)
#define spin_lock_irqsave(l, f) do { (void)(l); (f) = 0; } while (0)
#define spin_unlock_irqrestore(l, f) do { (void)(l); (void)(f); } while (0)
#define READ_ONCE(v) (v)
#define WARN_ON_ONCE(v) (!!(v))
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define max_t(t, a, b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define max3(a, b, c) max(max(a, b), c)
#define U32_MAX UINT32_MAX
#define pr_debug(...) ((void)0)
#define devfreq_monitor_stop(df) ((void)0)
#define devfreq_monitor_suspend(df) ((void)0)
#define devfreq_monitor_resume(df) ((void)0)
#define update_devfreq(df) devfreq_memlat_get_freq(df, &(df)->previous_freq)
static unsigned int measurements, updates, masks[8];
#define trace_memlat_dev_meas(name, id, inst, mem, f, st, wb, ratio, valid) \
    do { masks[id] = (valid); measurements++; } while (0)
#define trace_memlat_dev_update(name, id, inst, mem, f, vote) \
    do { (void)(id); updates++; } while (0)
#define GFP_KERNEL 0
#define kzalloc(n, f) calloc(1, n)
#define kfree(p) free(p)
#define IS_ERR(p) ((intptr_t)(p) < 0 && (intptr_t)(p) > -4096)
#define PTR_ERR(p) ((int)(intptr_t)(p))
#define ERR_PTR(e) ((void *)(intptr_t)(e))
#define PERF_TYPE_RAW 4
#define EPROBE_DEFER 517
static int llcc_type = -EPROBE_DEFER;
static int qcom_llcc_pmu_type(void) { return llcc_type; }
#define PERF_EVENT_STATE_ERROR (-2)
#define PERF_EVENT_STATE_ACTIVE 1
#define pr_warn_ratelimited(...) ((void)0)
#define pr_info_ratelimited(...) ((void)0)
#define BIT_ULL(b) (1ULL << (b))
#define MIDR_CPU_MODEL_MASK 0xff0ffff0U
#define MIDR_KRYO5S 0x510f8050U
#define pmceid0_el0 0
#define pmceid1_el0 1
static unsigned int mids[8], current_cpu, cpu_readers;
static u64 support_bits[8];
#define read_cpuid_id() (mids[current_cpu])
#define read_sysreg(r) ((support_bits[current_cpu] >> ((r) * 32)) & 0xffffffff)
#define cpus_read_lock() (++cpu_readers)
#define cpus_read_unlock() (--cpu_readers)
static int smp_call_function_single(unsigned int cpu, void (*fn)(void *), void *arg, int wait)
{
    unsigned int old = current_cpu;
    assert(wait && cpu_readers);
    if (!cpu_online(cpu)) return -ENXIO;
    current_cpu = cpu; fn(arg); current_cpu = old; return 0;
}
static u64 fake_us = 1000000;
static unsigned long jiffies;
#define ktime_get() fake_us
#define ktime_us_delta(a, b) ((s64)((a) - (b)))
#define msecs_to_jiffies(ms) (ms)
#define time_after_eq(a, b) ((long)((a) - (b)) >= 0)
static struct workqueue_struct workqueue;
static struct workqueue_struct *memlat_wq = &workqueue;
static unsigned int scheduled;
#define cancel_delayed_work(w) ((void)(w), scheduled = 0)
#define mod_delayed_work(q, w, ms) ((void)(q), (void)(w), scheduled = (ms))
static unsigned int trace_valid[8];
#define trace_memlat_cpu_sample(c, i, cy, d, v) \
    do { (void)(i); (void)(cy); (void)(d); trace_valid[c] = (v); } while (0)
static unsigned int live, slots[8], limit = 6, fail_id, error_id, mismatch_id, reads;
static int fail_cpu = -1;
static struct perf_event *perf_event_create_kernel_counter(
        struct perf_event_attr *a, int cpu, void *task, void *overflow, void *context)
{
    struct perf_event *e;
    assert(!task && !overflow && !context && a->pinned && a->exclude_idle);
    if (a->config == fail_id && (fail_cpu < 0 || fail_cpu == cpu))
        return ERR_PTR(-EOPNOTSUPP);
    e = calloc(1, sizeof(*e));
    assert(e);
    e->cpu = cpu; e->config = a->config;
    e->attr = *a;
    if (a->config == mismatch_id) e->attr.pinned = 0;
    if (a->config == QCOM_LLCC_MISS_EVENT) {
        assert(llcc_type > 0 && a->type == llcc_type);
        e->state = PERF_EVENT_STATE_ACTIVE; /* separate LLCC hardware */
    } else if (a->config == error_id || (a->config != 0x11 && slots[cpu] >= limit)) {
        e->state = PERF_EVENT_STATE_ERROR;
    } else {
        e->state = PERF_EVENT_STATE_ACTIVE;
        if (a->config != 0x11) { slots[cpu]++; e->occupies = true; }
    }
    live++; return e;
}
#define perf_event_enable(e) ((void)(e))
static void perf_event_release_kernel(struct perf_event *e)
{
    assert(live);
    if (e->occupies) { assert(slots[e->cpu]); slots[e->cpu]--; }
    live--; free(e);
}
static u64 perf_event_read_value(struct perf_event *e, u64 *enabled, u64 *running)
{
    reads++; *enabled = e->enabled; *running = e->running; return e->total;
}
#define refcount_set(r, n) ((r)->refs = (n))
#define refcount_inc(r) (++(r)->refs)
#define refcount_dec_and_test(r) (assert((r)->refs), !--(r)->refs)
"""

POST = r"""
#define to_cpu_data(g, c) (&(g)->cpus_data[memlat_cpu_index(&(g)->cpus, c)])
#define to_common_evs(g, c) (to_cpu_data(g, c)->common_evs)
#define to_mon(h) container_of(h, struct memlat_mon, hw)
"""

TESTS = r"""
static unsigned int checks;
#define CHECK(c) do { checks++; if (!(c)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)
static struct memlat_cpu_grp group;
static struct cpu_data cpudata[2];
static struct memlat_mon monitors[2];
static struct event_data misses[2][2], accesses[2][2], writebacks[2][2];
static struct dev_stats snapshots[2][2], stats[2][2];
static struct devfreq_profile profiles[2];
static struct devfreq dfs[2];
static u64 stall_delta = 8000000;

static void fixture(void)
{
    unsigned int i;
    CHECK(live == 0);
    memset(&group, 0, sizeof(group));
    memset(cpudata, 0, sizeof(cpudata));
    memset(monitors, 0, sizeof(monitors));
    memset(misses, 0, sizeof(misses));
    memset(accesses, 0, sizeof(accesses));
    memset(writebacks, 0, sizeof(writebacks));
    memset(stats, 0, sizeof(stats));
    memset(snapshots, 0, sizeof(snapshots));
    memset(dfs, 0, sizeof(dfs));
    memset(slots, 0, sizeof(slots));
    INIT_LIST_HEAD(&group.shared_events);
    group.cpus.bits = 3; group.cpus_data = cpudata;
    group.mons = monitors; group.num_mons = 2;
    group.common_ev_ids[INST_IDX] = 8;
    group.common_ev_ids[CYC_IDX] = 0x11;
    group.common_ev_ids[STALL_IDX] = 0x24;
    group.check_common_events = true;
    online.bits = 255; limit = 6; fail_id = error_id = mismatch_id = 0; reads = 0;
    fail_cpu = -1;
    stall_delta = 8000000;
    for (i = 0; i < 8; i++) {
        mids[i] = MIDR_KRYO5S;
        support_bits[i] = UINT64_MAX;
    }
    for (i = 0; i < 2; i++) {
        struct memlat_mon *m = &monitors[i];
        m->cpu_grp = &group; m->cpus.bits = 3; m->hw.num_cores = 2;
        m->snapshot = snapshots[i]; m->hw.core_stats = stats[i];
        m->hw.use_stall = true;
        m->miss_ev = misses[i]; m->access_ev = accesses[i]; m->wb_ev = writebacks[i];
        m->miss_ev_id = i ? 0x17 : 0x2a;
        m->access_ev_id = 0x16; m->wb_ev_id = 0x18;
        profiles[i].polling_ms = 20; dfs[i].profile = &profiles[i];
        m->hw.df = &dfs[i];
    }
}

static void close_fixture(void)
{
    stop_hwmon(&monitors[0].hw);
    stop_hwmon(&monitors[1].hw);
    CHECK(live == 0);
    CHECK(!slots[0] && !slots[1]);
}

static void tick(void)
{
    struct memlat_shared_event *s;
    fake_us += 20000; jiffies = fake_us / 1000;
    list_for_each_entry(s, &group.shared_events, node) {
        struct perf_event *e = s->pevent;
        e->enabled += 20000000;
        if (cpu_online(e->cpu) && e->state == PERF_EVENT_STATE_ACTIVE) {
            e->running += 20000000;
            switch (e->config) {
            case 8: e->total += 2000000; break;
            case 0x11: e->total += 20000000; break;
            case 0x24: case 0xe9: e->total += stall_delta; break;
            case QCOM_LLCC_MISS_EVENT:
            case 0x2a: case 0x17: e->total += 500000; break;
            case 0x16: e->total += 1000; break;
            default: break; /* A measured zero writeback is valid. */
            }
        }
    }
    mutex_lock(&group.mons_lock);
    update_counts(&group);
    publish_snapshot(&monitors[0].hw);
    mutex_unlock(&group.mons_lock);
    if (dfs[0].data)
        update_devfreq(&dfs[0]);
    else
        get_cnt(&monitors[0].hw);
}

int main(void)
{
    struct memlat_mon *m = &monitors[0];
    struct event_data copy = { 0 };
    struct perf_event_attr attr = { .pinned = 1, .exclude_idle = 1 };
    unsigned int n;

    fixture();
    CHECK(memlat_common_event_supported(0, 0x24));
    support_bits[1] &= ~(1ULL << 0x24);
    CHECK(!memlat_common_event_supported(1, 0x24));
    CHECK(memlat_common_event_supported(0, 0xe9));
    mids[1] = 0x410fd0d0; /* A77 cannot inherit Silver's raw event. */
    CHECK(!memlat_common_event_supported(1, 0xe9));
    CHECK(!memlat_common_event_supported(0, 0x4005));
    CHECK(!memlat_common_event_supported(0, 0));
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(cpudata[0].common_evs[STALL_IDX].pevent != NULL);
    CHECK(cpudata[1].common_evs[STALL_IDX].pevent == NULL);
    tick(); CHECK(!stats[0][0].sample_valid);
    tick(); CHECK(stats[0][0].sample_valid && stats[0][1].sample_valid);
    CHECK(stats[0][0].stall_valid && !stats[0][1].stall_valid);
    CHECK(stats[0][0].stall_pct == 40);
    CHECK(stats[0][0].wb_valid && stats[0][0].wb_pct == 0);
    CHECK(m->hw.new_sample);
    get_cnt(&m->hw);
    CHECK(!m->hw.new_sample); /* devfreq re-evaluation cannot refresh TITAN */
    m->wb_ev[0].pevent->total += 600;
    tick(); CHECK(stats[0][0].wb_valid && stats[0][0].wb_pct == 60);
    cpudata[0].common_evs[CYC_IDX].pevent->total -= 20000000;
    tick(); CHECK(!stats[0][0].stall_valid && !stats[0][0].stall_pct);
    m->access_ev[0].pevent->total -= 1000;
    tick(); CHECK(!stats[0][0].wb_valid);
    stall_delta = 0; tick();
    CHECK(stats[0][0].stall_valid && stats[0][0].stall_pct == 0);
    close_fixture();

    fixture(); m->access_ev = m->wb_ev = NULL; m->access_ev_id = 0;
    CHECK(start_hwmon(&m->hw) == 0); tick(); tick();
    CHECK(stats[0][0].sample_valid && !stats[0][0].wb_valid);
    close_fixture(); /* A lone qcom,wb-ev is not a measurable ratio. */

    /* Missing optional DTS properties: base telemetry survives. */
    fixture();
    group.common_ev_ids[STALL_IDX] = 0;
    m->access_ev_id = m->wb_ev_id = 0;
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(live == 6); /* inst, cycles, miss on two CPUs */
    tick(); tick();
    CHECK(stats[0][0].sample_valid);
    CHECK(!stats[0][0].stall_valid && !stats[0][0].wb_valid);
    close_fixture();

    /* Kona v2 must never send LLCC config 0x1000 to raw Arm dispatch. */
    fixture(); m->miss_ev_id = QCOM_LLCC_MISS_EVENT; limit = 4;
    CHECK(start_hwmon(&m->hw) == -EPROBE_DEFER && !live);
    llcc_type = 17; /* arbitrary dynamic perf ID */
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(m->miss_ev[1].pevent->attr.type == llcc_type);
    CHECK(cpudata[0].common_evs[STALL_IDX].pevent->attr.type == PERF_TYPE_RAW);
    CHECK(slots[0] == 4 && slots[1] == 4);
    tick(); tick();
    CHECK(stats[0][1].sample_valid && stats[0][1].stall_valid && stats[0][1].wb_valid);
    close_fixture();

    /* Other Kona consumers retain the previous no-stall behavior. */
    fixture(); m->hw.use_stall = false;
    m->access_ev_id = m->wb_ev_id = 0;
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(!cpudata[0].common_evs[STALL_IDX].shared);
    tick(); tick();
    CHECK(stats[0][0].sample_valid && !stats[0][0].stall_valid);
    CHECK(start_hwmon(&monitors[1].hw) == 0);
    CHECK(cpudata[0].common_evs[STALL_IDX].shared != NULL);
    stop_hwmon(&monitors[1].hw);
    CHECK(!cpudata[0].common_evs[STALL_IDX].shared);
    close_fixture();

    /* Unsupported optional event must not roll back the base monitor. */
    fixture(); fail_id = 0x24;
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(!cpudata[0].common_evs[STALL_IDX].shared);
    tick(); tick(); CHECK(stats[0][0].sample_valid);
    close_fixture();

    /* Unsafe vendor perf sharing is rejected without touching its filters. */
    fixture(); mismatch_id = 0x24;
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(!cpudata[0].common_evs[STALL_IDX].shared);
    tick(); tick(); CHECK(stats[0][0].sample_valid);
    close_fixture();

    /* Pinned allocation ERROR and partial access/WB pair rollback. */
    fixture(); error_id = 0x18;
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(!m->wb_ev[0].shared && !m->access_ev[0].shared);
    CHECK(live == 8); /* no stranded access or failed writeback handles */
    CHECK(group.allocation_failures == 2);
    error_id = 0;
    mutex_lock(&group.mons_lock);
    retry_optional_events(&group);
    CHECK(!m->wb_ev[0].shared); /* bounded retry */
    jiffies = group.retry_after;
    retry_optional_events(&group);
    mutex_unlock(&group.mons_lock);
    CHECK(m->wb_ev[0].shared && m->access_ev[0].shared);
    tick(); tick(); CHECK(stats[0][0].wb_valid);
    m->access_ev[0].pevent->state = PERF_EVENT_STATE_ERROR;
    tick();
    CHECK(!m->wb_ev[0].shared && !m->access_ev[0].shared);
    CHECK(!stats[0][0].wb_valid && stats[0][0].sample_valid);
    CHECK(m->hw.pmu_failures == 3);
    cpudata[0].common_evs[STALL_IDX].pevent->state = PERF_EVENT_STATE_ERROR;
    tick();
    CHECK(!stats[0][0].stall_valid && stats[0][0].sample_valid);
    CHECK(!cpudata[0].common_evs[STALL_IDX].shared);
    close_fixture();
    fixture(); limit = 2;
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(!cpudata[0].common_evs[STALL_IDX].shared);
    CHECK(!m->wb_ev[0].shared && !m->access_ev[0].shared);
    tick(); tick(); CHECK(stats[0][0].sample_valid);
    close_fixture();

    /* A new required event evicts optional users before allocation. */
    fixture(); limit = 3;
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(cpudata[0].common_evs[STALL_IDX].shared != NULL);
    CHECK(start_hwmon(&monitors[1].hw) == 0);
    CHECK(monitors[1].is_active && group.num_active_mons == 2);
    CHECK(monitors[1].miss_ev[0].pevent->state == PERF_EVENT_STATE_ACTIVE);
    CHECK(!cpudata[0].common_evs[STALL_IDX].shared);
    stop_hwmon(&monitors[1].hw);
    mutex_lock(&group.mons_lock);
    retry_optional_events(&group);
    mutex_unlock(&group.mons_lock);
    CHECK(cpudata[0].common_evs[STALL_IDX].shared != NULL);
    close_fixture();

    /* Failed required init unwinds only the new monitor and restores old. */
    fixture(); CHECK(start_hwmon(&m->hw) == 0);
    fail_id = 0x17;
    CHECK(start_hwmon(&monitors[1].hw) == -EOPNOTSUPP);
    CHECK(m->is_active && !monitors[1].is_active);
    CHECK(group.num_active_mons == 1);
    CHECK(cpudata[0].common_evs[STALL_IDX].shared != NULL);
    close_fixture();
    fixture(); fail_id = 8;
    CHECK(start_hwmon(&m->hw) == -EOPNOTSUPP);
    CHECK(!m->is_active && !group.num_active_mons && !live);
    close_fixture();
    fixture(); fail_id = 0x2a; fail_cpu = 1;
    CHECK(start_hwmon(&m->hw) == -EOPNOTSUPP);
    CHECK(!m->is_active && !group.num_active_mons && !live);
    close_fixture(); /* CPU0 counters allocated before CPU1 failure unwind. */
    fixture(); error_id = 8;
    CHECK(start_hwmon(&m->hw) == -EBUSY);
    CHECK(!m->is_active && !group.num_active_mons && !live);
    close_fixture(); /* A required pinned ERROR is not successful startup. */

    /* Real set_event sharing: independent baseline, one physical read. */
    fixture(); CHECK(start_hwmon(&m->hw) == 0);
    n = live;
    mutex_lock(&group.mons_lock);
    CHECK(set_event(&group, &copy, 0, 8, &attr) == 0);
    CHECK(copy.pevent == cpudata[0].common_evs[INST_IDX].pevent);
    CHECK(live == n);
    copy.shared->sample_cached = false;
    n = reads;
    read_event(&group, &copy);
    read_event(&group, &cpudata[0].common_evs[INST_IDX]);
    CHECK(reads == n + 1);
    delete_event(&group, &copy);
    mutex_unlock(&group.mons_lock);
    CHECK(cpudata[0].common_evs[INST_IDX].pevent != NULL);
    close_fixture();

    /* Hardware 32-bit wrap is extended by perf; cumulative reset is not. */
    fixture(); CHECK(start_hwmon(&m->hw) == 0); tick(); tick();
    {
        struct event_data *e = &cpudata[0].common_evs[INST_IDX];
        struct perf_event *p = e->pevent;
        mutex_lock(&group.mons_lock);
        reset_event_baseline(e);
        p->total = UINT32_MAX - 5ULL;
        e->shared->sample_cached = false; read_event(&group, e);
        CHECK(!e->valid);
        p->total += 20; p->enabled += 10; p->running += 10;
        e->shared->sample_cached = false; read_event(&group, e);
        CHECK(e->valid && e->last_delta == 20);
        p->total = 3;
        e->shared->sample_cached = false; read_event(&group, e);
        CHECK(!e->valid && !e->last_delta);
        p->total += 10; p->enabled += 10; p->running += 5;
        e->shared->sample_cached = false; read_event(&group, e);
        CHECK(!e->valid && !e->last_delta); /* no multiplex extrapolation */
        p->state = PERF_EVENT_STATE_ERROR;
        e->shared->sample_cached = false; read_event(&group, e);
        CHECK(!e->valid && !e->baseline_valid);
        mutex_unlock(&group.mons_lock);
    }
    close_fixture();

    /* Offline/online: existing handles survive; first sample re-baselines. */
    fixture(); CHECK(start_hwmon(&m->hw) == 0); tick(); tick();
    online.bits &= ~2UL; tick();
    CHECK(!stats[0][1].sample_valid && !stats[0][1].stall_valid);
    online.bits |= 2; tick(); CHECK(!stats[0][1].sample_valid);
    tick(); CHECK(stats[0][1].sample_valid);
    close_fixture();

    /* Start while offline: retry optional counters on existing work only. */
    fixture(); online.bits &= ~2UL;
    CHECK(start_hwmon(&m->hw) == 0);
    CHECK(group.optional_retry.bits & 2);
    CHECK(!cpudata[1].common_evs[STALL_IDX].shared);
    online.bits |= 2;
    mutex_lock(&group.mons_lock);
    retry_optional_events(&group);
    mutex_unlock(&group.mons_lock);
    CHECK(!(group.optional_retry.bits & 2));
    CHECK(cpudata[1].common_evs[STALL_IDX].shared != NULL);
    close_fixture();

    /* Suspend/resume reset, freezer gap, stale snapshot, polling pause. */
    fixture(); CHECK(start_hwmon(&m->hw) == 0); tick(); tick();
    reset_hwmon(&m->hw); get_cnt(&m->hw);
    CHECK(!stats[0][0].sample_valid);
    tick(); CHECK(!stats[0][0].sample_valid);
    tick(); CHECK(stats[0][0].sample_valid);
    fake_us += 5000000; tick(); CHECK(!stats[0][0].sample_valid);
    tick(); CHECK(stats[0][0].sample_valid);
    jiffies = m->snapshot_valid_until; get_cnt(&m->hw);
    CHECK(!stats[0][0].sample_valid && !stats[0][0].stall_valid &&
          !stats[0][0].wb_valid);
    request_update_ms(&m->hw, 0); CHECK(!scheduled);
    request_update_ms(&m->hw, 20); CHECK(scheduled == 20);
    tick(); CHECK(!stats[0][0].sample_valid);
    tick(); CHECK(stats[0][0].sample_valid);
    stop_hwmon(&m->hw);
    CHECK(!m->snapshot_valid && !live);
    CHECK(start_hwmon(&m->hw) == 0);
    tick(); CHECK(!stats[0][0].sample_valid);
    tick(); CHECK(stats[0][0].sample_valid);
    close_fixture();
    /* Real snapshot -> governor -> trace payload. Exercise resume and
     * stop ordering with the hardware callback lock assertions enabled. */
    for (unsigned int big = 0; big < 2; big++) {
        struct core_dev_map map[] = { { 1000, 2000 }, { 0, 0 } };
        struct memlat_node node = {
            .hw = &m->hw, .ratio_ceil = 10, .boost_pct = 60,
            .boost_stall_floor = 16, .wb_pct_thres = 100,
            .pressure_stall_floor = 14, .pressure_wb_floor = 14,
            .mon_started = true,
        };
        fixture();
        group.common_ev_ids[STALL_IDX] = big ? 0x24 : 0xe9;
        dfs[0].data = &node;
        m->hw.stall_is_backend = big;
        m->hw.should_ignore_df_monitor = true;
        m->hw.reset_hwmon = reset_hwmon;
        m->hw.stop_hwmon = stop_hwmon;
        m->hw.get_cnt = get_cnt;
        m->hw.freq_map = map;
        measurements = updates = 0;
        CHECK(!start_hwmon(&m->hw));
        tick(); CHECK(!(masks[0] & MEMLAT_SAMPLE_VALID));
        tick(); CHECK(masks[0] == (big ? 0xf : 0x7));
        CHECK(dfs[0].previous_freq > 2000 && measurements == 4 && updates == 1);
        CHECK(node.stall_valid == 2 && node.stall_invalid == 2);
        CHECK(node.wb_valid == 2 && node.wb_invalid == 2);
        update_devfreq(&dfs[0]);
        CHECK(measurements == 4 && updates == 1);
        for (unsigned int i = 0; i < 2; i++)
            m->miss_ev[i].pevent->total -= 499999;
        tick();
        CHECK(big ? dfs[0].previous_freq == 0 : dfs[0].previous_freq > 2000);
        tick();
        CHECK(!gov_suspend(&dfs[0]) && !node.mon_started && !m->snapshot_valid);
        CHECK(masks[0] == MEMLAT_RESET && masks[1] == MEMLAT_RESET);
        CHECK(!gov_resume(&dfs[0]) && node.mon_started && !dfs[0].stop_polling);
        tick(); CHECK(!(masks[0] & MEMLAT_SAMPLE_VALID));
        tick(); CHECK(masks[0] & MEMLAT_STALL_VALID);
        stop_monitor(&dfs[0]);
        CHECK(masks[0] == MEMLAT_RESET && !live);
        close_fixture();
    }
    printf("memlat: %u checks PASS (perf/clock/hotplug model, not hardware)\n", checks);
    return 0;
}
"""


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    driver = (ROOT / "drivers/devfreq/arm-memlat-mon.c").read_text()
    gov = (ROOT / "drivers/devfreq/governor_memlat.c").read_text()
    flags = (ROOT / "include/linux/memlat.h").read_text()
    constants = "\n".join(re.findall(r"^#define MEMLAT_INVALID_.*", gov, re.M))
    llcc = (ROOT / "include/linux/soc/qcom/llcc-pmu.h").read_text()
    constants += "\n" + re.search(r"^#define QCOM_LLCC_MISS_EVENT.*", llcc, re.M)[0]
    header = (ROOT / "drivers/devfreq/governor_memlat.h").read_text()
    khdr = (ROOT / "include/linux/kernel.h").read_text()
    bodies = [extract_function(driver, name) for name in FUNCTIONS]
    bodies += [extract_function(gov, name) for name in GOV_FUNCTIONS]
    structs = [
        extract_struct(header, name)
        for name in ("dev_stats", "core_dev_map", "memlat_hwmon")
    ] + [
        extract_struct(driver, name)
        for name in ("memlat_shared_event", "event_data", "cpu_data",
                     "memlat_mon", "memlat_cpu_grp", "memlat_event_check")
    ]
    structs.append(extract_struct(gov, "memlat_node"))
    enums = extract_enum(driver, "common_ev_idx")
    prototypes = [body[:body.index("{")].rstrip() + ";" for body in bodies]
    source = "\n\n".join([constants, PRE, flags, extract_mult_frac(khdr), enums] + structs +
                         [POST] + prototypes + bodies + [TESTS])
    target = OUT / "memlat-current-source.c"
    target.write_text(source)
    manifest = {
        name: hashlib.sha256(body.encode()).hexdigest()
        for name, body in zip(FUNCTIONS + GOV_FUNCTIONS, bodies)
    }
    (OUT / "memlat-functions.json").write_text(json.dumps(manifest, indent=2) + "\n")
    binary = OUT / ("memlat-tests-" + str(os.getpid()))
    subprocess.run([os.environ.get("CC", "gcc"), "-std=gnu11", "-O1",
                    "-g", "-Wall", "-Werror", "-fsanitize=address,undefined",
                    str(target), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
    print(f"Extracted and executed {len(bodies)} current driver functions.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
