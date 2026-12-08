// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018-2020, The Linux Foundation. All rights reserved.
 */ 
 
#include <linux/bitfield.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/pm_opp.h>
#include <linux/energy_model.h>
#include <linux/sched.h>
#include <linux/cpu_cooling.h>

#define CREATE_TRACE_POINTS
#include <trace/events/dcvsh.h>

#define LUT_MAX_ENTRIES			40U
#define CORE_COUNT_VAL(val)		(((val) & (GENMASK(18, 16))) >> 16)
#define LUT_ROW_SIZE			32
#define CLK_HW_DIV			2
#define GT_IRQ_STATUS			BIT(2)
#define MAX_FN_SIZE			20
#define LIMITS_POLLING_DELAY_MS		10
#define DEFAULT_HW_UP_RATE_LIMIT_US	0
#define DEFAULT_HW_DOWN_RATE_LIMIT_US	2000
#define DEFAULT_TRANSITION_HYST_KHZ	19200

#define CYCLE_CNTR_OFFSET(c, m, acc_count)				\
			(acc_count ? ((c - cpumask_first(m) + 1) * 4) : 0)

enum {
	CPUFREQ_HW_LOW_TEMP_LEVEL,
	CPUFREQ_HW_HIGH_TEMP_LEVEL,
};

enum {
	REG_ENABLE,
	REG_FREQ_LUT_TABLE,
	REG_VOLT_LUT_TABLE,
	REG_PERF_STATE,
	REG_CYCLE_CNTR,
	REG_DOMAIN_STATE,
	REG_INTR_EN,
	REG_INTR_CLR,
	REG_INTR_STATUS,

	REG_ARRAY_SIZE,
};

static unsigned int lut_row_size = LUT_ROW_SIZE;
static unsigned int lut_max_entries = LUT_MAX_ENTRIES;
static bool accumulative_counter;

struct skipped_freq {
	bool skip;
	u32 freq;
	u32 cc;
	u32 prev_index;
	u32 prev_freq;
	u32 prev_cc;
	u32 high_temp_index;
	u32 low_temp_index;
	u32 final_index;
	spinlock_t lock;
};

struct cpufreq_qcom {
	struct cpufreq_frequency_table *table;
	u32 *freqs;
	u32 *voltages;
	void __iomem *reg_bases[REG_ARRAY_SIZE];
	cpumask_t related_cpus;
	unsigned int max_cores;
	unsigned int lut_max_entries;
	unsigned long xo_rate;
	unsigned long cpu_hw_rate;
	unsigned long dcvsh_freq_limit;
	struct delayed_work freq_poll_work;
	struct mutex dcvsh_lock;
	struct device_attribute freq_limit_attr;
	struct skipped_freq skip_data;
	int dcvsh_irq;
	char dcvsh_irq_name[MAX_FN_SIZE];
	bool is_irq_enabled;
	bool is_irq_requested;
	bool is_irq_started;
	bool has_hw_freq_status;
	u32 up_rate_limit_us;
	u32 down_rate_limit_us;
	u32 transition_hyst_khz;
	u32 max_frequency_khz;
	u64 last_freq_update_ns;
	u32 last_scale_freq;
	u32 last_scale_max_freq;
	u32 last_index;
	u32 blocked_up_transitions;
	u32 blocked_down_transitions;
	u32 filtered_hyst_transitions;
	spinlock_t transition_lock;
};

struct cpufreq_counter {
	u64 total_cycle_counter;
	u32 prev_cycle_counter;
	spinlock_t lock;
};

struct cpufreq_cooling_cdev {
	int cpu_id;
	bool cpu_cooling_state;
	struct thermal_cooling_device *cdev;
	struct device_node *np;
};

static const u16 cpufreq_qcom_std_offsets[REG_ARRAY_SIZE] = {
	[REG_ENABLE]		= 0x0,
	[REG_FREQ_LUT_TABLE]	= 0x110,
	[REG_VOLT_LUT_TABLE]	= 0x114,
	[REG_PERF_STATE]	= 0x920,
	[REG_CYCLE_CNTR]	= 0x9c0,
};

static const u16 cpufreq_qcom_epss_std_offsets[REG_ARRAY_SIZE] = {
	[REG_ENABLE]		= 0x0,
	[REG_FREQ_LUT_TABLE]	= 0x100,
	[REG_VOLT_LUT_TABLE]	= 0x200,
	[REG_PERF_STATE]	= 0x320,
	[REG_CYCLE_CNTR]	= 0x3c4,
	[REG_DOMAIN_STATE]	= 0x020,
	[REG_INTR_EN]		= 0x304,
	[REG_INTR_CLR]		= 0x308,
	[REG_INTR_STATUS]	= 0x30C,
};

static struct cpufreq_counter qcom_cpufreq_counter[NR_CPUS];
static struct cpufreq_qcom *qcom_freq_domain_map[NR_CPUS];
static unsigned int hw_up_rate_limit_us = DEFAULT_HW_UP_RATE_LIMIT_US;
static unsigned int hw_down_rate_limit_us = DEFAULT_HW_DOWN_RATE_LIMIT_US;
static unsigned int hw_transition_hyst_khz = DEFAULT_TRANSITION_HYST_KHZ;

module_param_named(hw_up_rate_limit_us, hw_up_rate_limit_us, uint, 0644);
MODULE_PARM_DESC(hw_up_rate_limit_us,
		 "Driver-level minimum time between upward perf-state updates");

module_param_named(hw_down_rate_limit_us, hw_down_rate_limit_us, uint, 0644);
MODULE_PARM_DESC(hw_down_rate_limit_us,
		 "Driver-level minimum time between downward perf-state updates");

module_param_named(hw_transition_hyst_khz, hw_transition_hyst_khz, uint, 0644);
MODULE_PARM_DESC(hw_transition_hyst_khz,
		 "Ignore target changes smaller than this kHz delta");

static unsigned int qcom_cpufreq_hw_get(unsigned int cpu);

static ssize_t dcvsh_freq_limit_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct cpufreq_qcom *c = container_of(attr, struct cpufreq_qcom,
						freq_limit_attr);
	return snprintf(buf, PAGE_SIZE, "%lu\n",
			READ_ONCE(c->dcvsh_freq_limit));
}

static unsigned long
qcom_cpufreq_hw_requested_rate(struct cpufreq_qcom *c);

static unsigned long limits_mitigation_notify(struct cpufreq_qcom *c,
					bool limit,
					unsigned long *requested_rate)
{
	struct cpufreq_policy *policy;
	u32 cpu;
	unsigned long freq, flags;

	if (limit) {
		spin_lock_irqsave(&c->transition_lock, flags);
		if (requested_rate)
			*requested_rate = qcom_cpufreq_hw_requested_rate(c);

		freq = readl_relaxed(c->reg_bases[REG_DOMAIN_STATE]) &
				GENMASK(7, 0);
		spin_unlock_irqrestore(&c->transition_lock, flags);
		freq = DIV_ROUND_CLOSEST_ULL(freq * c->xo_rate, 1000);
		/* Preserve the previous limit on invalid readback. */
		if (!freq)
			return 0;
	} else {
		cpu = cpumask_first(&c->related_cpus);
		policy = cpufreq_cpu_get_raw(cpu);
		if (!policy)
			return 0;

		freq = READ_ONCE(policy->cpuinfo.max_freq);
		if (!freq)
			return 0;
	}

	sched_update_cpu_freq_min_max(&c->related_cpus, 0, freq);
	trace_dcvsh_freq(cpumask_first(&c->related_cpus), freq);
	WRITE_ONCE(c->dcvsh_freq_limit, freq);

	return freq;
}

/* Read the software vote independently of the attained rate. */
static unsigned long qcom_cpufreq_hw_requested_rate(struct cpufreq_qcom *c)
{
	u32 index;

	if (!c->freqs || !c->lut_max_entries)
		return 0;

	index = readl_relaxed(c->reg_bases[REG_PERF_STATE]);
	if (index >= c->lut_max_entries)
		return 0;

	return c->freqs[index];
}

static void limits_dcvsh_poll(struct work_struct *work)
{
	struct cpufreq_qcom *c = container_of(work, struct cpufreq_qcom,
						freq_poll_work.work);
	unsigned long freq_limit, dcvsh_freq;
	u32 regval;

	mutex_lock(&c->dcvsh_lock);

	freq_limit = limits_mitigation_notify(c, true, &dcvsh_freq);

	if (!freq_limit || !dcvsh_freq || freq_limit != dcvsh_freq) {
		mod_delayed_work(system_highpri_wq, &c->freq_poll_work,
				msecs_to_jiffies(LIMITS_POLLING_DELAY_MS));
	} else {
		/* Update scheduler before re-enabling the IRQ. */
		if (!limits_mitigation_notify(c, false, NULL)) {
			mod_delayed_work(system_highpri_wq,
					 &c->freq_poll_work,
					 msecs_to_jiffies(LIMITS_POLLING_DELAY_MS));
			goto out;
		}

		regval = readl_relaxed(c->reg_bases[REG_INTR_CLR]);
		regval |= GT_IRQ_STATUS;
		writel_relaxed(regval, c->reg_bases[REG_INTR_CLR]);

		c->is_irq_enabled = true;
		enable_irq(c->dcvsh_irq);
	}

out:
	mutex_unlock(&c->dcvsh_lock);
}

static bool dcvsh_core_count_change(struct cpufreq_qcom *c)
{
	bool ret = false;
	unsigned long freq, flags;
	u32 index, regval;

	spin_lock_irqsave(&c->skip_data.lock, flags);
	index = readl_relaxed(c->reg_bases[REG_PERF_STATE]);

	freq = readl_relaxed(c->reg_bases[REG_DOMAIN_STATE]) & GENMASK(7, 0);
	freq = DIV_ROUND_CLOSEST_ULL(freq * c->xo_rate, 1000);

	if ((index == c->skip_data.final_index) &&
			(freq == c->skip_data.prev_freq)) {
		regval = readl_relaxed(c->reg_bases[REG_INTR_CLR]);
		regval |= GT_IRQ_STATUS;
		writel_relaxed(regval, c->reg_bases[REG_INTR_CLR]);
		pr_debug("core count change index IRQ received\n");
		ret = true;
	}

	spin_unlock_irqrestore(&c->skip_data.lock, flags);

	return ret;
}

static irqreturn_t dcvsh_handle_isr(int irq, void *data)
{
	struct cpufreq_qcom *c = data;
	u32 regval;

	regval = readl_relaxed(c->reg_bases[REG_INTR_STATUS]);
	if (!(regval & GT_IRQ_STATUS))
		return IRQ_HANDLED;

	mutex_lock(&c->dcvsh_lock);

	if (c->is_irq_enabled) {
		if (c->skip_data.skip && dcvsh_core_count_change(c))
			goto done;

		c->is_irq_enabled = false;
		disable_irq_nosync(c->dcvsh_irq);
		limits_mitigation_notify(c, true, NULL);
		mod_delayed_work(system_highpri_wq, &c->freq_poll_work,
				msecs_to_jiffies(LIMITS_POLLING_DELAY_MS));

	}
done:
	mutex_unlock(&c->dcvsh_lock);

	return IRQ_HANDLED;
}

static u64 qcom_cpufreq_get_cpu_cycle_counter(int cpu)
{
	struct cpufreq_counter *cpu_counter;
	struct cpufreq_qcom *cpu_domain;
	u64 cycle_counter_ret;
	unsigned long flags;
	u16 offset;
	u32 val;

	if (cpu < 0 || cpu >= nr_cpu_ids || !cpu_possible(cpu))
		return 0;

	cpu_domain = READ_ONCE(qcom_freq_domain_map[cpu]);
	if (!cpu_domain)
		return 0;

	cpu_counter = &qcom_cpufreq_counter[cpu];
	spin_lock_irqsave(&cpu_counter->lock, flags);

	offset = CYCLE_CNTR_OFFSET(cpu, &cpu_domain->related_cpus,
					accumulative_counter);
	val = readl_relaxed_no_log(cpu_domain->reg_bases[REG_CYCLE_CNTR] +
				   offset);

	/* Unsigned subtraction handles a 32-bit counter wrap. */
	cpu_counter->total_cycle_counter +=
		(u32)(val - cpu_counter->prev_cycle_counter);
	cpu_counter->prev_cycle_counter = val;
	cycle_counter_ret = cpu_counter->total_cycle_counter;
	spin_unlock_irqrestore(&cpu_counter->lock, flags);

	return cycle_counter_ret;
}

static unsigned int qcom_cpufreq_hw_get_actual_rate(struct cpufreq_qcom *c)
{
	unsigned long freq;

	if (!c->has_hw_freq_status)
		return 0;

	freq = readl_relaxed(c->reg_bases[REG_DOMAIN_STATE]) & GENMASK(7, 0);
	if (!freq)
		return 0;

	return DIV_ROUND_CLOSEST_ULL(freq * c->xo_rate, 1000);
}

static inline unsigned int
qcom_cpufreq_hw_resolve_rate(struct cpufreq_policy *policy, unsigned int index)
{
	struct cpufreq_qcom *c = policy->driver_data;
	unsigned int actual_freq;

	actual_freq = qcom_cpufreq_hw_get_actual_rate(c);
	if (actual_freq)
		return actual_freq;

	/* A hardware thermal alias may be invalid in the Linux table. */
	return c->freqs[index];
}

static bool qcom_cpufreq_hw_within_hysteresis(struct cpufreq_qcom *c,
					      unsigned int from_freq,
					      unsigned int to_freq)
{
	u32 diff;

	if (!c->transition_hyst_khz)
		return false;

	diff = (from_freq > to_freq) ? (from_freq - to_freq) :
				       (to_freq - from_freq);

	return diff <= c->transition_hyst_khz;
}

static bool qcom_cpufreq_hw_rate_limited(struct cpufreq_qcom *c,
					 unsigned int curr_index,
					 unsigned int target_index,
					 u64 now)
{
	u64 delta_ns;
	u32 limit_us;

	if (c->last_index != curr_index || !c->last_freq_update_ns)
		return false;

	if (target_index > curr_index)
		limit_us = c->up_rate_limit_us;
	else if (target_index < curr_index)
		limit_us = c->down_rate_limit_us;
	else
		return false;

	if (!limit_us)
		return false;

	if (now < c->last_freq_update_ns)
		return false;

	delta_ns = now - c->last_freq_update_ns;
	return delta_ns < ((u64)limit_us * NSEC_PER_USEC);
}

static int
qcom_cpufreq_hw_set_index(struct cpufreq_policy *policy,
			  unsigned int index, bool *accepted,
			  unsigned int *resolved_freq,
			  int thermal_state)
{
	struct cpufreq_qcom *c = policy->driver_data;
	unsigned int actual_freq, curr_freq, curr_index, programmed_index;
	unsigned int max_freq;
	unsigned long flags;
	u64 now;
	bool filtered = false;
	bool allow_filter = accepted != NULL;
	bool thermal_switch;
	bool enforce_limits;
	int ret = 0;

	if (!c || !policy->freq_table || !c->freqs ||
	    !c->lut_max_entries)
		return -EINVAL;

	if (index >= c->lut_max_entries)
		return -EINVAL;

	/*
	 * Thermal aliases are hardware LUT entries and need not
	 * be independently selectable through the cpufreq table.
	 */
	if (thermal_state < 0 &&
	    (policy->freq_table[index].frequency == CPUFREQ_ENTRY_INVALID ||
	     policy->freq_table[index].frequency == CPUFREQ_TABLE_END))
		return -EINVAL;

	/*
	 * Serialize sampling, thermal row selection, hardware programming
	 * and frequency accounting against concurrent transition requests.
	 */
	spin_lock_irqsave(&c->transition_lock, flags);
	spin_lock(&c->skip_data.lock);

	curr_index = readl_relaxed(c->reg_bases[REG_PERF_STATE]);
	if (curr_index >= c->lut_max_entries) {
		ret = -EIO;
		goto unlock;
	}
	if (thermal_state >= 0) {
		if (!c->skip_data.skip ||
		    thermal_state > CPUFREQ_HW_HIGH_TEMP_LEVEL ||
		    c->skip_data.high_temp_index >= c->lut_max_entries ||
		    c->skip_data.low_temp_index >= c->lut_max_entries ||
		    index != c->skip_data.high_temp_index) {
			ret = -EINVAL;
			goto unlock;
		}

		c->skip_data.final_index =
			thermal_state == CPUFREQ_HW_HIGH_TEMP_LEVEL ?
			c->skip_data.high_temp_index :
			c->skip_data.low_temp_index;

		/*
		 * Change the thermal alias only when that operating
		 * point is currently requested by the governor.
		 */
		if (curr_index != c->skip_data.high_temp_index &&
		    curr_index != c->skip_data.low_temp_index)
			goto unlock;
	}

	curr_freq = qcom_cpufreq_hw_resolve_rate(policy, curr_index);
	actual_freq = curr_freq;

	if (c->skip_data.skip && index == c->skip_data.high_temp_index)
		programmed_index = c->skip_data.final_index;
	else
		programmed_index = policy->freq_table[index].driver_data;

	if (programmed_index >= c->lut_max_entries) {
		ret = -EINVAL;
		goto unlock;
	}

	thermal_switch = c->skip_data.skip &&
		index == c->skip_data.high_temp_index &&
		(curr_index == c->skip_data.high_temp_index ||
		 curr_index == c->skip_data.low_temp_index);

	/*
	 * Policy limits take precedence over optional transition
	 * filtering. Compare programmed rates, not attained rates.
	 */
	enforce_limits =
		(c->freqs[curr_index] < READ_ONCE(policy->min) ||
		 c->freqs[curr_index] > READ_ONCE(policy->max)) &&
		c->freqs[programmed_index] >= READ_ONCE(policy->min) &&
		c->freqs[programmed_index] <= READ_ONCE(policy->max);

	if (programmed_index == curr_index)
		goto update_scale;

	/* Only fast-switch callers can retry filtered requests. */
	if (allow_filter && !thermal_switch && !enforce_limits &&
	    qcom_cpufreq_hw_within_hysteresis(c, c->freqs[curr_index],
					      policy->freq_table[index].frequency)) {
		c->filtered_hyst_transitions++;
		filtered = true;
		goto update_scale;
	}

	now = ktime_get_ns();

	if (allow_filter && !thermal_switch && !enforce_limits &&
	    qcom_cpufreq_hw_rate_limited(c, curr_index,
					programmed_index, now)) {
		if (programmed_index > curr_index)
			c->blocked_up_transitions++;
		else
			c->blocked_down_transitions++;

		filtered = true;
		goto update_scale;
	}

	writel_relaxed(programmed_index, c->reg_bases[REG_PERF_STATE]);

	c->last_freq_update_ns = now;
	c->last_index = programmed_index;

	actual_freq = qcom_cpufreq_hw_get_actual_rate(c);
	if (!actual_freq) {
		u32 readback;

		readback = readl_relaxed(c->reg_bases[REG_PERF_STATE]);
		if (readback < c->lut_max_entries)
			actual_freq = c->freqs[readback];
	}
	if (!actual_freq)
		actual_freq = curr_freq;

update_scale:
	max_freq = READ_ONCE(policy->cpuinfo.max_freq);

	if (actual_freq && max_freq &&
	    (c->last_scale_freq != actual_freq ||
	     c->last_scale_max_freq != max_freq)) {
		arch_set_freq_scale(policy->related_cpus, actual_freq,
				    max_freq);
		c->last_scale_freq = actual_freq;
		c->last_scale_max_freq = max_freq;
	}

	if (accepted)
		*accepted = !filtered;

	/* Report the accepted LUT request, not asynchronous status. */
	if (resolved_freq)
		*resolved_freq = filtered ? 0 : c->freqs[programmed_index];

unlock:
	spin_unlock(&c->skip_data.lock);
	spin_unlock_irqrestore(&c->transition_lock, flags);

	return ret;
}

static int
qcom_cpufreq_hw_target_index(struct cpufreq_policy *policy,
			     unsigned int index)
{
	/* Preserve the slow-path and thermal callers' existing return contract. */
	return qcom_cpufreq_hw_set_index(policy, index, NULL, NULL, -1);
}

static unsigned int qcom_cpufreq_hw_get(unsigned int cpu)
{
	struct cpufreq_qcom *c;
	struct cpufreq_policy *policy;
	unsigned int actual_freq, index;

	policy = cpufreq_cpu_get_raw(cpu);
	if (!policy)
		return 0;

	c = policy->driver_data;
	if (!c || !c->freqs || !c->lut_max_entries)
		return 0;

	actual_freq = qcom_cpufreq_hw_get_actual_rate(c);
	if (actual_freq)
		return actual_freq;

	index = readl_relaxed(c->reg_bases[REG_PERF_STATE]);
	if (index >= c->lut_max_entries)
		return 0;

	/* A hardware thermal alias may be invalid in the Linux table. */
	return c->freqs[index];
}

static unsigned int
qcom_cpufreq_hw_fast_switch(struct cpufreq_policy *policy,
			    unsigned int target_freq)
{
	int index;
	unsigned int resolved_freq;
	bool accepted;

	/*
	 * Resolve the current target rather than trusting a cached
	 * index that may predate a policy limit change.
	 */
	index = cpufreq_frequency_table_target(policy, target_freq,
					      CPUFREQ_RELATION_L);
	if (index < 0)
		return 0;

	if (qcom_cpufreq_hw_set_index(policy, index, &accepted,
				      &resolved_freq, -1) || !accepted)
		return 0;

	/* Return the accepted hardware LUT frequency. */
	return resolved_freq;
}

static int qcom_cpufreq_hw_cpu_init(struct cpufreq_policy *policy)
{
	struct em_data_callback em_cb = EM_DATA_CB(of_dev_pm_opp_get_cpu_power);
	struct cpufreq_qcom *c;
	struct device *cpu_dev;
	int ret;

	cpu_dev = get_cpu_device(policy->cpu);
	if (!cpu_dev) {
		pr_err("%s: failed to get cpu%d device\n", __func__,
				policy->cpu);
		return -ENODEV;
	}

	c = qcom_freq_domain_map[policy->cpu];
	if (!c) {
		pr_err("No scaling support for CPU%d\n", policy->cpu);
		return -ENODEV;
	}

	cpumask_copy(policy->cpus, &c->related_cpus);

	ret = dev_pm_opp_get_opp_count(cpu_dev);
	if (ret <= 0)
		dev_err(cpu_dev, "OPP table is not ready\n");

	policy->fast_switch_possible = true;
	policy->freq_table = c->table;
	policy->driver_data = c;
	policy->dvfs_possible_from_any_cpu = true;

	if (ret > 0)
		em_register_perf_domain(policy->cpus, ret, &em_cb);

	if (c->dcvsh_irq > 0 && !c->is_irq_requested) {
		snprintf(c->dcvsh_irq_name, sizeof(c->dcvsh_irq_name),
					"dcvsh-irq-%d", policy->cpu);
		/* Defer mitigation until the policy is fully initialized. */
		c->is_irq_enabled = false;
		WRITE_ONCE(c->dcvsh_freq_limit, U32_MAX);
		irq_set_status_flags(c->dcvsh_irq, IRQ_NOAUTOEN);
		ret = devm_request_threaded_irq(cpu_dev, c->dcvsh_irq, NULL,
			dcvsh_handle_isr, IRQF_TRIGGER_HIGH | IRQF_ONESHOT |
			IRQF_NO_SUSPEND, c->dcvsh_irq_name, c);
		irq_clear_status_flags(c->dcvsh_irq, IRQ_NOAUTOEN);
		if (ret) {
			c->is_irq_enabled = false;
			dev_err(cpu_dev, "Failed to register irq %d\n", ret);
			return ret;
		}

		c->is_irq_requested = true;
		c->freq_limit_attr.attr.name = "dcvsh_freq_limit";
		c->freq_limit_attr.show = dcvsh_freq_limit_show;
		c->freq_limit_attr.attr.mode = 0444;
		ret = device_create_file(cpu_dev, &c->freq_limit_attr);
		if (ret)
			dev_warn(cpu_dev,
				 "Failed to register DCVSH telemetry: %d\n", ret);
	}

	return 0;
}

static struct freq_attr *qcom_cpufreq_hw_attr[] = {
	&cpufreq_freq_attr_scaling_available_freqs,
	&cpufreq_freq_attr_scaling_boost_freqs,
	NULL
};

static void qcom_cpufreq_start_dcvsh(struct cpufreq_policy *policy)
{
	struct cpufreq_qcom *c = policy->driver_data;

	if (!c || !c->is_irq_requested)
		return;

	mutex_lock(&c->dcvsh_lock);
	if (!c->is_irq_started) {
		c->is_irq_started = true;
		c->is_irq_enabled = true;
		enable_irq(c->dcvsh_irq);
	}
	mutex_unlock(&c->dcvsh_lock);
}

static void qcom_cpufreq_ready(struct cpufreq_policy *policy)
{
	static struct thermal_cooling_device *cdev[NR_CPUS];
	struct device_node *np;
	unsigned int cpu = policy->cpu;

	qcom_cpufreq_start_dcvsh(policy);

	if (cdev[cpu])
		return;

	np = of_cpu_device_node_get(cpu);
	if (WARN_ON(!np))
		return;

	/*
	 * For now, just loading the cooling device;
	 * thermal DT code takes care of matching them.
	 */
	if (of_find_property(np, "#cooling-cells", NULL)) {
		cdev[cpu] = of_cpufreq_cooling_register(policy);
		if (IS_ERR(cdev[cpu])) {
			pr_err("running cpufreq for CPU%d without cooling dev: %ld\n",
			       cpu, PTR_ERR(cdev[cpu]));
			cdev[cpu] = NULL;
		}
	}

	of_node_put(np);
}

static struct cpufreq_driver cpufreq_qcom_hw_driver = {
	.flags		= CPUFREQ_STICKY | CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_HAVE_GOVERNOR_PER_POLICY,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= qcom_cpufreq_hw_target_index,
	.get		= qcom_cpufreq_hw_get,
	.init		= qcom_cpufreq_hw_cpu_init,
	.fast_switch    = qcom_cpufreq_hw_fast_switch,
	.name		= "qcom-cpufreq-hw",
	.attr		= qcom_cpufreq_hw_attr,
	.boost_enabled	= true,
	.ready		= qcom_cpufreq_ready,
};

static int qcom_cpufreq_update_opp(struct device *cpu_dev,
				   unsigned int freq_khz,
				   unsigned int volt)
{
	struct dev_pm_opp *opp;
	unsigned long freq = (unsigned long)freq_khz * 1000;
	int ret;

	if (!freq_khz || !volt)
		return -EINVAL;

	/*
	 * Preserve existing DT OPPs.  Firmware may provide additional states
	 * for this silicon bin; register those using the LUT voltage.
	 */
	opp = dev_pm_opp_find_freq_exact(cpu_dev, freq, false);
	if (IS_ERR(opp)) {
		ret = PTR_ERR(opp);
		if (ret != -ERANGE)
			return ret;

		/* A repeated LUT frequency may already have been enabled. */
		opp = dev_pm_opp_find_freq_exact(cpu_dev, freq, true);
		if (IS_ERR(opp)) {
			ret = PTR_ERR(opp);
			if (ret != -ERANGE)
				return ret;
			ret = dev_pm_opp_add(cpu_dev, freq, volt);
			if (!ret)
				dev_info(cpu_dev,
					 "added firmware CPU OPP: %u kHz, %u uV\n",
					 freq_khz, volt);
			return ret;
		}
	}
	dev_pm_opp_put(opp);

	ret = dev_pm_opp_adjust_voltage(cpu_dev, freq, volt, volt, volt);
	if (ret)
		return ret;

	return dev_pm_opp_enable(cpu_dev, freq);
}

static bool qcom_cpufreq_opp_is_described(struct device *cpu_dev,
					  unsigned int freq_khz)
{
	struct dev_pm_opp *opp;
	unsigned long freq = (unsigned long)freq_khz * 1000;

	opp = dev_pm_opp_find_freq_exact(cpu_dev, freq, false);
	if (IS_ERR(opp))
		return false;

	dev_pm_opp_put(opp);
	return true;
}

/* Preserve stock L148 and append an experimental L150 step. */
static int qcom_cpufreq_hw_try_prime_l150(struct platform_device *pdev,
					struct cpufreq_qcom *c,
					unsigned int domain)
{
	void __iomem *freq = c->reg_bases[REG_FREQ_LUT_TABLE];
	void __iomem *volt = c->reg_bases[REG_VOLT_LUT_TABLE];
	u32 saved_freq[2], saved_volt[2], prev, end, prev_rate, end_rate;
	u32 candidate, vstock, i, j;
	bool accepted = true, restored = true;

	if (domain != 2 || cpumask_weight(&c->related_cpus) != 1 ||
	    cpumask_first(&c->related_cpus) != 7)
		return 0;
	if (!of_device_is_compatible(pdev->dev.of_node, "qcom,cpufreq-hw-epss") ||
	    !c->has_hw_freq_status || c->xo_rate != 19200000 ||
	    lut_row_size != 4 || c->max_frequency_khz < 2880000)
		goto unchanged;

	for (i = 1; i < lut_max_entries; i++) {
		prev = readl(freq + (i - 1) * lut_row_size);
		end = readl(freq + i * lut_row_size);
		prev_rate = FIELD_GET(GENMASK(31, 30), prev) ?
			c->xo_rate * FIELD_GET(GENMASK(7, 0), prev) / 1000 :
			c->cpu_hw_rate / 1000;
		end_rate = FIELD_GET(GENMASK(31, 30), end) ?
			c->xo_rate * FIELD_GET(GENMASK(7, 0), end) / 1000 :
			c->cpu_hw_rate / 1000;
		if (prev_rate == end_rate &&
		    CORE_COUNT_VAL(prev) == CORE_COUNT_VAL(end))
			break;
	}
	if (i >= lut_max_entries || i + 1 >= lut_max_entries)
		goto unchanged;
	if (prev_rate != 2841600 ||
	    !FIELD_GET(GENMASK(31, 30), prev) ||
	    !FIELD_GET(GENMASK(31, 30), end) ||
	    FIELD_GET(GENMASK(7, 0), prev) != 148 ||
	    FIELD_GET(GENMASK(7, 0), end) != 148 ||
	    CORE_COUNT_VAL(prev) != c->max_cores)
		goto unchanged;

	vstock = readl(volt + (i - 1) * lut_row_size);
	if (!FIELD_GET(GENMASK(11, 0), vstock))
		goto unchanged;
	candidate = (prev & ~GENMASK(7, 0)) | FIELD_PREP(GENMASK(7, 0), 150);
	for (j = 0; j < 2; j++) {
		saved_freq[j] = readl(freq + (i + j) * lut_row_size);
		saved_volt[j] = readl(volt + (i + j) * lut_row_size);
	}

	/* Move the marker first; leave the stock L148 row untouched. */
	for (j = 2; j > 0; j--) {
		writel(vstock, volt + (i + j - 1) * lut_row_size);
		writel(candidate, freq + (i + j - 1) * lut_row_size);
	}
	/* Complete both rows before checking retention. */
	wmb();
	usleep_range(1000, 1500);
	for (j = 0; j < 2; j++) {
		if (readl(freq + (i + j) * lut_row_size) != candidate ||
		    readl(volt + (i + j) * lut_row_size) != vstock)
			accepted = false;
	}
	if (accepted) {
		dev_info(&pdev->dev,
			 "prime-l150-step: stock L148 retained at row %u; L150 candidate at row %u; attained 2880000 kHz unverified\n",
			 i - 1, i);
		return 0;
	}

	for (j = 0; j < 2; j++) {
		writel(saved_volt[j], volt + (i + j) * lut_row_size);
		writel(saved_freq[j], freq + (i + j) * lut_row_size);
	}
	/* Complete restoration before the normal parser can run. */
	wmb();
	for (j = 0; j < 2; j++) {
		if (readl(freq + (i + j) * lut_row_size) != saved_freq[j] ||
		    readl(volt + (i + j) * lut_row_size) != saved_volt[j])
			restored = false;
	}
	if (!restored) {
		dev_err(&pdev->dev, "prime-l150-step: LUT restore failed\n");
		return -EIO;
	}
	dev_info(&pdev->dev,
		 "prime-l150-step: rejected; original firmware rows restored\n");
	return 0;

unchanged:
	dev_info(&pdev->dev,
		 "prime-l150-step: prerequisites unmet; firmware LUT unchanged\n");
	return 0;
}

static int qcom_cpufreq_load_opp_table(struct cpufreq_qcom *c)
{
	struct device_node *cpu_np, *opp_np, *child;
	struct device *cpu_dev;
	u64 rate;
	int ret;

	ret = dev_pm_opp_of_cpumask_add_table(&c->related_cpus);
	if (ret)
		return ret;

	cpu_dev = get_cpu_device(cpumask_first(&c->related_cpus));
	if (!cpu_dev) {
		ret = -ENODEV;
		goto remove_table;
	}

	/*
	 * DT describes the architectural superset.  Keep every entry disabled
	 * until a matching EPSS LUT row supplies its authoritative voltage.
	 */
	cpu_np = of_cpu_device_node_get(cpumask_first(&c->related_cpus));
	if (!cpu_np) {
		ret = -ENODEV;
		goto remove_table;
	}

	opp_np = of_parse_phandle(cpu_np, "operating-points-v2", 0);
	of_node_put(cpu_np);
	if (!opp_np) {
		ret = -ENOENT;
		goto remove_table;
	}

	for_each_available_child_of_node(opp_np, child) {
		if (of_property_read_u64(child, "opp-hz", &rate))
			continue;
		ret = dev_pm_opp_disable(cpu_dev, rate);
		if (ret) {
			of_node_put(child);
			goto put_opp_node;
		}
	}
	of_node_put(opp_np);

	return 0;

put_opp_node:
	of_node_put(opp_np);
remove_table:
	dev_pm_opp_of_cpumask_remove_table(&c->related_cpus);
	return ret;
}

static int qcom_cpufreq_hw_read_lut(struct platform_device *pdev,
				    struct cpufreq_qcom *c,
				    unsigned int domain)
{
	struct device *dev = &pdev->dev, *cpu_dev;
	void __iomem *base_freq, *base_volt;
	u32 data, src, lval, i, core_count, prev_cc, raw_freq;
	u32 prev_raw_freq, selectable_freq, prev_selectable_freq, volt;
	u32 vc;
	bool dt_match, prev_dt_match = false;
	int ret;

	c->table = devm_kcalloc(dev, lut_max_entries + 2,
				sizeof(*c->table), GFP_KERNEL);
	if (!c->table)
		return -ENOMEM;

	c->freqs = devm_kcalloc(dev, lut_max_entries + 1,
				sizeof(*c->freqs),
				GFP_KERNEL);
	if (!c->freqs)
		return -ENOMEM;

	c->voltages = devm_kcalloc(dev, lut_max_entries + 1,
				sizeof(*c->voltages), GFP_KERNEL);
	if (!c->voltages)
		return -ENOMEM;

	spin_lock_init(&c->skip_data.lock);
	base_freq = c->reg_bases[REG_FREQ_LUT_TABLE];
	base_volt = c->reg_bases[REG_VOLT_LUT_TABLE];
	cpu_dev = get_cpu_device(cpumask_first(&c->related_cpus));
	if (!cpu_dev)
		return -ENODEV;

	prev_cc = 0;
	prev_raw_freq = 0;
	prev_selectable_freq = CPUFREQ_ENTRY_INVALID;

	for (i = 0; i < lut_max_entries; i++) {
		data = readl_relaxed(base_freq + i * lut_row_size);
		src = (data & GENMASK(31, 30)) >> 30;
		lval = data & GENMASK(7, 0);
		core_count = CORE_COUNT_VAL(data);

		data = readl_relaxed(base_volt + i * lut_row_size);
		volt = (data & GENMASK(11, 0)) * 1000;
		c->voltages[i] = volt;
		vc = FIELD_GET(GENMASK(21, 16), data);

		if (src)
			raw_freq = c->xo_rate * lval / 1000;
		else
			raw_freq = c->cpu_hw_rate / 1000;

		/*
		 * EPSS terminates a domain with a duplicate raw frequency and core
		 * count.  Never use the filtered Linux table as firmware parser
		 * state: its previous entry may be CPUFREQ_ENTRY_INVALID.
		 */
		if (i > 0 && raw_freq == prev_raw_freq && core_count == prev_cc) {
			dev_dbg(dev,
				 "domain-%u LUT[%u]: freq=%u kHz src=%u L=%u cores=%u voltage=%u uV corner=%u terminator previous_DT=%s\n",
				 domain, i, raw_freq, src, lval, core_count, volt,
				 vc, prev_dt_match ? "match" : "missing");
			if (prev_selectable_freq == CPUFREQ_ENTRY_INVALID)
				c->table[i - 1].flags = CPUFREQ_BOOST_FREQ;
			break;
		}

		c->table[i].driver_data = i;
		c->freqs[i] = raw_freq;
		selectable_freq = raw_freq;

		/*
		 * A firmware row is selectable only when DT describes that OPP and
		 * the board's domain ceiling permits it.  Capped rows stay present in
		 * the hardware LUT and disabled in the OPP table, so raising policy
		 * limits cannot make them selectable accidentally.
		 */
		if (raw_freq > c->max_frequency_khz) {
			dt_match = qcom_cpufreq_opp_is_described(cpu_dev, raw_freq);
			ret = -ERANGE;
		} else {
			ret = qcom_cpufreq_update_opp(cpu_dev, raw_freq, volt);
			dt_match = !ret;
		}
		if (ret)
			selectable_freq = CPUFREQ_ENTRY_INVALID;

		dev_dbg(dev,
			 "domain-%u LUT[%u]: freq=%u kHz src=%u L=%u cores=%u voltage=%u uV corner=%u DT=%s\n",
			 domain, i, raw_freq, src, lval, core_count, volt, vc,
			 ret ? "missing" : "match");

		if (core_count != c->max_cores) {
			if (core_count == (c->max_cores - 1)) {
				c->skip_data.skip = true;
				c->skip_data.high_temp_index = i;
				c->skip_data.freq = raw_freq;
				c->skip_data.cc = core_count;
				c->skip_data.final_index = i + 1;
				c->skip_data.low_temp_index = i + 1;
				if (i > 0) {
					c->skip_data.prev_freq = prev_raw_freq;
					c->skip_data.prev_index = i - 1;
					c->skip_data.prev_cc = prev_cc;
				} else {
					c->skip_data.prev_freq = raw_freq;
					c->skip_data.prev_index = i;
					c->skip_data.prev_cc = core_count;
				}
			} else {
				/* Retain firmware boost rows as selectable states. */
				c->table[i].flags = CPUFREQ_BOOST_FREQ;
			}
		}

		/* Keep thermal aliases at their original hardware indices. */
		if (selectable_freq != CPUFREQ_ENTRY_INVALID) {
			u32 j;

			for (j = 0; j < i; j++) {
				if (c->table[j].frequency != selectable_freq)
					continue;
				dev_info(dev,
					 "domain-%u LUT[%u]: %u kHz aliases LUT[%u]; retaining hardware row only\n",
					 domain, i, raw_freq, j);
				selectable_freq = CPUFREQ_ENTRY_INVALID;
				break;
			}
		}

		c->table[i].frequency = selectable_freq;
		prev_raw_freq = raw_freq;
		prev_dt_match = dt_match;
		prev_selectable_freq = selectable_freq;
		prev_cc = core_count;
	}

	c->lut_max_entries = i;

	c->table[c->lut_max_entries].frequency = CPUFREQ_TABLE_END;

	if (c->skip_data.skip) {
		pr_info("%s Skip: Index[%u], Frequency[%u], Core Count %u, Final Index %u Actual Index %u Prev_Freq[%u] Prev_Index[%u] Prev_CC[%u]\n",
				__func__, c->skip_data.high_temp_index,
				c->skip_data.freq, c->skip_data.cc,
				c->skip_data.final_index,
				c->skip_data.low_temp_index,
				c->skip_data.prev_freq,
				c->skip_data.prev_index,
				c->skip_data.prev_cc);
	}

	return 0;
}

static int qcom_get_related_cpus(int index, struct cpumask *m)
{
	struct device_node *cpu_np;
	struct of_phandle_args args;
	int cpu, ret;

	for_each_possible_cpu(cpu) {
		cpu_np = of_cpu_device_node_get(cpu);
		if (!cpu_np)
			continue;

		ret = of_parse_phandle_with_args(cpu_np, "qcom,freq-domain",
				"#freq-domain-cells", 0, &args);
		of_node_put(cpu_np);
		if (ret < 0)
			continue;

		if (args.args_count >= 2 && index == args.args[0])
			cpumask_set_cpu(cpu, m);

		of_node_put(args.np);
	}

	return 0;
}

static int qcom_cpu_resources_init(struct platform_device *pdev,
				   unsigned int cpu, int index,
				   unsigned int max_cores,
				   unsigned long xo_rate,
				   unsigned long cpu_hw_rate)
{
	struct cpufreq_qcom *c;
	struct resource *res;
	struct device *dev = &pdev->dev;
	const u16 *offsets;
	int ret, i, cpu_r;
	void __iomem *base;

	if (qcom_freq_domain_map[cpu])
		return 0;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;

	offsets = of_device_get_match_data(&pdev->dev);
	if (!offsets)
		return -EINVAL;

	res = platform_get_resource(pdev, IORESOURCE_MEM, index);
	base = devm_ioremap_resource(dev, res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	for (i = REG_ENABLE; i < REG_ARRAY_SIZE; i++)
		c->reg_bases[i] = base + offsets[i];

	c->has_hw_freq_status = offsets[REG_DOMAIN_STATE] != 0;

	if (!of_property_read_bool(dev->of_node, "qcom,skip-enable-check")) {
		/* HW should be in enabled state to proceed */
		if (!(readl_relaxed(c->reg_bases[REG_ENABLE]) & 0x1)) {
			dev_err(dev, "Domain-%d cpufreq hardware not enabled\n",
				 index);
			return -ENODEV;
		}
	}

	accumulative_counter = !of_property_read_bool(dev->of_node,
					"qcom,no-accumulative-counter");

	ret = qcom_get_related_cpus(index, &c->related_cpus);
	if (ret) {
		dev_err(dev, "Domain-%d failed to get related CPUs\n", index);
		return ret;
	}

	if (cpumask_empty(&c->related_cpus) ||
	    !cpumask_test_cpu(cpu, &c->related_cpus))
		return -EINVAL;

	c->max_cores = max_cores;
	if (!c->max_cores)
		return -ENOENT;

	c->xo_rate = xo_rate;
	c->cpu_hw_rate = cpu_hw_rate;
	c->up_rate_limit_us = hw_up_rate_limit_us;
	c->down_rate_limit_us = hw_down_rate_limit_us;
	c->transition_hyst_khz = hw_transition_hyst_khz;
	c->max_frequency_khz = U32_MAX;
	c->last_index = U32_MAX;
	spin_lock_init(&c->transition_lock);

	of_property_read_u32(dev->of_node, "qcom,driver-up-rate-limit-us",
			     &c->up_rate_limit_us);
	of_property_read_u32(dev->of_node, "qcom,driver-down-rate-limit-us",
			     &c->down_rate_limit_us);
	of_property_read_u32(dev->of_node, "qcom,driver-transition-hyst-khz",
			     &c->transition_hyst_khz);
	of_property_read_u32_index(dev->of_node,
				   "qcom,domain-max-frequency-khz", index,
				   &c->max_frequency_khz);

	dev_info(dev,
		 "domain-%d driver limits: up=%u us down=%u us hyst=%u kHz max=%u kHz\n",
		 index, c->up_rate_limit_us, c->down_rate_limit_us,
		 c->transition_hyst_khz, c->max_frequency_khz);

	ret = qcom_cpufreq_load_opp_table(c);
	if (ret) {
		dev_err(dev, "Domain-%d failed to load CPU OPP table: %d\n",
			index, ret);
		return ret;
	}

	ret = qcom_cpufreq_hw_try_prime_l150(pdev, c, index);
	if (ret) {
		dev_pm_opp_of_cpumask_remove_table(&c->related_cpus);
		return ret;
	}

	ret = qcom_cpufreq_hw_read_lut(pdev, c, index);
	if (ret) {
		dev_err(dev, "Domain-%d failed to read LUT\n", index);
		dev_pm_opp_of_cpumask_remove_table(&c->related_cpus);
		return ret;
	}

	if (of_find_property(dev->of_node, "interrupts", NULL)) {
		c->dcvsh_irq = of_irq_get(dev->of_node, index);
		if (c->dcvsh_irq > 0) {
			mutex_init(&c->dcvsh_lock);
			INIT_DEFERRABLE_WORK(&c->freq_poll_work,
					limits_dcvsh_poll);
		}
	}

	for_each_cpu(cpu_r, &c->related_cpus)
		qcom_freq_domain_map[cpu_r] = c;

	return 0;
}

static int qcom_resources_init(struct platform_device *pdev)
{
	struct device_node *cpu_np;
	struct of_phandle_args args;
	struct clk *clk;
	unsigned int cpu;
	unsigned long xo_rate, cpu_hw_rate;
	int ret;

	clk = devm_clk_get(&pdev->dev, "xo");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	xo_rate = clk_get_rate(clk);

	devm_clk_put(&pdev->dev, clk);
	if (!xo_rate)
		return -EINVAL;

	clk = devm_clk_get(&pdev->dev, "alternate");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	cpu_hw_rate = clk_get_rate(clk) / CLK_HW_DIV;

	devm_clk_put(&pdev->dev, clk);
	if (!cpu_hw_rate)
		return -EINVAL;

	of_property_read_u32(pdev->dev.of_node, "qcom,lut-row-size",
			      &lut_row_size);

	of_property_read_u32(pdev->dev.of_node, "qcom,lut-max-entries",
			      &lut_max_entries);

	for_each_possible_cpu(cpu) {
		cpu_np = of_cpu_device_node_get(cpu);
		if (!cpu_np) {
			dev_dbg(&pdev->dev, "Failed to get cpu %d device\n",
				cpu);
			continue;
		}

		ret = of_parse_phandle_with_args(cpu_np, "qcom,freq-domain",
				"#freq-domain-cells", 0, &args);
		if (ret < 0) {
			of_node_put(cpu_np);
			return ret;
		}

		if (args.args_count < 2) {
			of_node_put(args.np);
			of_node_put(cpu_np);
			return -EINVAL;
		}

		ret = qcom_cpu_resources_init(pdev, cpu, args.args[0],
					      args.args[1], xo_rate,
					      cpu_hw_rate);
		of_node_put(args.np);
		of_node_put(cpu_np);
		if (ret)
			return ret;
	}

	return 0;
}

static int cpufreq_hw_set_cur_state(struct thermal_cooling_device *cdev,
					unsigned long state)
{
	struct cpufreq_cooling_cdev *cpu_cdev = cdev->devdata;
	struct cpufreq_policy *policy;
	struct cpufreq_qcom *c;
	int ret;

	if (cpu_cdev->cpu_id == -1)
		return -ENODEV;

	if (state > CPUFREQ_HW_HIGH_TEMP_LEVEL)
		return -EINVAL;

	policy = cpufreq_cpu_get_raw(cpu_cdev->cpu_id);
	if (!policy)
		return -ENODEV;

	c = policy->driver_data;
	if (!c || !c->skip_data.skip)
		return -EINVAL;

	ret = qcom_cpufreq_hw_set_index(policy,
					c->skip_data.high_temp_index,
					NULL, NULL, state);
	if (!ret)
		WRITE_ONCE(cpu_cdev->cpu_cooling_state, state);

	return ret;
}

static int cpufreq_hw_get_cur_state(struct thermal_cooling_device *cdev,
					unsigned long *state)
{
	struct cpufreq_cooling_cdev *cpu_cdev = cdev->devdata;

	*state = READ_ONCE(cpu_cdev->cpu_cooling_state) ?
			CPUFREQ_HW_HIGH_TEMP_LEVEL : CPUFREQ_HW_LOW_TEMP_LEVEL;

	return 0;
}

static int cpufreq_hw_get_max_state(struct thermal_cooling_device *cdev,
					unsigned long *state)
{
	*state = CPUFREQ_HW_HIGH_TEMP_LEVEL;
	return 0;
}

static struct thermal_cooling_device_ops cpufreq_hw_cooling_ops = {
	.get_max_state = cpufreq_hw_get_max_state,
	.get_cur_state = cpufreq_hw_get_cur_state,
	.set_cur_state = cpufreq_hw_set_cur_state,
};

static int cpufreq_hw_register_cooling_device(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node, *cpu_np, *phandle;
	struct cpufreq_cooling_cdev *cpu_cdev = NULL;
	struct device *cpu_dev;
	struct cpufreq_policy *policy;
	struct cpufreq_qcom *c;
	char cdev_name[MAX_FN_SIZE] = "";
	unsigned long flags;
	int cpu;

	for_each_available_child_of_node(np, cpu_np) {
		if (!of_find_property(cpu_np, "qcom,cooling-cpu", NULL))
			continue;

		cpu_cdev = devm_kzalloc(&pdev->dev, sizeof(*cpu_cdev),
				GFP_KERNEL);
		if (!cpu_cdev) {
			of_node_put(cpu_np);
			return -ENOMEM;
		}
		cpu_cdev->cpu_id = -1;
		cpu_cdev->cpu_cooling_state = false;
		cpu_cdev->cdev = NULL;
		cpu_cdev->np = cpu_np;

		phandle = of_parse_phandle(cpu_np, "qcom,cooling-cpu", 0);
		if (!phandle) {
			devm_kfree(&pdev->dev, cpu_cdev);
			continue;
		}

		for_each_possible_cpu(cpu) {
			policy = cpufreq_cpu_get_raw(cpu);
			if (!policy)
				continue;
			c = policy->driver_data;
			if (!c || !c->skip_data.skip)
				continue;
			cpu_dev = get_cpu_device(cpu);
			if (cpu_dev && cpu_dev->of_node == phandle) {
				cpu_cdev->cpu_id = cpu;
				snprintf(cdev_name, sizeof(cdev_name),
						"cpufreq-hw-%d", cpu);
				cpu_cdev->cdev =
					thermal_of_cooling_device_register(
						cpu_cdev->np, cdev_name,
						cpu_cdev,
						&cpufreq_hw_cooling_ops);
				if (IS_ERR(cpu_cdev->cdev)) {
					pr_err("Cooling register failed for %s, ret: %d\n",
						cdev_name,
						PTR_ERR(cpu_cdev->cdev));
					spin_lock_irqsave(&c->skip_data.lock, flags);
					c->skip_data.final_index =
						c->skip_data.high_temp_index;
					spin_unlock_irqrestore(&c->skip_data.lock, flags);
					break;
				}
				pr_info("CPUFREQ-HW cooling device %d %s\n",
						cpu, cdev_name);
				break;
			}
		}
		of_node_put(phandle);
	}

	return 0;
}

static int qcom_cpufreq_hw_driver_probe(struct platform_device *pdev)
{
	struct cpu_cycle_counter_cb cycle_counter_cb = {
		.get_cpu_cycle_counter = qcom_cpufreq_get_cpu_cycle_counter,
	};
	int rc, cpu;

	/* Get the bases of cpufreq for domains */
	rc = qcom_resources_init(pdev);
	if (rc) {
		dev_err(&pdev->dev, "CPUFreq resource init failed\n");
		return rc;
	}

	rc = cpufreq_register_driver(&cpufreq_qcom_hw_driver);
	if (rc) {
		dev_err(&pdev->dev, "CPUFreq HW driver failed to register\n");
		return rc;
	}

	for_each_possible_cpu(cpu)
		spin_lock_init(&qcom_cpufreq_counter[cpu].lock);

	rc = register_cpu_cycle_counter_cb(&cycle_counter_cb);
	if (rc) {
		dev_err(&pdev->dev, "cycle counter cb failed to register\n");
		return rc;
	}

	dev_dbg(&pdev->dev, "QCOM CPUFreq HW driver initialized\n");
	of_platform_populate(pdev->dev.of_node, NULL, NULL, &pdev->dev);

	cpufreq_hw_register_cooling_device(pdev);

	return 0;
}

static const struct of_device_id qcom_cpufreq_hw_match[] = {
	{ .compatible = "qcom,cpufreq-hw", .data = &cpufreq_qcom_std_offsets },
	{ .compatible = "qcom,cpufreq-hw-epss",
				   .data = &cpufreq_qcom_epss_std_offsets },
	{}
};

static struct platform_driver qcom_cpufreq_hw_driver = {
	.probe = qcom_cpufreq_hw_driver_probe,
	.driver = {
		.name = "qcom-cpufreq-hw",
		.of_match_table = qcom_cpufreq_hw_match,
	},
};

static int __init qcom_cpufreq_hw_init(void)
{
	return platform_driver_register(&qcom_cpufreq_hw_driver);
}
subsys_initcall(qcom_cpufreq_hw_init);

MODULE_DESCRIPTION("QCOM firmware-based CPU Frequency driver");
