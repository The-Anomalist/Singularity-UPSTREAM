/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_QCOM_LLCC_PMU_H
#define _LINUX_SOC_QCOM_LLCC_PMU_H

#include <linux/errno.h>

/* See bindings/perf/qcom-llcc-pmu.txt. This is not an Arm raw event. */
#define QCOM_LLCC_MISS_EVENT	0x1000

#ifdef CONFIG_QCOM_LLCC_PMU
int qcom_llcc_pmu_type(void);
#else
static inline int qcom_llcc_pmu_type(void)
{
	return -ENODEV;
}
#endif

#endif
