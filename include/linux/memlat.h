/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MEMLAT_H
#define _LINUX_MEMLAT_H

/* memlat_dev_meas validity and semantics; zero is not "unavailable". */
#define MEMLAT_SAMPLE_VALID	0x1U
#define MEMLAT_STALL_VALID	0x2U
#define MEMLAT_WB_VALID		0x4U
#define MEMLAT_STALL_BACKEND	0x8U
#define MEMLAT_RESET		0x10U

#endif /* _LINUX_MEMLAT_H */
