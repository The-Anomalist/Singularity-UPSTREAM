// SPDX-License-Identifier: GPL-2.0-only
/* Bounded userspace profiling workload; never changes device policy. */
#define _GNU_SOURCE
#include <errno.h>
#include <inttypes.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double seconds(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main(int argc, char **argv)
{
	const size_t n = 8 * 1024 * 1024; /* 32 MiB, beyond private caches. */
	uint32_t *next = NULL;
	volatile uint32_t *memory;
	uint64_t value = 1, loops = 0;
	cpu_set_t set;
	double end;
	int cpu, duration;
	size_t i;

	if (argc != 4) {
		fprintf(stderr, "usage: %s compute|memory|write CPU SECONDS\n", argv[0]);
		return 2;
	}
	cpu = atoi(argv[2]);
	duration = atoi(argv[3]);
	if (cpu < 0 || cpu >= CPU_SETSIZE || duration < 1 || duration > 10)
		return 2;
	CPU_ZERO(&set);
	CPU_SET(cpu, &set);
	if (sched_setaffinity(0, sizeof(set), &set)) {
		perror("sched_setaffinity");
		return 1;
	}
	if (strcmp(argv[1], "compute")) {
		next = malloc(n * sizeof(*next));
		if (!next)
			return 1;
		/*
		 * Full-period affine permutation modulo a power of two. Each
		 * load depends on the preceding load; no miss-to-cycle estimate.
		 */
		for (i = 0; i < n; i++)
			next[i] = (i * 1664525U + 1013904223U) & (n - 1);
	}
	memory = next;
	end = seconds() + duration;
	do {
		if (!strcmp(argv[1], "compute")) {
			for (i = 0; i < 8192; i++)
				value = value * 6364136223846793005ULL + 1;
		} else if (!strcmp(argv[1], "memory")) {
			for (i = 0; i < 8192; i++)
				value = memory[value & (n - 1)];
		} else if (!strcmp(argv[1], "write")) {
			for (i = 0; i < n; i += 16)
				memory[i] = value++;
		} else {
			free(next);
			return 2;
		}
		loops++;
	} while (seconds() < end);
	printf("mode=%s cpu=%d seconds=%d batches=%" PRIu64 " sink=%" PRIu64 "\n",
	       argv[1], cpu, duration, loops, value);
	free(next);
	return 0;
}
