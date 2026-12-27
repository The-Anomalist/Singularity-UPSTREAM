/* TITAN §9 validation harness - pre-extraction host stubs.
 *
 * Everything in this file replaces a kernel facility that the extracted
 * decision functions touch but that carries no decision logic.  Each stub
 * cites the tree definition it mirrors; semantics are preserved for the
 * single-threaded host context (no preemption, no concurrency).
 *
 * Included BEFORE generated/titan_extracted_defs.inc.
 */
#ifndef TITAN_VALIDATION_STUBS_PRE_H
#define TITAN_VALIDATION_STUBS_PRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* --- kernel integer typedefs (include/linux/types.h) --- */
typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t  s32;
typedef int64_t  s64;
#define U32_MAX UINT32_MAX

/* --- time constants (include/vdso/time64.h:9,11) --- */
#define NSEC_PER_MSEC	1000000L
#define NSEC_PER_SEC	1000000000L
#define NSEC_PER_USEC	1000L
#define USEC_PER_SEC	1000000L

/* --- section annotation (include/linux/cache.h:22: empty) --- */
#define __read_mostly

/* --- min/max family -------------------------------------------------------
 * The tree definitions (include/linux/minmax.h:19-52,104) wrap the
 * __cmp_once() statement-expression path in a __builtin_choose_expr()
 * constant-folding fast path.  The fast path is a compile-time
 * optimization only; the __cmp_once() path below is semantically
 * identical for the single-evaluation and type-coercion guarantees the
 * extracted code relies on.  Provenance: include/linux/minmax.h.
 */
#define __cmp_once(x, y, op) ({			\
	typeof(x) __x = (x);			\
	typeof(y) __y = (y);			\
	(__x op __y) ? __x : __y; })

#define min(x, y)	__cmp_once(x, y, <)
#define max(x, y)	__cmp_once(x, y, >)
#define min_t(type, x, y)	__cmp_once((type)(x), (type)(y), <)
#define max_t(type, x, y)	__cmp_once((type)(x), (type)(y), >)

/* --- memory ordering ------------------------------------------------------
 * Tree (include/asm-generic/barrier.h:188-193): READ_ONCE + acquire
 * barrier + atomic-type assert.  The harness is single-threaded, so the
 * barrier is unobservable; the plain read preserves the value semantics
 * the decision function depends on (one consistent load of the stamp).
 */
#define smp_load_acquire(p)	(*(p))

/* --- raw spinlocks ---------------------------------------------------------
 * Tree (include/linux/spinlock.h:239-243): irqsave + lock.  Host stubs
 * keep the statement shape (flags assigned, lock/unlock paired) so the
 * extracted bodies compile unchanged; there is no contention to model.
 */
typedef struct { int hostile_to_testing; } raw_spinlock_t;

#define raw_spin_lock_irqsave(lock, flags)		\
	do {						\
		(void)(lock);				\
		(flags) = 0;				\
	} while (0)

#define raw_spin_unlock_irqrestore(lock, flags)	\
	do {						\
		(void)(lock);				\
		(void)(flags);			\
	} while (0)

/* --- device-model types referenced by struct titan_gpu ---------------------
 * Only the layout of struct titan_gpu matters to the extracted code; the
 * notifier/device/work payloads carry no decision logic.  Minimal complete
 * types keep the verbatim struct definition compilable.
 */
struct notifier_block {
	int (*notifier_call)(struct notifier_block *nb,
			     unsigned long action, void *data);
};

struct device {
	int host_stub;
};

struct delayed_work {
	int host_stub;
};

#endif /* TITAN_VALIDATION_STUBS_PRE_H */
