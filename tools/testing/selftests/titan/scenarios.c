/* TITAN §9 deterministic validation - scenario tests.
 *
 * Tests the VERBATIM-extracted decision functions (see extract.py and
 * generated/manifest.json) against scripted scenarios.  Time base is
 * nanoseconds throughout; 1 ms = MS below.
 *
 * Build/run: ./run.sh (gcc, -Wall -Werror, host userspace).
 * Coverage mandated by findings-02-gpu-classification.md:336-338:
 *   - episode-tick simulation (SUBMIT+ticks -> ACTIVE; ticks stop ->
 *     ACTIVE for W then IDLE; no boost band)   [group B]
 *   - the single-read snapshot                  [static_checks.py F7]
 *   - feed_boost removal from the sysfs surface [static_checks.py F1/F2]
 * Groups A/C/D/E add regression coverage for the §1-§7 fixes on the same
 * extracted bodies.
 */
#include <stdio.h>
#include <string.h>
#include "../../../../include/linux/memlat.h"

#include "stubs_pre.h"
#include "generated/titan_extracted_defs.inc"
#include "stubs_mid.h"
#include "generated/titan_extracted_funcs.inc"

#define MS	NSEC_PER_MSEC	/* 1 ms in ns */
#define STALE_NS	TITAN_TELEMETRY_STALE_NS	/* 300 ms */

/* ------------------------------------------------------------------ */
/* Minimal test framework.                                            */
/* ------------------------------------------------------------------ */

static int checks_run;
static int checks_failed;

#define CHECK(cond) do {							\
	checks_run++;							\
	if (!(cond)) {							\
		checks_failed++;					\
		printf("  FAIL %s:%d: %s\n",				\
		       __FILE__, __LINE__, #cond);			\
	}								\
} while (0)

#define CHECK_U64(a, b) do {						\
	u64 _a = (u64)(a), _b = (u64)(b);				\
	checks_run++;							\
	if (_a != _b) {						\
		checks_failed++;					\
		printf("  FAIL %s:%d: %s == %llu, want %llu\n",	\
		       __FILE__, __LINE__, #a,				\
		       (unsigned long long)_a,				\
		       (unsigned long long)_b);			\
	}								\
} while (0)

static void group(const char *name)
{
	printf("[%s]\n", name);
}

/* ------------------------------------------------------------------ */
/* State reset helpers.                                                */
/* ------------------------------------------------------------------ */

static struct titan_policy tp;	/* zero-init BSS instance */

static void bw_reset(void)
{
	memset(&titan_bw_sat, 0, sizeof(titan_bw_sat));
	memset(titan_bw_slots, 0, sizeof(titan_bw_slots));
}

static void gpu_reset(void)
{
	titan_gpu.last_submit_ts = 0;
	titan_gpu.last_retire_ts = 0;
}

static void tp_reset(void)
{
	memset(&tp, 0, sizeof(tp));
}

/* Push one damping-ring entry through the REAL writer. */
static void damp_push(u32 freq, u32 stall_pct, u64 ts_ns)
{
	titan_damp_push(&tp, freq, stall_pct, ts_ns);
}

/* Default tunables, verbatim from the init path (cpufreq_titan.c:2768-2790). */
static struct titan_tunables tun_def = {
	.ipi_stall_med	= 15,
	.ipi_stall_high	= 30,
	.ipi_wb_high	= 50,
	.ipi_ratio_ceil	= 10,
	.damp_window	= 4,
};

/* ------------------------------------------------------------------ */
/* Group A: DDR bandwidth-saturation state machine (§1 fix).          */
/* ------------------------------------------------------------------ */

/* Kebab platform numbers (cpufreq_titan.c:94 comment): capacity
 * 13732 MB/s -> band = mult_frac(13732, 15, 100) = 2059, deassert
 * threshold = capacity - band = 11673. */
#define KEBAB_CAP	13732ULL
#define KEBAB_BAND	2059ULL
#define KEBAB_DEASSERT	11673ULL

static void vote(u64 idx, u64 v, u64 ts)
{
	titan_bw_slots[idx].vote = v;
	titan_bw_slots[idx].ts = ts;
}

static void group_a(void)
{
	const u64 now = 10 * 1000 * MS;

	group("A: bw-saturation state machine");

	/* A1: unresolved capacity never claims (fail-safe, §9). */
	bw_reset();
	titan_bw_sat.capacity = 0;
	vote(0, 1ULL << 40, now);
	titan_bw_sat_state_machine(now);
	CHECK(!titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.transitions, 0);
	CHECK_U64(titan_bw_sat.dwell, 0);

	/* A2: kebab band arithmetic matches the committed comment. */
	bw_reset();
	titan_bw_sat.capacity = KEBAB_CAP;
	CHECK_U64(mult_frac(KEBAB_CAP, TITAN_BW_SAT_HYST_PCT, 100),
		  KEBAB_BAND);
	CHECK_U64(KEBAB_CAP - KEBAB_BAND, KEBAB_DEASSERT);

	/* A3: dwell debounce - assert only on the 3rd consecutive
	 * at/above-capacity event; dwell caps at TITAN_BW_SAT_DWELL. */
	bw_reset();
	titan_bw_sat.capacity = KEBAB_CAP;
	vote(0, KEBAB_CAP, now);
	titan_bw_sat_state_machine(now);
	CHECK(!titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.dwell, 1);
	titan_bw_sat_state_machine(now + MS);
	CHECK(!titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.dwell, 2);
	titan_bw_sat_state_machine(now + 2 * MS);
	CHECK(titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.dwell, 3);
	CHECK_U64(titan_bw_sat.transitions, 1);
	/* 4th+ events: dwell stays capped, no extra transition. */
	titan_bw_sat_state_machine(now + 3 * MS);
	titan_bw_sat_state_machine(now + 4 * MS);
	CHECK(titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.dwell, 3);
	CHECK_U64(titan_bw_sat.transitions, 1);

	/* A4: max vote over slots; ts==0 and stale slots ignored. */
	bw_reset();
	titan_bw_sat.capacity = KEBAB_CAP;
	vote(0, 5000, now);			/* fresh, low */
	vote(1, KEBAB_CAP, now - STALE_NS - 1);	/* stale: ignored */
	vote(2, KEBAB_CAP, 0);			/* never used */
	titan_bw_sat_state_machine(now);
	CHECK(!titan_bw_sat.asserted);		/* vote 5000 < threshold */
	/* Freshness boundary: exactly STALE_NS old is still fresh. */
	bw_reset();
	titan_bw_sat.capacity = KEBAB_CAP;
	vote(0, KEBAB_CAP, now - STALE_NS);
	titan_bw_sat_state_machine(now);
	CHECK(!titan_bw_sat.asserted);		/* dwell 1 only */
	CHECK_U64(titan_bw_sat.dwell, 1);

	/* A5: full assert/deassert cycle with band-hold in between;
	 * transitions counts published-state changes only. */
	bw_reset();
	titan_bw_sat.capacity = KEBAB_CAP;
	vote(0, KEBAB_CAP, now);
	titan_bw_sat_state_machine(now);
	titan_bw_sat_state_machine(now + MS);
	vote(0, KEBAB_CAP, now + 2 * MS);
	titan_bw_sat_state_machine(now + 2 * MS);
	CHECK(titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.transitions, 1);

	/* Band-hold (DEASSERT <= vote < CAP): state kept, dwell broken. */
	vote(0, KEBAB_DEASSERT, now + 3 * MS);
	titan_bw_sat_state_machine(now + 3 * MS);
	CHECK(titan_bw_sat.asserted);		/* still asserted */
	CHECK_U64(titan_bw_sat.dwell, 0);	/* streak broken */
	CHECK_U64(titan_bw_sat.transitions, 1);	/* no transition */

	/* Re-assert needs a fresh 3-event dwell from the band. */
	vote(0, KEBAB_CAP, now + 4 * MS);
	titan_bw_sat_state_machine(now + 4 * MS);
	titan_bw_sat_state_machine(now + 5 * MS);
	CHECK(titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.transitions, 1);
	vote(0, KEBAB_CAP, now + 6 * MS);
	titan_bw_sat_state_machine(now + 6 * MS);
	CHECK_U64(titan_bw_sat.transitions, 1);	/* already asserted */

	/* Strictly below threshold: immediate deassert. */
	vote(0, KEBAB_DEASSERT - 1, now + 7 * MS);
	titan_bw_sat_state_machine(now + 7 * MS);
	CHECK(!titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.dwell, 0);
	CHECK_U64(titan_bw_sat.transitions, 2);

	/* A6: exactly-at-threshold vote is band-hold, not deassert. */
	bw_reset();
	titan_bw_sat.capacity = KEBAB_CAP;
	titan_bw_sat.asserted = true;		/* pretend previously up */
	vote(0, KEBAB_DEASSERT, now);
	titan_bw_sat_state_machine(now);
	CHECK(titan_bw_sat.asserted);
	CHECK_U64(titan_bw_sat.transitions, 0);
}
/* ------------------------------------------------------------------ */
/* Group B: GPU ACTIVE/IDLE episode-tick simulation (findings-02      */
/* :336-338, mandated §9 coverage).  Default window 20 ms (:2789),    */
/* 5 ms ticks = the verified kgsl RETIRE liveness cadence             */
/* (KGSL_GOVERNOR_CALL_INTERVAL).                                     */
/* ------------------------------------------------------------------ */

#define GPU_WINDOW_DEF	(20ULL * NSEC_PER_MSEC)	/* init default */
#define GPU_TICK	(5ULL * NSEC_PER_MSEC)	/* kgsl retire tick */

static void group_b(void)
{
	u64 t0 = 1000 * 1000 * MS;	/* arbitrary epoch base */
	u64 t_last, i;

	group("B: gpu episode-tick simulation");

	/* B1: SUBMIT + ticks -> ACTIVE throughout the episode. */
	gpu_reset();
	titan_gpu.last_submit_ts = t0;
	CHECK(titan_gpu_derive_state(t0, GPU_WINDOW_DEF) ==
	      TITAN_GPU_ACTIVE);

	for (i = 1; i <= 100; i++) {
		titan_gpu.last_retire_ts = t0 + i * GPU_TICK;
		CHECK(titan_gpu_derive_state(titan_gpu.last_retire_ts,
					     GPU_WINDOW_DEF) ==
		      TITAN_GPU_ACTIVE);
	}

	/* Ticks stop at t_last: ACTIVE for the full window W, boundary
	 * inclusive, IDLE from the first nanosecond beyond. */
	t_last = t0 + 100 * GPU_TICK;
	CHECK(titan_gpu_derive_state(t_last, GPU_WINDOW_DEF) ==
	      TITAN_GPU_ACTIVE);		/* elapsed 0 */
	CHECK(titan_gpu_derive_state(t_last + GPU_WINDOW_DEF,
				     GPU_WINDOW_DEF) ==
	      TITAN_GPU_ACTIVE);		/* elapsed == W: inclusive */
	CHECK(titan_gpu_derive_state(t_last + GPU_WINDOW_DEF + 1,
				     GPU_WINDOW_DEF) ==
	      TITAN_GPU_IDLE);		/* elapsed W + 1 ns */
	CHECK(titan_gpu_derive_state(t_last + 10 * 1000 * MS,
				     GPU_WINDOW_DEF) ==
	      TITAN_GPU_IDLE);		/* long silence */

	/* B2: never any event -> IDLE (last_ts == 0 short-circuit). */
	gpu_reset();
	CHECK(titan_gpu_derive_state(t0, GPU_WINDOW_DEF) ==
	      TITAN_GPU_IDLE);
	CHECK(titan_gpu_derive_state(0, GPU_WINDOW_DEF) ==
	      TITAN_GPU_IDLE);

	/* B3: RETIRE-only history still drives ACTIVE (max of the two
	 * stamps; SUBMIT is not required). */
	gpu_reset();
	titan_gpu.last_retire_ts = t0;
	CHECK(titan_gpu_derive_state(t0 + GPU_WINDOW_DEF,
				     GPU_WINDOW_DEF) ==
	      TITAN_GPU_ACTIVE);

	/* B4: F2-a caveat pinned - the 10 ms floor window blinks IDLE
	 * between 16 ms mid-frame-only samples of one long draw
	 * (fail-open, documented); the 20 ms default covers it.
	 * findings-02-gpu-classification.md:124-158. */
	gpu_reset();
	titan_gpu.last_submit_ts = t0;	/* last event; no tick since */
	CHECK(titan_gpu_derive_state(t0 + 16 * MS,
				     TITAN_GPU_WINDOW_MIN_NS) ==
	      TITAN_GPU_IDLE);		/* 16 ms > 10 ms floor: blink */
	CHECK(titan_gpu_derive_state(t0 + 16 * MS,
				     GPU_WINDOW_DEF) ==
	      TITAN_GPU_ACTIVE);		/* 16 ms <= 20 ms default */

	/* B5: no boost band - every derivation result is one of exactly
	 * two states (enum exhaustiveness is checked statically by
	 * static_checks.py F6). */
	gpu_reset();
	titan_gpu.last_submit_ts = t0;
	for (i = 0; i <= 40; i++) {
		enum titan_gpu_state s =
			titan_gpu_derive_state(t0 + i * MS, GPU_WINDOW_DEF);

		CHECK(s == TITAN_GPU_IDLE || s == TITAN_GPU_ACTIVE);
	}
}

/* ------------------------------------------------------------------ */
/* Group C: per-CPU IPC advisory (fail-safe on stale/invalid input).  */
/* ------------------------------------------------------------------ */

static void ipc_setup(struct titan_cpu *tc, u64 now, unsigned long inst,
		      unsigned long cycles, unsigned int valid)
{
	tc->memlat_ts = now;
	tc->memlat_inst = inst;
	tc->memlat_cycles = cycles;
	tc->memlat_valid = valid;
}

static void group_c(void)
{
	struct titan_cpu tc;
	const u64 now = 500 * 1000 * MS;
	const unsigned int both =
		TITAN_MEMLAT_VALID_INST | TITAN_MEMLAT_VALID_CYCLES;

	group("C: ipc hint");

	/* C1: fresh, both counters valid, inst*2 < cycles -> hint. */
	memset(&tc, 0, sizeof(tc));
	ipc_setup(&tc, now, 150000, 400000, both);
	CHECK(titan_ipc_hint(&tc, now));

	/* C2: strict < boundary - inst*2 == cycles is NOT a hint. */
	ipc_setup(&tc, now, 200000, 400000, both);
	CHECK(!titan_ipc_hint(&tc, now));

	/* C3: staleness - exactly STALE_NS old is fresh, beyond is not. */
	ipc_setup(&tc, now - STALE_NS, 150000, 400000, both);
	CHECK(titan_ipc_hint(&tc, now));
	ipc_setup(&tc, now - STALE_NS - 1, 150000, 400000, both);
	CHECK(!titan_ipc_hint(&tc, now));
	ipc_setup(&tc, 0, 150000, 400000, both);	/* never sampled */
	CHECK(!titan_ipc_hint(&tc, now));

	/* C4: valid-bit gating.  The reader accepts EITHER bit and then
	 * relies on the producer's zero-on-invalid discipline
	 * (arm-memlat-mon.c read_event(): last_delta = 0, valid = false
	 * before every read, :216-217) plus the counter guards below:
	 * an invalid bit always arrives with a zeroed field. */
	ipc_setup(&tc, now, 150000, 400000, 0);
	CHECK(!titan_ipc_hint(&tc, now));	/* neither bit */
	ipc_setup(&tc, now, 150000, 0, TITAN_MEMLAT_VALID_INST);
	CHECK(!titan_ipc_hint(&tc, now));	/* cycles zeroed: guard */
	ipc_setup(&tc, now, 0, 400000, TITAN_MEMLAT_VALID_CYCLES);
	CHECK(!titan_ipc_hint(&tc, now));	/* inst 0 < MIN_INST */
	/* Either-bit acceptance is deliberate: with both counters
	 * non-degenerate the hint stays advisory (never decisive -
	 * group D5), so a momentarily mixed payload is benign
	 * (titan_ipc_hint() header comment, :1125-1135). */
	ipc_setup(&tc, now, 150000, 400000, TITAN_MEMLAT_VALID_INST);
	CHECK(titan_ipc_hint(&tc, now));

	/* C5: degenerate counters -> no hint. */
	ipc_setup(&tc, now, 150000, 0, both);
	CHECK(!titan_ipc_hint(&tc, now));
	ipc_setup(&tc, now, TITAN_IPC_HINT_MIN_INST - 1, 400000, both);
	CHECK(!titan_ipc_hint(&tc, now));	/* below MIN_INST */
	ipc_setup(&tc, now, TITAN_IPC_HINT_MIN_INST, 400000, both);
	CHECK(titan_ipc_hint(&tc, now));	/* boundary passes */
	ipc_setup(&tc, now, 0, 400000, both);
	CHECK(!titan_ipc_hint(&tc, now));	/* inst == 0 < MIN_INST */
}

/* ------------------------------------------------------------------ */
/* Group D: interconnect pressure index classification.               */
/* ------------------------------------------------------------------ */

static void group_d(void)
{
	/* Defaults: med=15, high=30, wb=50, ratio_ceil=10. */
	const struct titan_tunables *t = &tun_def;

	group("D: ipi classification");

	/* D1: hard stall floor -> HIGH; below it but >= med -> MED. */
	CHECK(titan_classify_ipi(t, 30, 0, 100, false) == TITAN_IPI_HIGH);
	CHECK(titan_classify_ipi(t, 29, 49, 100, false) == TITAN_IPI_MED);

	/* D2: writeback pressure with mid stall -> HIGH. */
	CHECK(titan_classify_ipi(t, 15, 50, 100, false) == TITAN_IPI_HIGH);
	CHECK(titan_classify_ipi(t, 15, 49, 100, false) == TITAN_IPI_MED);

	/* D3: IPC hint is a third HIGH route, only with med stall and
	 * memory-intensive ratio. */
	CHECK(titan_classify_ipi(t, 15, 0, 10, true) == TITAN_IPI_HIGH);
	CHECK(titan_classify_ipi(t, 15, 0, 11, true) == TITAN_IPI_MED);
	CHECK(titan_classify_ipi(t, 14, 0, 5, true) == TITAN_IPI_MED);

	/* D4: ratio alone reaches MED, never HIGH. */
	CHECK(titan_classify_ipi(t, 0, 0, 10, false) == TITAN_IPI_MED);
	CHECK(titan_classify_ipi(t, 0, 0, 100, false) == TITAN_IPI_LOW);

	/* D5: hint alone is never decisive (§6.4 anti-multiplier rule:
	 * the advisory can only escalate an already-elevated signal). */
	CHECK(titan_classify_ipi(t, 14, 0, 11, true) == TITAN_IPI_LOW);

	/* D6: inverted thresholds (O8-a observation: stores allow
	 * med > high; HIGH is tested first, so behaviour stays
	 * deterministic - stall >= high wins regardless of med). */
	{
		struct titan_tunables inv = tun_def;

		inv.ipi_stall_med = 50;
		inv.ipi_stall_high = 30;
		CHECK(titan_classify_ipi(&inv, 30, 0, 100, false) ==
		      TITAN_IPI_HIGH);
		CHECK(titan_classify_ipi(&inv, 29, 0, 100, false) ==
		      TITAN_IPI_LOW);
	}

	/* D7: quiet baseline. */
	CHECK(titan_classify_ipi(t, 0, 0, 100000, false) == TITAN_IPI_LOW);
}

/* ------------------------------------------------------------------ */
/* Group E: diminishing-returns damping cap (§6.3).  The ring is filled */
/* through the real titan_damp_push() writer for fidelity.            */
/* ------------------------------------------------------------------ */

static void group_e(void)
{
	const u64 t0 = 900 * 1000 * MS;

	group("E: damping cap");

	/* E1: window below TITAN_DAMP_WINDOW_MIN disables the cap. */
	tp_reset();
	tun_def.damp_window = 1;
	damp_push(1000, 50, t0);
	damp_push(1200, 55, t0 + MS);
	damp_push(1100, 40, t0 + 2 * MS);
	damp_push(900, 30, t0 + 3 * MS);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, t0 + 4 * MS), 1800);
	tun_def.damp_window = 4;	/* restore default */

	/* E2: not enough occupancy yet -> target unchanged. */
	tp_reset();
	damp_push(1000, 50, t0);
	damp_push(1200, 55, t0 + MS);
	damp_push(1100, 40, t0 + 2 * MS);	/* count 3 < window 4 */
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, t0 + 3 * MS), 1800);

	/* E3: stale ring -> fail-safe, no cap (§3 staleness rule). */
	tp_reset();
	damp_push(1000, 50, t0);
	damp_push(1200, 55, t0 + MS);
	damp_push(1100, 40, t0 + 2 * MS);
	damp_push(900, 30, t0 + 3 * MS);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def,
				 t0 + 3 * MS + STALE_NS + 1), 1800);
	/* ts == 0 entry (never written) also disarms the cap. */
	tp_reset();
	damp_push(1000, 50, t0);
	damp_push(0, 0, 0);
	damp_push(1100, 40, t0 + 2 * MS);
	damp_push(900, 30, t0 + 3 * MS);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, t0 + 4 * MS), 1800);

	/* E4: latest raise did NOT reduce stall + best stall >= med +
	 * target above best -> cap to the lowest-stall frequency.
	 * Window (oldest -> newest):
	 *   (1000,50) (1200,55)* (1100,40) (900,30)
	 * * = the raise (1200 > 1000) with stall 55 >= 50: ineffective.
	 * best = (900, 30); 30 >= med(15); target 1800 > 900 -> 900. */
	tp_reset();
	damp_push(1000, 50, t0);
	damp_push(1200, 55, t0 + MS);
	damp_push(1100, 40, t0 + 2 * MS);
	damp_push(900, 30, t0 + 3 * MS);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, t0 + 4 * MS), 900);

	/* E5: effective raise (stall dropped) -> no cap. */
	tp_reset();
	damp_push(1000, 50, t0);
	damp_push(1200, 40, t0 + MS);	/* raise, stall 40 < 50: effective */
	damp_push(1100, 45, t0 + 2 * MS);
	damp_push(1000, 50, t0 + 3 * MS);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, t0 + 4 * MS), 1800);

	/* E6: no raise anywhere in the window -> no cap even though
	 * best stall >= med. */
	tp_reset();
	damp_push(1200, 50, t0);
	damp_push(1100, 45, t0 + MS);
	damp_push(1000, 40, t0 + 2 * MS);
	damp_push(900, 30, t0 + 3 * MS);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, t0 + 4 * MS), 1800);

	/* E7: the cap never raises - target below best_freq untouched. */
	tp_reset();
	damp_push(1000, 50, t0);
	damp_push(1200, 55, t0 + MS);
	damp_push(1100, 40, t0 + 2 * MS);
	damp_push(900, 30, t0 + 3 * MS);
	CHECK_U64(titan_damp_cap(&tp, 800, &tun_def, t0 + 4 * MS), 800);

	/* E8: stall tie -> most recent entry wins (`<=` tie-break).
	 * (1000,30) and (1200,30) tie; the cap must land on 1200. */
	tp_reset();
	damp_push(1000, 30, t0);
	damp_push(1200, 30, t0 + MS);
	damp_push(1000, 40, t0 + 2 * MS);
	damp_push(900, 50, t0 + 3 * MS);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, t0 + 4 * MS), 1200);

	/* E9: ring wrap - after 10 pushes the window sees only the last
	 * 4 (damp_count caps at TITAN_DAMP_RING_SIZE = 8).  Older
	 * low-stall entries must not leak into the decision. */
	tp_reset();
	for (u32 i = 0; i < 6; i++)
		damp_push(500, 10, t0 + i * MS);	/* would-win if seen */
	damp_push(1000, 50, t0 + 6 * MS);
	damp_push(1200, 55, t0 + 7 * MS);
	damp_push(1100, 40, t0 + 8 * MS);
	damp_push(900, 30, t0 + 9 * MS);
	CHECK_U64(tp.damp_count, TITAN_DAMP_RING_SIZE);
	CHECK_U64(tp.damp_idx, 10 % TITAN_DAMP_RING_SIZE);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, t0 + 10 * MS), 900);

	/* E10: freshness boundary inside the ring - the OLDEST entry
	 * (t0) exactly STALE_NS old is fresh (cap applies); one ns
	 * older disarms it. */
	tp_reset();
	damp_push(1000, 50, t0);
	damp_push(1200, 55, t0 + MS);
	damp_push(1100, 40, t0 + 2 * MS);
	damp_push(900, 30, t0 + 3 * MS);
	u64 fresh_now = t0 + STALE_NS;	/* oldest entry exactly STALE old */
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, fresh_now), 900);
	CHECK_U64(titan_damp_cap(&tp, 1800, &tun_def, fresh_now + 1), 1800);
}

/* ------------------------------------------------------------------ */

static void group_s10(void)
{
	struct titan_tunables tun = tun_def;
	const u32 sample = MEMLAT_SAMPLE_VALID;
	const u32 measured = sample | MEMLAT_STALL_VALID;
	const u32 backend = measured | MEMLAT_STALL_BACKEND;
	enum titan_ipi_level ipi;

	group("S10: validity, backend corroboration, R2 and GPU precedence");
	CHECK(!titan_stall_usable(&tun, 0, 0));
	CHECK(!titan_stall_usable(&tun, sample, 0));
	CHECK(!titan_stall_usable(&tun, MEMLAT_STALL_VALID, 0));
	CHECK(titan_stall_usable(&tun, measured, U32_MAX));
	CHECK(titan_stall_usable(&tun, backend, tun.ipi_ratio_ceil));
	CHECK(!titan_stall_usable(&tun, backend, tun.ipi_ratio_ceil + 1));
	CHECK(!titan_stall_usable(&tun, backend, U32_MAX));
	CHECK_U64(titan_classify_pressure(&tun, 100, 100, 0, true, false),
		  TITAN_IPI_MED);
	CHECK_U64(titan_classify_pressure(&tun, 100, 100, U32_MAX, true, false),
		  TITAN_IPI_LOW);
	/* Genuine zero stall is usable data, not an absent counter. */
	CHECK_U64(titan_classify_pressure(&tun, 0, 0, U32_MAX, false, true),
		  TITAN_IPI_LOW);
	ipi = titan_classify_pressure(&tun, tun.ipi_stall_high, 0,
				      tun.ipi_ratio_ceil, false, true);
	CHECK_U64(ipi, TITAN_IPI_HIGH);
	/* No DDR saturation argument: R2 is a classification, not a BW gate. */
	CHECK_U64(titan_classify_regime(ipi, TITAN_GPU_IDLE),
		  TITAN_REGIME_R2_INTERCONNECT);
	CHECK_U64(titan_classify_regime(ipi, TITAN_GPU_ACTIVE),
		  TITAN_REGIME_R3_GPU);
	CHECK_U64(titan_classify_regime(TITAN_IPI_LOW, TITAN_GPU_IDLE),
		  TITAN_REGIME_R1_COMPUTE);
	CHECK_U64(titan_classify_regime(TITAN_IPI_MED, TITAN_GPU_IDLE),
		  TITAN_REGIME_R1_COMPUTE);
	CHECK_U64(titan_classify_regime(TITAN_IPI_LOW, TITAN_GPU_ACTIVE),
		  TITAN_REGIME_R3_GPU);
	tun.ipi_stall_med = tun.ipi_stall_high = 0;
	CHECK_U64(titan_classify_pressure(&tun, 0, 0, U32_MAX, false, false),
		  TITAN_IPI_LOW);
	CHECK_U64(titan_classify_pressure(&tun, 0, 0, 0, true, false),
		  TITAN_IPI_MED);

	/* Observed LPDDR4X latency maps + current 60% boost cannot initiate
	 * saturation at 13732. This is independent of HIGH/R2 classification. */
	{
		const u64 now = 10000 * MS;
		u64 silver = 5161 + mult_frac(5161ULL, 60U, 100U);
		u64 gold = 7980 + mult_frac(7980ULL, 60U, 100U);

		CHECK_U64(silver, 8257);
		CHECK_U64(gold, 12768);
		bw_reset();
		titan_bw_sat.capacity = KEBAB_CAP;
		vote(0, silver, now);
		vote(1, gold, now);
		for (u32 i = 0; i <= TITAN_BW_SAT_DWELL; i++)
			titan_bw_sat_state_machine(now + i * MS);
		CHECK(!titan_bw_sat.asserted);
		CHECK_U64(titan_bw_sat.transitions, 0);
		CHECK_U64(titan_bw_sat.dwell, 0);
	}
}

static const char silver_dev[] = "soc:qcom,cpu0-llcc-ddr-lat";
static const char gold_dev[] = "soc:qcom,cpu4-llcc-ddr-lat";

static void decide(void)
{
	for (int i = 0; i < nr_cpu_ids; i++)
		titan_cpu[i].last_update = clock_ns;
	titan_next_freq(&tp, clock_ns, 0);
}

static void update_vote(const char *name, unsigned long value)
{
	titan_memlat_dev_update_probe(NULL, name, 0, 0, 0, 0, value);
}

static void group_lifecycle(void)
{
	struct cpufreq_policy policy = { .cpus = 0x30 };
	struct titan_tunables tun = tun_def;
	const u32 base = MEMLAT_SAMPLE_VALID;
	const u32 stall = base | MEMLAT_STALL_VALID;
	const u32 backend = stall | MEMLAT_STALL_BACKEND;

	group("S10: extracted registration, trace probes, decisions and cleanup");
	bw_reset();
	gpu_reset();
	tp_reset();
	for (fail_hook = 1; fail_hook <= 4; fail_hook <<= 1) {
		CHECK(titan_telemetry_get() < 0);
		CHECK(!hooks && !titan_telemetry_active && !titan_telemetry_users);
	}
	CHECK_U64(drains, 2);
	fail_hook = 0;
	CHECK(!titan_telemetry_get() && !titan_telemetry_get());
	CHECK(hooks == 7 && titan_telemetry_users == 2);
	titan_telemetry_put();
	CHECK(hooks == 7 && titan_telemetry_users == 1);

	clock_ns = 5000 * MS;
	tun.gpu_active_window_ns = 20 * MS;
	tp.telemetry_registered = true;
	tp.policy = &policy;
	tp.tunables = &tun;
	for (int i = 4; i <= 5; i++) {
		titan_cpu[i].titan_policy = &tp;
		titan_cpu[i].max = 1024;
		titan_cpu[i].util = 700;
	}
	decide();
	CHECK(tp.stat_regime_r1 == 1 && !tp.timer_tel_ts);
	titan_memlat_dev_probe(NULL, "cpu4-cpu-l3-lat", 4, 500, 100, 1, 90, 0, 5, stall);
	CHECK(!titan_cpu[4].dev_meas_ts);
	titan_memlat_dev_probe(NULL, gold_dev, 4, 500, 0, 1, 80, 0, 0, backend);
	titan_memlat_dev_probe(NULL, gold_dev, 5, 500, 100, 1, 0, 0, 5, base);
	decide();
	CHECK(!tp.in_r2 && !tp.damp_count && tp.stat_ipi_med == 1);
	CHECK(!strcmp(tp.r2_reason, "backend_uncorroborated"));
	CHECK(tp.timer_tel_ts == clock_ns && tp.memlat_last_ts == clock_ns);
	titan_memlat_dev_probe(NULL, gold_dev, 4, 0, 100, 1, 80, 0, 0, backend);
	decide(); CHECK(!tp.in_r2);
	titan_memlat_dev_probe(NULL, gold_dev, 4, 500, 100, 1, 35, 0, 5, backend);
	sample_raced = true;
	decide(); CHECK(!tp.in_r2);
	sample_raced = false;
	decide(); decide();
	CHECK(tp.in_r2 && tp.r2_entries == 1 && tp.stat_regime_r2 == 2);
	CHECK(!strcmp(tp.r2_reason, "high_stall") && !titan_bw_sat.capacity);
	titan_gpu.last_submit_ts = clock_ns;
	decide();
	CHECK(!tp.in_r2 && tp.r2_exits == 1 && tp.stat_regime_r3 == 1);
	CHECK(!strcmp(tp.r2_reason, "gpu_active"));
	clock_ns += 21 * MS;
	decide(); CHECK(tp.in_r2 && tp.r2_entries == 2);
	clock_ns += STALE_NS;
	decide(); CHECK(!tp.in_r2 && tp.r2_exits == 2 && !tp.timer_tel_ts);
	titan_memlat_dev_probe(NULL, gold_dev, 4, 500, 100, 1, 16, 90, 5, backend);
	tun.ipi_wb_high = 0;
	decide(); CHECK(!tp.in_r2); /* absent WB cannot satisfy zero threshold */
	tun.ipi_wb_high = 50;
	titan_memlat_dev_probe(NULL, gold_dev, 4, 500, 100, 1, 16, 60, 5,
			       backend | MEMLAT_WB_VALID);
	decide(); CHECK(tp.in_r2 && !strcmp(tp.r2_reason, "stall_writeback"));
	titan_memlat_dev_probe(NULL, gold_dev, 4, 0, 0, 0, 0, 0, 0, MEMLAT_RESET);
	decide(); CHECK(!tp.in_r2 && !tp.timer_tel_ts);
	titan_memlat_cpu_probe(NULL, 4, 150000, 500000, 20000, 3);
	titan_memlat_dev_probe(NULL, gold_dev, 4, 150000, 30000, 25, 18, 0, 5, backend);
	decide(); CHECK(tp.in_r2 && !strcmp(tp.r2_reason, "stall_ipc_ratio"));

	group("S10: DDR vote expiry, dwell restart, hysteresis and teardown");
	update_vote("cpu4-cpu-ddr-latfloor", KEBAB_CAP);
	CHECK(!queued && !titan_bw_slots[1].ts);
	update_vote(gold_dev, KEBAB_CAP);
	CHECK(queued == 1 && !strcmp(titan_bw_reason(clock_ns), "unresolved"));
	titan_bw_sat.capacity = KEBAB_CAP;
	update_vote(gold_dev, KEBAB_CAP);
	update_vote(gold_dev, KEBAB_CAP);
	CHECK(!strcmp(titan_bw_reason(clock_ns), "dwell"));
	clock_ns += STALE_NS + 1;
	update_vote(gold_dev, KEBAB_CAP);
	CHECK(titan_bw_sat.dwell == 1 && !titan_bw_domain_saturated(clock_ns));
	update_vote(gold_dev, KEBAB_CAP);
	update_vote(gold_dev, KEBAB_CAP);
	CHECK(titan_bw_domain_saturated(clock_ns));
	CHECK(!strcmp(titan_bw_reason(clock_ns), "at_ceiling"));
	update_vote(gold_dev, KEBAB_DEASSERT);
	CHECK(!strcmp(titan_bw_reason(clock_ns), "band_hold"));
	clock_ns += STALE_NS;
	update_vote(silver_dev, 1000);
	CHECK(titan_bw_domain_saturated(clock_ns));
	clock_ns++;
	CHECK(!titan_bw_domain_saturated(clock_ns));
	CHECK(!strcmp(titan_bw_reason(clock_ns), "below_band"));
	update_vote(gold_dev, KEBAB_DEASSERT);
	CHECK(!titan_bw_sat.asserted && !strcmp(titan_bw_reason(clock_ns), "below_ceiling"));
	clock_ns += STALE_NS + 1;
	CHECK(!strcmp(titan_bw_reason(clock_ns), "no_fresh_vote"));
	update_vote(gold_dev, KEBAB_CAP);
	titan_memlat_dev_probe(NULL, gold_dev, 4, 0, 0, 0, 0, 0, 0, MEMLAT_RESET);
	CHECK(!titan_bw_slots[1].ts && !titan_bw_sat.dwell);
	titan_telemetry_put();
	CHECK(!hooks && !queued && drains == 3 && !titan_telemetry_users);
	CHECK(!titan_bw_sat.capacity && !titan_bw_resolve_queued && !titan_bw_slots[0].ts);
	CHECK(!titan_telemetry_get() && hooks == 7);
	titan_telemetry_put();
	CHECK(!hooks && drains == 4);
}

int main(void)
{
	printf("TITAN §9–10 deterministic validation - scenario tests\n");
	printf("source: kernel/sched/cpufreq_titan.c (verbatim extraction)\n\n");

	group_a();
	group_b();
	group_c();
	group_d();
	group_e();
	printf("Original sections 1-9: %d checks, %d failed\n",
	       checks_run, checks_failed);
	group_s10();
	group_lifecycle();

	printf("\n%d checks, %d failed\n", checks_run, checks_failed);
	if (checks_failed) {
		printf("RESULT: FAIL\n");
		return 1;
	}
	printf("RESULT: PASS\n");
	return 0;
}
