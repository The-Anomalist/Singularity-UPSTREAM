# TITAN sections 9–10 Deterministic Validation Suite

Host-side, deterministic validation for the TITAN hardening campaign
(`plasma`, source of truth: `kernel/sched/cpufreq_titan.c` in this tree).

No device, no emulator, no kernel build required. Everything runs on the
host with `gcc` (including ASan and UBSan), Git and `python3`.

## Run

```sh
./run.sh                 # full suite (drift guard, compile, scenarios, static)
./run.sh --src PATH      # point at a different checkout of the same file
```

Exit status 0 = `SUITE: PASS`. Timestamped logs of every stage are kept in
`/tmp/opencode/titan-validation/` (or set `TITAN_RESULTS_DIR`).
This keeps host test binaries outside the kernel build tree. The original
222 assertions in Groups A–E remain intact; section 10 adds 67 pressure,
trace, policy, lifecycle and vote assertions and a separate memlat model.

## Design

The decision logic is deterministic; kernel services such as locks are
stubbed, with no real kernel I/O or scheduling. The harness extracts the
decision functions verbatim from the current source and runs them on the host:

1. **`extract.py`** performs mechanical, comment/string-aware, brace-matched
   extraction of 54 items (23 functions, 3 structs, 3 enums,
   21 `TITAN_*` defines, 3 data declarations, and `mult_frac` from
   `include/linux/kernel.h`) into `generated/`. Each item is byte-identical
   to its source range; `manifest.json` records file, line range, sha256
   and git provenance (HEAD + dirty flag). Whole-source/header hashes also
   catch changes outside the extracted decisions, including measurement flags.
   Git metadata is informational: committing identical source does not make
   its own checked-in test artifacts fail.
2. **`stubs_pre.h` / `stubs_mid.h`** provide the minimal host environment:
   kernel typedefs, `NSEC_*` constants, min/max (same semantics as
   `include/linux/minmax.h`), `smp_load_acquire`, raw-spinlock no-ops, and
   hand-trimmed `struct titan_policy` / `titan_tunables` / `titan_cpu`
   with the fields used by the extracted bodies. The simulated OPP helpers
   and registration hooks test decision and reference-count logic only.
3. **`scenarios.c`** drives the extracted functions through scripted,
   deterministic scenarios (Groups A-E below) with a CHECK framework.
4. **`static_checks.py`** asserts properties that are cheaper or more
   precise to verify statically than at runtime (F1-F10).
5. **`memlat_test.py`** extracts 34 current driver/governor functions and the real
   driver structures, compiles them with ASan/UBSan, and injects PMU allocation,
   scheduling, sharing, counter-reset, hotplug, stale-data and lifecycle faults.
   Clock/perf/workqueue/locking services are modeled, not real kernel services.
6. **`integration_checks.py`** verifies validity wiring, narrowly scoped DTS
   defaults, deferred probe, protected algorithms and unchanged thresholds.
   Preservation comparisons use the fixed section-9 baseline commit
   `1182c45f0da753a7f18a99b5e96df27de8263eb0`, not moving HEAD.
   That historical commit must be available locally.
7. **`drift_test.py`** checks that a real constant mutation is rejected,
   after first proving the same temporary source/manifest passes.

### Fidelity guarantees

- The code under test is literally the selected current source: any source edit
  changes the extraction, and the S1 drift guard (`extract.py --check`)
  fails the suite until the artifacts are deliberately regenerated.
- Host stubs do not validate kernel headers, ABI, PMU availability or locking.
- `mult_frac` is extracted from the real header, so the saturation-band
  arithmetic in Group A is the kernel's own typeof-based decomposition.

### What is NOT covered (by design)

- Locking, lifetimes, notifier/tracepoint drain, workqueue behavior:
  these require the real kernel and are owner flash-cycle items
  (see the campaign final report, category 4/5).
- Performance/power outcomes: only decision *logic* is deterministic here.

## Test groups

| Group | Subject | Mandate |
|-------|---------|---------|
| A | DDR bw-saturation state machine (kebab band numbers, dwell, freshness, hysteresis) | findings-01 fix design |
| B | GPU episode-tick simulation: SUBMIT+ticks → ACTIVE; ticks stop → ACTIVE for W then IDLE; no boost band | findings-02 :336-338 (mandated) |
| C | IPC hint gating (freshness, valid bits, counter guards, strict `<` ratio) | findings-03 |
| D | Interconnect pressure classification (stall/wb/ratio routes, hint advisory-only, inverted-threshold determinism) | findings-05/06, O8-a |
| E | Diminishing-returns damping cap (window, occupancy, staleness fail-safe, raise-effectiveness, tie-break, ring wrap) | findings-04, §6.3 |
| S10 | Probe registration rollback, sample validity, classification and transitions, R3 precedence, stale vote recovery and cleanup | §10 |

## Static checks (F1-F10)

- **F1/F2** `feed_boost` removal: zero occurrences file-wide;
  `titan_attributes[]` == expected 33 attributes, no feed_boost
  (mandated by findings-02 :336-338).
- **F3** `TITAN_TUNABLE` macro bounds guard → `-EINVAL` (§6.4).
- **F4** every tunable instantiation carries its documented bounds.
- **F5** `gpu_active_window_ns_store` clamps into `[MIN, MAX]`; rate-limit
  stores reject `> TITAN_RATE_LIMIT_MAX_US`.
- **F6** `titan_gpu_state` has exactly two states (no boost band);
  `titan_ipi_level` exactly three.
- **F7** single-read snapshot (mandated): `titan_gpu_derive_state` reads
  each global stamp exactly once and writes nothing (purity).
- **F8** `extract.py --check` drift guard.
- **F9** WARN-only: `TITAN_BOOST_STEPS_MAX` dead define (observation;
  no source change in §9).
- **F10** documented defaults present in the init path.

## Files

```
extract.py            mechanical extractor + --check drift guard
stubs_pre.h           host environment part 1 (types, macros, locks)
stubs_mid.h           host environment part 2 (trimmed policy structs)
scenarios.c           original Groups A-E plus section-10 classification
static_checks.py      F1-F10 static assertions
memlat_test.py         current-source driver fault/lifecycle model (ASan/UBSan)
integration_checks.py source wiring and preservation contracts
drift_test.py          content-mutation negative test
pmu_workload.c        bounded Android userspace profiling workload
live-r2.sh            manual kebab-only ADB counter deltas (outside run.sh)
run.sh                orchestrator (S1-S7)
generated/            extraction artifacts (do not edit; regenerate)
```

## Regenerating after a deliberate source change

```sh
python3 extract.py        # re-extract from this Derp tree (prints provenance)
./run.sh                  # must be green before committing
```

The manifest records the git HEAD and dirty flag of both source files at
extraction time. Regenerate after deliberately changing the source or its
content, then rerun. Hardware validation and a kernel compile
remain separate gates; no passing host model proves either.

For device commands and validity masks, see
`Documentation/cpu-freq/titan-telemetry.rst`. Do not use simpleperf's
`--use-devfreq-counters`: it changes governors and can strand their state.
