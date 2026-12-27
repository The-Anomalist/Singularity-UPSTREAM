TITAN SM8250 hardware telemetry
==============================

Scope and build gate
--------------------

This integration is in the Derp ``plasma`` source tree. It does not select
TITAN as the default CPU governor, change thermal/QoS limits, raise DDR
limits, or change GPU, Orion, Atlas, WALT, KernelSU or ICC policy.
Only the two CPU LLCC-to-DDR latency voters default to ``mem_latency``.
Other Kona memlat consumers do not opt into the new stall behavior.

Run the host regressions from the kernel root::

  python3 tools/testing/selftests/titan/extract.py
  bash tools/testing/selftests/titan/run.sh

These tests are not a kernel compile or hardware acceptance. The owner
must build the normal bootimage, inspect build diagnostics, flash manually,
then verify the acceptance checklist below. Never flash or reboot as part
of the host test suite.

Event selection and limits
--------------------------

* Silver CPUs 0-3, implementer 0x51 / part 0x805: event 0xe9,
  STALL_BACKEND_LD_CACHE. On the tested phone this counted on all four
  cores and discriminated a dependent 32 MiB load chain from a register-only
  compute loop. This is cache-miss/noncacheable load waiting, not a physical
  DDR bandwidth measurement. The implementation-defined event is restricted
  to MIDR_KRYO5S; it must not be inherited by an Arm big core.
* Gold/Prime CPUs 4-7, implementer 0x41 / part 0xd0d: event 0x24,
  STALL_BACKEND. It counts non-memory resource stalls too. The reviewed
  Cortex-A77 event catalog provides no more specific memory-stall cycle
  event. Treat this as a fallback, not as a direct memory-stall measurement.
  Both memlat and TITAN require valid same-core cache-miss corroboration at
  their existing instruction/miss ratio ceiling before using this proxy.
  Low IPC alone never enables HIGH.
* The two DDR latency monitors use 0x16 L2D_CACHE accesses and 0x18
  L2D_CACHE_WB writebacks as the optional writeback ratio pair. These are
  cache transactions, not DDR bus occupancy. Snoops and cache-maintenance
  semantics mean the ratio is advisory and clamped to 100%.
* PMCEID is checked on each target CPU for architectural optional events.
  One ``armv8_pmuv3`` sysfs PMU covers both implementations on this device;
  its representative event list alone is not per-core support proof.
* Counter creation may return a handle in pinned ERROR state. Optional
  failures release only their own references; an incomplete writeback pair
  releases the access reference too. Required counters take priority.
* Identical compatible counters share the existing group event and retain
  independent baselines. Vendor perf also shares by type/config globally;
  memlat rejects incompatible pinning/privilege/idle/sampling attributes.
  It never changes a profiler's filters or allocates duplicate IPC counters.
* Full optional coverage still depends on available pinned slots. The Arm
  catalogs describe six programmable counters, not six spare counters.
  Other active memlat monitors, EDAC and profilers consume resources.
  WALT's Qualcomm CPUFreq MMIO cycle callback is not another pinned PMU
  consumer. Missing optional counters remain explicitly unavailable.

The existing cache-miss event must remain board/revision-specific. In
particular, ``kona-v2.dtsi`` overrides the DDR miss event to 0x1000.
This integration intentionally does not replace it with the base 0x2a.
0x2a is L3D_CACHE_REFILL. Qualcomm's ``bindings/perf/qcom-llcc-pmu.txt``
defines 0x1000 as LLCC misses. On v2 the monitor waits for the LLCC
provider and addresses its dynamic perf type explicitly. Raw dispatch
could otherwise route 0x1000 to an Arm counter during early boot.
The v2 provider accumulates a 24-bit field scaled by eight on each read.
An overflow within a single hardware read interval cannot be reconstructed
from the cumulative count. Check for implausible deltas under sustained load.
The Arm PMU catalogs for `A55 <https://github.com/ARM-software/data/blob/master/pmu/cortex-a55.json>`_
and `A77 <https://github.com/ARM-software/data/blob/master/pmu/cortex-a77.json>`_
give event definitions. Silver's selection also relies on the earlier
Kryo differential tests. The DDR monitor uses four programmable CPU
events (instructions, stall, access, WB) plus the dedicated cycle counter
on v2. The base 0x2a configuration also needs a fifth programmable slot.
The PMU can have fewer free slots.

Boot ordering
-------------

The old DT selected performance. Derp's Kona post-boot script sets
``vendor.dcvs.prop``; the earlier phone audit reported the referenced
``/vendor/bin/init.qti.dcvs.sh`` missing. The QTI power HAL and performance
resource mappings provide no reliable latency-governor selection. Both
monitors and the governor are built in on kona-perf. The devbw probe waits
for its own registered target before acquiring ICC paths or OPP tables.
If required counters are busy or unavailable, the voter can fall back to
performance. Check the boot log and retry the affected governor after
resolving counter contention. No service overrides later manual switches.

Validity and lifecycle
----------------------

The existing ``memlat_cpu_sample`` mask is unchanged: bit 0 instructions,
bit 1 cycles, bit 2 stall ratio. Thus an old ``valid=0x3`` sample has no
valid stall ratio; a running stall counter can produce ``valid=0x7``.

``memlat_dev_meas`` now appends a separate ``valid`` field, defined in
``include/linux/memlat.h``:

* 0x1: base instruction/cycle/miss sample valid with nonzero effective MHz.
* 0x2: stall/cycle ratio valid.
* 0x4: writeback/access ratio valid.
* 0x8: stall has general backend semantics, not memory-specific semantics.
* 0x10: lifecycle reset; drop the cached measurement and vote slot.

For fully available measurements, Silver device samples normally have
0x7 and Gold/Prime device samples 0xf. Missing optional bits are legitimate
under contention; a valid zero percentage keeps its validity bit.
These two tracepoint masks are different schemas.

Invalid base samples also reach the device tracepoint, clearing old
pressure eligibility immediately. TITAN rejects missing/stale samples,
qualifies backend stalls before policy aggregation, and records damping
history only with usable stall data. Even zero user stall thresholds cannot
turn an absent measurement into HIGH. GPU ACTIVE still takes R3 precedence
over R2 observability; DDR saturation is not required to classify R2.

Stop/start, suspend/resume and long freezer gaps invalidate snapshots and
sampling baselines. Offline readings reset the affected baseline; perf
owns existing event hotplug lifetime. Optional counters first encountered
on an offline CPU are retried on the existing memlat work item after that
CPU returns. There is no new timer, hotplug allocation callback or governor
forcing loop. Explicitly selecting another devfreq governor intentionally
stops its telemetry until the owner switches it back.
Transient optional failures are retried on existing work after five seconds
or when a monitor gives up its slots. Pinned ERROR handles and partial
pairs are released. Policy re-evaluation of an unchanged snapshot does
not refresh pressure timestamps or count as another dwell event.

Diagnostics
-----------

* ``mem_latency/pmu_stats`` on each latency voter counts valid and invalid
  stall and WB measurements per core snapshot. Counts include warm-up and
  idle windows. ``group_pmu_failures`` counts allocation and observed PMU
  scheduling errors across that CPU group; a missing DT event or PMCEID
  bit does not count as an allocation failure.
* ``policyN/titan/r2_status`` shows lifetime entries/exits, the last decision
  reason, and freshness/age of the latest base sample consumed by that
  decision (``age_ms=-1`` if none). ``memlat_last_ts`` retains the latest
  consumed valid sample stamp in monotonic ns. R2 reasons are ``high_stall``,
  ``stall_writeback`` and ``stall_ipc_ratio``. ``gpu_active`` takes priority.
  These are policy decisions; another CPU on the policy may be responsible.
* ``ddr_sat_reason`` reports unresolved capacity, no fresh vote, below-band
  release, a below-ceiling vote, dwell, at-ceiling assertion or band hold.
  ``ddr_sat_active`` applies the same freshness check as the decision.
  Transitions are recorded when the next event or reset updates the latch.

DDR vote interpretation
------------------------

The hardware-filtered OPP table ceiling is 13732 in the devbw vote unit
(MiB/s, despite historical MB/s labels). The observed 6881 ``max_freq`` is
on the different ``cpu-llcc-ddr-bw`` / ``bw_hwmon`` client; both latency
voters were observed with ``max_freq=13732``.
Here the supported-hardware filter is ``BIT(ddr_type)``. It selects DT
entries for the DDR type; it does not measure or certify achievable DDR
throughput or firmware clock availability.

The values share a devbw vote unit, but represent different clients and
policies. Memlat emits a core-frequency-map-derived requested vote before
devfreq clamping, OPP resolution, ICC floors/uplift and provider aggregation.
It is neither measured throughput nor the final physical DDR rate.
The bw_hwmon limit is a policy ceiling, not a measured saturation point.

On the observed LPDDR4X phone, the live latency maps top out at 5161 and
7980, with ``boost_pct=60``. Their maximum boosted requests are therefore
8257 and 12768. Neither can initiate saturation at 13732 from a released
state, even with genuine HIGH pressure. An already asserted state can
still hold in the hysteresis band until a lower vote or stale data releases
it. These are observed-configuration bounds, not new governor constants.

Consequently, 6881 does not invalidate the resolved 13732 OPP ceiling and
does not imply that the latency vote reached that ceiling. Zero saturation
transitions can be correct. Three qualifying events assert saturation;
the 15% band holds down to 11673 inclusive at 13732. Each vote expires
after 300 ms. A fresh low vote cannot keep a stale high voter asserted.
An expired streak cannot carry across a silent gap. Do not raise
limits or inject votes to manufacture saturation. Effective physical
saturation needs correlated bandwidth/ICC/DDR measurements.

Bounded live commands
---------------------

Inspect without changing governors::

  adb devices -l
  export ANDROID_SERIAL=YOUR_8T_SERIAL
  adb shell getprop ro.product.device
  adb shell 'su -c sh' <<'SH'
  for d in /sys/class/devfreq/*llcc-ddr-lat; do
      echo "$d"
      cat "$d/governor" "$d/polling_interval" "$d/min_freq" "$d/max_freq"
  done
  for c in 0 4 7; do
      p=/sys/devices/system/cpu/cpufreq/policy$c
      echo "$p"
      cat "$p/scaling_governor"
      for f in stat_decisions stat_ipi_low stat_ipi_med stat_ipi_high \
               stat_regime_r1 stat_regime_r2 stat_regime_r3 \
               memlat_last_ts r2_status ddr_capacity ddr_sat_active \
               ddr_sat_reason ddr_sat_transitions; do
          echo "$f"; cat "$p/titan/$f"
      done
  done
  SH

Compile only the standalone profiling workload with an installed Android
NDK compiler (not the kernel toolchain), then copy it to temporary storage::

  "$ANDROID_NDK_HOME/toolchains/llvm/prebuilt/linux-x86_64/bin/aarch64-linux-android30-clang" \
      -O2 -Wall -Wextra -Werror tools/testing/selftests/titan/pmu_workload.c \
      -o /tmp/opencode/titan-s10-pmu-workload
  adb push /tmp/opencode/titan-s10-pmu-workload /data/local/tmp/
  adb shell chmod 755 /data/local/tmp/titan-s10-pmu-workload

With the GPU idle, compare per-policy deltas on the patched phone::

  bash tools/testing/selftests/titan/live-r2.sh 0
  bash tools/testing/selftests/titan/live-r2.sh 4
  bash tools/testing/selftests/titan/live-r2.sh 7

The script requires ``ro.product.device=kebab`` and exits on affinity or
governor mismatch. A positive memory-run delta needs repeatable correlation
with valid pressure in the trace. Check compute runs separately. Readouts
include background tasks, and the final decision can change after load ends.

Idle/system sampling and bounded compute, dependent-memory and write tests::

  adb shell 'su -c "simpleperf stat -a --cpu 0-7 --per-core -e r24 --duration 2"'
  adb shell 'su -c "/data/local/tmp/titan-s10-pmu-workload compute 0 2"'
  adb shell 'su -c "/data/local/tmp/titan-s10-pmu-workload memory 0 2"'
  adb shell 'su -c "/data/local/tmp/titan-s10-pmu-workload write 4 2"'
  adb shell 'su -c "simpleperf stat -a --cpu 0-3 --per-core -e re9 --duration 2"'
  adb shell 'su -c "simpleperf stat -a --cpu 4-7 --per-core --group r24,r16,r18 --duration 2"'

Use the same commands with CPU 4 or 7 where affinity is permitted.
Do not disable core_ctl, thermal protection or cpusets to force affinity.
This phone's simpleperf/taskset can fail affinity on big cores before
executing a 64-bit workload; run the 64-bit workload directly, not through
taskset. CPU7 differential workloads remain pending if it stays unavailable.
Check exit status and multiplexing/running-time diagnostics; a zero raw
counter alone is not proof of either support or genuine zero pressure.
Avoid running competing PMU profiling commands concurrently.

For GPU-heavy validation, launch the owner's existing GPU benchmark or game
manually, then read counter deltas and ``gpu_bound``. The synthetic CPU
workloads do not exercise the GPU and cannot prove R3 behavior on hardware.

Capture memlat without altering the global tracer or existing instances::

  adb shell 'su -c sh' <<'SH'
  set -e
  inst=/sys/kernel/tracing/instances/titan_verify_$$
  mkdir "$inst"
  trap 'echo 0 > "$inst/tracing_on"; echo 0 > "$inst/events/enable"; rmdir "$inst"' EXIT
  echo 64 > "$inst/buffer_size_kb"
  for e in memlat_cpu_sample memlat_dev_meas memlat_dev_update; do
      echo 1 > "$inst/events/power/$e/enable"
  done
  echo 1 > "$inst/tracing_on"
  /data/local/tmp/titan-s10-pmu-workload memory 0 2
  echo 0 > "$inst/tracing_on"
  cat "$inst/trace"
  SH

Post-build acceptance (owner-controlled)
---------------------------------------

1. Cold boot: the two DDR latency governors attach without manual writes;
   no PMU/locking/lifetime warnings; required counters continue on all CPUs.
2. Check both trace schemas, valid zero versus unavailable bits, event
   scheduling diagnostics and all three TITAN policy counters.
3. With GPU idle and corroborated pressure, IPI_HIGH and R2 must become
   reachable. With GPU active, R3 may dominate while IPI_HIGH still increments.
4. Repeat after owner-initiated suspend/resume, CPU hotplug, devfreq
   stop/start and Android power-mode changes. Verify baselines warm up
   rather than carrying pre-transition pressure.
5. Validate pinned contention without disabling other required consumers.
   Partial optional failure must keep instruction/cycle/miss telemetry alive.
6. Correlate latency votes, bw_hwmon, ICC and actual DDR measurements
   separately. A workload need not reach 13732, and R2 need not saturate DDR.

None of these patched-kernel hardware outcomes is established by the host
model or by profiling the pre-update running kernel.
