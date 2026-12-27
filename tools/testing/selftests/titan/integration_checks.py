#!/usr/bin/env python3
"""Source contracts for the section-10 wiring, separate from hardware tests."""
from pathlib import Path
import re
import subprocess
from extract import extract_function, match_brace

ROOT = Path(__file__).resolve().parents[4]
# The closed sections 1-9 state, not a moving HEAD. Committing section 10
# must not make the expected two-default delta disappear from this check.
BASE_REV = "1182c45f0da753a7f18a99b5e96df27de8263eb0"
titan = (ROOT / "kernel/sched/cpufreq_titan.c").read_text()
mon = (ROOT / "drivers/devfreq/arm-memlat-mon.c").read_text()
gov = (ROOT / "drivers/devfreq/governor_memlat.c").read_text()
dts = (ROOT / "arch/arm64/boot/dts/vendor/qcom/kona.dtsi").read_text()
v2 = (ROOT / "arch/arm64/boot/dts/vendor/qcom/kona-v2.dtsi").read_text()
llcc = (ROOT / "drivers/perf/qcom_llcc_pmu.c").read_text()
trace = (ROOT / "include/trace/events/power.h").read_text()
devbw = (ROOT / "drivers/devfreq/devfreq_devbw.c").read_text()
base = subprocess.check_output(
    ["git", "-C", str(ROOT), "show", BASE_REV + ":kernel/sched/cpufreq_titan.c"],
    text=True,
)
checks = 0


def check(ok, message):
    global checks
    checks += 1
    if not ok:
        raise SystemExit("FAIL: " + message)
    print("PASS:", message)


def node(text, label):
    match = re.search(r"\b" + re.escape(label) + r":\s*[^{}]+\{", text)
    assert match, label
    start = match.end() - 1
    return text[start:match_brace(text, start) + 1]


for label in ("cpu0_llcc_ddr_lat", "cpu4_llcc_ddr_lat"):
    check('governor = "mem_latency";' in node(dts, label), label + " persistent governor")
baseline_dts = subprocess.check_output(
    ["git", "-C", str(ROOT), "show", BASE_REV + ":arch/arm64/boot/dts/vendor/qcom/kona.dtsi"],
    text=True,
)
old_governors = re.findall(r'governor = "[^"]+";', baseline_dts)
new_governors = re.findall(r'governor = "[^"]+";', dts)
check(len(old_governors) == len(new_governors) and
      sum(a != b for a, b in zip(old_governors, new_governors)) == 2,
      "exactly two DTS governor defaults changed")
for label in ("cpu0_llcc_ddr_latmon", "cpu4_llcc_ddr_latmon"):
    text = node(dts, label)
    check("qcom,access-ev = <0x16>;" in text and "qcom,wb-ev = <0x18>;" in text,
          label + " paired L2 access/writeback events")
    check("qcom,stall-telemetry;" in text, label + " explicitly opts into stall telemetry")
    check("qcom,cachemiss-ev = <0x2A>;" in text and
          'qcom,cachemiss-ev = <0x1000>;' in v2.split('&' + label + ' {')[1].split('}')[0],
          label + " preserves base L3 refill and v2 LLCC selection")
check("memlat_event_type(cpu_grp, event_id) == -EPROBE_DEFER" in mon and
      "WRITE_ONCE(llcc_perf_type, llccpmu->pmu.type)" in llcc,
      "v2 waits for LLCC PMU registration before publishing its monitor")
check(dts.count("qcom,stall-telemetry;") == 2,
      "no other Kona memlat consumer opts into new stall behavior")
silver = node(dts, "cpu0_memlat_cpugrp")
gold = node(dts, "cpu4_memlat_cpugrp")
check("qcom,stall-ev = <0xe9>;" in silver and "qcom,stall-is-backend;" not in silver,
      "Silver selects load-cache stalls, not generic backend")
check("qcom,stall-ev = <0x24>;" in gold and "qcom,stall-is-backend;" in gold,
      "Gold/Prime backend semantics explicitly tagged")
check("qcom,pmu-common-events;" in silver and "qcom,pmu-common-events;" in gold,
      "both implementations request target-CPU event validation")
getfreq = extract_function(gov, "devfreq_memlat_get_freq")
check("min_t(unsigned long, ratio, U32_MAX)" in getfreq,
      "wide instruction/miss ratio cannot wrap into false low-ratio pressure")
check(getfreq.index("trace_memlat_dev_meas(") < getfreq.index(
      "if (!hw->core_stats[i].sample_valid)"),
      "invalid samples reach tracepoint instead of leaving old pressure cached")
for flag in ("MEMLAT_SAMPLE_VALID", "MEMLAT_STALL_VALID",
             "MEMLAT_WB_VALID", "MEMLAT_STALL_BACKEND"):
    check(flag in getfreq and flag in titan, flag + " producer/consumer wiring")
check("unsigned int ratio, unsigned int valid)" in trace and
      "unsigned int ratio, unsigned int valid)" in titan,
      "tracepoint and TITAN callback have matching validity argument")
nextfreq = extract_function(titan, "titan_next_freq")
check("titan_classify_pressure(" in nextfreq and
      "titan_stall_usable(tun, valid, dev_ratio)" in nextfreq,
      "live decision path calls validity/corroboration helpers")
check("if (have_stall)\n\t\ttitan_damp_push(" in nextfreq,
      "unavailable stall cannot evict valid damping observations with zero")
for name in ("titan_gpu_derive_state", "titan_damp_cap"):
    check(extract_function(titan, name) == extract_function(base, name),
          name + " unchanged from section-9 HEAD")
check(re.findall(r"^#define TITAN_.*", titan, re.M) ==
      re.findall(r"^#define TITAN_.*", base, re.M),
      "all TITAN constants/threshold bounds unchanged")
start = extract_function(mon, "start_hwmon")
check(start.index("free_optional_events(") < start.index("init_common_evs(") and
      start.index("mon->miss_ev_id, attr)") < start.index("init_optional_events("),
      "required events precede optional allocation")
check("goto rollback" not in extract_function(mon, "init_optional_events"),
      "optional event failure cannot roll back monitor initialization")
for fn in ("gov_suspend", "gov_resume"):
    text = extract_function(gov, fn)
    call = text.index("hw->reset_hwmon(hw)")
    # No df->lock is held at the resetting call site.
    before = text[:call]
    check(before.count("mutex_lock(&df->lock)") ==
          before.count("mutex_unlock(&df->lock)"), fn + " reset outside df lock")
check("return -EPROBE_DEFER;" in extract_function(gov, "gov_start") and
      devbw.index("!memlat_target_ready(dev->of_node)") <
      devbw.index("dev_pm_opp_of_add_table(dev)") and
      "node->hw->of_node == target" in extract_function(gov, "memlat_target_ready"),
      "cold-probe monitor/governor ordering uses deferred probe")
check('devfreq_add_device(dev, p, "performance", NULL)' in devbw,
      "required PMU failure retains a switchable performance voter")
check("if (tp->telemetry_registered)" in extract_function(titan, "titan_stop"),
      "failed registrations cannot drop another policy's reference")
check("read_seqretry(" in nextfreq and "write_seqlock_irqsave(" in
      extract_function(titan, "titan_start"), "restart and sample overlap guarded")
check("hw->new_sample" in getfreq and "memlat_invalidate(df)" in
      extract_function(gov, "stop_monitor"), "no pressure refresh after stop or replay")
check("dev_pm_opp_find_freq_floor(dev, &rate)" in
      extract_function(titan, "titan_bw_resolve_workfn"),
      "DDR capacity from supported hardware OPP ceiling")
print(f"integration: {checks} source checks PASS (not runtime proof)")
