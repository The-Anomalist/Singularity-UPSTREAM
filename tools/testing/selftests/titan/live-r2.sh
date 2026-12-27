#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# Opt-in only. Run after the owner's bootimage install and workload upload.
set -euo pipefail

cpu=${1:-0}
case "$cpu" in
	0|4|7) ;;
	*) echo "Usage: bash live-r2.sh [0|4|7]" >&2; exit 2 ;;
esac
device=$(adb shell getprop ro.product.device | tr -d '\r')
if [[ $device != kebab ]]; then
	echo "Expected kebab, found '$device'. Check ANDROID_SERIAL." >&2
	exit 1
fi

adb shell "su -c 'sh -s -- $cpu'" <<'SH'
set -eu
cpu=$1
base=/sys/devices/system/cpu/cpufreq/policy$cpu
p=$base/titan
load=/data/local/tmp/titan-s10-pmu-workload
test "$(cat "$base/scaling_governor")" = titan
test -r "$p/r2_status"
test -x "$load"
for cluster in 0 4; do
	d=/sys/class/devfreq/soc:qcom,cpu$cluster-llcc-ddr-lat
	test "$(cat "$d/governor")" = mem_latency
	cat "$d/mem_latency/pmu_stats"
done
for mode in compute memory write; do
	high=$(cat "$p/stat_ipi_high")
	r1=$(cat "$p/stat_regime_r1")
	r2=$(cat "$p/stat_regime_r2")
	r3=$(cat "$p/stat_regime_r3")
	"$load" "$mode" "$cpu" 2
	echo "IPI_HIGH delta=$(( $(cat "$p/stat_ipi_high") - high ))"
	echo "R1 delta=$(( $(cat "$p/stat_regime_r1") - r1 ))"
	echo "R2 delta=$(( $(cat "$p/stat_regime_r2") - r2 ))"
	echo "R3 delta=$(( $(cat "$p/stat_regime_r3") - r3 ))"
	cat "$p/r2_status" "$p/ddr_sat_reason"
done
for cluster in 0 4; do
	cat "/sys/class/devfreq/soc:qcom,cpu$cluster-llcc-ddr-lat/mem_latency/pmu_stats"
done
SH
