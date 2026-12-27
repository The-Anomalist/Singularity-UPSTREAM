#!/usr/bin/env bash
# TITAN sections 9-10 deterministic validation suite - orchestrator.
#
# Stages (all must pass for SUITE: PASS):
#   S1  drift guard   - extract.py --check: generated/ artifacts must match
#                       the committed source byte-for-byte (no silent drift)
#   S2  compile       - host gcc -Wall -Werror -std=gnu11 over scenarios.c
#                       (verbatim-extracted decision functions + stubs)
#   S3  scenarios     - run the compiled scenario tests (Groups A-E)
#   S4  static checks - sysfs surface / bounds / snapshot / provenance
#   S5  memlat model - current driver code, perf/lifecycle faults, ASan/UBSan
#   S6  integration  - narrowly scoped DTS, validity and preservation checks
#   S7  drift test   - real content mutation must fail the extraction guard
#
# Logs land in TITAN_RESULTS_DIR with a UTC timestamp.
# Usage: ./run.sh [--src PATH]
set -u
set -o pipefail

cd "$(dirname "$0")" || exit 2

SRC=../../../../kernel/sched/cpufreq_titan.c
while [ $# -gt 0 ]; do
	case "$1" in
		--src) SRC="$2"; shift 2 ;;
		*) echo "run.sh: unknown argument: $1" >&2; exit 2 ;;
	esac
done

STAMP=$(date -u +%Y%m%dT%H%M%SZ)
RESULTS=${TITAN_RESULTS_DIR:-/tmp/opencode/titan-validation}
mkdir -p "$RESULTS"
BIN="$RESULTS/titan-scenarios-$STAMP-$$"

rc_suite=0

echo "== TITAN §9–10 validation suite  ($STAMP) =="
echo "   source: $SRC"
echo

# --- S1: drift guard --------------------------------------------------------
echo "-- S1: extraction drift guard"
if python3 extract.py --check --src "$SRC" 2>&1 | tee "$RESULTS/drift-$STAMP.log"; then
	echo "   S1: PASS"
else
	echo "   S1: FAIL (source drifted from generated/; re-run extract.py deliberately)"
	rc_suite=1
fi
echo

# --- S2: compile ------------------------------------------------------------
echo "-- S2: host compile (gcc -Wall -Werror -std=gnu11)"
if gcc -std=gnu11 -Wall -Werror -O1 -o "$BIN" scenarios.c \
	2>&1 | tee "$RESULTS/compile-$STAMP.log"; then
	if [ -x "$BIN" ]; then
		echo "   S2: PASS"
	else
		echo "   S2: FAIL (no binary produced)"
		rc_suite=1
	fi
else
	echo "   S2: FAIL"
	rc_suite=1
fi
echo

# --- S3: scenario tests -----------------------------------------------------
echo "-- S3: scenario tests"
if [ -x "$BIN" ]; then
	if "$BIN" 2>&1 | tee "$RESULTS/scenarios-$STAMP.log"; then
		echo "   S3: PASS"
	else
		echo "   S3: FAIL"
		rc_suite=1
	fi
else
	echo "   S3: SKIP (compile failed)"
	rc_suite=1
fi
echo

# --- S4: static checks ------------------------------------------------------
echo "-- S4: static checks"
if python3 static_checks.py --src "$SRC" 2>&1 | tee "$RESULTS/static-$STAMP.log"; then
	echo "   S4: PASS"
else
	echo "   S4: FAIL"
	rc_suite=1
fi
echo

# --- summary ----------------------------------------------------------------
echo "-- S5: memlat lifecycle/perf fault model (ASan/UBSan)"
if python3 memlat_test.py 2>&1 | tee "$RESULTS/memlat-$STAMP.log"; then
	echo "   S5: PASS"
else
	echo "   S5: FAIL"
	rc_suite=1
fi
echo
echo "-- S6: hardware integration source contracts"
if python3 integration_checks.py 2>&1 | tee "$RESULTS/integration-$STAMP.log"; then
	echo "   S6: PASS"
else
	echo "   S6: FAIL"
	rc_suite=1
fi
echo

echo "-- S7: negative drift self-test"
if python3 drift_test.py 2>&1 | tee "$RESULTS/drift-negative-$STAMP.log"; then
	echo "   S7: PASS"
else
	echo "   S7: FAIL"
	rc_suite=1
fi
echo

# --- summary ----------------------------------------------------------------
if [ "$rc_suite" -eq 0 ]; then
	echo "SUITE: PASS"
else
	echo "SUITE: FAIL"
fi
exit "$rc_suite"
