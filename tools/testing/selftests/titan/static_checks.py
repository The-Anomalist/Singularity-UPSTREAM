#!/usr/bin/env python3
"""TITAN §9 static checks - sysfs surface, bounds, snapshot, drift.

Deterministic grep/regex assertions over the committed source that are
cheaper or more precise to express statically than as runtime scenarios.
Complements scenarios.c; both must pass for the suite to be green.

Mandated coverage (findings-02-gpu-classification.md:336-338):
  F1/F2  feed_boost removal from the sysfs surface
  F7     the single-read snapshot (deterministic read-count assertion)

Checks:
  F1  feed_boost absent from the entire source file
  F2  titan_attributes[] == expected 33-attribute set + NULL, no feed_boost
  F3  TITAN_TUNABLE macro rejects out-of-range stores with -EINVAL
  F4  every TITAN_TUNABLE instantiation carries the documented bounds
  F5  gpu_active_window_ns_store clamps into [MIN, MAX]; default in range
  F6  titan_gpu_state has exactly two states (no boost band);
      titan_ipi_level has exactly three
  F7  single-read snapshot: titan_gpu_derive_state reads each global
      stamp exactly once and writes nothing (purity)
  F8  extract.py --check: generated artifacts match current source
  F9  WARN-only: TITAN_BOOST_STEPS_MAX defined but unreferenced (dead)
  F10 tunable defaults match the documented table

Usage: static_checks.py [--src PATH]
"""

import argparse
import os
import re
import subprocess
import sys

BASE = os.path.dirname(os.path.abspath(__file__))

# Original 31 attributes plus two section-10 diagnostic files.
EXPECTED_ATTRS = {
	"up_rate_limit_us", "down_rate_limit_us",
	"ipi_stall_med", "ipi_stall_high", "ipi_wb_high", "ipi_ratio_ceil",
	"not_a_bottleneck_level", "bounded_headroom", "drain_boost",
	"feed_level", "gpu_active_window_ns", "damp_window",
	"stat_decisions", "stat_pushes_fast", "stat_pushes_target",
	"stat_fast_rejects", "stat_regime_r1", "stat_regime_r2",
	"stat_regime_r3", "stat_ipi_low", "stat_ipi_med", "stat_ipi_high",
	"stat_damp_caps", "stat_stale_events", "stat_gpu_modifier",
	"memlat_last_ts", "gpu_last_ts", "gpu_bound",
	"ddr_capacity", "ddr_sat_active", "ddr_sat_transitions",
	"ddr_sat_reason", "r2_status",
}

# F4: documented per-tunable bounds (the §6.4 anti-multiplier rule:
# every tunable is bounded at the store).
EXPECTED_TUNABLE_BOUNDS = {
	"ipi_stall_med": ("0", "100"),
	"ipi_stall_high": ("0", "100"),
	"ipi_wb_high": ("0", "100"),
	"ipi_ratio_ceil": ("1", "20000"),
	"not_a_bottleneck_level": ("0", "100"),
	"bounded_headroom": ("0", "TITAN_OPP_SCAN_MAX"),
	"drain_boost": ("0", "TITAN_OPP_SCAN_MAX"),
	"feed_level": ("0", "100"),
	"damp_window": ("0", "TITAN_DAMP_RING_SIZE"),
}

# F10: documented defaults (init path, cpufreq_titan.c:2755-2790).
EXPECTED_DEFAULTS = [
	r"tunables->ipi_stall_med = 15;",
	r"tunables->ipi_stall_high = 30;",
	r"tunables->ipi_wb_high = 50;",
	r"tunables->ipi_ratio_ceil = 10;",
	r"tunables->not_a_bottleneck_level = 50;",
	r"tunables->bounded_headroom = 1;",
	r"tunables->drain_boost = 1;",
	r"tunables->feed_level = 50;",
	r"tunables->gpu_active_window_ns = 20ULL \* NSEC_PER_MSEC;",
	r"tunables->damp_window = 4;",
	r"tunables->up_rate_limit_us =\n\t\tmax\(100U, "
	r"cpufreq_policy_transition_delay_us\(policy\)\);",
	r"tunables->down_rate_limit_us =\n\t\tmax\(1000U, "
	r"cpufreq_policy_transition_delay_us\(policy\)\);",
]


class Results:
	def __init__(self):
		self.passed = 0
		self.failed = 0
		self.warnings = 0

	def ok(self, fid, msg):
		self.passed += 1
		print("  %s PASS - %s" % (fid, msg))

	def fail(self, fid, msg):
		self.failed += 1
		print("  %s FAIL - %s" % (fid, msg))

	def warn(self, fid, msg):
		self.warnings += 1
		print("  %s WARN - %s" % (fid, msg))


def match_brace(text, open_idx):
	"""Index of '}' matching '{' at open_idx (comment/string aware)."""
	depth = 0
	i = open_idx
	n = len(text)
	while i < n:
		c = text[i]
		if c == "/" and text[i + 1:i + 2] == "/":
			j = text.find("\n", i)
			i = n if j == -1 else j
			continue
		if c == "/" and text[i + 1:i + 2] == "*":
			j = text.find("*/", i + 2)
			i = n if j == -1 else j + 2
			continue
		if c in "\"'":
			i += 1
			while i < n and text[i] != c:
				i += 2 if text[i] == "\\" else 1
			i += 1
			continue
		if c == "{":
			depth += 1
		elif c == "}":
			depth -= 1
			if depth == 0:
				return i
		i += 1
	return -1


def function_body(text, name):
	"""Verbatim definition body of `name` (signature through closing brace)."""
	pat = re.compile(r"^[A-Za-z_][\w \t\*]*?\b" + re.escape(name) +
			 r"\s*\(", re.M)
	for m in pat.finditer(text):
		# find the parameter-list close, then the body brace
		depth = 0
		i = m.end() - 1
		while i < len(text):
			if text[i] == "(":
				depth += 1
			elif text[i] == ")":
				depth -= 1
				if depth == 0:
					break
			elif text[i] == "/" and text[i + 1:i + 2] == "*":
				j = text.find("*/", i + 2)
				i = j + 2
				continue
			i += 1
		j = i + 1
		while j < len(text) and text[j] in " \t\n":
			j += 1
		if j < len(text) and text[j] == "{":
			end = match_brace(text, j)
			if end != -1:
				return text[m.start():end + 1]
	raise SystemExit("static_checks: function not found: %s" % name)

def check_f1_f2_feed_boost(src_path, r):
	"""F1: feed_boost absent file-wide.  F2: attribute array contents."""
	src = open(src_path, encoding="utf-8").read()

	n = src.count("feed_boost")
	if n == 0:
		r.ok("F1", "feed_boost absent from cpufreq_titan.c (0 occurrences)")
	else:
		r.fail("F1", "feed_boost still present: %d occurrence(s)" % n)

	m = re.search(r"static\s+struct\s+attribute\s*\*\s*titan_attributes\s*\[\s*\]\s*=\s*\{",
		      src)
	if not m:
		r.fail("F2", "titan_attributes[] not found")
		return
	start = m.end() - 1
	end = match_brace(src, start)
	body = src[start:end + 1]

	names = set(re.findall(r"&(\w+)\.attr", body))
	missing = sorted(EXPECTED_ATTRS - names)
	extra = sorted(names - EXPECTED_ATTRS)
	if missing or extra:
		r.fail("F2", "titan_attributes[] mismatch: missing=%s extra=%s"
		       % (missing, extra))
	else:
		r.ok("F2", "titan_attributes[] == expected %d attributes, no feed_boost"
		       % len(EXPECTED_ATTRS))


def check_f3_tunable_macro(src_path, r):
	"""F3: TITAN_TUNABLE store rejects out-of-range with -EINVAL.
	The guard lives in the macro definition itself (all 9 instantiations
	inherit it verbatim)."""
	src = open(src_path, encoding="utf-8").read()
	m = re.search(r"^#define\s+TITAN_TUNABLE\(name,\s*lo,\s*hi\)", src, re.M)
	if not m:
		r.fail("F3", "TITAN_TUNABLE(name, lo, hi) macro definition not found")
		return
	# macro body runs to the first line without a trailing backslash
	body = []
	for line in src[m.end():].split("\n"):
		body.append(line)
		if not line.rstrip().endswith("\\"):
			break
	mbody = "\n".join(body)
	if "value < (lo) || value > (hi)" not in mbody or "return -EINVAL" not in mbody:
		r.fail("F3", "TITAN_TUNABLE macro missing range guard or -EINVAL")
	else:
		r.ok("F3", "TITAN_TUNABLE macro guards (lo, hi) -> -EINVAL")


def check_f4_tunable_bounds(src_path, r):
	"""F4: every tunable instantiation carries documented bounds."""
	src = open(src_path, encoding="utf-8").read()
	# TITAN_TUNABLE(name, lo, hi) - grab all line-start invocations
	# (the #define line is excluded by the ^ anchor).
	insts = re.findall(r"^TITAN_TUNABLE\s*\(\s*(\w+)\s*,\s*([^,()]+?)\s*,\s*([^,()]+?)\s*\)\s*$",
			   src, re.M)
	seen = {}
	for attr, lo, hi in insts:
		seen[attr] = (lo.strip(), hi.strip())

	bad = []
	for field, (lo, hi) in EXPECTED_TUNABLE_BOUNDS.items():
		if field not in seen:
			bad.append("%s: no instantiation" % field)
		elif seen[field] != (lo, hi):
			bad.append("%s: bounds (%s, %s) != (%s, %s)"
				   % (field, seen[field][0], seen[field][1], lo, hi))
	# up/down rate limits are max(...)-clamped stores, not TITAN_TUNABLE;
	# they get F5-style dedicated checks below.
	if bad:
		r.fail("F4", "tunable bound mismatch: " + "; ".join(bad))
	else:
		r.ok("F4", "all %d documented tunable bounds present" %
		       len(EXPECTED_TUNABLE_BOUNDS))


def check_f5_gpu_window_store(src_path, r):
	"""F5: gpu_active_window_ns_store clamps into [MIN, MAX]."""
	src = open(src_path, encoding="utf-8").read()
	body = re.sub(r"\s+", " ", function_body(src, "gpu_active_window_ns_store"))
	if "clamp(value, (u64)TITAN_GPU_WINDOW_MIN_NS, (u64)TITAN_GPU_WINDOW_MAX_NS)" not in body:
		r.fail("F5", "gpu_active_window_ns_store does not clamp into [MIN, MAX]")
	else:
		r.ok("F5", "gpu_active_window_ns_store clamps into [MIN, MAX]")

	# rate-limit stores reject absurd values
	for fn in ("up_rate_limit_us_store", "down_rate_limit_us_store"):
		b = function_body(src, fn)
		if "value > TITAN_RATE_LIMIT_MAX_US" not in b or "return -EINVAL" not in b:
			r.fail("F5", "%s missing TITAN_RATE_LIMIT_MAX_US guard" % fn)
		else:
			r.ok("F5", "%s guards TITAN_RATE_LIMIT_MAX_US -> -EINVAL" % fn)


def check_f6_enum_sizes(src_path, r):
	"""F6: GPU state enum has exactly two states (no boost band);
	IPI level enum has exactly three."""
	src = open(src_path, encoding="utf-8").read()

	gpu = re.search(r"enum\s+titan_gpu_state\s*\{([^}]*)\}", src)
	if not gpu:
		r.fail("F6", "enum titan_gpu_state not found")
	else:
		enumerators = [e for e in re.findall(r"\b(TITAN_GPU_\w+)", gpu.group(1))]
		if sorted(enumerators) == ["TITAN_GPU_ACTIVE", "TITAN_GPU_IDLE"]:
			r.ok("F6", "titan_gpu_state == {IDLE, ACTIVE} (no boost band)")
		else:
			r.fail("F6", "titan_gpu_state unexpected: %s" % enumerators)

	ipi = re.search(r"enum\s+titan_ipi_level\s*\{([^}]*)\}", src)
	if not ipi:
		r.fail("F6", "enum titan_ipi_level not found")
	else:
		enumerators = [e for e in re.findall(r"\b(TITAN_IPI_\w+)", ipi.group(1))]
		if sorted(enumerators) == ["TITAN_IPI_HIGH", "TITAN_IPI_LOW", "TITAN_IPI_MED"]:
			r.ok("F6", "titan_ipi_level == {LOW, MED, HIGH}")
		else:
			r.fail("F6", "titan_ipi_level unexpected: %s" % enumerators)


def check_f7_single_read_snapshot(src_path, r):
	"""F7 (mandated): single-read snapshot of titan_gpu timestamps in
	titan_gpu_derive_state() - each global stamp read exactly once and
	no writes to titan_gpu.* inside the decision function."""
	src = open(src_path, encoding="utf-8").read()
	body = function_body(src, "titan_gpu_derive_state")

	bad = []
	for field in ("last_submit_ts", "last_retire_ts"):
		n = len(re.findall(r"titan_gpu\.%s" % field, body))
		if n != 1:
			bad.append("%s read %d times (want 1)" % (field, n))
	# purity: no assignments of the form titan_gpu.<field> = (the
	# function only reads the stamps and returns a state).
	writes = re.findall(r"titan_gpu\.\w+\s*(?:=[^=]|\+\+|--|\+=|-=)", body)
	if writes:
		bad.append("writes to titan_gpu.* found: %s" % writes)
	if bad:
		r.fail("F7", "single-read snapshot violated: " + "; ".join(bad))
	else:
		r.ok("F7", "titan_gpu_derive_state: single read of each stamp, pure")


def check_f8_extract_drift(src_path, r):
	"""F8: generated extraction artifacts match the current source
	(extract.py --check runs the same comparison run.sh uses)."""
	here = BASE
	rc = subprocess.call(["python3", os.path.join(here, "extract.py"),
			      "--src", src_path, "--check"],
			     stdout=subprocess.DEVNULL,
			     stderr=subprocess.DEVNULL)
	if rc == 0:
		r.ok("F8", "extract.py --check: generated artifacts match source")
	else:
		r.fail("F8", "extract.py --check failed (source drifted from generated/)")


def check_f9_dead_define(src_path, r):
	"""F9: WARN-only observation - TITAN_BOOST_STEPS_MAX defined but
	unreferenced.  Recorded in findings; no source change in §9."""
	src = open(src_path, encoding="utf-8").read()
	defined = re.search(r"^#define\s+TITAN_BOOST_STEPS_MAX\b", src, re.M)
	uses = len(re.findall(r"\bTITAN_BOOST_STEPS_MAX\b", src)) - (1 if defined else 0)
	if defined and uses == 0:
		r.warn("F9", "TITAN_BOOST_STEPS_MAX defined but unreferenced (dead define; §9 observation, no action)")
	elif not defined:
		r.ok("F9", "TITAN_BOOST_STEPS_MAX no longer present (observation resolved)")
	else:
		r.warn("F9", "TITAN_BOOST_STEPS_MAX referenced %d time(s) - reclassify" % uses)


def check_f10_defaults(src_path, r):
	"""F10: documented defaults present in the init path."""
	src = open(src_path, encoding="utf-8").read()
	bad = []
	for pat in EXPECTED_DEFAULTS:
		if not re.search(pat, src):
			bad.append(pat)
	if bad:
		r.fail("F10", "defaults not found: %s" % bad)
	else:
		r.ok("F10", "all %d documented defaults present" % len(EXPECTED_DEFAULTS))


def main():
	ap = argparse.ArgumentParser(description=__doc__)
	ap.add_argument("--src", default=os.path.join(BASE, "..", "..", "..", "..",
		"kernel", "sched", "cpufreq_titan.c"))
	args = ap.parse_args()
	src_path = os.path.abspath(args.src)
	if not os.path.exists(src_path):
		print("static_checks: source not found: %s" % src_path)
		return 2

	print("TITAN §9 deterministic validation - static checks")
	print("source: %s\n" % src_path)

	r = Results()
	check_f1_f2_feed_boost(src_path, r)
	check_f3_tunable_macro(src_path, r)
	check_f4_tunable_bounds(src_path, r)
	check_f5_gpu_window_store(src_path, r)
	check_f6_enum_sizes(src_path, r)
	check_f7_single_read_snapshot(src_path, r)
	check_f8_extract_drift(src_path, r)
	check_f9_dead_define(src_path, r)
	check_f10_defaults(src_path, r)

	print("\n%d passed, %d failed, %d warnings" %
	      (r.passed, r.failed, r.warnings))
	if r.failed:
		print("RESULT: FAIL")
		return 1
	print("RESULT: PASS")
	return 0


if __name__ == "__main__":
	sys.exit(main())
