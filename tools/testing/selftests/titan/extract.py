#!/usr/bin/env python3
"""Mechanical extractor for the TITAN section-9 deterministic validation
harness.

Extracts the pure decision functions, their supporting types, constants and
data declarations VERBATIM from the committed kernel source, so the host
harness tests literally-committed code rather than a hand copy.  Emits:

  generated/titan_extracted_defs.inc   - defines, enums, structs, data decls
  generated/titan_extracted_funcs.inc  - the extracted functions
  generated/manifest.json              - provenance (file, line range, sha256)

Fidelity guarantees:
  * Function/struct/enum bodies are captured by comment- and string-aware
    brace matching, never by line counts.
  * Every emitted item is byte-identical to its source range.
  * --check re-extracts and diffs against the existing generated files, so
    any source drift fails the harness (static_checks.py F8).

The extracted functions reference only:
  - the TITAN_* constants and types extracted here,
  - the mult_frac macro (extracted verbatim from include/linux/kernel.h),
  - trimmed harness stubs (stubs_mid.h) for struct titan_policy /
    titan_tunables / titan_cpu carrying exactly the fields the extracted
    code touches - a missing or misnamed field fails the harness compile.

Usage:
  extract.py [--src PATH] [--kernel-h PATH] [--out DIR] [--check]
"""

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys

BASE = os.path.dirname(os.path.abspath(__file__))


def rel(p):
	"""cwd-independent path for manifest recording: relative to this
	validation directory, so --check results never depend on where the
	harness is invoked from."""
	return os.path.relpath(os.path.abspath(p), BASE)

# ---------------------------------------------------------------------------
# Extraction manifest.
# ---------------------------------------------------------------------------

FUNC_NAMES = [
	# DDR saturation state machine (findings-01 fix design)
	"titan_bw_fresh_vote",
	"titan_bw_release_floor",
	"titan_bw_expire",
	"titan_bw_sat_state_machine",
	"titan_bw_domain_saturated",
	"titan_bw_reason",
	# GPU two-state derivation (findings-02 F2-b)
	"titan_gpu_derive_state",
	# Damping ring writer (scenarios fill the ring through the real writer)
	"titan_damp_push",
	# Per-CPU IPC advisory (fail-safe on stale/invalid telemetry)
	"titan_ipc_hint",
	# Interconnect Pressure Index classification
	"titan_classify_ipi",
	# Diminishing-returns damping cap
	"titan_damp_cap",
	"titan_stall_usable",
	"titan_classify_pressure",
	"titan_classify_regime",
	"titan_record_r2",
	"titan_is_ddr_dev_name",
	"titan_ddr_vote_slot",
	"titan_memlat_cpu_probe",
	"titan_memlat_dev_probe",
	"titan_memlat_dev_update_probe",
	"titan_telemetry_get",
	"titan_telemetry_put",
	"titan_next_freq",
]

STRUCT_NAMES = ["titan_bw_vote_slot", "titan_damp_entry", "titan_gpu"]
ENUM_NAMES = ["titan_ipi_level", "titan_gpu_state", "titan_regime"]

# Data declarations (verbatim single/dual-line statements).
DATA_DECL_PATTERNS = [
	r"static struct titan_bw_vote_slot titan_bw_slots\[TITAN_DDR_VOTE_SLOTS\][^;]*;",
	r"static struct \{[^{}]*\} titan_bw_sat __read_mostly;",
	r"static struct titan_gpu titan_gpu;",
]


def match_brace(text, open_idx):
	"""Index of the '}' matching the '{' at open_idx, comment/string aware."""
	assert text[open_idx] == "{"
	depth = 0
	i = open_idx
	n = len(text)
	while i < n:
		c = text[i]
		if c == "/" and i + 1 < n and text[i + 1] == "/":
			j = text.find("\n", i)
			if j == -1:
				return -1
			i = j
			continue
		if c == "/" and i + 1 < n and text[i + 1] == "*":
			j = text.find("*/", i + 2)
			if j == -1:
				return -1
			i = j + 2
			continue
		if c == '"' or c == "'":
			quote = c
			i += 1
			while i < n:
				if text[i] == "\\":
					i += 2
					continue
				if text[i] == quote:
					break
				i += 1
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


def match_paren(text, open_idx):
	"""Index of the ')' matching the '(' at open_idx, comment aware."""
	assert text[open_idx] == "("
	depth = 0
	i = open_idx
	n = len(text)
	while i < n:
		c = text[i]
		if c == "/" and i + 1 < n and text[i + 1] == "/":
			j = text.find("\n", i)
			if j == -1:
				return -1
			i = j
			continue
		if c == "/" and i + 1 < n and text[i + 1] == "*":
			j = text.find("*/", i + 2)
			if j == -1:
				return -1
			i = j + 2
			continue
		if c == "(":
			depth += 1
		elif c == ")":
			depth -= 1
			if depth == 0:
				return i
		i += 1
	return -1


def skip_ws_comments(text, i):
	"""Advance past whitespace and comments."""
	n = len(text)
	while i < n:
		if text[i].isspace():
			i += 1
			continue
		if text[i] == "/" and i + 1 < n and text[i + 1] == "/":
			j = text.find("\n", i)
			i = n if j == -1 else j
			continue
		if text[i] == "/" and i + 1 < n and text[i + 1] == "*":
			j = text.find("*/", i + 2)
			if j == -1:
				return n
			i = j + 2
			continue
		break
	return i


def extract_function(text, name):
	"""Verbatim text of the definition of `name` (signature through close).

	Prototypes and call sites are skipped: a candidate match only counts
	when a '{' body follows the parameter list.
	"""
	pat = re.compile(r"^[A-Za-z_][\w \t\n\*]*?\b" + re.escape(name) + r"\s*\(",
			 re.M)
	for m in pat.finditer(text):
		close = match_paren(text, m.end() - 1)
		if close == -1:
			continue
		i = skip_ws_comments(text, close + 1)
		if i < len(text) and text[i] == "{":
			end = match_brace(text, i)
			if end == -1:
				continue
			return text[m.start():end + 1]
	raise SystemExit("extract: function not found: %s" % name)


def _term_semicolon(text, end):
	"""Extend a body ending at '}' (index end) over a trailing ';'."""
	j = end + 1
	while j < len(text) and text[j] in " \t":
		j += 1
	if j < len(text) and text[j] == ";":
		return j + 1
	return end + 1


def extract_struct(text, name):
	pat = re.compile(r"^struct\s+" + re.escape(name) + r"\s*\{", re.M)
	m = pat.search(text)
	if not m:
		raise SystemExit("extract: struct not found: %s" % name)
	open_idx = text.index("{", m.start())
	end = match_brace(text, open_idx)
	if end == -1:
		raise SystemExit("extract: struct brace mismatch: %s" % name)
	return text[m.start():_term_semicolon(text, end)]


def extract_enum(text, name):
	pat = re.compile(r"^enum\s+" + re.escape(name) + r"\s*\{", re.M)
	m = pat.search(text)
	if not m:
		raise SystemExit("extract: enum not found: %s" % name)
	open_idx = text.index("{", m.start())
	end = match_brace(text, open_idx)
	if end == -1:
		raise SystemExit("extract: enum brace mismatch: %s" % name)
	return text[m.start():_term_semicolon(text, end)]


def extract_titan_defines(text):
	"""All single-line scalar `#define TITAN_*` entries, verbatim.

	Multi-line macros (trailing backslash, e.g. TITAN_TUNABLE) are excluded:
	the harness does not compile the sysfs store machinery.
	"""
	out = []
	for line in text.splitlines():
		if re.match(r"^#define\s+TITAN_\w+", line) and not line.endswith("\\"):
			out.append(line)
	return out


def extract_data_decls(text):
	out = []
	for pat in DATA_DECL_PATTERNS:
		m = re.search(pat, text, re.S)
		if not m:
			raise SystemExit("extract: data decl not found: %s" % pat)
		out.append(m.group(0))
	return out


def extract_mult_frac(text):
	"""The full mult_frac macro (backslash continuations included)."""
	m = re.search(r"^#define mult_frac\b", text, re.M)
	if not m:
		raise SystemExit("extract: mult_frac not found")
	start = m.start()
	lines = text[start:].splitlines()
	end = 0
	for idx, line in enumerate(lines):
		end += len(line) + 1
		if not line.endswith("\\"):
			break
	return text[start:start + end].rstrip("\n")


def line_of(text, offset):
	return text.count("\n", 0, offset) + 1


def sha256(s):
	return hashlib.sha256(s.encode()).hexdigest()


def git_provenance(path):
	d = os.path.dirname(os.path.abspath(path))
	try:
		head = subprocess.check_output(
			["git", "-C", d, "rev-parse", "HEAD"],
			text=True, stderr=subprocess.DEVNULL).strip()
		status = subprocess.check_output(
			["git", "-C", d, "status", "--porcelain", "--",
			 os.path.basename(path)], text=True,
			stderr=subprocess.DEVNULL).strip()
		return {"git_head": head, "dirty": bool(status)}
	except Exception:
		return {"git_head": "unknown", "dirty": None}


def generate(src_path, kernel_h_path):
	with open(src_path) as f:
		src = f.read()
	with open(kernel_h_path) as f:
		khdr = f.read()

	items = []          # manifest entries
	defs_parts = []     # emitted text blocks for the defs file
	funcs_parts = []    # emitted text blocks for the funcs file

	def add(kind, name, text, file_text, file_label):
		off = file_text.index(text)
		items.append({
			"kind": kind,
			"name": name,
			"file": file_label,
			"start_line": line_of(file_text, off),
			"end_line": line_of(file_text, off + len(text) - 1),
			"sha256": sha256(text),
		})
		return text

	# mult_frac (host-faithful: typeof-based, same arithmetic as the tree)
	mf = add("macro", "mult_frac", extract_mult_frac(khdr), khdr,
		rel(kernel_h_path))
	defs_parts.append("/* --- mult_frac (verbatim) --- */\n" + mf)

	# TITAN_* scalar defines
	define_lines = extract_titan_defines(src)
	if not define_lines:
		raise SystemExit("extract: no TITAN_* defines found")
	for line in define_lines:
		name = re.match(r"^#define\s+(TITAN_\w+)", line).group(1)
		add("define", name, line, src, os.path.basename(src_path))
	defs_parts.append("/* --- TITAN_* defines (verbatim, scalar only) --- */\n"
		+ "\n".join(define_lines))

	for name in ENUM_NAMES:
		body = add("enum", name, extract_enum(src, name), src,
			os.path.basename(src_path))
		defs_parts.append("/* --- enum %s (verbatim) --- */\n%s" % (name, body))

	for name in STRUCT_NAMES:
		body = add("struct", name, extract_struct(src, name), src,
			os.path.basename(src_path))
		defs_parts.append("/* --- struct %s (verbatim) --- */\n%s" % (name, body))

	for decl in extract_data_decls(src):
		name = re.sub(r"\s+", " ", decl)[:60]
		add("data-decl", name, decl, src, os.path.basename(src_path))
	defs_parts.append("/* --- data declarations (verbatim) --- */\n"
		+ "\n".join(extract_data_decls(src)))

	for name in FUNC_NAMES:
		body = add("function", name, extract_function(src, name), src,
			os.path.basename(src_path))
		funcs_parts.append("/* --- %s (verbatim) --- */\n%s" % (name, body))

	defs_text = ("/* GENERATED by extract.py - do not edit.\n"
		     " * Source: %s\n"
		     " * Regenerate: python3 extract.py"
		     " --src <tree>/kernel/sched/cpufreq_titan.c"
		     " --kernel-h <tree>/include/linux/kernel.h */\n\n"
		     % os.path.basename(src_path)) + "\n\n".join(defs_parts) + "\n"

	funcs_text = ("/* GENERATED by extract.py - do not edit.\n"
		      " * Source: %s (generation provenance in manifest.json)\n"
		      " * The decision logic under test is byte-identical to the\n"
		      " * selected kernel source; see manifest.json for hashes."
		      " */\n\n"
		      % os.path.basename(src_path)) \
		+ "\n\n".join(funcs_parts) + "\n"

	manifest = {
		"generated_by": "extract.py",
		"source": dict({"path": rel(src_path), "sha256": sha256(src)},
			       **git_provenance(src_path)),
		"kernel_h": dict({"path": rel(kernel_h_path), "sha256": sha256(khdr)},
			       **git_provenance(kernel_h_path)),
		"items": items,
	}
	flags_path = os.path.join(os.path.dirname(kernel_h_path), "memlat.h")
	if os.path.exists(flags_path):
		with open(flags_path) as f:
			manifest["measurement_flags"] = {
				"path": rel(flags_path), "sha256": sha256(f.read())
			}
	return defs_text, funcs_text, manifest


def content_manifest(manifest):
	"""Git revision/dirty metadata is provenance, not a content drift veto.

	A commit with unchanged source must not invalidate its own checked-in
	test artifacts. Whole-file and item hashes remain mandatory.
	"""
	manifest = json.loads(json.dumps(manifest))
	for name in ("source", "kernel_h"):
		manifest[name].pop("git_head", None)
		manifest[name].pop("dirty", None)
	return manifest


def main():
	ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	base = os.path.dirname(os.path.abspath(__file__))
	ap.add_argument("--src", default=os.path.join(
		base, "..", "..", "..", "..", "kernel", "sched", "cpufreq_titan.c"))
	ap.add_argument("--kernel-h", default=os.path.join(
		base, "..", "..", "..", "..", "include", "linux", "kernel.h"))
	ap.add_argument("--out", default=os.path.join(base, "generated"))
	ap.add_argument("--check", action="store_true",
			help="regenerate and diff against existing outputs")
	args = ap.parse_args()

	defs_text, funcs_text, manifest = generate(args.src, args.kernel_h)

	if args.check:
		fail = False
		for fname, content in (
			("titan_extracted_defs.inc", defs_text),
			("titan_extracted_funcs.inc", funcs_text),
			("manifest.json", json.dumps(manifest, indent=1) + "\n"),
		):
			p = os.path.join(args.out, fname)
			if not os.path.exists(p):
				print("CHECK FAIL: missing %s" % p)
				fail = True
				continue
			actual = open(p).read()
			if fname == "manifest.json":
				differs = (content_manifest(json.loads(actual)) !=
					   content_manifest(manifest))
			else:
				differs = actual != content
			if differs:
				print("CHECK FAIL: %s differs from source "
				      "(source drifted; re-run extract.py)" % p)
				fail = True
		if fail:
			return 1
		print("CHECK OK: generated artifacts match current source")
		return 0

	os.makedirs(args.out, exist_ok=True)
	with open(os.path.join(args.out, "titan_extracted_defs.inc"), "w") as f:
		f.write(defs_text)
	with open(os.path.join(args.out, "titan_extracted_funcs.inc"), "w") as f:
		f.write(funcs_text)
	with open(os.path.join(args.out, "manifest.json"), "w") as f:
		f.write(json.dumps(manifest, indent=1) + "\n")

	provenance = manifest["source"]
	print("extract: %d items from %s @ %s%s" % (
		len(manifest["items"]), os.path.basename(args.src),
		provenance["git_head"],
		"  [DIRTY WORKTREE]" if provenance["dirty"] else ""))
	return 0


if __name__ == "__main__":
	sys.exit(main())
