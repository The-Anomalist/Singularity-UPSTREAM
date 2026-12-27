#!/usr/bin/env python3
"""Negative self-test: identical paths/provenance, one real content mutation."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[3]
with tempfile.TemporaryDirectory(prefix="titan-drift-", dir="/tmp/opencode") as tmp:
    temp = Path(tmp)
    source = temp / "cpufreq_titan.c"
    original = (ROOT / "kernel/sched/cpufreq_titan.c").read_text()
    source.write_text(original)
    command = [
        sys.executable, str(BASE / "extract.py"), "--src", str(source),
        "--kernel-h", str(ROOT / "include/linux/kernel.h"),
        "--out", str(temp / "generated"),
    ]
    subprocess.run(command, check=True)
    subprocess.run(command + ["--check"], check=True)
    # Committing unchanged source must not invalidate checked-in artifacts.
    manifest_path = temp / "generated" / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    manifest["source"]["git_head"] = "provenance-only-change"
    manifest["source"]["dirty"] = not manifest["source"]["dirty"]
    manifest_path.write_text(json.dumps(manifest))
    subprocess.run(command + ["--check"], check=True)
    old = "#define TITAN_BW_SAT_DWELL\t\t3U"
    new = "#define TITAN_BW_SAT_DWELL\t\t4U"
    assert original.count(old) == 1
    source.write_text(original.replace(old, new))
    result = subprocess.run(command + ["--check"], capture_output=True, text=True)
    assert result.returncode == 1 and "differs from source" in result.stdout
    print("drift self-test: content/provenance PASS, real 3U->4U mutation rejected (rc=1)")
