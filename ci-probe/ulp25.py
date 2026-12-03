#!/usr/bin/env python3
"""ulp25.py PROBE DATA OUT : the 25 doubles around 0.0014 (k = -12..12 last-bit steps), one probe run; OUT lines are 'k value valid=0|1'."""
import subprocess, sys
probe, data, out = sys.argv[1:4]
rows = [l.split() for l in open(data) if l.strip()]
vals = [r[1] for r in rows]
r = subprocess.run([probe, "vals"] + vals, capture_output=True, text=True, timeout=3600)
lines = [l for l in r.stdout.splitlines() if l.startswith("shift=")]
if len(lines) != len(vals):   # the probe died inside the batch: one process per value
    lines = []
    for v in vals:
        rr = subprocess.run([probe, "vals", v], capture_output=True, text=True, timeout=600)
        l = [x for x in rr.stdout.splitlines() if x.startswith("shift=")]
        lines.append(l[0] if l else "shift=CRASH done=0 valid=0")
with open(out, "w") as f:
    for (k, v), l in zip(rows, lines): f.write(f"{k} {v} valid={1 if ' done=1 valid=1 ' in l else 0}\n")
print("ulp25:", sum(1 for l in lines if " done=1 valid=1 " not in l), "of", len(lines), "not valid")
