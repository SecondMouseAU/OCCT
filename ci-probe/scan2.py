#!/usr/bin/env python3
"""scan2.py PROBE I0 I1 OUT : the shifts of the CI scan (-0.004 + 0.008 * i / 4000) for i in [I0, I1], run in batches of 100 on 4 workers.
OUT: '# header', then 'invalid<TAB>shift' (built, rejected by BRepCheck) and 'refused<TAB>shift' (Build did not complete, or the probe died)."""
import subprocess, sys
from concurrent.futures import ThreadPoolExecutor
probe, i0, i1, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
lo, hi, n = -0.004, 0.004, 4000
vals = [lo + (hi - lo) * i / n for i in range(i0, i1 + 1)]
def run(chunk):
    r = subprocess.run([probe, "vals"] + [repr(v) for v in chunk], capture_output=True, text=True, timeout=7200)
    return [l for l in r.stdout.splitlines() if l.startswith("shift=")]
def batch(chunk):
    lines = run(chunk)
    if len(lines) != len(chunk):
        lines = []
        for v in chunk:
            l = run([v]); lines.append(l[0] if l else "shift=CRASH done=0 valid=0")
    return list(zip(chunk, lines))
chunks = [vals[k:k + 100] for k in range(0, len(vals), 100)]
rows = []
with ThreadPoolExecutor(4) as ex:
    for part in ex.map(batch, chunks): rows += part
inv = [(v, l) for v, l in rows if " done=1 valid=0 " in l]; ref = [(v, l) for v, l in rows if " done=0 " in l]; cr = [(v, l) for v, l in rows if "CRASH" in l]
with open(out, "w") as f:
    f.write(f"# {len(rows)} shifts, i = {i0}..{i1} of {n}: invalid {len(inv)}, refused {len(ref)}, crashed {len(cr)}\n")
    for tag, lst in (("invalid", inv), ("refused", ref)):
        for v, l in lst: f.write(f"{tag}\t{v!r}\n")
print(f"scan: {len(rows)} shifts, invalid {len(inv)}, refused {len(ref)}, crashed {len(cr)}")
