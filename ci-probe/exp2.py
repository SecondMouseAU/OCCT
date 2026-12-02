#!/usr/bin/env python3
"""exp2.py PROBE OUT : the invalid wire of the isolated radius-40 failures, edge by edge, next to the valid results one and two last-bit steps away,
and a scan of random shifts for what kind of failure the platform has."""
import json, math, os, random, re, subprocess, sys
from collections import Counter
from concurrent.futures import ThreadPoolExecutor

probe, out = sys.argv[1:3]
GEO = dict(G_R="500", G_VY="100", G_VZ="200", G_FR="40")
N = 400
VALS = [-0.006 + 0.012 * (i + 0.5) / N for i in range(N)]
X1, X2 = VALS[356], VALS[360]
log = open(out, "w")


def say(*a):
    s = " ".join(str(x) for x in a)
    print(s, flush=True)
    log.write(s + "\n")
    log.flush()


def step(x, k):
    for _ in range(abs(k)):
        x = math.nextafter(x, math.inf if k > 0 else -math.inf)
    return x


def raw(vs, **env):
    e = {**os.environ, **GEO, **{k: str(v) for k, v in env.items()}}
    return subprocess.run([probe, "vals"] + [repr(v) for v in vs], capture_output=True, text=True, env=e, timeout=3000).stdout


say("## wires of the failing shifts and of their neighbours (G_DUMPALL)")
for name, x in (("X1", X1), ("X2", X2)):
    for k in (-2, -1, 0, 1, 2):
        v = step(x, k)
        say("#### %s %+d ulp  value %r" % (name, k, v))
        say(raw([v], G_DUMPALL=1, VERBOSE=1).rstrip())

say("## scan of random shifts: what fails, and with which status")
n = int(os.environ.get("SCAN_N", 20000))
rng = random.Random(1)
vals = [rng.uniform(-0.006, 0.006) for _ in range(n)]


def task(k):
    c = vals[k:k + 100]
    res, idx = [], -1
    for l in raw(c, VERBOSE=1).splitlines():
        if l.startswith("shift=") and "invalid, details" not in l:
            idx += 1
            if "done=1 valid=1" not in l:
                res.append([c[idx], "refused" if "done=0" in l else "invalid", []])
        elif l.startswith("  ") and res and res[-1][1] == "invalid":
            res[-1][2].append(l.strip())
    return res


bad = []
with ThreadPoolExecutor(4) as ex:
    for r in ex.map(task, range(0, n, 100)):
        bad += r
say("scan n=%d failures=%d" % (n, len(bad)), dict(Counter((b[1], tuple(sorted(set(b[2])))) for b in bad)))
for b in bad:
    say("  fail", repr(b[0]), b[1], b[2])
say("done")
