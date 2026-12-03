#!/usr/bin/env python3
"""exp3.py PROBE OUT LABEL [rpc] : the two isolated radius-40 failures X1, X2 and 20000 random shifts, for one build of the kernel (LABEL).
With rpc, only prints what the diagnostic build says (stderr) for X1, X2 and their last-bit neighbours."""
import math, os, random, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

probe, out, label = sys.argv[1:4]
GEO = dict(G_R="500", G_VY="100", G_VZ="200", G_FR="40")
X1, X2 = 0.004695000000000001, 0.004815000000000002
# the 20000 random shifts (seed 1) that fail on the head of PR 1824 on Windows x64
HEAD_FAILS = {0.0049641590443661905, 0.005035453982444, -0.004695221042394769, -0.004320405493317534, -0.004813275055165391, 0.004554322748443699,
              0.004484287335154885, 0.005209072659180037, 0.0049413242698560095, -0.0047677781768769726, 0.005769871641494378, 0.00504618600570062,
              0.005077253978443429}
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


def run(vs, **env):
    e = {**os.environ, **GEO, **{k: str(v) for k, v in env.items()}}
    return subprocess.run([probe, "vals"] + [repr(v) for v in vs], capture_output=True, text=True, env=e, timeout=3000)


PAT = re.compile(r"^shift=\S+ shellvalid=\d done=(\d) valid=(\d) area=(\S+) maxtol=(\S+)")


def outcomes(r):
    res = []
    for l in r.stdout.splitlines():
        m = PAT.match(l)
        if m:
            res.append(("v" if m.group(1) == "1" and m.group(2) == "1" else ("X" if m.group(1) == "1" else "r"), m.group(3), m.group(4)))
    return res


say("## build:", label)
for name, x in (("X1", X1), ("X2", X2)):
    for k in (-1, 0, 1):
        v = step(x, k)
        r = run([v])
        if len(sys.argv) > 4:
            say("#### %s %+d ulp %r" % (name, k, v))
            say("\n".join(l for l in r.stderr.splitlines() if l.startswith("RPC")))
        o = outcomes(r)
        say("%s %+d ulp: %s" % (name, k, o[0] if o else "no result"))
if len(sys.argv) > 4:
    sys.exit(0)

n = int(os.environ.get("SCAN_N", 20000))
rng = random.Random(1)
vals = [rng.uniform(-0.006, 0.006) for _ in range(n)]


def task(k):
    c = vals[k:k + 100]
    o = outcomes(run(c))
    return [(c[i], o[i]) for i in range(len(o)) if o[i][0] != "v"] + ([("short", len(o))] if len(o) != len(c) else [])


bad = []
with ThreadPoolExecutor(4) as ex:
    for r in ex.map(task, range(0, n, 100)):
        bad += r
fails = [b for b in bad if b[0] != "short"]
say("scan n=%d failures=%d incomplete=%d" % (n, len(fails), len(bad) - len(fails)))
say("  fixed (failed on the head, valid here):", len(HEAD_FAILS - {b[0] for b in fails}) if n == 20000 else "n/a")
say("  new (valid on the head, failing here):", len({b[0] for b in fails} - HEAD_FAILS) if n == 20000 else "n/a")
for v, o in fails:
    say("  fail %r %s area=%s maxtol=%s" % (v, o[0], o[1], o[2]))
say("done")
