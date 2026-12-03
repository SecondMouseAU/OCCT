#!/usr/bin/env python3
"""exp.py PROBE OUT : the radius-40 failures at +0.004695 and +0.004815 (Windows x64): do they need the shifts that ran before them in
the same process, the memory the process holds, or only their own exact value? One line per run; outcome string per shift:
v = valid, X = built but invalid, r = refused, ? = no line (crash)."""
import math, os, random, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

probe, out = sys.argv[1:3]
GEO = dict(G_R="500", G_VY="100", G_VZ="200", G_FR="40")
N = 400
VALS = [-0.006 + 0.012 * (i + 0.5) / N for i in range(N)]
CHUNK = VALS[350:400]
X1, X2 = CHUNK[6], CHUNK[10]
assert repr(X1) == "0.004695000000000001" and repr(X2) == "0.004815000000000002", (X1, X2)
PAT = re.compile(r"shift=(\S+) shellvalid=(\d) done=(\d) valid=(\d)")
log = open(out, "w")


def say(*a):
    s = " ".join(str(x) for x in a)
    print(s, flush=True)
    log.write(s + "\n")
    log.flush()


def run(vs, raw=False, **env):
    e = {**os.environ, **GEO, **{k: str(v) for k, v in env.items()}}
    r = subprocess.run([probe, "vals"] + [repr(v) for v in vs], capture_output=True, text=True, env=e, timeout=3000)
    o = []
    for l in r.stdout.splitlines():
        m = PAT.search(l)
        if m:
            o.append("v" if m.group(3) == "1" and m.group(4) == "1" else ("X" if m.group(3) == "1" else "r"))
    o = "".join(o).ljust(len(vs), "?")
    return (o, r.stdout) if raw else o


def at(o, i):
    return o[i] if i < len(o) else "?"


def step(x, k):
    for _ in range(abs(k)):
        x = math.nextafter(x, math.inf if k > 0 else -math.inf)
    return x


def guarded(name, f):
    say("##", name)
    try:
        f()
    except Exception as ex:  # keep going: every experiment is independent
        say("   experiment failed:", repr(ex))


def e0():
    o, raw = run(CHUNK, raw=True, VERBOSE=1, G_FPU=1)
    say("E0 whole chunk (vals[350:400]):", o, " X1:", o[6], " X2:", o[10])
    fpu = sorted(set(l for l in raw.splitlines() if l.startswith("fpu")))
    say("   distinct FPU states:", fpu)
    lines = raw.splitlines()
    for i, l in enumerate(lines):
        if "invalid, details" in l:
            say("  ", l)
            for d in lines[i + 1:i + 12]:
                if d.startswith("  "):
                    say("  ", d)
                else:
                    break


def e1():
    for name, x in (("X1", X1), ("X2", X2)):
        say("E1", name, "alone, exact double, 4 fresh processes:", [run([x]) for _ in range(4)])


def e2():
    for name, i in (("X1", 6), ("X2", 10)):
        say("E2", name, "preceded by chunk[a:%d]:" % i, {a: run(CHUNK[a:i + 1])[-1] for a in range(i, -1, -1)})
        say("E2", name, "preceded by the chunk without one shift j:",
            {j: run([v for k, v in enumerate(CHUNK[:i + 1]) if k != j])[-1] for j in range(i)})
        say("E2", name, "preceded only by shift j:", {j: run([CHUNK[j], CHUNK[i]])[-1] for j in range(i)})


def e3():
    say("E3 reversed chunk:", run(CHUNK[::-1])[::-1])
    for seed in range(6):
        idx = list(range(50))
        random.Random(seed).shuffle(idx)
        o = run([CHUNK[k] for k in idx])
        back = {k: o[p] for p, k in enumerate(idx)}
        say("E3 shuffle seed", seed, "X1:", back[6], "X2:", back[10], "others invalid:", [k for k in back if back[k] != "v" and k not in (6, 10)])
    o = run(CHUNK + CHUNK)
    say("E3 chunk twice in one process: first", o[:50], " second", o[50:])


def e4():
    for fill in (0x00, 0xFF, 0x3F, 0xAB, 0x7F):
        for mode in ("G_SMASH_STACK", "G_SMASH_HEAP"):
            r = {k: run(c, **{mode: fill}) for k, c in (("X1 alone", [X1]), ("X2 alone", [X2]), ("chunk[:11]", CHUNK[:11]), ("chunk", CHUNK))}
            say("E4 %s=0x%02x:" % (mode, fill), {k: (v if len(v) <= 11 else "".join(v[i] for i in (6, 10)) + " invalid:" + str(v.count("X"))) for k, v in r.items()})
    for pad in (1, 16, 100, 4096, 65536, 1 << 20):
        say("E4 G_PAD=%d: X1 alone %s, X2 alone %s, chunk X1 X2 %s" % (pad, run([X1], G_PAD=pad), run([X2], G_PAD=pad), run(CHUNK, G_PAD=pad)[6:11:4]))


def e5():
    for name, x, i in (("X1", X1, 6), ("X2", X2, 10)):
        ks = range(-10, 11)
        say("E5", name, "+k ulp alone, k=-10..10:", "".join(run([step(x, k)]) for k in ks))
        say("E5", name, "+k ulp after the chunk prefix:", "".join(run(CHUNK[:i] + [step(x, k)])[-1] for k in ks))


def population(label, groups):
    bad = []
    for g in groups:
        o = run([VALS[k] for k in g])
        bad += [g[p] for p, c in enumerate(o) if c != "v"]
    say("E7", label, "failing indices:", sorted(bad))


def e7():
    n = 0
    population("whole sweep in one process (400)", [list(range(400))])
    population("chunks of 50 (the original sweep)", [list(range(k, k + 50)) for k in range(0, 400, 50)])
    population("chunks of 50 offset by 25", [list(range(k, min(k + 50, 400))) for k in range(25, 400, 50)] + [list(range(0, 25))])
    population("chunks of 10", [list(range(k, k + 10)) for k in range(0, 400, 10)])
    with ThreadPoolExecutor(4) as ex:
        res = list(ex.map(lambda k: run([VALS[k]]), range(400)))
    say("E7 each shift alone in its own process, failing indices:", [k for k, c in enumerate(res) if c != "v"])


for n, f in (("E0", e0), ("E1", e1), ("E2", e2), ("E3", e3), ("E5", e5), ("E4", e4), ("E7", e7)):
    guarded(n, f)
say("done")
