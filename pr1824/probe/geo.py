#!/usr/bin/env python3
"""geo.py PROBE OUT : nine geometries x 400 shifts (-0.006 .. +0.006, evenly spaced, offset by half a step). OUT is json:
{"vals": [...], "geos": {name: params}, "res": {name: [outcome per shift]}}, outcome one of valid, invalid, refused, threw, crash."""
import subprocess, json, os, re, sys
from concurrent.futures import ThreadPoolExecutor
probe, out = sys.argv[1:3]
GEOS = {"base": dict(G_R=500, G_VY=100, G_VZ=200, G_FR=75), "small arc": dict(G_R=300, G_VY=100, G_VZ=200, G_FR=75),
        "steep tilt": dict(G_R=500, G_VY=50, G_VZ=200, G_FR=75), "45 degree ramp": dict(G_R=500, G_VY=100, G_VZ=100, G_FR=75),
        "small round": dict(G_R=500, G_VY=100, G_VZ=200, G_FR=40), "large part": dict(G_R=800, G_VY=200, G_VZ=300, G_FR=100),
        "VY/VZ = 0.20": dict(G_R=500, G_VY=40, G_VZ=200, G_FR=75), "VY/VZ = 0.15": dict(G_R=500, G_VY=30, G_VZ=200, G_FR=75),
        "VY/VZ = 0.125": dict(G_R=500, G_VY=25, G_VZ=200, G_FR=75)}
N = 400
vals = [-0.006 + 0.012 * (i + 0.5) / N for i in range(N)]
pat = re.compile(r"shift=(\S+) shellvalid=(\d) done=(\d) valid=(\d) area=(\S+) maxtol=(\S+) vtol=(\S+) nv=(\d+)( THREW)?")
def outcome(l):
    m = pat.search(l) if l else None
    if not m: return "crash"
    if m.group(9): return "threw"
    if m.group(3) == "0": return "refused"
    return "valid" if m.group(4) == "1" else "invalid"
def task(arg):
    g, k = arg
    env = {**os.environ, **{a: str(b) for a, b in GEOS[g].items()}}
    chunk = vals[k:k + 50]
    r = subprocess.run([probe, "vals"] + [repr(v) for v in chunk], capture_output=True, text=True, env=env, timeout=3600)
    lines = [l for l in r.stdout.splitlines() if l.startswith("shift=")]
    if len(lines) != len(chunk):
        lines = []
        for v in chunk:
            rr = subprocess.run([probe, "vals", repr(v)], capture_output=True, text=True, env=env, timeout=600)
            l = [x for x in rr.stdout.splitlines() if x.startswith("shift=")]; lines.append(l[0] if l else None)
    return g, k, [outcome(l) for l in lines]
tasks = [(g, k) for g in GEOS for k in range(0, N, 50)]
res = {g: [None] * N for g in GEOS}
with ThreadPoolExecutor(4) as ex:
    for g, k, outs in ex.map(task, tasks): res[g][k:k + len(outs)] = outs
json.dump(dict(vals=vals, geos=GEOS, res=res), open(out, "w"))
for g in GEOS: print(f"geo {g:16s} {dict((o, res[g].count(o)) for o in sorted(set(res[g])))}")
