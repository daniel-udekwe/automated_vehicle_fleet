"""Run paired injection experiments with bin/road3.

Each design row (a dict of road3 key=value settings plus a name) is run for seeds
1..n twice: with the injection (inj=1 hotspot or inj=2 single fault) and without it
(inj=0), using the same seed, so that both runs share every random number until the
injected fault. Output: one CSV per design with both runs side by side.

Usage (from Python):  run_design(designs, n, out_csv, procs=2)
"""
import subprocess, os, sys, csv, itertools
from multiprocessing import Pool
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, "bin", "road3")
COLS = subprocess.run([BIN, "header=1"], capture_output=True, text=True).stdout.strip().split(",")

def _run(args):
    name, kv, seed, inj = args
    a = [BIN] + [f"{k}={v}" for k, v in kv.items() if k != "inj"] + [f"inj={inj}", f"seed={seed}"]
    out = subprocess.run(a, capture_output=True, text=True, check=True).stdout.strip()
    return name, seed, inj, out

def run_design(designs, n, out_csv, procs=2, seed0=1):
    jobs = []
    for d in designs:
        kv = dict(d); name = kv.pop("name"); inj = kv.get("inj", 1)
        for s in range(seed0, seed0 + n):
            jobs.append((name, kv, s, inj)); jobs.append((name, kv, s, 0))
    res = {}
    with Pool(procs) as p:
        for name, seed, inj, out in p.imap_unordered(_run, jobs, chunksize=8):
            res[(name, seed, inj)] = dict(zip(COLS, out.split(",")))
    with open(out_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["design", "seed"] + [f"i_{c}" for c in COLS] + [f"b_{c}" for c in COLS])
        for d in designs:
            name = d["name"]; inj = d.get("inj", 1)
            for s in range(seed0, seed0 + n):
                i = res[(name, s, inj)]; b = res[(name, s, 0)]
                w.writerow([name, s] + [i[c] for c in COLS] + [b[c] for c in COLS])
    return out_csv
