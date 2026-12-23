"""Paired injection experiments with bin/road3 in branching mode.

For each design (a dict of road3 key=value settings with a "name") and each seed, road3
runs one fault-free base trajectory, takes `snaps` snapshots `spacing` s apart from
t_inj on, and from each snapshot runs `branches` injection runs plus one base run over
the same window. Every output line therefore holds an injection run (i_ columns) and its
paired base run (b_ columns), which share all random numbers until the injection.

    python3 experiments/run_branch.py designs.json out.csv   (designs: list of dicts, each with "name" and "seeds")
"""
import subprocess, os, sys, json
from multiprocessing import Pool
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, "bin", "road3")
HDR = subprocess.run([BIN, "header=2"], capture_output=True, text=True).stdout.strip()
DEFAULT = dict(snaps=12, spacing=600, branches=4, tinj=3600)

def _run(job):
    name, kv, seed = job
    args = [BIN] + [f"{k}={v}" for k, v in {**DEFAULT, **kv}.items()] + [f"seed={seed}"]
    out = subprocess.run(args, capture_output=True, text=True, check=True).stdout.strip().split("\n")
    return [f"{name},{l}" for l in out if l]

def run(designs, out_csv, procs=2):
    jobs = []
    for d in designs:
        kv = dict(d); name = kv.pop("name"); seeds = kv.pop("seeds")
        s0 = kv.pop("seed0", 1)
        jobs += [(name, kv, s) for s in range(s0, s0 + seeds)]
    # resume: keep complete (design, seed) groups of an existing output, rerun the rest
    done = {}
    if os.path.exists(out_csv):
        import pandas as pd
        old = pd.read_csv(out_csv, on_bad_lines="skip")
        for d in designs:
            kv = {**DEFAULT, **d}; need = int(kv["snaps"]) * int(kv["branches"])
            for s, g in old[old.design == d["name"]].groupby("seed"):
                if len(g) == need: done[(d["name"], s)] = g
        keep = pd.concat(done.values()) if done else old.iloc[0:0]
        keep.to_csv(out_csv, index=False)
    else:
        open(out_csv, "w").write("design," + HDR + "\n")
    jobs = [j for j in jobs if (j[0], j[2]) not in done]
    with Pool(procs) as p, open(out_csv, "a") as f:
        for lines in p.imap_unordered(_run, jobs, chunksize=1):
            f.write("\n".join(lines) + "\n"); f.flush()
    return out_csv

if __name__ == "__main__":
    run(json.load(open(sys.argv[1])), sys.argv[2])
