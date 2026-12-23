"""Run SUMO paired-injection designs (inject_sumo.py) in parallel and collect one CSV.

    python3 sumo/run_inject.py designs.json out.csv [procs]
Each design: {"name": ..., "seeds": n, "seed0": s, <inject_sumo.py key=value settings>}.
"""
import json, os, subprocess, sys
from multiprocessing import Pool
HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "inject_sumo.py")

def _run(job):
    name, kv, seed = job
    args = [sys.executable, SCRIPT] + [f"{k}={v}" for k, v in kv.items()] + [f"seed={seed}", f"tag={name}"]
    r = subprocess.run(args, capture_output=True, text=True)
    if r.returncode: sys.stderr.write(f"{name} seed {seed} failed: {r.stderr[-500:]}\n"); return []
    return [l for l in r.stdout.strip().split("\n") if l]

if __name__ == "__main__":
    designs = json.load(open(sys.argv[1])); out = sys.argv[2]; procs = int(sys.argv[3]) if len(sys.argv) > 3 else 2
    jobs = []
    for d in designs:
        kv = dict(d); name = kv.pop("name"); n = kv.pop("seeds"); s0 = kv.pop("seed0", 1)
        jobs += [(name, kv, s) for s in range(s0, s0 + n)]
    hdr = subprocess.run([sys.executable, SCRIPT, "header=1"], capture_output=True, text=True).stdout.strip()
    need = {d["name"]: int(d.get("snaps", 12)) * int(d.get("branches", 4)) for d in designs}
    ncol = len(hdr.split(","))
    done = set()
    if os.path.exists(out):
        cnt = {}; good = []
        for l in open(out).read().split("\n")[1:]:
            f = l.split(",")
            if len(f) == ncol: cnt[(f[0], int(f[1]))] = cnt.get((f[0], int(f[1])), 0) + 1; good.append(l)
        done = {k for k, c in cnt.items() if c == need.get(k[0], -1)}
        open(out, "w").write(hdr + "\n" + "".join(l + "\n" for l in good if (l.split(",")[0], int(l.split(",")[1])) in done))
    else:
        open(out, "w").write(hdr + "\n")
    jobs = [j for j in jobs if (j[0], j[2]) not in done]
    with Pool(procs) as p, open(out, "a") as f:
        for lines in p.imap_unordered(_run, jobs, chunksize=1):
            if lines: f.write("\n".join(lines) + "\n"); f.flush()
