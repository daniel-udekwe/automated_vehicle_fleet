"""Classify crashes by whether the follower and the leader had a recent AV fault (Fig. 3(e)).
Input: data/logs/mech (or data/reproduced/logs/mech with --reproduced). Output: data/derived/mech_summary.csv."""
import glob, os, sys, numpy as np, pandas as pd
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
D = str(ROOT / ("data/reproduced/logs/mech" if "--reproduced" in sys.argv else "data/logs/mech"))
def events(c, T=30, X=300):
    n = len(c); par = list(range(n)); t = c.t.values; x = c.x.values
    def find(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    for i in range(n):
        k = i - 1
        while k >= 0 and t[i] - t[k] <= T:
            if abs(x[i] - x[k]) <= X: par[find(i)] = find(k)
            k -= 1
    r = np.array([find(i) for i in range(n)]); c = c.copy(); c["size"] = pd.Series(r).map(pd.Series(r).value_counts()).values; return c
rows = []
for arm in ("H", "I"):
    for cf in glob.glob(f"{D}/{arm}*_c.csv"):
        ff = cf.replace("_c.csv", "_f.csv")
        c = pd.read_csv(cf, names=["t", "x", "lane", "f", "l", "av", "dv"]) if os.path.getsize(cf) else pd.DataFrame(columns=["t", "x", "lane", "f", "l", "av", "dv"])
        if len(c) == 0: continue
        f = pd.read_csv(ff, names=["t", "x", "lane", "type", "id"]) if os.path.getsize(ff) else pd.DataFrame(columns=["t", "x", "lane", "type", "id"])
        starts = f.groupby("id").t.apply(np.array).to_dict()
        c = events(c)
        for r in c.itertuples():
            fs = starts.get(r.f, np.array([])); ls = starts.get(r.l, np.array([]))
            fo = bool(((fs <= r.t) & (fs >= r.t - 4.5)).any()); lo = bool(((ls <= r.t) & (ls >= r.t - 6.0)).any())
            cat = "both" if fo and lo else "follower" if fo else "leader" if lo else "none"
            cls = ("H_pile" if r.size >= 3 else "H_other") if arm == "H" else "I_all"
            rows.append((cls, cat))
d = pd.DataFrame(rows, columns=["cls", "cat"])
s = pd.crosstab(d.cls, d.cat, normalize="index").reindex(columns=["both", "follower", "leader", "none"], fill_value=0)
s["n"] = d.groupby("cls").size()
s.to_csv(ROOT / "data/derived/mech_summary.csv"); print(s.round(3))
