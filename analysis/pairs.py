"""Summaries of paired injection experiments (road3 branching mode, inject_sumo.py)."""
import numpy as np, pandas as pd

def load(f):
    d = pd.read_csv(f)
    if "design" not in d.columns and "tag" in d.columns: d = d.rename(columns={"tag": "design"})
    return d

def diff_stats(g, col, B=0):
    x = g["i_" + col] - g["b_" + col]
    # cluster by seed (pairs from one base trajectory are not independent)
    s = x.groupby(g["seed"]).agg(["sum", "count"])
    m = s["sum"].sum() / s["count"].sum()
    k = len(s)
    if k > 1:
        r = s["sum"] - m * s["count"]
        se = np.sqrt((r ** 2).sum() * k / (k - 1)) / s["count"].sum()
    else:
        se = np.nan
    return m, se

def summarize(d, by="design"):
    rows = []
    for name, g in d.groupby(by, sort=False):
        out = {by: name, "pairs": len(g), "seeds": g.seed.nunique()}
        f, _ = diff_stats(g, "inj_faults"); out["faults_per_inj"] = f
        for c in ("crashes", "pile3", "ev3", "ev5", "secondary", "crashes_avfault", "severe"):
            if "i_" + c not in g: continue
            m, se = diff_stats(g, c)
            out[c] = m; out[c + "_se"] = se
            out[c + "_per1000f"] = 1000 * m / f if f else np.nan
            out[c + "_per1000f_se"] = 1000 * se / f if f else np.nan
        out["p_ev5"] = (g.i_ev5 > g.b_ev5).mean()
        out["max_event"] = g.i_max_event.max()
        rows.append(out)
    return pd.DataFrame(rows)
