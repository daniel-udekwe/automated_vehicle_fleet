"""Global sensitivity analysis of the paired-injection yields (Latin hypercube designs e5, e6).

Writes data/derived/sa_<set>_samples.csv (inputs and outputs per sample) and
data/derived/sa_<set>_indices.csv (delta, first-order Sobol and PRCC per input and output).
    python3 analysis/sensitivity.py [md|pb]
"""
import sys, os, json
from pathlib import Path
import numpy as np, pandas as pd
from scipy import stats
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "analysis"))
import pairs
from SALib.analyze import delta

SETS = {"md": ("e5_lhs_md", "mdspan", ("mdmin", "mdmax")), "pb": ("e6_lhs_pb", "pbspan", ("pbmin", "pbmax"))}

def samples(which):
    e, span, (lo, hi) = SETS[which]
    designs = json.load(open(ROOT / f"experiments/designs/{e}.json"))
    rng = json.load(open(ROOT / "experiments/designs/lhs_ranges.json"))[which]
    d = pairs.load(ROOT / f"data/v3/{e}.csv")
    rows = []
    for ds in designs:
        g = d[d.design == ds["name"]]
        if g.empty: continue
        x = {k: ds[k] for k in rng if k != span}; x[span] = ds[hi] - ds[lo]
        F = (g.i_inj_faults - g.b_inj_faults).sum()
        dc = (g.i_crashes - g.b_crashes).sum(); dp = (g.i_pile3 - g.b_pile3).sum()
        x.update(name=ds["name"], n=len(g), faults_per_hs=F / len(g),
                 crashes_per_hs=dc / len(g), pile_per_hs=dp / len(g),
                 crash_yield=1000 * dc / F if F > 0 else np.nan, pile_yield=1000 * dp / F if F > 0 else np.nan,
                 p_ev5=((g.i_ev5 - g.b_ev5) > 0).mean())
        rows.append(x)
    return pd.DataFrame(rows), rng

def prcc(X, y):
    R = np.column_stack([stats.rankdata(c) for c in X.T]); ry = stats.rankdata(y)
    out = []
    for j in range(R.shape[1]):
        Z = np.column_stack([np.ones(len(ry)), np.delete(R, j, axis=1)])
        rx = R[:, j] - Z @ np.linalg.lstsq(Z, R[:, j], rcond=None)[0]
        rr = ry - Z @ np.linalg.lstsq(Z, ry, rcond=None)[0]
        out.append(np.corrcoef(rx, rr)[0, 1])
    return np.array(out)

def indices(df, rng, outputs=("pile_yield", "crash_yield", "pile_per_hs", "p_ev5"), seed=1):
    names = list(rng)
    res = []
    for o in outputs:
        sub = df.dropna(subset=[o])
        X = np.column_stack([np.log(sub[k]) if rng[k][2] else sub[k] for k in names]).astype(float)
        bounds = [[np.log(rng[k][0]), np.log(rng[k][1])] if rng[k][2] else [rng[k][0], rng[k][1]] for k in names]
        problem = {"num_vars": len(names), "names": names, "bounds": bounds}
        y = sub[o].to_numpy(float)
        import contextlib, io
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            dl = delta.analyze(problem, X, y, num_resamples=200, seed=seed, print_to_console=False)
        pr = prcc(X, y)
        for i, k in enumerate(names):
            res.append(dict(output=o, input=k, n=len(sub), delta=dl["delta_balanced"][i], delta_ci=dl["delta_balanced_conf"][i],
                            S1=dl["S1"][i], S1_ci=dl["S1_conf"][i], prcc=pr[i]))
    return pd.DataFrame(res)

def surrogate_sobol(df, rng, output, transform=None, n=4096, seed=1):
    """Sobol indices of a random-forest surrogate fitted to the noisy per-sample outputs.
    Returns (table, cross-validated R^2 of the surrogate)."""
    from sklearn.ensemble import RandomForestRegressor
    from sklearn.model_selection import cross_val_score
    from SALib.sample import sobol as ssob
    from SALib.analyze import sobol as asob
    names = list(rng); sub = df.dropna(subset=[output])
    X = np.column_stack([np.log(sub[k]) if rng[k][2] else sub[k] for k in names]).astype(float)
    y = sub[output].to_numpy(float); y = transform(y) if transform else y
    rf = RandomForestRegressor(n_estimators=400, min_samples_leaf=5, random_state=seed, n_jobs=1)
    r2 = cross_val_score(rf, X, y, cv=5, scoring="r2").mean(); rf.fit(X, y)
    bounds = [[np.log(rng[k][0]), np.log(rng[k][1])] if rng[k][2] else [rng[k][0], rng[k][1]] for k in names]
    problem = {"num_vars": len(names), "names": names, "bounds": bounds}
    P = ssob.sample(problem, n, calc_second_order=False, seed=seed)
    r = asob.analyze(problem, rf.predict(P), calc_second_order=False, seed=seed)
    return pd.DataFrame(dict(input=names, S1=r["S1"], S1_ci=r["S1_conf"], ST=r["ST"], ST_ci=r["ST_conf"])), r2

if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "md"
    df, rng = samples(which)
    os.makedirs(ROOT / "data/derived", exist_ok=True)
    df.to_csv(ROOT / f"data/derived/sa_{which}_samples.csv", index=False)
    ix = indices(df, rng)
    ix.to_csv(ROOT / f"data/derived/sa_{which}_indices.csv", index=False)
    sob = []
    for o, tr in (("pile_per_hs", lambda y: np.log1p(np.clip(y, 0, None))), ("p_ev5", None), ("crash_yield", None)):
        t, r2 = surrogate_sobol(df, rng, o, tr); t["output"] = o; t["r2_cv"] = r2; sob.append(t)
    sob = pd.concat(sob); sob.to_csv(ROOT / f"data/derived/sa_{which}_sobol.csv", index=False)
    print(sob.round(3).to_string(index=False))
    pd.set_option("display.width", 200)
    print(df.describe().T.round(3))
    print(ix.sort_values(["output", "delta"], ascending=[True, False]).round(3).to_string(index=False))
