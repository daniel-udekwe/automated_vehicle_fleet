"""Print every number quoted from the version-3 experiments in the manuscript.
    python3 analysis/key_numbers_v3.py
"""
import sys, os
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "analysis")); os.chdir(ROOT)
import numpy as np, pandas as pd
import pairs
pd.set_option("display.width", 220); pd.set_option("display.max_columns", 30)
COLS = ["design", "pairs", "faults_per_inj", "crashes", "crashes_se", "crashes_per1000f", "crashes_per1000f_se", "pile3_per1000f", "pile3_per1000f_se",
        "severe_per1000f", "severe_per1000f_se", "secondary_per1000f", "p_ev5", "max_event"]
def show(title, s):
    print(f"\n== {title}"); print(s[[c for c in COLS if c in s]].round(3).to_string(index=False))

e1 = pairs.load("data/v3/e1_base.csv"); show("Base experiment (e1)", pairs.summarize(e1))
sf0 = e1[e1.design.str.startswith("sf_") & e1.design.str.endswith("crash0")]
print("independent-fault injections under removal:", len(sf0), "with a pileup:", int(((sf0.i_pile3 - sf0.b_pile3) > 0).sum()),
      "-> 95% upper bound per 1,000 faults:", round(3000 / len(sf0), 2))
b = e1.drop_duplicates(["design", "seed", "snap"])
for tag in ("lamh2_crash0", "lamh0.01_crash0"):
    g = b[b.design.str.contains(tag)].drop_duplicates(["seed", "snap"]); vh = g.b_veh_hours.sum(); sp = (g.b_mean_speed * g.b_veh_hours).sum() / vh
    print(f"human-only crash rate {tag}: {1000 * g.b_crashes.sum() / vh:.2f} per 1,000 veh-h, {1e6 * g.b_crashes.sum() / (vh * sp * 3.6):.1f} per million veh-km ({int(g.b_crashes.sum())} crashes, {vh:.0f} veh-h)")

e3 = pairs.summarize(pairs.load("data/v3/e3_lifetime_q.csv")); show("Lifetime x failure probability (e3)", e3)
g = e3[~e3.design.str.startswith("wreck")].copy(); g["Q"] = g.design.str.extract(r"q([\d.]+)")[0].astype(float)
pool = g.groupby("Q").apply(lambda x: pd.Series(dict(pile=np.average(x.pile3_per1000f, weights=1 / x.pile3_per1000f_se.clip(lower=0.2) ** 2),
                                                     crash=np.average(x.crashes_per1000f, weights=1 / x.crashes_per1000f_se ** 2))))
print("pooled over lifetimes (inverse-variance weights):"); print(pool.round(2))
q, e1s, n = None, pairs.summarize(e1).set_index("design"), None
y = pool.loc[0.8, "pile"]; y4 = pool.loc[0.4, "pile"]
base = e1s.loc["hs_mix_lamh0.01_crash0", "pile3_per1000f"]
for r in (1, 10):
    print(f"projection at {r} hazardous faults per million AV-km: base hotspot {r * base / 1000:.3f}, Q=0.4 {r * y4 / 1000:.3f} pileup crashes per million AV-km")
print("Waymo injury rate per million km:", round(0.71 / 1.609, 2), "; disengagements per million km at 20,000 miles each:", round(1e6 / (20000 * 1.609), 1))

e4 = pairs.summarize(pairs.load("data/v3/e4_diversity.csv")); show("Diversity (e4)", e4)
for p in ("0.8", "1.0"):
    k1 = e4.set_index("design").loc[f"K1_p{p}", "pile3_per1000f"]
    print(p, {K: f"{100 * (1 - e4.set_index('design').loc[f'K{K}_p{p}', 'pile3_per1000f'] / k1):.0f}%" for K in (2, 3, 5, 10)})

for which in ("md", "pb"):
    f = Path(f"data/derived/sa_{which}_samples.csv")
    if not f.exists(): continue
    smp = pd.read_csv(f); sob = pd.read_csv(f"data/derived/sa_{which}_sobol.csv"); ix = pd.read_csv(f"data/derived/sa_{which}_indices.csv")
    print(f"\n== Sensitivity ({which}): n={len(smp)}, mean pileup crashes per hotspot {smp.pile_per_hs.mean():.2f}, share with any {100 * (smp.pile_per_hs > 0).mean():.0f}%")
    for o, gg in sob.groupby("output"):
        print(o, f"R2={gg.r2_cv.iloc[0]:.2f}", gg.sort_values("ST", ascending=False).head(6)[["input", "S1", "ST"]].round(3).to_dict("records"))
    print("PRCC of pile_yield:", ix[ix.output == "pile_yield"].sort_values("prcc", key=abs, ascending=False).head(6)[["input", "prcc"]].round(2).to_dict("records"))

f = Path("data/v3/sumo_inject.csv")
if f.exists():
    d = pairs.load(f); show("SUMO", pairs.summarize(d))
    bb = d.drop_duplicates(["design", "seed", "snap"]); print("SUMO base windows: crashes", int(bb.b_crashes.sum()), "veh-h", round(bb.b_veh_hours.sum()))
