"""Analysis of NHTSA Standing General Order crash reports for automated driving systems (ADS).
Input: data/sgo/ads.csv (public SGO incident-report file, ADS). Writes data/derived/sgo_*.csv and prints a summary.
    python3 analysis/sgo.py
"""
import sys, os, re
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; os.chdir(ROOT)
import numpy as np, pandas as pd

d = pd.read_csv("data/sgo/ads.csv", dtype=str, keep_default_na=False)
d["ver"] = pd.to_numeric(d["Report Version"]); d = d.sort_values("ver").drop_duplicates("Report ID", keep="last")
print("ADS reports (latest version of each):", len(d), "| incident months:", d["Incident Date"].min(), "...")
print(d["Reporting Entity"].value_counts().head(8).to_dict())

# ---- 1. crashes that involved two or more vehicles of the same fleet (from the narratives) ----
NAMES = {"Waymo LLC": "Waymo", "Zoox, Inc.": "Zoox", "Avride Inc.": "Avride", "Tesla, Inc.": "Tesla", "May Mobility": "May Mobility", "Motional": "Motional", "Nuro": "Nuro"}
multi = []
for _, r in d.iterrows():
    nm = NAMES.get(r["Reporting Entity"])
    if nm and re.search(rf"\b(another|second|other|two|both|additional)\s+(unoccupied\s+|empty\s+|stationary\s+|parked\s+)?{nm}", r.Narrative, re.I):
        multi.append(dict(report=r["Report ID"], entity=r["Reporting Entity"], month=r["Incident Date"], time=r["Incident Time (24:00)"], city=r.City,
                          crash_with=r["Crash With"], sv_move=r["SV Pre-Crash Movement"]))
multi = pd.DataFrame(multi); multi.to_csv("data/derived/sgo_same_fleet_mentions.csv", index=False)
print("\nreports whose narrative mentions a second vehicle of the same fleet:", len(multi))

# ---- 2. short-time coincidences within city and month (permutation test) ----
w = d[(d["Reporting Entity"] == "Waymo LLC") & d["Incident Time (24:00)"].str.match(r"^\d\d:\d\d$")].copy()
w["mins"] = w["Incident Time (24:00)"].str[:2].astype(int) * 60 + w["Incident Time (24:00)"].str[3:].astype(int)
w["cell"] = w.City + "|" + w["Incident Date"]
def close_pairs(df, col, window):
    n = 0
    for _, g in df.groupby("cell"):
        t = np.sort(g[col].to_numpy())
        if len(t) < 2: continue
        j = 0
        for i in range(len(t)):
            while t[i] - t[j] > window: j += 1
            n += i - j
    return n
rng = np.random.default_rng(1)
FAST = '--fast' in sys.argv
res = []
for window in (() if FAST else (2, 10, 30)):
    obs = close_pairs(w, "mins", window)
    perm = []
    for _ in range(2000):
        w["perm"] = w.groupby("City")["mins"].transform(lambda s: rng.permutation(s.to_numpy()))
        perm.append(close_pairs(w, "perm", window))
    perm = np.array(perm)
    res.append(dict(window_min=window, observed=obs, expected=perm.mean(), p_value=(perm >= obs).mean()))
res = pd.DataFrame(res)
if not FAST: res.to_csv("data/derived/sgo_time_coincidence.csv", index=False)
print("\nWaymo crash pairs in the same city and month within a few minutes of clock time (times permuted within city):"); print(res.round(3).to_string(index=False) if not FAST else '(skipped)')

# ---- 3. recurring single-vehicle scenarios: what the AV struck, by object type ----
obj = d[(d["Reporting Entity"] == "Waymo LLC") & d["Crash With"].isin(["Other Fixed Object", "Other, see Narrative", "Pole / Tree", "Animal"])
        & ~d["SV Pre-Crash Movement"].isin(["Stopped", "Parked"])].copy()   # the AV was moving: it struck the object
CATS = {"gate or arm": r"\bgate|parking arm|boom", "chain, rope or cable": r"\bchain|rope|cable|wire", "pole, post or bollard": r"\bpole\b|\bpost\b|bollard|sign pole",
        "debris or object in lane": r"debris|object in|tire|traffic cone|cone\b|box", "curb or median": r"\bcurb|median", "construction equipment or barrier": r"construction|barricade|barrier|fence",
        "animal": r"\bdog\b|\bcat\b|animal|bird|deer", "towed vehicle or trailer": r"being towed|towed (vehicle|car)|tow truck|trailer"}
obj["cat"] = [next((c for c, p in CATS.items() if re.search(p, t, re.I)), "other") for t in obj.Narrative]
tab = obj.groupby("cat").agg(reports=("Report ID", "size"), months=("Incident Date", "nunique"), cities=("City", "nunique"),
                             vehicles=("Same Vehicle ID", "nunique")).sort_values("reports", ascending=False)
tab.to_csv("data/derived/sgo_object_crashes.csv")
print("\nWaymo crashes with objects (Crash With = fixed object / other / pole / animal), by what was struck:"); print(tab.to_string())

# ---- 4. crash-type profile by software version (stratified permutation test) ----
v = d[d["Reporting Entity"] == "Waymo LLC"].copy()
v["sw"] = v["Automation Feature Version"].str.replace(r"\s+", " ", regex=True).str.replace("ADS Version", "ADS, Version").str.replace("ADS,Version", "ADS, Version")
v = v[v.sw.isin(["5th Generation ADS, Version 10", "5th Generation ADS, Version 11", "6th Generation ADS, Version 11"])]
v["type"] = v["Crash With"].where(v["Crash With"].isin(["Passenger Car", "SUV", "Pickup Truck", "Heavy Truck", "Bus", "Other Fixed Object"]), "Other") + "|" + v["SV Pre-Crash Movement"].where(v["SV Pre-Crash Movement"].isin(["Stopped", "Proceeding Straight", "Parked"]), "Other")
def cramer(df):
    ct = pd.crosstab(df.sw, df.type).to_numpy(float); n = ct.sum(); e = ct.sum(1, keepdims=True) * ct.sum(0, keepdims=True) / n
    return ((ct - e) ** 2 / np.where(e > 0, e, 1)).sum()
obs = cramer(v); perm = []
for _ in range(0 if FAST else 2000):
    v["sw"] = v.groupby("Incident Date")["sw"].transform(lambda s: rng.permutation(s.to_numpy())); perm.append(cramer(v))
perm = np.array(perm)
if not FAST: print(f"\nversion x crash-type chi-square {obs:.1f}, permutation within incident month: mean {perm.mean():.1f}, p = {(perm >= obs).mean():.3f}  (n = {len(v)})")
if not FAST: pd.DataFrame([dict(chi2=obs, perm_mean=perm.mean(), p=(perm >= obs).mean(), n=len(v))]).to_csv("data/derived/sgo_version_test.csv", index=False)
