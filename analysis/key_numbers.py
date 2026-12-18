"""Print the numbers reported in the manuscript's tables and text, from data/raw.
Run:  python3 analysis/key_numbers.py
"""
import sys, os
from pathlib import Path
import numpy as np, pandas as pd
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "analysis")); os.chdir(ROOT)
from cols import load_road2 as load, load_sumo, MERGE, add_rates
pd.set_option("display.width", 200); RAW = "data/raw/"
def ms(v, nd=2): return f"{v.mean():.{nd}f} ({v.sem():.{nd}f})"
def evge(d, k): return d[[f"ev{i}" for i in range(k, 9)]].sum(axis=1) / d.veh_hours * 1000
def per_fault(d): return d.av_faults.sum() / d.veh_hours.sum() * 1000          # faults per 1,000 veh-h
def diff(a, b, c): x = a[c].mean() - b[c].mean(); return x, np.sqrt(a[c].sem() ** 2 + b[c].sem() ** 2)

main = pd.concat([load(RAW + "main_hotspot_and_noAV.csv"), load(RAW + "main_independent.csv")])
print("== Main experiment (Fig. 2, Table 2): mean (SE) over runs, rates per 1,000 veh-h")
rows = []
for q, p in [(2800, .5), (3400, .5), (3400, .8), (3400, 1.0)]:
    for arm in ("no_av_faults", "independent", "hotspot_1_model", "hotspot_3_models"):
        v = main[(main.q_main == q) & (main.p == p) & (main.arm == arm)]
        rows.append({"demand": q + 500, "av_share": p, "arm": arm, "runs": len(v), "veh_h": round(v.veh_hours.sum()),
                     "faults_per_1000_AV_km": round(v.av_faults.sum() / v.av_km.sum() * 1000, 2) if v.av_faults.sum() else 0,
                     "crash_rate": ms(v.crash_rate, 1), "events_ge3": ms(evge(v, 3)), "events_ge5": ms(evge(v, 5)),
                     "pileup_crash_rate": ms(v.pile), "severe_ge8ms": ms(v.severe / v.veh_hours * 1000, 1),
                     "largest_event": int(v.max_event.max()), "mean_impact_dv": round(v.sum_impact_dv.sum() / max(v.crashes.sum(), 1), 2)})
print(pd.DataFrame(rows).to_string(index=False))
for q, p in [(2800, .5), (3400, .5), (3400, .8), (3400, 1.0)]:
    H = main[(main.q_main == q) & (main.p == p) & (main.arm == "hotspot_1_model")]; I = main[(main.q_main == q) & (main.p == p) & (main.arm == "independent")]
    for c in ("crash_rate", "pile"):
        x, se = diff(H, I, c); print(f"  {q + 500} veh/h, {p:.0%} AVs: hotspot minus independent {c}: {x:+.2f} (SE {se:.2f})")

fu = pd.concat([load(RAW + f, labelled=True) for f in ("followup_hotspot_and_noAV.csv", "followup_independent.csv", "diversity_K2_K5.csv",
                                                     "below_capacity_hotspot.csv", "below_capacity_independent.csv")])
G = {k: v for k, v in fu.groupby("label")}
for (q, p, arm), v in main.groupby(["q_main", "p", "arm"]):
    G[f"main{int(q)}_{p:.1f}_" + {"no_av_faults": "N", "independent": "ind", "hotspot_1_model": "hot", "hotspot_3_models": "K3"}[arm]] = v

print("\n== Fault-rate scaling (Fig. 4), 3,900 veh/h, 80% AVs")
LV = [("x0.5", "half_hot", "half_ind", "half_N"), ("base", "main3400_0.8_hot", "main3400_0.8_ind", "main3400_0.8_N"),
      ("x3", "med_hot", "med_ind", "med_N"), ("x10", "high_hot", "high_ind", "high_N")]
xs, ys = [], []
for nm, h, i, n in LV:
    H, I, N = G[h], G[i], G[n]; fr = H.av_faults.sum() / H.av_km.sum() * 1000; xs.append(fr); ys.append(H.pile.mean())
    out = [f"{nm:5s} faults/1000 AV-km {fr:5.2f}", f"pileup H {H.pile.mean():.2f} I {I.pile.mean():.2f} N {N.pile.mean():.2f}"]
    for a, A in (("H", H), ("I", I)):
        f = per_fault(A); out.append(f"{a}: crashes/1000 faults {(A.crash_rate.mean() - N.crash_rate.mean()) / f * 1000:.1f}, in pileups {(A.pile.mean() - N.pile.mean()) / f * 1000:.1f}")
    x, se = diff(H, I, "crash_rate"); out.append(f"H-I crash rate {x:+.1f} (SE {se:.1f})"); print("  " + " | ".join(out))
print(f"  log-log slope of the hotspot pileup crash rate: {np.polyfit(np.log(xs), np.log(ys), 1)[0]:.2f}")

print("\n== Fault type (Fig. 5(a)), 3,900 veh/h, 80% AVs")
fs = pd.concat([load(RAW + "failsafe_hotspot.csv").assign(label="stop_hot"), load(RAW + "failsafe_independent.csv").assign(label="stop_ind")])
for p in (0.8, 1.0):
    for lab in ("stop_hot", "stop_ind"):
        v = fs[(fs.p == p) & (fs.label == lab)]; print(f"  fail-safe {lab} {p:.0%} AVs: crash rate {ms(v.crash_rate, 1)}, events>=3 {evge(v, 3).mean():.2f}, travel time {v.mean_travel_time_s.mean():.1f} s")
for nm in ("brake", "blind", "soft"):
    H, I = G[f"{nm}_hot"], G[f"{nm}_ind"]
    print(f"  {nm:5s}: crash rate H {ms(H.crash_rate, 1)} I {ms(I.crash_rate, 1)}; pileup H {ms(H.pile)} I {ms(I.pile)}; events>=5 H {evge(H, 5).mean():.2f}")
print(f"  no AV faults, lapses halved: crash rate {ms(G['soft_N'].crash_rate, 1)}")
for tag in ("main3400_0.8_N", "main3400_1.0_N"):
    print(f"  {tag} travel time {G[tag].mean_travel_time_s.mean():.1f} s")

print("\n== Model diversity (Fig. 5(b)): pileup crash rate, faults per 1,000 AV-km")
for p in ("0.8", "1.0"):
    base = G[f"main3400_{p}_hot"].pile.mean()
    for lab in (f"main3400_{p}_hot", f"K2m_{p}", f"K3m_{p}", f"K5m_{p}", f"K10m_{p}"):
        v = G[lab]; print(f"  {lab:18s} {ms(v.pile)}  reduction {100 * (1 - v.pile.mean() / base):5.1f}%  faults/1000 AV-km {v.av_faults.sum() / v.av_km.sum() * 1000:.2f}  events>=5 {evge(v, 5).mean():.3f}")

print("\n== Below capacity (2,500 veh/h, 80% AVs)")
for lab in ("lowcap_hot", "lowcap_ind"):
    v = G[lab]; print(f"  {lab}: crash rate {ms(v.crash_rate)}, pileup {ms(v.pile, 3)}, largest event {int(v.max_event.max())}")

print("\n== Hotspot lifetime and crash rule (highest fault-rate level, 20 runs per arm)")
s1 = load(RAW + "lifetime_crashrule_hotspot.csv"); s1b = load(RAW + "lifetime_crashrule_independent.csv")
for (cm, tp), H in s1[s1.rho == 1].groupby(["crash_mode", "TP"]):
    I = s1b[(s1b.crash_mode == cm) & (s1b.TP == tp)]
    x, se = diff(H, I, "crash_rate"); print(f"  crash rule {'remove' if cm == 0 else 'reset'}, lifetime {tp:.0f} s: H-I crash rate {x:+.1f} (SE {se:.1f}); worst 30 s window H {H.max_pileup_30s.mean():.1f} I {I.max_pileup_30s.mean():.1f}")
r1 = load(RAW + "twolane_rates_hotspot_and_noAV.csv"); r1b = load(RAW + "twolane_rates_independent.csv")
H = r1[(r1.rho == 1) & (r1.lam_h == 20) & (r1.q_main == 3400) & (r1.p == 0.8)]; I = r1b[(r1b.lam_h == 20) & (r1b.q_main == 3400) & (r1b.p == 0.8)]
x, se = diff(H, I, "crash_rate"); print(f"  base lifetime 120 s (remove): H {H.crash_rate.mean():.1f} I {I.crash_rate.mean():.1f}; H-I {x:+.1f} (SE {se:.1f})")

print("\n== Road geometry, highest fault-rate level, 80% AVs")
sl = pd.concat([add_rates(pd.read_csv(RAW + f, names=MERGE)).assign(arm=a) for f, a in (("singlelane_hotspot.csv", "H"), ("singlelane_independent.csv", "I"))])
sl = sl[(sl.q_main == 1700) & (sl.p == 0.8)]
print(f"  one lane (2,000 veh/h): H {sl[sl.arm == 'H'].crash_rate.mean():.1f}  I {sl[sl.arm == 'I'].crash_rate.mean():.1f}")
print(f"  two lanes (3,900 veh/h): H {H.crash_rate.mean():.1f}  I {I.crash_rate.mean():.1f}")

print("\n== SUMO reproduction (Table 3)")
su = pd.concat([load_sumo(RAW + "sumo_hotspot_and_noAV.csv"), load_sumo(RAW + "sumo_independent.csv")])
N = su[su.arm == "N"]
for arm in ("N", "I", "H"):
    v = su[su.arm == arm]
    line = f"  {arm}: runs {len(v)}, crash rate {ms(v.crash_rate, 1)}, events>=5 {ms(evge(v, 5))}, pileup {ms(v.pile, 1)}, largest event {int(v.max_event.max())}"
    if arm != "N":
        f = per_fault(v); line += f", faults/1000 AV-km {v.av_faults.sum() / v.av_km.sum() * 1000:.1f}, crashes/1000 faults {(v.crash_rate.mean() - N.crash_rate.mean()) / f * 1000:.1f}, in pileups {v.pile.mean() / f * 1000:.1f}"
    print(line)
