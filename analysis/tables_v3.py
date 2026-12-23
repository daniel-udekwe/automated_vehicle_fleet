"""LaTeX tables and key numbers for the paired-injection experiments; written to data/derived/tex/.
    python3 analysis/tables_v3.py
"""
import sys, os
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "analysis")); os.chdir(ROOT)
import numpy as np, pandas as pd
import pairs
OUT = Path("data/derived/tex"); OUT.mkdir(parents=True, exist_ok=True)
def f(m, se, nd=1): return f"{m:.{nd}f} ({se:.{nd}f})" if se == se else f"{m:.{nd}f} (--)"

def wreck_table():
    s = pairs.summarize(pairs.load("data/v3/e3_lifetime_q.csv")).set_index("design")
    rows = []
    for TP, tpl in ((120, "2 min"), (600, "10 min")):
        for Q in (0.8, 0.2, 0.05):
            r0 = s.loc[f"tp{TP}_q{Q}"]; r2 = s.loc[f"wreck_tp{TP}_q{Q}"]
            rows.append(f"{tpl} & {Q:g} & {r0.faults_per_inj:.0f} & {r2.faults_per_inj:.0f} & {f(r0.crashes_per1000f, r0.crashes_per1000f_se)} & {f(r2.crashes_per1000f, r2.crashes_per1000f_se)} & "
                        f"{f(r0.pile3_per1000f, r0.pile3_per1000f_se)} & {f(r2.pile3_per1000f, r2.pile3_per1000f_se)} & {r2.secondary_per1000f:.1f} & {100 * r0.p_ev5:.1f} & {100 * r2.p_ev5:.1f} \\\\")
    tex = r"""\begin{table*}[width=\textwidth,cols=11,pos=t]
\caption{Removal and wreckage rules for hotspots of different lifetime and failure probability (960 injections per cell; calibrated human lapses), mean (SE)}\label{tab:wreck}
\small\setlength{\tabcolsep}{4pt}
\begin{tabular*}{\tblwidth}{@{\extracolsep{\fill}}lcrrcccccrr@{}}
\toprule
 & & \multicolumn{2}{c}{Faults per hotspot} & \multicolumn{2}{c}{Crashes per 1,000 faults} & \multicolumn{2}{c}{Pileup crashes per 1,000 faults} & Secondary & \multicolumn{2}{c}{Events $\geq$ 5 (\%)} \\
$T_P$ & $Q$ & Rem. & Wreck & Rem. & Wreck & Rem. & Wreck & Wreck & Rem. & Wreck \\
\midrule
""" + "\n".join(rows) + r"""
\bottomrule
\end{tabular*}
\par\smallskip\raggedright\footnotesize Note: Rem., removal rule; Wreck, wreckage rule with a clearance time of 30 min. Secondary: crashes with a wrecked vehicle per 1,000 faults. Events $\geq$ 5: share of hotspots that produced an event of five or more crashes.
\end{table*}
"""
    (OUT / "tab_wreck.tex").write_text(tex)

def sumo_table():
    p = Path("data/v3/sumo_inject.csv")
    if not p.exists(): return
    d = pairs.load(p); s = pairs.summarize(d).set_index("design")
    names = {"sumo_hs_mix": "Hotspot, mixed types", "sumo_hs_md": "Hotspot, missed detection", "sumo_hs_pb": "Hotspot, phantom brake",
             "sumo_sf_mix": "Independent, mixed types", "sumo_sf_md": "Independent, missed detection", "sumo_hs_K3": "Hotspot, three models",
             "sumo_hs_p50": "Hotspot, 50\\% AVs", "sumo_hs_q2500": "Hotspot, 2,500 veh/h", "sumo_hs_tp600_q0.1": "Hotspot, $T_P$ = 10 min, $Q$ = 0.1",
             "sumo_hs_krauss_acc": "Hotspot, Krauss humans and ACC AVs", "sumo_hs_sl2015": "Hotspot, sublane model SL2015", "sumo_long_hs_mix": "Hotspot, 12 km network"}
    rows = []
    for k, nm in names.items():
        if k not in s.index: continue
        r = s.loc[k]
        rows.append(f"{nm} & {int(r.pairs)} & {r.faults_per_inj:.1f} & {f(r.crashes_per1000f, r.crashes_per1000f_se)} & {f(r.pile3_per1000f, r.pile3_per1000f_se)} & {100 * r.p_ev5:.1f} & {int(r.max_event)} \\\\")
    tex = r"""\begin{table*}[width=\textwidth,cols=7,pos=t]
\caption{Paired injections in SUMO (3,900 veh/h and 80\% AVs unless stated), mean (SE)}\label{tab:sumo}
\begin{tabular*}{\tblwidth}{@{\extracolsep{\fill}}lrrcccr@{}}
\toprule
Design & Injections & \makecell{Faults per\\ injection} & \makecell{Crashes per\\ 1,000 faults} & \makecell{Pileup crashes\\ per 1,000 faults} & \makecell{Events $\geq$ 5\\ (\%)} & \makecell{Largest\\ event} \\
\midrule
""" + "\n".join(rows) + r"""
\bottomrule
\end{tabular*}
\par\smallskip\raggedright\footnotesize Note: Model combination (i) (EIDM humans, IDM AVs, LC2013) unless stated. Events $\geq$ 5: share of injections that produced an event of five or more crashes. The SL2015 run comprises one seed, because the sublane model ran about ten times slower; no clustered standard error is given for it. The 12 km run comprises two seeds (48 injections), so its standard error is approximate.
\end{table*}
"""
    (OUT / "tab_sumo.tex").write_text(tex)

if __name__ == "__main__":
    wreck_table(); sumo_table(); print("written to", OUT)
