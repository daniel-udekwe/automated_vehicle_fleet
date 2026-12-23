"""Figures for the paired-injection, regime, sensitivity, diversity and SUMO experiments.
Written to figures/ as PNG and TIFF (16 cm wide, 600 dpi, serif 9 pt), with the same style as make_figures.py.
    python3 analysis/make_figures_v3.py [names...]     (default: all that have data)
"""
import sys, os, json
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "analysis")); os.chdir(ROOT)
import numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt, matplotlib.ticker as mt
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap, Normalize
import matplotlib.font_manager as fm
import pairs

fam = next((f for f in ("Times New Roman", "Liberation Serif", "DejaVu Serif") if any(f == x.name for x in fm.fontManager.ttflist)), "serif")
plt.rcParams.update({"font.family": fam, "font.size": 9, "axes.linewidth": 0.6, "xtick.major.width": 0.6, "ytick.major.width": 0.6,
                     "xtick.minor.width": 0.4, "ytick.minor.width": 0.4, "xtick.major.size": 3, "ytick.major.size": 3,
                     "legend.fontsize": 8, "legend.frameon": False, "savefig.facecolor": "white", "mathtext.fontset": "stix",
                     "axes.titlesize": 9, "lines.linewidth": 1.0})
W = 16 / 2.54
CN, CI, CH, C3 = "#9e9e9e", "#257de0", "#f47230", "#00b894"
OUT = "figures/"; os.makedirs(OUT, exist_ok=True)
def tidy(ax):
    for s in ("top", "right"): ax.spines[s].set_visible(False)
def lab(ax, s, x=-0.02, y=1.04): ax.text(x, y, s, transform=ax.transAxes, ha="right", va="bottom")
def save(fig, name):
    fig.savefig(OUT + name + ".png", dpi=600)
    fig.savefig(OUT + name + ".tif", dpi=600, pil_kwargs={"compression": "tiff_lzw"})
    plt.close(fig)
SPEED = LinearSegmentedColormap.from_list("spd", ["#b2182b", "#f4a582", "#d9d9d9", "#92c5de", "#2166ac"])

# ============ paired injection: example and yields ============
def fig_pairs():
    TR = ["t", "id", "x", "lane", "v", "av", "ft", "wreck"]; CR = ["t", "x", "lane", "f", "l", "av", "ft", "dv", "sec"]
    EX = "data/v3/example/"
    fig = plt.figure(figsize=(W, 5.0))
    gs = fig.add_gridspec(2, 3, height_ratios=[1, 1], width_ratios=[1, 1, 0.04], hspace=0.62, wspace=0.12, left=0.085, right=0.92, top=0.95, bottom=0.14)
    t0, x0, x1, T = 7200.0, 700, 1300, 200
    for k, (tag, title) in enumerate((("base", "Base run (no AV fault)"), ("inj", "Paired run with one hotspot"))):
        ax = fig.add_subplot(gs[0, k]); tr = pd.read_csv(f"{EX}pair_{tag}.csv", names=TR)
        tr = tr[(tr.lane == 0) & (tr.t >= t0 - 30) & (tr.t <= t0 + T) & (tr.x.between(x0, x1))]
        segs, cols = [], []
        for vid, g in tr.groupby("id"):
            g = g.sort_values("t"); p = np.column_stack([g.t - t0, g.x])
            if len(p) < 2: continue
            segs.append(p); cols.append(g.v.mean())
        for vid, g in tr.groupby("id"):
            g = g.sort_values("t"); pts = np.column_stack([g.t.values - t0, g.x.values]).reshape(-1, 1, 2)
            if len(pts) < 2: continue
            lc = LineCollection(np.concatenate([pts[:-1], pts[1:]], axis=1), cmap=SPEED, norm=Normalize(0, 30), lw=0.35)
            lc.set_array(g.v.values[:-1]); ax.add_collection(lc)
            f = g[(g.ft == 2) & (g.av == 1)]
            if len(f): ax.plot(f.t - t0, f.x, ".", ms=1.6, color="#111111", mew=0)
        cr = pd.read_csv(f"{EX}pair_{tag}_crashes.csv", names=CR) if os.path.getsize(f"{EX}pair_{tag}_crashes.csv") else pd.DataFrame(columns=CR)
        cr = cr[(cr.lane == 0) & cr.x.between(x0, x1)]
        ax.plot(cr.t - t0, cr.x, "x", color="k", ms=4, mew=0.9)
        if tag == "inj":
            ax.axhline(998.8, color=CH, lw=0.8, ls=(0, (4, 2))); ax.text(T - 4, 998.8 + 8, "hotspot", color=CH, ha="right", va="bottom", fontsize=7.5)
            ax.axvspan(0, 120, color=CH, alpha=0.06, lw=0)
        ax.set_xlim(-30, T); ax.set_ylim(x0, x1); ax.set_xlabel("Time after snapshot (s)"); tidy(ax)
        if k == 0: ax.set_ylabel("Position, right lane (m)")
        else: ax.set_yticklabels([])
        ax.set_title(title, loc="left", fontsize=8.5); lab(ax, "(a)" if k == 0 else "(b)")
        ax.text(0.02, 0.03, f"{len(cr)} crash{'es' if len(cr) != 1 else ''}", transform=ax.transAxes, fontsize=7.5)
    cax = fig.add_subplot(gs[0, 2]); cb = fig.colorbar(plt.cm.ScalarMappable(norm=Normalize(0, 30), cmap=SPEED), cax=cax); cb.set_label("Speed (m/s)"); cb.outline.set_linewidth(0.4)
    # yields
    d = pairs.load("data/v3/e1_base.csv"); s = pairs.summarize(d).set_index("design")
    ax = fig.add_subplot(gs[1, :2])
    groups = [("lamh0.01_crash0", "Calibrated humans,\nremoval"), ("lamh0.01_crash2", "Calibrated humans,\nwreckage"),
              ("lamh2_crash0", "Original humans,\nremoval"), ("lamh2_crash2", "Original humans,\nwreckage")]
    xs = []; xl = []
    for gi, (tag, name) in enumerate(groups):
        for fi, (ft, fname) in enumerate((("mix", "Mixed"), ("md", "Missed det."))):
            base = gi * 5.2 + fi * 2.4
            for ai, (arm, col) in enumerate((("sf", CI), ("hs", CH))):
                r = s.loc[f"{arm}_{ft}_{tag}"]; x = base + ai * 1.0
                tot, pl = r.crashes_per1000f, r.pile3_per1000f
                ax.bar(x, tot - pl, 0.9, color=col, alpha=0.45, lw=0); ax.bar(x, pl, 0.9, bottom=tot - pl, color=col, lw=0)
                ax.errorbar(x, tot, yerr=1.96 * r.crashes_per1000f_se, color="k", lw=0.6, capsize=1.5, capthick=0.6)
            xs.append(base + 0.5); xl.append(fname)
        ax.text(gi * 5.2 + 1.7, -0.16, name, ha="center", va="top", fontsize=7.5, transform=ax.get_xaxis_transform())
    ax.set_xticks(xs); ax.set_xticklabels(xl, fontsize=7.5); ax.set_ylabel("Crashes per 1,000 AV faults"); tidy(ax)
    ax.set_xlim(-0.8, 3 * 5.2 + 4.2); ax.set_ylim(0, 60)
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=CI, alpha=0.45, lw=0, label="Independent fault, outside pileups"), Patch(color=CH, alpha=0.45, lw=0, label="Hotspot, outside pileups"),
                       Patch(color=CH, lw=0, label="Hotspot, inside pileups")], loc="lower left", ncol=3, fontsize=7.5, bbox_to_anchor=(0.0, 1.0), handlelength=1.2, columnspacing=1.0)
    lab(ax, "(c)", x=-0.035, y=1.1)
    save(fig, "fig_pairs")

# ============ regime: lifetime x failure probability ============
def fig_regime():
    d = pairs.load("data/v3/e3_lifetime_q.csv"); s = pairs.summarize(d)
    s = s[~s.design.str.startswith("wreck")].copy()
    s["TP"] = s.design.str.extract(r"tp(\d+)")[0].astype(int); s["Q"] = s.design.str.extract(r"q([\d.]+)")[0].astype(float)
    e1 = pairs.summarize(pairs.load("data/v3/e1_base.csv")).set_index("design")
    ind = e1.loc["sf_mix_lamh0.01_crash0"]
    fig, axs = plt.subplots(1, 3, figsize=(W, 2.45), gridspec_kw=dict(wspace=0.42, left=0.08, right=0.99, top=0.88, bottom=0.2))
    cols = {120: "#fdae6b", 600: CH, 3600: "#8c2d04"}
    for TP, g in s.groupby("TP"):
        g = g.sort_values("Q"); lbl = {120: "2 min", 600: "10 min", 3600: "1 h"}[TP]
        axs[0].errorbar(g.Q, g.pile3_per1000f, yerr=1.96 * g.pile3_per1000f_se, color=cols[TP], marker="o", ms=3, lw=1, capsize=1.5, label=lbl)
        axs[1].errorbar(g.Q, g.crashes_per1000f, yerr=1.96 * g.crashes_per1000f_se, color=cols[TP], marker="o", ms=3, lw=1, capsize=1.5)
        axs[2].plot(g.Q, 100 * g.p_ev5, color=cols[TP], marker="o", ms=3, lw=1)
    axs[1].axhspan(ind.crashes_per1000f - 1.96 * ind.crashes_per1000f_se, ind.crashes_per1000f + 1.96 * ind.crashes_per1000f_se, color=CI, alpha=0.15, lw=0)
    axs[1].axhline(ind.crashes_per1000f, color=CI, lw=0.8); axs[1].text(0.021, ind.crashes_per1000f - 1.5, "independent", color=CI, fontsize=7.5, va="top")
    for ax, yl, l in zip(axs, ("Pileup crashes per 1,000 faults", "Crashes per 1,000 faults", "Hotspots with an event $\\geq$ 5 (%)"), "abc"):
        ax.set_xscale("log"); ax.set_xticks([0.02, 0.05, 0.1, 0.2, 0.4, 0.8]); ax.xaxis.set_major_formatter(mt.FuncFormatter(lambda v, p: f"{v:g}"))
        ax.xaxis.set_minor_locator(mt.NullLocator()); ax.set_xlabel("Failure probability per pass, $Q$"); ax.set_ylabel(yl); tidy(ax); lab(ax, f"({l})"); ax.set_ylim(bottom=0)
    axs[0].legend(title="Hotspot lifetime", fontsize=7.5, title_fontsize=7.5, loc="upper left")
    save(fig, "fig_regime")

# ============ projection to deployed fault rates ============
def yields_for_projection():
    e1 = pairs.summarize(pairs.load("data/v3/e1_base.csv")).set_index("design")
    s = pairs.summarize(pairs.load("data/v3/e3_lifetime_q.csv")); s = s[~s.design.str.startswith("wreck")].copy()
    s["Q"] = s.design.str.extract(r"q([\d.]+)")[0].astype(float)
    q = s.groupby("Q").apply(lambda g: pd.Series(dict(pile=np.average(g.pile3_per1000f, weights=1 / g.pile3_per1000f_se.clip(lower=0.2) ** 2),
                                                     crash=np.average(g.crashes_per1000f, weights=1 / g.crashes_per1000f_se ** 2))))
    ind = e1.loc[["sf_mix_lamh0.01_crash0", "sf_mix_lamh2_crash0", "sf_mix_lamh0.01_crash2"]]
    dd = pairs.load("data/v3/e1_base.csv"); n_ind = (dd.design.str.startswith("sf_") & dd.design.str.endswith("crash0")).sum()   # no pileup in any of them
    return q, e1, n_ind

def fig_project():
    q, e1, n_ind = yields_for_projection()
    r = np.logspace(-1, 2, 50)    # hazardous AV faults per million AV-km
    fig, ax = plt.subplots(figsize=(W, 2.8)); fig.subplots_adjust(left=0.09, right=0.64, top=0.95, bottom=0.16)
    cols = {0.8: "#8c2d04", 0.4: CH, 0.2: "#fdae6b", 0.1: "#fdd0a2"}
    for Q in (0.8, 0.4, 0.2, 0.1):
        y = q.loc[Q, "pile"]; ax.plot(r, r * y / 1000, color=cols[Q], lw=1.3, label=f"Hotspots, $Q$ = {Q:g}")
    ub = 1000 * 3.0 / n_ind   # 95% upper bound per 1,000 faults with zero pileups observed
    ax.plot(r, r * ub / 1000, color=CI, lw=1.0, ls=(0, (4, 2)), label="Independent faults (95% upper bound)")
    ax.axhline(1.0, color="#555555", lw=0.6); ax.text(0.11, 1.12, "Police-reported crashes, urban interstate", fontsize=7, color="#555555", va="bottom")
    ax.axhline(0.71 / 1.609, color="#555555", lw=0.6, ls=":"); ax.text(0.11, 0.71 / 1.609 * 0.84, "Injury crashes, one driverless fleet", fontsize=7, color="#555555", va="top")
    ax.axvspan(1e6 / (20000 * 1.609) / 3, 1e6 / (20000 * 1.609) * 3, color="#cccccc", alpha=0.25, lw=0)
    ax.text(1e6 / (20000 * 1.609), 4, "disengagements,\none fleet", ha="center", fontsize=7, color="#555555")
    ax.set_xscale("log"); ax.set_yscale("log"); ax.set_xlim(0.1, 100); ax.set_ylim(1e-4, 10)
    ax.set_xlabel("Hazardous AV faults per million AV$\\cdot$km"); ax.set_ylabel("Pileup crashes per million AV$\\cdot$km"); tidy(ax)
    ax.legend(fontsize=7.5, loc="center left", bbox_to_anchor=(1.02, 0.5))
    save(fig, "fig_project")

# ============ model diversity per fault ============
def fig_diversity():
    s = pairs.summarize(pairs.load("data/v3/e4_diversity.csv"))
    s["K"] = s.design.str.extract(r"K(\d+)")[0].astype(int); s["p"] = s.design.str.extract(r"_p([\d.]+)")[0].astype(float)
    e1 = pairs.summarize(pairs.load("data/v3/e1_base.csv")).set_index("design"); ind = e1.loc["sf_mix_lamh0.01_crash0"]
    fig, axs = plt.subplots(1, 2, figsize=(W * 0.75, 2.3), gridspec_kw=dict(wspace=0.4, left=0.11, right=0.98, top=0.9, bottom=0.2))
    for p, col, mk in ((0.8, CH, "o"), (1.0, "#8c2d04", "s")):
        g = s[s.p == p].sort_values("K")
        axs[0].errorbar(g.K, g.pile3_per1000f, yerr=1.96 * g.pile3_per1000f_se, color=col, marker=mk, ms=3, capsize=1.5, label=f"{p:.0%} AVs")
        axs[1].errorbar(g.K, g.crashes_per1000f, yerr=1.96 * g.crashes_per1000f_se, color=col, marker=mk, ms=3, capsize=1.5)
    axs[1].axhspan(ind.crashes_per1000f - 1.96 * ind.crashes_per1000f_se, ind.crashes_per1000f + 1.96 * ind.crashes_per1000f_se, color=CI, alpha=0.15, lw=0)
    axs[1].axhline(ind.crashes_per1000f, color=CI, lw=0.8); axs[1].text(1.05, ind.crashes_per1000f - 6.5, "independent, 80% AVs", color=CI, fontsize=7, ha="left", va="top")
    for ax, yl, l in zip(axs, ("Pileup crashes per 1,000 faults", "Crashes per 1,000 faults"), "ab"):
        ax.set_xscale("log"); ax.set_xticks([1, 2, 3, 5, 10]); ax.xaxis.set_major_formatter(mt.ScalarFormatter()); ax.xaxis.set_minor_locator(mt.NullLocator())
        ax.set_xlabel("Number of driving models, $K$"); ax.set_ylabel(yl); ax.set_ylim(bottom=0); tidy(ax); lab(ax, f"({l})")
    axs[0].legend(fontsize=7.5)
    save(fig, "fig_diversity")

# ============ sensitivity analysis ============
LABELS = {"Q": "Failure prob. per pass $Q$", "TP": "Hotspot lifetime $T_P$", "qmain": "Demand", "mdspan": "Missed det.: spread",
          "mdmin": "Missed det.: min. duration", "aT": "AV time headway", "p": "AV share", "lamh": "Human lapse rate",
          "hdelay": "Human reaction delay", "aam": "AV max. acceleration", "hT": "Human time headway", "hsboth": "Both lanes covered",
          "hbmax": "Human max. deceleration", "abmax": "AV max. deceleration", "pbdec": "Phantom brake: deceleration",
          "pbmin": "Phantom brake: min. duration", "pbspan": "Phantom brake: spread"}
def fig_sens():
    sob = pd.read_csv("data/derived/sa_md_sobol.csv"); smp = pd.read_csv("data/derived/sa_md_samples.csv")
    fig = plt.figure(figsize=(W, 4.4))
    gs = fig.add_gridspec(2, 4, width_ratios=[1.35, 1, 1, 1], hspace=0.6, wspace=0.55, left=0.2, right=0.965, top=0.93, bottom=0.11)
    for r, (o, title) in enumerate((("pile_per_hs", "Pileup crashes per hotspot"), ("p_ev5", "Hotspots with an event $\\geq$ 5"))):
        ax = fig.add_subplot(gs[r, 0]); g = sob[sob.output == o].sort_values("ST")
        g = g.tail(8); y = np.arange(len(g))
        ax.barh(y, g.ST, 0.7, color=CH, alpha=0.45, lw=0, label="Total"); ax.barh(y, g.S1.clip(lower=0), 0.7, color=CH, lw=0, label="First order")
        ax.set_yticks(y); ax.set_yticklabels([LABELS[k] for k in g.input], fontsize=7.5); ax.set_xlim(0, 1); ax.set_xlabel("Sobol index"); tidy(ax)
        ax.set_title(f"{title}\n(surrogate $R^2$ = {g.r2_cv.iloc[0]:.2f})", fontsize=8, loc="left")
        if r == 0: ax.legend(fontsize=7, loc="lower right")
        lab(ax, "(a)" if r == 0 else "(e)", x=-0.62)
    def binned(ax, k, out, log, xl, l):
        x = smp[k].to_numpy(float); y = smp[out].to_numpy(float)
        edges = np.quantile(x, np.linspace(0, 1, 9)); mid = []; m = []; lo = []; hi = []
        rng = np.random.default_rng(1)
        for a, b in zip(edges[:-1], edges[1:]):
            sel = (x >= a) & (x <= b); yy = y[sel]
            bs = [rng.choice(yy, len(yy)).mean() for _ in range(300)]
            mid.append(np.exp(np.log(x[sel]).mean()) if log else x[sel].mean()); m.append(yy.mean()); lo.append(np.percentile(bs, 2.5)); hi.append(np.percentile(bs, 97.5))
        ax.fill_between(mid, lo, hi, color=CH, alpha=0.18, lw=0); ax.plot(mid, m, "o-", color=CH, ms=2.5)
        if log:
            ax.set_xscale("log"); ax.set_xticks([0.02, 0.1, 1] if k == "Q" else [30, 100, 1000])
            ax.xaxis.set_major_formatter(mt.FuncFormatter(lambda v, p: f"{v:g}")); ax.xaxis.set_minor_formatter(mt.NullFormatter())
        if k == "qmain": ax.set_xticks([2000, 2800, 3600])
        ax.set_xlabel(xl); tidy(ax); lab(ax, f"({l})"); ax.set_ylim(bottom=0)
    specs = [("Q", True, "$Q$", "b"), ("TP", True, "$T_P$ (s)", "c"), ("qmain", False, "Demand (veh/h)", "d")]
    for c, (k, log, xl, l) in enumerate(specs):
        ax = fig.add_subplot(gs[0, c + 1]); binned(ax, k, "pile_per_hs", log, xl, l)
        if c == 0: ax.set_ylabel("Pileup crashes\nper hotspot")
    specs = [("Q", True, "$Q$", "f"), ("hdelay", False, "Human delay (s)", "g"), ("mdmin", False, "Min. missed det. (s)", "h")]
    for c, (k, log, xl, l) in enumerate(specs):
        ax = fig.add_subplot(gs[1, c + 1]); smp["p_ev5_pct"] = 100 * smp.p_ev5; binned(ax, k, "p_ev5_pct", log, xl, l)
        if c == 0: ax.set_ylabel("Hotspots with an\nevent $\\geq$ 5 (%)")
    save(fig, "fig_sens")

# ============ SUMO validation ============
SUMO_NAMES = [("sumo_hs_mix", "Mixed types (i)"), ("sumo_hs_md", "Missed detection (i)"), ("sumo_hs_pb", "Phantom brake (i)"),
              ("sumo_hs_krauss_acc", "Krauss humans, ACC AVs (ii)"), ("sumo_hs_sl2015", "Sublane model SL2015 (iii)"),
              ("sumo_hs_K3", "Three driving models (i)"), ("sumo_hs_p50", "50% AVs (i)"), ("sumo_hs_q2500", "2,500 veh/h (i)"),
              ("sumo_hs_tp600_q0.1", "$T_P$ = 10 min, $Q$ = 0.1 (i)"), ("sumo_long_hs_mix", "12 km network (i)")]
def fig_sumo():
    from matplotlib.patches import Polygon, Rectangle
    d = pairs.load("data/v3/sumo_inject.csv"); s = pairs.summarize(d).set_index("design")
    e1 = pairs.summarize(pairs.load("data/v3/e1_base.csv")).set_index("design")
    fig = plt.figure(figsize=(W, 4.9))
    gs = fig.add_gridspec(2, 2, height_ratios=[0.42, 1.6], width_ratios=[1.25, 1], hspace=0.22, wspace=0.08, left=0.27, right=0.98, top=0.97, bottom=0.15)
    ax = fig.add_subplot(gs[0, :]); ax.set_xlim(-0.3, 12.3); ax.set_ylim(-1.3, 1.5); ax.axis("off")
    ax.add_patch(Rectangle((0, 0), 12, 0.8, fc="#efefef", ec="k", lw=0.6)); ax.plot([0, 12], [0.4, 0.4], color="k", lw=0.4, ls=(0, (4, 3)))
    for x0 in (2, 6, 10):
        ax.add_patch(Polygon([[x0 - 0.35, -0.9], [x0, -0.25], [x0 + 0.3, -0.25], [x0 + 0.3, 0], [x0, 0], [x0 - 0.55, -0.75]], closed=True, fc="#efefef", ec="k", lw=0.5))
        ax.text(x0 - 0.5, -1.05, "on", ha="center", va="top", fontsize=7)
    for x0 in (4, 8):
        ax.add_patch(Polygon([[x0 - 0.3, 0], [x0, 0], [x0 + 0.55, -0.75], [x0 + 0.35, -0.9], [x0, -0.25], [x0 - 0.3, -0.25]], closed=True, fc="#efefef", ec="k", lw=0.5))
        ax.text(x0 + 0.5, -1.05, "off", ha="center", va="top", fontsize=7)
    for k in range(0, 13, 2): ax.plot([k, k], [0.8, 0.95], "k", lw=0.5); ax.text(k, 1.0, f"{k} km", ha="center", va="bottom", fontsize=7)
    ax.text(-0.3, 1.35, "(a)", ha="left", va="bottom")
    rows = [("Purpose-built, mixed types", e1.loc["hs_mix_lamh0.01_crash0"]), ("Purpose-built, missed detection", e1.loc["hs_md_lamh0.01_crash0"])]
    rows += [(nm, s.loc[k]) for k, nm in SUMO_NAMES if k in s.index]
    y = np.arange(len(rows))[::-1]
    ax1 = fig.add_subplot(gs[1, 0]); ax2 = fig.add_subplot(gs[1, 1], sharey=ax1)
    for yy, (nm, r) in zip(y, rows):
        col = CN if nm.startswith("Purpose") else CH
        ax1.errorbar(r.pile3_per1000f, yy, xerr=1.96 * r.pile3_per1000f_se, fmt="o", color=col, ms=3.5, capsize=1.5, lw=0.8)
        ax2.errorbar(100 * r.p_ev5, yy, fmt="s", color=col, ms=3.5)
    ax1.set_yticks(y); ax1.set_yticklabels([n for n, _ in rows], fontsize=7.5); ax1.axvline(0, color="k", lw=0.5)
    ax1.set_xlabel("Pileup crashes per 1,000 AV faults (hotspots)"); tidy(ax1); lab(ax1, "(b)", x=-0.01, y=1.0)
    ax2.set_xlabel("Hotspots with an event $\\geq$ 5 (%)"); tidy(ax2); plt.setp(ax2.get_yticklabels(), visible=False); lab(ax2, "(c)", x=-0.01, y=1.0)
    ax1.axhline(len(rows) - 2.5, color="#999999", lw=0.5, ls=":")
    ind = [(k, s.loc[k]) for k in ("sumo_sf_mix", "sumo_sf_md") if k in s.index]
    if ind:
        txt = "; ".join(f"{'mixed' if 'mix' in k else 'missed det.'}: {r.crashes_per1000f:.0f} crashes, {r.pile3_per1000f:.1f} in pileups" for k, r in ind)
        ax1.text(-0.45, -0.2, "SUMO independent faults per 1,000 faults: " + txt, transform=ax1.transAxes, fontsize=7, va="top")
    save(fig, "fig_sumo")

FIGS = {"pairs": fig_pairs, "regime": fig_regime, "project": fig_project, "diversity": fig_diversity, "sens": fig_sens, "sumo": fig_sumo}
if __name__ == "__main__":
    for name in (sys.argv[1:] or FIGS):
        try: FIGS[name](); print("ok", name)
        except FileNotFoundError as e: print("skip", name, e)
