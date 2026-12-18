"""Manuscript figures (16 cm wide, 600 dpi, serif 9 pt), written to figures/ as PNG and TIFF.
Fig. 1 design and fault maps; Fig. 2 crash outcomes; Fig. 3 anatomy of a pileup;
Fig. 4 scaling with the fault rate; Fig. 5 fault type, diversity and event definition;
Fig. 6 robustness forest plot.
Run from anywhere:  python3 analysis/make_figures.py
Inputs: data/raw, data/logs/examples, data/derived (run analysis/mech.py and analysis/evdef.py first
if you regenerate the logs)."""
import sys, os, glob
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "analysis")); os.chdir(ROOT)
import numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt, matplotlib.ticker as mt
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap, Normalize
from matplotlib.patches import Polygon, Rectangle, FancyArrowPatch
import matplotlib.font_manager as fm
from cols import ROAD2 as C4, load_road2 as load, load_sumo, add_rates

fam = next((f for f in ("Times New Roman", "Liberation Serif", "DejaVu Serif") if any(f == x.name for x in fm.fontManager.ttflist)), "serif")
plt.rcParams.update({"font.family": fam, "font.size": 9, "axes.linewidth": 0.6, "xtick.major.width": 0.6, "ytick.major.width": 0.6,
                     "xtick.minor.width": 0.4, "ytick.minor.width": 0.4, "xtick.major.size": 3, "ytick.major.size": 3,
                     "legend.fontsize": 8, "legend.frameon": False, "savefig.facecolor": "white", "mathtext.fontset": "stix",
                     "axes.titlesize": 9, "lines.linewidth": 1.0})
W = 16 / 2.54
CN, CI, CH, C3 = "#9e9e9e", "#257de0", "#f47230", "#00b894"   # no AV faults, independent, hotspot (1 model), hotspot (3 models)
CSING, CPAIR = "#d4d4d4", "#8c8c8c"
OUT = "figures/"; os.makedirs(OUT, exist_ok=True)
def tidy(ax):
    for s in ("top", "right"): ax.spines[s].set_visible(False)
def lab(ax, s, x=-0.02, y=1.05): ax.text(x, y, s, transform=ax.transAxes, ha="right", va="bottom")
def save(fig, name):
    fig.savefig(OUT + name + ".png", dpi=600)
    fig.savefig(OUT + name + ".tif", dpi=600, pil_kwargs={"compression": "tiff_lzw"})
    plt.close(fig)
def pile(df): return (df.crashes - df.ev1 - 2 * df.ev2) / df.veh_hours * 1000
def evge(df, k): return df[[f"ev{i}" for i in range(k, 9)]].sum(axis=1) / df.veh_hours * 1000

# ---------------- data ----------------
RAW = "data/raw/"; EX = "data/logs/examples/"
main = pd.concat([load(RAW + "main_hotspot_and_noAV.csv"), load(RAW + "main_independent.csv")])
# follow-up runs, plus the main-experiment runs labelled main<q_main>_<p>_<arm>
fu = pd.concat([load(RAW + f, labelled=True) for f in ("followup_hotspot_and_noAV.csv", "followup_independent.csv", "diversity_K2_K5.csv")], ignore_index=True)
short = {"no_av_faults": "N", "independent": "ind", "hotspot_1_model": "hot", "hotspot_3_models": "K3"}
mm = main.copy(); mm["label"] = [f"main{int(q)}_{p:.1f}_{short[a]}" for q, p, a in zip(mm.q_main, mm.p, mm.arm)]
fu = pd.concat([fu, mm], ignore_index=True)
for df in (main, fu):
    df["cr"] = df.crashes / df.veh_hours * 1000; df["pile"] = pile(df)
G = {k: v for k, v in fu.groupby("label")}
def M(q, p, arm): return main[(main.q_main == q) & (main.p == p) & (main.arm == arm)]

# ================= Fig. 1 =================
FA = ["t", "x", "lane", "type", "id"]; CA = ["t", "x", "lane", "f", "l", "av", "dv"]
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
    r = np.array([find(i) for i in range(n)]); c = c.copy(); c["ev"] = r; c["size"] = c.groupby("ev").t.transform("size"); return c
fig = plt.figure(figsize=(W, 4.35))
gs = fig.add_gridspec(2, 2, height_ratios=[0.75, 1.6], hspace=0.38, wspace=0.1, left=0.085, right=0.99, top=0.96, bottom=0.1)
ax = fig.add_subplot(gs[0, :]); ax.set_xlim(-0.16, 3.05); ax.set_ylim(-1.25, 2.8); ax.axis("off")
for y in (0, 1): ax.add_patch(Rectangle((0, y), 3, 1, fc="#efefef", ec="none"))
ax.plot([0, 3], [0, 0], "k", lw=0.8); ax.plot([0, 3], [2, 2], "k", lw=0.8); ax.plot([0, 3], [1, 1], color="k", lw=0.6, ls=(0, (6, 5)))
ax.add_patch(Polygon([[1.2, -1.15], [1.5, -0.62], [1.8, -0.62], [1.8, 0], [1.5, 0], [1.05, -0.88]], closed=True, fc="#efefef", ec="k", lw=0.6))
ax.plot([1.5, 1.8], [0, 0], color="#efefef", lw=1.4); ax.plot([1.5, 1.8], [0, 0], "k", lw=0.5, ls=(0, (2, 2)))
ax.add_patch(Rectangle((2.45, 0), 0.035, 2, fc=CH, ec="none")); ax.text(2.51, 1.5, "Hotspot", color=CH, fontsize=8.5, va="center")
for xx in (0.3, 0.8): ax.annotate("", xy=(xx + 0.25, 0.5), xytext=(xx, 0.5), arrowprops=dict(arrowstyle="->", lw=0.6)); ax.annotate("", xy=(xx + 0.25, 1.5), xytext=(xx, 1.5), arrowprops=dict(arrowstyle="->", lw=0.6))
ax.text(1.84, -0.31, "Acceleration lane (300 m)", ha="left", va="center", fontsize=8); ax.text(1.0, -1.05, "On-ramp, 500 veh/h", ha="right", va="center", fontsize=8)
for k in range(4): ax.plot([k, k], [2.0, 2.12], "k", lw=0.6); ax.text(k, 2.17, f"{k} km", ha="center", va="bottom", fontsize=8)
ax.text(0.02, 0.5, "Right lane", va="center", fontsize=7.5, color="#555555"); ax.text(0.02, 1.5, "Left lane", va="center", fontsize=7.5, color="#555555")
ax.text(-0.15, 2.55, "(a)", ha="left", va="bottom")
for k, (tag, col, title) in enumerate((("ind1056", CI, "Independent"), ("hot79", CH, "Hotspot, one model"))):
    ax = fig.add_subplot(gs[1, k]); f = pd.read_csv(f"{EX}{tag}_faults.csv", names=FA); c = events(pd.read_csv(f"{EX}{tag}_crashes.csv", names=CA))
    th = lambda t: (t - 400) / 3600
    for ty, mk, nm in ((2, "o", "Missed detection"), (1, "s", "Phantom brake")):
        s = f[f.type == ty]; ax.scatter(th(s.t), s.x / 1000, s=5 if ty == 2 else 4, marker=mk, c=col if ty == 2 else "white", edgecolors=col, linewidths=0.5, label=nm, zorder=2)
    ax.scatter(th(c.t), c.x / 1000, s=20, marker="x", c="k", linewidths=0.7, label="Crash", zorder=1)
    if os.path.exists(f"{EX}{tag}_hotspots.csv"):
        hs = pd.read_csv(f"{EX}{tag}_hotspots.csv", names=["t", "x", "type", "lane"])
        for h in hs.itertuples():
            nf = ((f.t >= h.t) & (f.t <= h.t + 125) & ((f.x - h.x).abs() < 40)).sum(); nc = ((c.t >= h.t) & (c.t <= h.t + 160) & ((c.x - h.x).abs() < 300)).sum()
            tx, ty = (3.05, 2.35) if h.x > 1000 else (3.85, 0.42)
            ax.annotate(f"Hotspot: {nf} faults,\n{nc} crashes", xy=(th(h.t), h.x / 1000), xytext=(tx, ty), fontsize=8, ha="right", va="center", arrowprops=dict(arrowstyle="-", lw=0.5, shrinkB=3))
    ax.set_xlim(0, 5); ax.set_ylim(0, 3); ax.set_xlabel("Time after warm-up (h)"); ax.set_yticks([0, 1, 2, 3]); tidy(ax)
    if k == 0: ax.set_ylabel("Position (km)")
    else: ax.set_yticklabels([])
    ax.set_title(f"{title}: {len(f)} AV faults, {len(c)} crashes", loc="left", fontsize=8.5)
    lab(ax, "(b)" if k == 0 else "(c)")
    if k == 1:
        from matplotlib.lines import Line2D
        ax.legend(handles=[Line2D([], [], ls="", marker="o", ms=3.5, mfc="k", mec="k", label="Missed detection"), Line2D([], [], ls="", marker="s", ms=3.2, mfc="white", mec="k", label="Phantom brake"), Line2D([], [], ls="", marker="x", ms=4.5, mec="k", label="Crash")], loc="upper left", fontsize=7.5)
save(fig, "fig1")

# ================= Fig. 2 =================
TR = ["t", "id", "x", "lane", "v", "av", "ft"]
cmap = LinearSegmentedColormap.from_list("spd", ["#08306b", "#4a85c2", "#d6e6f5"])
norm = Normalize(0, 30)
def tsd(ax, tag, t0, x0, x1, dur=175):
    T = pd.read_csv(f"{EX}{tag}_traj.csv", names=TR); T = T[(T.lane == 0) & T.x.between(x0 - 20, x1 + 20) & T.t.between(t0, t0 + dur)]
    segs, cols, fsegs = [], [], []
    for vid, g in T.groupby("id"):
        g = g.sort_values("t"); tt = g.t.values - t0; xx = g.x.values; vv = g.v.values; ff = g.ft.values; av = g.av.values
        for i in range(len(g) - 1):
            if tt[i + 1] - tt[i] > 0.6: continue
            segs.append([(tt[i], xx[i]), (tt[i + 1], xx[i + 1])]); cols.append(vv[i])
            if av[i] and ff[i] in (1, 2): fsegs.append([(tt[i], xx[i]), (tt[i + 1], xx[i + 1])])
    lc = LineCollection(segs, cmap=cmap, norm=norm, linewidths=0.55, zorder=1); lc.set_array(np.array(cols)); ax.add_collection(lc)
    ax.add_collection(LineCollection(fsegs, colors=CH, linewidths=1.0, zorder=2))
    c = pd.read_csv(f"{EX}{tag}_crashes.csv", names=CA); c = c[(c.lane == 0) & c.t.between(t0, t0 + dur) & c.x.between(x0, x1)]
    ax.scatter(c.t - t0, c.x, marker="x", s=30, c="k", linewidths=1.0, zorder=4)
    ax.set_xlim(0, dur); ax.set_ylim(x0, x1); ax.set_xlabel("Time (s)"); tidy(ax)
    return lc, c
fig = plt.figure(figsize=(W, 4.9))
gs = fig.add_gridspec(2, 3, width_ratios=[1, 1, 0.035], height_ratios=[1.35, 1], hspace=0.52, wspace=0.32, left=0.09, right=0.88, top=0.94, bottom=0.12)
gs = fig.add_gridspec(1, 3, width_ratios=[1, 1, 0.035], wspace=0.32, left=0.09, right=0.88, top=0.94, bottom=0.52)
gsb = fig.add_gridspec(1, 3, wspace=0.42, width_ratios=[1, 1, 1.45], left=0.09, right=0.99, top=0.36, bottom=0.11)
t0a, hs_t, hs_x = 17014.1 - 25, 17014.1, 1151.2
ax = fig.add_subplot(gs[0, 0]); lc, ca = tsd(ax, "hot79", t0a, 950, 1450)
ax.plot([hs_t - t0a, hs_t - t0a + 120], [hs_x, hs_x], color=CH, lw=2.2, ls=(0, (3, 1.5)), zorder=3); ax.text(hs_t - t0a + 2, hs_x - 18, "Hotspot active", color=CH, fontsize=8, va="top", bbox=dict(fc="white", ec="none", pad=1))
ax.set_ylabel("Position (m)"); ax.set_title(f"Hotspot: {len(ca)} crashes in {ca.t.max() - hs_t:.0f} s", loc="left", fontsize=8.5); lab(ax, "(a)")
ax.add_patch(Rectangle((17061.7 - t0a - 8, 1150), 10, 100, fill=False, ec="k", lw=0.5, ls=(0, (2, 1.5)), zorder=5))
ax = fig.add_subplot(gs[0, 1]); _, cb = tsd(ax, "ind1056", 17215, 1130, 1630)
ax.set_title("Independent: one isolated crash", loc="left", fontsize=8.5); lab(ax, "(b)")
cax = fig.add_subplot(gs[0, 2]); cbar = fig.colorbar(lc, cax=cax); cbar.set_label("Speed (m/s)"); cbar.outline.set_linewidth(0.5)
T = pd.read_csv(EX + "hot79_traj.csv", names=TR); tc_, Lid, Fid = 17061.7, 18366, 18368
win = T[T.t.between(tc_ - 9, tc_ + 0.01)]
ax3 = fig.add_subplot(gsb[0, 0]); ax4 = fig.add_subplot(gsb[0, 1]); ax5 = fig.add_subplot(gsb[0, 2])
for vid, col, nm in ((Lid, "#222222", "Leader (AV)"), (Fid, CH, "Follower (AV)")):
    g = win[win.id == vid].sort_values("t"); tt = g.t - tc_
    ax3.plot(tt, g.v, color=col, lw=1.3, label=nm)
    on = g.ft.values > 0
    if on.any():
        idx = np.where(on)[0]; ax3.axvspan(tt.values[idx[0]] - 0.25, tt.values[idx[-1]] + 0.25, color=col, alpha=0.12, lw=0)
        ax3.text((tt.values[idx[0]] + tt.values[idx[-1]]) / 2, 25.3, "fault", color=col, ha="center", fontsize=7.5)
L = win[win.id == Lid].set_index("t").x; F = win[win.id == Fid].set_index("t").x; gap = (L - F - 5).dropna()
ax4.plot(gap.index - tc_, gap.values, color="k", lw=1.3); ax4.axhline(0, color="k", lw=0.5, ls=(0, (2, 2)))
gF = win[win.id == Fid].sort_values("t"); on = gF.ft.values > 0
if on.any():
    idx = np.where(on)[0]; ax4.axvspan(gF.t.values[idx[0]] - tc_ - 0.25, gF.t.values[idx[-1]] - tc_ + 0.25, color=CH, alpha=0.12, lw=0)
ax4.annotate("impact", xy=(0, 0.3), xytext=(-6.5, 6), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.6))
for a, yl, l in ((ax3, "Speed (m/s)", "(c)"), (ax4, "Gap (m)", "(d)")):
    a.set_xlim(-9, 0.4); a.set_xlabel("Time before impact (s)"); a.set_ylabel(yl); tidy(a); lab(a, l)
ax3.set_ylim(0, 27); ax3.legend(loc="lower left", fontsize=7.5); ax4.set_ylim(-2, None)
ax = ax5
mech = pd.read_csv("data/derived/mech_summary.csv", index_col=0)
cats = [("both", CH, "Both in fault"), ("follower", "#f9c3a6", "Follower only"), ("leader", CPAIR, "Leader only"), ("none", CSING, "Neither")]
bars = [("Pileups\n(hotspot)", "H_pile"), ("Other\n(hotspot)", "H_other"), ("All\n(indep.)", "I_all")]
bottom = np.zeros(len(bars))
for key, col, nm in cats:
    v = np.array([mech.loc[b, key] for _, b in bars]) * 100; ax.bar(range(len(bars)), v, 0.6, bottom=bottom, color=col, ec="k", lw=0.3, label=nm); bottom += v
for i, (_, b) in enumerate(bars): ax.text(i, 101.5, f"n = {int(mech.loc[b, 'n']):,}", ha="center", va="bottom", fontsize=6.8)
ax.set_xticks(range(len(bars)), [b[0] for b in bars], fontsize=7.5); ax.set_ylim(0, 112); ax.set_yticks([0, 25, 50, 75, 100]); ax.set_xlim(-0.5, 4.2); ax.set_ylabel("Share of crashes (%)"); tidy(ax); lab(ax, "(e)")
ax.legend(loc="center right", fontsize=7, handlelength=0.9, labelspacing=0.6, borderaxespad=0.1, title="Recent AV fault", title_fontsize=7)
save(fig, "fig3")

# ================= Fig. 3 =================
CONDS = [(2800, 0.5, "3,300 veh/h, 50% AVs"), (3400, 0.5, "3,900 veh/h, 50% AVs"), (3400, 0.8, "3,900 veh/h, 80% AVs"), (3400, 1.0, "3,900 veh/h, 100% AVs")]
ARMS = [("no_av_faults", CN, "N", "No AV faults"), ("independent", CI, "I", "Independent"), ("hotspot_1_model", CH, "H1", "Hotspot, 1 model"), ("hotspot_3_models", C3, "H3", "Hotspot, 3 models")]
fig = plt.figure(figsize=(W, 4.75))
gs = fig.add_gridspec(2, 4, height_ratios=[1.05, 1], hspace=0.62, wspace=0.1, left=0.11, right=0.99, top=0.93, bottom=0.1)
ax = fig.add_subplot(gs[0, :]); xs = []; xl = []; xpos = 0
for ci, (q, p, nm) in enumerate(CONDS):
    for a, col, sh, _ in ARMS:
        d = M(q, p, a); s1 = (d.ev1 / d.veh_hours * 1000).mean(); s2 = (2 * d.ev2 / d.veh_hours * 1000).mean(); s3 = d.pile.mean()
        ax.bar(xpos, s1, 0.78, color=CSING, ec="k", lw=0.3); ax.bar(xpos, s2, 0.78, bottom=s1, color=CPAIR, ec="k", lw=0.3); ax.bar(xpos, s3, 0.78, bottom=s1 + s2, color=CH, ec="k", lw=0.3)
        ax.errorbar(xpos, d.cr.mean(), yerr=1.96 * d.cr.sem(), color="k", lw=0.6, capsize=1.5, capthick=0.6)
        xs.append(xpos); xl.append(sh); xpos += 1
    ax.text(xpos - 2.5, -11.5, nm, ha="center", va="top", fontsize=8.5); xpos += 0.9
ax.set_xticks(xs, xl, fontsize=8); ax.tick_params(axis="x", length=0); ax.set_xlim(-0.7, xpos - 1.2); ax.set_ylabel("Crashes per 1,000 veh·h"); tidy(ax); lab(ax, "(a)", x=-0.01)
from matplotlib.patches import Patch
ax.legend(handles=[Patch(fc=CSING, ec="k", lw=0.3, label="Single crashes"), Patch(fc=CPAIR, ec="k", lw=0.3, label="Crashes in events of 2"), Patch(fc=CH, ec="k", lw=0.3, label="Crashes in events of ≥ 3 (pileups)")], loc="upper right", ncol=3, bbox_to_anchor=(1, 1.12))
rng = np.random.default_rng(1)
def surv(d):
    cnt = d[[f"ev{i}" for i in range(1, 9)]].values; vh = d.veh_hours.values
    s = lambda idx: (cnt[idx].sum(0)[::-1].cumsum()[::-1]) / vh[idx].sum() * 1000
    est = s(np.arange(len(d))); B = np.array([s(rng.integers(0, len(d), len(d))) for _ in range(1000)])
    return est, np.percentile(B, 2.5, 0), np.percentile(B, 97.5, 0)
for ci, (q, p, nm) in enumerate(CONDS):
    ax = fig.add_subplot(gs[1, ci]); k = np.arange(1, 9)
    for a, col, sh, full in ARMS:
        est, lo, hi = surv(M(q, p, a)); m = est > 0
        if not m.any(): continue
        ax.fill_between(k[m], np.maximum(lo[m], 1e-3), hi[m], color=col, alpha=0.18, lw=0)
        ax.plot(k[m], est[m], color=col, lw=1.2, marker="o", ms=2.6, label=full)
    if ci == 0: pass
    ax.set_yscale("log"); ax.set_ylim(4e-3, 80); ax.set_xlim(0.8, 8.2); ax.set_xticks(range(1, 9), [str(i) for i in range(1, 8)] + ["8+"]); tidy(ax)
    ax.set_title(nm, fontsize=8, loc="left"); ax.set_xlabel("Event size k (crashes)")
    if ci == 0: ax.set_ylabel("Events with ≥ k crashes\n(per 1,000 veh·h)")
    else: ax.set_yticklabels([])
    lab(ax, "(" + "bcde"[ci] + ")")
    if ci == 0: ax.legend(loc="upper right", fontsize=7, handlelength=1.4)
save(fig, "fig2")

# ================= Fig. 4 =================
LV = [("half_hot", "half_ind", "half_N"), ("main3400_0.8_hot", "main3400_0.8_ind", "main3400_0.8_N"), ("med_hot", "med_ind", "med_N"), ("high_hot", "high_ind", "high_N")]
def fr(df): return df.av_faults.sum() / df.av_km.sum() * 1000
def fpk(df): return df.av_faults.sum() / df.veh_hours.sum() * 1000
fig, axs = plt.subplots(1, 3, figsize=(W, 2.5), gridspec_kw={"wspace": 0.5, "left": 0.11, "right": 0.99, "top": 0.88, "bottom": 0.2})
ax = axs[0]; xr = np.array([fr(G[h]) for h, _, _ in LV])
for arms, col, nm, mk in ((0, CH, "Hotspot", "D"), (1, CI, "Independent", "o"), (2, CN, "No AV faults", "s")):
    y = np.array([G[l[arms]].pile.mean() for l in LV]); e = np.array([1.96 * G[l[arms]].pile.sem() for l in LV]); m = y > 0
    ax.errorbar(xr[m], y[m], yerr=np.minimum(e[m], y[m] * 0.95), color=col, marker=mk, ms=3.8, lw=0, elinewidth=0.7, capsize=1.5, label=nm, zorder=3)
    if arms == 0:
        b = np.polyfit(np.log(xr), np.log(y), 1); xx = np.array([1.6, 48]); ax.plot(xx, np.exp(b[1]) * xx ** b[0], color=CH, lw=0.8, ls=(0, (4, 2)), zorder=2)
        ax.text(2.0, 40, f"slope {b[0]:.2f}", color=CH, fontsize=8)
ax.set_xscale("log"); ax.set_yscale("log"); ax.set_xticks([2, 5, 10, 20, 40], ["2", "5", "10", "20", "40"]); ax.xaxis.set_minor_formatter(mt.NullFormatter())
ax.set_ylim(1e-4, 300); ax.set_xlabel("AV faults per 1,000 AV·km"); ax.set_ylabel("Pileup crash rate\n(per 1,000 veh·h)"); ax.legend(loc="lower right", fontsize=7.5, handletextpad=0.2, borderaxespad=0.1); tidy(ax); lab(ax, "(a)")
ax = axs[1]
for li, (h, i, n) in enumerate(LV):
    N = G[n]
    for j, (arm, sh) in enumerate(((i, "I"), (h, "H"))):
        A = G[arm]; f = fpk(A); tot = (A.cr.mean() - N.cr.mean()) / f * 1000; inp = (A.pile.mean() - N.pile.mean()) / f * 1000; se = np.sqrt(A.cr.sem() ** 2 + N.cr.sem() ** 2) / f * 1000
        x = li + (j - 0.5) * 0.4
        ax.bar(x, tot - inp, 0.36, color="#c4c4c4", ec="k", lw=0.3); ax.bar(x, inp, 0.36, bottom=tot - inp, color=CH, ec="k", lw=0.3)
        ax.errorbar(x, tot, yerr=1.96 * se, color="k", lw=0.6, capsize=1.3, capthick=0.6); ax.text(x, -1.5, sh, ha="center", va="top", fontsize=7.5)
ax.set_xticks(range(4), [f"{v:.1f}" for v in xr]); ax.tick_params(axis="x", pad=11); ax.set_xlabel("AV faults per 1,000 AV·km"); ax.set_ylabel("Crashes caused by AV faults\n(per 1,000 faults)"); ax.set_ylim(0, 64); tidy(ax); lab(ax, "(b)")
ax.legend(handles=[Patch(fc="#c4c4c4", ec="k", lw=0.3, label="Outside pileups"), Patch(fc=CH, ec="k", lw=0.3, label="Inside pileups")], loc="upper left", fontsize=7.5, ncol=1)
ax = axs[2]
for c, col, mk, nm, dx in (("cr", "k", "o", "All crashes", 0.97), ("pile", CH, "D", "Pileup crashes", 1.03)):
    y = np.array([G[h][c].mean() - G[i][c].mean() for h, i, _ in LV]); e = np.array([1.96 * np.sqrt(G[h][c].sem() ** 2 + G[i][c].sem() ** 2) for h, i, _ in LV])
    ax.errorbar(xr * dx, y, yerr=e, color=col, marker=mk, ms=3.8, lw=0.8, elinewidth=0.7, capsize=1.5, label=nm)
ax.axhline(0, color="k", lw=0.5); ax.set_xscale("log"); ax.set_xticks([2, 5, 10, 20, 40], ["2", "5", "10", "20", "40"]); ax.xaxis.set_minor_formatter(mt.NullFormatter())
ax.set_xlabel("AV faults per 1,000 AV·km"); ax.set_ylabel("Hotspot minus independent\n(per 1,000 veh·h)"); ax.set_ylim(-5, 62); ax.legend(loc="upper left", fontsize=7.5); tidy(ax); lab(ax, "(c)")
save(fig, "fig4")

# ================= Fig. 5 =================
fs = pd.concat([load(RAW + "failsafe_hotspot.csv").assign(arm2="hotspot_stop"), load(RAW + "failsafe_independent.csv").assign(arm2="independent_stop")])
fs["pile"] = pile(fs); fs = fs[fs.p == 0.8]
fig, axs = plt.subplots(1, 3, figsize=(W, 2.55), gridspec_kw={"wspace": 0.55, "left": 0.1, "right": 0.99, "top": 0.88, "bottom": 0.27, "width_ratios": [1.2, 1, 1]})
ax = axs[0]
TY = [("Phantom\nbrake", G["brake_ind"], G["brake_hot"]), ("Missed\ndetection", G["blind_ind"], G["blind_hot"]), ("Both", G["main3400_0.8_ind"], G["main3400_0.8_hot"]), ("Fail-safe\nstop", fs[fs.arm2 == "independent_stop"], fs[fs.arm2 == "hotspot_stop"])]
for k, (nm, I, H) in enumerate(TY):
    for j, (d, col, l) in enumerate(((I, CI, "Independent"), (H, CH, "Hotspot"))):
        ax.bar(k + (j - 0.5) * 0.38, d.pile.mean(), 0.36, color=col, ec="k", lw=0.3, yerr=1.96 * d.pile.sem(), error_kw=dict(lw=0.6, capsize=1.3, capthick=0.6), label=l if k == 0 else None)
ax.set_xticks(range(4), [t[0] for t in TY], fontsize=7.5); ax.set_ylabel("Pileup crash rate\n(per 1,000 veh·h)"); ax.set_ylim(0, 15); ax.legend(loc="upper right", bbox_to_anchor=(1.0, 1.02), fontsize=7.5); tidy(ax); lab(ax, "(a)")
ax = axs[1]; Ks = [1, 2, 3, 5, 10]
for p, ls, mk, nm in (("0.8", "-", "o", "80% AVs"), ("1.0", (0, (4, 2)), "s", "100% AVs")):
    labs = [f"main3400_{p}_hot", f"K2m_{p}", f"K3m_{p}", f"K5m_{p}", f"K10m_{p}"]
    y = np.array([G[l].pile.mean() for l in labs]); e = np.array([1.96 * G[l].pile.sem() for l in labs])
    ax.errorbar(Ks, y, yerr=e, color="k", ls=ls, marker=mk, ms=3.6, lw=0.9, elinewidth=0.6, capsize=1.5, mfc="white" if p == "1.0" else "k", label=nm)
ax.axhspan(0, G["main3400_0.8_ind"].pile.mean() + 1.96 * G["main3400_0.8_ind"].pile.sem(), color=CI, alpha=0.25, lw=0)
ax.set_xscale("log"); ax.set_xticks(Ks, [str(k) for k in Ks]); ax.xaxis.set_minor_formatter(mt.NullFormatter()); ax.set_ylim(0, None)
ax.set_xlabel("Number of driving models"); ax.set_ylabel("Pileup crash rate\n(per 1,000 veh·h)"); h_, l_ = ax.get_legend_handles_labels(); ax.legend(h_ + [Patch(fc=CI, alpha=0.25, lw=0)], l_ + ["Independent, 80%"], loc="upper right", fontsize=7.5); tidy(ax); lab(ax, "(b)")
ax = axs[2]; ed = pd.read_csv("data/derived/event_definition_sensitivity.csv"); xi = np.arange(len(ed))
for arm, col in (("hot", CH), ("ind", CI)):
    ax.plot(xi, ed[f"{arm}_ev3"], color=col, marker="o", ms=3.4, mfc="white", lw=0.9)
    ax.plot(xi, ed[f"{arm}_ev5"], color=col, marker="o", ms=3.4, lw=0.9)
ax.text(3.6, 0.71, "Hotspot, ≥ 3", color=CH, fontsize=7.5, ha="center", va="bottom"); ax.text(3.6, 0.47, "Hotspot, ≥ 5", color=CH, fontsize=7.5, ha="center", va="top")
ax.text(0.0, 0.1, "Independent: open ≥ 3,\nfilled ≥ 5 (all zero)", color=CI, fontsize=7, ha="left", va="bottom")
b0 = int(np.where((ed.window_s == 30) & (ed.dist_m == 300))[0][0]); ax.axvline(b0, color="k", lw=0.5, ls=(0, (2, 2))); ax.text(b0 + 0.12, 0.98, "base", fontsize=7.5, va="top")
ax.set_xticks(xi, [f"{int(a)} s, {int(b):,} m" for a, b in zip(ed.window_s, ed.dist_m)], fontsize=6.8, rotation=40, ha="right", rotation_mode="anchor"); ax.set_ylim(0, 1.05)
ax.set_xlabel("Linkage window"); ax.set_ylabel("Events per 1,000 veh·h"); tidy(ax); lab(ax, "(c)")
save(fig, "fig5")

# ================= Fig. 6 =================
sumo = pd.concat([load_sumo(RAW + "sumo_hotspot_and_noAV.csv"), load_sumo(RAW + "sumo_independent.csv")]); sumo["cr"] = sumo.crashes / sumo.veh_hours * 1000
low = pd.concat([load(RAW + f, labelled=True) for f in ("below_capacity_hotspot.csv", "below_capacity_independent.csv")]); low["pile"] = pile(low); low["cr"] = low.crashes / low.veh_hours * 1000
fs["cr"] = fs.crashes / fs.veh_hours * 1000
ROWS = [("Demand and AV share", None, None),
        ("3,300 veh/h, 50%", M(2800, .5, "hotspot_1_model"), M(2800, .5, "independent")),
        ("3,900 veh/h, 50%", M(3400, .5, "hotspot_1_model"), M(3400, .5, "independent")),
        ("3,900 veh/h, 80% (base case)", M(3400, .8, "hotspot_1_model"), M(3400, .8, "independent")),
        ("3,900 veh/h, 100%", M(3400, 1.0, "hotspot_1_model"), M(3400, 1.0, "independent")),
        ("2,500 veh/h, 80% (below capacity)", low[low.label == "lowcap_hot"], low[low.label == "lowcap_ind"]),
        ("Fault rate (3,900 veh/h, 80%)", None, None),
        ("Fault and lapse rates × 0.5", G["half_hot"], G["half_ind"]), ("× 3", G["med_hot"], G["med_ind"]), ("× 10", G["high_hot"], G["high_ind"]),
        ("AV fault type", None, None),
        ("Phantom brake only", G["brake_hot"], G["brake_ind"]), ("Missed detection only", G["blind_hot"], G["blind_ind"]),
        ("Fail-safe stop only", fs[fs.arm2 == "hotspot_stop"], fs[fs.arm2 == "independent_stop"]),
        ("Human drivers", None, None), ("Lapse duration halved", G["soft_hot"], G["soft_ind"]),
        ("Simulator", None, None), ("SUMO, fault and lapse rates × 10", sumo[sumo.arm == "H"], sumo[sumo.arm == "I"])]
fig, axs = plt.subplots(1, 2, figsize=(W, 4.1), sharey=True, gridspec_kw={"wspace": 0.06, "left": 0.3, "right": 0.99, "top": 0.93, "bottom": 0.11})
ylab = []; y = 0; recs = []
for nm, H, I in ROWS:
    if H is None: ylab.append((y, nm, True)); y -= 1; continue
    f = fpk(H)
    for ax, c in zip(axs, ("pile", "cr")):
        dlt = (H[c].mean() - I[c].mean()) / f * 1000; se = np.sqrt(H[c].sem() ** 2 + I[c].sem() ** 2) / f * 1000
        base = "base" in nm
        ax.errorbar(dlt, y, xerr=1.96 * se, color=CH if c == "pile" else "k", marker="D" if base else "o", ms=4.2 if base else 3.4, lw=0, elinewidth=0.8, capsize=1.6)
        recs.append((nm, c, dlt, se))
    ylab.append((y, nm, False)); y -= 1
for ax, t in zip(axs, ("(a) Pileup crashes (events of ≥ 3)", "(b) All crashes")):
    ax.axvline(0, color="k", lw=0.5); tidy(ax); ax.spines["left"].set_visible(ax is axs[0]); ax.set_title(t, loc="left", fontsize=8.5)
    for yy, nm, hdr in ylab:
        if not hdr and int(-yy) % 2 == 0: pass
axs[0].set_yticks([r[0] for r in ylab], [r[1] for r in ylab])
for t, (yy, nm, hdr) in zip(axs[0].get_yticklabels(), ylab):
    if hdr: t.set_fontweight("bold")
axs[0].tick_params(axis="y", length=0); axs[1].tick_params(axis="y", length=0)
axs[0].set_ylim(y + 0.5, 0.6)
fig.text((0.3 + 0.99) / 2, 0.025, "Hotspot minus independent (crashes per 1,000 AV faults)", ha="center")
pd.DataFrame(recs, columns=["row", "metric", "delta_per_1000_faults", "se"]).to_csv("data/derived/fig6_data.csv", index=False)
save(fig, "fig6")
print("figures written")
