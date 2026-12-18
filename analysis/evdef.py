"""Event-definition sensitivity (Fig. 5(c)) from the logged crash positions of the 3,900 veh/h, 80% AV runs.
Output: data/derived/event_definition_sensitivity.csv."""
import glob, numpy as np, pandas as pd, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "analysis"))
from cols import ROAD2 as C4
D = str(ROOT / ("data/reproduced/logs/mech" if "--reproduced" in sys.argv else "data/logs/mech"))
def sizes(f, T, X):
    try: a = np.loadtxt(f, delimiter=",", ndmin=2)
    except Exception: return []
    if a.size == 0: return []
    n = len(a); par = list(range(n))
    def find(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    for i in range(n):
        k = i - 1
        while k >= 0 and a[i, 0] - a[k, 0] <= T:
            if abs(a[i, 1] - a[k, 1]) <= X: par[find(i)] = find(k)
            k -= 1
    r = [find(i) for i in range(n)]; b = np.bincount(r); return list(b[b > 0])
vh = {}
for arm in ("H", "I"):
    rows = [open(f).read().strip().split(",")[:len(C4)] for f in glob.glob(f"{D}/{arm}*_row.csv")]
    vh[arm] = pd.DataFrame(rows, columns=C4).apply(pd.to_numeric).veh_hours.sum()
out = []
for T, X in [(10, 150), (15, 300), (30, 150), (30, 300), (30, 600), (60, 300), (60, 600), (120, 1000)]:
    r = {"window_s": T, "dist_m": X}
    for arm, key in (("I", "ind"), ("H", "hot")):
        s = np.array(sum([sizes(f, T, X) for f in glob.glob(f"{D}/{arm}*_c.csv")], []))
        r[f"{key}_ev3"] = round((s >= 3).sum() / vh[arm] * 1000, 3); r[f"{key}_ev5"] = round((s >= 5).sum() / vh[arm] * 1000, 3)
        r[f"{key}_crashes_in_ev3"] = round(s[s >= 3].sum() / vh[arm] * 1000, 2); r[f"{key}_max"] = int(s.max())
    out.append(r)
t = pd.DataFrame(out); t.to_csv(ROOT / "data/derived/event_definition_sensitivity.csv", index=False); print(t.to_string())
