"""Paired fault injections in SUMO (libsumo), the counterpart of road3's branching mode.

One fault-free base trajectory is simulated; from snapshots taken `spacing` s apart from
t_inj on, `branches` runs with one injected hotspot (inj=1) or one injected independent
fault (inj=2) are compared with the base run over the same window. A snapshot holds the
SUMO state (with its random-number state) and the Python random state, so a pair is
identical until the injection. Human lapses active at a snapshot are ended there, in the
trunk as in every branch.

Usage: python3 inject_sumo.py key=value ...   (see DEFAULTS); prints one CSV line per branch.
"""
import sys, os, random, math
import libsumo as traci

D = dict(seed=1, inj=1, p=0.8, qmain=3400, qramp=500, lamh=2.0, Q=0.8, TP=120, win=600, hstype=0, hslane=9, hsboth=0.5,
         tinj=3600, snaps=12, spacing=600, branches=4, K=1, hcf="EIDM", acf="IDM", lc="LC2013", pbdec=4.0,
         pbmin=1.0, pbmax=2.0, mdmin=1.0, mdmax=3.0, sigma=0.0, header=0, tag="", net="short")
for a in sys.argv[1:]:
    k, v = a.split("=", 1)
    if k not in D: sys.exit(f"unknown key {k}")
    D[k] = type(D[k])(v) if not isinstance(D[k], str) else v
STATS = ["veh_hours", "crashes", "crashes_av", "crashes_avfault", "pile3", "ev3", "ev5", "max_event", "severe", "inj_faults", "lapses", "mean_speed"]
if D["header"]:
    print("tag,seed,snap,branch,t_inj,x_inj,hstype,hslane," + ",".join("i_" + s for s in STATS) + "," + ",".join("b_" + s for s in STATS)); sys.exit()

HERE = os.path.dirname(os.path.abspath(__file__)); DT = 0.1
F_BRAKE, F_BLIND, F_LAPSE = 1, 2, 3
if D["net"] == "short":
    NETF = f"{HERE}/net.net.xml"; ROAD = 3000.0
    EDGE_OFF = {"main1": 0.0, "merge": 1500.0, "main2": 1800.0, "ramp": 1500.0}; WIDE = {"merge"}
    ROUTES = f"""<route id="rm" edges="main1 merge main2"/><route id="rr" edges="ramp merge main2"/>
  <flow id="fm" type="mix" route="rm" begin="0" end="END" period="exp({D['qmain'] / 3600})" departLane="free" departSpeed="avg"/>
  <flow id="fr" type="mix" route="rr" begin="0" end="END" period="exp({D['qramp'] / 3600})" departLane="0" departSpeed="20"/>"""
else:   # 12 km, on-ramps at 2, 6 and 10 km, off-ramps at 4 and 8 km
    NETF = f"{HERE}/long/net.net.xml"; ROAD = 12000.0
    EDGE_OFF = dict(A=0, M1=2000, B=2300, D1=3700, C=4000, M2=6000, Dd=6300, D2=7700, E=8000, M3=10000, F=10300,
                    R1=2000, R2=6000, R3=10000, O1=4000, O2=8000); WIDE = {"M1", "M2", "M3", "D1", "D2"}
    fl = []
    sc = D["qmain"] / 3400.0; sr = D["qramp"] / 500.0
    for fid, edges, q in (("a_f", "A M1 B D1 C M2 Dd D2 E M3 F", 2700 * sc), ("a_o1", "A M1 B D1 O1", 400 * sc), ("a_o2", "A M1 B D1 C M2 Dd D2 O2", 300 * sc),
                          ("r1_f", "R1 M1 B D1 C M2 Dd D2 E M3 F", 200 * sr), ("r1_o1", "R1 M1 B D1 O1", 100 * sr), ("r1_o2", "R1 M1 B D1 C M2 Dd D2 O2", 200 * sr),
                          ("r2_f", "R2 M2 Dd D2 E M3 F", 500 * sr), ("r3_f", "R3 M3 F", 500 * sr)):
        dl = 'departLane="free" departSpeed="avg"' if fid.startswith("a") else 'departLane="0" departSpeed="20"'
        fl.append(f'<route id="r_{fid}" edges="{edges}"/><flow id="{fid}" type="mix" route="r_{fid}" begin="0" end="END" period="exp({q / 3600})" {dl}/>')
    ROUTES = "\n  ".join(fl)
tmp = f"{HERE}/tmp/inj_{os.getpid()}"; os.makedirs(tmp, exist_ok=True)

def vtype(name, cf, tau, accel, prob, extra=""):
    cfa = f'carFollowModel="{cf}"'
    if cf == "Krauss": cfa += f' sigma="{D["sigma"] if D["sigma"] > 0 else 0.5}"'
    if cf == "EIDM" and name == "human": cfa += ' treaction="0.6"'
    return (f'<vType id="{name}" probability="{prob}" {cfa} tau="{tau}" accel="{accel}" decel="2.0" emergencyDecel="8.0" minGap="2.0" '
            f'length="5.0" maxSpeed="30" speedFactor="1.0" speedDev="0" lcKeepRight="1.0" laneChangeModel="{D["lc"]}" {extra}/>')
end = D["tinj"] + D["snaps"] * D["spacing"] + D["TP"] + D["win"] + 100
rou = f"""<routes>
  <vTypeDistribution id="mix">
    {vtype("human", D["hcf"], 1.5, 1.2, 1 - D["p"])}
    {vtype("av", D["acf"], 1.0, 1.5, D["p"])}
  </vTypeDistribution>
  {ROUTES.replace("END", str(end))}
</routes>"""
open(f"{tmp}/r.rou.xml", "w").write(rou)
opts = ["sumo", "-n", NETF, "-r", f"{tmp}/r.rou.xml", "--step-length", str(DT), "--seed", str(D["seed"]),
        "--collision.action", "remove", "--collision.mingap-factor", "0", "--time-to-teleport", "-1", "--no-step-log", "true",
        "--no-warnings", "true", "--default.action-step-length", str(DT), "--save-state.rng", "true", "--save-state.precision", "6"]
if D["lc"] == "SL2015": opts += ["--lateral-resolution", "0.8"]
traci.start(opts)

# ---- Python-side state (saved with every snapshot) ----
rng = random.Random(D["seed"] * 7919 + 13)
S = dict(is_av={}, vendor={}, humans=set(), fault_end={}, fault_kind={}, prevpos={})
def snapshot():
    for vid in list(S["fault_end"]): end_fault(vid)
    S["fault_end"].clear(); S["fault_kind"].clear()
    traci.simulation.saveState(f"{tmp}/state.xml")
    return (rng.getstate(), {k: (v.copy() if hasattr(v, "copy") else v) for k, v in S.items()}, traci.simulation.getTime())
def restore(sn):
    traci.close(); traci.start(opts + ["--load-state", f"{tmp}/state.xml", "--begin", str(sn[2])])
    rng.setstate(sn[0])
    for k, v in sn[1].items(): S[k] = v.copy()

C = {}
def reset_counts(): C.update(vehsec=0.0, vsum=0.0, crashes=[], inj_faults=0, lapses=0)

def start_fault(vid, kind, t, inj=False, r=None):
    r = r or rng
    try:
        v = traci.vehicle.getSpeed(vid)
        traci.vehicle.setLaneChangeMode(vid, 0); traci.vehicle.setSpeedMode(vid, 6)
        if kind == F_BRAKE:
            dur = D["pbmin"] + (D["pbmax"] - D["pbmin"]) * r.random(); traci.vehicle.slowDown(vid, max(0.0, v - D["pbdec"] * dur), dur)
        elif kind == F_BLIND:
            dur = D["mdmin"] + (D["mdmax"] - D["mdmin"]) * r.random(); traci.vehicle.setSpeed(vid, 30.0)
        else:
            dur = 1.0 + 2.0 * rng.random(); traci.vehicle.setSpeed(vid, v); C["lapses"] += 1
        S["fault_end"][vid] = t + dur; S["fault_kind"][vid] = kind
        if inj: C["inj_faults"] += 1
    except traci.TraCIException:
        pass
def end_fault(vid):
    try: traci.vehicle.setSpeed(vid, -1); traci.vehicle.setSpeedMode(vid, 31); traci.vehicle.setLaneChangeMode(vid, 1621)
    except traci.TraCIException: pass

def step(on, inj=None):
    """inj: None, or dict(kind, type, x, lane, done) for the injection branch"""
    traci.simulationStep(); t = traci.simulation.getTime()
    for vid in traci.simulation.getDepartedIDList():
        av = traci.vehicle.getTypeID(vid) == "av"; S["is_av"][vid] = av; S["vendor"][vid] = rng.randrange(D["K"])
        if not av: S["humans"].add(vid)
    for vid in traci.simulation.getArrivedIDList():
        S["humans"].discard(vid); S["fault_end"].pop(vid, None)
    for c in traci.simulation.getCollisions():
        for vid in (c.collider, c.victim): S["humans"].discard(vid); S["fault_end"].pop(vid, None)
        if on:
            e = c.lane.rsplit("_", 1)[0]; x = EDGE_OFF.get(e, 0.0) + (c.pos if not e.startswith(("R", "ramp")) else 0.0)
            C["crashes"].append((t, x, max(0.0, c.colliderSpeed - c.victimSpeed), int(S["is_av"].get(c.collider, False)), int(c.collider in S["fault_end"])))
    if S["fault_end"]:
        for vid in [v for v, te in S["fault_end"].items() if t >= te]:
            del S["fault_end"][vid]; S["fault_kind"].pop(vid, None); end_fault(vid)
    n = traci.vehicle.getIDCount()
    if on: C["vehsec"] += n * DT
    # human lapses
    hs = S["humans"]
    if hs and D["lamh"] > 0:
        lam = D["lamh"] / 3600.0 * DT * len(hs)
        k = 0; u = rng.random(); pk = math.exp(-lam); cum = pk
        while u > cum and k < 50: k += 1; pk *= lam / k; cum += pk
        if k:
            hl = sorted(hs)
            for _ in range(k):
                vid = hl[rng.randrange(len(hl))]
                if vid not in S["fault_end"]: start_fault(vid, F_LAPSE, t)
    # injection
    if inj is not None and not inj["done_all"]:
        x = inj["x"]; e = inj["edge"]; lp = x - EDGE_OFF[e]
        for vid in traci.edge.getLastStepVehicleIDs(e):
            if not S["is_av"].get(vid) or vid in S["fault_end"]: continue
            pos = traci.vehicle.getLanePosition(vid); prev = S["prevpos"].get(vid); S["prevpos"][vid] = pos
            if prev is None or not (prev <= lp < pos): continue
            li = traci.vehicle.getLaneIndex(vid); lane = max(li - 1, 0) if e in WIDE else li
            if inj["lane"] >= 0 and lane != inj["lane"]: continue
            if inj["kind"] == 1:
                if t >= inj["t_end"]: inj["done_all"] = True; break
                if S["vendor"].get(vid, 0) != 0: continue
                if inj["r"].random() < D["Q"]: start_fault(vid, inj["type"], t, True, inj["r"])
            else:
                start_fault(vid, inj["type"], t, True, inj["r"]); inj["done_all"] = True; break
    return t

def stats():
    cr = sorted(C["crashes"]); m = len(cr); par = list(range(m))
    def find(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    for i in range(m):
        k = i - 1
        while k >= 0 and cr[i][0] - cr[k][0] <= 30.0:
            if abs(cr[i][1] - cr[k][1]) <= 300.0: par[find(i)] = find(k)
            k -= 1
    sz = {}
    for i in range(m): sz[find(i)] = sz.get(find(i), 0) + 1
    pile3 = sum(s for s in sz.values() if s >= 3)
    return [round(C["vehsec"] / 3600, 3), m, sum(c[3] for c in cr), sum(c[4] for c in cr), pile3, sum(1 for s in sz.values() if s >= 3),
            sum(1 for s in sz.values() if s >= 5), max(sz.values()) if sz else 0, sum(1 for c in cr if c[2] >= 8.0), C["inj_faults"], C["lapses"], 0]

reset_counts(); t = 0.0
for k in range(D["snaps"]):
    tk = D["tinj"] + k * D["spacing"]
    while t < tk - 1e-9: t = step(False)
    sn = snapshot()
    tw = tk + D["TP"] + D["win"]
    restore(sn); reset_counts()
    while t < tw - 1e-9: t = step(True)
    base = stats()
    for b in range(D["branches"]):
        restore(sn); t = tk; reset_counts()
        ri = random.Random(D["seed"] * 1000003 + 1000 * k + b)
        x = 100 + ri.random() * (ROAD - 200); ty = D["hstype"] or (F_BRAKE if ri.random() < 0.5 else F_BLIND)
        ln = D["hslane"]
        if ln == 9: ln = -1 if ri.random() < D["hsboth"] else ri.randrange(2)
        main = [e for e in EDGE_OFF if not e.startswith(("R", "O", "ramp"))]
        e = max((e for e in main if EDGE_OFF[e] <= x), key=lambda e: EDGE_OFF[e])
        inj = dict(kind=D["inj"], type=ty, x=x, lane=ln, t_end=tk + D["TP"], done_all=False, r=ri, edge=e)
        S["prevpos"] = {}
        while t < tw - 1e-9: t = step(True, inj)
        print(",".join(map(str, [D["tag"], D["seed"], k, b, tk, round(x, 1), ty, ln] + stats() + base)), flush=True)
    restore(sn); t = tk
traci.close()
