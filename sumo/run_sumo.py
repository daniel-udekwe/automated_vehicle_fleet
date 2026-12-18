"""SUMO reproduction of the correlated-fault experiment (uses libsumo; SUMO >= 1.13).

Usage: python3 run_sumo.py ARM SEED [hours] [lam_h] [lam_a] [brake_share] [p_av] [q_main] [q_ramp]
  ARM = N (no AV faults), H (hotspot faults), I (independent faults per distance)
  lam_h : human lapses per vehicle-hour
  lam_a : for H, nominal AV faults per AV-hour (sets the hotspot arrival rate);
          for I, AV faults per AV-km (matched to the realized H rate)
  brake_share : for I, share of phantom-brake faults (matched to H)
Prints one CSV row; see COLS at the bottom. Writes crash log to clog/<ARM>_<SEED>.csv.

Models: SUMO IDM car following (human tau 1.5 s, action step 0.6 s; AV tau 1.0 s),
SUMO LC2013 lane changing, collisions remove both vehicles.
Faults are imposed through speed control with SUMO's safe-speed check switched off
for the faulted vehicle only, for the duration of the fault.
"""
import sys, os, math, random
import numpy as np
import libsumo as traci
import traci.constants as tc

ARM = sys.argv[1]; SEED = int(sys.argv[2])
HOURS = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
LAM_H = float(sys.argv[4]) if len(sys.argv) > 4 else 20.0
LAM_A = float(sys.argv[5]) if len(sys.argv) > 5 else 4.0
BRAKE_SHARE = float(sys.argv[6]) if len(sys.argv) > 6 else 0.5
P_AV = float(sys.argv[7]) if len(sys.argv) > 7 else 0.8
Q_MAIN = float(sys.argv[8]) if len(sys.argv) > 8 else 3400.0
Q_RAMP = float(sys.argv[9]) if len(sys.argv) > 9 else 500.0
DT = 0.1; WARM = 400.0; ROAD = 3000.0; TP = 120.0; Q = 0.8; HS_BOTH = 0.5; VEQ = 20.0
HERE = os.path.dirname(os.path.abspath(__file__))

rou = f"""<routes>
  <vTypeDistribution id="mix">
    <vType id="human" probability="{1 - P_AV}" carFollowModel="IDM" tau="1.5" accel="1.2" decel="2.0" emergencyDecel="8.0" minGap="2.0" length="5.0" maxSpeed="30" speedFactor="1.0" speedDev="0" actionStepLength="0.6" lcKeepRight="1.0"/>
    <vType id="av" probability="{P_AV}" carFollowModel="IDM" tau="1.0" accel="1.5" decel="2.0" emergencyDecel="8.0" minGap="2.0" length="5.0" maxSpeed="30" speedFactor="1.0" speedDev="0" lcKeepRight="1.0"/>
  </vTypeDistribution>
  <route id="rm" edges="main1 merge main2"/>
  <route id="rr" edges="ramp merge main2"/>
  <flow id="fm" type="mix" route="rm" begin="0" end="{WARM + HOURS * 3600}" period="exp({Q_MAIN / 3600})" departLane="free" departSpeed="avg"/>
  <flow id="fr" type="mix" route="rr" begin="0" end="{WARM + HOURS * 3600}" period="exp({Q_RAMP / 3600})" departLane="0" departSpeed="20"/>
</routes>"""
os.makedirs(f"{HERE}/tmp", exist_ok=True); os.makedirs(f"{HERE}/clog", exist_ok=True)
rfile = f"{HERE}/tmp/r_{ARM}_{SEED}.rou.xml"; open(rfile, "w").write(rou)
traci.start(["sumo", "-n", f"{HERE}/net.net.xml", "-r", rfile, "--step-length", str(DT), "--seed", str(SEED),
             "--collision.action", "remove", "--collision.mingap-factor", "0", "--time-to-teleport", "-1",
             "--no-step-log", "true", "--no-warnings", "true", "--default.action-step-length", str(DT)])
rng = random.Random(SEED * 7919 + 13); nrng = np.random.default_rng(SEED * 104729 + 7)

is_av = {}; prevx = {}; fault_end = {}
F_BRAKE, F_BLIND, F_LAPSE = 1, 2, 3
SUBS = [tc.VAR_POSITION, tc.VAR_SPEED, tc.VAR_LANE_INDEX]
avf = avb = hf = 0; avkm = 0.0; vehsec = 0.0; avsec = 0.0; vsum = 0.0; vn = 0
crashes = []; arrived = 0; ttsum = 0.0; hotspots = 0
trig = []   # [loc, end, type, lane(-1 both)]
trig_rate = (LAM_A / 3600.0) * (ROAD / VEQ) / (TP * Q * (HS_BOTH + (1 - HS_BOTH) * 0.5)) if ARM == "H" else 0.0

def start_fault(vid, kind, t, v):
    global avf, avb, hf
    try:
        traci.vehicle.setLaneChangeMode(vid, 0)
        traci.vehicle.setSpeedMode(vid, 6)             # keep accel/decel limits, drop the safe-speed check
        if kind == F_BRAKE:
            dur = 1.0 + rng.random(); traci.vehicle.slowDown(vid, max(0.0, v - 4.0 * dur), dur); avf += 1; avb += 1
        elif kind == F_BLIND:
            dur = 1.0 + 2.0 * rng.random(); traci.vehicle.setSpeed(vid, 30.0); avf += 1
        else:
            dur = 1.0 + 2.0 * rng.random(); traci.vehicle.setSpeed(vid, v); hf += 1
        fault_end[vid] = t + dur
    except traci.TraCIException:
        pass

def end_fault(vid):
    try:
        traci.vehicle.setSpeed(vid, -1); traci.vehicle.setSpeedMode(vid, 31); traci.vehicle.setLaneChangeMode(vid, 1621)
    except traci.TraCIException:
        pass

T_END = WARM + HOURS * 3600; step = 0
while True:
    t = step * DT
    if t >= T_END: break
    traci.simulationStep(); step += 1; t = step * DT
    on = t >= WARM
    for vid in traci.simulation.getDepartedIDList():
        is_av[vid] = traci.vehicle.getTypeID(vid) == "av"; traci.vehicle.subscribe(vid, SUBS)
    if on: arrived += traci.simulation.getArrivedNumber()
    res = traci.vehicle.getAllSubscriptionResults()
    # collisions
    for c in traci.simulation.getCollisions():
        if on:
            x = prevx.get(c.collider, 0.0); crashes.append((t, x, max(0.0, c.colliderSpeed - c.victimSpeed), int(is_av.get(c.collider, False))))
    # expire faults
    if fault_end:
        for vid in [v for v, te in fault_end.items() if t >= te or v not in res]:
            del fault_end[vid]
            if vid in res: end_fault(vid)
    if on:
        if trig: trig = [g for g in trig if t < g[1]]
        if trig_rate and rng.random() < trig_rate * DT:
            trig.append([100 + rng.random() * (ROAD - 200), t + TP, F_BRAKE if rng.random() < 0.5 else F_BLIND, -1 if rng.random() < HS_BOTH else rng.randrange(2)]); hotspots += 1
    humans = []
    n = len(res); vehsec += n * DT if on else 0
    for vid, r in res.items():
        (x, y) = r[tc.VAR_POSITION]; v = r[tc.VAR_SPEED]
        av = is_av[vid]; px = prevx.get(vid, x); prevx[vid] = x
        if not on: continue
        vsum += v; vn += 1
        if av:
            avsec += DT; dx = x - px
            if dx > 0: avkm += dx / 1000.0
            if vid in fault_end: continue
            if ARM == "I":
                if dx > 0 and rng.random() < LAM_A * dx / 1000.0:
                    start_fault(vid, F_BRAKE if rng.random() < BRAKE_SHARE else F_BLIND, t, v)
            elif trig and y > -8.0:
                li = r[tc.VAR_LANE_INDEX]; lane = max(li - 1, 0) if 1500.0 <= x < 1800.0 else li
                for g in trig:
                    if px <= g[0] < x and (g[3] < 0 or g[3] == lane) and rng.random() < Q:
                        start_fault(vid, g[2], t, v); break
        elif vid not in fault_end:
            humans.append((vid, v))
    if on and humans and LAM_H > 0:
        k = nrng.binomial(len(humans), LAM_H / 3600.0 * DT)
        for _ in range(k):
            vid, v = humans[rng.randrange(len(humans))]
            if vid not in fault_end: start_fault(vid, F_LAPSE, t, v)
    if len(prevx) > 4 * n + 2000:
        prevx = {k: prevx[k] for k in res}
traci.close()

# ---- crash events: single linkage within 30 s and 300 m ----
with open(f"{HERE}/clog/{ARM}_{SEED}.csv", "w") as f:
    for c in crashes: f.write(f"{c[0]:.1f},{c[1]:.1f},{c[2]:.2f},{c[3]}\n")
m = len(crashes); par = list(range(m))
def find(i):
    while par[i] != i:
        par[i] = par[par[i]]; i = par[i]
    return i
for i in range(m):
    k = i - 1
    while k >= 0 and crashes[i][0] - crashes[k][0] <= 30.0:
        if abs(crashes[i][1] - crashes[k][1]) <= 300.0: par[find(i)] = find(k)
        k -= 1
sizes = {}
for i in range(m): sizes[find(i)] = sizes.get(find(i), 0) + 1
hist = [0] * 8
for s in sizes.values(): hist[min(s, 8) - 1] += 1
COLS = "arm,seed,hours,lam_h,lam_a,brake_share,p_av,veh_hours,crashes,events,max_event,severe,av_faults,av_brake_faults,human_lapses,av_km,av_veh_hours,mean_speed,throughput_vph,hotspots,ev1,ev2,ev3,ev4,ev5,ev6,ev7,ev8"
row = [ARM, SEED, HOURS, LAM_H, LAM_A, BRAKE_SHARE, P_AV, round(vehsec / 3600, 2), m, len(sizes), max(sizes.values()) if sizes else 0,
       sum(1 for c in crashes if c[2] >= 8.0), avf, avb, hf, round(avkm, 2), round(avsec / 3600, 2), round(vsum / max(vn, 1), 3), round(arrived / HOURS, 1), hotspots] + hist
print(",".join(str(x) for x in row))
