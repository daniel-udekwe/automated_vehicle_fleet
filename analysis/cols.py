"""Column names of the simulator outputs and helpers to load them.

road2 (two-lane open road) rows have up to 42 columns; rows from earlier runs of the
same simulator stop after fewer columns (the later columns were added later and are
then empty). Labelled outputs (follow-up, diversity, below-capacity runs) carry a
label in front of the columns below.
"""
import numpy as np, pandas as pd
ROAD2 = ("p,rho,seed,q_main,q_ramp,K,lam_a,TP,Q,crash_mode,veh_hours,crashes,crashes_av_follower,"
         "sum_impact_dv,tet_s,mean_speed,av_faults,av_brake_faults,human_faults,max_pileup_30s,"
         "throughput_vph,mean_travel_time_s,end_queue_main,end_queue_ramp,veq,av_veh_hours,lane_changes,"
         "hotspots,dist_mode,lam_h,av_km,events,max_event,severe").split(",") + [f"ev{i}" for i in range(1, 9)]
MERGE = ("p,rho,seed,q_main,q_ramp,K,veh_hours,crashes,crashes_av_follower,tet_s,mean_speed,av_faults,"
         "av_brake_faults,human_faults,max_pileup_30s,throughput_vph,mean_travel_time_s,end_queue_main,"
         "end_queue_ramp,veq,av_veh_hours,dist_mode,av_km").split(",")
RING = "mode,p,rho,seed,veh_hours,crashes,crashes_av_follower,tet_s,mean_speed,av_faults,human_faults,max_pileup_30s,veq,N,K,av_brake_faults".split(",")
SUMO = ("arm,seed,hours,lam_h,lam_a,brake_share,p_av,veh_hours,crashes,events,max_event,severe,av_faults,"
        "av_brake_faults,human_lapses,av_km,av_veh_hours,mean_speed,throughput_vph,hotspots").split(",") + [f"ev{i}" for i in range(1, 9)]

def add_rates(d):
    d["crash_rate"] = d.crashes / d.veh_hours * 1000
    if "ev1" in d:
        d["pile"] = (d.crashes - d.ev1 - 2 * d.ev2) / d.veh_hours * 1000      # crashes in events of >= 3
    if "av_km" in d:
        d["f_km"] = d.av_faults / d.av_km.clip(lower=1e-9)
    return d

def load_road2(f, labelled=False):
    d = pd.read_csv(f, names=(["label"] if labelled else []) + ROAD2)
    d = add_rates(d)
    d["arm"] = np.where((d.rho == 0) & (d.lam_a == 0), "no_av_faults", np.where(d.rho == 0, "independent",
               np.where(d.K == 1, "hotspot_1_model", "hotspot_3_models")))
    return d

def load_sumo(f):
    return add_rates(pd.read_csv(f, names=SUMO))
