# Data

All files are plain CSV without a header row. `analysis/cols.py` holds the column names and loaders.

## raw/

One row per simulation run. The job file with the same name in `experiments/jobs/` holds the arguments of each run.

**road2 outputs** (all files not listed below). Columns, in order:

`p, rho, seed, q_main, q_ramp, K, lam_a, TP, Q, crash_mode, veh_hours, crashes, crashes_av_follower, sum_impact_dv,
tet_s, mean_speed, av_faults, av_brake_faults, human_faults, max_pileup_30s, throughput_vph, mean_travel_time_s,
end_queue_main, end_queue_ramp, veq, av_veh_hours, lane_changes, hotspots, dist_mode, lam_h, av_km, events, max_event,
severe, ev1, ev2, ev3, ev4, ev5, ev6, ev7, ev8`

* `crashes` are counted after a warm-up of 400 s; `veh_hours` is the exposure after warm-up.
* `sum_impact_dv` is the sum of the speed differences at impact (m/s); `severe` counts crashes with a difference of at least 8 m/s.
* `tet_s` is time spent with a time to collision below 1.5 s (vehicle-seconds).
* `max_pileup_30s` is the largest number of crashes in any 30 s window.
* `events`, `max_event` and `ev1` to `ev8` describe crash events: crashes linked within 30 s and 300 m. `ev8` counts events of eight or more crashes.
* Rows from earlier runs (`twolane_timematched_*`, `twolane_lowrate_*`, `lifetime_crashrule_*`, `twolane_rates_*`) stop
  after fewer columns, because the later columns were added to the simulator afterwards.
* Files named `followup_*`, `diversity_*` and `below_capacity_*` have a label in front of these columns, for example
  `blind_hot` (missed-detection hotspot faults only) or `K10m_0.8` (ten models, 80% AVs). The labels are the first field of
  each line of the job file.

**merge outputs** (`singlelane_*`):
`p, rho, seed, q_main, q_ramp, K, veh_hours, crashes, crashes_av_follower, tet_s, mean_speed, av_faults, av_brake_faults,
human_faults, max_pileup_30s, throughput_vph, mean_travel_time_s, end_queue_main, end_queue_ramp, veq, av_veh_hours, dist_mode, av_km`
(earlier rows stop before `dist_mode`). `dose_response_singlelane` has the failure probability `Q` in front.

**ring outputs** (`ring_*`):
`mode, p, rho, seed, veh_hours, crashes, crashes_av_follower, tet_s, mean_speed, av_faults, human_faults, max_pileup_30s, veq, N, K, av_brake_faults`
(earlier rows stop sooner). `dose_response_ring` has `Q` in front.

**SUMO outputs** (`sumo_*`):
`arm, seed, hours, lam_h, lam_a, brake_share, p_av, veh_hours, crashes, events, max_event, severe, av_faults,
av_brake_faults, human_lapses, av_km, av_veh_hours, mean_speed, throughput_vph, hotspots, ev1, ..., ev8`.
`arm` is N (no AV faults), H (hotspot) or I (independent).

## logs/

* `examples/hot79_*`, `examples/ind1056_*`: the hotspot run (seed 79) and the independent run (seed 1056) shown in Figs. 1 and 3.
  `_faults`: time, position, lane, type (1 phantom brake, 2 missed detection), vehicle id.
  `_hotspots`: start time, position, type, lane (-1 both lanes).
  `_crashes`: time, position, lane, follower id, leader id, follower is AV, impact speed difference.
  `_traj`: time, vehicle id, position, lane, speed, is AV, fault type, every 0.5 s within the window shown.
* `mech/H<seed>_*`, `mech/I<seed>_*`: fault (`_f`) and crash (`_c`) logs of all 3,900 veh/h, 80% AV runs of the hotspot and
  independent arms, and the corresponding output row (`_row`). They are identical to the main-experiment runs.

## derived/

* `mech_summary.csv` (from `analysis/mech.py`): share of crashes in which the follower, the leader, both or neither had an AV fault that began shortly before impact.
* `event_definition_sensitivity.csv` (from `analysis/evdef.py`): event rates under alternative linkage windows.
* `fig6_data.csv` (written by `analysis/make_figures.py`): the values plotted in Fig. 6.
