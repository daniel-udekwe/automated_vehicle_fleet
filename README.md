# Correlated perception faults in automated vehicle fleets

Simulation code, run outputs and analysis scripts for the manuscript
*Correlated perception failures and pileup risk in automated vehicle fleets: A microscopic traffic simulation study*
(submitted to *Communications in Transportation Research*).

When many automated vehicles (AVs) share one driving model, a scene that confuses one of them can confuse every
one that passes it. The study compares such location-triggered ("hotspot") faults with independent faults that are
matched in number, type and distance travelled, so that only the clustering of faults differs. In a microscopic
simulation of a two-lane motorway section with an on-ramp, the overall crash rate changes little, but crash events
of five or more crashes occur only when faults are correlated. The result is reproduced in SUMO.

## Contents

| Path | What it holds |
| --- | --- |
| `src/road2.c` | Two-lane open road with on-ramp: IDM, MOBIL lane changing, merging, human lapses, AV faults, hotspots. Used for all main results. |
| `src/merge.c` | Single-lane open road with on-ramp (geometry comparison). |
| `src/ring.c` | Single-lane ring road (early prototype and geometry comparison). |
| `sumo/` | SUMO network and `run_sumo.py`, which injects the same faults through libsumo (Section 3.8). |
| `experiments/jobs/` | One file per experiment; each line holds the arguments of one run. |
| `experiments/*.sh` | Runners that regenerate every output from the job files. |
| `data/raw/` | The outputs of every run, one row per run. See `data/README.md` for the columns. |
| `data/logs/` | Fault, crash and trajectory logs for the example runs (Figs. 1 and 3) and for the crash-mechanism analysis. |
| `data/derived/` | Small tables computed from the logs (crash mechanism, event-definition sensitivity, Fig. 6 values). |
| `analysis/` | `make_figures.py` (all manuscript figures), `key_numbers.py` (numbers in the tables and text), `mech.py`, `evdef.py`. |
| `figures/` | The figures as produced by `analysis/make_figures.py` (PNG and 600 dpi TIFF). |

## Requirements

* A C compiler and `make` (the simulators use only the C standard library).
* Python 3 with `numpy`, `pandas`, `matplotlib` and `pillow` for the analysis.
* For the SUMO reproduction only: `pip install eclipse-sumo libsumo traci` (tested with SUMO 1.29).

## Reproducing the figures and numbers from the published outputs

```
make
python3 analysis/key_numbers.py      # tables and numbers quoted in the text
python3 analysis/make_figures.py     # Figs. 1-6, written to figures/
```

`make_figures.py` reproduces the manuscript figures pixel for pixel from `data/`.
It uses Times New Roman, or Liberation Serif or DejaVu Serif when that is not installed (the published figures use Liberation Serif).

## Re-running the simulations

```
make
experiments/run_all.sh                         # everything except SUMO; several hours on two cores
experiments/run_all.sh main_hotspot_and_noAV   # or one experiment by name
experiments/run_sumo.sh                        # SUMO reproduction, about one hour on two cores
experiments/run_example_logs.sh                # logs of the two example runs in Figs. 1 and 3
```

Outputs go to `data/reproduced/`, so the published outputs in `data/raw/` are kept. Set `JOBS_PARALLEL` to run more
than two simulations at once. The simulators are deterministic: a run with the same arguments gives the same row on the
same platform. Rows are written in completion order; each row carries its own parameters.

For every experiment, runs drawn at random from the job files were re-run with the code in this repository and
reproduced the stored rows exactly. The one exception is `ring_prototype`, which was produced by an earlier version
of `ring.c` that did not yet assign vehicles to driving models; it is kept only as a record of the first exploration.

The matched independent arms use fault rates and fault-type shares measured in the corresponding hotspot arm. These
values are written into the job files, so no step depends on intermediate results. Fleets of several driving models
use a hotspot rate scale, also in the job files, chosen from short pilot runs (`diversity_pilot`) so that their fault
counts match the single-model fleet.

## Experiments

| Name (job file and output) | Simulator | Content | Manuscript |
| --- | --- | --- | --- |
| `main_hotspot_and_noAV`, `main_independent` | road2 | Four demand and AV-share conditions; no AV faults, hotspot faults with one and three models, matched independent faults; 100 runs of 5 h per arm | Sections 3.1-3.3, Figs. 2 and 3, Table 2 |
| `followup_hotspot_and_noAV`, `followup_independent` | road2 | 3,900 veh/h, 80% AVs: fault rates scaled ×0.5, ×3 and ×10; single fault types; halved human lapses; three and ten models | Sections 3.4-3.7, Figs. 4-6 |
| `diversity_pilot`, `diversity_K2_K5` | road2 | Two and five driving models | Section 3.6, Fig. 5(b) |
| `below_capacity_hotspot`, `below_capacity_independent` | road2 | 2,500 veh/h, 80% AVs | Section 3.7, Fig. 6 |
| `failsafe_hotspot`, `failsafe_independent` | road2 | Every AV fault is a fail-safe stop | Section 3.5, Figs. 5 and 6 |
| `lifetime_crashrule_hotspot`, `lifetime_crashrule_independent` | road2 | Hotspot lifetime 30, 60 and 300 s; reset crash rule | Section 3.7 |
| `twolane_rates_hotspot_and_noAV`, `twolane_rates_independent` | road2 | Medium and high fault rates, 20 runs per arm | Section 3.7 (geometry, lifetime baseline) |
| `twolane_lowrate_*` | road2 | Low fault rates, 20 runs per arm (earlier analysis) | not reported |
| `twolane_timematched_*` | road2 | Independent faults matched per time, not per distance (superseded control) | not reported |
| `singlelane_hotspot`, `singlelane_independent` | merge | Single-lane open road, distance-matched control | Section 3.7 (geometry) |
| `singlelane_timematched_*` | merge | Single-lane open road, time-matched control (superseded) | not reported |
| `ring_*` | ring | Single-lane ring road: prototype, density sweep, diversity, matched control | Section 3.7 (qualitative) |
| `dose_response_ring`, `dose_response_singlelane` | ring, merge | Share of passing AVs that fail at a hotspot, 0.1 to 0.8 (compiled-in `Q`) | not reported |
| `sumo_hotspot_and_noAV`, `sumo_independent` | SUMO | Highest fault-rate level, 30 runs of 1 h per arm | Section 3.8, Table 3 |
| `mechanism_logs_*` | road2 | Re-runs of the main 3,900 veh/h, 80% AV runs with fault and crash logs | Fig. 3(e), Fig. 5(c) |

## Simulator arguments (road2)

```
bin/road2 p rho seed q_main q_ramp [hours] [K] [lam_a] [brake_share] [TP] [Q] [crash_mode]
          [dist_mode] [lam_h] [fault_mode] [crash_log|-] [hotspot_rate_scale] [lapse_duration_scale]
```

`p` AV share; `rho` 1 for hotspot faults, 0 for independent faults; `q_main`, `q_ramp` demand (veh/h); `K` number of
driving models; `lam_a` AV fault rate (per AV-hour for hotspots, per AV-km with `dist_mode` 1); `TP` hotspot lifetime (s);
`Q` failure probability at a hotspot; `lam_h` human lapse rate (per vehicle-hour). The header of `src/road2.c`
documents all arguments, the output columns and the optional logs.

## Version 3: paired injections, sensitivity analysis and SUMO validation

The revision adds a second simulator version and a second estimator.

| Path | What it holds |
| --- | --- |
| `src/road3.c` | Same traffic model as `road2.c`, with separate random-number streams (arrivals, vehicle types, and two streams per vehicle), a wreckage collision rule (`crash=2`), every constant as a `key=value` argument, and a branching mode that saves the full state at snapshots and runs one fault-free and several injected branches from each. |
| `experiments/run_branch.py` | Runs `road3` designs in branching mode (resumable). Designs are JSON files in `experiments/designs/`. |
| `experiments/queue_v3.sh` | Runs every version-3 experiment in order. |
| `sumo/inject_sumo.py`, `sumo/run_inject.py` | The same paired-injection design in SUMO (libsumo, state saved and reloaded per branch); `sumo/long/` holds the 12 km network with five ramps. |
| `data/v3/` | Outputs: one line per injection with the injected run (`i_` columns) and its paired base run (`b_` columns). `data/v3/example/` holds the trajectories of the example pair in the paper. |
| `analysis/pairs.py` | Yields per fault with standard errors clustered by base trajectory. |
| `analysis/sensitivity.py` | Sensitivity indices for the Latin hypercubes (`md` and `pb`). |
| `analysis/make_figures_v3.py`, `analysis/tables_v3.py` | Figures and tables of the new sections. |
| `analysis/sgo.py`, `data/sgo/` | Analysis of NHTSA Standing General Order crash reports for automated driving systems (public NHTSA files `SGO-2021-01_Incident_Reports_{ADS,ADAS,OTHER}.csv`, saved as `ads.csv`, `adas.csv`, `other.csv`); results in `data/derived/sgo_*.csv`. |

Reproduce:
```
make                                   # also builds bin/road3
experiments/queue_v3.sh                # all version-3 experiments, several hours on two cores
python3 analysis/sensitivity.py md; python3 analysis/sensitivity.py pb
python3 analysis/make_figures_v3.py; python3 analysis/tables_v3.py
python3 analysis/sgo.py                # crash-report analysis (about 15 min for the permutation tests)
```
`road3` with `inj=3` reproduces the continuous experiments of `road2` statistically (not row for row, because the random streams differ). Two branches of one snapshot are identical until the injected fault; with `Q=0` an injection run equals its base run exactly.

Version-3 experiments (`experiments/designs/`):

| Design file | Content |
| --- | --- |
| `e1_base.json` | Hotspots and single independent faults; mixed and missed-detection faults; human lapse rate 2 or 0.01 per veh-h; removal or wreckage |
| `e3_lifetime_q.json` | Hotspot lifetime (2 min, 10 min, 1 h) by failure probability per pass (0.02 to 0.8); six cells with wreckage |
| `e4_diversity.json` | 1, 2, 3, 5 and 10 driving models, 80 and 100% AVs |
| `e5_lhs_md.json`, `e6_lhs_pb.json` | Latin hypercubes (1,000 and 400 points) over the ranges in `lhs_ranges.json` |
| `sumo_inject.json` | SUMO designs: model combinations, fault types, independent faults, three models, 50% AVs, 2,500 veh/h, long-lived low-Q hotspot, 12 km network |

## Notes

The simulation code, analysis scripts and manuscript text were developed with the assistance of Claude (Anthropic);
see the manuscript's declaration on the use of generative AI.
