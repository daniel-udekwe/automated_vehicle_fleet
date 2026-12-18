#!/bin/sh
# Reproduce every simulation output from the job lists. Results go to data/reproduced/,
# so the published outputs in data/raw/ are not overwritten. The main and follow-up
# experiments take several hours on two cores; set JOBS_PARALLEL to use more.
# Usage (from the repository root): make && experiments/run_all.sh [name ...]
set -e
cd "$(dirname "$0")/.."
OUT=data/reproduced; mkdir -p $OUT
run() { # name binary [labelled]
  echo "== $1"; experiments/run_jobs.sh "bin/$2" "experiments/jobs/$1.txt" "$OUT/$1.csv" "$3"; }
want() { [ -z "$ONLY" ] || echo " $ONLY " | grep -q " $1 "; }
ONLY="$*"
# two-lane open road (manuscript)
for n in main_hotspot_and_noAV main_independent failsafe_hotspot failsafe_independent \
         lifetime_crashrule_hotspot lifetime_crashrule_independent \
         twolane_rates_hotspot_and_noAV twolane_rates_independent \
         twolane_lowrate_hotspot_and_noAV twolane_lowrate_independent \
         twolane_timematched_hotspot_and_noAV twolane_timematched_independent; do want $n && run $n road2; done
for n in followup_hotspot_and_noAV followup_independent diversity_pilot diversity_K2_K5 \
         below_capacity_hotspot below_capacity_independent; do want $n && run $n road2 labelled; done
# single-lane open road
for n in singlelane_hotspot singlelane_independent singlelane_timematched_hotspot_and_noAV singlelane_timematched_independent; do
  want $n && run $n merge; done
# single-lane ring road
for n in ring_matched_hotspot ring_matched_independent ring_density ring_diversity ring_prototype; do want $n && run $n ring; done
# dose response: first field of each line is the failure probability Q (compiled in)
for g in ring singlelane; do
  n=dose_response_$g; want $n || continue; echo "== $n"; : > $OUT/$n.csv
  b=ring; [ $g = singlelane ] && b=merge
  while read q args; do echo "$q,$(bin/${b}_q$q $args)" >> $OUT/$n.csv; done < experiments/jobs/$n.txt
done
# crash and fault logs used for Fig. 3(e) and the event-definition check
want mechanism_logs && experiments/run_mechanism_logs.sh
echo "done; SUMO runs: experiments/run_sumo.sh"
