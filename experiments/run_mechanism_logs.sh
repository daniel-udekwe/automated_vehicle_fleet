#!/bin/sh
# Re-run the 3,900 veh/h, 80% AV hotspot and independent runs with fault and crash logs
# (identical results to the main experiment; logging does not change the simulation).
# Output: data/reproduced/logs/mech/{H,I}<seed>_{f,c,row}.csv
set -e
cd "$(dirname "$0")/.."
D=data/reproduced/logs/mech; mkdir -p $D
cat experiments/jobs/mechanism_logs_hotspot.txt experiments/jobs/mechanism_logs_independent.txt | \
  xargs -P "${JOBS_PARALLEL:-2}" -L1 sh -c 'a=$1; s=$2; shift 2; CF_FAULTLOG='"$D"'/${a}${s}_f.csv CF_CRASHLOG='"$D"'/${a}${s}_c.csv bin/road2 "$@" > '"$D"'/${a}${s}_row.csv' sh
