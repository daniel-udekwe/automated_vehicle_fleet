#!/bin/sh
# SUMO reproduction (Section 3.8). Needs: pip install eclipse-sumo libsumo traci
# Each job line is: ARM SEED HOURS LAMBDA_H LAMBDA_A [BRAKE_SHARE]; see sumo/run_sumo.py.
set -e
cd "$(dirname "$0")/.."
export SUMO_HOME=${SUMO_HOME:-$(python3 -c "import sumo; print(sumo.SUMO_HOME)")}
mkdir -p data/reproduced
for n in sumo_hotspot_and_noAV sumo_independent; do
  echo "== $n"; xargs -P "${JOBS_PARALLEL:-2}" -L1 python3 sumo/run_sumo.py < experiments/jobs/$n.txt > data/reproduced/$n.csv
done
