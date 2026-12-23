#!/bin/sh
# paired-injection experiments, one after another; every runner resumes where it stopped
cd "$(dirname "$0")/.."
for e in e1_base e3_lifetime_q e4_diversity e5_lhs_md e6_lhs_pb; do
  python3 experiments/run_branch.py experiments/designs/$e.json data/v3/$e.csv
done
python3 sumo/run_inject.py experiments/designs/sumo_inject.json data/v3/sumo_inject.csv 2
