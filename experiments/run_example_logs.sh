#!/bin/sh
# Regenerate the two example runs shown in Figs. 1 and 3 with full logs.
set -e
cd "$(dirname "$0")/.."
D=data/reproduced/logs/examples; mkdir -p $D
CF_FAULTLOG=$D/hot79_faults.csv CF_HSLOG=$D/hot79_hotspots.csv CF_CRASHLOG=$D/hot79_crashes.csv CF_TRAJ=$D/hot79_traj.csv CF_T0=16980 CF_T1=17170 \
  bin/road2 0.8 1 79 3400 500 5 1 0.4 -1 120 0.8 0 0 2
CF_FAULTLOG=$D/ind1056_faults.csv CF_CRASHLOG=$D/ind1056_crashes.csv CF_TRAJ=$D/ind1056_traj.csv CF_T0=17205 CF_T1=17400 \
  bin/road2 0.8 0 1056 3400 500 5 1 0.003652 0.3762 120 0.8 0 1 2
