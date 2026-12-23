#!/bin/sh
# Trajectories and crashes of the example pair (design hs_md_lamh0.01_crash0, seed 1, snapshot 6, branch 2),
# trimmed to the plotted window (right lane, 600-1600 m, 7160-7500 s).
cd "$(dirname "$0")/.."
mkdir -p data/v3/example
RD3_TRAJ=data/v3/example/pair RD3_TRAJ_SNAP=6 RD3_TRAJ_BRANCH=2 bin/road3 snaps=7 spacing=600 branches=4 tinj=3600 \
  inj=1 Q=0.8 TP=120 hstype=2 hslane=9 win=600 lamh=0.01 crash=0 tclear=1800 seed=1 > /dev/null
for f in pair_base.csv pair_inj.csv; do
  awk -F, '$4==0 && $1>=7160 && $1<=7500 && $3>=600 && $3<=1600' data/v3/example/$f > data/v3/example/$f.tmp && mv data/v3/example/$f.tmp data/v3/example/$f
done
