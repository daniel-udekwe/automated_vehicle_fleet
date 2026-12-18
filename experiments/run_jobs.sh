#!/bin/sh
# Run every line of a job list through a simulator, two runs in parallel.
# Usage: experiments/run_jobs.sh BINARY JOBFILE OUTFILE [labelled]
#   Each job line holds the simulator's arguments. With "labelled", the first field
#   of each line is a label that is written as the first column of the output row.
# Rows are written in completion order, not job order; every row carries its own
# parameters (penetration, seed and so on), so the order does not matter.
set -e
BIN=$1; JOBS=$2; OUT=$3; LAB=$4
P=${JOBS_PARALLEL:-2}
mkdir -p "$(dirname "$OUT")"; : > "$OUT"
if [ "$LAB" = "labelled" ]; then
  # the label and the row are printed in one write, so parallel runs cannot interleave them
  xargs -P "$P" -L1 sh -c 'l=$1; shift; r=$("'"$BIN"'" "$@"); printf "%s,%s\n" "$l" "$r"' sh < "$JOBS" >> "$OUT"
else
  xargs -P "$P" -L1 "$BIN" < "$JOBS" >> "$OUT"
fi
