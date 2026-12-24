#!/usr/bin/env bash
# Run DDLO on the complete small_town_simulation sequence and compare with the paper.
set -eo pipefail
DATA="${DATA:-/data}"
OUT="${OUT:-/out}"
SEQ="$DATA/small_town_simulation"
THRESHOLDS="${THRESHOLDS:-0.3}"
LAYOUTS="${LAYOUTS:-clockwise recorded}"
HERE="$(cd "$(dirname "$0")" && pwd)"
source /ws/devel/setup.bash

if [ ! -f "$SEQ/small_town_simulation.bag" ]; then
  echo "[demo] no data in $SEQ: run docker/fetch_data.sh <data> and mount it at /data"
  exit 2
fi
mkdir -p "$OUT"
LAUNCH_PID=""
stop_nodes() {
  if [ -n "$LAUNCH_PID" ]; then
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
    LAUNCH_PID=""
  fi
}
trap stop_nodes EXIT

run() {   # name, dynamicDetection, threshold, [annotations]
  local dir="$OUT/$1"
  mkdir -p "$dir"
  if [ -e "$dir/scans.npz" ]; then echo "[demo] $dir already holds a run"; exit 2; fi
  echo "[demo] run $1: dynamicDetection=$2 residuumHeightRatio=$3 OMP_NUM_THREADS=$OMP_NUM_THREADS" \
    "ANG_BOTTOM=${ANG_BOTTOM:-45} LAYOUT=$LAYOUT"
  roslaunch "$HERE/headless.launch" out:="$dir" dynamic:="$2" threshold:="$3" ang_bottom:="${ANG_BOTTOM:-45}" > "$dir/ddlo.log" 2>&1 &
  LAUNCH_PID=$!
  python3 "$HERE/feed_scans.py" "$SEQ/small_town_simulation.bag" "$dir"
  sleep 2
  stop_nodes
  # Last status table of the authors' node (mean and variance of the processing times)
  grep -aE "^(Scan count|total|odometry|dynamic|  (groundRemoval|cloudSegmentation|computeAllObjects|trackDetections|projectScan|projectResiduals)) " \
    "$dir/ddlo.log" | tail -10 | tee "$dir/times.txt"
  python3 "$HERE/evaluate.py" "$dir" ${4:+"$4"}
}

for LAYOUT in $LAYOUTS; do
  export LAYOUT
  for t in $THRESHOLDS; do run "${LAYOUT}_theta_$t" true "$t" "$SEQ/indices.csv"; done
  if [ "${BASELINE:-0}" = 1 ]; then run "${LAYOUT}_dlo" false 0.1; fi
done
python3 "$HERE/summary.py" "$OUT"
