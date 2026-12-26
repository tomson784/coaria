#!/usr/bin/env bash
# Wall-clock real-time benchmark of the video demos (runs one at a time; do not run other
# heavy jobs in parallel). Results: outputs/bench/<run>/report.json, summary in
# outputs/bench/summary.csv (scripts/bench_summary.py).
#   bash scripts/bench_realtime.sh
set -u
cd "$(dirname "$0")/.."
export PYTHONPATH=src
PY=.venv/bin/python
OUT=${OUT:-outputs/bench}
SEC=${SEC:-30}
mkdir -p "$OUT"

site() {  # machine tag extra-args...
  local m=$1 tag=$2; shift 2
  echo "== site $m $tag $*"
  timeout 1200 $PY scripts/run_site.py --motion kinematic --machine "$m" --seconds "$SEC" --cycles 1 \
    --out "$OUT" --tag "$tag" "$@" > "$OUT/${m}_${tag}.log" 2>&1 || echo "FAILED $m $tag"
}
dig() {  # tag extra-args...
  local tag=$1; shift
  echo "== dig cad_wl $tag $*"
  timeout 1200 $PY scripts/run_dig.py --machine cad_wl --material soil --grains 0 --seconds "$SEC" \
    --no-plots --out "$OUT" --tag "$tag" "$@" > "$OUT/cad_wl_${tag}.log" 2>&1 \
    || echo "FAILED cad_wl $tag"
}

for m in cad_backhoe cad_dozer cad_truck; do  # the CAD site machines (assets/models)
  site "$m" cam0
  site "$m" cam1_360p --cameras chase
  site "$m" cam1_720p --cameras chase --res 1280x720
  site "$m" cam4_180p --cameras side,front,chase,overview --res 320x180
  site "$m" cam4_360p --cameras side,front,chase,overview
  site "$m" cam1_360p_rt --cameras chase --realtime
done
dig cam0
dig cam1_360p --cameras chase
dig cam4_360p --cameras side,front,chase,overview
dig cam1_360p_rt --cameras chase --realtime
$PY scripts/bench_summary.py "$OUT"
