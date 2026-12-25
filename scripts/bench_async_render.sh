#!/usr/bin/env bash
# Synchronous vs asynchronous rendering of the wheel loader (docs/realtime_performance.md §10).
# One job at a time; do not run other heavy jobs at the same time.
#   OUT=outputs/bench_async bash scripts/bench_async_render.sh
set -u
cd "$(dirname "$0")/.."
export PYTHONPATH=src
PY=.venv/bin/python
OUT=${OUT:-outputs/bench_async}
SEC=${SEC:-30}
mkdir -p "$OUT"
dig() {  # material tag extra-args...
  local mat=$1 tag=$2; shift 2
  echo "== $mat $tag $*"
  timeout 1800 $PY scripts/run_dig.py --machine cad_wl --material "$mat" --seconds "$SEC" --no-plots \
    $([ "$mat" = coarse_rock ] || echo --grains 0) \
    --out "$OUT" --tag "$tag" "$@" > "$OUT/cad_wl_${mat}_${tag}.log" 2>&1 || echo "FAILED $mat $tag"
}
for cams in "1 chase" "4 side,front,chase,overview"; do
  set -- $cams
  n=$1 c=$2
  dig soil "cam${n}_sync"          --cameras "$c" --render sync
  dig soil "cam${n}_async"         --cameras "$c" --render async
  dig soil "cam${n}_asyncdrop"     --cameras "$c" --render async-drop
  dig soil "cam${n}_sync_rt"       --cameras "$c" --render sync --realtime
  dig soil "cam${n}_asyncdrop_rt"  --cameras "$c" --render async-drop --realtime
  dig soil "cam${n}_async_10hz"    --cameras "$c" --render async --camera-hz 10
done
dig coarse_rock cam1_sync         --cameras chase --render sync
dig coarse_rock cam1_async        --cameras chase --render async
dig coarse_rock cam1_asyncdrop_rt --cameras chase --render async-drop --realtime
$PY scripts/bench_async_summary.py "$OUT"
