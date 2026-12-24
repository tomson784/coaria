#!/usr/bin/env bash
# Cost of the coarse_rock rigid rock pool (docs/realtime_performance.md section 11).
# One job at a time; do not run other heavy jobs at the same time.
#   OUT=outputs/bench_rock REPS=3 bash scripts/bench_rock_pool.sh
#   .venv/bin/python scripts/bench_rock_summary.py outputs/bench_rock
# PARTS selects A (materials x render modes), B (pool size sweep), C (GPU backend).
set -u
cd "$(dirname "$0")/.."
export PYTHONPATH=src
PY=.venv/bin/python
OUT=${OUT:-outputs/bench_rock}
SEC=${SEC:-30}
REPS=${REPS:-3}
PARTS=${PARTS:-ABC}
mkdir -p "$OUT"
dig() {  # tag timeout_s extra-args...
  local tag=$1 to=$2; shift 2
  echo "== $tag $*"
  timeout "$to" $PY scripts/run_dig.py --seconds "$SEC" --no-plots --out "$OUT" --tag "$tag" "$@" \
    > "$OUT/$tag.log" 2>&1 || echo "FAILED/TIMEOUT $tag (exit $?)"
}
if [[ $PARTS == *A* ]]; then
  for r in $(seq 1 "$REPS"); do
    for m in cad_wl; do
      for mat in coarse_rock soil; do
        dig "A_${m}_${mat}_cam0_r$r"         1800 --machine $m --material $mat
        dig "A_${m}_${mat}_sync_r$r"         1800 --machine $m --material $mat --cameras chase --render sync
        dig "A_${m}_${mat}_async_r$r"        1800 --machine $m --material $mat --cameras chase --render async
        dig "A_${m}_${mat}_asyncdrop_rt_r$r" 1800 --machine $m --material $mat --cameras chase --render async-drop --realtime
      done
    done
  done
fi
if [[ $PARTS == *B* ]]; then
  for r in $(seq 1 "$REPS"); do
    for n in 0 30 60 120 240; do
      dig "B_rocks${n}_r$r" 1800 --machine cad_wl --material coarse_rock --grains $n --log-contacts
    done
  done
fi
if [[ $PARTS == *C* ]]; then
  # GPU backend: 20 min per run including compilation; a timeout is recorded as not measured
  # WSL: the CUDA driver libraries are in /usr/lib/wsl/lib (docs/realtime_performance.md §11.1)
  LD_LIBRARY_PATH=/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH} \
    dig "C_gpu_rocks30" 1200 --machine cad_wl --material coarse_rock --grains 30 --device gpu
fi
$PY scripts/bench_rock_summary.py "$OUT"
