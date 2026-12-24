#!/usr/bin/env bash
# coarse_rock with a camera for data generation: 10 Hz rendering and process-parallel jobs
# (docs/realtime_performance.md section 11). Do not run other heavy jobs at the same time.
#   OUT=outputs/bench_rock_vla bash scripts/bench_rock_vla.sh
#   .venv/bin/python scripts/bench_rock_summary.py outputs/bench_rock_vla
set -u
cd "$(dirname "$0")/.."
export PYTHONPATH=src
PY=.venv/bin/python
OUT=${OUT:-outputs/bench_rock_vla}
SEC=${SEC:-30}
REPS=${REPS:-3}
MAXN=${MAXN:-4}
mkdir -p "$OUT"
# durations on a monotonic source: the system clock can be stepped (WSL2: ~1.2 s back every ~32 s)
mono() { awk '{print $1}' /proc/uptime; }
dig() {  # tag extra-args...
  local tag=$1; shift
  timeout 1800 $PY scripts/run_dig.py --machine cad_wl --material coarse_rock --seconds "$SEC" \
    --no-plots --cameras chase --out "$OUT" --tag "$tag" "$@" > "$OUT/$tag.log" 2>&1 \
    || echo "FAILED $tag"
}
for r in $(seq 1 "$REPS"); do
  for n in 120 60; do
    echo "== single rocks$n r$r"
    dig "S_rocks${n}_sync10_r$r"  --grains $n --render sync  --camera-hz 10
    dig "S_rocks${n}_async10_r$r" --grains $n --render async --camera-hz 10
  done
done
echo "n,batch_wall_s,peak_used_mem_MB,sim_s_each" > "$OUT/batches.csv"
for n in $(seq 1 "$MAXN"); do
  [ "$n" = 3 ] && continue
  echo "== parallel x$n"
  pids=() peak=0
  t0=$(mono)
  for i in $(seq 1 "$n"); do dig "P_n${n}_p$i" --grains 60 --render async --camera-hz 10 & pids+=($!); done
  while kill -0 "${pids[@]}" 2>/dev/null; do
    used=$(free -m | awk '/^Mem:/{print $3}'); [ "$used" -gt "$peak" ] && peak=$used; sleep 1
  done
  wait
  sim=$($PY -c "import json;print(json.load(open('$OUT/cad_wl_coarse_rock_P_n${n}_p1/report.json'))['sim_s'])" 2>/dev/null)
  echo "$n,$(echo "$(mono) - $t0" | bc),$peak,$sim" >> "$OUT/batches.csv"
done
$PY scripts/bench_rock_summary.py "$OUT"
cat "$OUT/batches.csv"
