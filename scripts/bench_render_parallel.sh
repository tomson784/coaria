#!/usr/bin/env bash
# Rendering rate (20 vs 10 Hz) and process-parallel throughput benchmark (docs/realtime_performance.md §9).
# Part A runs one job at a time; part B starts N identical jobs at once and records the batch wall
# time and the peak used memory. Do not run other heavy jobs at the same time.
#   OUT=outputs/bench_vla bash scripts/bench_render_parallel.sh
#   .venv/bin/python scripts/bench_parallel_summary.py outputs/bench_vla
set -u
cd "$(dirname "$0")/.."
export PYTHONPATH=src
PY=.venv/bin/python
OUT=${OUT:-outputs/bench_vla}
SEC=${SEC:-30}
mkdir -p "$OUT"
# durations on a monotonic source: the system clock can be stepped (WSL2: ~1.2 s back every ~32 s)
mono() { awk '{print $1}' /proc/uptime; }

job() {  # kind name tag extra-args...   (kind: dig | site)
  local kind=$1 m=$2 tag=$3; shift 3
  if [ "$kind" = dig ]; then
    timeout 1800 $PY scripts/run_dig.py --machine "$m" --material soil --grains 0 --seconds "$SEC" --no-plots \
      --out "$OUT" --tag "$tag" "$@" > "$OUT/${m}_${tag}.log" 2>&1 || echo "FAILED $m $tag"
  else
    timeout 1800 $PY scripts/run_site.py --motion kinematic --machine "$m" --seconds "$SEC" --cycles 1 \
      --out "$OUT" --tag "$tag" "$@" > "$OUT/${m}_${tag}.log" 2>&1 || echo "FAILED $m $tag"
  fi
}

# ---- A: rendering rate, one job at a time
for spec in "dig cad_wl" "site cad_backhoe" "site cad_dozer" "site cad_truck"; do
  set -- $spec
  for hz in 20 10; do
    echo "== A $2 cam1 ${hz}Hz";  job "$1" "$2" "A_cam1_${hz}hz" --cameras chase --camera-hz "$hz"
    echo "== A $2 cam4 ${hz}Hz";  job "$1" "$2" "A_cam4_${hz}hz" --cameras side,front,chase,overview --camera-hz "$hz"
  done
done

# ---- B: N identical jobs in parallel
batch() {  # n kind name label extra-args...
  local n=$1 kind=$2 m=$3 label=$4; shift 4
  echo "== B $m $label x$n"
  local peak=0 t0 pids=()
  t0=$(mono)
  for i in $(seq 1 "$n"); do job "$kind" "$m" "B_${label}_n${n}_p${i}" "$@" & pids+=($!); done
  while kill -0 "${pids[@]}" 2>/dev/null; do
    used=$(free -m | awk '/^Mem:/{print $3}'); [ "$used" -gt "$peak" ] && peak=$used; sleep 1
  done
  wait
  echo "$m,$label,$n,$(echo "$(mono) - $t0" | bc),$peak" >> "$OUT/batches.csv"
}
echo "machine,label,n,batch_wall_s,peak_used_mem_MB" > "$OUT/batches.csv"
for n in 1 2 4 6; do batch "$n" dig cad_wl cam0; done
for n in 1 2 4 6; do batch "$n" dig cad_wl cam1_10hz --cameras chase --camera-hz 10; done
for n in 1 2 4; do batch "$n" site cad_backhoe cam1_10hz --cameras chase --camera-hz 10; done
$PY scripts/bench_parallel_summary.py "$OUT"
