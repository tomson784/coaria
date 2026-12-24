#!/usr/bin/env bash
# Machine I/O end-to-end runs (docs/machine_io.md §13). SIMULATION ONLY: Docker
# (coaria:ros2-mio, no network, SIM ROS domain 42, CPU physics). One scenario per container,
# one container at a time; before each Genesis run the script waits until no other Genesis /
# ROS benchmark job runs on this host (other worktrees may use the GPU / CPU).
#   scripts/run_machine_io_e2e.sh [--model cad_wl|<local_* model>] [--backend genesis|mock]
#       [--profiles "a b"] [--scenarios "straight turn implement expiry"] [--rtf 1]
#       [--out runs/machine_io_e2e]
# --model <local_* model> (NON-PUBLIC, local only): uses scripts/ros2_machine_io.sh
# --private-models and local profiles configs/local/machine_io/<profile>_<model>.yaml
# (gitignored), which are the shipped profiles with geometry.from_model = <model>. They
# are generated here if missing.
# The evaluation ground truth is enabled for these runs only (COARIA_EVAL_GT=1 + the harness'
# publish_eval_gt); the algorithm nodes never subscribe to it.
# Summaries and per-run time series go to --out (gitignored runs/); scripts/plot_machine_io.py
# collects the PUBLIC-model runs into docs/bench/machine_io_e2e_*.csv and
# docs/images/machine_io_e2e_*.png. Runs of the non-public models stay in runs/ (the plot
# script skips them; never commit them).
set -euo pipefail
cd "$(dirname "$0")/.."
model=cad_wl backend=genesis rtf=1 out=runs/machine_io_e2e
profiles="wl_ecu_example wl_joint_rate_example wl_cab_lever_example"
scenarios="straight turn implement expiry"
while [ $# -gt 0 ]; do
  case "$1" in
    --model) model=$2; shift 2 ;;
    --backend) backend=$2; shift 2 ;;
    --profiles) profiles=$2; shift 2 ;;
    --scenarios) scenarios=$2; shift 2 ;;
    --rtf) rtf=$2; shift 2 ;;
    --out) out=$2; shift 2 ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
private=()
if [[ "${model,,}" == local_* ]]; then  # every local_* model is private (coaria.private_models)
  private=(--private-models)
  mkdir -p configs/local/machine_io
fi

wait_for_idle() {  # heavy-run rule: no other Genesis / ROS benchmark job
  local waited=0
  while docker ps --no-trunc --format '{{.Image}} {{.Names}} {{.Command}}' \
          | grep -E 'ros2-genesis|ext-topics|bench' | grep -v 'coaria-mio-mio-run' >/dev/null \
        || pgrep -af "docs_figures|genesis_shots|run_wl|run_site|run_fleet|bench_ros2" \
          | grep -v "pgrep" >/dev/null; do
    if [ "$waited" -ge 2700 ]; then echo "other heavy jobs still running after 45 min" >&2
      return 1; fi
    echo "waiting for other Genesis jobs ..." >&2; sleep 60; waited=$((waited + 60))
  done
}

for prof in $profiles; do
  pfile=$prof
  if [ ${#private[@]} -gt 0 ]; then
    pfile=configs/local/machine_io/${prof}_${model}.yaml
    if [ ! -f "$pfile" ]; then
      # block (`  from_model: cad_wl`) and flow (`geometry: {from_model: cad_wl}`) styles
      sed -E "s/(from_model:[[:space:]]*)cad_wl\b/\1${model}/" "configs/machine_io/profiles/$prof.yaml" \
        > "$pfile"
      grep -q "from_model: ${model}" "$pfile" || { echo "$pfile: no from_model" >&2; exit 2; }
    fi
  fi
  for sc in $scenarios; do
    label="${model}_${prof}_${sc}"
    [ "$backend" = genesis ] && wait_for_idle
    echo "=== $label ($(date +%T))"
    set +e
    COARIA_EVAL_GT=1 scripts/ros2_machine_io.sh "${private[@]}" eval \
      --scenario "$sc" --profile "$pfile" --backend "$backend" --model "$model" \
      --rtf "$rtf" --label "$label" --out "$out" 2>&1 | grep -v '^ Container' \
      | tail -n 3
    echo "=== $label exit ${PIPESTATUS[0]}"
    set -e
  done
done
