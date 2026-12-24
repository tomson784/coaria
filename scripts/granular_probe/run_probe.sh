#!/usr/bin/env bash
# Run one granular probe and append its row to docs/bench/granular_probe.csv.
# Usage: scripts/granular_probe/run_probe.sh <probe.py> [args...]
# Run one Genesis process at a time. Optional: GPU_RUN=<command> prefixes the run (e.g. a script
# that waits for other GPU jobs); TIMEOUT (s, default 900).
set -u
PY=${PY:-.venv/bin/python}  # relative to the repository root (the script cd-s there)
cd "$(dirname "$0")/../.."
script=$1; shift
# WSL2: the CUDA driver library lives in /usr/lib/wsl/lib
[ -d /usr/lib/wsl/lib ] && export LD_LIBRARY_PATH="/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec ${GPU_RUN:-} env -u PYTHONPATH PYTHONPATH=src timeout "${TIMEOUT:-900}" \
  "$PY" "scripts/granular_probe/$script" --csv docs/bench/granular_probe.csv "$@"
