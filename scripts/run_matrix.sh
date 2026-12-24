#!/usr/bin/env bash
# Headless RTF for the wheel loader cad_wl x materials, single-camera RTF, and 4-view demo
# videos. Does not cover the site machines.
# Layer: not pinned. The default is the rigid grain pool for every material;
# add --grains 0 to compare with the height field only.
set -u
cd "$(dirname "$0")/.."
export PYTHONPATH=src
PY=.venv/bin/python
for m in cad_wl; do
  for mat in soil crushed_stone coarse_rock; do
    $PY scripts/run_dig.py --machine $m --material $mat --no-plots >/dev/null 2>&1 || echo "FAIL headless $m $mat"
    $PY scripts/plot_dig.py outputs/dig/${m}_${mat} >/dev/null 2>&1
  done
done
for mat in soil coarse_rock; do
  $PY scripts/run_dig.py --machine cad_wl --material $mat --cameras chase --tag cam1 >/dev/null 2>&1 || echo "FAIL cam1 $mat"
done
for mat in soil crushed_stone coarse_rock; do
  $PY scripts/run_dig.py --machine cad_wl --material $mat --cameras side,front,chase,closeup --tag views >/dev/null 2>&1 || echo "FAIL views $mat"
done
echo MATRIX_DONE
