#!/usr/bin/env bash
# Demo videos and comparisons for the assets/models machines (docs/manual.md §7.4).
#   A: the current demos (outputs/videos/current) again with the new models
#   B: the new models under the same settings as earlier runs: material, render quality, camera
#      count (the generated loader / truck they were compared with were removed on 2026-12-19)
# One run at a time (heavy rendering); a line per run in $OUT/matrix.log.
#   bash scripts/run_cad_matrix.sh [A|B|all]
set -u
cd "$(dirname "$0")/.."
export PYTHONPATH=src
PY=.venv/bin/python
OUT=${OUT:-outputs/experiments/cad_models_20261206}
mkdir -p "$OUT"
# durations on a monotonic source: bash SECONDS follows the system clock, which can be stepped
mono() { awk '{print int($1)}' /proc/uptime; }
WHAT=${1:-all}
# ray tracer (LuisaRender + OptiX from the local NVIDIA driver package, docs/manual.md §5.5)
# COARIA_THIRD_PARTY: where third-party builds live outside the repository (docs/manual.md §5.5)
OPTIX_DEFAULT=${COARIA_THIRD_PARTY:+$COARIA_THIRD_PARTY/nvidia-linux-620.70.06/optix}
if [ -z "${COARIA_OPTIX_DIR:-}" ] && [ -n "$OPTIX_DEFAULT" ] && [ -d "$OPTIX_DEFAULT" ]; then
  export COARIA_OPTIX_DIR=$OPTIX_DEFAULT
fi
run() {  # name, command...  (SKIP_OK=1: skip the items already "ok" in matrix.log)
  local name=$1; shift
  if [ "${SKIP_OK:-0}" = 1 ] && grep -q "^ok   $name " "$OUT/matrix.log" 2>/dev/null; then
    return
  fi
  local t0; t0=$(mono)
  if env -u PYTHONPATH PYTHONPATH=src "$@" > "$OUT/$name.log" 2>&1; then
    echo "ok   $name $(($(mono) - t0)) s" | tee -a "$OUT/matrix.log"
  else
    echo "FAIL $name $(($(mono) - t0)) s" | tee -a "$OUT/matrix.log"
  fi
}
# Layer: not pinned. The default is the rigid grain pool for every material;
# add --grains 0 to compare with the height field only.
CAD_WL="--machine cad_wl --plant cad"
V4="side,front,chase,closeup"
if [ "$WHAT" = A ] || [ "$WHAT" = all ]; then
  D=$OUT/A
  run A_dig_soil        $PY scripts/run_dig.py $CAD_WL --material soil --cameras $V4 --render async --out $D --tag views
  run A_dig_coarse_rock $PY scripts/run_dig.py $CAD_WL --material coarse_rock --grains 60 --cameras $V4 --render async --out $D --tag views
  run A_dig_raytrace    $PY scripts/run_dig.py $CAD_WL --material soil --cameras side --renderer raytracer --quality camera --seconds 10 --out $D --tag raytrace
  run A_dig_river       $PY scripts/run_dig.py $CAD_WL --material soil --cameras side,overview --quality balanced --field river --seconds 15 --out $D --tag river
  run A_dig_river_rt    $PY scripts/run_dig.py $CAD_WL --material soil --cameras side --renderer raytracer --quality camera --field river --seconds 10 --out $D --tag river_raytrace
  run A_truck_loading   $PY scripts/run_truck_loading.py $CAD_WL --truck cad_truck --material crushed_stone --cameras truck_side,bed,chase,overview --render async --out $D --tag views
  for m in cad_backhoe cad_dozer cad_truck; do
    run A_site_$m       $PY scripts/run_site.py --motion kinematic --machine $m --cameras side,chase,closeup,front --out $D
  done
  run A_site_backhoe_balanced $PY scripts/run_site.py --motion kinematic --machine cad_backhoe --cameras side --quality balanced --seconds 15 --out $D --tag balanced
  run A_site_backhoe_raytrace $PY scripts/run_site.py --motion kinematic --machine cad_backhoe --cameras side --renderer raytracer --quality camera --seconds 10 --out $D --tag raytrace
  run A_site_backhoe_river    $PY scripts/run_site.py --motion kinematic --machine cad_backhoe --cameras side --quality balanced --field river --seconds 10 --out $D --tag river
  run A_fleet_grid      $PY scripts/run_fleet.py --motion kinematic --models cad --cameras overview,excavator,loader,follow_b --out $D --tag fleet_grid
  run A_fleet_photo     $PY scripts/run_fleet.py --motion kinematic --models cad --cameras aerial --quality camera --out $D --tag fleet_photo_aerial
  run A_fleet_raytrace  $PY scripts/run_fleet.py --motion kinematic --models cad --cameras overview --renderer raytracer --quality camera --seconds 20 --out $D --tag fleet_raytrace_overview
  run A_fleet_river     $PY scripts/run_fleet.py --motion kinematic --models cad --cameras overview,aerial --quality balanced --field river --seconds 40 --out $D --tag fleet_river_balanced
fi
if [ "$WHAT" = B ] || [ "$WHAT" = all ]; then
  D=$OUT/B
  # material: headless truck loading (2 passes)
  for mat in soil crushed_stone coarse_rock; do
    run B_mat_cad_$mat  $PY scripts/run_truck_loading.py $CAD_WL --truck cad_truck --material $mat --out $D/material --tag cad
  done
  # render settings (tags keep the old preset names): dig, side camera, first 12 s
  for q in fast balanced photo raytrace; do
    case $q in
      photo) qa="--quality camera" ;;
      raytrace) qa="--renderer raytracer --quality camera" ;;
      *) qa="--quality $q" ;;
    esac
    run B_q_cad_$q      $PY scripts/run_dig.py $CAD_WL --material soil --cameras side $qa --seconds 12 --no-plots --out $D/quality --tag $q
  done
  # camera count: dig, fast, sync rendering, first 15 s
  for cams in none side side,front $V4; do
    n=$(echo "$cams" | awk -F, '{print ($1=="none")?0:NF}')
    c=$([ "$cams" = none ] && echo "" || echo "$cams")
    run B_cam_cad_$n    $PY scripts/run_dig.py $CAD_WL --material soil --cameras "$c" --seconds 15 --no-plots --out $D/cameras --tag cam$n
  done
fi
echo MATRIX_DONE | tee -a "$OUT/matrix.log"
