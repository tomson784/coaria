#!/usr/bin/env bash
# Machine I/O in Docker (docs/machine_io.md). Simulation only, no network, SIM ROS
# domain 42, CPU physics. Image coaria:ros2-mio = coaria:ros2-genesis + coaria_io_msgs.
#   scripts/ros2_machine_io.sh build                  # build coaria:ros2-mio (base not rebuilt)
#   scripts/ros2_machine_io.sh test [pytest args]     # Mock-backend ROS tests in the container
#   scripts/ros2_machine_io.sh test-genesis [args]    # Genesis cad_wl ROS test (minutes, CPU)
#   scripts/ros2_machine_io.sh demo [--backend mock|genesis] [--profile ID] [--eval] [--duration S]
#       bridge (realtime) + controller node + sample localizer + sample path follower in one
#       container; prints the sample's pose and the sensor / command counters
#   scripts/ros2_machine_io.sh eval --scenario straight|turn|implement|expiry [--profile ID] ...
#       one E2E evaluation scenario (coaria.adapters.ros2.machine_io_eval)
# Evaluation ground truth (demo --eval, eval): set COARIA_EVAL_GT=1 on the host for that call;
# it is forwarded to the container for demo / eval only (never set in the compose file).
#   scripts/ros2_machine_io.sh shell                  # interactive shell (ROS sourced)
# --private-models (first argument): add docker/compose.local-models.yaml, which mounts the
# local machine descriptions (COARIA_LOCAL_ASSETS) and the local manifest read-only and sets
# COARIA_ALLOW_PRIVATE_MODELS=1 (local use only; docs/machine_io.md §11). Refused when the
# descriptions or the manifest are not on this host.
# --wsl-gpu (first argument, may precede --private-models): add docker/compose.ros2-mio.wsl.yaml,
# GPU OpenGL through Mesa D3D12 on WSL2 for the camera rendering; physics stays
# on the CPU. Without it the cameras render with llvmpipe (CPU).
set -euo pipefail
cd "$(dirname "$0")/.."
COMPOSE=(docker compose -f docker/compose.ros2-mio.yaml)
if [ "${1:-}" = "--wsl-gpu" ]; then
  shift
  COMPOSE+=(-f docker/compose.ros2-mio.wsl.yaml)
fi
if [ "${1:-}" = "--private-models" ]; then
  shift
  . scripts/private_models_optin.sh
  private_models_optin || exit 2
  COMPOSE+=(-f docker/compose.local-models.yaml)
fi
cmd="${1:-test}"
shift || true
case "$cmd" in
  build) exec "${COMPOSE[@]}" build mio "$@" ;;
  test)
    # no test path among the arguments (e.g. only -rs or -k ...): the default files
    case " $* " in *tests/*) ;; *) set -- "$@" tests/test_ros2_machine_io_bridge.py tests/test_ros2_machine_io_nodes.py ;; esac
    exec "${COMPOSE[@]}" run --rm mio python3 -m pytest -q -p no:cacheprovider "$@" ;;
  test-genesis)
    # no test path among the arguments (e.g. only -rs or -k ...): the default files
    case " $* " in *tests/*) ;; *) set -- "$@" tests/test_ros2_machine_io_genesis.py ;; esac
    exec "${COMPOSE[@]}" run --rm mio \
      python3 -m pytest -q -p no:cacheprovider "$@" ;;
  demo)
    exec "${COMPOSE[@]}" run --rm ${COARIA_EVAL_GT:+-e COARIA_EVAL_GT} mio \
      python3 -m coaria.adapters.ros2.machine_io_demo "$@" ;;
  eval)
    exec "${COMPOSE[@]}" run --rm ${COARIA_EVAL_GT:+-e COARIA_EVAL_GT} mio \
      python3 -m coaria.adapters.ros2.machine_io_eval "$@" ;;
  shell) exec "${COMPOSE[@]}" run --rm mio bash ;;
  *) echo "usage: $0 [--wsl-gpu] [--private-models] {build|test|test-genesis|demo|eval|shell} [args]" >&2
     exit 2 ;;
esac
