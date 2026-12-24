#!/usr/bin/env bash
# ROS 2 adapter in Docker (docs/ros2.md). Simulation only, no network.
# Mock image coaria:ros2-jazzy (ROS 2 only):
#   scripts/ros2_docker.sh build                # build coaria:ros2-jazzy (coaria_msgs inside)
#   scripts/ros2_docker.sh test [pytest args]   # ROS 2 tests inside the container
#   scripts/ros2_docker.sh bench [bench args]   # scripts/bench_ros2_bridge.py
#   scripts/ros2_docker.sh shell                # interactive shell (ROS sourced)
# Genesis image coaria:ros2-genesis (ROS 2 + Genesis, CPU physics; docs/ros2.md §12):
#   scripts/ros2_docker.sh build-genesis
#   scripts/ros2_docker.sh test-genesis [pytest args]
#   scripts/ros2_docker.sh bench-genesis [bench args]   # bench with --backend genesis
#   scripts/ros2_docker.sh rtf-genesis [args]           # scripts/bench_ros2_genesis_rtf.py
#   scripts/ros2_docker.sh shell-genesis
# --private-models (first argument, Genesis commands only): add
# docker/compose.local-models.ros2-genesis.yaml, which mounts the local
# machine descriptions (COARIA_LOCAL_ASSETS) and the local manifest read-only and sets COARIA_ALLOW_PRIVATE_MODELS=1
# (local use only; docs/machine_io.md §11). Refused when the descriptions or the manifest are
# not on this host. Default unchanged.
# COARIA_MACHINE_DIR=<directory of machine packages, or one package> (Genesis commands): mounted
# read-only at /machines with COARIA_MACHINE_PATH=/machines (docker/compose.machine-packages.
# ros2-genesis.yaml; docs/extending/tutorial_own_machine.md).
set -euo pipefail
cd "$(dirname "$0")/.."
COMPOSE=(docker compose -f docker/compose.ros2.yaml)
COMPOSE_G=(docker compose -f docker/compose.ros2-genesis.yaml)
if [ -n "${COARIA_MACHINE_DIR:-}" ]; then
  COARIA_MACHINE_DIR="$(realpath "$COARIA_MACHINE_DIR")"
  [ -d "$COARIA_MACHINE_DIR" ] || { echo "COARIA_MACHINE_DIR: $COARIA_MACHINE_DIR is not a directory" >&2; exit 2; }
  export COARIA_MACHINE_DIR
  COMPOSE_G+=(-f docker/compose.machine-packages.ros2-genesis.yaml)
fi
private=0
if [ "${1:-}" = "--private-models" ]; then
  shift
  private=1
  . scripts/private_models_optin.sh
  private_models_optin || exit 2
  COMPOSE_G+=(-f docker/compose.local-models.ros2-genesis.yaml)
fi
cmd="${1:-test}"
shift || true
case "$cmd" in
  build|test|bench|shell)
    if [ "$private" = 1 ]; then  # the Mock image has no Genesis: nothing would load the models
      echo "--private-models: only for the Genesis commands (*-genesis)" >&2
      exit 2
    fi ;;
esac
case "$cmd" in
  build) exec "${COMPOSE[@]}" build "$@" ;;
  test)
    # no test path among the arguments (e.g. only -rs or -k ...): the default files
    case " $* " in *tests/*) ;; *) set -- "$@" tests/test_ros2_config.py tests/test_ros2_bridge.py ;; esac
    exec "${COMPOSE[@]}" run --rm ros2 python3 -m pytest -q -p no:cacheprovider "$@" ;;
  bench) exec "${COMPOSE[@]}" run --rm ros2 python3 scripts/bench_ros2_bridge.py "$@" ;;
  shell) exec "${COMPOSE[@]}" run --rm ros2 bash ;;
  build-genesis) exec "${COMPOSE_G[@]}" build "$@" ;;
  test-genesis)
    # no test path among the arguments (e.g. only -rs or -k ...): the default files
    case " $* " in *tests/*) ;; *) set -- "$@" tests/test_ros2_config.py tests/test_ros2_genesis.py ;; esac
    exec "${COMPOSE_G[@]}" run --rm ros2-genesis python3 -m pytest -q -p no:cacheprovider "$@" ;;
  bench-genesis)
    exec "${COMPOSE_G[@]}" run --rm ros2-genesis python3 scripts/bench_ros2_bridge.py \
      --backend genesis "$@" ;;
  rtf-genesis)
    exec "${COMPOSE_G[@]}" run --rm ros2-genesis python3 scripts/bench_ros2_genesis_rtf.py "$@" ;;
  shell-genesis) exec "${COMPOSE_G[@]}" run --rm ros2-genesis bash ;;
  *) echo "usage: $0 [--private-models] {build|test|bench|shell|build-genesis|test-genesis|bench-genesis|rtf-genesis|shell-genesis} [args]" >&2
     exit 2 ;;
esac
