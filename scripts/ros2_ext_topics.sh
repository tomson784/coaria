#!/usr/bin/env bash
# External topic bridge in Docker (docs/ext_topics_bridge.md). Simulation only, no network, SIM ROS domain 42.
#   scripts/ros2_ext_topics.sh build                 # build coaria:ros2-ext-topics FROM coaria:ros2-genesis
#   scripts/ros2_ext_topics.sh test [pytest args]    # mapping + bridge tests in the container
#   scripts/ros2_ext_topics.sh demo <excavator|wheel_loader> [bridge args] -- <command...>
#       starts the bridge (container "bridge"), runs <command> in the "samples" container
#       (same loopback network / IPC namespace), then stops both. Example:
#       scripts/ros2_ext_topics.sh demo excavator --rtf 1 -- ros2 topic echo --once /backhoe/joint_states
#   scripts/ros2_ext_topics.sh demo <excavator|wheel_loader> [bridge args]
#       without a command: runs the dig_and_drive sample with examples/ros2_ext_topics/<m>_dig_and_drive.yaml
#   scripts/ros2_ext_topics.sh e2e [--machine excavator|wheel_loader|all] [--quick] [--out-dir docs/bench]
#       bridge process + samples + recorder in one container; metrics and CSVs (docs/ext_topics_bridge.md)
#   scripts/ros2_ext_topics.sh shell                 # interactive shell (ROS + com3_msgs sourced)
# --private-models (first argument): add docker/compose.local-models.ext-topics.yaml, which mounts
# the local machine descriptions (COARIA_LOCAL_ASSETS) and the local manifest read-only in every service and sets
# COARIA_ALLOW_PRIVATE_MODELS=1 (local use only; docs/machine_io.md §11). Refused when the
# descriptions or the manifest are not on this host. Default unchanged.
set -euo pipefail
cd "$(dirname "$0")/.."
COMPOSE=(docker compose -f docker/compose.ros2-ext-topics.yaml)
if [ "${1:-}" = "--private-models" ]; then
  shift
  . scripts/private_models_optin.sh
  private_models_optin || exit 2
  COMPOSE+=(-f docker/compose.local-models.ext-topics.yaml)
fi
cmd="${1:-test}"
shift || true
case "$cmd" in
  build)
    if ! docker image inspect coaria:ros2-genesis >/dev/null 2>&1; then
      echo "coaria:ros2-genesis not found: build it first (scripts/ros2_docker.sh build-genesis)." >&2
      exit 1
    fi
    exec "${COMPOSE[@]}" build ext-topics "$@" ;;
  test)
    # no test path among the arguments (e.g. only -rs or -k ...): the default files
    case " $* " in *tests/*) ;; *) set -- "$@" tests/test_ext_topics_mapping.py tests/test_ros2_ext_topics_bridge.py ;; esac
    exec "${COMPOSE[@]}" run --rm ext-topics python3 -m pytest -q -p no:cacheprovider "$@" ;;
  demo)
    machine="${1:?usage: $0 demo <excavator|wheel_loader> [bridge args] -- <command...>}"
    shift
    bargs=(--machine "$machine")
    while [ "$#" -gt 0 ] && [ "$1" != "--" ]; do bargs+=("$1"); shift; done
    [ "${1:-}" = "--" ] && shift
    if [ "$#" -eq 0 ]; then
      case "$machine" in
        excavator) ns=backhoe ;;
        wheel_loader) ns=wheel_loader ;;
        *) echo "demo: unknown machine $machine" >&2; exit 2 ;;
      esac
      set -- python3 -m coaria.adapters.ros2.ext_topics.samples.dig_and_drive \
        "examples/ros2_ext_topics/${machine}_dig_and_drive.yaml" --machine "$ns" --timeout 600
    fi
    trap '"${COMPOSE[@]}" down --timeout 10 >/dev/null 2>&1 || true' EXIT
    EXT_TOPICS_BRIDGE_ARGS="${bargs[*]}" "${COMPOSE[@]}" up -d bridge
    # wait until the bridge is on ROS (Genesis: scene build and kernel compilation, minutes)
    for _ in $(seq 1 "${COARIA_EXT_TOPICS_READY_TIMEOUT:-900}"); do
      if "${COMPOSE[@]}" logs bridge 2>/dev/null | grep -q "ready (connect"; then break; fi
      if [ -z "$("${COMPOSE[@]}" ps -q bridge)" ]; then
        "${COMPOSE[@]}" logs bridge >&2; echo "demo: the bridge exited" >&2; exit 1
      fi
      sleep 1
    done
    "${COMPOSE[@]}" logs bridge | grep -q "ready (connect" || { echo "demo: bridge not ready" >&2; exit 1; }
    "${COMPOSE[@]}" run --rm --no-deps samples "$@" ;;
  e2e)
    exec "${COMPOSE[@]}" run --rm ext-topics python3 -m coaria.adapters.ros2.ext_topics.e2e "$@" ;;
  shell) exec "${COMPOSE[@]}" run --rm ext-topics bash ;;
  *) echo "usage: $0 [--private-models] {build|test|demo|e2e|shell} [args]" >&2; exit 2 ;;
esac
