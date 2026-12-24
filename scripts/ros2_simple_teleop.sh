#!/usr/bin/env bash
# Standard-message teleop sample in Docker (docs/ros2.md §19). Simulation only, no network,
# SIM ROS domain 42, CPU physics. Image coaria:ros2-genesis (scripts/ros2_docker.sh build-genesis).
#   scripts/ros2_simple_teleop.sh up <cad_wl|cad_backhoe|cad_backhoe20|cad_dozer|cad_truck> [bridge args]
#       starts the Genesis SIM bridge (ros2_realtime, RTF 1, the model's sample joint converter)
#       and the relay (Twist / JointState -> MachineCommand) in the background, waits until the
#       bridge is ready and prints the topics. Extra args go to the bridge (e.g. --site-motion
#       dynamic, --scenario flat, --grains 0).
#   scripts/ros2_simple_teleop.sh up --viewer [--wsl-gpu] <model> [bridge args]
#       the same with the Genesis viewer window (bridge --viewer): connects the host's X11
#       display to the bridge container only (docker/compose.ros2-simple-teleop.viewer.yaml:
#       /tmp/.X11-unix, DISPLAY, Xauthority if any; software OpenGL, Mesa llvmpipe). On WSL2
#       also WSLg (compose.ros2-simple-teleop.viewer.wslg.yaml); --wsl-gpu (WSL2 only): GPU
#       OpenGL through Mesa's D3D12 driver (compose.ros2-simple-teleop.viewer.wsl-gpu.yaml).
#       The network stays none. Needs DISPLAY on the host.
#   scripts/ros2_simple_teleop.sh shell        # bash with ROS sourced, in the bridge's network
#   scripts/ros2_simple_teleop.sh pub <ros2 topic pub args...>   # one command in that network
#   scripts/ros2_simple_teleop.sh logs [service]   # bridge / relay logs (follow)
#   scripts/ros2_simple_teleop.sh down         # stop everything
#   scripts/ros2_simple_teleop.sh test [pytest args]   # tests in the container
# Example commands per machine: examples/ros2_simple_teleop/commands.sh
# Machine packages (docs/extending/tutorial_own_machine.md): COARIA_MACHINE_DIR=<directory of
# packages, or one package> mounts it read-only at /machines and sets COARIA_MACHINE_PATH there;
# then `up <package name>` (namespace = the name, converter = the package's).
#   COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_excavator
set -euo pipefail
cd "$(dirname "$0")/.."
COMPOSE=(docker compose -f docker/compose.ros2-simple-teleop.yaml)
if [ -n "${COARIA_MACHINE_DIR:-}" ]; then
  COARIA_MACHINE_DIR="$(realpath "$COARIA_MACHINE_DIR")"
  [ -d "$COARIA_MACHINE_DIR" ] || { echo "COARIA_MACHINE_DIR: $COARIA_MACHINE_DIR is not a directory" >&2; exit 2; }
  export COARIA_MACHINE_DIR
  COMPOSE+=(-f docker/compose.machine-packages.simple-teleop.yaml)
fi
cmd="${1:-}"
shift || true

is_wsl() {  # COARIA_TELEOP_WSL=0|1 overrides the detection (tests)
  case "${COARIA_TELEOP_WSL:-}" in
    1) return 0 ;;
    0) return 1 ;;
  esac
  [ -d /mnt/wslg ] || grep -qi microsoft /proc/version 2>/dev/null
}

namespace() {
  case "$1" in
    cad_wl) echo wheel_loader ;;
    cad_backhoe|cad_backhoe20) echo backhoe ;;
    cad_dozer) echo dozer ;;
    cad_truck) echo truck ;;
    cad_*) return 1 ;;
    *) [ -n "${COARIA_MACHINE_DIR:-}" ] || return 1; echo "$1" ;;  # machine package: its name
  esac
}
converter() {
  case "$1" in
    cad_wl) echo sample_wl_drive ;;
    cad_*) echo sample_skid_drive ;;
    *) echo package ;;  # machine package: the converter of its manifest (identity without one)
  esac
}

case "$cmd" in
  up)
    viewer=0 wslgpu=0
    while [ $# -gt 0 ]; do
      case "$1" in
        --viewer) viewer=1; shift ;;
        --wsl-gpu) wslgpu=1; shift ;;
        *) break ;;
      esac
    done
    if [ "$wslgpu" = 1 ] && [ "$viewer" = 0 ]; then
      echo "up: --wsl-gpu is for the viewer (use it with --viewer)" >&2; exit 2
    fi
    if [ "$viewer" = 1 ]; then
      if [ -z "${DISPLAY:-}" ]; then
        echo "up --viewer: DISPLAY is not set on this host (no X11 display to show the Genesis" \
             "viewer on; on WSL2 WSLg sets it, on Linux log in to a desktop session)" >&2
        exit 2
      fi
      [ -d /tmp/.X11-unix ] || { echo "up --viewer: /tmp/.X11-unix does not exist" >&2; exit 2; }
      export COARIA_DISPLAY="$DISPLAY"
      COMPOSE+=(-f docker/compose.ros2-simple-teleop.viewer.yaml)
      xauth="${XAUTHORITY:-$HOME/.Xauthority}"
      if [ -f "$xauth" ]; then
        export COARIA_XAUTHORITY="$(realpath "$xauth")"
        COMPOSE+=(-f docker/compose.ros2-simple-teleop.viewer.xauth.yaml)
      fi
      if is_wsl && [ -d /mnt/wslg ]; then
        export COARIA_WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
        COMPOSE+=(-f docker/compose.ros2-simple-teleop.viewer.wslg.yaml)
      fi
      if [ "$wslgpu" = 1 ]; then
        if ! is_wsl || [ ! -e /dev/dxg ]; then
          echo "up --wsl-gpu: WSL2 only (needs /dev/dxg and /usr/lib/wsl/lib)" >&2; exit 2
        fi
        COMPOSE+=(-f docker/compose.ros2-simple-teleop.viewer.wsl-gpu.yaml)
      fi
    fi
    model="${1:?usage: $0 up [--viewer [--wsl-gpu]] <cad_wl|cad_backhoe|cad_backhoe20|cad_dozer|cad_truck> [bridge args]}"
    shift
    ns="$(namespace "$model")" || { echo "up: unknown model $model (machine packages need COARIA_MACHINE_DIR)" >&2; exit 2; }
    bargs=(--backend genesis --model "$model" --machine "$ns" --mode ros2_realtime --rtf 1
           --joint-converter "$(converter "$model")" "$@")
    [ "$viewer" = 1 ] && bargs+=(--viewer)
    # both set for both calls: compose compares the whole project configuration
    export TELEOP_BRIDGE_ARGS="${bargs[*]}" TELEOP_RELAY_ARGS="--model $model --machine $ns"
    if [ -n "${COARIA_TELEOP_PRINT:-}" ]; then  # tests: print what would run, start nothing
      printf 'compose: %s\nbridge: %s\n' "${COMPOSE[*]}" "$TELEOP_BRIDGE_ARGS"
      exit 0
    fi
    "${COMPOSE[@]}" down --timeout 10 >/dev/null 2>&1 || true
    "${COMPOSE[@]}" up -d bridge
    echo "waiting for the bridge (scene build and kernel compilation; minutes on the first run) ..."
    for _ in $(seq 1 "${COARIA_TELEOP_READY_TIMEOUT:-900}"); do
      if "${COMPOSE[@]}" logs bridge 2>/dev/null | grep -q "coaria sim bridge: ready"; then break; fi
      if [ -z "$("${COMPOSE[@]}" ps -q bridge)" ]; then
        "${COMPOSE[@]}" logs bridge >&2; echo "up: the bridge exited" >&2; exit 1
      fi
      sleep 1
    done
    "${COMPOSE[@]}" logs bridge | grep "coaria sim bridge: ready" \
      || { "${COMPOSE[@]}" logs bridge >&2; echo "up: bridge not ready" >&2; exit 1; }
    "${COMPOSE[@]}" up -d --no-deps relay
    sleep 5
    "${COMPOSE[@]}" logs relay
    cat <<EOF

Running. Send commands from another terminal:
  $0 shell
  ros2 topic pub -r 10 /$ns/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.1}}"
  ros2 topic pub -r 10 /$ns/joint_cmd sensor_msgs/msg/JointState "{name: [...], velocity: [...]}"
  ros2 topic echo /$ns/joint_states
Per-machine examples: examples/ros2_simple_teleop/commands.sh
Stop: $0 down
EOF
    if [ "$viewer" = 1 ]; then
      echo "Viewer: the Genesis window of the bridge; closing it stops the bridge (then: $0 down)."
    fi
    ;;
  shell) exec "${COMPOSE[@]}" run --rm --no-deps shell bash ;;
  pub) exec "${COMPOSE[@]}" run --rm --no-deps -T shell ros2 topic pub "$@" ;;
  logs) exec "${COMPOSE[@]}" logs -f "$@" ;;
  down) exec "${COMPOSE[@]}" down --timeout 10 ;;
  test)
    # no test path among the arguments (e.g. only -s or -k ...): the sample's tests
    case " $* " in
      *tests/*) ;;
      *) set -- "$@" tests/test_simple_teleop_mapping.py tests/test_ros2_simple_teleop.py ;;
    esac
    exec "${COMPOSE[@]}" run --rm test python3 -m pytest -q -p no:cacheprovider "$@" ;;
  *) echo "usage: $0 {up [--viewer [--wsl-gpu]] <model> [bridge args]|shell|pub <args>|logs [service]|down|test [pytest args]}" >&2
     exit 2 ;;
esac
