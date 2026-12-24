"""ext_topics sample: pure pursuit path following -> `/<m>/cmd_vel` (SIM only).

Reads the pose from `/<m>/global_pose` (default; the simulated GNSS, frame `world`) or
`/<m>/odom_pose` (dead reckoning, drifts) and publishes `geometry_msgs/Twist` (linear.x m/s,
angular.z rad/s CCW) at `--rate` Hz. Vehicle types:

- `crawler` (excavator, crawler dump): turns in place when the path is far to the side.
- `articulated` (COARIA wheel loader): curvature limited by `--min-turn-radius`; never turns
  in place. The bridge converts (v, yaw rate) into an articulation angle.

Waypoints come from a YAML file (`waypoints: [[x, y], ...]`, optional `frame: start|pose`)
or from `--waypoints "x,y;x,y"`. `frame: start` (default for the example files) means the
machine frame at the first received pose (x forward, y left); `pose` means the frame of the
pose topic. A stale pose (older than `--stale`) sends zero velocity. On the goal it sends zero
velocity and exits. Zero velocity is a sample convention.

Algorithm: coaria.control.path_following.PurePursuit (ROS-free, unit tested).
"""
from __future__ import annotations

import argparse
import signal
import sys
import threading

from coaria.control.path_following import (
    PathFollowerParams,
    PurePursuit,
    parse_waypoints,
    waypoints_from_start,
)

from ...config import DomainError
from .node import POSE_TOPICS, ExtTopicsSampleNode, load_yaml

VEHICLES = ("crawler", "articulated")
# the path ended past its end outside goal_tolerance: stopped, exit code 1
DONE_OUTSIDE = "done_outside_tolerance"


def make_params(vehicle: str, **overrides) -> PathFollowerParams:
    kw = {k: v for k, v in overrides.items() if v is not None}
    if vehicle == "crawler":
        return PathFollowerParams.crawler(**kw)
    if vehicle == "articulated":
        return PathFollowerParams.articulated_loader(**kw)
    raise ValueError(f"vehicle must be one of {VEHICLES}")


class PathDriver:
    """Path following state shared by `PathFollowerNode` and `dig_and_drive`: resolves
    start-frame waypoints on the first fresh pose, then runs pure pursuit."""

    def __init__(self, waypoints, params: PathFollowerParams, frame: str = "start") -> None:
        if frame not in ("start", "pose"):
            raise ValueError("frame must be 'start' or 'pose'")
        self.raw = parse_waypoints(waypoints)
        self.params, self.frame = params, frame
        self.pp: PurePursuit | None = None
        self.last = None
        self.outcome = "done"  # or DONE_OUTSIDE once the goal is reached

    def step(self, node: ExtTopicsSampleNode, dt: float) -> bool:
        """One tick: publishes cmd_vel. Returns True when the goal is reached."""
        pose = node.fresh_pose()
        if pose is None:
            node.send_twist(0.0, 0.0)
            node.status = "waiting for pose"
            return False
        if self.pp is None:
            pts = waypoints_from_start(self.raw, pose) if self.frame == "start" else self.raw
            self.pp = PurePursuit(pts, self.params)
        c = self.pp.update(pose, dt)
        self.last = c
        if c.done and not c.within_tolerance:
            self.outcome = DONE_OUTSIDE
        node.send_twist(c.linear, c.angular)
        node.status = f"{c.mode} remaining={c.remaining:.2f} m"
        return c.done


class PathFollowerNode(ExtTopicsSampleNode):
    def __init__(self, machine: str, waypoints, *, vehicle: str = "crawler",
                 frame: str = "start", params: PathFollowerParams | None = None, **kw) -> None:
        super().__init__(f"ext_topics_path_follower_{machine}", machine, **kw)
        self.driver = PathDriver(waypoints, params or make_params(vehicle), frame)

    def tick(self, dt: float) -> None:
        if self.finished.is_set():
            self.send_twist(0.0, 0.0)
            return
        if self.driver.step(self, dt):
            self.finish(self.driver.outcome)

    def on_stop(self) -> None:
        self.send_twist(0.0, 0.0)


def add_common_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--machine", required=True, help="topic namespace /<machine>/...")
    p.add_argument("--rate", type=float, default=10.0, help="control rate [Hz]")
    p.add_argument("--pose-topic", default="global_pose", choices=POSE_TOPICS)
    p.add_argument("--stale", type=float, default=0.5, help="input age limit [s]")
    p.add_argument("--use-sim-time", action="store_true",
                   help="timer on /clock (the bridge publishes it)")
    p.add_argument("--timeout", type=float, default=0.0,
                   help="give up after this many wall seconds (0 = never)")


def add_path_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--vehicle", choices=VEHICLES, help="default: file 'vehicle' or crawler")
    p.add_argument("--waypoints", help="'x,y;x,y' (overrides the file)")
    p.add_argument("--frame", choices=("start", "pose"), help="waypoint frame (default: "
                   "file 'frame' or start)")
    p.add_argument("--speed", type=float, help="cruise speed [m/s]")
    p.add_argument("--max-yaw-rate", type=float, help="[rad/s]")
    p.add_argument("--min-turn-radius", type=float, help="[m] (articulated)")
    p.add_argument("--lookahead", type=float, help="base lookahead [m]")
    p.add_argument("--goal-tolerance", type=float, help="[m]")


def path_from_args(a, cfg: dict) -> tuple[list, str, PathFollowerParams]:
    wps = a.waypoints if a.waypoints else cfg.get("waypoints")
    if wps is None:
        raise ValueError("no waypoints: give --waypoints or a file with 'waypoints'")
    frame = a.frame or cfg.get("frame", "start")
    kw = dict(cfg.get("params") or {})  # file values, then CLI overrides
    cli = {"cruise_speed": a.speed, "max_yaw_rate": a.max_yaw_rate,
               "min_turn_radius": a.min_turn_radius, "lookahead_base": a.lookahead,
               "goal_tolerance": a.goal_tolerance}
    kw.update({k: v for k, v in cli.items() if v is not None})
    vehicle = a.vehicle or cfg.get("vehicle", "crawler")
    return parse_waypoints(wps), frame, make_params(vehicle, **kw)


def run_node(node: ExtTopicsSampleNode, timeout: float, label: str) -> int:
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    node.start()
    print(f"{label}: domain={node.domain_id} machine={node.machine}", flush=True)
    waited, last = 0.0, None
    while not done.wait(0.5) and not node.finished.is_set():
        waited += 0.5
        if node.status != last:
            last = node.status
            print(f"{label}: {last}", flush=True)
        if timeout and waited >= timeout:
            node.halt("timeout")
            break
    if done.is_set():  # SIGINT / SIGTERM: no tick may finish the run after this
        node.halt("interrupted")
    node.stop()
    print(f"{label}: {node.status}", flush=True)
    return 0 if node.status == "done" else 1


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="ext_topics pure pursuit sample (ROS 2, SIM only).")
    p.add_argument("config", nargs="?", help="YAML with 'waypoints' (and optional 'frame', "
                   "'params')")
    add_common_args(p)
    add_path_args(p)
    a = p.parse_args(argv)
    try:
        cfg = load_yaml(a.config) if a.config else {}
        wps, frame, params = path_from_args(a, cfg or {})
        node = PathFollowerNode(a.machine, wps, frame=frame, params=params, rate_hz=a.rate,
                                pose_topic=a.pose_topic, stale_s=a.stale,
                                use_sim_time=a.use_sim_time)
    except DomainError as e:
        print(f"path_follower refused to start: {e}", file=sys.stderr)
        return 2
    except (ValueError, TypeError, KeyError, OSError) as e:
        print(f"path_follower: {e}", file=sys.stderr)
        return 2
    return run_node(node, a.timeout, "path_follower")


if __name__ == "__main__":
    sys.exit(main())
