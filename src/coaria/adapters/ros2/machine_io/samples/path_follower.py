"""Sample path follower node: pure pursuit -> motion intent. REPLACEABLE example.

`python -m coaria.adapters.ros2.machine_io.samples.path_follower <path.yaml> [--machine NS]
[--odom sample/odom] [--rate 20]`

Subscribes a pose estimate (default `<ns>/sample/odom` from the sample localizer; any
nav_msgs/Odometry of the user's own localization works) through safe_subscribe, runs
`coaria.control.path_following.PurePursuit` with the articulated wheel loader defaults, and
publishes `<ns>/intent/twist` (geometry_msgs/TwistStamped; linear.x m/s, angular.z rad/s,
header.stamp = the pose's stamp, simulation time). The controller node turns the intent into
the machine's RAW command. On the goal it publishes zero and reports done. An odometry stamp that
goes back in time (a reset) restarts the path. Zero intent is a sample convention.
SIM domain only.
"""
from __future__ import annotations

import argparse
import signal
import sys
import threading

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

from coaria.control.path_following import (
    PathFollowerParams,
    Pose2D,
    PurePursuit,
    parse_waypoints,
    waypoints_from_start,
    yaw_from_quaternion,
)

from ...config import DomainError
from ...tracker import NodeHost
from ..convert import time_to_ns
from ..node import INTENT_QOS
from ..safe import safe_subscribe


def load_path_file(path: str) -> dict:
    import yaml
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    if not isinstance(d, dict):
        raise TypeError(f"{path}: top level must be a mapping")
    unknown = set(d) - {"frame", "waypoints", "params"}
    if unknown:
        raise ValueError(f"{path}: unknown keys {sorted(unknown)}")
    return d


class PathFollowerNode(NodeHost):
    def __init__(self, machine: str, waypoints, *, frame: str = "start",
                 params: PathFollowerParams | None = None, odom: str = "sample/odom",
                 rate_hz: float = 20.0, env=None, install_signal_handlers: bool = False) -> None:
        super().__init__(f"coaria_sample_path_follower_{machine}", env=env,
                         install_signal_handlers=install_signal_handlers)
        if frame not in ("start", "map"):
            raise ValueError("frame must be 'start' or 'map'")
        self.machine, self.frame, self.odom = machine, frame, odom
        self.raw = parse_waypoints(waypoints)
        self.params = params or PathFollowerParams.articulated_loader()
        self.period_s = 1.0 / rate_hz
        self.pp: PurePursuit | None = None
        self.last_stamp: int | None = None
        self.last_cmd = None
        self.done = False
        self.sent = 0

    def topic(self, leaf: str) -> str:
        return leaf if leaf.startswith("/") else f"/{self.machine}/{leaf}"

    def start(self):
        node = self.start_host()
        self.pub = node.create_publisher(TwistStamped, self.topic("intent/twist"), INTENT_QOS)
        safe_subscribe(node, Odometry, self.topic(self.odom), self._on_odom, 10)
        self.spin_in_thread()
        return self

    def stop(self) -> None:
        self.stop_host()

    def _on_odom(self, m: Odometry) -> None:
        t = time_to_ns(m.header.stamp)
        if self.last_stamp is not None and t < self.last_stamp:
            self.pp, self.done = None, False  # time went back: a new episode
        if self.last_stamp is not None and t - self.last_stamp < self.period_s * 1e9 * 0.5:
            return
        self.last_stamp = t
        q = m.pose.pose.orientation
        pose = Pose2D(m.pose.pose.position.x, m.pose.pose.position.y,
                      yaw_from_quaternion(q.x, q.y, q.z, q.w))
        if self.pp is None:
            pts = waypoints_from_start(self.raw, pose) if self.frame == "start" else self.raw
            self.pp = PurePursuit(pts, self.params)
        cmd = self.pp.update(pose, self.period_s)
        self.last_cmd = cmd
        self.done = cmd.done
        out = TwistStamped()
        out.header.stamp = m.header.stamp
        out.header.frame_id = f"{self.machine}/sample/rear_axle"
        if not cmd.done:
            out.twist.linear.x, out.twist.angular.z = cmd.linear, cmd.angular
        self.pub.publish(out)
        self.sent += 1


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="COARIA sample path follower (ROS 2, SIM only)")
    p.add_argument("path", help="YAML with waypoints (examples/ros2_machine_io/l_path.yaml)")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--odom", default="sample/odom")
    p.add_argument("--rate", type=float, default=20.0)
    a = p.parse_args(argv)
    try:
        d = load_path_file(a.path)
        params = PathFollowerParams.articulated_loader(**dict(d.get("params") or {}))
        node = PathFollowerNode(a.machine, d["waypoints"], frame=d.get("frame", "start"),
                                params=params, odom=a.odom, rate_hz=a.rate)
    except (DomainError, ValueError, KeyError, TypeError, OSError) as e:
        print(f"coaria sample path follower refused to start: {e}", file=sys.stderr)
        return 2
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    node.start()
    while not done.wait(0.2):
        pass
    node.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
