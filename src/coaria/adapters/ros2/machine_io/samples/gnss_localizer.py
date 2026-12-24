"""Sample localizer node: a REPLACEABLE example of a user's own localization.

`python -m coaria.adapters.ros2.machine_io.samples.gnss_localizer --machine-io-profile <id>`

Subscribes (safe_subscribe) the suite's two GNSS antennas, the rear IMU, the articulation
encoder and the wheel speed sensor, plus `<ns>/feedback` (simulation time, epoch) and
`<ns>/machine_io/info` (refuses to work unless the bridge's profile / suite sha256 equal the
files loaded here). Mounts and the map datum come from the sensor suite file (the published
contract). Algorithm: `coaria.machine_io.samples.GnssLocalizer` (ROS-free, unit tested):
exact rear-axle pose from both antennas + articulation at each fix, IMU yaw rate and wheel
speed in between. Publishes `<ns>/sample/odom` (nav_msgs/Odometry, frame `map` = ENU at the
datum, child `<ns>/sample/rear_axle`) once per command period. It is NOT an EKF and not
tuned; replace it with your own GNSS localizer on the same sensor topics.
SIM domain only.
"""
from __future__ import annotations

import argparse
import math
import signal
import sys
import threading

from nav_msgs.msg import Odometry

from coaria.core.contracts import Observation, RobotState
from coaria.machine_io.samples import GnssLocalizer, GnssLocalizerConfig
from coaria.machines.wheel_loader_io import geometry_from_mapping

from ...config import DomainError
from ..convert import ns_to_time
from ..node import IoClientNode


class LocalizerNode(IoClientNode):
    status_leaf = "sample/localizer_status"

    def __init__(self, machine: str, profile: str, *, suite: str | None = None,
                 rear_antenna: str = "gnss_rear", front_antenna: str = "gnss_front",
                 imu: str = "imu_rear", articulation: str = "articulation_encoder",
                 speed: str = "wheel_speed", env=None,
                 install_signal_handlers: bool = False) -> None:
        super().__init__("coaria_sample_localizer", machine, profile, suite=suite,
                         sensors=(rear_antenna, front_antenna, imu, articulation, speed),
                         env=env, install_signal_handlers=install_signal_handlers)
        cfg = GnssLocalizerConfig.from_suite(self.suite, rear_antenna=rear_antenna,
                                             front_antenna=front_antenna, imu=imu,
                                             articulation_sensor=articulation,
                                             speed=f"sensor:{speed}")
        self.loc = GnssLocalizer(cfg, geometry_from_mapping(dict(self.profile.geometry)),
                                 self.profile.raw)
        self.pose = None
        self.published = 0

    def start(self):
        node = self.start_io()
        self.pub = node.create_publisher(Odometry, self.topic("sample/odom"), 10)
        self.spin_in_thread()
        return self

    def stop(self) -> None:
        self.stop_host()

    def on_epoch(self, epoch: int) -> None:
        self.loc.reset()

    def on_period(self, fb, frames) -> None:
        pose = self.loc.update(Observation(fb.stamp, RobotState(), frames, fb))
        self.pose = pose
        if pose is None:
            return
        m = Odometry()
        m.header.stamp = ns_to_time(fb.stamp.ns)
        m.header.frame_id = "map"
        m.child_frame_id = f"{self.machine}/sample/rear_axle"
        p = m.pose.pose
        p.position.x, p.position.y = pose.x, pose.y
        p.orientation.z, p.orientation.w = math.sin(pose.yaw / 2.0), math.cos(pose.yaw / 2.0)
        self.pub.publish(m)
        self.published += 1

    def status_values(self) -> dict[str, object]:
        return {"published": self.published, "localized": self.pose is not None}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="COARIA sample GNSS localizer (ROS 2, SIM only)")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--machine-io-profile", required=True)
    p.add_argument("--sensor-suite", default=None)
    a = p.parse_args(argv)
    try:
        node = LocalizerNode(a.machine, a.machine_io_profile, suite=a.sensor_suite)
    except (DomainError, ValueError, KeyError, FileNotFoundError) as e:
        print(f"coaria sample localizer refused to start: {e}", file=sys.stderr)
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
