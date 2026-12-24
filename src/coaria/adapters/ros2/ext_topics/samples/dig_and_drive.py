"""ext_topics sample: drive along a path to the pile, then run the implement sequence (SIM only).

Phases: `drive` (pure pursuit -> `cmd_vel`) -> `front` (sequence -> `front_cmd`, zero
`cmd_vel` kept fresh) -> optional `return` (the path reversed) -> `done`. Uses only external
topics (`global_pose` or `odom_pose`, `joint_states`); see `path_follower` and
`front_controller` for the parts. Configuration file (examples/ros2_ext_topics/*dig_and_drive*.yaml):

    vehicle: crawler | articulated
    kind: excavator | wheel_loader
    frame: start | pose
    waypoints: [[x, y], ...]
    return: true | false
    steps: [...]  # optional, default cycle of `kind`
    params: {...}  # optional PathFollowerParams fields

Zero velocity / holding are sample conventions.
"""
from __future__ import annotations

import argparse
import sys

from ...config import DomainError
from .front_controller import FrontRunner, add_front_args, sequencer_from_args
from .node import ExtTopicsSampleNode, load_yaml
from .path_follower import (
    DONE_OUTSIDE,
    PathDriver,
    add_common_args,
    add_path_args,
    path_from_args,
    run_node,
)


class DigAndDriveNode(ExtTopicsSampleNode):
    def __init__(self, machine: str, driver: PathDriver, runner: FrontRunner, *,
                 return_driver: PathDriver | None = None, **kw) -> None:
        super().__init__(f"ext_topics_dig_and_drive_{machine}", machine, **kw)
        self.driver, self.runner, self.return_driver = driver, runner, return_driver
        self.phase = "drive"
        self.phase_log: list[str] = ["drive"]

    def _goto(self, phase: str) -> None:
        self.phase = phase
        self.phase_log.append(phase)

    def tick(self, dt: float) -> None:
        if self.finished.is_set():
            self.send_twist(0.0, 0.0)
            self.runner.stop(self)
            return
        if self.phase == "drive":
            if self.driver.step(self, dt):
                self.send_twist(0.0, 0.0)
                self._goto("front")
        elif self.phase == "front":
            self.send_twist(0.0, 0.0)
            end = self.runner.step(self)
            if end == "done":
                if self.return_driver is not None:
                    self._goto("return")
                else:
                    self._goto("done")
                    self.finish(self._outcome())
            elif end is not None:
                self._goto(end)
                self.finish(end)
        elif self.phase == "return" and self.return_driver.step(self, dt):
            self.send_twist(0.0, 0.0)
            self._goto("done")
            self.finish(self._outcome())
        if not self.finished.is_set():
            self.status = f"{self.phase}: {self.status}"

    def _outcome(self) -> str:
        """"done", or DONE_OUTSIDE when a drive ended outside its goal tolerance."""
        drivers = (self.driver, self.return_driver)
        return DONE_OUTSIDE if any(d is not None and d.outcome == DONE_OUTSIDE
                                   for d in drivers) else "done"

    def on_stop(self) -> None:
        self.send_twist(0.0, 0.0)
        self.runner.stop(self)


def build(a, cfg: dict) -> DigAndDriveNode:
    wps, frame, params = path_from_args(a, cfg)
    driver = PathDriver(wps, params, frame)
    back = None
    if cfg.get("return", False) or a.return_:
        # the return path is given in the frame of the pose topic, resolved from the outward
        # path once that one is known (start frame) -> built lazily below
        back = _ReturnDriver(driver, params)
    return DigAndDriveNode(a.machine, driver, FrontRunner(sequencer_from_args(a, cfg)),
                           return_driver=back, rate_hz=a.rate, pose_topic=a.pose_topic,
                           stale_s=a.stale, use_sim_time=a.use_sim_time)


class _ReturnDriver(PathDriver):
    """The outward path reversed (in the pose frame; the crawler turns in place first, the
    articulated loader drives a loop limited by its turning radius)."""

    def __init__(self, outward: PathDriver, params) -> None:
        super().__init__(outward.raw, params, "pose")
        self.outward = outward

    def step(self, node, dt):
        if self.pp is None and self.outward.pp is not None:
            self.raw = list(reversed(self.outward.pp.path.points))
        return super().step(node, dt)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="ext_topics drive-then-dig sample (ROS 2, SIM only).")
    p.add_argument("config", nargs="?", help="YAML (see module doc)")
    add_common_args(p)
    add_path_args(p)
    add_front_args(p)
    p.add_argument("--return", dest="return_", action="store_true",
                   help="drive the path back after the sequence")
    a = p.parse_args(argv)
    try:
        cfg = (load_yaml(a.config) if a.config else {}) or {}
        node = build(a, cfg)
    except DomainError as e:
        print(f"dig_and_drive refused to start: {e}", file=sys.stderr)
        return 2
    except (ValueError, TypeError, KeyError, OSError) as e:
        print(f"dig_and_drive: {e}", file=sys.stderr)
        return 2
    return run_node(node, a.timeout, "dig_and_drive")


if __name__ == "__main__":
    sys.exit(main())
