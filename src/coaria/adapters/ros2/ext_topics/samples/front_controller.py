"""ext_topics sample: implement sequence -> `/<m>/front_cmd` (com3_msgs/JointCmd, SIM only).

Reads `/<m>/joint_states` (by joint name) and publishes `front_cmd` at `--rate` Hz (10 Hz by
default, as the external stack's sample state machine):

- `--mode position`: S-curve joint angle references; a step is reached when every moved joint
  is within the tolerance (0.1 rad by default).
- `--mode velocity`: rate = reference rate + kp * (reference - measured) (P control).
  The bridge must run with the matching `front_control_mode`; `JointCmd.control_type` is set
  (0 position, 1 velocity) for information only.

Machines (`--kind`): `excavator` (external joint names swing/boom/arm/bucket) and `wheel_loader`
(COARIA provisional lift/tilt). The default cycles are in coaria.control.front_sequence; a
YAML file with `steps:` replaces them. Stale or incomplete joint_states: velocity mode sends
zero rates, position mode sends nothing (the bridge keeps the last command until it expires).
A failed step (timeout) ends the run with exit code 1. These are sample conventions.
"""
from __future__ import annotations

import argparse
import sys

from coaria.control.front_sequence import (
    MACHINES,
    MODES,
    POSITION,
    VELOCITY,
    FrontCommand,
    FrontSequenceParams,
    FrontSequencer,
    make_sequencer,
    steps_from_obj,
)

from ...config import DomainError
from .node import ExtTopicsSampleNode, load_yaml
from .path_follower import add_common_args, run_node


class FrontRunner:
    """Sequencer tick shared by `FrontControllerNode` and `dig_and_drive`."""

    def __init__(self, seq: FrontSequencer) -> None:
        self.seq = seq
        self.last: FrontCommand | None = None
        self._t_last: float | None = None

    def step(self, node: ExtTopicsSampleNode) -> str | None:
        """One tick: publishes front_cmd. Returns "done" / "failed:<step>" at the end."""
        js = node.fresh_joints(self.seq.names)
        if js is None:
            if self.seq.p.mode == VELOCITY:
                node.send_front(FrontCommand(self.seq.names, (0.0,) * len(self.seq.names),
                                             VELOCITY, self.seq.phase))
            node.status = "waiting for joint_states"
            return None
        t, q = js
        if self._t_last is not None and t < self._t_last:  # machine clock went back (restart)
            self.seq.reset()
        self._t_last = t
        c = self.seq.update(t, q)
        self.last = c
        node.send_front(c)
        node.status = f"phase {c.phase}"
        if c.done or c.failed:
            return c.phase
        return None

    def stop(self, node: ExtTopicsSampleNode) -> None:
        if self.seq.p.mode == VELOCITY:
            node.send_front(FrontCommand(self.seq.names, (0.0,) * len(self.seq.names),
                                         VELOCITY, "stopped"))


class FrontControllerNode(ExtTopicsSampleNode):
    def __init__(self, machine: str, seq: FrontSequencer, **kw) -> None:
        super().__init__(f"ext_topics_front_controller_{machine}", machine, **kw)
        self.runner = FrontRunner(seq)

    def tick(self, dt: float) -> None:
        if self.finished.is_set():
            self.runner.stop(self)
            return
        end = self.runner.step(self)
        if end is not None:
            self.finish(end)

    def on_stop(self) -> None:
        self.runner.stop(self)


def add_front_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--kind", choices=sorted(MACHINES), help="default: file 'kind' or "
                   "excavator")
    p.add_argument("--mode", choices=MODES, default=POSITION)
    p.add_argument("--loops", type=int, default=1)
    p.add_argument("--tolerance", type=float, help="reach tolerance [rad] (default 0.1)")
    p.add_argument("--kp", type=float, help="velocity mode gain [1/s] (default 1.5)")
    p.add_argument("--step-timeout", type=float, help="[s] per step (default 15)")


def sequencer_from_args(a, cfg: dict) -> FrontSequencer:
    kind = a.kind or cfg.get("kind", "excavator")
    kw = {}
    for k, v in (("tolerance", a.tolerance), ("kp", a.kp), ("timeout", a.step_timeout)):
        if v is not None:
            kw[k] = v
    params = FrontSequenceParams(mode=a.mode, **kw)
    steps = steps_from_obj(cfg["steps"]) if cfg.get("steps") else None
    return make_sequencer(kind, mode=a.mode, steps=steps, loops=a.loops, params=params)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="ext_topics implement sequence sample (ROS 2, SIM "
                                "only).")
    p.add_argument("config", nargs="?", help="YAML with 'kind' and 'steps'")
    add_common_args(p)
    add_front_args(p)
    a = p.parse_args(argv)
    try:
        cfg = (load_yaml(a.config) if a.config else {}) or {}
        node = FrontControllerNode(a.machine, sequencer_from_args(a, cfg), rate_hz=a.rate,
                                   pose_topic=a.pose_topic, stale_s=a.stale,
                                   use_sim_time=a.use_sim_time)
    except DomainError as e:
        print(f"front_controller refused to start: {e}", file=sys.stderr)
        return 2
    except (ValueError, TypeError, KeyError, OSError) as e:
        print(f"front_controller: {e}", file=sys.stderr)
        return 2
    return run_node(node, a.timeout, "front_controller")


if __name__ == "__main__":
    sys.exit(main())
