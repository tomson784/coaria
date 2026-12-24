"""Sample implement sequence node: boom / bucket targets -> motion intent.
REPLACEABLE example.

`python -m coaria.adapters.ros2.machine_io.samples.implement_sequence <cycle.yaml>
--machine-io-profile <id>`

Reads the boom and bucket angles from the suite's joint encoders (`<ns>/sensors/joint/...`,
the sensors whose `params.joint` is boom / bucket) or, when the suite has none, from the RAW
outputs `boom_angle` / `bucket_angle` of `<ns>/feedback` (a joint-rate machine's low-level
controller reports them, e.g. wl_joint_rate_example), runs
`coaria.control.front_sequence.FrontSequencer` in velocity mode (S-curve reference + P on
the measured angles) once per command period of simulation time, and publishes
`<ns>/intent/implement` (sensor_msgs/JointState, name [boom, bucket], velocity rad/s, stamp
= simulation time). Joint limits / rates: the provisional wheel loader values of
front_sequence (lift = boom, tilt = bucket). On the end of the sequence (or a failed step) it
publishes zero rates. SIM domain only.
"""
from __future__ import annotations

import argparse
import signal
import sys
import threading

from sensor_msgs.msg import JointState

from coaria.control.front_sequence import (
    VELOCITY,
    WHEEL_LOADER_JOINTS,
    FrontSequenceParams,
    FrontSequencer,
    SequenceStep,
    steps_from_obj,
)

from ...config import DomainError
from ..convert import ns_to_time
from ..node import INTENT_QOS, IoClientNode

ALIAS = {"boom": "lift_joint", "bucket": "tilt_joint"}  # front_sequence wheel loader joints


def load_cycle(path: str) -> tuple[list[SequenceStep], int]:
    import yaml
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    if not isinstance(d, dict) or set(d) - {"steps", "loops"}:
        raise ValueError(f"{path}: expected a mapping with 'steps' (and 'loops')")
    steps = steps_from_obj(d["steps"])
    out = []
    for s in steps:
        unknown = set(s.targets) - set(ALIAS)
        if unknown:
            raise ValueError(f"step {s.name}: unknown joints {sorted(unknown)} (boom, bucket)")
        out.append(SequenceStep(s.name, {ALIAS[k]: v for k, v in s.targets.items()},
                                s.tolerance, s.dwell, s.timeout))
    return out, int(d.get("loops", 1))


class ImplementSequenceNode(IoClientNode):
    status_leaf = "sample/implement_status"

    def __init__(self, machine: str, profile: str, steps: list[SequenceStep], *,
                 loops: int = 1, suite: str | None = None, env=None,
                 install_signal_handlers: bool = False) -> None:
        from coaria.machine_io.files import load_bound
        p, s = load_bound(profile, suite)
        enc = {str(x.param("joint")): x.name for x in s.sensors
               if x.type == "joint_encoder" and x.param("joint") in ALIAS}
        raw_out = [c.name for c in p.raw.outputs]
        self.from_feedback: dict[str, int] = {}
        if set(enc) != set(ALIAS):
            if not all(f"{j}_angle" in raw_out for j in ALIAS):
                raise ValueError(f"suite {s.full_id} has no boom / bucket encoder (found "
                                 f"{enc}) and the RAW outputs of {p.schema_id} have no "
                                 "boom_angle / bucket_angle")
            enc = {}
            self.from_feedback = {j: raw_out.index(f"{j}_angle") for j in ALIAS}
        super().__init__("coaria_sample_implement", machine, profile, suite=suite,
                         sensors=tuple(enc.values()), env=env,
                         install_signal_handlers=install_signal_handlers)
        self.encoders = enc
        self.seq = FrontSequencer(WHEEL_LOADER_JOINTS, steps,
                                  FrontSequenceParams(mode=VELOCITY), loops=loops)
        self.last = None
        self.sent = 0

    def start(self):
        node = self.start_io()
        self.pub = node.create_publisher(JointState, self.topic("intent/implement"), INTENT_QOS)
        self.spin_in_thread()
        return self

    def stop(self) -> None:
        self.stop_host()

    def on_epoch(self, epoch: int) -> None:
        self.seq.reset()

    def on_period(self, fb, frames) -> None:
        if self.from_feedback:
            q = {ALIAS[j]: fb.values[i] for j, i in self.from_feedback.items()}
        else:
            with self.lock:
                q = {ALIAS[j]: self.latest[n].payload[0] for j, n in self.encoders.items()
                     if n in self.latest}
        if len(q) != len(ALIAS):
            return  # no encoder value yet
        cmd = self.seq.update(fb.stamp.ns / 1e9, q)
        self.last = cmd
        rates = cmd.as_dict()
        m = JointState()
        m.header.stamp = ns_to_time(fb.stamp.ns)
        m.name = list(ALIAS)
        m.velocity = [float(rates[ALIAS[j]]) for j in ALIAS]
        self.pub.publish(m)
        self.sent += 1

    def status_values(self) -> dict[str, object]:
        return {"phase": self.last.phase if self.last else "", "sent": self.sent}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="COARIA sample implement sequence (ROS 2, SIM only)")
    p.add_argument("cycle", help="YAML (examples/ros2_machine_io/implement_cycle.yaml)")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--machine-io-profile", required=True)
    p.add_argument("--sensor-suite", default=None)
    a = p.parse_args(argv)
    try:
        steps, loops = load_cycle(a.cycle)
        node = ImplementSequenceNode(a.machine, a.machine_io_profile, steps, loops=loops,
                                     suite=a.sensor_suite)
    except (DomainError, ValueError, KeyError, OSError) as e:
        print(f"coaria sample implement sequence refused to start: {e}", file=sys.stderr)
        return 2
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    node.start()
    while not done.wait(0.2):
        if node.last is not None and (node.last.done or node.last.failed):
            break
    node.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
