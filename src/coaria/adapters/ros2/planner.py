"""Rule-based planner node (roadmap M4): runs a target-level policy on the ROS 2 side.

Subscribes to `/<machine>/feedback`, builds an Observation from the machine feedback only
(`observation_from_feedback`; no ground truth), runs a rule-based policy (`dig` =
`WheelLoaderDigPolicy`, `raise_lower` = `RaiseLowerPolicy`, `truck_loading` = the sample
loading cycle of `coaria.policies.truck_loading_site` for the bridge scenario "truck_loading";
its loader geometry comes from the locally resolved machine description, prior machine data) every `period_ns` of simulation
time and publishes the target on `/<machine>/target` (schema `wheel_loader_target/0.1`) for
`coaria.adapters.ros2.tracker`.

Each target keeps the policy's stamp and sequence; its expiry is extended to at least
`target_valid_ns` after the stamp so that it survives the extra ROS hop to the tracker (the
policies assume an in-process consumer and set one control period). The tracker holds the
machine when targets stop (expired: speed 0 with brake, joints held; a simulation convention).
Simulation only.
"""
from __future__ import annotations

import argparse
import signal
import sys
import threading
from typing import Self

from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg

from coaria.control import action_to_target_command, observation_from_feedback
from coaria.core.contracts import Action

from .bridge import FEEDBACK_QOS
from .config import DomainError
from .mapping import command_to_msg, msg_to_feedback
from .tracker import (
    POLICIES,
    TARGET_QOS,
    NodeHost,
    add_truck_loading_args,
    make_policy,
    truck_loading_options,
)


class PlannerNode(NodeHost):
    def __init__(self, machine: str = "wheel_loader", *, policy: str = "dig",
                 period_ns: int = 20_000_000, target_valid_ns: int = 200_000_000, env=None,
                 install_signal_handlers: bool = False,
                 policy_options: dict | None = None) -> None:
        super().__init__(f"coaria_planner_{machine}", env=env,
                         install_signal_handlers=install_signal_handlers)
        if period_ns <= 0 or target_valid_ns <= 0:
            raise ValueError("period_ns and target_valid_ns must be positive")
        self.machine = machine
        self.period_ns, self.target_valid_ns = period_ns, target_valid_ns
        self.policy = make_policy(policy, period_ns, **(policy_options or {}))
        self._clock: tuple | None = None
        self._next_ns: int | None = None
        self.targets_sent = 0

    def topic(self, leaf: str) -> str:
        return f"/{self.machine}/{leaf}"

    def start(self) -> PlannerNode:
        node = self.start_host()
        self._pub = node.create_publisher(MachineCommandMsg, self.topic("target"), TARGET_QOS)
        node.create_subscription(MachineFeedbackMsg, self.topic("feedback"), self._on_feedback,
                                 FEEDBACK_QOS)
        self.spin_in_thread()
        return self

    def stop(self) -> None:
        self.stop_host()

    def __enter__(self) -> Self:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    @property
    def phase(self) -> str:
        return self.policy.phase

    def _on_feedback(self, msg: MachineFeedbackMsg) -> None:
        try:
            fb = msg_to_feedback(msg)
        except ValueError:
            return
        clock = (fb.stamp.domain, fb.stamp.epoch)
        if clock != self._clock:
            if self._clock is not None:
                self.policy.reset()  # new episode
            self._clock, self._next_ns = clock, None
        if self._next_ns is not None and fb.stamp.ns < self._next_ns:
            return
        self._next_ns = fb.stamp.ns + self.period_ns
        a = self.policy.act(observation_from_feedback(fb))
        a = Action(a.stamp, max(a.valid_until_ns, a.stamp.ns + self.target_valid_ns),
                   a.sequence, *a.values)
        self._pub.publish(command_to_msg(action_to_target_command(a), frame_id=self.machine))
        self.targets_sent += 1


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="COARIA rule-based planner node (ROS 2, SIM only).")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--policy", default="dig", choices=list(POLICIES))
    p.add_argument("--period-ns", type=int, default=20_000_000)
    p.add_argument("--target-valid-ns", type=int, default=200_000_000)
    add_truck_loading_args(p)
    a = p.parse_args(argv)
    try:
        node = PlannerNode(a.machine, policy=a.policy, period_ns=a.period_ns,
                           target_valid_ns=a.target_valid_ns,
                           policy_options=truck_loading_options(a))
    except (DomainError, ValueError) as e:
        print(f"coaria planner refused to start: {e}", file=sys.stderr)
        return 2
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    node.start()
    print(f"coaria planner: domain={node.domain_id} policy={a.policy}", flush=True)
    last = None
    while not done.wait(0.1):
        if node.phase != last:
            last = node.phase
            print(f"coaria planner: phase {last}", flush=True)
        if last == "done":
            break
    node.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
