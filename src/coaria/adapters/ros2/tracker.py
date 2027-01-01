"""Target tracking node (ROS 2 side of the target tracking layer, roadmap M4).

Turns target-level `Action`s (target speed, articulation angle, boom / bucket rates) into
`wheel_loader/0.1` machine commands with `coaria.control.TargetTracker`, using only the
machine feedback published by the SIM bridge (no ground truth).

Topics (namespace `/<machine>`):
- `feedback` (coaria_msgs/MachineFeedback, subscribed; the bridge's output)
- `target` (coaria_msgs/MachineCommand with schema `wheel_loader_target/0.1`, subscribed):
  the same header rules as commands (stamp, epoch, sequence, exclusive expiry). It reuses the
  generic schema-tagged message on purpose; a dedicated message type is a
  item to agree with the real-machine integrator.
- `command` (coaria_msgs/MachineCommand, published to the bridge)

Target sources:
- `topic`: targets from another node (e.g. `coaria.adapters.ros2.planner`).
- an in-process rule-based policy (`dig`, `raise_lower`, `truck_loading`): the policy runs on
  an Observation built from the feedback (`observation_from_feedback`). `truck_loading` is the
  sample loading cycle of `coaria.policies.truck_loading_site` for the bridge scenario
  "truck_loading" (options `model`, `truck`, `passes`, `motion`; prior machine / layout data
  only, the truck is static: `truck_ready` stays True).

Drive modes:
- `realtime`: every `period_ns` of simulation time (judged from feedback stamps) a command is
  computed in the feedback callback and published. Never blocks.
- `lockstep`: the node drives a lockstep bridge through its `step` service, carrying each
  command in the request (atomic with the step; no topic race). Requires an in-process policy
  (a topic source would make the result depend on message timing). Deterministic: the same
  inputs give the same commands as the direct (ROS-free) path.

Simulation only (same SIM domain check as the bridge).
"""
from __future__ import annotations

import argparse
import signal
import sys
import threading
import time
from collections.abc import Callable
from typing import Self

import rclpy
from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
from coaria_msgs.srv import Step
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from coaria.cli_compat import add_renamed_option, check_renamed
from coaria.control import (
    TARGET_SCHEMA,
    RaiseLowerPolicy,
    TargetTracker,
    observation_from_feedback,
    target_command_to_action,
)
from coaria.core.contracts import Action
from coaria.core.machine import MachineFeedback
from coaria.core.naming import LEGACY_MOTION

from .config import DomainError, check_sim_domain
from .first_call import wait_step_answers
from .mapping import command_to_msg, msg_to_command, msg_to_feedback
from .qos import FEEDBACK_QOS, REALTIME_COMMAND_QOS

TARGET_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                        reliability=ReliabilityPolicy.RELIABLE)
POLICIES = ("dig", "raise_lower", "truck_loading")
# options of the truck_loading policy (CLI --model, --truck, --passes, --motion)
TRUCK_LOADING_OPTIONS = ("model", "truck", "passes", "motion")
LEGACY_TRUCK_LOADING_OPTIONS = ("dynamics",)  # old name of "motion"
MAX_STEP_FAILURES_IN_ROW = 100  # lockstep: stop instead of retrying a rejected step forever
STEP_TIMEOUT_S = 10.0


def make_policy(name: str, period_ns: int, **site):
    """`site`: options of the truck_loading policy (`TRUCK_LOADING_OPTIONS`); refused by the
    other policies."""
    if site and name != "truck_loading":
        raise ValueError(f"policy {name!r} takes no options (got {sorted(site)}); "
                         f"{TRUCK_LOADING_OPTIONS} are for truck_loading")
    if name == "truck_loading":
        unknown = set(site) - set(TRUCK_LOADING_OPTIONS) - set(LEGACY_TRUCK_LOADING_OPTIONS)
        if unknown:
            raise ValueError(f"unknown truck_loading options {sorted(unknown)}")
        from coaria.policies.truck_loading_site import make_loading_policy
        return make_loading_policy(period_ns, **site)
    if name == "dig":
        from coaria.policies.wheel_loader_dig import WheelLoaderDigPolicy
        return WheelLoaderDigPolicy(period_ns)
    if name == "raise_lower":
        return RaiseLowerPolicy(period_ns)
    raise ValueError(f"unknown policy {name!r} (choose from {POLICIES})")


class NodeHost:
    """One rclpy Context, one node and a single-threaded executor thread (SIM domain only)."""

    def __init__(self, name: str, *, env=None, install_signal_handlers: bool = False) -> None:
        self.domain_id = check_sim_domain(env)  # raises DomainError before touching ROS
        self._name = name
        self._signals = install_signal_handlers
        self.context: Context | None = None
        self.node: Node | None = None

    def start_host(self) -> Node:
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain_id,
                   signal_handler_options=(SignalHandlerOptions.ALL if self._signals
                                           else SignalHandlerOptions.NO))
        self.node = Node(self._name, context=self.context)
        return self.node

    def spin_in_thread(self) -> None:
        self.make_executor()
        self._spin = threading.Thread(target=self._spin_loop, name=f"{self._name}-executor",
                                      daemon=True)
        self._spin.start()

    def make_executor(self) -> None:
        """The executor without a spin thread (the caller spins it in its own thread)."""
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self._spin: threading.Thread | None = None

    def _spin_loop(self) -> None:
        try:
            self.executor.spin()
        except Exception:  # context shut down while spinning
            if self.context is not None and self.context.ok():
                raise

    def stop_host(self) -> None:
        if self.context is None:
            return
        self.executor.shutdown(timeout_sec=2.0)
        if self._spin is not None:
            self._spin.join(timeout=5.0)
        self.node.destroy_node()
        if self.context.ok():
            rclpy.shutdown(context=self.context)
        self.context = None


class TrackerNode(NodeHost):
    def __init__(self, machine: str = "wheel_loader", *, source: str = "topic",
                 drive: str = "realtime", period_ns: int = 20_000_000,
                 tick_ns: int = 10_000_000, tracker: TargetTracker | None = None, env=None,
                 install_signal_handlers: bool = False,
                 policy_options: dict | None = None) -> None:
        super().__init__(f"coaria_tracker_{machine}", env=env,
                         install_signal_handlers=install_signal_handlers)
        if drive not in ("realtime", "lockstep"):
            raise ValueError("drive must be 'realtime' or 'lockstep'")
        if drive == "lockstep" and source == "topic":
            raise ValueError("lockstep drive needs an in-process policy (source "
                             f"{'|'.join(POLICIES)})")
        if period_ns <= 0 or period_ns % tick_ns:
            raise ValueError("period_ns must be a positive multiple of tick_ns")
        self.machine, self.source, self.drive = machine, source, drive
        self.period_ns, self.tick_ns = period_ns, tick_ns
        self.tracker = tracker or TargetTracker()
        if source == "topic" and policy_options:
            raise ValueError("policy_options need an in-process policy")
        self.policy = None if source == "topic" else make_policy(source, period_ns,
                                                                 **(policy_options or {}))
        self._lock = threading.Lock()
        self._target: Action | None = None
        self._next_ns: int | None = None
        self._clock: tuple | None = None
        self.feedback: MachineFeedback | None = None  # latest
        self.last_reject_reason = ""
        self.lockstep_error = ""  # why the lockstep loop gave up
        self.targets_received = self.targets_rejected = self.commands_sent = 0
        self.steps = 0
        self.step_failures = 0
        self._stop = threading.Event()
        self._loop: threading.Thread | None = None
        self.on_command: Callable | None = None  # hook (cmd, feedback) for tests / logging

    def topic(self, leaf: str) -> str:
        return f"/{self.machine}/{leaf}"

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> TrackerNode:
        node = self.start_host()
        self._cmd_pub = node.create_publisher(MachineCommandMsg, self.topic("command"),
                                              REALTIME_COMMAND_QOS)
        node.create_subscription(MachineFeedbackMsg, self.topic("feedback"), self._on_feedback,
                                 FEEDBACK_QOS)
        if self.source == "topic":
            node.create_subscription(MachineCommandMsg, self.topic("target"), self._on_target,
                                     TARGET_QOS)
        if self.drive == "lockstep":
            self._step_cli = node.create_client(Step, self.topic("step"))
            # lockstep: no executor thread. The lockstep thread spins the executor itself while
            # it waits for each step response (spin_until_future_complete): the response wakes
            # that thread directly, without a hand-over from an executor thread.
            self.make_executor()
        else:
            self.spin_in_thread()
        if self.drive == "lockstep":
            self._loop = threading.Thread(target=self._lockstep_loop, name="tracker-lockstep",
                                          daemon=True)
            self._loop.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._loop is not None:
            self._loop.join(timeout=10.0)
        self.stop_host()

    def __enter__(self) -> Self:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    @property
    def done(self) -> bool:
        return self.policy is not None and getattr(self.policy, "phase", "") == "done"

    # ------------------------------------------------------------------ inputs
    def _on_target(self, msg: MachineCommandMsg) -> None:
        try:
            action = target_command_to_action(msg_to_command(msg, {TARGET_SCHEMA.id: TARGET_SCHEMA}))
        except (ValueError, KeyError) as e:
            with self._lock:
                self.targets_rejected += 1
                self.last_reject_reason = f"target seq {msg.sequence}: {e}"
            return
        with self._lock:
            self.targets_received += 1
            if self._target is not None and action.sequence <= self._target.sequence \
                    and action.stamp.same_clock(self._target.stamp):
                self.targets_rejected += 1
                self.last_reject_reason = f"target seq {action.sequence}: sequence must increase"
                return
            self._target = action

    def _target_for(self, fb: MachineFeedback) -> Action | None:
        if self.policy is not None:
            return self.policy.act(observation_from_feedback(fb))
        with self._lock:
            return self._target

    def _compute(self, fb: MachineFeedback):
        clock = (fb.stamp.domain, fb.stamp.epoch)
        if clock != self._clock:  # first feedback or new episode (restart the policy)
            if self._clock is not None and self.policy is not None:
                self.policy.reset()
            self._clock = clock
            self._next_ns = None
        cmd = self.tracker.command(fb, self._target_for(fb))
        self.commands_sent += 1
        if self.on_command is not None:
            self.on_command(cmd, fb)
        return cmd

    # ------------------------------------------------------------------ realtime
    def _on_feedback(self, msg: MachineFeedbackMsg) -> None:
        try:
            fb = msg_to_feedback(msg)
        except ValueError:
            return
        self.feedback = fb
        if self.drive != "realtime":
            return
        clock = (fb.stamp.domain, fb.stamp.epoch)
        if (clock == self._clock and self._next_ns is not None
                and fb.stamp.ns < self._next_ns):
            return
        cmd = self._compute(fb)
        self._next_ns = fb.stamp.ns + self.period_ns
        self._cmd_pub.publish(command_to_msg(cmd, frame_id=self.machine))

    # ------------------------------------------------------------------ lockstep
    def _give_up(self, why: str) -> None:
        if not self._stop.is_set():
            self.lockstep_error = why
            self.node.get_logger().error(f"lockstep: {why}, stopping")

    def _call_step(self, req: Step.Request) -> Step.Response | None:
        # This thread spins the executor until the response arrives (other callbacks, e.g. the
        # feedback subscription, run here too). The stop flag and the timeout are checked every
        # 50 ms, so a stop request takes effect within about 50 ms.
        fut = self._step_cli.call_async(req)
        end = time.monotonic() + STEP_TIMEOUT_S
        while not fut.done():
            if self._stop.is_set() or time.monotonic() > end:
                return None
            self.executor.spin_until_future_complete(fut, timeout_sec=0.05)
        return fut.result()

    def _lockstep_loop(self) -> None:
        # This thread is the only one that spins the executor in lockstep. After the step loop
        # ends (policy done, failures, timeout) it keeps spinning until stop(), so the feedback
        # and target subscriptions stay served as with an executor thread. A context shut down
        # from outside (signal handlers) ends the thread quietly, as _spin_loop does.
        try:
            self._lockstep_steps()
            while not self._stop.is_set():
                self.executor.spin_once(timeout_sec=0.05)
        except Exception:
            if self.context is not None and self.context.ok() and not self._stop.is_set():
                raise

    def _lockstep_steps(self) -> None:
        while not self._step_cli.wait_for_service(timeout_sec=0.5):
            if self._stop.is_set():
                return
        if not wait_step_answers(
                self._step_cli, lambda fut, s: self.executor.spin_until_future_complete(
                    fut, timeout_sec=s), STEP_TIMEOUT_S, self._stop.is_set):
            self._give_up(f"no answer from the step service within {STEP_TIMEOUT_S:g} s")
            return
        while self.feedback is None:  # the bridge's initial (transient-local) feedback
            if self._stop.is_set():
                return
            self.executor.spin_once(timeout_sec=0.01)
        fb = self.feedback
        ticks = self.period_ns // self.tick_ns
        failures_in_row = 0
        while not self._stop.is_set() and not self.done:
            cmd = self._compute(fb)
            req = Step.Request(ticks=ticks, with_command=True,
                               command=command_to_msg(cmd, frame_id=self.machine))
            res = self._call_step(req)
            if res is None:
                self._give_up(f"step not answered within {STEP_TIMEOUT_S:g} s")
                return
            self.steps += 1
            if not res.success:
                self.step_failures += 1
                self.last_reject_reason = res.message
                failures_in_row += 1
                if failures_in_row >= MAX_STEP_FAILURES_IN_ROW:  # give up rather than spin
                    self._give_up(f"{failures_in_row} step failures in a row ({res.message})")
                    return
            else:
                failures_in_row = 0
            fb = msg_to_feedback(res.feedback)
            self.feedback = fb


def add_truck_loading_args(p: argparse.ArgumentParser) -> None:
    g = p.add_argument_group("truck_loading policy (bridge --scenario truck_loading)")
    g.add_argument("--model", default=None,
                   help="wheel loader description for the loader geometry (default cad_wl; "
                        "match the bridge's --model)")
    g.add_argument("--truck", default=None, choices=["cad_truck"],
                   help="truck spec (default cad_truck; match the bridge's --truck)")
    g.add_argument("--passes", type=int, default=None, help="loading passes (default 2)")
    add_renamed_option(g, "--motion", "--dynamics", LEGACY_MOTION, default=None,
                       choices=["dynamic"],
                       help="dead-reckoning yaw-rate scale of the policy (0.94). Dynamic only: "
                            "the bridge's wheel loader is always dynamic (the factory's "
                            "kinematic setting is for the direct path)")


def truck_loading_options(a: argparse.Namespace) -> dict:
    """The truck_loading options given on the command line (refused by other policies)."""
    return {k: getattr(a, k) for k in TRUCK_LOADING_OPTIONS if getattr(a, k) is not None}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="COARIA target tracking node (ROS 2, SIM only).")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--source", default="topic", choices=["topic", *POLICIES])
    p.add_argument("--drive", default="realtime", choices=["realtime", "lockstep"])
    p.add_argument("--period-ns", type=int, default=20_000_000)
    p.add_argument("--tick-ns", type=int, default=10_000_000, help="bridge physics tick")
    add_truck_loading_args(p)
    a = p.parse_args(argv)
    check_renamed(p, a)
    try:
        node = TrackerNode(a.machine, source=a.source, drive=a.drive, period_ns=a.period_ns,
                           tick_ns=a.tick_ns, policy_options=truck_loading_options(a))
    except (DomainError, ValueError) as e:
        print(f"coaria tracker refused to start: {e}", file=sys.stderr)
        return 2
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    node.start()
    print(f"coaria tracker: domain={node.domain_id} source={a.source} drive={a.drive}",
          flush=True)
    while not done.wait(0.1):
        if node.done:
            break
    node.stop()
    print(f"coaria tracker: commands={node.commands_sent} targets={node.targets_received} "
          f"rejected_targets={node.targets_rejected}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
