"""Controller node: motion intent -> the machine's RAW command, over ROS 2.

`python -m coaria.adapters.ros2.machine_io.controller_node --machine-io-profile <id|yaml>
[--machine wheel_loader] [--drive realtime|lockstep] [--expect-sha HEX] [--steps N]`

Inputs (namespace `/<machine>`; all through safe_subscribe, never the evaluation namespace):
- `intent` (coaria_msgs/MachineCommand, schema `wheel_loader_intent/0.1`): strict intent with
  stamp / epoch / sequence / expiry. Used while valid; otherwise the convenience entries:
- `intent/twist` (geometry_msgs/TwistStamped): linear.x m/s, angular.z rad/s (rear body);
- `intent/implement` (sensor_msgs/JointState): boom / bucket rate (velocity) or angle
  (position, P to a rate on the angle measured by the joint encoder);
- `feedback` (RAW outputs), the sensors named in the profile's `controller.feedback`, and
  `machine_io/info` (the node publishes nothing until the bridge's profile / suite sha256
  equal its own files).
Outputs: `command` (RAW `MachineCommand`), `controller_status` (DiagnosticStatus: source
counts intent / hold / fallback, saturation, intent rejections, contract state). During
contract 0.4.x the identical status also goes to the deprecated `encoder_status` (the node was
the "encoder node", `coaria_encoder`, before contract 0.4.0; `encoder_node` is a shim module).

Drives:
- realtime: one command per command period of simulation time (feedback stamps).
- lockstep: the node steps a lockstep bridge (`step` service, RAW command in the request,
  ticks = one command period), then waits for the step's `machine_io/sensor_sync` and all the
  sensor messages it announces (per-step differences against the latched marker seen before
  the step, so a client joining a bridge that has stepped already works too). A failed step
  or a crashed loop is reported in `controller_status` (`lockstep_error`). With the same inputs it emits the same RAW sequence as the
  direct path (`coaria.machine_io.episode`). Intents from topics are taken as they are at
  each step (deterministic only if they do not change during the run).

SIMULATION ONLY: the node refuses to start outside the SIM ROS domain (check_sim_domain).
The hold / fallback outputs are controller conventions.
"""
from __future__ import annotations

import argparse
import signal
import sys
import threading
import time
from collections.abc import Callable
from typing import Self

from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.srv import Step
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState

from coaria.core.contracts import Stamp
from coaria.core.machine import MachineCommand, MachineFeedback
from coaria.machine_io.controllers import make_controller
from coaria.machine_io.intent_book import IntentBook

from ..config import DomainError
from ..first_call import wait_step_answers
from ..mapping import command_to_msg, msg_to_command, msg_to_feedback
from ..qos import LOCKSTEP_COMMAND_QOS, MAX_IO_STEP_TICKS, REALTIME_COMMAND_QOS, SYNC_QOS
from . import convert
from .node import INTENT_QOS, IoClientNode
from .safe import safe_subscribe

MAX_STEP_FAILURES_IN_ROW = 100
STEP_TIMEOUT_S = 30.0


class ControllerNode(IoClientNode):
    status_leaf = "controller_status"
    legacy_status_leaves = ("encoder_status",)  # deprecated topic (0.4.x)

    def __init__(self, machine: str, profile: str, *, suite: str | None = None,
                 drive: str = "realtime", expect_sha: str = "", steps: int = 0, env=None,
                 install_signal_handlers: bool = False) -> None:
        from coaria.machine_io.files import load_bound
        p, s = load_bound(profile, suite)
        sensors = tuple(ref for kind, ref in p.controller.sources().values() if kind == "sensor")
        # implement position entries need the measured boom / bucket angles
        joints = {"boom", "bucket"}
        sensors += tuple(x.name for x in s.sensors if x.type == "joint_encoder"
                         and x.param("joint") in joints and x.name not in sensors)
        super().__init__("coaria_controller", machine, profile, suite=suite, sensors=sensors,
                         expect_sha=expect_sha, env=env,
                         install_signal_handlers=install_signal_handlers)
        if drive not in ("realtime", "lockstep"):
            raise ValueError("drive must be 'realtime' or 'lockstep'")
        self.drive, self.max_steps = drive, steps
        self.controller = make_controller(self.profile, self.suite)
        self.state = self.controller.init()
        self.book = IntentBook(self.profile.intent_timing, self.profile.intent)
        self._intent: MachineCommand | None = None
        self._intent_seq = -1
        self._book_seq = -1
        self.intent_rejected = 0
        self.commands_sent = 0
        self.steps = 0
        self.step_failures = 0
        self.lockstep_error = ""
        self.last_info = None
        self.last_reject_reason = ""
        self._sync = None
        self._stop = threading.Event()
        self._loop: threading.Thread | None = None
        self.on_command: Callable | None = None  # hook (raw, info, fb) for tests / logging

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> Self:
        node = self.start_io()
        qos = LOCKSTEP_COMMAND_QOS if self.drive == "lockstep" else REALTIME_COMMAND_QOS
        self.cmd_pub = node.create_publisher(MachineCommandMsg, self.topic("command"), qos)
        safe_subscribe(node, MachineCommandMsg, self.topic("intent"), self._on_intent,
                       INTENT_QOS)
        safe_subscribe(node, TwistStamped, self.topic("intent/twist"), self._on_twist,
                       INTENT_QOS)
        safe_subscribe(node, JointState, self.topic("intent/implement"), self._on_implement,
                       INTENT_QOS)
        if self.drive == "lockstep":
            from coaria_io_msgs.msg import SensorSync
            safe_subscribe(node, SensorSync, self.topic("machine_io/sensor_sync"),
                           self._on_sync, SYNC_QOS)
            self._step_cli = node.create_client(Step, self.topic("step"))
            self.make_executor()
            self._loop = threading.Thread(target=self._lockstep_loop, name="controller-lockstep",
                                          daemon=True)
            self._loop.start()
        else:
            self.spin_in_thread()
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

    def on_epoch(self, epoch: int) -> None:
        self.book.clear()  # entries of the previous episode are void
        with self.lock:
            self._intent = None
            self._intent_seq = -1
            self._book_seq = -1

    # ------------------------------------------------------------------ intents
    def _now_ns(self) -> int:
        fb = self.feedback
        return fb.stamp.ns if fb is not None else 0

    def _on_intent(self, msg: MachineCommandMsg) -> None:
        try:
            cmd = msg_to_command(msg, {self.profile.intent.id: self.profile.intent})
            if cmd.sequence <= self._intent_seq:
                raise ValueError("intent sequence must increase")
        except (ValueError, KeyError) as e:
            with self.lock:
                self.intent_rejected += 1
                self.last_reject_reason = f"intent seq {msg.sequence}: {e}"
            return
        with self.lock:
            self._intent, self._intent_seq = cmd, cmd.sequence

    def _on_twist(self, msg: TwistStamped) -> None:
        with self.lock:
            convert.twist_to_intent(msg, self._now_ns(), self.book)

    def _on_implement(self, msg: JointState) -> None:
        with self.lock:
            q = {str(self.sensor_specs[n].param("joint")): f.payload[0]
                 for n, f in self.latest.items()
                 if self.sensor_specs[n].type == "joint_encoder"}
            convert.joint_state_to_implement(msg, self._now_ns(), self.book, q)

    def intent_at(self, now: Stamp) -> MachineCommand | None:
        with self.lock:
            cmd = self._intent
            if cmd is not None and cmd.valid_at(now):
                return cmd
            self._book_seq += 1
            return self.book.resolve(now, self._book_seq)

    # ------------------------------------------------------------------ encoding
    def _encode(self, fb: MachineFeedback, frames) -> MachineCommand:
        intent = self.intent_at(fb.stamp)
        self.state, raw, info = self.controller.encode(self.state, intent, fb, frames, fb.stamp)
        self.last_info = info
        self.commands_sent += 1
        if self.on_command is not None:
            self.on_command(raw, info, fb)
        return raw

    def on_period(self, fb: MachineFeedback, frames) -> None:  # realtime
        if self.drive != "realtime":
            return
        raw = self._encode(fb, frames)
        self.cmd_pub.publish(command_to_msg(raw, frame_id=self.machine))

    def on_feedback(self, fb: MachineFeedback) -> None:
        if self.drive == "realtime":
            super().on_feedback(fb)

    # ------------------------------------------------------------------ lockstep
    def _on_sync(self, m) -> None:
        with self.lock:
            self._sync = (int(m.stamp_ns), int(m.epoch), dict(zip(m.sensor_names, m.published,
                                                                  strict=True)))

    def _spin_until(self, pred, timeout_s: float) -> bool:
        end = time.monotonic() + timeout_s
        while not pred():
            if self._stop.is_set() or time.monotonic() > end:
                return False
            self.executor.spin_once(timeout_sec=0.01)
        return True

    def _baseline(self):
        """Counts before a step: the latest sync marker (latched, so also for a client that
        joined a bridge that had stepped already) and the messages received so far."""
        with self.lock:
            return self._sync, dict(self.received)

    def _sensors_complete(self, stamp_ns: int, epoch: int, base=None) -> bool:
        """All sensor messages of the step received: per sensor, the messages received since
        `base` >= the messages the bridge published since `base` (differences, not totals)."""
        with self.lock:
            s = self._sync
            if s is None or s[0] < stamp_ns or s[1] != epoch:
                return False
            bs, br = base if base is not None else (None, {})
            if bs is None or bs[1] != epoch:  # first marker of this epoch: count from its start
                bs_counts, br = {}, {}
            else:
                bs_counts = bs[2]
            return all(self.received.get(n, 0) - br.get(n, 0)
                       >= s[2].get(n, 0) - bs_counts.get(n, 0) for n in self.sensor_specs)

    def _give_up(self, why: str) -> None:
        if not self._stop.is_set():
            self.lockstep_error = why
            self.node.get_logger().error(f"lockstep: {why}, stopping")

    def _call_step(self, req: Step.Request) -> Step.Response | None:
        fut = self._step_cli.call_async(req)
        end = time.monotonic() + STEP_TIMEOUT_S
        while not fut.done():
            if self._stop.is_set() or time.monotonic() > end:
                return None
            self.executor.spin_until_future_complete(fut, timeout_sec=0.05)
        return fut.result()

    def _lockstep_loop(self) -> None:
        try:
            self._lockstep_steps()
            while not self._stop.is_set():
                self.executor.spin_once(timeout_sec=0.05)
        except Exception as e:  # noqa: BLE001 - report instead of dying silently
            if self.context is not None and self.context.ok() and not self._stop.is_set():
                self.lockstep_error = f"{type(e).__name__}: {e}"
                self.node.get_logger().error(f"lockstep loop failed: {self.lockstep_error}")

    def _lockstep_steps(self) -> None:
        while not self._step_cli.wait_for_service(timeout_sec=0.5):
            if self._stop.is_set():
                return
        if not wait_step_answers(
                self._step_cli, lambda fut, s: self.executor.spin_until_future_complete(
                    fut, timeout_sec=s), STEP_TIMEOUT_S, self._stop.is_set):
            self._give_up(f"no answer from the step service within {STEP_TIMEOUT_S:g} s")
            return
        # before the first step: contract confirmed, latched sync marker (baseline) received,
        # and every sensor subscription matched (messages of a step are not lost to discovery)
        if not self._spin_until(lambda: self.ready and self.feedback is not None
                                and self._sync is not None and self.sensors_matched(), 30.0):
            self.lockstep_error = (f"not started ({self.info_state}, sync "
                                   f"{self._sync is not None}, sensors matched "
                                   f"{self.sensors_matched()})")
            self.node.get_logger().error(f"lockstep: {self.lockstep_error}")
            return
        fb, frames = self.feedback, self.take_frames()
        ticks = self.profile.command_period_ns // 10_000_000
        assert ticks <= MAX_IO_STEP_TICKS  # command_hz divides 100
        failures = 0
        while not self._stop.is_set() and (self.max_steps <= 0 or self.steps < self.max_steps):
            raw = self._encode(fb, frames)
            req = Step.Request(ticks=ticks, with_command=True,
                               command=command_to_msg(raw, frame_id=self.machine))
            base = self._baseline()
            res = self._call_step(req)
            if res is None:
                self._give_up(f"step not answered within {STEP_TIMEOUT_S:g} s")
                return
            self.steps += 1
            if not res.success:
                self.step_failures += 1
                self.last_reject_reason = res.message
                failures += 1
                if failures >= MAX_STEP_FAILURES_IN_ROW:
                    self.node.get_logger().error(f"lockstep: {failures} step failures in a "
                                                 f"row, stopping: {res.message}")
                    return
            else:
                failures = 0
            try:
                fb = msg_to_feedback(res.feedback)
            except ValueError as e:  # a failed step may carry no feedback
                self.lockstep_error = f"step without usable feedback ({res.message}): {e}"
                self.node.get_logger().error(f"lockstep: {self.lockstep_error}, stopping")
                return
            if not res.success:
                continue  # nothing was stepped: encode again from the same feedback
            self.set_epoch(fb.stamp.epoch)
            self.feedback = fb
            if not self._spin_until(lambda f=fb, b=base: self._sensors_complete(
                    f.stamp.ns, f.stamp.epoch, b), 10.0):
                if self._stop.is_set():
                    return
                self.lockstep_error = "sensor messages of a step missing"
                self.node.get_logger().error(f"lockstep: {self.lockstep_error}")
                return
            frames = self.take_frames()

    # ------------------------------------------------------------------ status
    def status_values(self) -> dict[str, object]:
        c = self.state.counts
        return {"drive": self.drive, "commands_sent": self.commands_sent, "steps": self.steps,
                "source": self.last_info.source if self.last_info else "",
                **{f"count.{k}": v for k, v in c.items()},
                "intent_topic_rejected": self.intent_rejected,
                "lockstep_error": self.lockstep_error,
                **{f"intent_entry.{k}": v for k, v in self.book.stats.items()},
                "last_reject": self.last_reject_reason or self.book.last_reject}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="COARIA machine I/O controller node (ROS 2, SIM only)")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--machine-io-profile", required=True)
    p.add_argument("--sensor-suite", default=None)
    p.add_argument("--drive", default="realtime", choices=["realtime", "lockstep"])
    p.add_argument("--expect-sha", default="")
    p.add_argument("--steps", type=int, default=0, help="lockstep: stop after N steps (0: run)")
    a = p.parse_args(argv)
    try:
        node = ControllerNode(a.machine, a.machine_io_profile, suite=a.sensor_suite,
                              drive=a.drive, expect_sha=a.expect_sha, steps=a.steps)
    except (DomainError, ValueError, FileNotFoundError) as e:
        print(f"coaria controller refused to start: {e}", file=sys.stderr)
        return 2
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    node.start()
    print(f"coaria controller: domain={node.domain_id} profile={node.profile.schema_id} "
          f"drive={a.drive}", flush=True)
    while not done.wait(0.2):
        pass
    node.stop()
    print(f"coaria controller: commands={node.commands_sent} counts={node.state.counts}",
          flush=True)
    return 0


def __getattr__(name: str):
    if name == "EncoderNode":  # deprecated name
        from coaria.core.naming import warn_renamed
        warn_renamed(f"{__name__}.EncoderNode", f"{__name__}.ControllerNode", __name__)
        return ControllerNode
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


if __name__ == "__main__":
    sys.exit(main())
