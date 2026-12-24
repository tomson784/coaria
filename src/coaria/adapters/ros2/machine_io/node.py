"""Common base of the algorithm-side machine I/O nodes: controller and samples.

`IoClientNode` (SIM domain only, one rclpy Context, single-threaded executor):
- loads the profile and its sensor suite (the PUBLISHED contract files, like a URDF), and
  refuses to act until `<ns>/machine_io/info` arrived with the same profile / suite sha256;
- follows `<ns>/feedback` (RAW outputs, epoch, simulation time);
- subscribes the requested sensors of the suite through `safe_subscribe` and keeps the
  received messages as Core `SensorFrame`s (epoch of the latest feedback / sync marker);
- calls `on_period(fb, frames)` once per command period of simulation time (judged from the
  feedback stamps; realtime) with the frames received since the previous call.

It never subscribes to the evaluation namespace and never imports a simulator backend.
"""
from __future__ import annotations

import threading
from collections import deque

from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.clock import Clock as RosClock
from rclpy.clock import ClockType
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from coaria.core.contracts import SensorFrame
from coaria.core.machine import MachineFeedback

from ..bridge import FEEDBACK_QOS, INFO_QOS, SENSOR_QOS
from ..mapping import msg_to_feedback
from ..tracker import NodeHost
from . import convert
from .safe import safe_subscribe

INTENT_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                        reliability=ReliabilityPolicy.RELIABLE)
MAX_PENDING_FRAMES = 5000  # frames kept between two periods (oldest dropped, counted)


class IoClientNode(NodeHost):
    def __init__(self, name: str, machine: str, profile: str, *, suite: str | None = None,
                 sensors: tuple[str, ...] = (), expect_sha: str = "", env=None,
                 install_signal_handlers: bool = False) -> None:
        super().__init__(f"{name}_{machine}", env=env,
                         install_signal_handlers=install_signal_handlers)
        from coaria.machine_io import load_bound
        self.machine = machine
        self.ns = f"/{machine}"
        self.profile, self.suite = load_bound(profile, suite)
        self.expect_sha = expect_sha
        self.sensor_specs = {n: self.suite.sensor(n) for n in sensors}
        for s in self.sensor_specs.values():
            convert.sensor_topic(self.ns, s)  # ValueError for declared-only types
        self.lock = threading.Lock()
        self.info_state = "waiting for machine_io/info"
        self.ready = False
        self.feedback: MachineFeedback | None = None
        self.epoch: int | None = None
        self._next_ns: int | None = None
        self._frames: deque[SensorFrame] = deque(maxlen=MAX_PENDING_FRAMES)
        self.frames_dropped = 0  # not ready (contract not confirmed) or pending overflow
        self.received: dict[str, int] = dict.fromkeys(self.sensor_specs, 0)
        self.latest: dict[str, SensorFrame] = {}
        self.sensor_errors = 0
        self.periods = 0

    def topic(self, leaf: str) -> str:
        return f"{self.ns}/{leaf}"

    # ------------------------------------------------------------------ setup
    def start_io(self):
        from coaria_io_msgs.msg import MachineIoInfo
        node = self.start_host()
        safe_subscribe(node, MachineIoInfo, self.topic("machine_io/info"), self._on_info,
                       INFO_QOS)
        safe_subscribe(node, MachineFeedbackMsg, self.topic("feedback"), self._on_feedback_msg,
                       FEEDBACK_QOS)
        self.sensor_subs = {}
        for name, spec in self.sensor_specs.items():
            self.sensor_subs[name] = safe_subscribe(
                node, convert.MSG_TYPES[spec.type], convert.sensor_topic(self.ns, spec),
                lambda m, n=name: self._on_sensor(n, m), SENSOR_QOS)
        self.status_pub = node.create_publisher(DiagnosticStatus, self.topic(self.status_leaf),
                                                FEEDBACK_QOS)
        # deprecated topic names that get the identical status too
        self.legacy_status_pubs = [node.create_publisher(DiagnosticStatus, self.topic(leaf),
                                                         FEEDBACK_QOS)
                                   for leaf in self.legacy_status_leaves]
        # steady clock: the node clock is the system clock (these nodes follow feedback stamps,
        # not use_sim_time), which a host can step back and pause the timer
        node.create_timer(1.0, self.publish_status,
                          clock=RosClock(clock_type=ClockType.STEADY_TIME))
        return node

    status_leaf = "node_status"
    legacy_status_leaves: tuple[str, ...] = ()  # deprecated status topics (same message)

    def sensors_matched(self) -> bool:
        """Every sensor subscription is matched with a publisher (DDS discovery done)."""
        return all(sub.get_publisher_count() >= 1 for sub in self.sensor_subs.values())

    def _on_info(self, m) -> None:
        want_p, want_s = self.profile.sha256, self.suite.sha256
        if m.profile_id != self.profile.schema_id or m.profile_sha256 != want_p:
            state = (f"profile mismatch: bridge {m.profile_id} sha {m.profile_sha256[:12]}, "
                     f"here {self.profile.schema_id} sha {want_p[:12]}")
        elif m.suite_id != self.suite.full_id or m.suite_sha256 != want_s:
            state = (f"suite mismatch: bridge {m.suite_id} sha {m.suite_sha256[:12]}, here "
                     f"{self.suite.full_id} sha {want_s[:12]}")
        elif self.expect_sha and m.profile_sha256 != self.expect_sha:
            state = f"profile sha {m.profile_sha256[:12]} != expected {self.expect_sha[:12]}"
        else:
            state = "ok"
        with self.lock:
            self.info_state, self.ready = state, state == "ok"
        if state != "ok":
            self.node.get_logger().error(f"refusing to act: {state}")

    # ------------------------------------------------------------------ inputs
    def _on_sensor(self, name: str, msg) -> None:
        with self.lock:
            epoch = self.epoch
        if epoch is None:
            return
        try:
            f = convert.msg_to_frame(msg, self.sensor_specs[name], epoch)
        except ValueError:
            with self.lock:
                self.sensor_errors += 1
            return
        with self.lock:
            self.received[name] += 1
            self.latest[name] = f
            if not self.ready:  # nothing consumes frames before the contract is confirmed
                self.frames_dropped += 1
                return
            if len(self._frames) == self._frames.maxlen:
                self.frames_dropped += 1
            self._frames.append(f)

    def take_frames(self) -> tuple[SensorFrame, ...]:
        with self.lock:
            out = list(self._frames)
            self._frames.clear()
        out.sort(key=lambda f: f.stamp.ns)
        return tuple(out)

    def set_epoch(self, epoch: int) -> bool:
        """True on a change (subclasses reset their state)."""
        with self.lock:
            if epoch == self.epoch:
                return False
            self.epoch = epoch
            self._frames.clear()
            self.latest = {}
            self.received = dict.fromkeys(self.sensor_specs, 0)
        self._next_ns = None
        self.on_epoch(epoch)
        return True

    def on_epoch(self, epoch: int) -> None:
        pass

    def _on_feedback_msg(self, msg: MachineFeedbackMsg) -> None:
        try:
            fb = msg_to_feedback(msg)
        except ValueError:
            return
        self.set_epoch(fb.stamp.epoch)
        self.feedback = fb
        self.on_feedback(fb)

    def on_feedback(self, fb: MachineFeedback) -> None:
        """Default (realtime): `on_period` once per command period of simulation time."""
        if not self.ready:
            return
        if self._next_ns is not None and fb.stamp.ns < self._next_ns:
            return
        period = self.profile.command_period_ns
        self._next_ns = (fb.stamp.ns // period + 1) * period
        self.periods += 1
        self.on_period(fb, self.take_frames())

    def on_period(self, fb: MachineFeedback, frames: tuple[SensorFrame, ...]) -> None:
        raise NotImplementedError

    # ------------------------------------------------------------------ status
    def status_values(self) -> dict[str, object]:
        return {}

    def publish_status(self) -> None:
        with self.lock:
            state, ready = self.info_state, self.ready
            recv = dict(self.received)
            dropped = self.frames_dropped
        values = {"profile": self.profile.schema_id, "suite": self.suite.full_id,
                  "contract": state, "periods": self.periods, "frames_dropped": dropped,
                  **self.status_values()}
        values.update({f"received.{k}": v for k, v in recv.items()})
        level = DiagnosticStatus.OK if ready else (
            DiagnosticStatus.WARN if state.startswith("waiting") else DiagnosticStatus.ERROR)
        msg = DiagnosticStatus(
            level=level, name=self.node.get_name(), message=state if not ready else "running",
            hardware_id="simulation",
            values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
        self.status_pub.publish(msg)
        for pub in self.legacy_status_pubs:
            pub.publish(msg)


__all__ = ["INTENT_QOS", "MAX_PENDING_FRAMES", "IoClientNode"]
