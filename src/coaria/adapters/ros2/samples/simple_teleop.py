"""Standard-message teleop sample: Twist / JointState -> the SIM bridge's MachineCommand.

A small relay node for trying a machine with `ros2 topic pub` (docs/ros2.md §19). It is a
sample to copy, not a framework.

    python3 -m coaria.adapters.ros2.samples.simple_teleop --model cad_wl

Topics (namespace `/<machine>`, default from the model: wheel_loader, backhoe, dozer, truck):
- in  `cmd_vel` (geometry_msgs/Twist): linear.x m/s, angular.z rad/s (left positive; yaw rate,
      or the articulation rate of cad_wl).
- in  `joint_cmd` (sensor_msgs/JointState): name + velocity (rad/s) of work joints (URDF joint
      names or converter channel names; position / effort are ignored).
- in  `feedback` (coaria_msgs/MachineFeedback): epoch, clock domain, simulation time, schema.
- out `command` (coaria_msgs/MachineCommand): at `--rate` Hz (default 20), stamped with the
      latest feedback time, valid for `--ttl` s of simulation time (default 0.3), strictly
      increasing sequence.

Each channel times out `--timeout` s (default 0.5, relay's monotonic clock) after its last
message and goes back to 0 (wheels / tracks stopped, joints held). Out-of-range values are
clamped to the converter's range with a warning (the bridge itself rejects them).

The bridge must run with the matching joint converter (`--joint-converter`, default: the
model's sample, `teleop_mapping.DEFAULT_CONVERTERS`) in `ros2_realtime` mode. The relay sends
nothing until a feedback in the `sim` clock domain with the expected schema arrives.
SIM only: refuses to start outside an explicit SIM ROS domain (`check_sim_domain`).
"""
from __future__ import annotations

import argparse
import signal
import sys
import threading
import time

import rclpy
from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from ..config import DomainError, check_sim_domain
from ..mapping import ns_to_time
from .teleop_mapping import (
    MODELS,
    TeleopMixer,
    channel_map,
    default_namespace,
    next_sequence,
    teleop_converter,
)

# same as the bridge's FEEDBACK_QOS / REALTIME_COMMAND_QOS (coaria.adapters.ros2.bridge)
FEEDBACK_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                          reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
COMMAND_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                         reliability=ReliabilityPolicy.RELIABLE)
INPUT_QOS = 10  # ros2 topic pub default (reliable, keep last)
FEEDBACK_STALE_S = 1.0  # no feedback for this long (wall): send nothing and warn


class SimpleTeleop:
    def __init__(self, model: str, machine: str = "", converter: str = "", *,
                 rate_hz: float = 20.0, timeout_s: float = 0.5, ttl_s: float = 0.3,
                 env=None) -> None:
        if not rate_hz > 0 or not ttl_s > 0:
            raise ValueError("rate and ttl must be positive")
        self.domain_id = check_sim_domain(env)  # before any ROS call
        self.conv, self.info = teleop_converter(model, converter)
        self.schema = self.conv.schema
        self.cmap = channel_map(self.schema, self.info)
        self.mixer = TeleopMixer(self.schema, self.cmap, timeout_s)
        self.model, self.machine = model, machine or default_namespace(model)
        self.rate_hz, self.ttl_ns = rate_hz, round(ttl_s * 1e9)
        self._lock = threading.Lock()
        self._fb: MachineFeedbackMsg | None = None
        self._fb_rx = 0.0
        # the first feedback may be the latched one (transient local) from the bridge's start,
        # with an old stamp: a command stamped with it would already be expired. Send only after
        # a feedback with a newer stamp has arrived (the bridge publishes one per tick).
        self._fb_first_ns: int | None = None
        self._fb_live = False
        self._seq = -1
        self._rejected = 0
        self._active: tuple[str, ...] = ()
        self._warned: dict[str, float] = {}
        self.sent = 0
        self.context: Context | None = None

    def topic(self, leaf: str) -> str:
        return f"/{self.machine}/{leaf}"

    # ------------------------------------------------------------ lifecycle
    def start(self):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain_id,
                   signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node(f"coaria_simple_teleop_{self.machine}", context=self.context)
        self.pub = n.create_publisher(MachineCommandMsg, self.topic("command"), COMMAND_QOS)
        n.create_subscription(MachineFeedbackMsg, self.topic("feedback"), self._on_feedback,
                              FEEDBACK_QOS)
        n.create_subscription(Twist, self.topic("cmd_vel"), self._on_twist, INPUT_QOS)
        n.create_subscription(JointState, self.topic("joint_cmd"), self._on_joint_cmd, INPUT_QOS)
        # steady clock: a system clock step (NTP, WSL) must not pause the command stream
        n.create_timer(1.0 / self.rate_hz, self._on_timer,
                       clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(n)
        self._spin = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin.start()
        joints = sorted(j for j, ch in self.cmap.joints.items() if j != ch)
        n.get_logger().info(
            f"{self.model}: schema {self.schema.id}; cmd_vel linear.x -> {self.cmap.linear}, "
            f"angular.z -> {self.cmap.angular}; joint_cmd names {joints} "
            f"(or channels {[c.name for c in self.schema.inputs]}); "
            f"{self.rate_hz:g} Hz, timeout {self.mixer.timeout_s:g} s")
        return self

    def _spin_loop(self) -> None:
        try:
            self.executor.spin()
        except Exception:  # context shut down while spinning
            if self.context is not None and self.context.ok():
                raise

    def stop(self) -> None:
        if self.context is None:
            return
        self.executor.shutdown(timeout_sec=2.0)
        self._spin.join(timeout=5.0)
        self.node.destroy_node()
        if self.context.ok():
            rclpy.shutdown(context=self.context)
        self.context = None

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # ------------------------------------------------------------ inputs
    def _warn(self, key: str, text: str, period_s: float = 2.0) -> None:
        now = time.monotonic()
        if now - self._warned.get(key, -1e9) >= period_s:
            self._warned[key] = now
            self.node.get_logger().warning(text)

    def _report(self, src: str, upd) -> None:
        if upd.unknown:
            self._warn(f"{src}-unknown", f"{src}: ignored {list(upd.unknown)} (not in "
                       f"{self.schema.id}; joint names: {sorted(self.cmap.joints)})")
        if upd.invalid:
            self._warn(f"{src}-invalid", f"{src}: ignored {list(upd.invalid)} (non-finite, or "
                       "JointState without one velocity per name)")

    def _on_twist(self, msg: Twist) -> None:
        with self._lock:
            upd = self.mixer.on_twist(msg.linear.x, msg.angular.z, time.monotonic())
        self._report("cmd_vel", upd)

    def _on_joint_cmd(self, msg: JointState) -> None:
        with self._lock:
            upd = self.mixer.on_joint_state(list(msg.name), list(msg.velocity), time.monotonic())
        self._report("joint_cmd", upd)

    def _on_feedback(self, msg: MachineFeedbackMsg) -> None:
        with self._lock:
            self._fb, self._fb_rx = msg, time.monotonic()
            if self._fb_first_ns is None:
                self._fb_first_ns = msg.stamp_ns
            elif msg.stamp_ns != self._fb_first_ns:
                self._fb_live = True
        if msg.commands_rejected > self._rejected:
            self._rejected = msg.commands_rejected
            self._warn("rejected", f"bridge rejected commands ({msg.commands_rejected} so "
                       f"far): {msg.last_reject_reason}")

    # ------------------------------------------------------------ output
    def _on_timer(self) -> None:
        now = time.monotonic()
        with self._lock:
            fb, fb_rx, live = self._fb, self._fb_rx, self._fb_live
            values, clamped = self.mixer.values(now)
            active = self.mixer.active(now)
        log = self.node.get_logger()
        if active != self._active:
            log.info(f"active inputs: {list(active) or 'none (all 0)'}")
            self._active = active
        if fb is None or not live or now - fb_rx > FEEDBACK_STALE_S:
            self._warn("feedback", f"waiting for {self.topic('feedback')} (start the bridge "
                       f"with --joint-converter for {self.schema.id}, ros2_realtime)", 5.0)
            return
        # After a pause of this process the timer can run before the waiting feedback is read: a
        # command with the old stamp would be expired when it arrives. Half the validity leaves
        # time for the delivery. The next feedback resumes the stream.
        if now - fb_rx > 0.5e-9 * self.ttl_ns:
            return
        if fb.clock_domain != "sim":
            self._warn("domain", f"feedback clock domain {fb.clock_domain!r}: this sample "
                       "only commands the SIM bridge (clock domain 'sim')", 5.0)
            return
        if fb.schema_id != self.schema.id:
            self._warn("schema", f"the bridge takes {fb.schema_id}, this relay sends "
                       f"{self.schema.id}: start the bridge with the matching "
                       "--joint-converter (or pass --converter here)", 5.0)
            return
        if clamped:
            self._warn("clamp", "clamped to the schema range: " + ", ".join(
                f"{c.name} [{c.lo:g}, {c.hi:g}]" for c in self.schema.inputs
                if c.name in clamped))
        self._seq = next_sequence(self._seq, int(fb.last_sequence))
        m = MachineCommandMsg()
        m.header.stamp = ns_to_time(fb.stamp_ns)
        m.stamp_ns = fb.stamp_ns
        m.clock_domain = fb.clock_domain
        m.epoch = fb.epoch
        m.sequence = self._seq
        m.valid_until_ns = fb.stamp_ns + self.ttl_ns
        m.schema_id = self.schema.id
        m.names = []  # values complete, in schema input order
        m.values = list(values)
        self.pub.publish(m)
        self.sent += 1


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Twist / JointState -> MachineCommand relay "
                                "(sample, SIM bridge only)")
    p.add_argument("--model", required=True,
                   help=f"{', '.join(MODELS)}, or a machine package on COARIA_MACHINE_PATH")
    p.add_argument("--machine", default="", help="topic namespace (default: from the model)")
    p.add_argument("--converter", default="",
                   help="the bridge's --joint-converter (default: the model's sample)")
    p.add_argument("--rate", type=float, default=20.0, help="command rate [Hz]")
    p.add_argument("--timeout", type=float, default=0.5,
                   help="input timeout [s]: a channel without messages goes back to 0")
    p.add_argument("--ttl", type=float, default=0.3,
                   help="command validity [s of simulation time]")
    a = p.parse_args(argv)
    try:
        relay = SimpleTeleop(a.model, a.machine, a.converter, rate_hz=a.rate,
                             timeout_s=a.timeout, ttl_s=a.ttl)
    except (DomainError, ValueError) as e:
        print(f"simple_teleop refused to start: {e}", file=sys.stderr)
        return 2
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    with relay:
        done.wait()
    print(f"simple_teleop: stopped, {relay.sent} commands sent", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
