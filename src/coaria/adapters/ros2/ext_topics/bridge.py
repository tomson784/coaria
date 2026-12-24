"""External topic bridge node: an external-topic ROS 2 interface on a COARIA simulator (docs/ext_topics_bridge.md).

Simulation only. `check_sim_domain` must pass before rclpy is initialised (explicit SIM ROS
domain, localhost discovery).

Topics (namespace `/<name>`; message types from com3_msgs, std ROS 2 packages):
- in  `front_cmd` (com3_msgs/JointCmd): front joints by name. Position (rad) by default,
      velocity (rad/s) with `--front-control-mode velocity`. `control_type`: 0 is taken as
      unset (external clients never set it) and the bridge mode applies; a non-zero value that
      disagrees with the bridge mode is refused and counted. `--use-control-type` lets the
      message pick the mode (0 position, 1 velocity; effort is refused);
      `--ignore-control-type` never looks at it (the external simulator's behaviour).
- in  `cmd_vel` (geometry_msgs/Twist): linear.x m/s, angular.z rad/s (CCW +).
- in  `track_cmd` (com3_msgs/JointCmd, excavator only): left_track / right_track velocity in
      m/s (track speed) -> (v, yaw rate) with the track gauge. Shares the drive slot with
      cmd_vel: the latest of the two is in force.
- in  `emg_stop_cmd`, alias `emg_stop` (std_msgs/Bool): true holds the machine (zero rates,
      zero travel) and discards commands until false. A simulation convention.
- out `joint_states` (sensor_msgs/JointState), `odom_pose` (nav_msgs/Odometry, dead
      reckoning, frame `<name>/odom_pose`), `global_pose` (nav_msgs/Odometry, frame `world`:
      the simulator's true pose as the analogue of GNSS, with optional noise), `/clock`.
- out `ext_topics_bridge_status` (diagnostic_msgs/DiagnosticStatus, COARIA extension, transient
      local): command states (active / expired / emg_stop), counters, timing.

External commands carry no stamp: each is stamped on receipt with the simulation time, gets a
bridge sequence number and expires after `--command-ttl` (default 0.3 s, simulation time).
Expired: travel speed -> 0, joints hold where they are (rate 0). Position commands must
therefore be streamed (the ext_topics samples send them at 10 Hz).

Execution: a physics thread advances the simulator one 10 ms tick per period of the wall clock
(`--rtf` sim seconds per wall second; 0 = as fast as possible). It never waits on ROS:
commands are read from `CommandBook` (a short lock), snapshots leave through a latest-wins slot
and a guard condition wakes the executor, which publishes. Overwritten snapshots are counted.
"""
from __future__ import annotations

import argparse
import math
import signal
import sys
import threading
import time
import traceback
from dataclasses import dataclass, field
from typing import Self

import rclpy
from com3_msgs.msg import JointCmd
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock as RosClock
from rclpy.clock import ClockType
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from coaria.adapters.ros2.buffers import LatestSlot
from coaria.adapters.ros2.config import DomainError, check_sim_domain

from .machines import ExtTopicsMachineConfig, PoseReading, Snapshot, make_adapter
from .mapping import (
    EXCAVATOR_TRACKS,
    CommandBook,
    ControlTypeMismatch,
    FrontMode,
    parse_joint_cmd,
    tracks_to_twist,
)

COMMAND_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                         reliability=ReliabilityPolicy.RELIABLE)
STATE_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                       reliability=ReliabilityPolicy.RELIABLE)
# RELIABLE publisher: matches both reliable and best-effort /clock subscribers
CLOCK_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                       reliability=ReliabilityPolicy.RELIABLE)
STATUS_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                        reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
DEFAULT_NAMES = {"excavator": "backhoe", "wheel_loader": "wheel_loader"}


@dataclass(frozen=True)
class ExtTopicsBridgeConfig:
    machine: ExtTopicsMachineConfig = field(default_factory=ExtTopicsMachineConfig)
    name: str = ""  # topic namespace; "" = default of the machine kind
    front_mode: FrontMode = FrontMode.POSITION
    use_control_type: bool = False
    ignore_control_type: bool = False  # external-simulator behaviour: never look at control_type
    command_ttl_s: float = 0.3
    rtf: float = 1.0  # sim seconds per wall second; 0 = free run
    state_hz: float = 50.0  # joint_states / odom_pose / global_pose
    status_period_s: float = 1.0
    publish_clock: bool = True

    def __post_init__(self) -> None:
        if self.name and not self.name.replace("_", "").isalnum():
            raise ValueError(f"invalid machine name {self.name!r}")
        if self.use_control_type and self.ignore_control_type:
            raise ValueError("use_control_type and ignore_control_type exclude each other")
        if not self.command_ttl_s > 0:
            raise ValueError("command_ttl_s must be positive")
        if self.rtf < 0 or not math.isfinite(self.rtf):
            raise ValueError("rtf must be >= 0 (0 = free run)")
        if not (0 < self.state_hz <= 100):
            raise ValueError("state_hz must be in (0, 100]")
        if not self.status_period_s > 0:
            raise ValueError("status_period_s must be positive")

    @property
    def ns(self) -> str:
        return self.name or DEFAULT_NAMES[self.machine.kind]

    def topic(self, leaf: str) -> str:
        return f"/{self.ns}/{leaf}"


def _stamp(msg_stamp, t_ns: int) -> None:
    msg_stamp.sec, msg_stamp.nanosec = divmod(int(t_ns), 1_000_000_000)


def _odometry(p: PoseReading, t_ns: int, frame: str, child: str) -> Odometry:
    m = Odometry()
    _stamp(m.header.stamp, t_ns)
    m.header.frame_id = frame
    m.child_frame_id = child
    m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = p.x, p.y, p.z
    o = m.pose.pose.orientation
    o.x, o.y, o.z, o.w = p.quat
    m.twist.twist.linear.x = p.v  # in the child (base) frame
    m.twist.twist.angular.z = p.w
    return m


class ExtTopicsBridge:
    """Owns its own rclpy Context, node, executor thread and physics thread."""

    def __init__(self, config: ExtTopicsBridgeConfig | None = None, adapter=None, *, env=None,
                 install_signal_handlers: bool = False) -> None:
        self.config = cfg = config or ExtTopicsBridgeConfig()
        self.domain_id = check_sim_domain(env)  # raises DomainError before touching ROS
        self.adapter = adapter or make_adapter(cfg.machine)
        self.book = CommandBook(round(cfg.command_ttl_s * 1e9), cfg.front_mode)
        self._install_signals = install_signal_handlers
        self._t_ns = 0  # simulation time of the latest tick (written by the physics thread)
        self._slot: LatestSlot[Snapshot] = LatestSlot()
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.failed: str | None = None
        self.ticks = 0
        self.overruns = 0
        self.step_s_max = 0.0
        self._step_s_sum = 0.0
        self.connect_s = 0.0
        self._win = (0, time.monotonic())  # ticks, wall at the start of the status window
        self._last_states: tuple = ()
        self._next_state_ns = 0
        self.context: Context | None = None
        self.node: Node | None = None
        self.executor: SingleThreadedExecutor | None = None
        self._physics: threading.Thread | None = None
        self._spin: threading.Thread | None = None
        self._status_pub = None
        self._status_guard = None
        self._expired_seen = 0  # expiry count at the last status (WARN only on new ones)

    # ----------------------------------------------------------------- lifecycle
    def start(self) -> Self:
        t0 = time.monotonic()
        self.adapter.connect()  # before ROS: nothing appears on ROS until the machine is ready
        self.connect_s = time.monotonic() - t0
        try:
            return self._start_ros()
        except BaseException:
            self.stop()
            raise

    def _start_ros(self) -> Self:
        cfg = self.config
        first = self.adapter.snapshot()
        self._t_ns = first.t_ns
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain_id,
                   signal_handler_options=(SignalHandlerOptions.ALL if self._install_signals
                                           else SignalHandlerOptions.NO))
        node = self.node = Node(f"coaria_ext_topics_bridge_{cfg.ns}", context=self.context)
        self._js_pub = node.create_publisher(JointState, cfg.topic("joint_states"), STATE_QOS)
        self._odom_pub = node.create_publisher(Odometry, cfg.topic("odom_pose"), STATE_QOS)
        self._gnss_pub = node.create_publisher(Odometry, cfg.topic("global_pose"), STATE_QOS)
        self._clock_pub = (node.create_publisher(Clock, "/clock", CLOCK_QOS)
                           if cfg.publish_clock else None)
        self._status_pub = node.create_publisher(DiagnosticStatus,
                                                 cfg.topic("ext_topics_bridge_status"), STATUS_QOS)
        g = self._guarded
        node.create_subscription(JointCmd, cfg.topic("front_cmd"), g("front_cmd", self._on_front),
                                 COMMAND_QOS)
        node.create_subscription(Twist, cfg.topic("cmd_vel"), g("cmd_vel", self._on_twist),
                                 COMMAND_QOS)
        if self.adapter.kind == "excavator":
            node.create_subscription(JointCmd, cfg.topic("track_cmd"),
                                     g("track_cmd", self._on_tracks), COMMAND_QOS)
        for leaf in ("emg_stop_cmd", "emg_stop"):
            node.create_subscription(Bool, cfg.topic(leaf), g(leaf, self._on_emg), COMMAND_QOS)
        self._guard = node.create_guard_condition(g("publish", self._on_snapshot))
        status_cb = g("status", self._publish_status)
        self._status_guard = node.create_guard_condition(status_cb)
        # steady clock: the node clock is the system clock (no use_sim_time here), which a host
        # can step back and pause this timer by the step
        node.create_timer(cfg.status_period_s, status_cb,
                          clock=RosClock(clock_type=ClockType.STEADY_TIME))
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(node)
        self._publish(first)
        self._publish_status("ready")
        self._spin = threading.Thread(target=self._spin_loop, name="ros-executor", daemon=True)
        self._spin.start()
        self._physics = threading.Thread(target=self._physics_loop, name="physics", daemon=True)
        self._physics.start()
        return self

    def _spin_loop(self) -> None:
        try:
            self.executor.spin()
        except Exception as e:  # noqa: BLE001 - context shut down or a callback raised
            if not self._stop.is_set():
                self._fail("executor", e)

    def _guarded(self, where: str, fn):
        def cb(*args):
            try:
                return fn(*args)
            except Exception as e:  # noqa: BLE001 - never raise into the executor
                self._fail(f"{where} callback", e)
                return None
        return cb

    def _fail(self, where: str, exc: BaseException) -> None:
        msg = f"{where}: {type(exc).__name__}: {exc}"
        with self._lock:
            first = self.failed is None
            if first:
                self.failed = msg
        tb = "".join(traceback.format_exception(exc))
        if self.node is not None:
            self.node.get_logger().error(f"external topic bridge failed: {msg}\n{tb}")
        else:
            print(f"external topic bridge failed: {msg}\n{tb}", file=sys.stderr, flush=True)
        if first and self._status_guard is not None and self.context is not None \
                and self.context.ok():
            try:
                self._status_guard.trigger()
            except Exception as e:  # noqa: BLE001 - best effort; the failure is logged above
                print(f"external topic bridge: status not triggered: {e}", file=sys.stderr)

    def stop(self) -> None:
        self._stop.set()
        physics_alive = False
        if self._physics is not None:
            self._physics.join(timeout=5.0)
            if self._physics.is_alive():  # a long simulator step: give it more time
                self._physics.join(timeout=30.0)
            physics_alive = self._physics.is_alive()
        if self.executor is not None:
            self.executor.shutdown(timeout_sec=2.0)
            if self._spin is not None:
                self._spin.join(timeout=5.0)
            self.executor = None
        if self.context is not None and self.context.ok() and self._status_pub is not None:
            try:
                self._publish_status("stopped")
            except Exception as e:  # noqa: BLE001 - best effort while shutting down
                print(f"external topic bridge: stop status not published: {e}", file=sys.stderr)
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
        if self.context is not None and self.context.ok():
            rclpy.shutdown(context=self.context)
        self._status_pub = None
        if physics_alive:  # never tear the simulator down under a running step
            print("external topic bridge: physics thread still running; simulator not disconnected",
                  file=sys.stderr, flush=True)
        else:
            self.adapter.disconnect()

    def __enter__(self) -> Self:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # ----------------------------------------------------------------- commands (executor)
    def _on_front(self, msg: JointCmd) -> None:
        try:
            cmd = parse_joint_cmd(list(msg.joint_name), int(msg.control_type), msg.position,
                                  msg.velocity, self.adapter.front, self.config.front_mode,
                                  self.config.use_control_type,
                                  self.config.ignore_control_type)
        except ControlTypeMismatch as e:
            self.book.reject(f"front_cmd: {e}", control_type_mismatch=True)
            return
        except ValueError as e:
            self.book.reject(f"front_cmd: {e}")
            return
        self.book.put_front(cmd, self._t_ns)

    def _on_twist(self, msg: Twist) -> None:
        self.book.put_drive(float(msg.linear.x), float(msg.angular.z), self._t_ns, "cmd_vel")

    def _on_tracks(self, msg: JointCmd) -> None:
        names = list(msg.joint_name)
        vel = list(msg.velocity)
        try:
            idx = {n: names.index(n) for n in EXCAVATOR_TRACKS}
            vl, vr = (float(vel[idx[n]]) for n in EXCAVATOR_TRACKS)
        except (ValueError, IndexError):
            self.book.reject(f"track_cmd: needs velocity for {EXCAVATOR_TRACKS}, got {names} "
                             f"with {len(vel)} velocities")
            return
        v, w = tracks_to_twist(vl, vr, self.adapter.spec.track_gauge)
        self.book.put_drive(v, w, self._t_ns, "track_cmd")

    def _on_emg(self, msg: Bool) -> None:
        changed = bool(msg.data) != self.book.emg
        self.book.set_emg(bool(msg.data))
        if changed:
            self._publish_status()

    # ----------------------------------------------------------------- physics thread
    def _physics_loop(self) -> None:
        try:
            self._run_physics()
        except Exception as e:  # noqa: BLE001 - log, ERROR status, stop stepping
            self._fail("physics thread", e)

    def _run_physics(self) -> None:
        rtf = self.config.rtf
        period = self.adapter.tick_ns / 1e9 / rtf if rtf > 0 else 0.0
        deadline = time.monotonic()
        while not self._stop.is_set() and self.failed is None:
            cmd = self.book.resolve(self._t_ns)
            t0 = time.perf_counter()
            snap = self.adapter.step(cmd)
            dt = time.perf_counter() - t0
            if not all(math.isfinite(v) for v in snap.position):
                raise FloatingPointError(f"non-finite joint state: {snap.position}")
            self._t_ns = snap.t_ns
            with self._lock:
                self.ticks += 1
                self._step_s_sum += dt
                self.step_s_max = max(self.step_s_max, dt)
            self._slot.put(snap)
            self._guard.trigger()  # wakes the executor; does not wait for the publish
            states = (self.book.state["front"], self.book.state["drive"], self.book.emg)
            if states != self._last_states:
                self._last_states = states
                self._status_guard.trigger()
            if period == 0.0:
                continue
            deadline += period
            delay = deadline - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                with self._lock:
                    self.overruns += 1
                if delay < -5 * period:  # far behind: do not burst to catch up
                    deadline = time.monotonic()

    # ----------------------------------------------------------------- publishing (executor)
    def _on_snapshot(self) -> None:
        snap = self._slot.take()
        if snap is not None:
            self._publish(snap)

    def _publish(self, s: Snapshot) -> None:
        cfg = self.config
        if self._clock_pub is not None:
            c = Clock()
            _stamp(c.clock, s.t_ns)
            self._clock_pub.publish(c)
        if s.t_ns < self._next_state_ns:
            return
        self._next_state_ns = s.t_ns + round(1e9 / cfg.state_hz) - self.adapter.tick_ns // 2
        js = JointState()
        _stamp(js.header.stamp, s.t_ns)
        js.name = list(s.names)
        js.position = [float(v) for v in s.position]
        js.velocity = [float(v) for v in s.velocity]
        self._js_pub.publish(js)
        base = f"{cfg.ns}/base_link"
        self._odom_pub.publish(_odometry(s.odom, s.t_ns, f"{cfg.ns}/odom_pose", base))
        if s.gnss is not None:
            self._gnss_pub.publish(_odometry(s.gnss, s.t_ns, "world", base))

    def stats(self) -> dict[str, float]:
        with self._lock:
            n = self.ticks
            return {"ticks": n, "overruns": self.overruns,
                    "step_ms_mean": 1e3 * self._step_s_sum / n if n else 0.0,
                    "step_ms_max": 1e3 * self.step_s_max,
                    "snapshots_overwritten": self._slot.overwritten}

    def _publish_status(self, state: str = "") -> None:
        if self._status_pub is None:
            return
        cfg = self.config
        st = DiagnosticStatus()
        st.name = f"coaria_ext_topics_bridge/{cfg.ns}"
        st.hardware_id = f"sim:{self.adapter.kind}"
        b = self.book.summary()
        stats = self.stats()
        now = time.monotonic()
        n0, w0 = self._win
        self._win = (stats["ticks"], now)
        win_rtf = ((stats["ticks"] - n0) * self.adapter.tick_ns / 1e9 / (now - w0)
                   if now > w0 else 0.0)
        if self.failed is not None:
            st.level, st.message = DiagnosticStatus.ERROR, f"failed: {self.failed}"
        elif state == "stopped":
            st.level, st.message = DiagnosticStatus.STALE, "stopped"
        elif b["emg_stop"]:
            st.level = DiagnosticStatus.WARN
            st.message = "emg_stop: holding (simulation convention)"
        elif "expired" in (b["front_state"], b["drive_state"]):
            # WARN once per new expiry, then idle (OK): an idle bridge is not a fault
            n_exp = b["expired_front"] + b["expired_drive"]
            if n_exp != self._expired_seen:
                st.level, st.message = DiagnosticStatus.WARN, "command expired: holding"
            else:
                st.level = DiagnosticStatus.OK
                st.message = "idle: holding (commands expired)"
            self._expired_seen = n_exp
        else:
            st.level, st.message = DiagnosticStatus.OK, state or "running"
        snap_info = {}
        try:
            snap_info = dict(self.adapter.snapshot().info) if state == "ready" else {}
        except Exception:  # noqa: BLE001 - diagnostics only
            snap_info = {}
        values = {"kind": self.adapter.kind, "rtf_setting": cfg.rtf,
                  "window_rtf": round(win_rtf, 3), "sim_time_s": self._t_ns / 1e9,
                  "connect_s": round(self.connect_s, 3), **stats, **b, **snap_info}
        st.values = [KeyValue(key=str(k), value=str(v)) for k, v in values.items()]
        self._status_pub.publish(st)


# ---------------------------------------------------------------------------- CLI
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="COARIA external topic bridge (simulation only)")
    p.add_argument("--machine", choices=("excavator", "wheel_loader"), default="excavator")
    p.add_argument("--name", default="", help="topic namespace (default backhoe / "
                   "wheel_loader)")
    p.add_argument("--model", default="", help="excavator: cad_backhoe; wheel loader: cad_wl "
                   "(assets/models)")
    p.add_argument("--backend", default="genesis", choices=("genesis", "mock"),
                   help="wheel loader only")
    p.add_argument("--scenario", default="pile", choices=("pile", "flat"))
    p.add_argument("--material", default="")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--front-control-mode", default="position", choices=("position", "velocity"))
    p.add_argument("--use-control-type", action="store_true",
                   help="take the mode from JointCmd.control_type (0 position, 1 velocity)")
    p.add_argument("--ignore-control-type", action="store_true",
                   help="never look at JointCmd.control_type (the external simulator's behaviour). Default: "
                   "a non-zero control_type that disagrees with --front-control-mode is "
                   "refused and counted")
    p.add_argument("--command-ttl", type=float, default=0.3, help="s (simulation time)")
    p.add_argument("--rtf", type=float, default=1.0, help="sim s per wall s; 0 = free run")
    p.add_argument("--state-hz", type=float, default=50.0)
    p.add_argument("--kp", type=float, default=2.0, help="position mode P gain (1/s)")
    p.add_argument("--odom-scale", type=float, default=1.0)
    p.add_argument("--gnss-noise", type=float, default=0.0, help="m (std)")
    p.add_argument("--duration", type=float, default=0.0, help="wall s; 0 = until signalled")
    return p


def config_from_args(a: argparse.Namespace) -> ExtTopicsBridgeConfig:
    m = ExtTopicsMachineConfig(kind=a.machine, model=a.model, backend=a.backend,
                           scenario=a.scenario, material=a.material, seed=a.seed, kp=a.kp,
                           odom_scale=a.odom_scale, gnss_noise=a.gnss_noise)
    return ExtTopicsBridgeConfig(machine=m, name=a.name, front_mode=FrontMode(a.front_control_mode),
                             use_control_type=a.use_control_type,
                             ignore_control_type=a.ignore_control_type, command_ttl_s=a.command_ttl,
                             rtf=a.rtf, state_hz=a.state_hz)


def main(argv: list[str] | None = None) -> int:
    a = build_parser().parse_args(argv)
    try:
        cfg = config_from_args(a)
        bridge = ExtTopicsBridge(cfg)
    except (DomainError, ValueError, RuntimeError) as e:
        print(f"external topic bridge refused to start: {e}", file=sys.stderr)
        return 2
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    print(f"external topic bridge: connecting {cfg.machine.kind} ({cfg.machine.resolved_model}) ...",
          flush=True)
    try:
        bridge.start()
    except (DomainError, ValueError, RuntimeError) as e:  # e.g. the model is not mounted
        print(f"external topic bridge refused to start: {e}", file=sys.stderr)
        return 2
    print(f"external topic bridge: /{cfg.ns} ready (connect {bridge.connect_s:.1f} s, domain "
          f"{bridge.domain_id}, rtf {cfg.rtf})", flush=True)
    t_end = time.monotonic() + a.duration if a.duration > 0 else math.inf
    try:
        while not stop.is_set() and bridge.failed is None and time.monotonic() < t_end:
            stop.wait(0.2)
    finally:
        bridge.stop()
    print(f"external topic bridge: stopped ({bridge.stats()})", flush=True)
    return 1 if bridge.failed else 0


if __name__ == "__main__":
    sys.exit(main())
