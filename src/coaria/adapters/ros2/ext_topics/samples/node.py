"""Shared ROS 2 host for the ext_topics sample nodes (rclpy + com3_msgs).

One rclpy Context and node per sample, a single-threaded executor in a thread, and a timer at
the control rate. The timer runs on the steady (monotonic) clock, or on /clock with
`use_sim_time`. rclpy's default node clock without sim time is the system clock: a step of the
system clock (NTP, a VM's host time sync) would pause the stream for the size of the step and let
the bridge expire the commands. Subscribed state is cached with its receive time (monotonic) so that a tick
can tell stale inputs from fresh ones. Commands carry no stamp (com3_msgs JointCmd / Twist have
no header); the machine side stamps them on receipt.

SIM only: the node refuses to start outside an explicit SIM ROS domain
(`coaria.adapters.ros2.config.check_sim_domain`), and it publishes no command until it has
seen the COARIA bridge's `ext_topics_bridge_status` (transient local) with a `sim:` hardware_id.
A real external machine has no such topic, so the samples stay silent there even if the domain
variables were set wrongly (defence in depth).
"""
from __future__ import annotations

import math
import threading
import time
from pathlib import Path as FsPath

import rclpy
from com3_msgs.msg import JointCmd
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from coaria.control.front_sequence import POSITION, FrontCommand
from coaria.control.path_following import Pose2D, yaw_from_quaternion

from ...config import check_sim_domain

# The external topic set does not specify QoS; its code uses the defaults (RELIABLE, KEEP_LAST).
CMD_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                     reliability=ReliabilityPolicy.RELIABLE)
STATE_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                       reliability=ReliabilityPolicy.RELIABLE)
# the bridge's status: transient local, so a late joiner gets the latest one
STATUS_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                        reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
SIM_HARDWARE_PREFIX = "sim:"
WAITING_FOR_SIM = "waiting for the SIM bridge status"
POSE_TOPICS = ("global_pose", "odom_pose")
CONTROL_TYPE = {"position": 0, "velocity": 1}  # com3_msgs/JointCmd.control_type


def load_yaml(path: str | FsPath):
    import yaml  # python3-yaml in the ROS image
    with open(path) as f:
        return yaml.safe_load(f)


def stamp_s(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def front_cmd_msg(cmd: FrontCommand) -> JointCmd:
    """FrontCommand -> com3_msgs/JointCmd. The active array carries the values; the other two
    are zeros of the same length (as the reference excavator's ros2_control interface does)."""
    m = JointCmd()
    m.joint_name = list(cmd.names)
    m.control_type = CONTROL_TYPE[cmd.mode]
    vals = [float(v) for v in cmd.values]
    zeros = [0.0] * len(vals)
    m.position = vals if cmd.mode == POSITION else zeros
    m.velocity = zeros if cmd.mode == POSITION else vals
    m.effort = zeros
    return m


def twist_msg(v: float, w: float) -> Twist:
    m = Twist()
    m.linear.x, m.angular.z = float(v), float(w)
    return m


class ExtTopicsSampleNode:
    """Base: SIM domain check, state caches, publishers, a timer calling `tick()`."""

    def __init__(self, name: str, machine: str, *, rate_hz: float = 10.0,
                 pose_topic: str = "global_pose", stale_s: float = 0.5,
                 use_sim_time: bool = False, require_sim_bridge: bool = True,
                 env=None) -> None:
        if not machine.replace("_", "").isalnum():
            raise ValueError(f"invalid machine name {machine!r}")
        if not rate_hz > 0 or not stale_s > 0:
            raise ValueError("rate_hz and stale_s must be positive")
        if pose_topic not in POSE_TOPICS:
            raise ValueError(f"pose_topic must be one of {POSE_TOPICS}")
        self.domain_id = check_sim_domain(env)  # raises DomainError before touching ROS
        self.name, self.machine = name, machine
        self.rate_hz, self.pose_topic, self.stale_s = rate_hz, pose_topic, stale_s
        self.use_sim_time = use_sim_time
        self.require_sim_bridge = require_sim_bridge
        self.sim_bridge_seen = threading.Event()
        self.dropped = 0  # commands not sent before the SIM bridge status was seen
        self.context: Context | None = None
        self.node: Node | None = None
        self._lock = threading.Lock()
        self.joints: dict[str, float] = {}
        self.joints_rx: float | None = None  # monotonic receive time
        self.joints_stamp: float | None = None  # header stamp [s] (machine / sim time)
        self.pose: Pose2D | None = None
        self.pose_rx: float | None = None
        self.finished = threading.Event()
        self._stopping = threading.Event()  # set by halt(): no tick runs after it
        self._tick_lock = threading.Lock()  # held while a tick runs
        self.status = "starting"
        self.ticks = 0
        self.last_tick: float | None = None

    def topic(self, leaf: str) -> str:
        return f"/{self.machine}/{leaf}"

    # ------------------------------------------------------------ lifecycle
    def start(self):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain_id,
                   signal_handler_options=SignalHandlerOptions.NO)
        overrides = [Parameter("use_sim_time", Parameter.Type.BOOL, True)] \
            if self.use_sim_time else []
        self.node = Node(self.name, context=self.context, parameter_overrides=overrides)
        n = self.node
        self.pub_cmd_vel = n.create_publisher(Twist, self.topic("cmd_vel"), CMD_QOS)
        self.pub_front = n.create_publisher(JointCmd, self.topic("front_cmd"), CMD_QOS)
        n.create_subscription(JointState, self.topic("joint_states"), self._on_joints,
                              STATE_QOS)
        n.create_subscription(Odometry, self.topic(self.pose_topic), self._on_pose, STATE_QOS)
        n.create_subscription(DiagnosticStatus, self.topic("ext_topics_bridge_status"),
                              self._on_status, STATUS_QOS)
        # steady clock in wall-clock mode: system clock steps must not pause the command stream
        clock = None if self.use_sim_time else Clock(clock_type=ClockType.STEADY_TIME)
        n.create_timer(1.0 / self.rate_hz, self._on_timer, clock=clock)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(n)
        self._spin = threading.Thread(target=self._spin_loop, name=f"{self.name}-executor",
                                      daemon=True)
        self._spin.start()
        return self

    def _spin_loop(self) -> None:
        try:
            self.executor.spin()
        except Exception:  # context shut down while spinning
            if self.context is not None and self.context.ok():
                raise

    def halt(self, status: str | None = None) -> None:
        """Stop ticking: waits for a running tick, and no later tick publishes. `status`
        (e.g. "timeout") replaces the status unless the run had already finished."""
        self._stopping.set()
        with self._tick_lock:
            if status is not None and not self.finished.is_set():
                self.status = status

    def stop(self) -> None:
        if self.context is None:
            return
        self.halt()  # the final command below is the last one this node sends
        try:
            self.on_stop()
        except Exception as e:  # noqa: BLE001 - best effort: the context may be shutting down
            self.node.get_logger().warning(f"final command not sent: {e}")
        time.sleep(0.1)  # let DDS deliver the final command before the node goes away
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
    def _on_joints(self, msg: JointState) -> None:
        now = time.monotonic()
        with self._lock:
            for name, pos in zip(msg.name, msg.position):  # by name, never by index
                if math.isfinite(pos):
                    self.joints[name] = float(pos)
            self.joints_rx, self.joints_stamp = now, stamp_s(msg)

    def _on_status(self, msg: DiagnosticStatus) -> None:
        if msg.hardware_id.startswith(SIM_HARDWARE_PREFIX):
            self.sim_bridge_seen.set()

    def _may_send(self) -> bool:
        if self.require_sim_bridge and not self.sim_bridge_seen.is_set():
            self.dropped += 1
            return False
        return True

    def _on_pose(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = Pose2D(float(p.x), float(p.y), yaw_from_quaternion(q.x, q.y, q.z, q.w))
        if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw)):
            return
        with self._lock:
            self.pose, self.pose_rx = pose, time.monotonic()

    def fresh_pose(self) -> Pose2D | None:
        with self._lock:
            if self.pose_rx is None or time.monotonic() - self.pose_rx > self.stale_s:
                return None
            return self.pose

    def fresh_joints(self, names) -> tuple[float, dict[str, float]] | None:
        """(time [s], positions) if every name was received recently. Time = the
        joint_states header stamp (the machine clock; simulation time on the bridge), so that
        reference profiles follow the simulation also when it runs slower than real time."""
        with self._lock:
            if self.joints_rx is None or time.monotonic() - self.joints_rx > self.stale_s:
                return None
            if any(j not in self.joints for j in names):
                return None
            return self.joints_stamp, {j: self.joints[j] for j in names}

    # ------------------------------------------------------------ outputs
    def send_twist(self, v: float, w: float) -> None:
        if self._may_send():
            self.pub_cmd_vel.publish(twist_msg(v, w))

    def send_front(self, cmd: FrontCommand) -> None:
        if self._may_send():
            self.pub_front.publish(front_cmd_msg(cmd))

    # ------------------------------------------------------------ control
    def _on_timer(self) -> None:
        with self._tick_lock:
            if self._stopping.is_set():
                return
            if self.require_sim_bridge and not self.sim_bridge_seen.is_set():
                self.status = WAITING_FOR_SIM
                return
            now = time.monotonic()
            dt = 1.0 / self.rate_hz if self.last_tick is None else now - self.last_tick
            self.last_tick = now
            self.ticks += 1
            self.tick(dt)

    def tick(self, dt: float) -> None:  # pragma: no cover - overridden
        raise NotImplementedError

    def on_stop(self) -> None:
        """Called on stop: subclasses send a final zero / hold command."""

    def finish(self, status: str) -> None:
        self.status = status
        self.finished.set()
