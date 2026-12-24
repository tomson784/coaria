"""ext_topics sample nodes through ROS 2 against a fake external machine (no bridge, no simulator).

Runs in the ext_topics ROS 2 image (scripts/ros2_ext_topics.sh test); skipped where rclpy or com3_msgs
is not importable (e.g. the host .venv). The fake machine is a kinematic test model in this
process (coaria.control.path_following / front_sequence models) that speaks the external topics:
it subscribes `cmd_vel` and `front_cmd` (by joint name, mode fixed like the bridge's
front_control_mode, command TTL) and publishes `joint_states`, `odom_pose`, `global_pose`.
The end-to-end run against the real external topic bridge is a separate test.
"""
import math
import threading
import time

import pytest

try:  # any ImportError means "no ROS / com3_msgs here"
    import com3_msgs.msg  # noqa: F401
    import rclpy
except ImportError as e:
    pytest.skip(f"ROS 2 (rclpy + com3_msgs) not available: {e}", allow_module_level=True)

from com3_msgs.msg import JointCmd
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from coaria.adapters.ros2.config import DomainError
from coaria.adapters.ros2.ext_topics.samples import dig_and_drive, front_controller, path_follower
from coaria.adapters.ros2.ext_topics.samples.dig_and_drive import DigAndDriveNode
from coaria.adapters.ros2.ext_topics.samples.front_controller import (
    FrontControllerNode,
    FrontRunner,
)
from coaria.adapters.ros2.ext_topics.samples.node import (
    CMD_QOS,
    STATE_QOS,
    STATUS_QOS,
    WAITING_FOR_SIM,
    front_cmd_msg,
)
from coaria.adapters.ros2.ext_topics.samples.path_follower import PathDriver, PathFollowerNode
from coaria.control.front_sequence import (
    EXCAVATOR_JOINTS,
    POSITION,
    VELOCITY,
    WHEEL_LOADER_JOINTS,
    FrontCommand,
    JointModel,
    SequenceStep,
    make_sequencer,
)
from coaria.control.path_following import (
    ArticulatedModel,
    PathFollowerParams,
    Pose2D,
    UnicycleModel,
)

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
EXC_HOME = {"swing_joint": 0.0, "boom_joint": -0.4, "arm_joint": 1.6, "bucket_joint": 1.2}
WL_HOME = {"lift_joint": 0.0, "tilt_joint": 0.0}
FAKE_START = Pose2D(2.0, -1.0, 0.5)


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


class FakeExtTopicsMachine:
    """External topic speaker over kinematic test models, 50 Hz, wall clock."""

    def __init__(self, machine: str, *, kind: str = "excavator", vehicle: str = "crawler",
                 front_mode: str = POSITION, start: Pose2D = FAKE_START,
                 ttl: float = 0.3, rate: float = 50.0, odom_offset=(0.0, 0.0),
                 sim_status: bool = True) -> None:
        self.sim_status = sim_status
        self.machine, self.front_mode, self.ttl, self.dt = machine, front_mode, ttl, 1.0 / rate
        joints, home = (EXCAVATOR_JOINTS, EXC_HOME) if kind == "excavator" else \
            (WHEEL_LOADER_JOINTS, WL_HOME)
        self.joints = JointModel(joints, home)
        self.base = ArticulatedModel(start) if vehicle == "articulated" else \
            UnicycleModel(start, max_speed=1.5, max_yaw_rate=0.5)
        self.start_pose = start
        self.odom_offset = odom_offset
        self._lock = threading.Lock()
        self._twist = (0.0, 0.0, -math.inf)
        self._front: dict[str, tuple[float, float]] = {}  # joint -> (value, receive time)
        self.t = 0.0
        self.twists: list[tuple[float, float]] = []
        self.front_msgs: list[JointCmd] = []

    def start(self):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=42,
                   signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node(f"fake_ext_topics_{self.machine}", context=self.context)
        n.create_subscription(Twist, f"/{self.machine}/cmd_vel", self._on_twist, CMD_QOS)
        n.create_subscription(JointCmd, f"/{self.machine}/front_cmd", self._on_front, CMD_QOS)
        self.pub_js = n.create_publisher(JointState, f"/{self.machine}/joint_states", STATE_QOS)
        self.pub_g = n.create_publisher(Odometry, f"/{self.machine}/global_pose", STATE_QOS)
        self.pub_o = n.create_publisher(Odometry, f"/{self.machine}/odom_pose", STATE_QOS)
        self._status_pubs = []
        if self.sim_status:  # what the COARIA bridge announces; samples wait for it
            self.announce(self.machine)
        # steady clock, like the samples: a system clock step would freeze the fake
        n.create_timer(self.dt, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.ex = SingleThreadedExecutor(context=self.context)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()
        return self

    def announce(self, ns: str) -> None:
        """Publish a SIM bridge status (transient local) on /<ns>/ext_topics_bridge_status."""
        pub = self.node.create_publisher(DiagnosticStatus, f"/{ns}/ext_topics_bridge_status",
                                         STATUS_QOS)
        pub.publish(DiagnosticStatus(name="fake", hardware_id="sim:fake"))
        self._status_pubs.append(pub)

    def _spin(self):
        try:
            self.ex.spin()
        except Exception:
            if self.context.ok():
                raise

    def stop(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        if self.context.ok():
            rclpy.shutdown(context=self.context)

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()

    def _on_twist(self, m: Twist) -> None:
        with self._lock:
            self._twist = (m.linear.x, m.angular.z, time.monotonic())
            self.twists.append((m.linear.x, m.angular.z))

    def _on_front(self, m: JointCmd) -> None:  # by name; control_type ignored (as the bridge)
        arr = m.position if self.front_mode == POSITION else m.velocity
        now = time.monotonic()
        with self._lock:
            self.front_msgs.append(m)
            for name, v in zip(m.joint_name, arr):
                if name in self.joints.joints:
                    self._front[name] = (float(v), now)

    def _tick(self) -> None:
        now = time.monotonic()
        with self._lock:
            v, w, rx = self._twist
            front = dict(self._front)
        if now - rx > self.ttl:  # expired: stop
            v = w = 0.0
        self.base.step(v, w, self.dt)
        names, vals = [], []
        for j in self.joints.joints:
            val, frx = front.get(j, (None, -math.inf))
            if val is None or now - frx > self.ttl:  # expired / none: hold
                val = self.joints.q[j] if self.front_mode == POSITION else 0.0
            names.append(j)
            vals.append(val)
        self.joints.step(FrontCommand(tuple(names), tuple(vals), self.front_mode, ""), self.dt)
        self.t += self.dt
        self._publish()

    def _publish(self) -> None:
        sec = int(self.t)
        stamp = (sec, int((self.t - sec) * 1e9))
        js = JointState()
        js.header.stamp.sec, js.header.stamp.nanosec = stamp
        js.name = list(self.joints.q)
        js.position = [self.joints.q[j] for j in js.name]
        self.pub_js.publish(js)
        b = self.base
        for pub, frame, off in ((self.pub_g, "world", (0.0, 0.0)),
                                (self.pub_o, f"{self.machine}/odom_pose", self.odom_offset)):
            o = Odometry()
            o.header.stamp.sec, o.header.stamp.nanosec = stamp
            o.header.frame_id, o.child_frame_id = frame, f"{self.machine}/base_link"
            o.pose.pose.position.x, o.pose.pose.position.y = b.x + off[0], b.y + off[1]
            o.pose.pose.orientation.z = math.sin(b.yaw / 2)
            o.pose.pose.orientation.w = math.cos(b.yaw / 2)
            pub.publish(o)

    @property
    def pose(self) -> Pose2D:
        return self.base.pose


def wait(ev: threading.Event, timeout: float) -> bool:
    return ev.wait(timeout)


# ------------------------------------------------------------------ message mapping
def test_front_cmd_msg_fills_the_active_array():
    c = FrontCommand(("boom_joint", "arm_joint"), (0.1, 1.2), POSITION, "x")
    m = front_cmd_msg(c)
    assert list(m.joint_name) == ["boom_joint", "arm_joint"] and m.control_type == 0
    assert list(m.position) == pytest.approx([0.1, 1.2])
    assert list(m.velocity) == [0.0, 0.0] and list(m.effort) == [0.0, 0.0]
    m = front_cmd_msg(FrontCommand(("lift_joint",), (-0.2,), VELOCITY, "x"))
    assert m.control_type == 1 and list(m.velocity) == pytest.approx([-0.2])
    assert list(m.position) == [0.0]


def test_samples_refuse_non_sim_domain(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    with pytest.raises(DomainError):
        PathFollowerNode("exc", "0,0;1,0")
    with pytest.raises(DomainError):
        FrontControllerNode("exc", make_sequencer("excavator"))
    assert path_follower.main(["--machine", "exc", "--waypoints", "0,0;1,0"]) == 2
    assert front_controller.main(["--machine", "exc"]) == 2
    assert dig_and_drive.main(["--machine", "exc", "--waypoints", "0,0;1,0"]) == 2


# ------------------------------------------------------------------ path following
def test_path_follower_crawler_reaches_goal_in_start_frame():
    params = PathFollowerParams.crawler(cruise_speed=1.2, goal_tolerance=0.4)
    with FakeExtTopicsMachine("exc_pf") as fake:
        node = PathFollowerNode("exc_pf", [(0, 0), (3, 0), (3, 2)], params=params,
                                rate_hz=10.0)
        with node:
            assert wait(node.finished, 40.0), node.status
        assert node.status == "done"
        # start frame: (3, 2) ahead/left of the start pose (2, -1, yaw 0.5)
        s = fake.start_pose
        gx = s.x + 3 * math.cos(s.yaw) - 2 * math.sin(s.yaw)
        gy = s.y + 3 * math.sin(s.yaw) + 2 * math.cos(s.yaw)
        assert math.dist((fake.pose.x, fake.pose.y), (gx, gy)) < 0.8
        assert fake.twists[-1] == (0.0, 0.0)  # stop sent on exit
        assert max(abs(w) for _, w in fake.twists) <= params.max_yaw_rate + 1e-9


def test_path_follower_articulated_uses_odom_pose_frame():
    """odom_pose is in its own frame (offset from world here); frame 'pose' waypoints are
    interpreted in that frame."""
    params = PathFollowerParams.articulated_loader(cruise_speed=1.5, goal_tolerance=0.6)
    start = Pose2D(0.0, 0.0, 0.0)
    with FakeExtTopicsMachine("wl_pf", kind="wheel_loader", vehicle="articulated", start=start,
                          odom_offset=(10.0, 5.0)) as fake:
        node = PathFollowerNode("wl_pf", [(10, 5), (16, 5), (20, 8)], frame="pose",
                                params=params, pose_topic="odom_pose")
        with node:
            assert wait(node.finished, 40.0), node.status
        assert math.dist((fake.pose.x + 10, fake.pose.y + 5), (20, 8)) < 1.0
        for v, w in fake.twists:
            if v > 1e-6:
                assert abs(w / v) <= 1 / params.min_turn_radius + 1e-6


@pytest.mark.parametrize("sim", [False, True])
def test_sample_timer_clock(sim):
    """Steady clock without use_sim_time (system clock steps must not pause the command
    stream); the ROS clock (/clock) with it."""
    node = PathFollowerNode("clock_probe", "0,0;5,0", use_sim_time=sim)
    with node:
        types = [t.clock.clock_type for t in node.node.timers]
    assert types == [ClockType.ROS_TIME if sim else ClockType.STEADY_TIME]


def test_path_follower_sends_zero_without_pose():
    with FakeExtTopicsMachine("nopose") as fake:
        # subscribe to another machine's pose: never fresh
        node = PathFollowerNode("nopose_other", "0,0;5,0", rate_hz=20.0)
        got = []
        sub_ctx = fake.node.create_subscription(
            Twist, "/nopose_other/cmd_vel", lambda m: got.append((m.linear.x, m.angular.z)),
            CMD_QOS)
        fake.announce("nopose_other")
        with node:
            time.sleep(1.0)
            assert node.status == "waiting for pose" and not node.finished.is_set()
        fake.node.destroy_subscription(sub_ctx)
        assert got and all(g == (0.0, 0.0) for g in got)


# ------------------------------------------------------------------ front sequences
SHORT_EXC = [SequenceStep("reach", {"boom_joint": -0.2, "arm_joint": 1.0}),
             SequenceStep("swing", {"swing_joint": 0.6}),
             SequenceStep("curl", {"bucket_joint": 0.4, "swing_joint": 0.0})]


@pytest.mark.parametrize("mode", [POSITION, VELOCITY])
def test_front_controller_excavator_sequence(mode):
    with FakeExtTopicsMachine(f"exc_fc_{mode}", front_mode=mode) as fake:
        seq = make_sequencer("excavator", mode=mode, steps=SHORT_EXC)
        node = FrontControllerNode(f"exc_fc_{mode}", seq, rate_hz=10.0)
        with node:
            assert wait(node.finished, 60.0), node.status
        assert node.status == "done", node.status
        assert [p for _, p in seq.log] == ["reach", "swing", "curl", "done"]
        q = fake.joints.q
        assert q["boom_joint"] == pytest.approx(-0.2, abs=0.1)
        assert q["arm_joint"] == pytest.approx(1.0, abs=0.1)
        assert q["bucket_joint"] == pytest.approx(0.4, abs=0.1)
        assert q["swing_joint"] == pytest.approx(0.0, abs=0.1)
        m = fake.front_msgs[-1]
        assert list(m.joint_name) == list(EXCAVATOR_JOINTS)
        assert m.control_type == (0 if mode == POSITION else 1)


def test_front_controller_waits_for_joint_states_velocity_zero():
    with FakeExtTopicsMachine("fc_other", front_mode=VELOCITY) as fake:
        got = []
        fake.node.create_subscription(JointCmd, "/fc_absent/front_cmd",
                                      lambda m: got.append(list(m.velocity)), CMD_QOS)
        fake.announce("fc_absent")
        node = FrontControllerNode("fc_absent", make_sequencer("excavator", mode=VELOCITY),
                                   rate_hz=20.0)
        with node:
            time.sleep(1.0)
            assert node.status == "waiting for joint_states"
        assert got and all(v == [0.0] * 4 for v in got)


# ------------------------------------------------------------------ combined
def test_dig_and_drive_wheel_loader():
    steps = [SequenceStep("raise", {"lift_joint": 0.5}), SequenceStep("dump",
                                                                       {"tilt_joint": -0.4}),
             SequenceStep("lower", {"lift_joint": 0.0, "tilt_joint": 0.0})]
    with FakeExtTopicsMachine("wl_dd", kind="wheel_loader", vehicle="articulated") as fake:
        driver = PathDriver([(0, 0), (4, 0)],
                            PathFollowerParams.articulated_loader(cruise_speed=1.5,
                                                                  goal_tolerance=0.5))
        runner = FrontRunner(make_sequencer("wheel_loader", steps=steps))
        node = DigAndDriveNode("wl_dd", driver, runner, rate_hz=10.0)
        with node:
            assert wait(node.finished, 60.0), node.status
        assert node.status == "done"
        assert node.phase_log == ["drive", "front", "done"]
        assert fake.joints.q["lift_joint"] == pytest.approx(0.0, abs=0.1)
        # no driving while the implement runs: twist zero after the drive phase ended
        s = fake.start_pose
        moved = math.dist((fake.pose.x, fake.pose.y), (s.x, s.y))
        assert 3.0 < moved < 4.6


def test_dig_and_drive_excavator_cli_with_return(tmp_path):
    cfg = tmp_path / "dd.yaml"
    cfg.write_text("vehicle: crawler\nkind: excavator\nframe: start\nreturn: true\n"
                   "waypoints: [[0, 0], [2.5, 0]]\nparams: {cruise_speed: 1.2}\n"
                   "steps:\n  - {name: lower, targets: {boom_joint: 0.2}}\n"
                   "  - {name: raise, targets: {boom_joint: -0.4}}\n")
    with FakeExtTopicsMachine("exc_dd") as fake:
        rc = dig_and_drive.main([str(cfg), "--machine", "exc_dd", "--timeout", "90"])
        assert rc == 0
        s = fake.start_pose
        assert math.dist((fake.pose.x, fake.pose.y), (s.x, s.y)) < 0.9  # drove back
        assert fake.joints.q["boom_joint"] == pytest.approx(-0.4, abs=0.1)


class _CountingNode(PathFollowerNode):
    """No ROS started: records what the ticks and the final stop would publish."""

    def __init__(self):
        super().__init__("exc_halt", [(0, 0), (5, 0)])
        self.sent: list[tuple[float, float]] = []
        self.sim_bridge_seen.set()

    def send_twist(self, v, w):
        self.sent.append((v, w))

    def tick(self, dt):
        self.status = "track"
        self.send_twist(0.5, 0.1)


def test_halt_stops_ticks_and_keeps_timeout_status():
    n = _CountingNode()
    n._on_timer()
    assert n.sent == [(0.5, 0.1)]
    n.halt("timeout")
    n._on_timer()  # a timer tick after halt publishes nothing and keeps the status
    n.on_stop()
    assert n.sent == [(0.5, 0.1), (0.0, 0.0)] and n.status == "timeout"


def test_halt_waits_for_a_running_tick():
    n = _CountingNode()
    entered, release = threading.Event(), threading.Event()

    def slow_tick(dt):
        entered.set()
        release.wait(2.0)
        n.status = "track"
        n.send_twist(0.5, 0.0)
    n.tick = slow_tick
    th = threading.Thread(target=n._on_timer)
    th.start()
    assert entered.wait(2.0)
    halted = threading.Event()
    h = threading.Thread(target=lambda: (n.halt("timeout"), halted.set()))
    h.start()
    time.sleep(0.1)
    assert not halted.is_set()  # blocked until the tick returns
    release.set()
    th.join(2.0)
    h.join(2.0)
    n.on_stop()
    assert n.sent[-1] == (0.0, 0.0) and n.status == "timeout"


def test_halt_keeps_done():
    n = _CountingNode()
    n.finish("done")
    n.halt("timeout")
    assert n.status == "done"


def test_no_command_without_sim_bridge_status():
    n = PathFollowerNode("exc_nostatus", [(0, 0), (5, 0)])  # not started: no publishers
    n._on_timer()
    assert n.status == WAITING_FOR_SIM and n.ticks == 0
    n.send_twist(0.0, 0.0)  # dropped before touching a publisher
    assert n.dropped == 1


def test_sample_silent_on_a_machine_without_sim_status():
    """A machine that speaks the external topics but is not the COARIA SIM bridge gets no command."""
    with FakeExtTopicsMachine("exc_real", sim_status=False) as m:
        node = PathFollowerNode("exc_real", [(0, 0), (3, 0)]).start()
        try:
            time.sleep(1.5)
            assert node.status == WAITING_FOR_SIM
        finally:
            node.stop()
        assert m.twists == [] and m.front_msgs == []
