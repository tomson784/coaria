"""Standard-message teleop sample over the SIM bridge (docs/ros2.md §19). Runs in the
coaria:ros2-genesis image (scripts/ros2_simple_teleop.sh test); skipped where rclpy /
coaria_msgs or Genesis is missing.

Per CAD machine: the Genesis bridge in ros2_realtime (RTF 1, CPU) with the model's sample joint
converter, the relay (`SimpleTeleop`) and a test node that publishes only standard messages
(geometry_msgs/Twist on cmd_vel, sensor_msgs/JointState on joint_cmd), as `ros2 topic pub`
would. Checks: the drives follow the Twist, a work joint follows the JointState velocity, and
both go back to 0 after the input timeout. Thresholds are loose sanity bounds of provisional
simulation values, not machine data."""
import threading
import time
from types import SimpleNamespace

import pytest

try:  # any ImportError means "no ROS here" / "no Genesis here"
    import genesis  # noqa: F401
    import rclpy
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from geometry_msgs.msg import Twist
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState

    from coaria.adapters.ros2.bridge import FEEDBACK_QOS, SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    from coaria.adapters.ros2.samples.simple_teleop import SimpleTeleop
    from coaria.adapters.ros2.samples.teleop_mapping import (
        DEFAULT_CONVERTERS,
        DEFAULT_NAMESPACES,
    )
    from coaria.robots.cad_models import CAD_MODELS
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs) or Genesis "
                                f"not available: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
# work joint and velocity (rad/s) moved by joint_cmd; signs that move away from the start pose
# (cad_truck: a negative bed rate raises the bed)
JOINT_MOVE = {"cad_wl": ("boom_joint", 0.2), "cad_backhoe": ("swing_joint", 0.3),
              "cad_backhoe20": ("swing_joint", 0.3), "cad_dozer": ("blade_lift_joint", 0.1),
              "cad_truck": ("bed_joint", -0.15)}
SPEED = 0.8  # m/s forward on cmd_vel (within every machine's sample range)


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


class Operator:
    """What `ros2 topic pub` does: standard messages only; plus a feedback cache."""

    def __init__(self, ns):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("coaria_test_teleop_operator", context=self.ctx)
        self.twist = self.node.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
        self.joint = self.node.create_publisher(JointState, f"/{ns}/joint_cmd", 10)
        self.lock = threading.Lock()
        self.fb = None
        self.node.create_subscription(MachineFeedbackMsg, f"/{ns}/feedback", self._on_fb,
                                      FEEDBACK_QOS)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _on_fb(self, m):
        with self.lock:
            self.fb = m

    def latest(self):
        with self.lock:
            return self.fb

    def out(self):
        fb = self.latest()
        return dict(zip(fb.names, fb.values, strict=True))

    def pub_for(self, seconds, twist=None, joint=None, rate=10.0):
        """Publish at `rate` Hz for `seconds` (wall clock), as `ros2 topic pub -r 10`."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if twist is not None:
                m = Twist()
                m.linear.x, m.angular.z = twist
                self.twist.publish(m)
            if joint is not None:
                self.joint.publish(JointState(name=[joint[0]], velocity=[joint[1]]))
            time.sleep(1.0 / rate)

    def wait(self, pred, timeout=30.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            fb = self.latest()
            if fb is not None and pred(fb):
                return fb
            time.sleep(0.01)
        raise AssertionError(f"timeout; last feedback: {self.latest()}")

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def test_sends_nothing_with_old_feedback(monkeypatch):
    """After a pause of the relay the timer can run before the waiting feedback is read."""
    now = [100.0]
    monkeypatch.setattr("coaria.adapters.ros2.samples.simple_teleop.time",
                        SimpleNamespace(monotonic=lambda: now[0]))
    relay = SimpleTeleop("cad_truck", ttl_s=0.3)
    sent, warned = [], []
    log = SimpleNamespace(info=lambda _t: None, warning=warned.append)
    relay.node = SimpleNamespace(get_logger=lambda: log)
    relay.pub = SimpleNamespace(publish=sent.append)

    def feedback(stamp_ns):
        relay._on_feedback(MachineFeedbackMsg(
            stamp_ns=stamp_ns, clock_domain="sim", schema_id=relay.schema.id, last_sequence=-1))
    feedback(0)
    feedback(10_000_000)
    relay._on_timer()
    assert len(sent) == 1
    for pause, warnings in ((0.16, 0), (0.5, 0), (1.1, 1)):  # a warning only after 1 s
        now[0] += pause
        relay._on_timer()
        assert len(sent) == 1 and len(warned) == warnings
        now[0] -= pause
    now[0] += 0.5
    feedback(510_000_000)
    relay._on_timer()
    assert [m.stamp_ns for m in sent] == [10_000_000, 510_000_000]
    assert [m.sequence for m in sent] == [0, 1]


def _drive_speed(relay, out):
    """Mean forward speed of the drives (m/s) from the wheel / track encoder values."""
    info = relay.info
    return sum(out[f"{w}_velocity"] for w in info.wheel_joints) / len(info.wheel_joints) \
        * info.wheel_radius


@pytest.mark.parametrize("model", ["cad_wl", "cad_backhoe", "cad_dozer", "cad_truck",
                                   "cad_backhoe20"])
def test_teleop_drives_and_moves_a_joint_then_times_out(model):
    if not CAD_MODELS[model].available():
        pytest.skip(f"assets/models ({model}) absent")
    ns = DEFAULT_NAMESPACES[model]
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, backend="genesis", model=model, machine=ns,
                       joint_converter=DEFAULT_CONVERTERS[model],
                       scenario="flat" if model == "cad_wl" else "pile")
    with SimBridge(cfg) as br, SimpleTeleop(model, ns, timeout_s=0.5) as relay:
        op = Operator(ns)
        try:
            op.wait(lambda f: f.last_sequence >= 0)  # the relay's zero commands are accepted
            # --- cmd_vel: forward
            op.pub_for(3.0, twist=(SPEED, 0.0))
            o = op.out()
            v = _drive_speed(relay, o)
            fb = op.latest()
            print(f"\n{model}: cmd_vel {SPEED} m/s for 3 s -> drive speed {v:.3f} m/s, "
                  f"applied {list(fb.applied_inputs)}")
            assert fb.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
            assert abs(v - SPEED) < 0.3 * SPEED, o
            # --- timeout: no more cmd_vel -> 0
            time.sleep(1.5)
            v0 = _drive_speed(relay, op.out())
            fb = op.latest()
            print(f"{model}: 1.5 s after the last cmd_vel -> drive speed {v0:.3f} m/s, "
                  f"applied {list(fb.applied_inputs)}")
            assert all(x == 0.0 for x in fb.applied_inputs)
            assert abs(v0) < 0.15 * SPEED
            # --- joint_cmd: one work joint
            joint, rate = JOINT_MOVE[model]
            q0 = op.out()[f"{joint}_position"]
            op.pub_for(2.0, joint=(joint, rate))
            q1 = op.out()[f"{joint}_position"]
            print(f"{model}: joint_cmd {joint} {rate} rad/s for 2 s -> {q0:.3f} -> {q1:.3f} rad")
            assert (q1 - q0) * rate > 0 and abs(q1 - q0) > 0.4 * abs(rate) * 2.0
            time.sleep(1.0)  # timeout (0.5 s) and settling
            q2 = op.out()[f"{joint}_position"]
            time.sleep(1.0)
            q3 = op.out()[f"{joint}_position"]
            print(f"{model}: after the timeout {joint} holds {q2:.3f} -> {q3:.3f} rad")
            assert abs(q3 - q2) < 0.05 * abs(rate) * 2.0 + 0.005
            fb = op.latest()
            assert fb.commands_rejected == 0, fb.last_reject_reason
            assert br.failed is None
        finally:
            op.close()


def test_teleop_clamps_instead_of_being_rejected():
    model = "cad_backhoe"
    if not CAD_MODELS[model].available():
        pytest.skip(f"assets/models ({model}) absent")
    ns = DEFAULT_NAMESPACES[model]
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, backend="genesis", model=model, machine=ns,
                       joint_converter=DEFAULT_CONVERTERS[model])
    with SimBridge(cfg) as br, SimpleTeleop(model, ns) as relay:
        op = Operator(ns)
        try:
            op.wait(lambda f: f.last_sequence >= 0)
            op.pub_for(1.0, twist=(100.0, 0.0))
            fb = op.latest()
            hi = {c.name: c.hi for c in relay.schema.inputs}["vehicle_speed"]
            names = [c.name for c in relay.schema.inputs]
            assert fb.applied_inputs[names.index("vehicle_speed")] == hi
            assert fb.commands_rejected == 0 and br.rejected == 0
        finally:
            op.close()


def test_bridge_cli_viewer_refusals(capsys):
    """bridge --viewer (§19): refused with the Mock, with cameras and with --frontend cpp, before
    anything is built (no display needed for these checks)."""
    from coaria.adapters.ros2.bridge import main
    assert main(["--viewer"]) == 2
    assert "viewer needs the Genesis backend" in capsys.readouterr().err
    assert main(["--backend", "genesis", "--viewer", "--cameras", "ego"]) == 2
    assert "not supported together with cameras" in capsys.readouterr().err
    assert main(["--backend", "genesis", "--model", "cad_backhoe", "--joint-converter",
                 "sample_skid_drive", "--viewer", "--frontend", "cpp"]) == 2
    assert "--frontend cpp has no --viewer" in capsys.readouterr().err
