"""A machine package over the SIM bridge (docs/extending/tutorial_own_machine.md).
Runs in the coaria:ros2-genesis image (scripts/ros2_simple_teleop.sh test
tests/test_ros2_machine_package.py, with or without COARIA_MACHINE_DIR); skipped where rclpy /
coaria_msgs or Genesis is missing.

The sample package examples/machine_package/sample_excavator (on COARIA_MACHINE_PATH: the
mounted /machines when set, else the repository's examples): the Genesis bridge in
ros2_realtime with the package's own converter (`--joint-converter package`; its sensor suite
too where coaria_io_msgs is installed),
the teleop relay, and standard messages as `ros2 topic pub` sends them. Thresholds are loose
sanity bounds of provisional simulation values."""
import os
import threading
import time
from pathlib import Path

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
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs) or Genesis "
                                f"not available: {MISSING}")

NAME = "sample_excavator"
EXAMPLES = Path(__file__).resolve().parents[1] / "examples" / "machine_package"
SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}


@pytest.fixture(autouse=True)
def env(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)
    if not os.environ.get("COARIA_MACHINE_PATH"):
        monkeypatch.setenv("COARIA_MACHINE_PATH", str(EXAMPLES))


def _spin(node, ctx):
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    return ex, th


def test_bridge_hosts_the_package_with_its_converter():
    print(f"\nCOARIA_MACHINE_PATH={os.environ['COARIA_MACHINE_PATH']}")
    try:  # the suite's topics need coaria_io_msgs (image coaria:ros2-mio), not in ros2-genesis
        import coaria_io_msgs  # noqa: F401
        suite = {"sensor_suite": "sample_excavator_basic/0.1"}
    except ImportError:
        suite = {}
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, backend="genesis", model=NAME, machine=NAME,
                       joint_converter="package", **suite)
    with SimBridge(cfg) as br, SimpleTeleop(NAME, NAME, timeout_s=0.5) as relay:
        assert relay.schema.id == "sample_excavator_cmd/0.1"
        ctx = Context()
        rclpy.init(context=ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        node = Node("coaria_test_machine_package", context=ctx)
        twist = node.create_publisher(Twist, f"/{NAME}/cmd_vel", 10)
        joint = node.create_publisher(JointState, f"/{NAME}/joint_cmd", 10)
        lock, last = threading.Lock(), {}

        def on_fb(m):
            with lock:
                last["fb"] = m
        node.create_subscription(MachineFeedbackMsg, f"/{NAME}/feedback", on_fb, FEEDBACK_QOS)
        ex, th = _spin(node, ctx)

        def out():
            with lock:
                fb = last.get("fb")
            return fb, (dict(zip(fb.names, fb.values, strict=True)) if fb else {})

        def pub_for(seconds, tw=None, js=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if tw is not None:
                    m = Twist()
                    m.linear.x, m.angular.z = tw
                    twist.publish(m)
                if js is not None:
                    joint.publish(JointState(name=[js[0]], velocity=[js[1]]))
                time.sleep(0.1)
        try:
            end = time.monotonic() + 60
            while time.monotonic() < end and not (out()[0] and out()[0].last_sequence >= 0):
                time.sleep(0.05)
            fb, _ = out()
            assert fb is not None and fb.schema_id == "sample_excavator_cmd/0.1"
            pub_for(3.0, tw=(0.6, 0.0))
            fb, o = out()
            v = (o["track_left_velocity"] + o["track_right_velocity"]) / 2 * 0.15
            print(f"cmd_vel 0.6 m/s for 3 s -> track speed {v:.3f} m/s")
            assert fb.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
            assert abs(v - 0.6) < 0.2
            q0 = o["boom_joint_position"]
            # lever full down: the boom's -0.4 rad/s (the start pose 0.4 is near the upper limit)
            pub_for(2.0, js=("boom_lever", -1.0))
            _, o = out()
            q1 = o["boom_joint_position"]
            print(f"joint_cmd boom_lever -1.0 for 2 s -> boom {q0:.3f} -> {q1:.3f} rad")
            assert q0 - q1 > 0.4 * 0.4 * 2.0
            fb, _ = out()
            assert fb.commands_rejected == 0, fb.last_reject_reason
            assert br.failed is None
        finally:
            ex.shutdown(timeout_sec=2.0)
            th.join(timeout=5.0)
            node.destroy_node()
            rclpy.shutdown(context=ctx)


# the wheel-loader and dump-truck samples: their converters are
# COARIA's samples (sample_wl_drive / sample_skid_drive); feedback names of the joint schema
PEERS = {
    "sample_wheel_loader": {
        "schema": "sample_wl_drive/0.1", "wheels": ("wheel_rl_joint", "wheel_rr_joint",
                                                     "wheel_fl_joint", "wheel_fr_joint"),
        "radius": 0.6, "joint": ("boom_joint", "boom_rate", 0.3)},
    "sample_dump_truck": {
        "schema": "sample_skid_drive/0.1", "wheels": ("wheel_0_left", "wheel_0_right",
                                                       "wheel_1_left", "wheel_1_right"),
        "radius": 0.45, "joint": ("bed_joint", "bed_joint_rate", -0.2)},
}


@pytest.mark.parametrize("name", sorted(PEERS))
def test_bridge_hosts_the_wheel_loader_and_truck_samples(name):
    p = PEERS[name]
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, backend="genesis", model=name, machine=name,
                       joint_converter="package", grain_pool=0)
    with SimBridge(cfg) as br, SimpleTeleop(name, name, timeout_s=0.5) as relay:
        assert relay.schema.id == p["schema"]
        ctx = Context()
        rclpy.init(context=ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        node = Node("coaria_test_machine_package_peer", context=ctx)
        twist = node.create_publisher(Twist, f"/{name}/cmd_vel", 10)
        joint = node.create_publisher(JointState, f"/{name}/joint_cmd", 10)
        lock, last = threading.Lock(), {}

        def on_fb(m):
            with lock:
                last["fb"] = m
        node.create_subscription(MachineFeedbackMsg, f"/{name}/feedback", on_fb, FEEDBACK_QOS)
        ex, th = _spin(node, ctx)

        def out():
            with lock:
                fb = last.get("fb")
            return fb, (dict(zip(fb.names, fb.values, strict=True)) if fb else {})

        def pub_for(seconds, tw=None, js=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if tw is not None:
                    m = Twist()
                    m.linear.x, m.angular.z = tw
                    twist.publish(m)
                if js is not None:
                    joint.publish(JointState(name=[js[0]], velocity=[js[1]]))
                time.sleep(0.1)
        try:
            end = time.monotonic() + 120
            while time.monotonic() < end and not (out()[0] and out()[0].last_sequence >= 0):
                time.sleep(0.05)
            fb, _ = out()
            assert fb is not None and fb.schema_id == p["schema"]
            pub_for(3.0, tw=(1.0, 0.0))
            fb, o = out()
            v = sum(o[f"{w}_velocity"] for w in p["wheels"]) / len(p["wheels"]) * p["radius"]
            print(f"{name}: cmd_vel 1.0 m/s for 3 s -> wheel speed {v:.3f} m/s")
            assert fb.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
            assert abs(v - 1.0) < 0.4
            jn, ch, rate = p["joint"]
            q0 = o[f"{jn}_position"]
            pub_for(2.0, js=(ch, rate))
            _, o = out()
            q1 = o[f"{jn}_position"]
            print(f"{name}: joint_cmd {ch} {rate} for 2 s -> {jn} {q0:.3f} -> {q1:.3f} rad")
            assert (q1 - q0) * (1 if rate > 0 else -1) > abs(rate) * 2.0 * 0.5
            fb, _ = out()
            assert fb.commands_rejected == 0, fb.last_reject_reason
            assert br.failed is None
        finally:
            ex.shutdown(timeout_sec=2.0)
            th.join(timeout=5.0)
            node.destroy_node()
            rclpy.shutdown(context=ctx)
