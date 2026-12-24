"""Machine I/O nodes through ROS, Mock backend: controller node (realtime and
lockstep), sha refusal, samples (localizer + path follower + implement sequence) in closed
loop, and the ground-truth isolation of the algorithm nodes on the live graph.

Runs in the coaria:ros2-mio container (scripts/ros2_machine_io.sh test)."""
import threading
import time
from pathlib import Path

import pytest

# Skip by marker, not by a module-level pytest.skip: in the ROS images the launch_testing
# pytest plugin turns a module-level skip into a skip of the whole session (see
# tests/test_ros2_genesis.py).
try:  # any ImportError means "no ROS / no coaria_io_msgs here"
    import coaria_io_msgs.msg  # noqa: F401
    import coaria_msgs.msg  # noqa: F401
    import rclpy
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.clock import ClockType
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    from coaria.adapters.ros2.bridge import FEEDBACK_QOS, SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    from coaria.adapters.ros2.machine_io.controller_node import ControllerNode
    from coaria.adapters.ros2.machine_io.convert import ns_to_time
    from coaria.adapters.ros2.machine_io.node import INTENT_QOS
    from coaria.adapters.ros2.machine_io.safe import safe_subscribe
    from coaria.adapters.ros2.machine_io.samples.gnss_localizer import LocalizerNode
    from coaria.adapters.ros2.machine_io.samples.implement_sequence import (
        ImplementSequenceNode,
        load_cycle,
    )
    from coaria.adapters.ros2.machine_io.samples.path_follower import PathFollowerNode
    from coaria.adapters.ros2.mapping import command_to_msg
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytest.importorskip("yaml")

from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.contracts import ClockDomain, Stamp
from coaria.machine_io import MachineIoBackend, load_bound, make_controller
from coaria.machines.wheel_loader_io import INTENT_SCHEMA

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs + "
                                f"coaria_io_msgs) not available: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
PROFILE = "wl_ecu_example"
P, SUITE = load_bound(PROFILE)
EVAL_TOPIC = "/coaria_eval/wheel_loader/ground_truth/odom"


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)
    monkeypatch.delenv("COARIA_EVAL_GT", raising=False)


def wait_for(pred, timeout=5.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.01)
    raise AssertionError(f"timeout waiting for {what}")


class Probe:
    """Test node: feedback recorder, twist publisher, graph queries."""

    def __init__(self):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("coaria_mio_probe", context=self.ctx)
        self.fb = []
        self.node.create_subscription(MachineFeedbackMsg, "/wheel_loader/feedback",
                                      self.fb.append, FEEDBACK_QOS)
        self.twist = self.node.create_publisher(TwistStamped, "/wheel_loader/intent/twist",
                                                INTENT_QOS)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def out(self, name):
        f = self.fb[-1]
        return P.raw.named(tuple(f.values), outputs=True)[name]

    def send_twist(self, v, w):
        m = TwistStamped()
        m.header.stamp = ns_to_time(self.fb[-1].stamp_ns)  # simulation time of the machine
        m.twist.linear.x, m.twist.angular.z = v, w
        self.twist.publish(m)

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def io_config(**kw):
    return BridgeConfig(machine_io_profile=PROFILE, **kw)


# ------------------------------------------------------------------ controller, realtime
def test_controller_realtime_twist_moves_and_stale_intent_holds():
    with SimBridge(io_config(mode=BridgeMode.REALTIME)), \
            ControllerNode("wheel_loader", PROFILE) as enc:
        pr = Probe()
        try:
            wait_for(lambda: pr.fb and enc.ready, 5.0, "controller ready")
            sources = []
            enc.on_command = lambda raw, info, fb: sources.append(info.source)
            for _ in range(60):  # 3 s of 1.5 m/s at 20 Hz
                pr.send_twist(1.5, 0.0)
                time.sleep(0.05)
            assert pr.out("vehicle_speed") > 0.5
            assert sources.count("intent") > 30
            fb = pr.fb[-1]
            assert fb.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
            assert fb.commands_rejected == 0
            n = len(sources)
            time.sleep(0.6)  # no intent: hold within the intent ttl (0.3 s) + one period
            tail = sources[n:]
            assert tail and tail[-1] == "hold" and tail.count("hold") >= len(tail) - 8
            applied = P.raw.named(tuple(pr.fb[-1].applied_inputs))
            assert applied["brake_pct"] > 0 and applied["accel_pedal_pct"] == 0.0
            assert pr.fb[-1].command_state == MachineFeedbackMsg.COMMAND_ACTIVE  # held, sent
            st = enc.status_values()
            assert st["intent_entry.accepted_drive"] >= 50
        finally:
            pr.close()


def test_controller_status_on_new_and_deprecated_topic():
    """Contract 0.4.0: the node is `coaria_controller_<machine>` and publishes its status on
    `<ns>/controller_status`; during 0.4.x the identical status also goes to the deprecated
    `<ns>/encoder_status`."""
    from diagnostic_msgs.msg import DiagnosticStatus
    with SimBridge(io_config(mode=BridgeMode.REALTIME)), \
            ControllerNode("wheel_loader", PROFILE) as ctl:
        pr = Probe()
        got = {"controller_status": [], "encoder_status": []}
        for leaf, lst in got.items():
            pr.node.create_subscription(DiagnosticStatus, f"/wheel_loader/{leaf}", lst.append,
                                        FEEDBACK_QOS)
        try:
            assert ctl.node.get_name() == "coaria_controller_wheel_loader"
            wait_for(lambda: all(got.values()), 5.0, "status on both topics")
            a, b = got["controller_status"][-1], got["encoder_status"][-1]
            assert a.name == b.name == "coaria_controller_wheel_loader"
            assert {k.key for k in a.values} == {k.key for k in b.values}
        finally:
            pr.close()


def test_encoder_node_shim_module_runs():
    """`python -m coaria.adapters.ros2.machine_io.encoder_node` still works (deprecated)."""
    import subprocess
    import sys
    r = subprocess.run([sys.executable, "-m", "coaria.adapters.ros2.machine_io.encoder_node",
                        "--help"], check=False, capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr
    assert "controller node" in r.stdout
    assert "encoder_node is deprecated" in r.stderr
    import importlib
    sys.modules.pop("coaria.adapters.ros2.machine_io.encoder_node", None)
    with pytest.warns(DeprecationWarning, match="controller_node"):
        mod = importlib.import_module("coaria.adapters.ros2.machine_io.encoder_node")
    assert mod.EncoderNode is ControllerNode


def test_io_node_timers_run_on_the_steady_clock():
    """IoClientNode's status timer must not follow system clock steps."""
    steps, loops = load_cycle(str(ROOT / "examples/ros2_machine_io/implement_cycle.yaml"))
    nodes = [ControllerNode("wheel_loader", PROFILE), LocalizerNode("wheel_loader", PROFILE),
             ImplementSequenceNode("wheel_loader", PROFILE, steps, loops=loops)]
    try:
        for n in nodes:
            n.start()
            types = [t.clock.clock_type for t in n.node.timers]
            assert types and all(t == ClockType.STEADY_TIME for t in types), (n, types)
    finally:
        for n in nodes:
            n.stop()


def test_controller_refuses_on_sha_mismatch(tmp_path):
    text = (ROOT / "configs/machine_io/profiles/wl_ecu_example.yaml").read_text("utf-8")
    other = tmp_path / "wl_ecu_example.yaml"
    changed = text.replace('doc: "', 'doc: "changed ', 1)
    assert changed != text
    other.write_text(changed, "utf-8")
    with SimBridge(io_config(mode=BridgeMode.REALTIME)), \
            ControllerNode("wheel_loader", str(other)) as enc:
        pr = Probe()
        try:
            wait_for(lambda: "mismatch" in enc.info_state, 5.0, "info")
            time.sleep(0.5)
            assert not enc.ready and enc.commands_sent == 0
            assert pr.fb[-1].commands_received == 0
            # review fix: frames are not kept while the contract is not confirmed
            wait_for(lambda: enc.frames_dropped > 0, 5.0, "sensor frames")
            assert len(enc._frames) == 0
        finally:
            pr.close()


def test_controller_refuses_on_unexpected_sha():
    with SimBridge(io_config(mode=BridgeMode.REALTIME)), \
            ControllerNode("wheel_loader", PROFILE, expect_sha="0" * 64) as enc:
        wait_for(lambda: enc.info_state != "waiting for machine_io/info", 5.0, "info")
        time.sleep(0.3)
        assert not enc.ready and "expected" in enc.info_state and enc.commands_sent == 0


# ------------------------------------------------------------------ controller, lockstep
def test_controller_lockstep_equals_direct_path():
    steps = 200
    intent_values = {"vehicle_velocity": 1.2, "yaw_rate": 0.15, "boom_velocity": 0.1}
    # direct path (no reset: the bridge does not reset either, same epoch and sensor seeds)
    be = MachineIoBackend(MockMachineBackend(), P, SUITE)
    be.connect()
    obs = be.observe()
    enc = make_controller(P, SUITE)
    state = enc.init()
    intent = INTENT_SCHEMA.command(obs.stamp, obs.stamp.ns + 10**12, 0, **intent_values)
    direct = []
    for _ in range(steps):
        state, raw, _ = enc.encode(state, intent, obs.machine, obs.sensors, obs.stamp)
        direct.append(raw.values)
        be.send_command(raw)
        obs = be.step(be.ticks_per_command)
    # ROS: lockstep bridge + lockstep controller node, the same intent on <ns>/intent
    with SimBridge(io_config(mode=BridgeMode.LOCKSTEP)) as br:
        node = ControllerNode("wheel_loader", PROFILE, drive="lockstep", steps=steps)
        st = Stamp(0, ClockDomain.SIM, br.backend.observe().stamp.epoch)
        node.set_epoch(st.epoch)
        node._on_intent(command_to_msg(INTENT_SCHEMA.command(st, 10**12, 0, **intent_values)))
        ros = []
        node.on_command = lambda raw, info, fb: ros.append(raw.values)
        with node:
            wait_for(lambda: node.steps >= steps, 60.0, "lockstep steps")
        assert node.step_failures == 0
    assert len(ros) == steps
    assert ros == direct  # identical RAW sequences (values compared exactly)
    assert node.state.counts["intent"] >= steps - 1 and node.state.counts["fallback"] <= 1


def test_controller_lockstep_joins_a_bridge_that_has_stepped():
    """Review fix: the controller compares per-step differences against the latched sync marker,
    so it works on a bridge another client has stepped already (before: 10 s timeout)."""
    from coaria_msgs.srv import Step
    with SimBridge(io_config(mode=BridgeMode.LOCKSTEP)):
        pr = Probe()
        try:
            cli = pr.node.create_client(Step, "/wheel_loader/step")
            assert cli.wait_for_service(timeout_sec=10.0)
            for _ in range(8):
                fut = cli.call_async(Step.Request(ticks=5))
                wait_for(fut.done, 10.0, "probe step")
                assert fut.result().success
        finally:
            pr.close()
        node = ControllerNode("wheel_loader", PROFILE, drive="lockstep", steps=20)
        with node:
            wait_for(lambda: node.steps >= 20 or node.lockstep_error, 60.0, "lockstep steps")
        assert node.lockstep_error == "" and node.steps >= 20 and node.step_failures == 0


# ------------------------------------------------------------------ samples, closed loop
def test_samples_closed_loop_and_no_ground_truth_subscription(monkeypatch):
    monkeypatch.setenv("COARIA_EVAL_GT", "1")  # GT on the eval topic for this test's check
    steps, loops = load_cycle(str(ROOT / "examples/ros2_machine_io/implement_cycle.yaml"))
    cfg = io_config(mode=BridgeMode.REALTIME, real_time_factor=3.0, publish_eval_gt=True)
    with SimBridge(cfg):
        nodes = [ControllerNode("wheel_loader", PROFILE), LocalizerNode("wheel_loader", PROFILE),
                 PathFollowerNode("wheel_loader", [(0, 0), (20, 0), (20, 20)]),
                 ImplementSequenceNode("wheel_loader", PROFILE, steps, loops=loops)]
        pr = Probe()
        gt = []
        pr.node.create_subscription(Odometry, EVAL_TOPIC, gt.append, 100)
        try:
            for n in nodes:
                n.start()
            loc, fol, imp = nodes[1], nodes[2], nodes[3]
            wait_for(lambda: fol.done and imp.last is not None and imp.last.done, 60.0,
                     "path and implement sequence done")
            # the graph: the eval topic has exactly one subscriber (this probe), and no
            # algorithm node subscribes below /coaria_eval
            assert pr.node.count_subscribers(EVAL_TOPIC) == 1
            for n in nodes:
                subs = pr.node.get_subscriber_names_and_types_by_node(n.node.get_name(), "/")
                assert subs and not [t for t, _ in subs if t.startswith("/coaria_eval")]
            # evaluation only: final truth near the goal, sample localizer near the truth
            g = gt[-1].pose.pose.position
            # the follower stops inside goal_tolerance, or past the end of the path within
            # lookahead_min (an articulated loader with a 5 m minimum radius often ends that
            # way after the corner); then it coasts a little: bound = lookahead_min + 0.5 m
            bound = fol.params.lookahead_min + 0.5
            assert ((g.x - 20.0) ** 2 + (g.y - 20.0) ** 2) ** 0.5 < bound
            assert ((loc.pose.x - g.x) ** 2 + (loc.pose.y - g.y) ** 2) ** 0.5 < 0.5
            with pytest.raises(ValueError):
                safe_subscribe(pr.node, Odometry, EVAL_TOPIC, lambda m: None, 10)
        finally:
            for n in nodes:
                n.stop()
            pr.close()
