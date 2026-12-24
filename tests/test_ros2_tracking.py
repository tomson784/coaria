"""Rule-based control over ROS 2 (roadmap M4): planner -> target -> tracker -> command -> SIM
bridge (mock backend) -> feedback. Runs in the ROS 2 container (scripts/ros2_docker.sh test);
skipped where rclpy or coaria_msgs is not importable (e.g. the host .venv).

Genesis is not in the ROS image: the bridge hosts MockMachineBackend here. The tracker itself
is checked against Genesis directly (no ROS) in tests/test_target_tracking.py."""
import threading
import time

import pytest

try:  # any ImportError means "no ROS here"
    import coaria_msgs.msg  # noqa: F401
    import rclpy  # noqa: F401
except ImportError as e:
    pytest.skip(f"ROS 2 (rclpy + coaria_msgs) not available: {e}", allow_module_level=True)

from coaria_msgs.msg import MachineCommand as MachineCommandMsg

from coaria.adapters.ros2.bridge import SimBridge
from coaria.adapters.ros2.config import BridgeConfig, BridgeMode, DomainError
from coaria.adapters.ros2.mapping import command_to_msg
from coaria.adapters.ros2.planner import PlannerNode
from coaria.adapters.ros2.tracker import TARGET_QOS, NodeHost, TrackerNode
from coaria.backends.mock_machine import MockMachineBackend
from coaria.control import TargetTracker, action_to_target_command, observation_from_feedback
from coaria.core.contracts import Action
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
from coaria.policies.wheel_loader_dig import WheelLoaderDigPolicy

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
PERIOD_NS = 20_000_000
DIG_PHASES = ["approach", "crowd", "curl", "reverse", "dump_raise", "dump", "done"]


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


def wait_until(pred, timeout, what):
    end = time.monotonic() + timeout
    while not pred():
        assert time.monotonic() < end, f"timeout waiting for {what}"
        time.sleep(0.01)


def direct_dig_run():
    """The same loop without ROS: mock + tracker + dig policy, one command per 20 ms."""
    be = MockMachineBackend()
    be.connect()
    obs, tr, pol = be.observe(), TargetTracker(), WheelLoaderDigPolicy(PERIOD_NS)
    cmds = []
    while pol.phase != "done" and len(cmds) < 5000:
        cmd = tr.command(obs.machine, pol.act(observation_from_feedback(obs.machine)))
        cmds.append((cmd.stamp.ns, cmd.sequence, cmd.values))
        be.send_command(cmd)
        obs = be.step(PERIOD_NS // be.tick_ns)
    return cmds, pol.log


def test_lockstep_dig_over_ros_matches_direct_path():
    direct_cmds, direct_log = direct_dig_run()
    assert [ph for _, ph in direct_log] == DIG_PHASES
    cmds = []
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP)) as br:
        tn = TrackerNode(source="dig", drive="lockstep", period_ns=PERIOD_NS)
        tn.on_command = lambda c, fb: cmds.append((c.stamp.ns, c.sequence, c.values))
        with tn:
            wait_until(lambda: tn.done, 120.0, "dig policy to finish over lockstep")
            log = list(tn.policy.log)
        assert br.rejected == 0 and tn.step_failures == 0
    assert log == direct_log  # same phases at the same simulation times
    assert cmds == direct_cmds  # bit-identical commands: ROS lockstep adds no difference


def test_realtime_planner_and_tracker_complete_dig_cycle():
    boom_max = [0.0]
    with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME, real_time_factor=2.0)) as br:
        with TrackerNode(source="topic", period_ns=PERIOD_NS) as tn, \
                PlannerNode(policy="dig", period_ns=PERIOD_NS) as pn:
            tn.on_command = lambda c, fb: boom_max.__setitem__(
                0, max(boom_max[0], S.named(fb.values, outputs=True)["boom_angle"]))
            wait_until(lambda: pn.phase == "done", 60.0, "dig cycle over ROS 2 (realtime)")
            phases = [ph for _, ph in pn.policy.log]
            assert tn.targets_received > 0 and tn.targets_rejected == 0
            assert tn.tracker.target_state == "active"
        assert br.rejected == 0, br.last_reject_reason
    assert phases == DIG_PHASES
    assert boom_max[0] > pn.policy.p.dump_boom - 0.06  # the boom was raised to dump height


class TargetSource(NodeHost):
    def __init__(self):
        super().__init__("coaria_test_targets")
        node = self.start_host()
        self.pub = node.create_publisher(MachineCommandMsg, "/wheel_loader/target", TARGET_QOS)
        self.spin_in_thread()


def test_realtime_tracker_holds_when_targets_stop():
    with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME, real_time_factor=2.0)) as br, \
            TrackerNode(source="topic", period_ns=PERIOD_NS) as tn:
        src = TargetSource()
        try:
            wait_until(lambda: tn.feedback is not None and src.pub.get_subscription_count() > 0,
                       10.0, "discovery")
            seq = 0
            end = time.monotonic() + 2.0
            while time.monotonic() < end:  # 1 m/s and boom up, valid 100 ms of sim time
                fb = tn.feedback
                seq += 1
                a = Action(fb.stamp, fb.stamp.ns + 100_000_000, seq, 1.0, 0.0, 0.2, 0.0)
                src.pub.publish(command_to_msg(action_to_target_command(a)))
                time.sleep(0.01)
            out = S.named(tn.feedback.values, outputs=True)
            assert out["vehicle_speed"] > 0.5 and out["boom_angle"] > 0.1
            # targets stop: the tracker holds (speed 0 with brake, boom held)
            wait_until(lambda: tn.tracker.target_state == "expired", 5.0, "target expiry")
            wait_until(lambda: S.named(tn.feedback.values, outputs=True)["vehicle_speed"] == 0.0,
                       10.0, "stop")
            b = S.named(tn.feedback.values, outputs=True)["boom_angle"]
            time.sleep(0.3)
            assert S.named(tn.feedback.values, outputs=True)["boom_angle"] == b
            assert tn.feedback.command_state.value == "active"  # tracker still commands
            # a target with a non-increasing sequence is refused by the tracker
            fb = tn.feedback
            stale = Action(fb.stamp, fb.stamp.ns + 10**8, seq, 1.0)
            src.pub.publish(command_to_msg(action_to_target_command(stale)))
            wait_until(lambda: tn.targets_rejected == 1, 5.0, "target rejection")
        finally:
            src.stop_host()
        assert br.rejected == 0, br.last_reject_reason


def test_nodes_refuse_non_sim_domain_and_bad_options(monkeypatch):
    with pytest.raises(ValueError):
        TrackerNode(source="topic", drive="lockstep")  # lockstep needs an in-process policy
    with pytest.raises(ValueError):
        TrackerNode(source="topic", period_ns=15_000_000)  # not a multiple of the tick
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    with pytest.raises(DomainError):
        TrackerNode()
    with pytest.raises(DomainError):
        PlannerNode()


TL_OPTIONS = {"model": "cad_wl", "truck": "cad_truck"}  # public (assets/models)


def test_truck_loading_policy_entry():
    from coaria.adapters.ros2.tracker import make_policy
    from coaria.policies.truck_loading import TruckLoadingPolicy
    from coaria.robots.wheel_loader import MODELS
    assert isinstance(make_policy("dig", PERIOD_NS), WheelLoaderDigPolicy)  # unchanged
    with pytest.raises(ValueError, match="no options"):
        make_policy("dig", PERIOD_NS, model="cad_wl")
    with pytest.raises(ValueError, match="unknown truck_loading options"):
        make_policy("truck_loading", PERIOD_NS, pile_center=(5.0, 0.0))
    with pytest.raises(ValueError):
        TrackerNode(source="topic", policy_options=TL_OPTIONS)
    with pytest.raises(ValueError):
        PlannerNode(policy="dig", policy_options=TL_OPTIONS)
    # the loader geometry comes from the generated URDF (trimesh): not in the Mock ROS image
    pytest.importorskip("trimesh")
    pol = make_policy("truck_loading", PERIOD_NS, **TL_OPTIONS)
    assert isinstance(pol, TruckLoadingPolicy) and pol.period_ns == PERIOD_NS
    assert pol.p.yaw_rate_scale == 0.94 and pol.truck_ready  # default motion dynamic
    assert make_policy("truck_loading", PERIOD_NS, motion="kinematic",
                       **TL_OPTIONS).p.yaw_rate_scale == 1.0
    if "cad_wl" in MODELS:  # default model (assets/models present)
        assert make_policy("truck_loading", PERIOD_NS).p.truck.name == "cad_truck"
    else:  # e.g. this Mock container, which hides assets/
        with pytest.raises(ValueError, match="cad_wl"):
            make_policy("truck_loading", PERIOD_NS)


def test_lockstep_truck_loading_over_ros_wiring_first_100_commands():
    # wiring only (Mock backend: no terrain or truck); the commands of the first steps are the
    # direct path's, bit for bit
    pytest.importorskip("trimesh")  # loader geometry from the generated URDF
    from coaria.policies.truck_loading_site import make_loading_policy
    be = MockMachineBackend()
    be.connect()
    obs, tr = be.observe(), TargetTracker()
    pol = make_loading_policy(PERIOD_NS, **TL_OPTIONS)
    direct = []
    for _ in range(100):
        cmd = tr.command(obs.machine, pol.act(observation_from_feedback(obs.machine)))
        direct.append((cmd.stamp.ns, cmd.sequence, cmd.values))
        be.send_command(cmd)
        obs = be.step(PERIOD_NS // be.tick_ns)
    cmds = []
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP)) as br:
        tn = TrackerNode(source="truck_loading", drive="lockstep", period_ns=PERIOD_NS,
                         policy_options=TL_OPTIONS)
        tn.on_command = lambda c, fb: cmds.append((c.stamp.ns, c.sequence, c.values))
        with tn:
            wait_until(lambda: len(cmds) >= len(direct), 60.0, "truck_loading lockstep steps")
        assert br.rejected == 0 and tn.step_failures == 0
    assert cmds[:len(direct)] == direct


def test_threads_left_behind():
    # all nodes above were stopped: no executor / lockstep threads remain
    names = [t.name for t in threading.enumerate()]
    assert not any(n.startswith(("coaria_tracker", "coaria_planner", "tracker-lockstep"))
                   for n in names), names
