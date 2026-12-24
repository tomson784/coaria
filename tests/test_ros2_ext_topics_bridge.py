"""External topic bridge over ROS 2 (coaria.adapters.ros2.ext_topics.bridge). Runs in the coaria:ros2-ext-topics
image (scripts/ros2_ext_topics.sh test); skipped where rclpy or com3_msgs is missing.

The bridge and a client node run in one process, each with its own rclpy Context, in the SIM
domain 42 (container: network none). Realtime mode at RTF 1. The excavator needs assets/models
(cad_backhoe, mounted read-only by docker/compose.ros2-ext-topics.yaml); the Genesis wheel loader
test builds one Genesis scene (minutes on the CPU on the first run). Thresholds are loose
sanity bounds of the provisional kinematics, not machine data."""
import math
import os
import threading
import time
from pathlib import Path

import pytest

from coaria.adapters.ros2.ext_topics.machines import ExtTopicsMachineConfig
from coaria.adapters.ros2.ext_topics.mapping import FrontMode, quat_yaw

try:  # any ImportError means "no ROS / com3_msgs here"
    import rclpy
    from com3_msgs.msg import JointCmd
    from diagnostic_msgs.msg import DiagnosticStatus
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.clock import ClockType
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool

    from coaria.adapters.ros2.config import DomainError
    from coaria.adapters.ros2.ext_topics import bridge as bridge_mod
    from coaria.adapters.ros2.ext_topics.bridge import (
        STATUS_QOS,
        ExtTopicsBridge,
        ExtTopicsBridgeConfig,
    )
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

# Skip by marker, not by a module-level pytest.skip (launch_testing plugin, see
# tests/test_ros2_genesis.py).
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"rclpy / com3_msgs not available: "
                                f"{MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
REPO = Path(__file__).resolve().parents[1]


def _backhoe_available() -> bool:
    try:
        from coaria.robots.cad_models import CAD_MODELS
        return CAD_MODELS["cad_backhoe"].available()
    except ImportError:
        return False


def _genesis_available() -> bool:
    import importlib.util
    return importlib.util.find_spec("genesis") is not None


needs_backhoe = pytest.mark.skipif(not _backhoe_available(),
                                   reason="assets/models (cad_backhoe) not mounted")
needs_genesis = pytest.mark.skipif(not _genesis_available(), reason="Genesis not installed")


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


class Client:
    """Test client: external command publishers and state subscribers (own Context)."""

    def __init__(self, ns: str) -> None:
        self.ns = ns
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node("ext_topics_test_client", context=self.ctx)
        self.lock = threading.Lock()
        self.last: dict[str, object] = {}
        self.count: dict[str, int] = {}
        for leaf, typ, qos in (("joint_states", JointState, 10), ("odom_pose", Odometry, 10),
                               ("global_pose", Odometry, 10),
                               ("ext_topics_bridge_status", DiagnosticStatus, STATUS_QOS)):
            n.create_subscription(typ, f"/{ns}/{leaf}", self._store(leaf), qos)
        n.create_subscription(Clock, "/clock", self._store("clock"), 10)
        self.front = n.create_publisher(JointCmd, f"/{ns}/front_cmd", 10)
        self.twist = n.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
        self.tracks = n.create_publisher(JointCmd, f"/{ns}/track_cmd", 10)
        self.emg = n.create_publisher(Bool, f"/{ns}/emg_stop_cmd", 10)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _store(self, key):
        def cb(msg):
            with self.lock:
                self.last[key] = msg
                self.count[key] = self.count.get(key, 0) + 1
        return cb

    def get(self, key):
        with self.lock:
            return self.last.get(key)

    def wait(self, pred, timeout=10.0) -> bool:
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if pred():
                return True
            time.sleep(0.02)
        return pred()

    def ready(self, timeout=10.0) -> None:
        pubs = (self.front, self.twist, self.emg)
        assert self.wait(lambda: all(p.get_subscription_count() > 0 for p in pubs)
                         and self.get("joint_states") is not None, timeout), "bridge not seen"

    def joint(self, name: str, field="position") -> float:
        js = self.get("joint_states")
        return getattr(js, field)[list(js.name).index(name)]

    def stream(self, publish, seconds: float, hz: float = 10.0) -> None:
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            publish()
            time.sleep(1.0 / hz)

    def send_front(self, mode="position", **values) -> None:
        m = JointCmd(joint_name=list(values), control_type=0 if mode == "position" else 1)
        setattr(m, mode, [float(v) for v in values.values()])
        self.front.publish(m)

    def send_twist(self, v: float, w: float = 0.0) -> None:
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.twist.publish(t)

    def status(self) -> dict:
        st = self.get("ext_topics_bridge_status")
        return {} if st is None else {"level": st.level, "message": st.message,
                                      **{kv.key: kv.value for kv in st.values}}

    def close(self) -> None:
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def _level(st) -> int:
    return int.from_bytes(st, "little") if isinstance(st, bytes) else int(st)


@pytest.fixture
def excavator(request):
    kw = dict(getattr(request, "param", {}))
    machine = ExtTopicsMachineConfig("excavator", odom_scale=kw.pop("odom_scale", 1.0))
    cfg = ExtTopicsBridgeConfig(machine=machine, **kw)
    br = ExtTopicsBridge(cfg).start()
    cl = Client(cfg.ns)
    try:
        cl.ready()
        yield br, cl
    finally:
        cl.close()
        br.stop()


# ---------------------------------------------------------------------------- guards
def test_domain_guard_refuses():
    for env in ({}, {"ROS_DOMAIN_ID": "0"}, {"ROS_DOMAIN_ID": "43"},
                {"ROS_DOMAIN_ID": "42", "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"}):
        with pytest.raises(DomainError):
            ExtTopicsBridge(ExtTopicsBridgeConfig(), env=dict(env))


def test_main_refuses_real_domain(monkeypatch, capsys):
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    assert bridge_mod.main(["--machine", "excavator"]) == 2
    assert "denied" in capsys.readouterr().err


def test_private_models_refused():
    for model in ("local_test_a", "local_test_b"):
        with pytest.raises(ValueError, match="non-public"):
            ExtTopicsMachineConfig("wheel_loader", model=model)
    with pytest.raises(ValueError, match="not allowed"):
        ExtTopicsMachineConfig("excavator", model="old_site_machine")
    assert bridge_mod.main(["--machine", "wheel_loader", "--model", "local_test_a"]) == 2
    if os.environ.get("COARIA_PRIVATE_MODELS_MOUNTED") == "1":
        return  # --private-models container: the read-only mount is checked elsewhere
    # nothing of the non-public descriptions is reachable here
    assert not (REPO / "assets" / "wheel_loader").exists()
    from coaria.robots.wheel_loader import MODELS
    assert "local_test_a" not in MODELS and "local_test_b" not in MODELS


def _mounts() -> dict[str, tuple[str, str]]:
    """mount point -> (filesystem type, mount options) from /proc/self/mountinfo."""
    out = {}
    with open("/proc/self/mountinfo") as f:
        for line in f:
            left, right = line.split(" - ", 1)
            fields = left.split()
            out[fields[4]] = (right.split()[0], fields[5])
    return out


@pytest.mark.skipif(os.environ.get("COARIA_EXT_TOPICS_CONTAINER") != "1",
                    reason="only in the coaria-ext-topics compose container")
def test_container_hides_assets():
    """The isolation itself (not only that this checkout lacks local descriptions): assets/
    is a tmpfs, only the read-only models mount shows in it, outputs/ is a tmpfs."""
    m = _mounts()
    assets = str(REPO / "assets")
    assert m[assets][0] == "tmpfs"
    # --private-models (docker/compose.local-models.ext-topics.yaml) adds the read-only mount of
    # the local descriptions (COARIA_LOCAL_ASSETS); tests/test_ros2_config.py checks that mount
    private = os.environ.get("COARIA_PRIVATE_MODELS_MOUNTED") == "1"
    local = os.environ.get("COARIA_LOCAL_ASSETS", "assets/local").rstrip("/").split("/")[-1]
    assert sorted(os.listdir(assets)) == (sorted(["models", local]) if private else ["models"])
    assert "ro" in m[f"{assets}/models"][1].split(",")
    assert not os.access(f"{assets}/models", os.W_OK)
    assert m[str(REPO / "outputs")][0] == "tmpfs"


# ---------------------------------------------------------------------------- excavator
@needs_backhoe
def test_status_timer_runs_on_the_steady_clock(excavator):
    """System clock steps must not pause the periodic status."""
    br, _ = excavator
    types = [t.clock.clock_type for t in br.node.timers]
    assert types and all(t == ClockType.STEADY_TIME for t in types), types


@needs_backhoe
def test_joint_states_names_units_and_clock(excavator):
    _br, cl = excavator
    js = cl.get("joint_states")
    assert list(js.name) == ["swing_joint", "boom_joint", "arm_joint", "bucket_joint",
                             "right_track", "left_track"]
    assert cl.joint("boom_joint") == pytest.approx(-0.4, abs=1e-6)  # rad, external convention
    assert cl.joint("arm_joint") == pytest.approx(1.6, abs=1e-6)
    assert len(js.velocity) == 6 and len(js.effort) == 0
    assert cl.wait(lambda: cl.get("clock") is not None and cl.get("clock").clock.sec >= 1, 5.0)
    st = cl.get("joint_states").header.stamp
    clk = cl.get("clock").clock
    assert abs((st.sec + st.nanosec * 1e-9) - (clk.sec + clk.nanosec * 1e-9)) < 0.2  # sim time
    assert cl.wait(lambda: cl.status().get("kind") == "excavator", 3.0)


@needs_backhoe
def test_front_cmd_position_moves_joints(excavator):
    _br, cl = excavator
    goal = {"swing_joint": 0.6, "boom_joint": 0.0, "bucket_joint": 0.5}
    cl.stream(lambda: cl.send_front(**goal), 4.0)
    for n, x in goal.items():
        assert cl.joint(n) == pytest.approx(x, abs=0.1), n  # the ext_topics samples' reach tolerance
    assert cl.joint("arm_joint") == pytest.approx(1.6, abs=1e-6)  # not commanded: held


@needs_backhoe
@pytest.mark.parametrize("excavator", [{"front_mode": FrontMode.VELOCITY}], indirect=True)
def test_front_cmd_velocity_mode(excavator):
    _br, cl = excavator
    b0 = cl.joint("boom_joint")
    cl.stream(lambda: cl.send_front(mode="velocity", boom_joint=0.2), 1.5)
    assert cl.joint("boom_joint", "velocity") == pytest.approx(0.2, abs=0.02)  # + = down
    assert cl.joint("boom_joint") - b0 == pytest.approx(0.3, abs=0.12)


@needs_backhoe
def test_cmd_vel_moves_base_and_expiry_stops(excavator):
    _br, cl = excavator
    cl.stream(lambda: cl.send_twist(0.5), 3.0)
    od, gp = cl.get("odom_pose"), cl.get("global_pose")
    assert od.pose.pose.position.x > 0.6 and gp.pose.pose.position.x > 0.6
    assert od.twist.twist.linear.x > 0.3
    # stop publishing: the command expires (TTL 0.3 s) and the travel ramps down to 0
    assert cl.wait(lambda: cl.status().get("drive_state") == "expired", 3.0)
    # the status at the expiry (event driven) warns; later ones report idle (OK)
    assert _level(cl.status()["level"]) == _level(DiagnosticStatus.WARN)
    assert cl.wait(lambda: abs(cl.get("odom_pose").twist.twist.linear.x) < 1e-6, 3.0)
    assert int(cl.status()["expired_drive"]) >= 1
    assert cl.wait(lambda: _level(cl.status()["level"]) == _level(DiagnosticStatus.OK), 3.0)
    assert cl.status()["message"].startswith("idle")
    x = cl.get("global_pose").pose.pose.position.x
    time.sleep(0.5)
    assert cl.get("global_pose").pose.pose.position.x == pytest.approx(x, abs=1e-6)


@needs_backhoe
def test_front_cmd_control_type_mismatch_refused(excavator):
    """A velocity JointCmd (control_type 1) on a position bridge is refused and counted, not
    applied as position zeros. control_type 0 is taken as unset (external clients never set it)."""
    _br, cl = excavator
    s0 = cl.joint("swing_joint")
    m = JointCmd(joint_name=["swing_joint", "boom_joint"], control_type=1,
                 position=[0.0, 0.0], velocity=[0.3, 0.0])
    cl.stream(lambda: cl.front.publish(m), 1.0)
    assert cl.wait(lambda: int(cl.status().get("control_type_mismatch", 0)) >= 5, 3.0)
    assert "control_type 1" in cl.status()["last_reject"]
    assert cl.joint("swing_joint") == pytest.approx(s0, abs=1e-6)
    assert cl.joint("boom_joint") == pytest.approx(-0.4, abs=1e-6)  # not driven to 0


@needs_backhoe
def test_track_cmd_turns(excavator):
    _br, cl = excavator

    def send():
        cl.tracks.publish(JointCmd(joint_name=["right_track", "left_track"], control_type=1,
                                   velocity=[0.4, -0.4]))
    cl.stream(send, 2.0)
    assert quat_yaw(_q(cl.get("global_pose"))) > 0.3  # right faster: CCW
    assert cl.joint("right_track", "velocity") > 0 > cl.joint("left_track", "velocity")


def _q(od):
    o = od.pose.pose.orientation
    return (o.x, o.y, o.z, o.w)


@needs_backhoe
def test_emg_stop_holds(excavator):
    _br, cl = excavator
    cl.stream(lambda: (cl.send_twist(0.5), cl.send_front(mode="position", swing_joint=1.0)), 1.0)
    cl.emg.publish(Bool(data=True))
    assert cl.wait(lambda: cl.status().get("emg_stop") == "True", 3.0)
    assert _level(cl.get("ext_topics_bridge_status").level) == _level(DiagnosticStatus.WARN)
    cl.stream(lambda: (cl.send_twist(0.5), cl.send_front(swing_joint=1.0)), 2.0)
    s0, x0 = cl.joint("swing_joint"), cl.get("global_pose").pose.pose.position.x
    time.sleep(0.5)
    assert cl.joint("swing_joint") == pytest.approx(s0, abs=1e-6)
    assert cl.get("global_pose").pose.pose.position.x == pytest.approx(x0, abs=1e-6)
    assert int(cl.status()["discarded_emg"]) > 0
    cl.emg.publish(Bool(data=False))  # released: moves again with fresh commands
    assert cl.wait(lambda: cl.status().get("emg_stop") == "False", 3.0)
    cl.stream(lambda: cl.send_front(swing_joint=1.0), 1.0)
    assert cl.joint("swing_joint") > s0 + 0.1


@needs_backhoe
@pytest.mark.parametrize("excavator", [{"odom_scale": 1.1}], indirect=True)
def test_odom_and_global_pose_are_separate(excavator):
    _br, cl = excavator
    cl.stream(lambda: cl.send_twist(0.6, 0.1), 3.0)
    od, gp = cl.get("odom_pose"), cl.get("global_pose")
    assert od.header.frame_id == "backhoe/odom_pose" and gp.header.frame_id == "world"
    assert od.child_frame_id == gp.child_frame_id == "backhoe/base_link"
    assert od.pose.pose.position.z == 0.0  # planar dead reckoning
    d_od = math.hypot(od.pose.pose.position.x, od.pose.pose.position.y)
    d_gp = math.hypot(gp.pose.pose.position.x, gp.pose.pose.position.y)  # starts at the origin
    assert d_od == pytest.approx(1.1 * d_gp, rel=0.05)


# ---------------------------------------------------------------------------- wheel loader
def _wl_bridge(backend: str, model: str = ""):
    m = ExtTopicsMachineConfig("wheel_loader", model=model, backend=backend, scenario="flat")
    cfg = ExtTopicsBridgeConfig(machine=m)
    return ExtTopicsBridge(cfg).start(), cfg


def test_wheel_loader_mock_over_ros():
    br, cfg = _wl_bridge("mock")
    cl = Client(cfg.ns)
    try:
        cl.ready()
        assert list(cl.get("joint_states").name) == ["lift_joint", "tilt_joint",
                                                     "articulation_joint"]
        cl.stream(lambda: (cl.send_front(lift_joint=0.5), cl.send_twist(1.0, 0.1)), 4.0)
        assert cl.joint("lift_joint") == pytest.approx(0.5, abs=0.1)
        assert cl.joint("articulation_joint") > 0.1
        assert cl.get("odom_pose").pose.pose.position.x > 1.0
        assert cl.get("global_pose") is None  # the mock has no pose: no simulated GNSS
    finally:
        cl.close()
        br.stop()


def _cad_wl_available() -> bool:
    try:
        from coaria.robots.cad_models import CAD_MODELS
    except ImportError:  # numpy / trimesh missing (Core-only venv)
        return False
    return CAD_MODELS["cad_wl"].available()


@needs_genesis
@pytest.mark.parametrize("model", [
    pytest.param("", marks=pytest.mark.skipif(  # default: cad_wl
        not _cad_wl_available(), reason="assets/models/wheel_loader_description missing")),
])
def test_wheel_loader_genesis_over_ros(model):
    t0 = time.monotonic()
    br, cfg = _wl_bridge("genesis", model)
    cl = Client(cfg.ns)
    try:
        cl.ready(timeout=30.0)
        print(f"genesis wheel loader {model or 'cad_wl'} connect {br.connect_s:.1f} s "
              f"(total {time.monotonic() - t0:.1f} s)")
        names = list(cl.get("joint_states").name)
        assert names[:3] == ["lift_joint", "tilt_joint", "articulation_joint"]
        assert set(names[3:]) == {"rear_left_wheel_joint", "rear_right_wheel_joint",
                                  "front_left_wheel_joint", "front_right_wheel_joint"}
        l0 = cl.joint("lift_joint")
        cl.stream(lambda: (cl.send_front(lift_joint=l0 + 0.4), cl.send_twist(1.0, 0.1)), 5.0)
        assert cl.joint("lift_joint") == pytest.approx(l0 + 0.4, abs=0.1)
        assert cl.joint("articulation_joint") > 0.1  # left turn
        gp, od = cl.get("global_pose"), cl.get("odom_pose")
        assert gp.header.frame_id == "world" and gp.pose.pose.position.x > 1.0
        assert od.pose.pose.position.x > 1.0
        assert cl.joint("front_left_wheel_joint", "velocity") > 0.5  # rad/s, rolling forward
        st = cl.status()
        print("status", {k: st.get(k) for k in ("window_rtf", "step_ms_mean", "step_ms_max",
                                                 "overruns", "ticks")})
        assert cl.wait(lambda: cl.status().get("drive_state") == "expired", 3.0)
        assert cl.wait(lambda: abs(cl.get("odom_pose").twist.twist.linear.x) < 0.05, 6.0)
    finally:
        cl.close()
        br.stop()
