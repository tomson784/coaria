"""SIM bridge with a machine I/O profile, Mock backend, through ROS.

Runs in the coaria:ros2-mio container (scripts/ros2_machine_io.sh test); skipped where rclpy,
coaria_msgs or coaria_io_msgs is not importable (e.g. the host .venv)."""
import threading
import time

import pytest

# Skip by marker, not by a module-level pytest.skip: in the ROS images the launch_testing
# pytest plugin turns a module-level skip into a skip of the whole session (see
# tests/test_ros2_genesis.py).
try:  # any ImportError means "no ROS / no coaria_io_msgs here"
    import coaria_io_msgs.msg  # noqa: F401
    import coaria_msgs.msg  # noqa: F401
    import rclpy
    from coaria_io_msgs.msg import MachineIoInfo, SensorSync
    from coaria_msgs.msg import MachineCommand as MachineCommandMsg
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Step
    from diagnostic_msgs.msg import DiagnosticStatus
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    from coaria.adapters.ros2 import bridge as bridge_mod
    from coaria.adapters.ros2.bridge import FEEDBACK_QOS, INFO_QOS, SENSOR_QOS, SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode, DomainError
    from coaria.adapters.ros2.machine_io import convert
    from coaria.adapters.ros2.mapping import command_to_msg, msg_to_feedback
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytest.importorskip("yaml")

from coaria.core.contracts import INTERFACE_VERSION, ClockDomain, SensorFrame, Stamp
from coaria.machine_io import load_bound

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs + "
                                f"coaria_io_msgs) not available: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
PROFILE = "wl_ecu_example"
P, SUITE = load_bound(PROFILE)
RAW = P.raw
KEEP_ALL = (QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE) if not MISSING else None)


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
        time.sleep(0.005)
    raise AssertionError(f"timeout waiting for {what}")


# ------------------------------------------------------------------ conversions
def _frame(name, payload, ns=1_230_000_000):
    s = SUITE.sensor(name)
    return SensorFrame(name, Stamp(ns, ClockDomain.SIM, 4), s.frame_id, s.encoding,
                       (len(payload),), "float64", "cpu", tuple(payload))


@pytest.mark.parametrize("name,payload", [
    ("gnss_rear", (35.0001, 139.0002, 53.0, 3.0, 4e-4, 4e-4, 1.6e-3)),
    ("imu_rear", (0.0, 0.0, 0.0, 0.0, 0.01, -0.02, 0.3, 0.1, 0.2, 9.81)),
    ("articulation_encoder", (0.25,)),
    ("wheel_speed", (1.75,)),
])
def test_sensor_message_round_trip(name, payload):
    spec = SUITE.sensor(name)
    m = convert.frame_to_msg(_frame(name, payload), spec)
    assert isinstance(m, convert.MSG_TYPES[spec.type])
    assert m.header.frame_id == spec.frame_id
    assert convert.time_to_ns(m.header.stamp) == 1_230_000_000
    back = convert.msg_to_frame(m, spec, 4)
    expect = list(payload)
    if spec.type == "gnss":
        expect[3] = 2.0  # rtk -> GBAS_FIX -> 2 (float / fixed not distinguishable)
    assert back.payload == pytest.approx(tuple(expect))
    assert back.stamp == Stamp(1_230_000_000, ClockDomain.SIM, 4) and back.name == name


def test_sensor_message_details():
    m = convert.frame_to_msg(_frame("imu_rear", (0,) * 4 + (0.0,) * 6), SUITE.sensor("imu_rear"))
    assert m.orientation_covariance[0] == -1.0  # no orientation
    g = convert.frame_to_msg(_frame("gnss_rear", (35.0, 139.0, 50.0, 0.0, 1, 2, 3)),
                             SUITE.sensor("gnss_rear"))
    assert g.status.status == g.status.STATUS_NO_FIX
    assert list(g.position_covariance)[::4] == [1.0, 2.0, 3.0]
    assert g.position_covariance_type == g.COVARIANCE_TYPE_DIAGONAL_KNOWN
    j = convert.frame_to_msg(_frame("boom_encoder", (0.5,)), SUITE.sensor("boom_encoder"))
    assert list(j.name) == ["boom"]
    with pytest.raises(ValueError):
        convert.sensor_topic("/wl", SUITE.sensor("strain_boom"))  # declared only
    assert convert.sensor_topic("/wl", SUITE.sensor("wheel_speed")) == \
        "/wl/sensors/wheel_speed/wheel_speed"


def test_info_message():
    m = convert.info_msg(P, SUITE, INTERFACE_VERSION, "/wheel_loader", 5)
    assert m.profile_id == "wl_ecu_example/0.2" and m.profile_sha256 == P.sha256
    assert m.suite_id == SUITE.full_id and m.suite_sha256 == SUITE.sha256
    assert list(m.raw_names) == [c.name for c in RAW.inputs]
    assert list(m.raw_fallback) == list(RAW.fallback_inputs())
    assert m.command_hz == 20 and m.ttl_ns == 150_000_000
    assert "strain_boom" not in m.sensor_names and "imu_boom" in m.sensor_names
    assert m.datum_lat_deg == SUITE.datum.lat_deg and m.interface_version == INTERFACE_VERSION


# ------------------------------------------------------------------ client
class Client:
    def __init__(self, machine="wheel_loader", lockstep=False, suite=None, raw=None):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("coaria_mio_test_client", context=self.ctx)
        self.ns = f"/{machine}"
        self.lock = threading.Lock()
        self.feedback = []
        self.frames: dict[str, list] = {}
        self.info = None
        self.syncs = []
        self.io_status = []
        n = self.node
        n.create_subscription(MachineFeedbackMsg, f"{self.ns}/feedback", self._fb, FEEDBACK_QOS)
        n.create_subscription(MachineIoInfo, f"{self.ns}/machine_io/info",
                              lambda m: setattr(self, "info", m), INFO_QOS)
        n.create_subscription(SensorSync, f"{self.ns}/machine_io/sensor_sync",
                              lambda m: self._add(self.syncs, m), KEEP_ALL)
        n.create_subscription(DiagnosticStatus, f"{self.ns}/machine_io/status",
                              lambda m: self._add(self.io_status, m), FEEDBACK_QOS)
        self.raw_schema = raw or RAW
        for s in convert.produced(suite or SUITE):
            self.frames[s.name] = []
            n.create_subscription(convert.MSG_TYPES[s.type], convert.sensor_topic(self.ns, s),
                                  lambda m, k=s.name: self._add(self.frames[k], m), SENSOR_QOS)
        self.pub = n.create_publisher(MachineCommandMsg, f"{self.ns}/command", 10)
        self.step_cli = n.create_client(Step, f"{self.ns}/step") if lockstep else None
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _add(self, lst, m):
        with self.lock:
            lst.append(m)

    def _fb(self, m):
        self._add(self.feedback, m)

    def latest(self):
        with self.lock:
            return self.feedback[-1] if self.feedback else None

    def wait(self, pred, timeout=5.0):
        wait_for(lambda: self.latest() is not None and pred(self.latest()), timeout, "feedback")
        return self.latest()

    def raw(self, seq, fb=None, valid_s=1.0, **values):
        fb = fb or self.wait(lambda f: True)
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
        return command_to_msg(self.raw_schema.command(st, st.ns + int(valid_s * 1e9), seq,
                                                      **values))

    def step(self, ticks, command=None, timeout=10.0):
        assert self.step_cli.wait_for_service(timeout_sec=timeout)
        req = Step.Request(ticks=ticks)
        if command is not None:
            req.with_command, req.command = True, command
        fut = self.step_cli.call_async(req)
        wait_for(fut.done, timeout, "step response")
        return fut.result()

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def io_config(**kw):
    return BridgeConfig(machine_io_profile=PROFILE, **kw)


@pytest.fixture
def realtime():
    with SimBridge(io_config(mode=BridgeMode.REALTIME, status_period_s=0.2)) as br:
        cl = Client()
        wait_for(lambda: cl.pub.get_subscription_count() >= 1, 5.0, "command subscription")
        yield br, cl
        cl.close()


DRIVE = {"steer_valve": 50, "boom_valve": 70, "bucket_valve": 50, "accel_pedal_pct": 75,
         "brake_pct": 0, "fnr": 1, "parking": 0}


def test_realtime_raw_round_trip_and_sensors(realtime):
    _br, cl = realtime
    fb0 = cl.wait(lambda f: True)
    assert fb0.schema_id == "wl_ecu_example/0.2"
    assert list(fb0.names) == [c.name for c in RAW.outputs]
    assert fb0.command_state == MachineFeedbackMsg.COMMAND_NO_COMMAND
    assert tuple(fb0.applied_inputs) == RAW.fallback_inputs()
    # info: latched, same sha as the files here
    wait_for(lambda: cl.info is not None, 5.0, "machine_io/info")
    assert cl.info.profile_sha256 == P.sha256 and cl.info.suite_sha256 == SUITE.sha256
    for k in range(40):  # 2 s of RAW commands at 20 Hz
        cl.pub.publish(cl.raw(k, valid_s=0.15, **DRIVE))
        time.sleep(0.05)
    fb = cl.wait(lambda f: f.last_sequence >= 30)
    assert fb.command_state == MachineFeedbackMsg.COMMAND_ACTIVE and fb.commands_rejected == 0
    assert RAW.named(tuple(fb.applied_inputs))["accel_pedal_pct"] == 75.0
    out = RAW.named(tuple(fb.values), outputs=True)
    assert out["vehicle_speed"] > 0.2 and out["fnr_state"] == 1.0
    # sensors: every produced sensor arrives; stamps are acquisition times on its own grid
    for s in convert.produced(SUITE):
        msgs = cl.frames[s.name]
        assert msgs, s.name
        period = 1_000_000_000 // s.rate_hz
        stamps = [convert.time_to_ns(m.header.stamp) for m in msgs]
        assert stamps == sorted(stamps) and all(t % period == 0 for t in stamps), s.name
        assert stamps[-1] <= fb.stamp_ns
    gn = convert.msg_to_frame(cl.frames["boom_encoder"][-1], SUITE.sensor("boom_encoder"), 1)
    assert gn.payload[0] > 0.05  # boom raised (valve duty 70 %: B side)
    # graph: no ground truth, no true joint states
    topics = dict(cl.node.get_topic_names_and_types())
    assert not [t for t in topics if t.startswith("/coaria_eval")]
    assert "/wheel_loader/joint_states" not in topics
    # stale RAW -> EXPIRED with the RAW fallback (brake 100 %, fnr 0)
    f = cl.wait(lambda f: f.command_state == MachineFeedbackMsg.COMMAND_EXPIRED, 2.0)
    assert tuple(f.applied_inputs) == RAW.fallback_inputs()
    assert RAW.named(tuple(f.applied_inputs))["brake_pct"] == 100.0
    wait_for(lambda: cl.io_status and int({v.key: v.value for v in
                                               cl.io_status[-1].values}["raw_expired"]) >= 1,
             3.0, "machine_io/status")


def test_realtime_rejects_out_of_range_raw(realtime):
    _br, cl = realtime
    fb = cl.wait(lambda f: True)
    bad = cl.raw(0, fb=fb, **DRIVE)
    bad.values = [120.0] + list(bad.values[1:])  # steer valve duty > 100 %: not clamped
    cl.pub.publish(bad)
    f = cl.wait(lambda f: f.commands_rejected == 1)
    assert "steer_valve" in f.last_reject_reason
    wrong = cl.raw(1, fb=fb)
    wrong.schema_id = "wheel_loader/0.1"  # the canonical schema is not this bridge's
    cl.pub.publish(wrong)
    cl.wait(lambda f: f.commands_rejected == 2)
    cl.pub.publish(cl.raw(2, **DRIVE))
    f = cl.wait(lambda f: f.last_sequence == 2)
    assert f.command_state == MachineFeedbackMsg.COMMAND_ACTIVE


@pytest.mark.parametrize("executor", ["single", "multi"])
def test_lockstep_sensor_counts_per_step(executor):
    cfg = io_config(mode=BridgeMode.LOCKSTEP, executor=executor)
    with SimBridge(cfg) as br:
        cl = Client(lockstep=True)
        try:
            fb = cl.step(1).feedback
            for k in range(10):
                r = cl.step(5, command=cl.raw(k, fb=fb, **DRIVE))
                assert r.success, r.message
                assert r.feedback.schema_id == "wl_ecu_example/0.2"
                fb = r.feedback
            wait_for(lambda: cl.syncs and cl.syncs[-1].stamp_ns == fb.stamp_ns, 5.0, "sync")
            # 51 ticks = 0.51 s: deterministic counts per sensor (no dropouts in this suite)
            last = dict(zip(cl.syncs[-1].sensor_names, cl.syncs[-1].published, strict=True))
            assert last["imu_rear"] == 51 and last["wheel_speed"] == 25
            assert last["gnss_rear"] == 5 - 1  # 10 Hz, released 0.1 s after acquisition
            for name, n in last.items():
                wait_for(lambda name=name, n=n: len(cl.frames[name]) >= n, 5.0, name)
                assert len(cl.frames[name]) == n
            assert [s.stamp_ns for s in cl.syncs] == sorted(s.stamp_ns for s in cl.syncs)
            assert br.backend.counters["rejected"] == 0
        finally:
            cl.close()


def test_lockstep_step_size_limited_with_profile():
    """Review fix: a step longer than MAX_IO_STEP_TICKS is refused (its sensor messages
    would not fit the queue / topic depth); a step of exactly the limit is complete."""
    with SimBridge(io_config(mode=BridgeMode.LOCKSTEP)) as br:
        cl = Client(lockstep=True)
        try:
            r = cl.step(bridge_mod.MAX_IO_STEP_TICKS + 1)
            assert not r.success and "split the step" in r.message
            assert r.feedback.schema_id == "wl_ecu_example/0.2"
            r = cl.step(bridge_mod.MAX_IO_STEP_TICKS)
            assert r.success, r.message
            wait_for(lambda: cl.syncs and cl.syncs[-1].stamp_ns == r.feedback.stamp_ns, 5.0,
                     "sync")
            last = dict(zip(cl.syncs[-1].sensor_names, cl.syncs[-1].published, strict=True))
            assert last["imu_rear"] == bridge_mod.MAX_IO_STEP_TICKS
            for name, n in last.items():
                wait_for(lambda name=name, n=n: len(cl.frames[name]) >= n, 5.0, name)
                assert len(cl.frames[name]) == n
            assert br.frames_overflow == 0
        finally:
            cl.close()


def test_sensor_message_covariances_and_joint_name():
    imu = SUITE.sensor("imu_rear")
    m = convert.frame_to_msg(_frame("imu_rear", (0,) * 4 + (0.0,) * 6), imu)
    g = imu.noise.get("gyro_std")
    assert m.angular_velocity_covariance[0] == pytest.approx(g * g)
    assert m.linear_acceleration_covariance[8] == pytest.approx(imu.noise.get("accel_std") ** 2)
    j = convert.frame_to_msg(_frame("boom_encoder", (0.5,)), SUITE.sensor("boom_encoder"))
    j.name = ["bucket"]
    with pytest.raises(ValueError, match="names"):
        convert.msg_to_frame(j, SUITE.sensor("boom_encoder"), 1)


def test_eval_gt_needs_both_opt_ins(monkeypatch, capsys):
    rc = bridge_mod.main(["--machine-io-profile", PROFILE, "--publish-eval-gt"])
    assert rc == 2 and "COARIA_EVAL_GT=1" in capsys.readouterr().err
    with pytest.raises(ValueError):
        BridgeConfig(publish_eval_gt=True)  # without a profile
    monkeypatch.setenv("COARIA_EVAL_GT", "1")
    with SimBridge(io_config(mode=BridgeMode.LOCKSTEP, publish_eval_gt=True)) as br:
        cl = Client(lockstep=True)
        try:
            got = []
            from nav_msgs.msg import Odometry
            cl.node.create_subscription(Odometry, "/coaria_eval/wheel_loader/ground_truth/odom",
                                        got.append, 10)
            wait_for(lambda: cl.node.count_publishers(
                "/coaria_eval/wheel_loader/ground_truth/odom") == 1, 5.0, "gt publisher")
            fb = cl.step(1).feedback
            cl.step(50, command=cl.raw(0, fb=fb, **DRIVE))
            # the truth of the first step (x = 0) may arrive first: wait for the moved one
            wait_for(lambda: got and got[-1].pose.pose.position.x > 0.0, 5.0, "ground truth")
            assert got[-1].header.frame_id == "map"
            assert br.config.publish_eval_gt
            status = cl.io_status

            def published():
                values = {v.key: v.value for v in status[-1].values} if status else {}
                return int(values.get("eval_gt_published", 0))
            wait_for(lambda: published() > 0, 5.0, "status with the count of the truth")
            assert status[-1].level == DiagnosticStatus.WARN
            assert status[-1].message.startswith("eval ground truth published on")
        finally:
            cl.close()


def test_cpp_frontend_refused_with_profile(capsys):
    rc = bridge_mod.main(["--machine-io-profile", PROFILE, "--frontend", "cpp"])
    assert rc == 2 and "not supported" in capsys.readouterr().err


def test_private_model_refused_without_opt_in(monkeypatch, capsys, tmp_path):
    # also in a --private-models container: hide the mounted local manifest from the check,
    # otherwise the opt-in below is in force and the bridge would host local_test_a (never
    # returns)
    monkeypatch.setenv("COARIA_LOCAL_MODELS", str(tmp_path / "absent.toml"))
    monkeypatch.delenv("COARIA_ALLOW_PRIVATE_MODELS", raising=False)
    rc = bridge_mod.main(["--machine-io-profile", PROFILE, "--backend", "genesis",
                          "--model", "local_test_b"])
    err = capsys.readouterr().err
    assert rc == 2 and "non-public" in err and "COARIA_ALLOW_PRIVATE_MODELS" in err
    monkeypatch.setenv("COARIA_ALLOW_PRIVATE_MODELS", "1")  # no manifest (hidden above)
    rc = bridge_mod.main(["--machine-io-profile", PROFILE, "--backend", "genesis",
                          "--model", "local_test_a"])
    assert rc == 2


def test_unknown_profile_refused(capsys):
    assert bridge_mod.main(["--machine-io-profile", "no_such_profile"]) == 2


@pytest.mark.parametrize("env", [{"ROS_DOMAIN_ID": "0"}, {"ROS_DOMAIN_ID": "7"}])
def test_domain_guard(monkeypatch, env):
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    with pytest.raises(DomainError):
        SimBridge(io_config())


def test_feedback_conversion_has_raw_schema():
    with SimBridge(io_config(mode=BridgeMode.LOCKSTEP)) as br:
        cl = Client(lockstep=True)
        try:
            fb = msg_to_feedback(cl.step(2).feedback)
            assert fb.schema_id == RAW.id and len(fb.values) == len(RAW.outputs)
            assert br.schema is RAW or br.schema.id == RAW.id
        finally:
            cl.close()


# ------------------------------------------------------------------ container mounts
@pytest.mark.skipif(__import__("os").environ.get("COARIA_MIO_CONTAINER") != "1",
                    reason="only inside the machine I/O container")
def test_mio_container_mounts():
    import os
    from pathlib import Path
    assets = Path("/workspace/assets")
    names = {p.name for p in assets.iterdir()}
    if os.environ.get("COARIA_PRIVATE_MODELS_MOUNTED") == "1":
        # opt-in override: the descriptions are visible over the tmpfs, read-only
        assert any((assets / "wheel_loader").iterdir())
        assert not os.access(assets / "wheel_loader", os.W_OK)
        assert names <= {"models", "wheel_loader"}
    else:
        assert names <= {"models"} and not (assets / "wheel_loader").exists()
    if (assets / "models").exists():
        assert not os.access(assets / "models", os.W_OK)


# ------------------------------------------------------------------ GNSS heading / velocity
# (optional sensor types; example suite cad_wl_gnss_heading, Mock backend)
HP, HSUITE = load_bound("cad_wl_canonical", "cad_wl_gnss_heading/0.1")


def _hframe(name, payload, ns=1_230_000_000):
    s = HSUITE.sensor(name)
    return SensorFrame(name, Stamp(ns, ClockDomain.SIM, 4), s.frame_id, s.encoding,
                       (len(payload),), "float64", "cpu", tuple(payload))


@pytest.mark.parametrize("name,payload", [
    ("gnss_heading", (0.7, 0.0, 1.6e-4, 6.6e-4)),
    ("gnss_heading", (-3.0, -0.12, 1.0e-4, 2.0e-4)),
    ("gnss_heading", (3.1, 0.2, 1.0e-4, 2.0e-4)),
    ("gnss_velocity", (1.5, -0.25, 0.01, 9e-4, 9e-4, 2.5e-3)),
])
def test_gnss_heading_velocity_round_trip(name, payload):
    spec = HSUITE.sensor(name)
    m = convert.frame_to_msg(_hframe(name, payload), spec)
    assert isinstance(m, convert.MSG_TYPES[spec.type])
    assert m.header.frame_id == spec.frame_id
    assert convert.time_to_ns(m.header.stamp) == 1_230_000_000
    back = convert.msg_to_frame(m, spec, 4)
    assert back.payload == pytest.approx(payload, abs=1e-12)
    assert back.encoding == spec.encoding and back.stamp == Stamp(1_230_000_000,
                                                                  ClockDomain.SIM, 4)


def test_gnss_heading_velocity_message_details():
    import math
    h = convert.frame_to_msg(_hframe("gnss_heading", (math.pi / 2, 0.0, 1e-4, 4e-4)),
                             HSUITE.sensor("gnss_heading"))
    o = h.orientation
    assert (o.x, o.y, o.z, o.w) == pytest.approx((0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))
    assert list(h.orientation_covariance)[::4] == [convert.UNMEASURED_VAR, 4e-4, 1e-4]
    assert h.angular_velocity_covariance[0] == -1.0
    assert h.linear_acceleration_covariance[0] == -1.0
    v = convert.frame_to_msg(_hframe("gnss_velocity", (1.0, 2.0, 3.0, 0.1, 0.2, 0.3)),
                             HSUITE.sensor("gnss_velocity"))
    assert list(v.twist.covariance)[::7] == [0.1, 0.2, 0.3] + [convert.UNMEASURED_VAR] * 3
    assert convert.sensor_topic("/wl", HSUITE.sensor("gnss_heading")) == \
        "/wl/sensors/gnss_heading/gnss_heading"
    assert convert.sensor_topic("/wl", HSUITE.sensor("gnss_velocity")) == \
        "/wl/sensors/gnss_velocity/gnss_velocity"
    info = convert.info_msg(HP, HSUITE, INTERFACE_VERSION, "/wl", 0)
    assert "gnss_heading" in info.sensor_types and "gnss_velocity" in info.sensor_types
    tf = {t.child_frame_id: t for t in convert.tf_static_for(HSUITE).transforms}
    assert tf["gnss_heading_link"].header.frame_id == "rear_body"
    assert tf["gnss_heading_link"].transform.translation.x == pytest.approx(0.4)
    # the default suites publish no heading / velocity topics
    for suite in (SUITE, load_bound("cad_wl_canonical")[1]):
        assert not {s.type for s in convert.produced(suite)} & {"gnss_heading",
                                                                 "gnss_velocity"}


def test_tf_static_for_skips_self_transforms():
    """Speed sensors reported in their mount link's own frame (track / wheel speed in
    base_link) give no base_link -> base_link transform (tf2 TF_SELF_TRANSFORM); every other
    mount stays. The wheel-loader suites keep all their mounts."""
    from coaria.machine_io import find_suite, load_suite
    for sid, selfs in (("cad_backhoe_basic/0.1", {"track_speed_left", "track_speed_right"}),
                       ("cad_dozer_basic/0.1", {"track_speed_left", "track_speed_right"}),
                       ("cad_truck_basic/0.1", {"wheel_speed"}), ("cad_wl_basic/0.1", set()),
                       ("wl_full_example/0.1", set())):
        suite = load_suite(find_suite(sid))
        ts = convert.tf_static_for(suite).transforms
        assert ts and all(t.header.frame_id != t.child_frame_id for t in ts), sid
        tf = {t.child_frame_id: t.header.frame_id for t in ts}
        assert len(tf) == len(ts)
        want = {s.frame_id: s.mount.link for s in convert.produced(suite)
                if s.type != "joint_encoder" and s.name not in selfs}
        assert tf == want, sid
        assert {s.name for s in suite.sensors if s.frame_id == s.mount.link} == selfs


def test_lockstep_gnss_heading_velocity_over_bridge():
    """Bridge with the sensor_suite override: heading / velocity messages at 10 Hz, stamped
    with the acquisition time and released 0.1 s later; heading ~ the Mock's true yaw."""
    import math
    cfg = BridgeConfig(machine_io_profile="cad_wl_canonical",
                       sensor_suite="cad_wl_gnss_heading/0.1", mode=BridgeMode.LOCKSTEP)
    with SimBridge(cfg) as br:
        assert br.io_suite.full_id == "cad_wl_gnss_heading/0.1"
        cl = Client(lockstep=True, suite=HSUITE, raw=HP.raw)
        try:
            fb = cl.step(1).feedback
            t0 = fb.stamp_ns - 10_000_000
            truth = {}
            for k in range(20):
                r = cl.step(5, command=cl.raw(k, fb=fb, accelerator=0.5, direction=1.0,
                                              steering=0.4))
                assert r.success, r.message
                fb = r.feedback
                truth[fb.stamp_ns] = br.backend.eval_ground_truth()  # privileged, test only
            wait_for(lambda: cl.syncs and cl.syncs[-1].stamp_ns == fb.stamp_ns, 5.0, "sync")
            last = dict(zip(cl.syncs[-1].sensor_names, cl.syncs[-1].published, strict=True))
            assert last["gnss_heading"] == last["gnss_velocity"] == 9  # 1.01 s
            for name in ("gnss_heading", "gnss_velocity"):
                wait_for(lambda name=name: len(cl.frames[name]) >= 9, 5.0, name)
                for m in cl.frames[name]:
                    ns = convert.time_to_ns(m.header.stamp)
                    assert (ns - t0) % 100_000_000 == 0 and ns <= fb.stamp_ns - 100_000_000
            errs = []
            for m in cl.frames["gnss_heading"]:
                ns = convert.time_to_ns(m.header.stamp)
                near = min(truth, key=lambda t, ns=ns: abs(t - ns))  # feedback 10 ms later
                assert abs(near - ns) <= 10_000_000
                yaw = convert.msg_to_frame(m, HSUITE.sensor("gnss_heading"), 1).payload[0]
                errs.append(abs(math.remainder(yaw - truth[near]["yaw"], 2 * math.pi)))
            print(f"\nMEASURED mock bridge gnss_heading |yaw err| max {max(errs):.4f} rad "
                  f"(n {len(errs)}, truth 10 ms after acquisition)")
            assert len(errs) == 9 and max(errs) < 0.08  # sd ~0.013 rad
        finally:
            cl.close()
