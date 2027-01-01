"""Machine I/O on the Genesis wheel loader: Genesis sensor taps, the SIM bridge
with a profile (lockstep and realtime), and the controller node, cad_wl (public), CPU, headless.

Runs in the coaria:ros2-mio image (scripts/ros2_machine_io.sh test-genesis; minutes for the
scene build). One Genesis build per module; each user connects it again (new epoch).
Bounds are loose sanity checks of provisional parameters, not machine data; the measured
values are printed (-s) for the work log."""
import math
import threading
import time

import pytest

try:  # marker skip, not a module-level skip (launch_testing plugin, see test_ros2_genesis.py)
    import genesis  # noqa: F401
    import rclpy
    from coaria_io_msgs.msg import SensorSync
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Step
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    from coaria.adapters.ros2.bridge import FEEDBACK_QOS, SENSOR_QOS, SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    from coaria.adapters.ros2.machine_io import convert
    from coaria.adapters.ros2.machine_io.controller_node import ControllerNode
    from coaria.adapters.ros2.mapping import command_to_msg
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytest.importorskip("numpy")
pytest.importorskip("yaml")

from ros2_first_call import step_ready

from coaria.adapters.ros2.backend import make_backend
from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA
from coaria.machine_io import MachineIoBackend, load_bound
from coaria.machine_io.sensors.geodesy import LocalTangentPlane
from coaria.machines.wheel_loader_io import INTENT_SCHEMA

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"ROS 2 / Genesis missing: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
PROFILE = "wl_ecu_example"
P, SUITE = load_bound(PROFILE)
RAW = P.raw
DRIVE = {"steer_valve": 50, "boom_valve": 70, "bucket_valve": 50, "accel_pedal_pct": 75,
         "brake_pct": 0, "fnr": 1, "parking": 0}
KEEP_ALL = (QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE)
            if not MISSING else None)


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


@pytest.fixture(scope="module")
def be():
    b = make_backend("genesis", 10_000_000, model="cad_wl", scenario="flat")
    yield b
    if b._connected:
        b.disconnect()


def wait_for(pred, timeout=10.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.01)
    raise AssertionError(f"timeout waiting for {what}")


def test_sensor_taps_and_step_loop_overhead(be):
    """Genesis taps (logical links, joints) and the wall time per simulated second of the
    MachineIoBackend step(1) loop with sensors vs the bare backend step(n) (E2 metric)."""
    be.connect()
    taps = be.sensor_taps()
    assert set(taps.links) == {"rear_body", "front_body", "boom", "bucket"}
    rear = taps.links["rear_body"]
    assert abs(rear.pos[2]) < 0.15  # ground point under the rear axle
    hinge = taps.links["front_body"].pos
    assert 1.0 < hinge[0] - rear.pos[0] < 2.5  # cad_wl: rear axle -> hinge 1.65 m
    assert set(taps.joint_q) == {"articulation", "boom", "bucket"}
    obs = be.observe()
    S = WHEEL_LOADER_SCHEMA
    n = 200
    be.send_command(S.command(obs.stamp, obs.stamp.ns + 10**10, 0, accelerator=0.5,
                              direction=1.0))
    t0 = time.perf_counter()
    be.step(n)
    bare = (time.perf_counter() - t0) / (n / 100)
    be.disconnect()
    io = MachineIoBackend(be, P, SUITE)
    io.connect()
    obs = io.observe()
    io.send_command(RAW.command(obs.stamp, obs.stamp.ns + 10**10, 0, **DRIVE))
    t0 = time.perf_counter()
    o = io.step(n)
    wrapped = (time.perf_counter() - t0) / (n / 100)
    print(f"\nMEASURED genesis cad_wl CPU: bare step({n}) {bare:.3f} s wall per sim s; "
          f"MachineIoBackend step(1) loop + {len(SUITE.sensors)} sensors {wrapped:.3f} s "
          f"wall per sim s ({wrapped / bare:.2f}x)")
    names = {f.name for f in o.sensors}
    assert {"gnss_rear", "imu_rear", "boom_encoder", "wheel_speed"} <= names
    imu = [f.payload for f in o.sensors if f.name == "imu_rear"]
    az = sorted(p[9] for p in imu)
    late = sorted(p[9] for p in imu[100:])  # after the post-reset settling (docs/machine_io.md)
    print(f"MEASURED imu_rear az over {len(az)} samples (accelerating from reset, includes "
          f"the post-reset drop): median {az[len(az) // 2]:.2f}, min {az[0]:.2f}, max "
          f"{az[-1]:.2f} m/s^2; samples 101-200: min {late[0]:.2f}, max {late[-1]:.2f}")
    assert 5.0 < az[len(az) // 2] < 15.0  # specific force around +g (loose)
    gt = io.eval_ground_truth()
    assert gt["x"] > 0.05 and o.machine.schema_id == RAW.id
    io.disconnect()


class Client:
    def __init__(self, lockstep):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("coaria_mio_genesis_client", context=self.ctx)
        self.lock = threading.Lock()
        self.fb, self.syncs = [], []
        self.frames = {s.name: [] for s in convert.produced(SUITE)}
        self.node.create_subscription(MachineFeedbackMsg, "/wheel_loader/feedback",
                                      self.fb.append, FEEDBACK_QOS)
        self.node.create_subscription(SensorSync, "/wheel_loader/machine_io/sensor_sync",
                                      self.syncs.append, KEEP_ALL)
        for s in convert.produced(SUITE):
            self.node.create_subscription(convert.MSG_TYPES[s.type],
                                          convert.sensor_topic("/wheel_loader", s),
                                          self.frames[s.name].append, SENSOR_QOS)
        self.step_cli = self.node.create_client(Step, "/wheel_loader/step") if lockstep else None
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def step(self, ticks, command=None):
        assert step_ready(self.step_cli)
        req = Step.Request(ticks=ticks)
        if command is not None:
            req.with_command, req.command = True, command
        fut = self.step_cli.call_async(req)
        wait_for(fut.done, 60.0, "step")
        return fut.result()

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def test_bridge_lockstep_raw_and_sensors(be):
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis",
                       machine_io_profile=PROFILE)
    with SimBridge(cfg, backend=be) as br:
        cl = Client(lockstep=True)
        try:
            fb = cl.step(1).feedback
            t0 = time.perf_counter()
            for k in range(20):  # 2 s
                r = cl.step(10, command=command_to_msg(RAW.command(
                    Stamp(fb.stamp_ns, ClockDomain.SIM, fb.epoch), fb.stamp_ns + 150_000_000,
                    k, **DRIVE)))
                assert r.success, r.message
                fb = r.feedback
            wall = time.perf_counter() - t0
            out = RAW.named(tuple(fb.values), outputs=True)
            wait_for(lambda: cl.syncs and cl.syncs[-1].stamp_ns == fb.stamp_ns, 10.0, "sync")
            counts = dict(zip(cl.syncs[-1].sensor_names, cl.syncs[-1].published, strict=True))
            for name, n in counts.items():
                wait_for(lambda name=name, n=n: len(cl.frames[name]) >= n, 10.0, name)
            ltp = LocalTangentPlane(SUITE.datum)
            g0, g1 = cl.frames["gnss_rear"][0], cl.frames["gnss_rear"][-1]
            e0 = ltp.lla_to_enu(g0.latitude, g0.longitude, g0.altitude)
            e1 = ltp.lla_to_enu(g1.latitude, g1.longitude, g1.altitude)
            boom = [m.position[0] for m in cl.frames["boom_encoder"]]
            print(f"\nMEASURED genesis lockstep 2 s: wall {wall:.2f} s (RTF {2.0 / wall:.2f}); "
                  f"vehicle_speed {out['vehicle_speed']:.2f} m/s; rear GNSS moved "
                  f"{e1[0] - e0[0]:.2f} m east; boom {boom[0]:.3f} -> {boom[-1]:.3f} rad; "
                  f"sensor msgs {sum(counts.values())}; step_ms_mean "
                  f"{br.stats()['step_ms_mean']:.2f}")
            assert out["vehicle_speed"] > 0.2 and out["fnr_state"] == 1.0
            assert e1[0] - e0[0] > 0.2 and boom[-1] > boom[0] + 0.05
            assert counts["imu_rear"] == 201 and counts["gnss_rear"] == 19
            assert br.backend.counters["rejected"] == 0
            topics = dict(cl.node.get_topic_names_and_types())
            assert not [t for t in topics if t.startswith("/coaria_eval")]
            assert "/wheel_loader/joint_states" not in topics
        finally:
            cl.close()


def test_controller_lockstep_drives_genesis(be):
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis",
                       machine_io_profile=PROFILE)
    with SimBridge(cfg, backend=be) as br:
        node = ControllerNode("wheel_loader", PROFILE, drive="lockstep", steps=100)  # 5 s
        epoch = br.backend.observe().stamp.epoch
        node.set_epoch(epoch)
        node._on_intent(command_to_msg(INTENT_SCHEMA.command(
            Stamp(0, ClockDomain.SIM, epoch), 10**12, 0, vehicle_velocity=1.0, yaw_rate=0.1)))
        sources = []
        node.on_command = lambda raw, info, fb: sources.append(info.source)
        t0 = time.perf_counter()
        with node:
            wait_for(lambda: node.steps >= 100, 300.0, "100 lockstep steps")
        wall = time.perf_counter() - t0
        gt = br.backend.eval_ground_truth()  # evaluation only (test harness)
    print(f"\nMEASURED genesis controller lockstep 5 s: wall {wall:.2f} s; truth x {gt['x']:.2f} "
          f"y {gt['y']:.2f} yaw {math.degrees(gt['yaw']):.1f} deg v {gt['v']:.2f}; "
          f"sources intent={sources.count('intent')} fallback={sources.count('fallback')}")
    assert node.step_failures == 0 and sources.count("intent") >= 95
    assert gt["x"] > 1.0 and gt["yaw"] > 0.05  # forward and turning left (yaw rate > 0)


def test_bridge_realtime_publishes_sensors(be):
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, backend="genesis",
                       machine_io_profile=PROFILE)
    with SimBridge(cfg, backend=be) as br:
        cl = Client(lockstep=False)
        try:
            time.sleep(3.0)
            st = br.stats()
            got = {k: len(v) for k, v in cl.frames.items()}
            print(f"\nMEASURED genesis realtime 3 s wall: ticks {st['ticks']}, overruns "
                  f"{st['overruns']}, step_ms_mean {st['step_ms_mean']:.2f}, max "
                  f"{st['step_ms_max']:.2f}; sensor msgs {got}; queue overflow "
                  f"{br.frames_overflow}")
            assert st["ticks"] > 20 and all(got[n] > 0 for n in ("imu_rear", "wheel_speed"))
            assert cl.fb and cl.fb[-1].schema_id == RAW.id
        finally:
            cl.close()
