"""Machine I/O on the Genesis wheel loader cad_wl (public CAD export, assets/models,
0023): Genesis sensor taps resolve the cad_wl links / joints, and the cad_wl_basic suite
(cad_wl_canonical profile) gives GNSS / IMU / encoder / wheel speed frames stamped with their
acquisition time and released after their latency, directly and over the SIM bridge
(lockstep). CPU, headless.

Runs in the coaria:ros2-mio image (scripts/ros2_machine_io.sh test-genesis
tests/test_ros2_machine_io_genesis_cad_wl.py; minutes for the scene build). The ground truth
used here (sensor_taps, eval_ground_truth) is test-harness evaluation only. Bounds are loose
sanity checks of provisional parameters, not machine data; measured values are printed (-s)."""
import math
import statistics
import threading
import time

import pytest

try:  # marker skip, not a module-level skip (launch_testing plugin, see test_ros2_genesis.py)
    import genesis  # noqa: F401
    import rclpy
    from coaria_io_msgs.msg import SensorSync
    from coaria_msgs.srv import Step
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    from coaria.adapters.ros2.bridge import SENSOR_QOS, SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    from coaria.adapters.ros2.machine_io import convert
    from coaria.adapters.ros2.mapping import command_to_msg
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytest.importorskip("numpy")
pytest.importorskip("yaml")

from ros2_first_call import step_ready

from coaria.adapters.ros2.backend import make_backend
from coaria.core.contracts import ClockDomain, Stamp
from coaria.machine_io import MachineIoBackend, load_bound
from coaria.machine_io.sensors.geodesy import LocalTangentPlane
from coaria.machine_io.sensors.models import rotate
from coaria.robots.cad_models import CAD_MODELS

pytestmark = [
    pytest.mark.skipif(bool(MISSING), reason=f"ROS 2 / Genesis missing: {MISSING}"),
    pytest.mark.skipif(not CAD_MODELS["cad_wl"].available(),
                       reason="assets/models/wheel_loader_description not present"),
]

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
PROFILE = "cad_wl_canonical"
P, SUITE = load_bound(PROFILE)
RAW = P.raw  # == wheel_loader/0.1 (canonical profile)
DRIVE = {"accelerator": 0.5, "direction": 1.0, "steering": 0.3, "boom_lever": 0.5}
TICK_NS = 10_000_000
KEEP_ALL = (QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE)
            if not MISSING else None)


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


@pytest.fixture(scope="module")
def be():
    b = make_backend("genesis", TICK_NS, model="cad_wl", scenario="flat")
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


def test_cad_wl_taps_resolve_links_and_joints(be):
    be.connect()
    try:
        taps = be.sensor_taps()
        t = be._taps_setup()
        links = {n: be.robot.links[i].name for n, i in zip(t["names"], t["idx"], strict=True)}
        print(f"\nMEASURED cad_wl taps: logical -> Genesis links {links}; rear_body offset in "
              f"the base link frame {[round(float(v), 3) for v in t['rear_offset']]}")
        assert set(taps.links) == {"rear_body", "front_body", "boom", "bucket"}
        assert set(taps.joint_q) == {"articulation", "boom", "bucket"}
        rear, hinge = taps.links["rear_body"].pos, taps.links["front_body"].pos
        d = math.hypot(hinge[0] - rear[0], hinge[1] - rear[1])
        print(f"MEASURED cad_wl reset: rear_body z {rear[2]:.3f} m; rear axle -> hinge "
              f"{d:.3f} m (URDF 1.65); hinge height {hinge[2] - rear[2]:.3f} m (URDF 1.15); "
              f"joints { {k: round(v, 4) for k, v in taps.joint_q.items()} }")
        assert abs(rear[2]) < 0.15  # ground point under the rear axle
        assert d == pytest.approx(1.65, abs=0.1)
        assert hinge[2] - rear[2] == pytest.approx(1.15, abs=0.15)
    finally:
        be.disconnect()


def test_cad_wl_sensor_stamps_are_acquisition_times(be):
    """Every frame: stamp = acquisition tick (a multiple of the sensor period after the
    reset), released exactly latency later; values match the privileged state at the
    acquisition time (GNSS at the mounted antenna, encoder, wheel speed)."""
    io = MachineIoBackend(be, P, SUITE)
    io.connect()
    try:
        obs = io.observe()
        t0, epoch = obs.stamp.ns, obs.stamp.epoch
        io.send_command(RAW.command(obs.stamp, obs.stamp.ns + 10**10, 0, **DRIVE))
        ltp = LocalTangentPlane(SUITE.datum)
        spec = {s.name: s for s in SUITE.sensors}
        truth, seen = {}, []
        n = 300  # 3 s
        wall0 = time.perf_counter()
        for _ in range(n):
            o = io.step(1)
            truth[o.stamp.ns] = be.sensor_taps()  # privileged, evaluation only
            seen += [(o.stamp.ns, f) for f in o.sensors]
        wall = time.perf_counter() - wall0
        counts = {k: sum(1 for _, f in seen if f.name == k) for k in spec}
        print(f"\nMEASURED cad_wl MachineIoBackend step(1) x {n} (+ a test-side taps read per "
              f"tick): wall {wall:.2f} s; frames {counts}")
        gnss_err, art_err, ws_err, az = [], [], [], []
        for released, f in seen:
            s = spec[f.name]
            period = round(1e9 / s.rate_hz)
            assert f.stamp.epoch == epoch and f.stamp.domain is ClockDomain.SIM
            assert (f.stamp.ns - t0) % period == 0 and f.stamp.ns > t0, (f.name, f.stamp.ns)
            assert released - f.stamp.ns == s.latency_ns, (f.name, released, f.stamp.ns)
            tp = truth[f.stamp.ns]  # state at the acquisition tick
            if s.type == "gnss":
                lk = tp.links[s.mount.link]
                off = rotate(lk.quat_xyzw, s.mount.xyz)
                e, nn, u = ltp.lla_to_enu(*f.payload[:3])
                gnss_err.append(math.dist((e, nn, u), [lk.pos[i] + off[i] for i in range(3)]))
            elif s.type == "joint_encoder":
                art_err.append(abs(f.payload[0] - tp.joint_q["articulation"]))
            elif s.type == "wheel_speed":
                ws_err.append(abs(f.payload[0] - tp.wheel_surface_speed))
            elif s.type == "imu":
                az.append(f.payload[9])
        late_az = az[100:]
        print(f"MEASURED cad_wl vs state at acquisition: GNSS |err| max {max(gnss_err):.3f} m "
              f"(std 0.02/0.02/0.04); articulation |err| max {max(art_err):.4f} rad "
              f"(quantum 0.0015); wheel speed |err| max {max(ws_err):.3f} m/s (std 0.02); "
              f"imu az samples 101+: median {statistics.median(late_az):.2f}, min "
              f"{min(late_az):.2f}, max {max(late_az):.2f} m/s^2")
        assert counts["gnss_rear"] == counts["gnss_front"] == 29  # 10 Hz, 0.1 s latency, 3 s
        assert counts["imu_rear"] == counts["articulation_encoder"] == 300
        assert counts["wheel_speed"] == 150
        assert max(gnss_err) < 0.25 and max(art_err) < 0.0015 / 2 + 1e-9
        assert max(ws_err) < 0.15
        assert 5.0 < statistics.median(late_az) < 15.0  # specific force around +g (loose)
        gt = io.eval_ground_truth()
        print(f"MEASURED cad_wl truth after 3 s: x {gt['x']:.2f} y {gt['y']:.2f} yaw "
              f"{math.degrees(gt['yaw']):.1f} deg v {gt['v']:.2f}")
        assert gt["x"] > 0.3  # moved forward
    finally:
        io.disconnect()


def test_cad_wl_bridge_lockstep_sensor_stamps(be):
    """Over the SIM bridge: published sensor messages carry the acquisition stamp."""
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_wl",
                       machine_io_profile=PROFILE)
    with SimBridge(cfg, backend=be):
        ctx = Context()
        rclpy.init(context=ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        node = Node("coaria_mio_cad_wl_client", context=ctx)
        syncs, frames = [], {s.name: [] for s in convert.produced(SUITE)}
        node.create_subscription(SensorSync, "/wheel_loader/machine_io/sensor_sync",
                                 syncs.append, KEEP_ALL)
        for s in convert.produced(SUITE):
            node.create_subscription(convert.MSG_TYPES[s.type],
                                     convert.sensor_topic("/wheel_loader", s),
                                     frames[s.name].append, SENSOR_QOS)
        cli = node.create_client(Step, "/wheel_loader/step")
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        try:
            assert step_ready(cli)

            def step(ticks, command=None):
                req = Step.Request(ticks=ticks)
                if command is not None:
                    req.with_command, req.command = True, command
                fut = cli.call_async(req)
                wait_for(fut.done, 60.0, "step")
                r = fut.result()
                assert r.success, r.message
                return r.feedback

            fb = step(1)
            t0, epoch = fb.stamp_ns - TICK_NS, fb.epoch
            for k in range(10):  # 1 s
                fb = step(10, command_to_msg(RAW.command(
                    Stamp(fb.stamp_ns, ClockDomain.SIM, fb.epoch), fb.stamp_ns + 150_000_000,
                    k, **DRIVE)))
            wait_for(lambda: syncs and syncs[-1].stamp_ns == fb.stamp_ns, 10.0, "sync")
            counts = dict(zip(syncs[-1].sensor_names, syncs[-1].published, strict=True))
            for name, n in counts.items():
                wait_for(lambda name=name, n=n: len(frames[name]) >= n, 10.0, name)
            spec = {s.name: s for s in SUITE.sensors}
            for name, msgs in frames.items():
                period = round(1e9 / spec[name].rate_hz)
                for m in msgs:
                    ns = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
                    assert (ns - t0) % period == 0 and ns <= fb.stamp_ns - spec[name].latency_ns
            last_gnss = frames["gnss_rear"][-1].header.stamp
            print(f"\nMEASURED cad_wl lockstep 1.01 s: sensor msgs {counts}; last gnss_rear "
                  f"stamp {last_gnss.sec}.{last_gnss.nanosec:09d} at feedback "
                  f"{fb.stamp_ns / 1e9:.2f} s (epoch {epoch})")
            assert counts["imu_rear"] == 101 and counts["gnss_rear"] == 9
        finally:
            ex.shutdown(timeout_sec=2.0)
            th.join(timeout=5.0)
            node.destroy_node()
            rclpy.shutdown(context=ctx)


def test_cad_wl_gnss_heading_and_velocity(be):
    """Optional types (example suite cad_wl_gnss_heading): on Genesis the
    dual-antenna heading tracks the true yaw of the rear body (and of the baseline) within its
    noise, and the GNSS velocity tracks the antenna velocity (body velocity + w x r); frames
    carry the acquisition stamp and are released 0.1 s later. Truth from the privileged taps
    (evaluation only)."""
    _, hs = load_bound(PROFILE, "cad_wl_gnss_heading/0.1")
    io = MachineIoBackend(be, P, hs, check_binding=False)  # bound by load_bound
    io.connect()
    try:
        obs = io.observe()
        t0 = obs.stamp.ns
        hspec, vspec = hs.sensor("gnss_heading"), hs.sensor("gnss_velocity")
        sec = hspec.param("secondary_xyz")
        base = [sec[i] - hspec.mount.xyz[i] for i in range(3)]
        truth, seen = {}, []
        drive = dict(DRIVE, boom_lever=0.0)
        for k in range(400):  # 4 s
            if k % 5 == 0:
                o = io.observe()
                io.send_command(RAW.command(o.stamp, o.stamp.ns + 150_000_000, k // 5,
                                            **drive))
            o = io.step(1)
            truth[o.stamp.ns] = be.sensor_taps()
            seen += [(o.stamp.ns, f) for f in o.sensors
                     if f.name in ("gnss_heading", "gnss_velocity")]
        yaw_err, body_err, pitch_err, vel_err, speeds, yaws = [], [], [], [], [], []
        for released, f in seen:
            assert released - f.stamp.ns == 100_000_000
            assert (f.stamp.ns - t0) % 100_000_000 == 0
            lk = truth[f.stamp.ns].links["rear_body"]
            if f.name == "gnss_heading":
                b = rotate(lk.quat_xyzw, base)
                yaw_b = math.atan2(b[1], b[0])
                pitch_b = -math.atan2(b[2], math.hypot(b[0], b[1]))
                x, y, z, w = lk.quat_xyzw
                yaw_body = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                yaw_err.append(abs(math.remainder(f.payload[0] - yaw_b, 2 * math.pi)))
                body_err.append(abs(math.remainder(f.payload[0] - yaw_body, 2 * math.pi)))
                pitch_err.append(abs(f.payload[1] - pitch_b))
                yaws.append(yaw_body)
            else:
                r = rotate(lk.quat_xyzw, vspec.mount.xyz)
                wr = (lk.ang_vel[1] * r[2] - lk.ang_vel[2] * r[1],
                      lk.ang_vel[2] * r[0] - lk.ang_vel[0] * r[2],
                      lk.ang_vel[0] * r[1] - lk.ang_vel[1] * r[0])
                want = [lk.lin_vel[i] + wr[i] for i in range(3)]
                vel_err.append(max(abs(f.payload[i] - want[i]) for i in range(3)))
                speeds.append(math.hypot(want[0], want[1]))
        sd_yaw = statistics.median(math.sqrt(f.payload[2]) for _, f in seen
                                   if f.name == "gnss_heading")
        rms = math.sqrt(statistics.mean(e * e for e in yaw_err))
        print(f"\nMEASURED cad_wl gnss_heading (39 frames expected): n {len(yaw_err)}; |yaw - "
              f"baseline yaw| max {max(yaw_err):.4f} rms {rms:.4f} rad (reported sd "
              f"{sd_yaw:.4f}); |yaw - rear_body yaw| max {max(body_err):.4f} rad; |pitch err| "
              f"max {max(pitch_err):.4f} rad; true yaw range {min(yaws):.3f}..{max(yaws):.3f}")
        print(f"MEASURED cad_wl gnss_velocity: n {len(vel_err)}; |v - antenna v| max "
              f"{max(vel_err):.3f} m/s (std 0.03/0.03/0.05); antenna speed max "
              f"{max(speeds):.2f} m/s")
        assert len(yaw_err) == len(vel_err) == 39  # 10 Hz, 0.1 s latency, 4 s
        assert max(yaw_err) < 5 * sd_yaw and rms < 2 * sd_yaw
        assert max(body_err) < 5 * sd_yaw + 0.02  # level ground: baseline yaw ~ body yaw
        assert max(vel_err) < 5 * 0.05
        assert max(yaws) - min(yaws) > 0.2 and max(speeds) > 1.0  # it drove and turned
    finally:
        io.disconnect()
