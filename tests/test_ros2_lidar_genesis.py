"""SIM bridge LiDAR on the Genesis wheel loader: cad_wl (public), CPU physics, roof
LiDAR scanned on the T0 height field by the LiDAR worker thread, end to end through ROS.

Runs in the coaria:ros2-mio image (scripts/ros2_machine_io.sh test-genesis
tests/test_ros2_lidar_genesis.py). Minutes (one scene build per bridge). Measured values are
printed (-s). `GenesisClient` is shared with tests/test_ros2_site_sensors_genesis.py."""
import threading
import time

import pytest

np = pytest.importorskip("numpy")

try:  # marker skip, not a module-level skip (launch_testing plugin, see test_ros2_genesis.py)
    import genesis  # noqa: F401
    import rclpy
    from coaria_io_msgs.msg import SensorFrameInfo, SensorSync
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Reset, Step
    from diagnostic_msgs.msg import DiagnosticStatus
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from ros2_first_call import step_ready
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
    from tf2_msgs.msg import TFMessage

    from coaria.adapters.ros2 import sensor_convert as sc
    from coaria.adapters.ros2.bridge import CAMERA_RT_QOS, CLOCK_QOS, FEEDBACK_QOS, SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"ROS 2 / Genesis missing: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
NS = "/wheel_loader"
SCAN_NS = 100_000_000  # 10 Hz
KEEP_ALL = (QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE) if not MISSING else None)
TF_STATIC_QOS = (QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL) if not MISSING else None)


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)
    monkeypatch.delenv("COARIA_EVAL_GT", raising=False)


def wait_for(pred, timeout=10.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.005)
    raise AssertionError(f"timeout waiting for {what}")


def ns_of(t) -> int:
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


def counts(sync) -> dict[str, int]:
    return dict(zip(sync.sensor_names, sync.published, strict=True))


class GenesisClient:
    """Test-side node in its own Context: clouds, images, frame_info, sync markers, feedback,
    /clock, joint_states, /tf_static, bridge_status, step and reset services."""

    def __init__(self, lockstep: bool, lidars=("roof",), cams=()):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node("coaria_genesis_sensor_test_client", context=self.ctx)
        self.lock = threading.Lock()
        self.fb, self.syncs, self.status, self.tf, self.js, self.clock = [], [], [], [], [], []
        self.cloud = {k: [] for k in lidars}
        self.cmeta = {k: [] for k in lidars}
        self.img = {c: [] for c in cams}
        self.info = {c: [] for c in cams}
        self.imeta = {c: [] for c in cams}
        qos = KEEP_ALL if lockstep else CAMERA_RT_QOS
        for k in lidars:
            topic = sc.lidar_topic(NS, k)
            n.create_subscription(PointCloud2, topic,
                                  lambda m, k=k: self._add(self.cloud[k], m), qos)
            n.create_subscription(SensorFrameInfo, f"{topic}/frame_info",
                                  lambda m, k=k: self._add(self.cmeta[k], m), qos)
        for c in cams:
            n.create_subscription(Image, sc.camera_topic(NS, c, "image_raw"),
                                  lambda m, c=c: self._add(self.img[c], m), qos)
            n.create_subscription(CameraInfo, sc.camera_topic(NS, c, "camera_info"),
                                  lambda m, c=c: self._add(self.info[c], m), qos)
            n.create_subscription(SensorFrameInfo, sc.camera_topic(NS, c, "frame_info"),
                                  lambda m, c=c: self._add(self.imeta[c], m), qos)
        n.create_subscription(MachineFeedbackMsg, f"{NS}/feedback",
                              lambda m: self._add(self.fb, m), FEEDBACK_QOS)
        n.create_subscription(SensorSync, f"{NS}/sensors/sync",
                              lambda m: self._add(self.syncs, m), KEEP_ALL)
        n.create_subscription(DiagnosticStatus, f"{NS}/bridge_status",
                              lambda m: self._add(self.status, m), FEEDBACK_QOS)
        n.create_subscription(TFMessage, "/tf_static", lambda m: self._add(self.tf, m),
                              TF_STATIC_QOS)
        n.create_subscription(JointState, f"{NS}/joint_states",
                              lambda m: self._add(self.js, m), KEEP_ALL)
        n.create_subscription(Clock, "/clock", lambda m: self._add(self.clock, m), CLOCK_QOS)
        self.step_cli = n.create_client(Step, f"{NS}/step")
        self.reset_cli = n.create_client(Reset, f"{NS}/reset")
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _add(self, lst, m):
        with self.lock:
            lst.append(m)

    def clouds(self, name="roof"):
        with self.lock:
            return list(self.cloud[name])

    def cmetas(self, name="roof"):
        with self.lock:
            return [(m.epoch, m.stamp_ns, m.sequence) for m in self.cmeta[name]]

    def imetas(self, name="ego"):
        with self.lock:
            return [(m.epoch, m.stamp_ns, m.sequence) for m in self.imeta[name]]

    def latest(self):
        with self.lock:
            return self.fb[-1] if self.fb else None

    def call(self, cli, req, timeout=120.0):
        assert cli.wait_for_service(timeout_sec=30.0)
        assert cli is not self.step_cli or step_ready(cli, 30.0)
        fut = cli.call_async(req)
        wait_for(fut.done, timeout, "service response")
        return fut.result()

    def step(self, ticks):
        return self.call(self.step_cli, Step.Request(ticks=ticks))

    def reset(self, seed=0):
        return self.call(self.reset_cli, Reset.Request(seed=seed))

    def wait_sync(self, pred, timeout=30.0):
        def hit():
            with self.lock:
                return [s for s in self.syncs if pred(s)]
        wait_for(lambda: bool(hit()), timeout, "sensor sync")
        return hit()[-1]

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def check_cloud_msg(m, frame_id):
    """PointCloud2 layout: x y z intensity float32, unorganised."""
    assert m.header.frame_id == frame_id and m.height == 1 and m.width > 0
    assert [(f.name, f.datatype, f.count) for f in m.fields] == [
        (k, 7, 1) for k in ("x", "y", "z", "intensity")]  # 7 = PointField.FLOAT32
    assert m.point_step == 16 and m.row_step == 16 * m.width and not m.is_bigendian
    pts, inten = sc.pointcloud2_points(m)
    assert pts.dtype == np.float32 and np.isfinite(pts).all()
    assert 0.0 <= float(inten.min()) and float(inten.max()) <= 1.0
    return pts, inten


def tf_by_child(cl):
    wait_for(lambda: cl.tf, 30.0, "/tf_static")
    time.sleep(0.2)
    assert len(cl.tf) == 1  # one message (transient local, depth 1)
    return {t.child_frame_id: t for t in cl.tf[0].transforms}


def ready(cl, topic):
    wait_for(lambda: cl.node.count_publishers(topic) >= 1, 60.0, f"publisher of {topic}")
    time.sleep(0.5)  # reliable subscriptions matched


# ------------------------------------------------------------------ lockstep
def test_cad_wl_lockstep_xyzirt_fields():
    """--lidar-fields xyzirt on the Genesis cad_wl: point_step 22, ring =
    the channel of the point's elevation, time = azimuth fraction of 1 / lidar_hz. One sensor
    pose per scan (no motion skew), so each point's direction gives its beam."""
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_wl",
                       scenario="flat", lidars=("roof",), lidar_fields="xyzirt",
                       status_period_s=0.5)
    with SimBridge(cfg) as br:
        cl = GenesisClient(lockstep=True)
        try:
            base = sc.lidar_topic(NS, "roof")
            ready(cl, base)
            assert cl.step(20).success
            wait_for(lambda: len(cl.clouds()) == 2, 30.0, "2 clouds")
            m = cl.clouds()[-1]
            assert m.header.frame_id == "lidar_roof" and ns_of(m.header.stamp) == 2 * SCAN_NS
            assert [(f.name, f.offset, f.datatype, f.count) for f in m.fields] == [
                ("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1), ("intensity", 12, 7, 1),
                ("ring", 16, 4, 1), ("time", 18, 7, 1)]
            assert m.point_step == 22 and m.row_step == 22 * m.width and not m.is_bigendian
            pts, inten = sc.pointcloud2_points(m)
            ring, tm = sc.pointcloud2_ring_time(m)
            assert len(pts) > 1000 and np.isfinite(pts).all()
            assert 0.0 <= float(inten.min()) and float(inten.max()) <= 1.0
            el = np.degrees(np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1])))
            elev = np.arange(-15.0, 16.0, 2.0)  # generic16
            assert ring.max() < 16
            assert np.abs(el - elev[ring]).max() < 1e-2
            az = np.mod(np.arctan2(pts[:, 1], pts[:, 0]), 2 * np.pi)
            k = np.rint(az / (2 * np.pi / 1024)) % 1024
            assert np.abs(tm - k * (0.1 / 1024)).max() < 1e-6 and tm.max() < 0.1
            print(f"cad_wl xyzirt: {len(pts)} points, rings {sorted(set(ring.tolist()))}, "
                  f"stats {br.lidar_stats()}")
        finally:
            cl.close()


@pytest.mark.parametrize("objects", ["off", "all"])
def test_cad_wl_truck_loading_lidar_objects(objects):
    """--lidar-objects on the truck-loading layout (static cad_truck at
    (3, -10)): with "all" the cloud has the truck's chassis / cab / bed walls (points more than
    1 m above the flat ground at 8..12 m to the right); with "off" (default) there are none,
    only the terrain. The status reports the mode."""
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_wl",
                       scenario="truck_loading", lidars=("roof",), lidar_objects=objects,
                       status_period_s=0.5)
    with SimBridge(cfg) as br:
        cl = GenesisClient(lockstep=True)
        try:
            ready(cl, sc.lidar_topic(NS, "roof"))
            assert cl.step(10).success
            wait_for(lambda: len(cl.clouds()) == 1, 30.0, "1 cloud")
            pts, _ = check_cloud_msg(cl.clouds()[-1], "lidar_roof")
            # LiDAR frame ~ base + (0.9, 0, 2.83): the flat ground is about 3.5 m below (the
            # lowest points; with "all" the machine's own hood / boom are seen nearby)
            ground = float(np.percentile(pts[:, 2], 5))
            truck = ((pts[:, 1] > -12.0) & (pts[:, 1] < -8.0)
                     & (pts[:, 2] > ground + 1.0))
            st = br.lidar_stats()
            assert st["lidar_objects"] == objects
            if objects == "off":
                assert truck.sum() == 0
            else:
                assert truck.sum() > 50
            print(f"cad_wl truck_loading objects={objects}: {len(pts)} points, truck "
                  f"{int(truck.sum())}, ground {ground:.2f}, stats {st}")
        finally:
            cl.close()


def test_cad_wl_lockstep_every_scan_geometry_tf_and_reset():
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_wl",
                       scenario="flat", lidars=("roof",), publish_tf_static=True,
                       status_period_s=0.5)
    with SimBridge(cfg) as br:
        cl = GenesisClient(lockstep=True)
        try:
            base = sc.lidar_topic(NS, "roof")
            ready(cl, base)
            ext = br.backend.lidar_extrinsics()["roof"]
            h = float(ext["T"][2][3])
            print("cad_wl roof LiDAR extrinsic", ext["parent"], np.round(ext["T"], 3).tolist())
            assert ext["parent"] == "rear_body" and 2.5 < h < 4.0
            tf = tf_by_child(cl)
            assert set(tf) == {"lidar_roof"}
            assert tf["lidar_roof"].header.frame_id == "rear_body"
            assert tf["lidar_roof"].transform.translation.z == pytest.approx(h)
            # 1.5 s in mixed step sizes; every scan (tick 10, 20, ...) is published. Lockstep
            # scans inline: a scan is in the marker of its own step
            ticks = [1, 3, 7, 10, 25, 4, 50, 2, 8, 40]
            t0 = time.perf_counter()
            for k in ticks:
                r = cl.step(k)
                assert r.success, r.message
            wall = time.perf_counter() - t0
            total = sum(ticks)
            assert total == 150 and r.feedback.stamp_ns == total * 10_000_000
            epoch = r.feedback.epoch
            sync = cl.wait_sync(lambda s: s.stamp_ns == total * 10_000_000)
            n = counts(sync)["lidar_roof"]
            print(f"cad_wl lockstep: {total} ticks in {wall:.2f} s wall, {n} clouds at the last "
                  f"step's sync, stats {br.lidar_stats()}")
            assert n == total // 10
            wait_for(lambda: len(cl.clouds()) == n and len(cl.cmetas()) == n, 30.0,
                     f"{n} clouds")
            want = [k * SCAN_NS for k in range(1, n + 1)]
            assert [ns_of(m.header.stamp) for m in cl.clouds()] == want
            assert cl.cmetas() == [(epoch, t, k) for k, t in enumerate(want)]
            # every earlier sync marker counts what was received up to it (cumulative)
            seen = [s for s in cl.syncs if s.epoch == epoch]
            assert [counts(s)["lidar_roof"] for s in seen] == sorted(
                counts(s)["lidar_roof"] for s in seen)
            for s in seen:
                assert counts(s)["lidar_roof"] == s.stamp_ns // SCAN_NS
            # geometry: flat ground, LiDAR h above it -> the cloud is one plane at z = -h,
            # tilted only by the machine's pitch / roll on its tyres (sub-degree here: the
            # physical cad_wl rocks after the start)
            zs, frac, fits = [], [], []
            for m in cl.clouds():
                pts, _ = check_cloud_msg(m, "lidar_roof")
                near = np.abs(pts[:, 2] + h) < 0.15
                frac.append(float(near.mean()))
                zs.append(float(np.median(pts[:, 2])))
                rng = np.linalg.norm(pts, axis=1)
                # least-squares plane z = a x + b y + c of the cloud (tilt of the LiDAR)
                A = np.c_[pts[:, 0], pts[:, 1], np.ones(len(pts))]
                a, b, c0 = np.linalg.lstsq(A, pts[:, 2], rcond=None)[0]
                res = float(np.sqrt(np.mean((A @ (a, b, c0) - pts[:, 2]) ** 2)))
                fits.append((np.degrees(np.arctan(a)), np.degrees(np.arctan(b)), c0, res))
                print(f"  t={ns_of(m.header.stamp) / 1e9:.1f} n={m.width} plane "
                      f"pitch={np.degrees(np.arctan(a)):.2f} roll={np.degrees(np.arctan(b)):.2f}"
                      f" deg c={c0:.3f} (h={h:.3f}) z p5/50/95="
                      f"{np.round(np.percentile(pts[:, 2], [5, 50, 95]), 3).tolist()} "
                      f"rms={res:.4f}")
                assert rng.min() >= 0.5 - 1e-3 and rng.max() <= 100.0 + 1e-3
            print(f"points/cloud {[m.width for m in cl.clouds()]}, median z {np.round(zs, 3)}, "
                  f"fraction |z+h|<0.15 {np.round(frac, 3)}")
            assert frac[0] > 0.8  # machine still level at the first scan
            for pitch, roll, c0, res in fits:
                assert abs(pitch) < 3.0 and abs(roll) < 3.0
                assert abs(c0 + h) < 0.15 and res < 0.05, (pitch, roll, c0, res)
            # generic16: 8 of 16 channels look down (-15..-1 deg), 1024 points each
            assert all(4 * 1024 <= m.width <= 8 * 1024 for m in cl.clouds())
            st = br.lidar_stats()
            assert st["lidar_queue_overflow"] == 0 and st["lidar_drain_dropped"] == 0
            assert st["lidar_stale_dropped"] == 0 and st["lidar_skipped"] == 0
            # reset: the scan still running (if any) is published in the old epoch first
            rr = cl.reset(seed=0)
            assert rr.success, rr.message
            e1 = rr.epoch
            assert e1 == epoch + 1 and rr.feedback.stamp_ns == 0
            cl.wait_sync(lambda s: s.epoch == e1)  # the reset's marker, after the tail's
            with cl.lock:
                old_n = max(counts(s)["lidar_roof"] for s in cl.syncs if s.epoch == epoch)
            print(f"tail published {br.lidar_tail_published}, old-epoch clouds {old_n}")
            assert br.lidar_tail_published == 0  # inline: nothing left running at the reset
            assert old_n == total // 10  # the 1.5 s scan is not lost
            wait_for(lambda: len(cl.cmetas()) == old_n, 30.0, "old-epoch tail")
            assert cl.cmetas() == [(epoch, k * SCAN_NS, k - 1) for k in range(1, old_n + 1)]
            n_before = len(cl.cmetas())
            for k in (5, 5, 10, 11):
                r = cl.step(k)
                assert r.success and r.feedback.epoch == e1
            sync = cl.wait_sync(lambda s: s.epoch == e1 and s.stamp_ns == 310_000_000)
            n1 = counts(sync)["lidar_roof"]
            # 0.1, 0.2, 0.3 s (lockstep scans inline: the scan of the step's last tick is in
            # that step's marker); no t = 0 scan after the reset
            assert n1 == 3
            wait_for(lambda: len(cl.cmetas()) == n_before + n1, 30.0, "new-epoch clouds")
            assert cl.cmetas()[n_before:] == [(e1, k * SCAN_NS, k - 1)
                                              for k in range(1, n1 + 1)]
            assert br.lidar_stats()["lidar_stale_dropped"] == 0
        finally:
            cl.close()


# ------------------------------------------------------------------ realtime
def test_cad_wl_realtime_lidar_latest_wins_and_status():
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, backend="genesis", model="cad_wl",
                       scenario="flat", lidars=("roof",), status_period_s=0.5)
    with SimBridge(cfg) as br:
        cl = GenesisClient(lockstep=False)
        try:
            base = sc.lidar_topic(NS, "roof")
            wait_for(lambda: cl.node.count_publishers(base) >= 1, 60.0, "cloud publisher")
            q = cl.node.get_publishers_info_by_topic(base)[0].qos_profile
            assert q.reliability == ReliabilityPolicy.BEST_EFFORT
            wait_for(lambda: len(cl.cmetas()) >= 2, 60.0, "first clouds")
            n0, w0 = len(cl.cmetas()), time.monotonic()
            s0 = cl.latest().stamp_ns
            time.sleep(4.0)
            n1, w1 = len(cl.cmetas()), time.monotonic()
            s1 = cl.latest().stamp_ns
            rtf = (s1 - s0) / 1e9 / (w1 - w0)
            hz = (n1 - n0) / (w1 - w0)
            st, ls = br.stats(), br.lidar_stats()
            with cl.lock:
                status = cl.status[-1] if cl.status else None
            vals = {kv.key: kv.value for kv in status.values} if status else {}
            print(f"cad_wl realtime lidar: rtf={rtf:.3f} cloud_rx_hz={hz:.2f} "
                  f"overruns={st['overruns']} ticks={st['ticks']} "
                  f"step_ms_mean={st['step_ms_mean']:.2f} step_ms_max={st['step_ms_max']:.2f} "
                  f"lidar={ls} status_level={status.level if status else None} "
                  f"status_msg={status.message if status else None!r}")
            ms = cl.cmetas()
            assert all(t % SCAN_NS == 0 and t > 0 for _, t, _ in ms)
            assert [t for _, t, _ in ms] == sorted(t for _, t, _ in ms)
            seqs = [s for _, _, s in ms]
            assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
            assert hz > 3.0  # loose; the measured rate is printed
            assert status is not None and vals.get("lidars") == "roof"
            assert status.level in (DiagnosticStatus.OK, DiagnosticStatus.WARN)
            m = cl.clouds()[-1]
            check_cloud_msg(m, "lidar_roof")
        finally:
            cl.close()
