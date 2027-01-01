"""SIM bridge LiDAR, Mock backend with synthetic flat-ground clouds, through ROS.
Runs in the coaria:ros2-mio container (scripts/ros2_machine_io.sh test tests/test_ros2_lidar.py);
skipped where rclpy, coaria_msgs (with srv/Reset) or coaria_io_msgs (with SensorFrameInfo) is
not importable."""
import threading
import time

import pytest

# Skip by marker, not by a module-level pytest.skip (see tests/test_ros2_machine_io_bridge.py).
try:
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
    from sensor_msgs.msg import JointState, PointCloud2
    from tf2_msgs.msg import TFMessage

    from coaria.adapters.ros2 import bridge as bridge_mod
    from coaria.adapters.ros2 import sensor_convert as sc
    from coaria.adapters.ros2.bridge import CAMERA_RT_QOS, FEEDBACK_QOS, SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

np = pytest.importorskip("numpy")

from ros2_first_call import request_seen, step_ready

from coaria.backends.mock_machine import MOCK_LIDAR_HEIGHT, MockMachineBackend

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs with Reset + "
                                f"coaria_io_msgs with SensorFrameInfo) not available: {MISSING}")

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


def wait_for(pred, timeout=5.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.005)
    raise AssertionError(f"timeout waiting for {what}")


def ns_of(t) -> int:
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


class Client:
    def __init__(self, lockstep: bool, lidars=("roof",), sync_topic="sensors/sync"):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node("coaria_lidar_test_client", context=self.ctx)
        self.lock = threading.Lock()
        self.fb, self.syncs, self.status, self.tf, self.js = [], [], [], [], []
        self.cloud = {name: [] for name in lidars}
        self.meta = {name: [] for name in lidars}
        qos = KEEP_ALL if lockstep else CAMERA_RT_QOS
        for name in lidars:
            topic = sc.lidar_topic(NS, name)
            n.create_subscription(PointCloud2, topic,
                                  lambda m, k=name: self._add(self.cloud[k], m), qos)
            n.create_subscription(SensorFrameInfo, f"{topic}/frame_info",
                                  lambda m, k=name: self._add(self.meta[k], m), qos)
        n.create_subscription(MachineFeedbackMsg, f"{NS}/feedback",
                              lambda m: self._add(self.fb, m), FEEDBACK_QOS)
        n.create_subscription(SensorSync, f"{NS}/{sync_topic}",
                              lambda m: self._add(self.syncs, m), KEEP_ALL)
        n.create_subscription(DiagnosticStatus, f"{NS}/bridge_status",
                              lambda m: self._add(self.status, m), FEEDBACK_QOS)
        n.create_subscription(TFMessage, "/tf_static", lambda m: self._add(self.tf, m),
                              TF_STATIC_QOS)
        n.create_subscription(JointState, f"{NS}/joint_states", lambda m: self._add(self.js, m),
                              10)
        self.step_cli = n.create_client(Step, f"{NS}/step")
        self.reset_cli = n.create_client(Reset, f"{NS}/reset")
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _add(self, lst, m):
        with self.lock:
            lst.append(m)

    def metas(self, name="roof"):
        with self.lock:
            return [(m.epoch, m.stamp_ns, m.sequence) for m in self.meta[name]]

    def latest(self):
        with self.lock:
            return self.fb[-1] if self.fb else None

    def call(self, cli, req, timeout=20.0):
        assert cli.wait_for_service(timeout_sec=10.0)
        assert cli is not self.step_cli or step_ready(cli, 10.0)
        fut = cli.call_async(req)
        wait_for(fut.done, timeout, "service response")
        return fut.result()

    def step(self, ticks):
        return self.call(self.step_cli, Step.Request(ticks=ticks))

    def reset(self, seed=0):
        return self.call(self.reset_cli, Reset.Request(seed=seed))

    def wait_sync(self, pred, timeout=5.0):
        wait_for(lambda: self.syncs and pred(self.syncs[-1]), timeout, "sensor sync")
        return self.syncs[-1]

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def lidar_config(mode, **kw):
    kw.setdefault("lidars", ("roof",))
    return BridgeConfig(mode=mode, status_period_s=0.2, **kw)


def counts(sync) -> dict[str, int]:
    return dict(zip(sync.sensor_names, sync.published, strict=True))


def _ready(cl, name="roof"):
    wait_for(lambda: cl.node.count_publishers(sc.lidar_topic(NS, name)) >= 1, 5.0,
             "cloud publisher")
    time.sleep(0.3)  # reliable subscriptions matched


# ------------------------------------------------------------------ lockstep
@pytest.mark.parametrize("ticks,steps", [(1, 100), (10, 10), (100, 1)])
def test_lockstep_publishes_every_scan_with_sync_counts(ticks, steps):
    with SimBridge(lidar_config(BridgeMode.LOCKSTEP)) as br:
        cl = Client(lockstep=True)
        try:
            _ready(cl)
            topics = dict(cl.node.get_topic_names_and_types())
            base = sc.lidar_topic(NS, "roof")
            assert topics[base] == ["sensor_msgs/msg/PointCloud2"]
            assert topics[f"{base}/frame_info"] == ["coaria_io_msgs/msg/SensorFrameInfo"]
            q = cl.node.get_publishers_info_by_topic(base)[0].qos_profile
            assert q.reliability == ReliabilityPolicy.RELIABLE
            assert not [t for t in topics if t.startswith("/coaria_eval")]
            for _ in range(steps):
                r = cl.step(ticks)
                assert r.success, r.message
            epoch = r.feedback.epoch
            sync = cl.wait_sync(lambda s: s.stamp_ns == 1_000_000_000)
            assert counts(sync) == {"lidar_roof": 10}  # 0.1 .. 1.0 s, no t = 0 scan
            wait_for(lambda: len(cl.cloud["roof"]) == 10 and len(cl.meta["roof"]) == 10, 5.0,
                     "10 clouds")
            want = [k * SCAN_NS for k in range(1, 11)]
            assert [ns_of(m.header.stamp) for m in cl.cloud["roof"]] == want
            assert cl.metas() == [(epoch, t, k) for k, t in enumerate(want)]
            m = cl.cloud["roof"][0]
            assert m.header.frame_id == "lidar_roof" and m.height == 1
            assert cl.meta["roof"][0].header == m.header
            assert cl.meta["roof"][0].sensor == "lidar_roof"
            assert m.point_step == 16 and [f.name for f in m.fields] == [
                "x", "y", "z", "intensity"]  # default layout unchanged (no ring / time)
            pts, inten = sc.pointcloud2_points(m)
            assert len(pts) == 7 * 1024 and np.allclose(pts[:, 2], -MOCK_LIDAR_HEIGHT)
            assert 0.0 <= inten.min() and inten.max() <= 1.0
            st = br.lidar_stats()
            assert st["lidar_published"] == 10 and st["lidar_queue_overflow"] == 0
            assert st["lidar_drain_dropped"] == 0 and st["lidar_stale_dropped"] == 0
        finally:
            cl.close()


def test_lockstep_xyzirt_fields_ring_and_time():
    """--lidar-fields xyzirt: Velodyne-style ring uint16 at 16 and time
    float32 at 18 after x y z intensity, point_step 22; ring = channel, time by azimuth."""
    with SimBridge(lidar_config(BridgeMode.LOCKSTEP, lidar_fields="xyzirt")) as br:
        cl = Client(lockstep=True)
        try:
            _ready(cl)
            assert cl.step(20).success
            wait_for(lambda: len(cl.cloud["roof"]) == 2, 5.0, "2 clouds")
            m = cl.cloud["roof"][0]
            assert ns_of(m.header.stamp) == SCAN_NS  # acquisition time = scan start
            assert [(f.name, f.offset, f.datatype, f.count) for f in m.fields] == [
                ("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1), ("intensity", 12, 7, 1),
                ("ring", 16, 4, 1), ("time", 18, 7, 1)]  # 4 = UINT16, 7 = FLOAT32
            assert m.point_step == 22 and m.row_step == 22 * m.width and not m.is_bigendian
            pts, inten = sc.pointcloud2_points(m)
            ring, tm = sc.pointcloud2_ring_time(m)
            assert len(pts) == 7 * 1024 and np.allclose(pts[:, 2], -MOCK_LIDAR_HEIGHT)
            assert 0.0 <= inten.min() and inten.max() <= 1.0
            assert ring.dtype == np.uint16 and sorted(set(ring.tolist())) == list(range(7))
            k = np.tile(np.arange(1024), 7)
            assert tm.dtype == np.float32 and np.allclose(tm, k * (0.1 / 1024))
            assert br.lidar_stats()["lidar_fields"] == "xyzirt"
        finally:
            cl.close()


def test_lockstep_scan_tail_at_reset_and_stop_and_no_old_epoch_clouds():
    """A scan still running at the end of an episode (Mock lidar_async emulates the LiDAR
    worker) is published in its own epoch before the reset, followed by a sync marker; after
    the reset the sequences restart and no cloud of the old epoch appears."""
    be = MockMachineBackend(lidars=("roof",), lidar_hz=10, lidar_async=True)
    br = SimBridge(lidar_config(BridgeMode.LOCKSTEP), backend=be).start()
    cl = Client(lockstep=True)
    try:
        _ready(cl)
        r = cl.step(20)  # scans at 10 and 20 still running (back at the next step)
        assert r.success, r.message
        e0 = r.feedback.epoch
        assert cl.step(5).success  # 10 and 20 come back now
        wait_for(lambda: len(cl.metas()) == 2, 5.0, "clouds 0.1 s and 0.2 s")
        assert counts(cl.wait_sync(lambda s: s.stamp_ns == 250_000_000)) == {"lidar_roof": 2}
        assert cl.step(5).success  # scan at 30 still running
        rr = cl.reset(seed=1)
        assert rr.success, rr.message
        e1 = rr.epoch
        assert e1 == e0 + 1 and rr.feedback.stamp_ns == 0
        wait_for(lambda: len(cl.metas()) == 3, 5.0, "tail cloud")
        assert cl.metas() == [(e0, SCAN_NS, 0), (e0, 2 * SCAN_NS, 1), (e0, 3 * SCAN_NS, 2)]
        old = [m for m in cl.syncs if m.epoch == e0]
        assert old[-1].stamp_ns == 300_000_000 and counts(old[-1]) == {"lidar_roof": 3}
        assert br.lidar_tail_published == 1 and be.lidar_reset_dropped == 0
        assert counts(cl.wait_sync(lambda s: s.epoch == e1)) == {"lidar_roof": 0}
        assert cl.step(15).success  # scan at 10 running
        assert cl.step(1).success  # the scan at 10 comes back
        wait_for(lambda: len(cl.metas()) == 4, 5.0, "first cloud of the new epoch")
        assert cl.metas()[-1] == (e1, SCAN_NS, 0)
        assert cl.step(4).success  # tick 20: running at stop
    finally:
        br.stop()  # the running scan is published before the node goes
    try:
        assert br.lidar_tail_published == 2
        wait_for(lambda: len(cl.metas()) == 5, 5.0, "cloud flushed at stop")
        assert cl.metas()[-1] == (e1, 2 * SCAN_NS, 1)
        assert all(m[0] == e1 for m in cl.metas()[3:])
    finally:
        cl.close()


def test_lockstep_cameras_and_lidar_in_one_sync_marker():
    cfg = lidar_config(BridgeMode.LOCKSTEP, cameras=("ego",), camera_res=(16, 12))
    with SimBridge(cfg):
        cl = Client(lockstep=True)
        try:
            _ready(cl)
            assert cl.step(20).success
            c = counts(cl.wait_sync(lambda s: s.stamp_ns == 200_000_000))
            assert c == {"camera_ego": 5, "lidar_roof": 2}  # camera incl. t = 0
        finally:
            cl.close()


def test_lockstep_with_machine_io_profile_counts_lidar_in_sensor_sync():
    from coaria.machine_io import MachineIoBackend
    if not callable(getattr(MachineIoBackend, "drain_lidar", None)):
        pytest.skip("MachineIoBackend has no LiDAR pass-through yet")
    cfg = lidar_config(BridgeMode.LOCKSTEP, machine_io_profile="cad_wl_canonical")
    with SimBridge(cfg):
        cl = Client(lockstep=True, sync_topic="machine_io/sensor_sync")
        try:
            _ready(cl)
            assert cl.step(20).success
            c = counts(cl.wait_sync(lambda s: s.stamp_ns == 200_000_000))
            assert c["lidar_roof"] == 2 and c["imu_rear"] == 20
            assert cl.node.count_publishers(f"{NS}/sensors/sync") == 0
            assert cl.node.count_publishers(f"{NS}/joint_states") == 0
        finally:
            cl.close()


def test_lidar_mount_on_tf_static_in_one_message():
    cfg = lidar_config(BridgeMode.LOCKSTEP, cameras=("ego",), camera_res=(16, 12),
                       publish_tf_static=True)
    with SimBridge(cfg):
        cl = Client(lockstep=True)
        try:
            wait_for(lambda: cl.tf, 5.0, "/tf_static")
            time.sleep(0.2)
            assert len(cl.tf) == 1
            tf = {t.child_frame_id: t for t in cl.tf[0].transforms}
            assert set(tf) == {"camera_ego_optical", "lidar_roof"}
            lid = tf["lidar_roof"]
            assert lid.header.frame_id == "rear_body"
            assert lid.transform.translation.z == pytest.approx(MOCK_LIDAR_HEIGHT)
            assert lid.transform.rotation.w == pytest.approx(1.0)
        finally:
            cl.close()


def test_lidar_alone_is_a_reason_for_tf_static():
    with SimBridge(lidar_config(BridgeMode.REALTIME, publish_tf_static=True)):
        cl = Client(lockstep=False)
        try:
            wait_for(lambda: cl.tf, 5.0, "/tf_static")
            assert [t.child_frame_id for t in cl.tf[0].transforms] == ["lidar_roof"]
        finally:
            cl.close()


# ------------------------------------------------------------------ realtime
def test_realtime_latest_wins_and_reset():
    with SimBridge(lidar_config(BridgeMode.REALTIME)) as br:
        cl = Client(lockstep=False)
        try:
            base = sc.lidar_topic(NS, "roof")
            wait_for(lambda: cl.node.count_publishers(base) >= 1, 5.0, "cloud publisher")
            q = cl.node.get_publishers_info_by_topic(base)[0].qos_profile
            assert q.reliability == ReliabilityPolicy.BEST_EFFORT
            assert cl.node.count_publishers(f"{NS}/sensors/sync") == 0  # lockstep only
            wait_for(lambda: len(cl.metas()) >= 5, 5.0, "5 clouds")
            ms = cl.metas()
            assert [t for _, t, _ in ms] == sorted(t for _, t, _ in ms)
            assert all(t % SCAN_NS == 0 and t > 0 for _, t, _ in ms)
            # every Mock scan is 100 ms apart from 0.1 s: sequence = stamp / 100 ms - 1
            assert all(s == t // SCAN_NS - 1 for _, t, s in ms)
            wait_for(lambda: cl.latest() is not None and cl.latest().stamp_ns > 300_000_000,
                     5.0, "feedback")
            wait_for(lambda: request_seen(br.node, cl.node, cl.reset_cli), 5.0, "client seen")
            e0 = cl.latest().epoch
            r = cl.reset(seed=1)
            assert r.success, r.message
            assert r.epoch == e0 + 1 and r.feedback.stamp_ns == 0
            n = len(cl.metas())
            wait_for(lambda: len(cl.metas()) >= n + 3, 5.0, "clouds after the reset")
            new = [m for m in cl.metas()[n:] if m[0] == r.epoch]
            assert new and all(s == t // SCAN_NS - 1 for _, t, s in new)
            assert all(m[0] == r.epoch for m in cl.metas()[n + 1:])
            st = br.lidar_stats()
            assert st["lidar_published"] >= len(cl.metas()) and st["lidar_skipped"] == 0
        finally:
            cl.close()


def test_status_reports_lidar_counters():
    with SimBridge(lidar_config(BridgeMode.LOCKSTEP)):
        cl = Client(lockstep=True)
        try:
            _ready(cl)
            assert cl.step(10).success
            wait_for(lambda: cl.status and any(
                kv.key == "lidar_published" and kv.value == "1"
                for kv in cl.status[-1].values), 5.0, "status with one cloud")
            st = cl.status[-1]
            vals = {kv.key: kv.value for kv in st.values}
            assert st.level == DiagnosticStatus.OK and vals["lidars"] == "roof"
            for k in ("lidar_collected", "lidar_skipped", "lidar_drain_dropped",
                      "lidar_reset_dropped", "lidar_stale_dropped"):
                assert k in vals
        finally:
            cl.close()


# ------------------------------------------------------------------ refusals
def test_cpp_frontend_refuses_lidars(capsys):
    assert bridge_mod.main(["--frontend", "cpp", "--lidars", "roof"]) == 2
    assert "does not publish LiDAR" in capsys.readouterr().err


def test_backend_without_lidar_is_refused():
    class NoLidar(MockMachineBackend):
        enable_lidar_drain = None

    with pytest.raises(ValueError, match="enable_lidar_drain"):
        SimBridge(lidar_config(BridgeMode.LOCKSTEP), backend=NoLidar(lidars=("roof",)))
    with pytest.raises(ValueError, match="provides"):  # names must match the backend's
        SimBridge(lidar_config(BridgeMode.LOCKSTEP),
                  backend=MockMachineBackend(lidars=("rear",)))


def test_no_lidar_by_default():
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP)) as br:
        cl = Client(lockstep=True, lidars=())
        try:
            topics = dict(cl.node.get_topic_names_and_types())
            assert not [t for t in topics if "/sensors/" in t
                        and cl.node.count_publishers(t) > 0]
            assert cl.step(10).success
            assert br.lidar_stats() == {}
            wait_for(lambda: cl.js, 5.0, "wheel-loader joint_states")
            assert list(cl.js[-1].name) == ["articulation", "boom", "bucket"]
        finally:
            cl.close()
