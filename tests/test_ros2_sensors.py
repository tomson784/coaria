"""SIM bridge cameras and reset, Mock backend with synthetic camera frames, through
ROS. Runs in the coaria:ros2-mio container (scripts/ros2_machine_io.sh test
tests/test_ros2_sensors.py); skipped where rclpy, coaria_msgs (with srv/Reset) or coaria_io_msgs
(with SensorFrameInfo) is not importable."""
import threading
import time

import pytest

# Skip by marker, not by a module-level pytest.skip (see tests/test_ros2_machine_io_bridge.py).
try:
    import rclpy
    from coaria_io_msgs.msg import SensorFrameInfo, SensorSync
    from coaria_msgs.msg import MachineCommand as MachineCommandMsg
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Reset, Step
    from diagnostic_msgs.msg import DiagnosticStatus
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from tf2_msgs.msg import TFMessage

    from coaria.adapters.ros2 import bridge as bridge_mod
    from coaria.adapters.ros2 import sensor_convert as sc
    from coaria.adapters.ros2.bridge import (
        CAMERA_RT_QOS,
        CLOCK_QOS,
        FEEDBACK_QOS,
        MAX_IO_STEP_TICKS,
        SYNC_QOS,
        SimBridge,
        camera_lockstep_qos,
    )
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    from coaria.adapters.ros2.mapping import command_to_msg
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

np = pytest.importorskip("numpy")

from ros2_first_call import request_seen, step_ready

from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs with Reset + "
                                f"coaria_io_msgs with SensorFrameInfo) not available: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
NS = "/wheel_loader"
RES = (32, 24)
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


def ns_of(t) -> int:
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


class Client:
    def __init__(self, lockstep: bool, cams=("ego",), sync_topic="sensors/sync"):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node("coaria_sensor_test_client", context=self.ctx)
        self.lock = threading.Lock()
        self.fb, self.syncs, self.clock, self.status = [], [], [], []
        self.img = {c: [] for c in cams}
        self.info = {c: [] for c in cams}
        self.meta = {c: [] for c in cams}
        # lockstep: reliable, deep enough for every frame; realtime: best effort (matches both)
        qos = KEEP_ALL if lockstep else CAMERA_RT_QOS
        for c in cams:
            n.create_subscription(Image, sc.camera_topic(NS, c, "image_raw"),
                                  lambda m, c=c: self._add(self.img[c], m), qos)
            n.create_subscription(CameraInfo, sc.camera_topic(NS, c, "camera_info"),
                                  lambda m, c=c: self._add(self.info[c], m), qos)
            n.create_subscription(SensorFrameInfo, sc.camera_topic(NS, c, "frame_info"),
                                  lambda m, c=c: self._add(self.meta[c], m), qos)
        n.create_subscription(MachineFeedbackMsg, f"{NS}/feedback",
                              lambda m: self._add(self.fb, m), FEEDBACK_QOS)
        n.create_subscription(SensorSync, f"{NS}/{sync_topic}",
                              lambda m: self._add(self.syncs, m), KEEP_ALL)
        n.create_subscription(Clock, "/clock", lambda m: self._add(self.clock, m), CLOCK_QOS)
        n.create_subscription(DiagnosticStatus, f"{NS}/bridge_status",
                              lambda m: self._add(self.status, m), FEEDBACK_QOS)
        self.pub = n.create_publisher(MachineCommandMsg, f"{NS}/command", 10)
        self.step_cli = n.create_client(Step, f"{NS}/step")
        self.reset_cli = n.create_client(Reset, f"{NS}/reset")
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _add(self, lst, m):
        with self.lock:
            lst.append(m)

    def latest(self):
        with self.lock:
            return self.fb[-1] if self.fb else None

    def wait_fb(self, pred=lambda f: True, timeout=5.0):
        wait_for(lambda: self.latest() is not None and pred(self.latest()), timeout, "feedback")
        return self.latest()

    def call(self, cli, req, timeout=20.0):
        assert cli.wait_for_service(timeout_sec=10.0)
        assert cli is not self.step_cli or step_ready(cli, 10.0)
        fut = cli.call_async(req)
        wait_for(fut.done, timeout, "service response")
        return fut.result()

    def step(self, ticks, command=None):
        req = Step.Request(ticks=ticks)
        if command is not None:
            req.with_command, req.command = True, command
        return self.call(self.step_cli, req)

    def reset(self, seed=0):
        return self.call(self.reset_cli, Reset.Request(seed=seed))

    def cmd(self, seq, fb, **values):
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
        return command_to_msg(S.command(st, st.ns + 1_000_000_000, seq, **values))

    def wait_sync(self, pred, timeout=5.0):
        wait_for(lambda: self.syncs and pred(self.syncs[-1]), timeout, "sensor sync")
        return self.syncs[-1]

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def cam_config(mode, **kw):
    kw.setdefault("cameras", ("ego",))
    return BridgeConfig(mode=mode, camera_res=RES, status_period_s=0.2, **kw)


def counts(sync) -> dict[str, int]:
    return dict(zip(sync.sensor_names, sync.published, strict=True))


@pytest.fixture
def lockstep():
    with SimBridge(cam_config(BridgeMode.LOCKSTEP)) as br:
        cl = Client(lockstep=True)
        wait_for(lambda: cl.pub.get_subscription_count() >= 1, 5.0, "command subscription")
        wait_for(lambda: cl.node.count_publishers(sc.camera_topic(NS, "ego", "image_raw")) >= 1,
                 5.0, "image publisher")
        time.sleep(0.3)  # reliable subscriptions matched
        yield br, cl
        cl.close()


# ------------------------------------------------------------------ messages
def test_image_and_pointcloud_messages():
    rgb = np.arange(4 * 5 * 3, dtype=np.uint8).reshape(4, 5, 3)
    m = sc.image_msg(rgb, 1_250_000_000, "camera_ego_optical")
    assert (m.height, m.width, m.step, m.encoding) == (4, 5, 15, "rgb8")
    assert ns_of(m.header.stamp) == 1_250_000_000 and m.header.frame_id == "camera_ego_optical"
    assert np.array_equal(sc.image_array(m), rgb)
    rgb[0, 0, 0] = 99  # the message owns a copy
    assert sc.image_array(m)[0, 0, 0] == 0
    pts = np.array([[1.0, 2.0, 3.0], [-1.0, 0.5, 0.0]], np.float32)
    pc = sc.pointcloud2_msg(pts, np.array([0.25, 1.0]), 7, "lidar_front")
    assert isinstance(pc, PointCloud2) and pc.width == 2 and pc.row_step == 32
    p2, i2 = sc.pointcloud2_points(pc)
    assert np.array_equal(p2, pts) and list(i2) == [0.25, 1.0]


# ------------------------------------------------------------------ lockstep
def test_lockstep_topics_qos_stamps_and_intrinsics(lockstep):
    br, cl = lockstep
    topics = dict(cl.node.get_topic_names_and_types())
    base = f"{NS}/sensors/camera/ego"
    assert topics[f"{base}/image_raw"] == ["sensor_msgs/msg/Image"]
    assert topics[f"{base}/camera_info"] == ["sensor_msgs/msg/CameraInfo"]
    assert topics[f"{base}/frame_info"] == ["coaria_io_msgs/msg/SensorFrameInfo"]
    srvs = dict(cl.node.get_service_names_and_types())
    assert srvs[f"{NS}/reset"] == ["coaria_msgs/srv/Reset"]
    pubs = cl.node.get_publishers_info_by_topic(f"{base}/image_raw")
    assert len(pubs) == 1
    q = pubs[0].qos_profile
    exp = camera_lockstep_qos(10_000_000, 20)
    # (discovery does not report the history depth)
    assert q.reliability == ReliabilityPolicy.RELIABLE and exp.depth == 40
    assert not [t for t in topics if t.startswith("/coaria_eval")]
    # connect frame (t = 0) is published with the first step's topics
    r = cl.step(12)
    assert r.success, r.message
    want = [0, 50_000_000, 100_000_000]
    wait_for(lambda: len(cl.img["ego"]) == 3 and len(cl.meta["ego"]) == 3
             and len(cl.info["ego"]) == 3, 5.0, "3 frames")
    assert [ns_of(m.header.stamp) for m in cl.img["ego"]] == want
    assert [m.sequence for m in cl.meta["ego"]] == [0, 1, 2]
    assert {m.epoch for m in cl.meta["ego"]} == {r.feedback.epoch}
    assert [m.stamp_ns for m in cl.meta["ego"]] == want
    im = cl.img["ego"][1]
    assert (im.width, im.height, im.encoding, im.header.frame_id) == (32, 24, "rgb8",
                                                                      "camera_ego_optical")
    px = sc.image_array(im)
    assert int(px[0, 0, 0]) == 5 and int(px[0, 0, 2]) == r.feedback.epoch  # tick 5, epoch
    ci = cl.info["ego"][1]
    assert ci.header == im.header and (ci.width, ci.height) == (32, 24)
    f = 0.5 * 24 / np.tan(np.radians(27.5))
    assert list(ci.k) == pytest.approx([f, 0, 16, 0, f, 12, 0, 0, 1])
    sync = cl.wait_sync(lambda s: s.stamp_ns == 120_000_000)
    assert counts(sync) == {"camera_ego": 3}
    st = br.camera_stats()
    assert st["camera_published"] == 3 and st["camera_queue_overflow"] == 0


@pytest.mark.parametrize("ticks,steps", [(1, 100), (10, 10), (100, 1)])
def test_lockstep_loses_no_frame(lockstep, ticks, steps):
    _br, cl = lockstep
    for _ in range(steps):
        assert cl.step(ticks).success
    sync = cl.wait_sync(lambda s: s.stamp_ns == 1_000_000_000)
    assert counts(sync)["camera_ego"] == 21  # t = 0, 0.05, ..., 1.0
    wait_for(lambda: len(cl.img["ego"]) == 21, 5.0, "21 images")
    stamps = [ns_of(m.header.stamp) for m in cl.img["ego"]]
    assert stamps == [k * 50_000_000 for k in range(21)]
    assert [m.sequence for m in cl.meta["ego"]] == list(range(21))


def test_lockstep_refuses_steps_longer_than_the_queue(lockstep):
    _br, cl = lockstep
    r = cl.step(MAX_IO_STEP_TICKS + 1)
    assert not r.success and "split the step" in r.message
    assert r.feedback.stamp_ns == 0


def test_lockstep_reset(lockstep):
    br, cl = lockstep
    fb = cl.step(10).feedback
    epoch0 = fb.epoch
    cl.pub.publish(cl.cmd(0, fb, accelerator=0.3))  # queued in the FIFO, flushed by the reset
    wait_for(lambda: len(br.channel.fifo) == 1, 5.0, "queued command")
    wait_for(lambda: len(cl.meta["ego"]) == 3, 5.0, "old epoch frames")
    n_before = 3
    r = cl.reset(seed=3)
    assert r.success, r.message
    assert r.epoch == epoch0 + 1 and r.feedback.epoch == r.epoch and r.feedback.stamp_ns == 0
    assert br.stats()["commands_flushed"] == 1 and br.stats()["resets"] == 1
    # the reset's own frame (t = 0, sequence 0, new epoch), /clock back to 0
    wait_for(lambda: len(cl.meta["ego"]) == n_before + 1, 5.0, "reset frame")
    m = cl.meta["ego"][-1]
    assert (m.epoch, m.sequence, m.stamp_ns) == (r.epoch, 0, 0)
    wait_for(lambda: cl.clock and ns_of(cl.clock[-1].clock) == 0, 5.0, "clock 0")
    assert counts(cl.wait_sync(lambda s: s.epoch == r.epoch)) == {"camera_ego": 1}
    # a command of the old epoch is rejected; one of the new epoch is taken
    old = cl.step(1, cl.cmd(1, fb, accelerator=0.3))
    assert not old.success and "epoch" in old.message
    ok = cl.step(5, cl.cmd(0, r.feedback, accelerator=0.3))
    assert ok.success, ok.message
    assert ok.feedback.last_sequence == 0 and ok.feedback.epoch == r.epoch
    wait_for(lambda: len(cl.meta["ego"]) == n_before + 2, 5.0, "frame at 50 ms")
    assert all(m.epoch == r.epoch for m in cl.meta["ego"][n_before:])
    assert [m.sequence for m in cl.meta["ego"][n_before:]] == [0, 1]


def _meta(cl, cam="ego"):
    with cl.lock:
        return [(m.epoch, m.stamp_ns, m.sequence) for m in cl.meta[cam]]


def _ready(cl):
    wait_for(lambda: cl.pub.get_subscription_count() >= 1, 5.0, "command subscription")
    wait_for(lambda: cl.node.count_publishers(sc.camera_topic(NS, "ego", "image_raw")) >= 1,
             5.0, "image publisher")
    time.sleep(0.3)  # reliable subscriptions matched


def test_lockstep_async_frames_are_not_lost_at_reset_or_stop():
    """With async rendering a frame comes back one render late, so the frame
    of the last camera tick of an episode was never published (reset / stop) and not counted.
    The Mock's camera_async emulates the Genesis render worker."""
    be = MockMachineBackend(cameras=("ego",), camera_hz=20, camera_res=RES, camera_async=True)
    br = SimBridge(cam_config(BridgeMode.LOCKSTEP), backend=be).start()
    cl = Client(lockstep=True)
    try:
        _ready(cl)
        r = cl.step(10)  # capture at 5 (back at 10); capture at 10 still in flight
        assert r.success, r.message
        e0 = r.feedback.epoch
        wait_for(lambda: len(_meta(cl)) == 2, 5.0, "frames 0 and 50 ms")
        assert counts(cl.wait_sync(lambda s: s.stamp_ns == 100_000_000)) == {"camera_ego": 2}
        rr = cl.reset(seed=1)
        assert rr.success, rr.message
        e1 = rr.epoch
        wait_for(lambda: len(_meta(cl)) == 4, 5.0, "tail frame + reset frame")
        assert _meta(cl) == [(e0, 0, 0), (e0, 50_000_000, 1), (e0, 100_000_000, 2), (e1, 0, 0)]
        # the tail frame is followed by a sync marker of the old epoch (same stamp)
        old = [m for m in cl.syncs if m.epoch == e0]
        assert old[-1].stamp_ns == 100_000_000 and counts(old[-1]) == {"camera_ego": 3}
        assert be.reset_dropped == 0 and br.camera_tail_published == 1
        assert cl.step(10).success  # epoch 1: 50 ms published, 100 ms in flight
        wait_for(lambda: len(_meta(cl)) == 5, 5.0, "frame at 50 ms (new epoch)")
    finally:
        br.stop()  # the in-flight frame at 100 ms is published before the node goes
    try:
        assert br.camera_tail_published == 2
        wait_for(lambda: len(_meta(cl)) == 6, 5.0, "frame flushed at stop")
        assert _meta(cl)[-1] == (e1, 100_000_000, 2)
    finally:
        cl.close()


def test_lockstep_old_epoch_command_after_reset_does_not_satisfy_wait(lockstep):
    """A command of the old epoch taken after the reset (high sequence) must
    not satisfy a wait for sequence 0 of the new epoch."""
    br, cl = lockstep
    fb = cl.step(1).feedback
    r = cl.reset()
    assert r.success, r.message
    cl.pub.publish(cl.cmd(50, fb, accelerator=0.3))  # old epoch, arrives after the reset
    wait_for(lambda: br.channel.fifo.stale >= 1, 5.0, "stale command")
    assert br.channel.fifo.max_sequence == -1 and len(br.channel.fifo) == 0
    res = cl.call(cl.step_cli, Step.Request(ticks=1, wait=True, wait_sequence=0,
                                            wait_timeout_s=0.3))
    assert not res.success and "timeout" in res.message
    assert "epoch" in br.last_reject_reason
    cl.pub.publish(cl.cmd(0, r.feedback, accelerator=0.3))
    res = cl.call(cl.step_cli, Step.Request(ticks=1, wait=True, wait_sequence=0,
                                            wait_timeout_s=5.0))
    assert res.success, res.message
    assert res.feedback.last_sequence == 0 and res.feedback.epoch == r.epoch


TF_STATIC_QOS = (QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL) if not MISSING else None)


@pytest.mark.parametrize("profile", ["", "cad_wl_canonical"])
def test_camera_mount_on_tf_static_in_one_message(profile):
    """The frame_id camera_ego_optical must be resolvable: its static mount goes on
    /tf_static, in ONE message with the suite's mounts (transient local, depth 1)."""
    cfg = cam_config(BridgeMode.LOCKSTEP, publish_tf_static=True,
                     **({"machine_io_profile": profile} if profile else {}))
    with SimBridge(cfg):
        cl = Client(lockstep=True)
        got = []
        cl.node.create_subscription(TFMessage, "/tf_static", got.append, TF_STATIC_QOS)
        try:
            wait_for(lambda: got, 5.0, "/tf_static")
            time.sleep(0.2)
            assert len(got) == 1
            tf = {t.child_frame_id: t for t in got[0].transforms}
            cam = tf["camera_ego_optical"]
            assert cam.header.frame_id == "rear_body"
            assert cam.transform.translation.z > 1.0  # on the cab roof
            assert ("imu_rear_link" in tf) == bool(profile)
        finally:
            cl.close()


def test_lockstep_with_machine_io_profile_counts_cameras_in_sensor_sync():
    cfg = cam_config(BridgeMode.LOCKSTEP, machine_io_profile="cad_wl_canonical")
    with SimBridge(cfg):
        cl = Client(lockstep=True, sync_topic="machine_io/sensor_sync")
        try:
            wait_for(lambda: cl.node.count_publishers(f"{NS}/machine_io/sensor_sync") >= 1, 5.0,
                     "sync publisher")
            time.sleep(0.3)
            assert cl.step(20).success
            c = counts(cl.wait_sync(lambda s: s.stamp_ns == 200_000_000))
            assert c["camera_ego"] == 5 and c["imu_rear"] == 20
            topics = dict(cl.node.get_topic_names_and_types())
            assert f"{NS}/joint_states" not in topics
            assert f"{NS}/sensors/imu/imu_rear" in topics
            assert f"{NS}/sensors/sync" not in topics
        finally:
            cl.close()


# ------------------------------------------------------------------ realtime
def test_realtime_cameras_latest_wins_and_reset():
    with SimBridge(cam_config(BridgeMode.REALTIME)) as br:
        cl = Client(lockstep=False)
        try:
            base = f"{NS}/sensors/camera/ego/image_raw"
            wait_for(lambda: cl.node.count_publishers(base) >= 1, 5.0, "image publisher")
            q = cl.node.get_publishers_info_by_topic(base)[0].qos_profile
            assert q.reliability == ReliabilityPolicy.BEST_EFFORT and CAMERA_RT_QOS.depth == 1
            wait_for(lambda: len(cl.meta["ego"]) >= 10, 5.0, "10 frames")
            stamps = [m.stamp_ns for m in cl.meta["ego"]]
            assert stamps == sorted(stamps) and all(t % 50_000_000 == 0 for t in stamps)
            seqs = [m.sequence for m in cl.meta["ego"]]
            assert seqs == sorted(seqs)
            # every frame of the Mock is 50 ms apart: sequence = stamp / 50 ms (gaps = lost)
            assert all(m.sequence == m.stamp_ns // 50_000_000 for m in cl.meta["ego"])
            fb = cl.wait_fb(lambda f: f.stamp_ns > 300_000_000)
            wait_for(lambda: request_seen(br.node, cl.node, cl.reset_cli), 5.0, "client seen")
            r = cl.reset(seed=1)
            assert r.success, r.message
            assert r.epoch == fb.epoch + 1 and r.feedback.stamp_ns == 0
            n = len(cl.meta["ego"])
            wait_for(lambda: len(cl.meta["ego"]) >= n + 3, 5.0, "frames after the reset")
            new = [m for m in cl.meta["ego"][n:] if m.epoch == r.epoch]
            assert new and new[0].sequence == new[0].stamp_ns // 50_000_000
            assert all(m.epoch == r.epoch for m in cl.meta["ego"][n + 1:])
            cl.pub.publish(cl.cmd(5, fb, accelerator=0.3))  # old epoch: rejected
            cl.wait_fb(lambda f: f.commands_rejected >= 1)
            assert "epoch" in cl.latest().last_reject_reason
            assert br.stats()["resets"] == 1
        finally:
            cl.close()


class _SlowResetMock(MockMachineBackend):
    slow_s = 0.0

    def reset(self, *, seed: int = 0):
        time.sleep(self.slow_s)
        return super().reset(seed=seed)


def test_realtime_reset_is_answered_when_it_is_done():
    be = _SlowResetMock(cameras=("ego",), camera_hz=20, camera_res=RES)
    with SimBridge(cam_config(BridgeMode.REALTIME), backend=be) as br:
        cl = Client(lockstep=False)
        try:
            fb = cl.wait_fb(lambda f: f.stamp_ns > 0)
            wait_for(lambda: request_seen(br.node, cl.node, cl.reset_cli), 5.0, "client seen")
            be.slow_s = 0.8
            t0 = time.monotonic()
            r = cl.reset()
            assert r.success, r.message
            assert time.monotonic() - t0 >= 0.7
            assert r.epoch == fb.epoch + 1 and br.stats()["resets"] == 1
        finally:
            cl.close()


# ------------------------------------------------------------------ refusals
def test_cpp_frontend_refuses_cameras(capsys):
    assert bridge_mod.main(["--frontend", "cpp", "--cameras", "ego"]) == 2
    assert "does not publish cameras" in capsys.readouterr().err


def test_no_cameras_by_default_and_reset_service_without_cameras():
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP)) as br:
        cl = Client(lockstep=True, cams=())
        try:
            topics = dict(cl.node.get_topic_names_and_types())
            assert not [t for t in topics if "/sensors/" in t
                        and cl.node.count_publishers(t) > 0]
            assert cl.step(10).success
            r = cl.reset()
            assert r.success and r.feedback.stamp_ns == 0
            assert br.camera_stats() == {}
        finally:
            cl.close()


def test_sync_qos_is_latched():
    assert SYNC_QOS.durability == DurabilityPolicy.TRANSIENT_LOCAL


# ------------------------------------------------------------------ depth
def _depth_sub(cl, cam, qos):
    cl.depth = getattr(cl, "depth", {})
    cl.depth[cam] = []
    cl.node.create_subscription(Image, sc.camera_topic(NS, cam, "depth"),
                                lambda m: cl._add(cl.depth[cam], m), qos)


@pytest.mark.parametrize("ticks,steps", [(1, 100), (100, 1)])
def test_lockstep_depth_has_the_colour_header_and_loses_nothing(ticks, steps):
    cfg = cam_config(BridgeMode.LOCKSTEP, cameras=("ego", "side"), depth_cameras=("ego",))
    with SimBridge(cfg) as br:
        cl = Client(lockstep=True, cams=("ego", "side"))
        try:
            _depth_sub(cl, "ego", KEEP_ALL)
            topic = sc.camera_topic(NS, "ego", "depth")
            wait_for(lambda: br._cam.depth["ego"].get_subscription_count() >= 1, 5.0,
                     "depth subscription")
            wait_for(lambda: cl.node.count_publishers(sc.camera_topic(NS, "side", "image_raw"))
                     >= 1, 5.0, "image publisher")
            time.sleep(0.3)
            topics = dict(cl.node.get_topic_names_and_types())
            assert topics[topic] == ["sensor_msgs/msg/Image"]
            assert sc.camera_topic(NS, "side", "depth") not in topics
            q = cl.node.get_publishers_info_by_topic(topic)[0].qos_profile
            assert q.reliability == ReliabilityPolicy.RELIABLE
            for _ in range(steps):
                assert cl.step(ticks).success
            sync = cl.wait_sync(lambda s: s.stamp_ns == 1_000_000_000)
            assert counts(sync) == {"camera_ego": 21, "camera_side": 21}  # colour frames
            wait_for(lambda: len(cl.depth["ego"]) == 21 and len(cl.img["ego"]) == 21
                     and len(cl.info["ego"]) == 21 and len(cl.meta["ego"]) == 21, 5.0,
                     "21 depth images")
            for k, (d, im, ci) in enumerate(zip(cl.depth["ego"], cl.img["ego"], cl.info["ego"],
                                                strict=True)):
                assert d.header == im.header == ci.header
                assert ns_of(d.header.stamp) == k * 50_000_000
                assert (d.encoding, d.width, d.height, d.step, d.is_bigendian) == (
                    "32FC1", 32, 24, 128, 0)
                a = sc.depth_array(d)
                assert np.isposinf(a[:6]).all()  # top quarter: no return (+inf, not NaN)
                assert np.allclose(a[6:], 1.0 + 0.01 * 5 * k)  # Mock: 1 m + 0.01 m per tick
            st = br.camera_stats()
            assert st["depth_published"] == 21 and st["depth_missing"] == 0
            assert st["depth_orphaned"] == 0 and st["camera_drain_dropped"] == 0
        finally:
            cl.close()


def test_realtime_depth_follows_its_colour_frame():
    cfg = cam_config(BridgeMode.REALTIME, depth_cameras=("ego",))
    with SimBridge(cfg) as br:
        cl = Client(lockstep=False)
        try:
            _depth_sub(cl, "ego", CAMERA_RT_QOS)
            wait_for(lambda: len(cl.depth["ego"]) >= 5, 10.0, "depth images")
            with cl.lock:
                imgs = {ns_of(m.header.stamp): m for m in cl.img["ego"]}
                deps = list(cl.depth["ego"])
            both = [d for d in deps if ns_of(d.header.stamp) in imgs]
            assert both  # best effort: most frames arrive on both topics
            for d in both:
                assert d.header == imgs[ns_of(d.header.stamp)].header
            assert br.camera_stats()["depth_missing"] == 0
        finally:
            cl.close()


class _DepthFaultMock(MockMachineBackend):
    """Mock whose drain loses the depth frames ("missing") or the colour frames of the depth
    cameras ("orphaned": the depth frame arrives without its colour frame) once `armed`."""

    def __init__(self, fault: str, **kw):
        super().__init__(**kw)
        self.fault, self.armed = fault, False

    def drain_frames(self):
        out = super().drain_frames()
        if not self.armed:
            return out
        from coaria.rendering.depth_image import is_depth_frame
        if self.fault == "missing":
            return [it for it in out if not is_depth_frame(it[0])]
        return [it for it in out if is_depth_frame(it[0])
                or it[0].name.removeprefix("camera_") not in self.depth_cameras]


def _status_values(m) -> dict[str, str]:
    return {kv.key: kv.value for kv in m.values}


@pytest.mark.parametrize("fault", ["missing", "orphaned"])
def test_lockstep_depth_fault_reports_error(fault):
    """In lockstep a colour frame without its depth (`depth_missing`) or a depth
    frame without its colour frame (`depth_orphaned`) turns bridge_status to ERROR."""
    cfg = cam_config(BridgeMode.LOCKSTEP, depth_cameras=("ego",))
    be = _DepthFaultMock(fault, tick_ns=cfg.tick_ns, cameras=cfg.cameras,
                         camera_hz=cfg.camera_hz, camera_res=cfg.camera_res,
                         depth_cameras=cfg.depth_cameras)
    with SimBridge(cfg, backend=be) as br:
        cl = Client(lockstep=True)
        try:
            assert cl.step(10).success
            assert br.camera_stats()["depth_missing"] == br.camera_stats()["depth_orphaned"] == 0
            be.armed = True
            assert cl.step(10).success
            key = f"depth_{fault}"
            wait_for(lambda: cl.status and cl.status[-1].level == DiagnosticStatus.ERROR, 5.0,
                     "ERROR status")
            last = cl.status[-1]
            assert last.message == "lockstep: camera frames dropped"
            assert int(_status_values(last)[key]) > 0
        finally:
            cl.close()


@pytest.mark.parametrize("fault", ["missing", "orphaned"])
def test_realtime_depth_fault_is_counted_without_error(fault):
    """Realtime is latest-wins: the depth counters rise but bridge_status stays OK."""
    cfg = cam_config(BridgeMode.REALTIME, depth_cameras=("ego",))
    be = _DepthFaultMock(fault, tick_ns=cfg.tick_ns, cameras=cfg.cameras,
                         camera_hz=cfg.camera_hz, camera_res=cfg.camera_res,
                         depth_cameras=cfg.depth_cameras)
    be.armed = True
    with SimBridge(cfg, backend=be):
        cl = Client(lockstep=False)
        try:
            key = f"depth_{fault}"
            wait_for(lambda: cl.status and int(_status_values(cl.status[-1]).get(key, 0)) > 0,
                     10.0, f"{key} counted")
            with cl.lock:
                levels = [s.level for s in cl.status]
            assert DiagnosticStatus.ERROR not in levels
            assert cl.status[-1].level == DiagnosticStatus.OK
        finally:
            cl.close()
