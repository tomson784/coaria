"""SIM bridge camera transports, Mock backend with synthetic
frames, through ROS. Runs in the coaria:ros2-camcomp container (docker/compose.ros2-camcomp.yaml:
coaria:ros2-mio + ffmpeg_image_transport_msgs and the image_transport plugins); skipped where
rclpy, coaria_io_msgs, ffmpeg_image_transport_msgs, OpenCV or PyAV is missing.

Checks: topic names / types of each transport, the format strings, decoding by this test and by
the standard tool (`ros2 run image_transport republish`, when installed), stamps / frame_info
unchanged, keyframes (first packet of each epoch), raw default unchanged."""
import os
import shutil
import subprocess
import threading
import time

import pytest

try:
    import rclpy
    from coaria_io_msgs.msg import SensorFrameInfo
    from coaria_msgs.srv import Reset, Step
    from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CompressedImage, Image

    from coaria.adapters.ros2 import sensor_convert as sc
    from coaria.adapters.ros2.bridge import SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

np = pytest.importorskip("numpy")
pytest.importorskip("cv2")
pytest.importorskip("av")

from ros2_first_call import step_ready

from coaria.adapters.ros2 import camera_encode as ce

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"ROS 2 camera transport deps: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
NS = "/wheel_loader"
RES = (64, 48)
KEEP_ALL = (QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE) if not MISSING else None)
BEST = (QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                   reliability=ReliabilityPolicy.BEST_EFFORT,
                   durability=DurabilityPolicy.VOLATILE) if not MISSING else None)
TYPES = {"raw": "sensor_msgs/msg/Image", "jpeg": "sensor_msgs/msg/CompressedImage",
         "png": "sensor_msgs/msg/CompressedImage", "zstd": "sensor_msgs/msg/CompressedImage",
         "h264": "ffmpeg_image_transport_msgs/msg/FFMPEGPacket"}


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


def wait_for(pred, timeout=10.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.005)
    raise AssertionError(f"timeout waiting for {what}")


def ns_of(t) -> int:
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


class Client:
    def __init__(self, transport: str, extra_image_topic: str = "", img_qos=None):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node("coaria_camcomp_test_client", context=self.ctx)
        self.lock = threading.Lock()
        self.img, self.meta, self.out = [], [], []
        leaf = ce.CameraTransport(transport).topic_leaf
        typ = {"raw": Image, "h264": FFMPEGPacket, "hevc": FFMPEGPacket}.get(transport,
                                                                            CompressedImage)
        self.topic = sc.camera_topic(NS, "ego", leaf)
        q = img_qos or KEEP_ALL
        n.create_subscription(typ, self.topic, lambda m: self._add(self.img, m), q)
        n.create_subscription(SensorFrameInfo, sc.camera_topic(NS, "ego", "frame_info"),
                              lambda m: self._add(self.meta, m), q)
        if extra_image_topic:  # the republisher's output (decoded by the standard plugin)
            n.create_subscription(Image, extra_image_topic, lambda m: self._add(self.out, m),
                                  BEST)
        self.step_cli = n.create_client(Step, f"{NS}/step")
        self.reset_cli = n.create_client(Reset, f"{NS}/reset")
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _add(self, lst, m):
        with self.lock:
            lst.append(m)

    def call(self, cli, req, timeout=20.0):
        assert cli.wait_for_service(timeout_sec=10.0)
        assert cli is not self.step_cli or step_ready(cli, 10.0)
        fut = cli.call_async(req)
        wait_for(fut.done, timeout, "service response")
        return fut.result()

    def step(self, ticks):
        return self.call(self.step_cli, Step.Request(ticks=ticks))

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def run_lockstep(transport: str, steps: int = 4, ticks: int = 10, reset: bool = False, **kw):
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, cameras=("ego",), camera_res=RES,
                       status_period_s=0.2, camera_transport=transport, **kw)
    with SimBridge(cfg) as br:
        cl = Client(transport)
        try:
            wait_for(lambda: cl.node.count_publishers(cl.topic) >= 1, 10.0, "image publisher")
            time.sleep(0.3)
            topics = dict(cl.node.get_topic_names_and_types())
            for _ in range(steps):
                assert cl.step(ticks).success
            if reset:
                assert cl.call(cl.reset_cli, Reset.Request(seed=1)).success
                for _ in range(steps):
                    assert cl.step(ticks).success
            n_exp = len(cl.img)
            wait_for(lambda: len(cl.meta) >= n_exp and len(cl.img) >= 1, 10.0, "frames")
            time.sleep(0.3)
            stats = br.camera_stats()
            with cl.lock:
                return topics, list(cl.img), list(cl.meta), stats
        finally:
            cl.close()


def frame_ref(m_meta) -> tuple:
    return (m_meta.stamp_ns, m_meta.epoch)


# ------------------------------------------------------------------ default raw unchanged
def test_raw_default_unchanged():
    topics, img, meta, stats = run_lockstep("raw")
    base = f"{NS}/sensors/camera/ego"
    assert topics[f"{base}/image_raw"] == [TYPES["raw"]]
    assert not [t for t in topics if t.startswith(f"{base}/image_raw/")]
    assert all(m.encoding == "rgb8" for m in img)
    assert len(img) == len(meta) >= 5
    assert "camera_transport" not in stats and "camera_bytes_mean" not in stats


# ------------------------------------------------------------------ compressed / zstd
@pytest.mark.parametrize("transport,fmt,lossless", [
    ("jpeg", "rgb8; jpeg compressed bgr8", False),
    ("png", "rgb8; png compressed bgr8", True),
    ("zstd", "zstd", True)])
def test_compressed_transports(transport, fmt, lossless):
    topics, img, meta, stats = run_lockstep(transport)
    base = f"{NS}/sensors/camera/ego"
    leaf = "zstd" if transport == "zstd" else "compressed"
    assert topics[f"{base}/image_raw/{leaf}"] == [TYPES[transport]]
    assert f"{base}/image_raw" not in topics  # replaced, not duplicated
    assert f"{base}/camera_info" in topics and f"{base}/frame_info" in topics
    assert len(img) == len(meta) >= 5
    assert [ns_of(m.header.stamp) for m in img] == [m.stamp_ns for m in meta]
    assert [m.sequence for m in meta] == list(range(len(meta)))
    for m in img:
        assert m.format == fmt and m.header.frame_id == "camera_ego_optical"
        rgb = ce.decode_compressed(m.format, bytes(m.data))
        assert rgb.shape == (RES[1], RES[0], 3)
    # Mock frames: pixel (0, 0) red = tick of the frame (5 per frame at 20 Hz)
    rgb = ce.decode_compressed(img[1].format, bytes(img[1].data))
    if lossless:
        assert int(rgb[0, 0, 0]) == 5
    else:
        assert abs(int(rgb[0, 0, 0]) - 5) <= 8
    assert stats["camera_transport"] == transport and stats["camera_encoded"] == len(img)
    assert stats["camera_bytes_mean"] > 0 and stats["camera_encode_ms_mean"] is not None


# ------------------------------------------------------------------ H.264 (FFMPEGPacket)
def test_h264_packets_keyframes_reset_and_decode():
    topics, img, meta, stats = run_lockstep("h264", reset=True, camera_encoder="libx264",
                                            camera_gop_s=0.5)
    base = f"{NS}/sensors/camera/ego"
    assert topics[f"{base}/image_raw/ffmpeg"] == [TYPES["h264"]]
    assert len(img) == len(meta) >= 10
    assert [ns_of(m.header.stamp) for m in img] == [m.stamp_ns for m in meta]
    for m in img:
        assert m.encoding == "h264;yuv420p;rgb8;rgb8" and (m.width, m.height) == RES
        assert not m.is_bigendian
    epochs = [m.epoch for m in meta]
    first_of_epoch = [i for i in range(len(img)) if i == 0 or epochs[i] != epochs[i - 1]]
    assert len(first_of_epoch) == 2
    for i in first_of_epoch:  # every epoch starts with a keyframe (late joiner / reset)
        assert img[i].flags & ce.AV_PKT_FLAG_KEY
    # pts increase by one per frame (one packet per frame)
    assert [m.pts for m in img] == list(range(len(img)))
    dec = ce.VideoDecoder(img[0].encoding)
    frames = [f for m in img for f in dec.decode(bytes(m.data))]
    assert len(frames) == len(img)
    assert stats["camera_keyframes"] >= 2 and stats["camera_packet_mismatch"] == 0
    assert stats["camera_encoder"] == "libx264"


# ------------------------------------------------------------------ realtime encoder thread
def test_realtime_encodes_off_the_feedback_path(monkeypatch):
    """Realtime + a compressing transport: encoding runs on the thread of the images
    (never the physics thread, never the executor that publishes the feedback)."""
    from coaria_msgs.msg import MachineFeedback
    names = set()
    orig = ce.JpegEncoder.encode

    def enc(self, rgb):
        names.add(threading.current_thread().name)
        return orig(self, rgb)
    monkeypatch.setattr(ce.JpegEncoder, "encode", enc)
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, cameras=("ego",), camera_res=RES,
                       status_period_s=0.2, camera_transport="jpeg")
    with SimBridge(cfg) as br:
        cl = Client("jpeg", img_qos=BEST)
        fb = []
        cl.node.create_subscription(MachineFeedback, f"{NS}/feedback",
                                    lambda m: cl._add(fb, m), BEST)
        try:
            wait_for(lambda: len(cl.img) >= 5 and len(fb) >= 20, 15.0, "images and feedback")
            stats = br.camera_stats()
        finally:
            cl.close()
    assert names == {"images"}
    assert stats["camera_encoded"] >= 5
    m = cl.img[-1]
    assert m.format == "rgb8; jpeg compressed bgr8" and m.header.frame_id == "camera_ego_optical"


# ------------------------------------------------------------------ standard tool decode
REPUBLISH = shutil.which("ros2") is not None and os.path.isdir(
    "/opt/ros/jazzy/share/ffmpeg_image_transport")


@pytest.mark.skipif(not REPUBLISH, reason="ros2 CLI / image_transport plugins not installed")
@pytest.mark.parametrize("transport,in_transport,decoders", [
    ("jpeg", "compressed", ""), ("png", "compressed", ""), ("zstd", "zstd", ""),
    ("h264", "ffmpeg", "h264"), ("h264", "ffmpeg", ""), ("hevc", "ffmpeg", "hevc")])
def test_standard_republish_decodes(transport, in_transport, decoders):
    """`ros2 run image_transport republish` (the plugins' subscribers) turns the bridge's topic
    back into a sensor_msgs/Image (lockstep bridge: reliable, as republish subscribes)."""
    _republish_check(transport, in_transport, decoders, BridgeMode.LOCKSTEP)


@pytest.mark.skipif(not REPUBLISH, reason="ros2 CLI / image_transport plugins not installed")
def test_standard_republish_realtime_best_effort():
    """Realtime publishes best effort; republish subscribes reliable by default (incompatible
    QoS, nothing received) and needs the documented override (docs/ros2_sensors.md §15.8.2)."""
    _republish_check("jpeg", "compressed", "", BridgeMode.REALTIME)


def _republish_check(transport, in_transport, decoders, mode):
    import signal
    kw = ({"camera_encoder": "libx264" if transport == "h264" else "libx265"}
          if transport in ("h264", "hevc") else {})
    # video: hevc_cuvid gave no output at 64x48 (measured 2026-12-16); 320x240 decodes
    res = (320, 240) if transport in ("h264", "hevc") else RES
    cfg = BridgeConfig(mode=mode, cameras=("ego",), camera_res=res,
                       status_period_s=0.2, camera_transport=transport, **kw)
    leaf = ce.CameraTransport(transport).topic_leaf
    src = sc.camera_topic(NS, "ego", leaf)
    out = f"/camcomp_test/{transport}"
    cmd = ["ros2", "run", "image_transport", "republish", "--ros-args",
           "-p", f"in_transport:={in_transport}", "-p", "out_transport:=raw",
           "--remap", f"in/{in_transport}:={src}", "--remap", f"out:={out}"]
    if decoders:  # e.g. the software decoder only (default: h264_cuvid first if it opens)
        cmd += ["-p", f"in.ffmpeg.decoders.{transport}:={decoders}"]
    if mode is BridgeMode.REALTIME:  # the bridge publishes best effort in realtime
        cmd += ["-p", f"qos_overrides.{src}.subscription.reliability:=best_effort"]
    with SimBridge(cfg):
        rp = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              start_new_session=True)
        cl = Client(transport, extra_image_topic=out,
                    img_qos=BEST if mode is BridgeMode.REALTIME else None)
        try:
            wait_for(lambda: cl.node.count_subscribers(src) >= 2, 30.0, "republish subscribed")
            time.sleep(0.5)
            if mode is BridgeMode.LOCKSTEP:
                for _ in range(6):
                    assert cl.step(10).success
            wait_for(lambda: len(cl.out) >= 3, 30.0, f"republished {transport} images")
        except AssertionError:
            os.killpg(rp.pid, signal.SIGTERM)
            raise AssertionError(rp.communicate(timeout=10)[0][-3000:]) from None
        finally:
            with cl.lock:
                cl_out, cl_src = list(cl.out), list(cl.img)
            cl.close()
            if rp.poll() is None:
                os.killpg(rp.pid, signal.SIGTERM)
                try:
                    rp.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(rp.pid, signal.SIGKILL)
                    rp.wait()
    m = cl_out[-1]
    assert (m.width, m.height) == res and m.encoding in ("rgb8", "bgr8")
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :3 * m.width]
    a = a.reshape(m.height, m.width, 3)
    if m.encoding == "bgr8":
        a = a[:, :, ::-1]
    if transport == "zstd" and not m.header.frame_id:
        # zstd_image_transport 4.0.7's subscriber may not restore the header: match the pixels
        assert any(np.array_equal(a, ce.decode_compressed(s.format, bytes(s.data)))
                   for s in cl_src)
        return
    assert m.header.frame_id == "camera_ego_optical"
    if transport == "h264" and not decoders:
        # the plugin's default h264 decoder list starts with h264_cuvid when an NVIDIA GPU is
        # visible (WSL overlay). Fed by a lockstep bridge (frames in bursts) its output stamps
        # did not match the pixels (2026-12-17: 2 frames off here in 3 of 3 runs; in a
        # 20-step burst most frames were missing and the rest far off), while at a steady
        # 20 Hz (realtime) they paired (one run): pairing is asserted for the software
        # decoders only (docs/ros2_sensors.md §15.8.2)
        return
    # the Mock frames change R by 5 per frame; both decoders decode the same bitstream
    # the same frame decoded here from the bridge's topic (matched by stamp)
    src = [s for s in cl_src if s.header.stamp == m.header.stamp]
    assert src, "republished stamp not among the received source messages"
    if transport in ("h264", "hevc"):
        dec = ce.VideoDecoder(src[0].encoding)
        ref = None
        for s in cl_src:  # decode from the first keyframe up to this frame
            if ref is None and not s.flags & ce.AV_PKT_FLAG_KEY:
                continue
            fr = dec.decode(bytes(s.data))
            ref = fr[-1] if fr else ref
            if s.header.stamp == m.header.stamp:
                break
    else:
        ref = ce.decode_compressed(src[0].format, bytes(src[0].data))
    assert ref is not None
    assert np.abs(a.astype(int) - ref.astype(int)).max() <= 3
