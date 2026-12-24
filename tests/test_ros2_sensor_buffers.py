"""Camera hand-over of the SIM bridge without ROS: CameraOut (latest wins /
lockstep FIFO, per-epoch sequence), CameraInfo / PointCloud2 layouts, the bridge options, the
Mock synthetic camera and the frame drain (also through MachineIoBackend). Host tests."""
import pytest

np = pytest.importorskip("numpy")

from coaria.adapters.ros2.backend import make_backend
from coaria.adapters.ros2.buffers import CLOSED, CommandFifo, StaleEpochError
from coaria.adapters.ros2.camera_out import CameraOut
from coaria.adapters.ros2.config import BridgeMode, config_from_mapping
from coaria.adapters.ros2.sensor_convert import (
    XYZI_FIELDS,
    XYZI_STEP,
    camera_frame_id,
    camera_info_fields,
    camera_topic,
    mount_xyz_quat,
    pack_xyzi,
    unpack_xyzi,
)
from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.contracts import ClockDomain, SensorFrame, Stamp
from coaria.rendering.ego_camera import pinhole_K


def _frame(cam: str, tick: int, epoch: int = 1) -> SensorFrame:
    img = np.full((2, 3, 3), tick, np.uint8)
    return SensorFrame(f"camera_{cam}", Stamp(tick * 10_000_000, ClockDomain.SIM, epoch),
                       f"camera_{cam}_optical", "rgb8", img.shape, "uint8", "cpu", img)


# ------------------------------------------------------------------ CameraOut
def test_realtime_slot_is_latest_wins_and_counts_overwrites():
    co = CameraOut(("ego", "side"), lockstep=False, fifo_max=4)
    co.collect([(_frame("ego", 5), 1.0), (_frame("side", 5), 1.0)])
    co.collect([(_frame("ego", 10), 2.0)])  # ego overwritten before the executor took it
    items = co.take()
    assert [(i.cam, i.frame.stamp.ns) for i in items] == [("side", 50_000_000),
                                                           ("ego", 100_000_000)] or \
        [(i.cam, i.frame.stamp.ns) for i in items] == [("ego", 100_000_000),
                                                        ("side", 50_000_000)]
    assert sorted(i.frame.stamp.ns for i in items) == [i.frame.stamp.ns for i in items]
    assert co.overwritten == 1
    ego = next(i for i in items if i.cam == "ego")
    assert ego.sequence == 1  # acquisition order: the overwritten frame was sequence 0 (gap)
    assert co.take() == []


def test_lockstep_fifo_keeps_every_frame_in_order_and_counts_overflow():
    co = CameraOut(("ego",), lockstep=True, fifo_max=3)
    co.collect([(_frame("ego", t), float(t)) for t in (5, 10, 15)])
    assert [i.sequence for i in co.take()] == [0, 1, 2]
    assert co.overflow == 0
    co.collect([(_frame("ego", t), float(t)) for t in (20, 25, 30, 35)])
    got = co.take()
    assert [i.frame.stamp.ns // 10_000_000 for i in got] == [25, 30, 35]
    assert co.overflow == 1


def test_sequence_restarts_per_epoch_and_clear_drops_queued_frames():
    co = CameraOut(("ego",), lockstep=True, fifo_max=10)
    co.collect([(_frame("ego", 5, 1), 0.0), (_frame("ego", 10, 1), 0.0)])
    assert co.clear() == 2 and co.cleared == 2 and co.take() == []
    co.collect([(_frame("ego", 0, 2), 0.0), (_frame("ego", 5, 2), 0.0)])
    assert [(i.frame.stamp.epoch, i.sequence) for i in co.take()] == [(2, 0), (2, 1)]
    co.collect([(_frame("other", 5, 2), 0.0)])
    assert co.unknown == 1 and co.take() == []


def test_command_fifo_clear_forgets_sequences():
    f: CommandFifo[int] = CommandFifo(4)
    f.put(7, 1)
    f.put(8, 2)
    assert f.clear() == 2 and f.max_sequence == -1 and len(f) == 0


def test_command_fifo_bound_to_an_epoch_ignores_stale_sequences():
    """Review finding: after a reset a late command of the old epoch (high sequence) must not
    satisfy a wait for sequence 0 of the new epoch."""
    f: CommandFifo[int] = CommandFifo(4)
    f.set_epoch(1)
    assert f.put(7, 1, epoch=1) and f.max_sequence == 7
    assert f.clear(epoch=CLOSED) == 1  # reset in progress: everything is stale
    with pytest.raises(StaleEpochError, match="reset is in progress"):
        f.put(8, 2, epoch=1)
    f.set_epoch(2)
    with pytest.raises(StaleEpochError, match="epoch 1"):
        f.put(9, 3, epoch=1)  # the old epoch's command arrives after the reset
    with pytest.raises(StaleEpochError):
        f.mark_seen(10, epoch=1)
    assert f.max_sequence == -1 and len(f) == 0 and f.stale == 3
    assert not f.wait_for(0, 0.01)  # not satisfied by the stale sequences
    assert f.put(0, 4, epoch=2) and f.wait_for(0, 0.01)
    assert f.put(1, 5)  # epoch not given: not checked (unbound use)


# ------------------------------------------------------------------ layouts
def test_camera_info_fields_are_an_undistorted_pinhole():
    K = pinhole_K(55.0, (640, 360))
    f = camera_info_fields(K, (640, 360))
    assert (f["width"], f["height"], f["distortion_model"]) == (640, 360, "plumb_bob")
    assert f["d"] == [0.0] * 5 and f["r"] == [1, 0, 0, 0, 1, 0, 0, 0, 1]
    assert f["k"][2] == 320.0 and f["k"][5] == 180.0
    assert f["k"][0] == pytest.approx(180.0 / np.tan(np.radians(27.5)))
    assert f["p"][:3] == f["k"][:3] and f["p"][3] == 0.0 and f["p"][4:7] == f["k"][3:6]
    assert camera_frame_id("ego") == "camera_ego_optical"
    assert camera_topic("/wheel_loader", "ego", "image_raw") == \
        "/wheel_loader/sensors/camera/ego/image_raw"


def test_pointcloud_xyzi_round_trip():
    rng = np.random.default_rng(0)
    pts = rng.normal(size=(17, 3)).astype(np.float32)
    inten = rng.uniform(size=17).astype(np.float32)
    data = pack_xyzi(pts, inten)
    assert len(data) == 17 * XYZI_STEP
    p2, i2 = unpack_xyzi(data, 17)
    assert np.array_equal(p2, pts) and np.array_equal(i2, inten)
    assert [f[0] for f in XYZI_FIELDS] == ["x", "y", "z", "intensity"]
    p3, i3 = unpack_xyzi(pack_xyzi(pts), 17)
    assert np.array_equal(p3, pts) and not i3.any()


# ------------------------------------------------------------------ options
def test_camera_options_parse_and_refusals():
    c = config_from_mapping({"cameras": "ego,side", "camera_res": "64x48", "camera_hz": "10",
                             "mode": "ros2_lockstep", "render_mode": "sync"})
    assert c.cameras == ("ego", "side") and c.camera_res == (64, 48) and c.camera_hz == 10
    assert c.mode is BridgeMode.LOCKSTEP
    assert config_from_mapping({}).cameras == ()  # off by default
    with pytest.raises(ValueError, match="physics must not wait"):
        config_from_mapping({"cameras": "ego", "render_mode": "sync"})  # realtime + sync
    with pytest.raises(ValueError, match="camera_hz"):
        config_from_mapping({"cameras": "ego", "camera_hz": "30"})  # 100 Hz % 30
    with pytest.raises(ValueError, match="distinct"):
        config_from_mapping({"cameras": "ego,ego"})
    with pytest.raises(ValueError, match="WIDTHxHEIGHT"):
        config_from_mapping({"camera_res": "640"})
    # camera mounts on /tf_static: with cameras (no profile needed); alone it is refused
    assert config_from_mapping({"cameras": "ego", "publish_tf_static": "1"}).publish_tf_static
    with pytest.raises(ValueError, match="publish_tf_static"):
        config_from_mapping({"publish_tf_static": "1"})


# ------------------------------------------------------------------ Mock synthetic camera
def test_mock_camera_frames_drain_and_reset():
    be = make_backend("mock", 10_000_000, cameras=("ego",), camera_hz=20, camera_res=(8, 6))
    assert isinstance(be, MockMachineBackend)
    be.enable_frame_drain(64)
    be.connect()  # reset: frame at tick 0
    obs = be.step(12)  # frames at ticks 5, 10
    got = be.drain_frames()
    assert [f.stamp.ns for f, _ in got] == [0, 50_000_000, 100_000_000]
    assert all(f.stamp.epoch == 1 and f.shape == (6, 8, 3) for f, _ in got)
    assert [int(f.payload[0, 0, 0]) for f, _ in got] == [0, 5, 10]
    assert len({id(f.payload) for f, _ in got}) == 3  # a new array per frame
    assert [s.name for s in obs.sensors] == ["camera_ego"]  # observe(): latest only
    assert be.drain_frames() == []
    be.step(3)  # tick 15
    be.reset()
    got = be.drain_frames()
    assert [(f.stamp.epoch, f.stamp.ns) for f, _ in got] == [(2, 0)]  # old epoch dropped
    assert int(got[0][0].payload[0, 0, 2]) == 2  # B = epoch
    K = be.camera_intrinsics()["ego"]
    assert K["res"] == (8, 6) and K["frame_id"] == "camera_ego_optical"
    be.disconnect()


def test_mock_async_camera_returns_one_render_late_and_flushes():
    """camera_async emulates the Genesis async renderer: a frame comes back at the next camera
    tick or at flush_render(); a reset drops the in-flight frame and counts it."""
    be = MockMachineBackend(cameras=("ego",), camera_hz=20, camera_res=(2, 2), camera_async=True)
    be.enable_frame_drain(16)
    be.connect()  # the reset frame comes at once
    assert [f.stamp.ns for f, _ in be.drain_frames()] == [0]
    be.step(10)  # captures at 5 (back at 10) and 10 (in flight)
    assert [f.stamp.ns for f, _ in be.drain_frames()] == [50_000_000]
    assert be.flush_render() == 1 and be.flush_render() == 0
    assert [f.stamp.ns for f, _ in be.drain_frames()] == [100_000_000]
    be.step(5)  # tick 15 in flight
    be.reset()
    assert be.reset_dropped == 1
    assert [(f.stamp.epoch, f.stamp.ns) for f, _ in be.drain_frames()] == [(2, 0)]


def test_camera_mount_transform_is_the_rendered_optical_frame():
    from coaria.rendering.ego_camera import optical_T
    from coaria.robots.camera_mounts import EGO_MOUNTS
    T = optical_T(EGO_MOUNTS["cad_wl"])
    xyz, (x, y, z, w) = mount_xyz_quat(T)
    assert xyz == pytest.approx(EGO_MOUNTS["cad_wl"].xyz)
    assert x * x + y * y + z * z + w * w == pytest.approx(1.0) and w >= 0
    # rebuild R from the quaternion: optical z (forward) = body x pitched 12 deg down
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    assert np.allclose(R, T[:3, :3], atol=1e-9)
    assert R[:, 2] == pytest.approx([np.cos(np.radians(12)), 0.0, -np.sin(np.radians(12))])
    be = MockMachineBackend(cameras=("ego", "side"))
    ext = be.camera_extrinsics()
    assert set(ext) == {"ego"} and ext["ego"]["parent"] == "rear_body"


def test_mock_without_cameras_is_unchanged():
    be = MockMachineBackend()
    be.connect()
    assert be.step(10).sensors == () and be.drain_frames() == []
    assert be.camera_intrinsics() == {}


def test_drain_is_bounded_and_counts_drops():
    be = MockMachineBackend(cameras=("ego",), camera_hz=100, camera_res=(2, 2))
    be.enable_frame_drain(3)
    be.connect()
    be.step(5)
    got = be.drain_frames()
    assert [f.stamp.ns // 10_000_000 for f, _ in got] == [3, 4, 5]
    assert be.drain_dropped == 3


def test_machine_io_backend_passes_camera_frames_through():
    from coaria.machine_io import MachineIoBackend, load_bound
    prof, suite = load_bound("cad_wl_canonical", None)
    inner = MockMachineBackend(cameras=("ego",), camera_hz=20, camera_res=(4, 4))
    be = MachineIoBackend(inner, prof, suite)
    be.enable_frame_drain(32)
    be.connect()
    obs = be.step(10)
    assert all(not s.name.startswith("camera_") for s in obs.sensors)  # suite frames only
    assert [f.stamp.ns for f, _ in be.drain_frames()] == [0, 50_000_000, 100_000_000]
    assert set(be.camera_intrinsics()) == {"ego"}
    assert set(be.camera_extrinsics()) == {"ego"} and be.flush_render() == 0
