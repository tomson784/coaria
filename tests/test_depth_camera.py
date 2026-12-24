"""Depth images of the cameras: conversion, refusal, config, pairing with the colour
frame, Mock hand-over and ownership (copies, not views of reused buffers). No Genesis, no ROS
(the message builders are tested when sensor_msgs is importable)."""
import importlib.util

import pytest

np = pytest.importorskip("numpy")

from coaria.adapters.ros2.camera_out import CameraOut
from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping
from coaria.adapters.ros2.sensor_convert import depth_bytes
from coaria.backends.mock_machine import MockMachineBackend
from coaria.backends.render_setup import CameraFrames, CameraPipeline
from coaria.core.contracts import ClockDomain, SensorFrame, Stamp
from coaria.rendering.depth_image import (
    DEPTH_ENCODING,
    FAR_REL_TOL,
    depth_from_render,
    depth_refusal,
    depth_sensor_frame,
    validate_depth_cameras,
)
from coaria.rendering.quality import render_quality

MS = 1_000_000


# ------------------------------------------------------------------ conversion
def test_depth_from_render_is_a_float32_copy_with_inf_for_no_return():
    far = 600.0
    raw = np.array([[1.5, far], [far * (1 - FAR_REL_TOL) - 0.2, np.nan],
                    [0.0, -1.0]], np.float64)
    d = depth_from_render(raw, far)
    assert d.dtype == np.float32 and d.flags.c_contiguous and d.shape == (3, 2)
    assert d[0, 0] == pytest.approx(1.5)
    assert np.isposinf(d[0, 1])  # the cleared depth buffer (far plane): no return
    assert np.isfinite(d[1, 0])  # a surface just in front of the far plane stays
    assert np.isposinf(d[1, 1]) and np.isposinf(d[2, 0]) and np.isposinf(d[2, 1])
    assert not np.isnan(d).any()  # NaN is never used (REP-118: +inf = no return)


def test_depth_from_render_never_aliases_the_renderer_buffer():
    raw = np.full((4, 5), 3.0, np.float32)  # already float32 C-contiguous: must still copy
    d = depth_from_render(raw, 600.0)
    raw[...] = 7.0  # the renderer reuses its buffer
    assert np.all(d == 3.0)
    assert not np.shares_memory(d, raw)


def test_depth_from_render_rejects_bad_input():
    with pytest.raises(ValueError):
        depth_from_render(np.zeros((2, 2, 1)), 600.0)
    with pytest.raises(ValueError):
        depth_from_render(np.zeros((2, 2)), 0.0)


def test_depth_refusal_rasterizer_without_supersampling_only():
    assert depth_refusal(render_quality("fast")) is None
    assert depth_refusal(render_quality("balanced")) is None
    assert "supersample" in depth_refusal(render_quality("camera"))
    assert "rasterizer" in depth_refusal(render_quality("camera", "raytracer"))
    assert depth_refusal(render_quality("fast", supersample=2)) is not None


def test_validate_depth_cameras():
    assert validate_depth_cameras(("ego",), ("ego", "side")) == ("ego",)
    assert validate_depth_cameras((), ("ego",)) == ()
    with pytest.raises(ValueError):
        validate_depth_cameras(("side",), ("ego",))
    with pytest.raises(ValueError):
        validate_depth_cameras(("ego", "ego"), ("ego",))


def test_depth_sensor_frame_mirrors_the_colour_frame():
    st = Stamp(50 * MS, ClockDomain.SIM, 3)
    f = depth_sensor_frame("ego", st, np.ones((2, 3), np.float32))
    assert (f.name, f.frame_id, f.encoding, f.shape, f.dtype) == (
        "camera_ego", "camera_ego_optical", DEPTH_ENCODING, (2, 3), "float32")
    assert f.stamp == st
    with pytest.raises(ValueError):
        depth_sensor_frame("ego", st, np.ones((2, 3), np.float64))


# ------------------------------------------------------------------ config
def test_bridge_config_depth_cameras_default_empty_and_validated():
    assert BridgeConfig().depth_cameras == ()
    c = config_from_mapping({"cameras": "ego,side", "depth_cameras": "ego"})
    assert c.depth_cameras == ("ego",)
    assert config_from_mapping({"cameras": "ego", "depth_cameras": ""}).depth_cameras == ()
    with pytest.raises(ValueError, match="not among the cameras"):
        BridgeConfig(cameras=("ego",), depth_cameras=("side",))
    with pytest.raises(ValueError, match="not among the cameras"):
        BridgeConfig(depth_cameras=("ego",))  # without cameras
    with pytest.raises(ValueError):
        BridgeConfig(cameras=("ego",), depth_cameras=("ego", "ego"))


def test_bridge_config_depth_accepts_the_camera_presets():
    # photo / raytrace are already refused for the cameras (CameraInfo); the presets the
    # cameras accept (fast, balanced) render at 1x with the rasterizer: depth is accepted.
    # Supersampling overrides are refused by the backend pipeline (test below)
    BridgeConfig(backend="genesis", cameras=("ego",), depth_cameras=("ego",),
                 render_mode="auto", render_quality="balanced")


# ------------------------------------------------------------------ pairing (CameraOut)
def _rgb(cam, ns, epoch=1):
    return SensorFrame(f"camera_{cam}", Stamp(ns, ClockDomain.SIM, epoch),
                       f"camera_{cam}_optical", "rgb8", (1, 1, 3), "uint8", "cpu",
                       np.zeros((1, 1, 3), np.uint8))


def _dep(cam, ns, epoch=1):
    return depth_sensor_frame(cam, Stamp(ns, ClockDomain.SIM, epoch), np.ones((1, 1), np.float32))


@pytest.mark.parametrize("lockstep", [True, False])
def test_camera_out_attaches_the_depth_to_its_colour_frame(lockstep):
    co = CameraOut(("ego", "side"), lockstep=lockstep, fifo_max=16, depth=("ego",))
    co.collect([(_rgb("ego", 0), 0.0), (_dep("ego", 0), 0.0), (_rgb("side", 0), 0.0)])
    items = co.take()
    by = {it.cam: it for it in items}
    assert by["ego"].depth is not None and by["ego"].depth.stamp == by["ego"].frame.stamp
    assert by["side"].depth is None
    assert co.collected == 2 and co.depth_missing == 0 and co.depth_orphaned == 0
    assert by["ego"].sequence == 0 and by["side"].sequence == 0


def test_camera_out_counts_orphaned_and_missing_depth():
    co = CameraOut(("ego",), lockstep=True, fifo_max=16, depth=("ego",))
    co.collect([(_dep("ego", 0), 0.0),  # its colour frame was dropped by the drain
                (_rgb("ego", 50 * MS), 0.0),  # no depth
                (_rgb("ego", 100 * MS), 0.0), (_dep("ego", 50 * MS), 0.0)])  # stamp differs
    items = co.take()
    assert [it.sequence for it in items] == [0, 1]
    assert all(it.depth is None for it in items)
    assert co.depth_orphaned == 2 and co.depth_missing == 2


def test_camera_out_ignores_depth_of_a_camera_without_depth():
    co = CameraOut(("ego",), lockstep=True, fifo_max=16)
    co.collect([(_rgb("ego", 0), 0.0), (_dep("ego", 0), 0.0)])
    (it,) = co.take()
    assert it.depth is None and co.unknown == 1
    with pytest.raises(ValueError):
        CameraOut(("ego",), lockstep=True, fifo_max=4, depth=("side",))


# ------------------------------------------------------------------ Mock hand-over
def test_mock_depth_follows_its_colour_frame_in_the_drain_only():
    be = MockMachineBackend(cameras=("ego", "side"), camera_hz=20, camera_res=(4, 4),
                            depth_cameras=("ego",))
    be.enable_frame_drain(64)
    be.connect()
    obs = be.reset()
    assert all(f.encoding == "rgb8" for f in obs.sensors)  # observe(): colour only
    be.step(5)
    d = be.drain_frames()
    enc = [(f.name, f.encoding, f.stamp.ns) for f, _ in d]
    assert enc[:3] == [("camera_ego", "rgb8", 0), ("camera_ego", "32FC1", 0),
                       ("camera_side", "rgb8", 0)]
    dep = [f for f, _ in d if f.encoding == "32FC1"]
    assert len(dep) == 2 and dep[1].stamp.ns == 50 * MS
    a = dep[1].payload
    assert a.dtype == np.float32 and a.shape == (4, 4)
    assert np.isposinf(a[0]).all() and np.allclose(a[1:], 1.05)
    assert not np.shares_memory(dep[0].payload, dep[1].payload)


def test_mock_async_flush_counts_colour_frames():
    be = MockMachineBackend(cameras=("ego",), camera_hz=20, camera_res=(2, 2),
                            camera_async=True, depth_cameras=("ego",))
    be.enable_frame_drain(64)
    be.connect()
    be.reset()
    be.drain_frames()
    be.step(5)
    assert be.flush_render() == 1
    assert [f.encoding for f, _ in be.drain_frames()] == ["rgb8", "32FC1"]


def test_mock_rejects_depth_of_an_unknown_camera():
    with pytest.raises(ValueError):
        MockMachineBackend(cameras=("ego",), depth_cameras=("side",))


def test_bridge_backend_factory_forwards_depth_to_the_mock():
    from coaria.adapters.ros2.backend import make_backend
    be = make_backend("mock", 10 * MS, cameras=("ego",), depth_cameras=("ego",))
    assert be.depth_cameras == ("ego",)


# ------------------------------------------------------------------ CameraPipeline (no Genesis)
class _ReusingCam:
    """Returns the same RGB / depth buffers every render (as a renderer that reuses them)."""

    def __init__(self):
        self.rgb = np.zeros((2, 3, 3), np.uint8)
        self.depth = np.zeros((2, 3), np.float32)
        self.calls = []

    def render(self, rgb=True, depth=False, force_render=False):
        self.calls.append(depth)
        self.depth[...] = 2.0 + len(self.calls)
        self.depth[0, 0] = 600.0  # far plane: no return
        return self.rgb, (self.depth if depth else None), None, None


def test_pipeline_reads_depth_only_for_depth_cameras_and_copies_it():
    q = render_quality("fast")
    pipe = CameraPipeline(q, ["ego", "side"], depth=("ego",), far=600.0)
    cam_e, cam_s = _ReusingCam(), _ReusingCam()
    pipe.render("side", cam_s)
    assert cam_s.calls == [False] and pipe.take_depth("side") is None
    pipe.render("ego", cam_e)
    d1 = pipe.take_depth("ego")
    pipe.render("ego", cam_e)
    d2 = pipe.take_depth("ego")
    assert cam_e.calls == [True, True]
    assert d1[1, 1] == 3.0 and d2[1, 1] == 4.0  # d1 unchanged by the second render
    assert np.isposinf(d1[0, 0])
    assert not np.shares_memory(d1, cam_e.depth)
    assert pipe.take_depth("ego") is None  # handed over once


def test_pipeline_refuses_depth_with_supersampling():
    with pytest.raises(ValueError, match="supersample"):
        CameraPipeline(render_quality("fast", supersample=2), ["ego"], depth=("ego",))
    with pytest.raises(ValueError):
        CameraPipeline(render_quality("fast"), ["ego"], depth=("side",))


def test_camera_frames_keeps_the_depth_with_its_frame():
    frames, stamps, depths = {}, {}, {}
    pipe = CameraPipeline(render_quality("fast"), ["ego"], depth=("ego",))
    cf = CameraFrames(frames, stamps, "sync", depths)
    cam = _ReusingCam()
    cf.render(pipe, "ego", cam, 50 * MS)
    assert stamps["ego"] == 50 * MS and depths["ego"][1, 1] == 3.0
    cf.render(pipe, "ego", cam, 100 * MS)
    assert depths["ego"][1, 1] == 4.0


# ------------------------------------------------------------------ messages
def test_depth_bytes_layout():
    a = np.array([[1.0, np.inf], [2.5, 3.0]], np.float32)
    h, w, data = depth_bytes(a)
    assert (h, w) == (2, 2) and len(data) == 16
    back = np.frombuffer(bytes(data), "<f4").reshape(2, 2)
    assert np.array_equal(back, a)
    with pytest.raises(ValueError):
        depth_bytes(np.zeros((2, 2, 1), np.float32))


@pytest.mark.skipif(importlib.util.find_spec("sensor_msgs") is None, reason="needs sensor_msgs")
def test_depth_image_msg_roundtrip():
    from coaria.adapters.ros2.sensor_convert import depth_array, depth_image_msg
    a = np.array([[1.0, np.inf, 2.0], [0.5, 3.0, 4.0]], np.float32)
    m = depth_image_msg(a, 1_500_000_000, "camera_ego_optical")
    assert (m.encoding, m.height, m.width, m.step, m.is_bigendian) == ("32FC1", 2, 3, 12, 0)
    assert (m.header.stamp.sec, m.header.stamp.nanosec) == (1, 500_000_000)
    assert m.header.frame_id == "camera_ego_optical"
    assert np.array_equal(depth_array(m), a)
