"""LiDAR hand-over of the SIM bridge without ROS: bridge options, LidarOut (latest
wins / lockstep FIFO, per-epoch sequence, clear), the xyzi byte layout of a real cloud, the
Mock synthetic LiDAR and the backend factory's forwarding. Host tests."""
import types

import pytest

np = pytest.importorskip("numpy")

from coaria.adapters.ros2 import backend as backend_mod
from coaria.adapters.ros2.backend import (
    LIDAR_FIELDS,
    LIDAR_PATTERNS,
    MAX_LIDAR_HZ_3D,
    SITE_RENDER_MODES,
    _known_fields,
    make_backend,
)
from coaria.adapters.ros2.camera_out import CameraOut, LidarOut
from coaria.adapters.ros2.config import BridgeConfig, BridgeMode, config_from_mapping
from coaria.adapters.ros2.sensor_convert import (
    LIDAR_LAYOUTS,
    XYZI_FIELDS,
    XYZI_STEP,
    XYZIRT_FIELDS,
    XYZIRT_STEP,
    lidar_frame_id,
    lidar_topic,
    pack_xyzirt,
    unpack_xyzi,
    unpack_xyzirt,
    xyzi_view,
)
from coaria.backends.mock_machine import MOCK_LIDAR_HEIGHT, MockMachineBackend
from coaria.core.contracts import ClockDomain, SensorFrame, Stamp
from coaria.rendering.lidar_model import MAX_LIDAR_HZ_3D as MODEL_MAX_HZ
from coaria.rendering.lidar_model import PRESETS


def _cloud(tick: int, n: int = 5) -> np.ndarray:
    a = np.zeros((n, 4), np.float32)
    a[:, 0] = tick
    return a


def _scan(name: str, tick: int, epoch: int = 1) -> SensorFrame:
    c = _cloud(tick)
    return SensorFrame(f"lidar_{name}", Stamp(tick * 10_000_000, ClockDomain.SIM, epoch),
                       f"lidar_{name}", "xyzi_f32", c.shape, "float32", "cpu", c)


# ------------------------------------------------------------------ options
def test_lidar_options_parse_and_refusals():
    c = config_from_mapping({"lidars": "roof", "lidar_hz": "5", "lidar_pattern": "generic32",
                             "mode": "ros2_lockstep"})
    assert c.lidars == ("roof",) and c.lidar_hz == 5 and c.lidar_pattern == "generic32"
    d = config_from_mapping({})
    assert d.lidars == () and d.lidar_hz == 10 and d.lidar_pattern == "generic16"  # off
    assert config_from_mapping({"lidars": ["roof", "rear"]}).lidars == ("roof", "rear")
    assert config_from_mapping({"lidars": "a, b"}).lidars == ("a", "b")
    with pytest.raises(ValueError, match="lidar_hz"):
        config_from_mapping({"lidars": "roof", "lidar_hz": "30"})  # 100 Hz % 30
    with pytest.raises(ValueError, match="lidar_hz"):
        config_from_mapping({"lidars": "roof", "lidar_hz": "0"})
    # the 3D LiDAR presets scan at 10 Hz at most, refused at parse time
    for hz in ("20", "50"):
        with pytest.raises(ValueError, match="above 10 Hz"):
            config_from_mapping({"lidars": "roof", "lidar_hz": hz})
    assert MAX_LIDAR_HZ_3D == MODEL_MAX_HZ  # the config's copy of the cap
    with pytest.raises(ValueError, match="lidar_pattern"):
        config_from_mapping({"lidars": "roof", "lidar_pattern": "vendor_x"})
    assert d.lidar_fields == "xyzi"  # point_step 16 unless asked for
    assert config_from_mapping({"lidars": "roof", "lidar_fields": "xyzirt"}).lidar_fields \
        == "xyzirt"
    with pytest.raises(ValueError, match="lidar_fields"):
        config_from_mapping({"lidars": "roof", "lidar_fields": "xyzrgb"})
    with pytest.raises(ValueError, match="distinct"):
        config_from_mapping({"lidars": "roof,roof"})
    with pytest.raises(ValueError, match="lidars must be"):
        config_from_mapping({"lidars": "ro-of"})
    # rate / pattern only checked with a LiDAR configured
    assert config_from_mapping({"lidar_hz": "30"}).lidar_hz == 30
    # LiDAR mounts are a reason for /tf_static
    assert config_from_mapping({"lidars": "roof", "publish_tf_static": "1"}).publish_tf_static
    with pytest.raises(ValueError, match="cameras or lidars"):
        config_from_mapping({"publish_tf_static": "1"})
    assert LIDAR_PATTERNS == tuple(PRESETS)  # the config's copy of the preset names


def test_site_machines_accept_cameras_and_lidars_in_the_config():
    kw = {"backend": "genesis", "model": "cad_backhoe", "joint_converter": "sample_skid_drive"}
    c = BridgeConfig(cameras=("ego",), lidars=("roof",), **kw)  # realtime + auto: allowed
    assert c.cameras == ("ego",) and c.lidars == ("roof",)
    with pytest.raises(ValueError, match="physics must not wait"):  # sync: lockstep only
        BridgeConfig(cameras=("ego",), render_mode="sync", **kw)
    assert BridgeConfig(mode=BridgeMode.LOCKSTEP, cameras=("ego",), render_mode="sync",
                        **kw).render_mode == "sync"
    with pytest.raises(ValueError, match="joint_converter"):  # unchanged
        BridgeConfig(backend="genesis", model="cad_backhoe", lidars=("roof",))


def test_lidar_topic_and_frame_names():
    assert lidar_topic("/wheel_loader", "roof") == "/wheel_loader/sensors/lidar/roof"
    assert lidar_frame_id("roof") == "lidar_roof"


# ------------------------------------------------------------------ LidarOut
def test_lidar_out_realtime_latest_wins_per_sensor():
    lo = LidarOut(("roof", "rear"), lockstep=False, fifo_max=4)
    lo.collect([(_scan("roof", 10), 0.0), (_scan("rear", 10), 0.0), (_scan("roof", 20), 0.0)])
    assert lo.overwritten == 1 and lo.collected == 3
    got = lo.take()
    assert [(it.cam, it.frame.stamp.ns, it.sequence) for it in got] == [
        ("rear", 100_000_000, 0), ("roof", 200_000_000, 1)]
    assert lo.take() == [] and lo.lidars == ("roof", "rear")


def test_lidar_out_lockstep_keeps_every_cloud_in_order():
    lo = LidarOut(("roof",), lockstep=True, fifo_max=3)
    lo.collect([(_scan("roof", t), float(t)) for t in (10, 20, 30)])
    assert len(lo) == 3
    got = lo.take()
    assert [it.frame.stamp.ns for it in got] == [100_000_000, 200_000_000, 300_000_000]
    assert [it.sequence for it in got] == [0, 1, 2] and lo.overflow == 0
    assert got[1].t_capture == 20.0
    assert got[0].frame.payload is not None and got[0].frame.payload[0, 0] == 10  # same ref
    lo.collect([(_scan("roof", t), 0.0) for t in (40, 50, 60, 70)])  # one too many
    assert lo.overflow == 1
    assert [it.sequence for it in lo.take()] == [4, 5, 6]


def test_lidar_out_epoch_restarts_sequences_and_clear_drops():
    lo = LidarOut(("roof",), lockstep=True, fifo_max=8)
    lo.collect([(_scan("roof", 10), 0.0), (_scan("roof", 20), 0.0)])
    assert lo.clear() == 2 and lo.cleared == 2 and lo.take() == []
    lo.collect([(_scan("roof", 10, epoch=2), 0.0)])
    (it,) = lo.take()
    assert (it.sequence, it.frame.stamp.epoch) == (0, 2)
    rt = LidarOut(("roof",), lockstep=False, fifo_max=1)
    rt.collect([(_scan("roof", 10), 0.0)])
    assert rt.clear() == 1 and rt.take() == []


def test_camera_and_lidar_outs_ignore_each_others_frames():
    lo = LidarOut(("ego",), lockstep=True, fifo_max=4)
    img = np.zeros((2, 2, 3), np.uint8)
    cam = SensorFrame("camera_ego", Stamp(0, ClockDomain.SIM, 1), "camera_ego_optical", "rgb8",
                      img.shape, "uint8", "cpu", img)
    lo.collect([(cam, 0.0)])
    assert lo.unknown == 1 and lo.take() == []
    co = CameraOut(("ego",), lockstep=True, fifo_max=4)
    co.collect([(_scan("ego", 10), 0.0), (cam, 0.0)])
    assert co.unknown == 1 and [it.frame.name for it in co.take()] == ["camera_ego"]


# ------------------------------------------------------------------ Mock synthetic LiDAR
def test_mock_lidar_scans_at_lidar_hz_without_a_reset_scan():
    be = make_backend("mock", 10_000_000, lidars=("roof",), lidar_hz=10)
    assert isinstance(be, MockMachineBackend) and "lidar_roof" in be.capabilities.sensors
    be.enable_lidar_drain(32)
    be.connect()  # reset: no t = 0 scan
    assert be.drain_lidar() == []
    obs = be.step(25)  # scans at ticks 10, 20
    got = be.drain_lidar()
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in got] == [(100_000_000, 1), (200_000_000, 1)]
    f = got[0][0]
    assert (f.name, f.frame_id, f.encoding, f.dtype, f.device) == (
        "lidar_roof", "lidar_roof", "xyzi_f32", "float32", "cpu")
    assert f.payload.shape == f.shape and f.payload.dtype == np.float32
    assert not f.payload.flags.writeable  # handed over: never written again
    assert all(not s.name.startswith("lidar_") for s in obs.sensors)  # drain only
    be.step(5)  # tick 30: one scan, not taken
    be.reset()
    assert be.lidar_reset_dropped == 1 and be.drain_lidar() == []
    be.step(10)
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_lidar()] == [(100_000_000, 2)]
    assert be.flush_lidar() == 0


def test_mock_lidar_cloud_is_the_flat_ground_in_the_lidar_frame():
    be = MockMachineBackend(lidars=("roof",), lidar_pattern="generic16")
    be.enable_lidar_drain(4)
    be.connect()
    be.step(10)
    (f, _), = be.drain_lidar()
    c = f.payload
    pat = PRESETS["generic16"]
    elev, n_az, rmin, rmax = pat.elevations_deg, pat.n_azimuth, pat.rmin, pat.rmax
    r = np.linalg.norm(c[:, :3].astype(np.float64), axis=1)
    hits = [e for e in elev if e < 0 and rmin <= MOCK_LIDAR_HEIGHT / np.sin(np.radians(-e))
            <= rmax]
    assert len(c) == len(hits) * n_az == 7 * 1024  # -15 .. -3 deg hit within 100 m
    assert np.allclose(c[:, 2], -MOCK_LIDAR_HEIGHT)  # the ground, MOCK_LIDAR_HEIGHT below
    assert r.min() >= rmin and r.max() <= rmax
    assert 0.0 <= c[:, 3].min() and c[:, 3].max() <= 1.0
    # intensity model: cos(incidence) * min(1, (10 / r)^2)
    inc = MOCK_LIDAR_HEIGHT / r
    assert np.allclose(c[:, 3], inc * np.minimum(1.0, (10.0 / r) ** 2), atol=1e-5)
    # 360 deg around: points in every horizontal direction
    az = np.arctan2(c[:, 1], c[:, 0])
    assert az.min() < -3.0 and az.max() > 3.0


def test_mock_lidar_async_returns_at_the_next_step_or_flush():
    be = MockMachineBackend(lidars=("roof", "rear"), lidar_hz=10, lidar_async=True)
    be.enable_lidar_drain(16)
    be.connect()
    be.step(10)  # scan at tick 10 still "running"
    assert be.drain_lidar() == []
    be.step(1)  # done by the next step
    assert sorted(f.name for f, _ in be.drain_lidar()) == ["lidar_rear", "lidar_roof"]
    be.step(9)  # tick 20 in flight
    assert be.flush_lidar() == 2 and be.flush_lidar() == 0
    assert {f.stamp.ns for f, _ in be.drain_lidar()} == {200_000_000}
    be.step(10)  # tick 30 in flight, dropped by the reset
    be.reset()
    assert be.lidar_reset_dropped == 2 and be.drain_lidar() == []


def test_mock_lidar_drain_is_bounded_and_counts_drops():
    be = MockMachineBackend(lidars=("roof",), lidar_hz=10)
    be.enable_lidar_drain(2)
    be.connect()
    be.step(50)  # scans at 10, 20, 30, 40, 50
    assert [f.stamp.ns // 10_000_000 for f, _ in be.drain_lidar()] == [40, 50]
    assert be.lidar_drain_dropped == 3 and be.lidar_skipped == 0


def test_mock_lidar_extrinsics_and_refusals():
    be = MockMachineBackend(lidars=("roof",))
    ext = be.lidar_extrinsics()
    assert set(ext) == {"roof"} and ext["roof"]["parent"] == "rear_body"
    T = np.asarray(ext["roof"]["T"])
    assert T.shape == (4, 4) and T[2, 3] == MOCK_LIDAR_HEIGHT
    assert MockMachineBackend().lidar_extrinsics() == {}
    with pytest.raises(ValueError, match="lidar_hz"):
        MockMachineBackend(lidars=("roof",), lidar_hz=30)
    with pytest.raises(ValueError, match="above 10 Hz"):  # the presets' cap, as the others
        MockMachineBackend(lidars=("roof",), lidar_hz=20)
    with pytest.raises(ValueError, match="pattern"):
        MockMachineBackend(lidars=("roof",), lidar_pattern="nope")
    be = MockMachineBackend()  # no LiDAR: nothing scanned, no NumPy cloud built
    be.connect()
    be.step(20)
    assert be.drain_lidar() == [] and be.lidar_scans == 0


def test_real_cloud_xyzi_bytes_round_trip():
    be = MockMachineBackend(lidars=("roof",), lidar_pattern="generic32")
    be.enable_lidar_drain(4)
    be.connect()
    be.step(10)
    (f, _), = be.drain_lidar()
    view = xyzi_view(f.payload)
    assert len(view) == len(f.payload) * XYZI_STEP
    pts, inten = unpack_xyzi(bytes(view), len(f.payload))
    assert np.array_equal(pts, f.payload[:, :3]) and np.array_equal(inten, f.payload[:, 3])
    assert len(xyzi_view(np.zeros((0, 4), np.float32))) == 0  # an empty scan
    p2, _ = unpack_xyzi(bytes(xyzi_view(f.payload.astype(np.float64))), len(f.payload))
    assert np.array_equal(p2, pts)  # converted once when not float32
    with pytest.raises(ValueError, match=r"\(M, 4\)"):
        xyzi_view(np.zeros((3, 3), np.float32))


# ------------------------------------------------------------------ factory forwarding
def test_site_backend_gets_cameras_and_lidars(monkeypatch):
    """make_backend forwards the site's camera fields (render_mode auto -> deferred with
    render_wait, split without) and the
    LiDAR fields (lidar_wait) to the site scenario; nothing when none is asked for."""
    seen = []
    monkeypatch.setattr(backend_mod, "_site_backend",
                        lambda *a: seen.append(a) or "site")
    monkeypatch.setattr(backend_mod, "importlib",
                        types.SimpleNamespace(util=types.SimpleNamespace(
                            find_spec=lambda name: object())))
    out = make_backend("genesis", 10_000_000, model="cad_backhoe", control_mode="joint",
                       cameras=("ego",), camera_res=(64, 48), camera_hz=10,
                       render_mode="auto", render_quality="fast", lidars=("roof",),
                       lidar_hz=5, lidar_pattern="generic32", lidar_wait=False)
    assert out == "site"
    sensors = seen[-1][-1]
    assert sensors == {"cameras": ("ego",), "camera_res": (64, 48), "camera_hz": 10,
                       "render_quality": "fast", "renderer": "rasterizer",
                       "render_mode": "deferred",
                       "lidars": ("roof",), "lidar_hz": 5, "lidar_pattern": "generic32",
                       "lidar_wait": False, "lidar_fields": "xyzi"}
    make_backend("genesis", 10_000_000, model="cad_dozer", control_mode="joint",
                 cameras=("ego",), render_mode="sync")
    assert seen[-1][-1] == {"cameras": ("ego",), "camera_res": (640, 360), "camera_hz": 20,
                            "render_quality": "fast", "renderer": "rasterizer",
                            "render_mode": "sync"}
    make_backend("genesis", 10_000_000, model="cad_truck", control_mode="joint")
    assert seen[-1][-1] == {}
    assert SITE_RENDER_MODES == {"auto": ("deferred", "split"), "sync": "sync",
                                 "deferred": "deferred", "split": "split"}
    # auto: deferred when frames are waited for (lockstep / direct), split in realtime
    # deferred / split force one
    for mode, wait, want in (("auto", True, "deferred"), ("auto", False, "split"),
                             ("deferred", False, "deferred"), ("split", True, "split"),
                             ("sync", True, "sync")):
        make_backend("genesis", 10_000_000, model="cad_backhoe", control_mode="joint",
                     cameras=("ego",), render_mode=mode, render_wait=wait)
        assert seen[-1][-1]["render_mode"] == want, (mode, wait)
    with pytest.raises(ValueError, match="site machines"):  # the bridge: site machines only
        BridgeConfig(backend="genesis", model="cad_wl", cameras=("ego",), render_mode="deferred")


def test_known_fields_refuses_options_the_config_lacks():
    from dataclasses import dataclass

    @dataclass
    class Old:
        cameras: tuple = ()
    assert _known_fields(Old, {"cameras": ("ego",)}) == {"cameras": ("ego",)}
    with pytest.raises(ValueError, match="lidars"):
        _known_fields(Old, {"lidars": ("roof",)})


def test_mock_factory_forwards_lidars():
    be = make_backend("mock", 10_000_000, lidars=("roof",), lidar_hz=5,
                      lidar_pattern="generic32")
    assert be.lidars == ("roof",) and be.lidar_pattern == "generic32"
    assert make_backend("mock", 10_000_000).lidars == ()


# ------------------------------------------------------------------ ring / time
def test_lidar_fields_constants_match_the_model():
    from coaria.rendering.lidar_model import LIDAR_FIELDS as MODEL_FIELDS
    assert LIDAR_FIELDS == MODEL_FIELDS
    assert LIDAR_LAYOUTS == {"xyzi_f32": (XYZI_FIELDS, XYZI_STEP),
                             "xyzirt_f32": (XYZIRT_FIELDS, XYZIRT_STEP)}
    # Velodyne-style: x y z intensity keep offsets 0 / 4 / 8 / 12; ring uint16 (4) at 16,
    # time float32 (7) at 18, packed step 22
    assert XYZIRT_FIELDS[:4] == XYZI_FIELDS
    assert XYZIRT_FIELDS[4:] == (("ring", 16, 4, 1), ("time", 18, 7, 1)) and XYZIRT_STEP == 22


def test_mock_lidar_xyzirt_cloud_and_bytes_round_trip():
    """Mock with lidar_fields "xyzirt": (M, 6) "xyzirt_f32", the xyzi columns as the default
    cloud, ring = channel index, time = azimuth index / n_azimuth / lidar_hz."""
    kw = {"lidars": ("roof",), "lidar_hz": 10}
    clouds = {}
    for fields in ("xyzi", "xyzirt"):
        be = make_backend("mock", 10_000_000, lidar_fields=fields, **kw)
        assert be.lidar_fields == fields
        be.enable_lidar_drain(4)
        be.connect()
        be.step(10)
        (f, _), = be.drain_lidar()
        assert f.encoding == f"{fields}_f32" and f.payload.shape == f.shape
        assert f.payload.dtype == np.float32 and not f.payload.flags.writeable
        clouds[fields] = f.payload
    c = clouds["xyzirt"]
    assert c.shape == (7 * 1024, 6) and c[:, :4].tobytes() == clouds["xyzi"].tobytes()
    n_az = PRESETS["generic16"].n_azimuth
    k = np.tile(np.arange(n_az), 7)
    assert np.array_equal(c[:, 4], np.repeat(np.arange(7), n_az).astype(np.float32))
    assert np.allclose(c[:, 5], k * (0.1 / n_az)) and c[:, 5].max() < 0.1
    data = pack_xyzirt(c)
    assert len(data) == len(c) * XYZIRT_STEP
    pts, inten, ring, tm = unpack_xyzirt(data, len(c))
    assert np.array_equal(pts, c[:, :3]) and np.array_equal(inten, c[:, 3])
    assert ring.dtype == np.uint16 and np.array_equal(ring, c[:, 4].astype(np.uint16))
    assert tm.dtype == np.float32 and np.array_equal(tm, c[:, 5])
    # the raw bytes: x at 0, ring at 16 (uint16 LE), time at 18 of record 1
    rec1 = data[XYZIRT_STEP:2 * XYZIRT_STEP]
    assert np.frombuffer(rec1[0:4], "<f4")[0] == c[1, 0]
    assert np.frombuffer(rec1[16:18], "<u2")[0] == 0
    assert np.frombuffer(rec1[18:22], "<f4")[0] == c[1, 5]
    assert pack_xyzirt(np.zeros((0, 6), np.float32)) == b""
    with pytest.raises(ValueError, match=r"\(M, 6\)"):
        pack_xyzirt(np.zeros((3, 4), np.float32))
    bad = c.copy()
    bad[0, 4] = 1.5
    with pytest.raises(ValueError, match="ring"):
        pack_xyzirt(bad)
    with pytest.raises(ValueError, match="lidar_fields"):
        MockMachineBackend(lidars=("roof",), lidar_fields="xyzrgb")


def test_factories_forward_lidar_fields(monkeypatch):
    seen = []
    monkeypatch.setattr(backend_mod, "_site_backend", lambda *a: seen.append(a) or "site")
    monkeypatch.setattr(backend_mod, "importlib",
                        types.SimpleNamespace(util=types.SimpleNamespace(
                            find_spec=lambda name: object())))
    make_backend("genesis", 10_000_000, model="cad_backhoe", control_mode="joint",
                 lidars=("roof",), lidar_fields="xyzirt")
    assert seen[-1][-1]["lidar_fields"] == "xyzirt"
    from coaria.backends.genesis_site import SiteConfig
    from coaria.backends.genesis_wl import GenesisWLConfig
    assert GenesisWLConfig().lidar_fields == "xyzi" and SiteConfig().lidar_fields == "xyzi"
    assert _known_fields(GenesisWLConfig, {"lidar_fields": "xyzirt"})


def test_producer_xyzirt_frames():
    """LidarProducer(fields="xyzirt"): "xyzirt_f32" (M, 6) frames, time over 1 / lidar_hz."""
    from coaria.backends.lidar_producer import LIDAR_ENCODINGS, LidarProducer
    from coaria.terrain.heightfield import HeightfieldTerrain
    assert LIDAR_ENCODINGS == {"xyzi": "xyzi_f32", "xyzirt": "xyzirt_f32"}
    t = HeightfieldTerrain(40.0, 40.0, 0.2, (-20.0, -20.0), base_height=0.0)
    out = {}
    for fields in ("xyzi", "xyzirt"):
        lp = LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=5, wait=True,
                           fields=fields)
        lp.enable_drain(4)
        lp.capture(Stamp(200_000_000, ClockDomain.SIM, 0), t, lambda parent: np.eye(4))
        lp.poll()
        (f, _), = lp.drain()
        lp.close()
        assert f.encoding == f"{fields}_f32" and f.payload.shape == f.shape
        out[fields] = f.payload
    assert out["xyzirt"][:, :4].tobytes() == out["xyzi"].tobytes()
    assert out["xyzirt"][:, 5].max() < 0.2 and out["xyzirt"][:, 5].min() >= 0.0
    with pytest.raises(ValueError, match="lidar_fields"):
        LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=5, fields="xyzrgb")


def test_lidar_objects_option_parse_forward_and_refusals(monkeypatch):
    """--lidar-objects: default "off" (the factories forward nothing, the
    configs keep "off"); "scene" / "all" are forwarded to the Genesis backends; unknown values
    and the Mock (no bodies to see) are refused."""
    from coaria.adapters.ros2.backend import LIDAR_OBJECTS
    from coaria.backends.genesis_site import SiteConfig
    from coaria.backends.genesis_wl import GenesisWLConfig
    from coaria.rendering import lidar_objects as lo
    assert LIDAR_OBJECTS == lo.LIDAR_OBJECTS
    assert BridgeConfig(lidars=("roof",)).lidar_objects == "off"
    assert config_from_mapping({"lidars": "roof", "lidar_objects": "all"}).lidar_objects == "all"
    with pytest.raises(ValueError, match="lidar_objects"):
        config_from_mapping({"lidars": "roof", "lidar_objects": "everything"})
    with pytest.raises(ValueError, match="lidar_objects"):
        make_backend("mock", 10_000_000, lidars=("roof",), lidar_objects="all")
    with pytest.raises(ValueError, match="lidar_objects"):
        make_backend("mock", 10_000_000, lidars=("roof",), lidar_objects="x")
    assert GenesisWLConfig().lidar_objects == "off" and SiteConfig().lidar_objects == "off"
    seen = []
    monkeypatch.setattr(backend_mod, "_site_backend", lambda *a: seen.append(a) or "site")
    monkeypatch.setattr(backend_mod, "importlib",
                        types.SimpleNamespace(util=types.SimpleNamespace(
                            find_spec=lambda name: object())))
    make_backend("genesis", 10_000_000, model="cad_backhoe", control_mode="joint",
                 lidars=("roof",))
    assert "lidar_objects" not in seen[-1][-1]  # off: not forwarded (unchanged config)
    make_backend("genesis", 10_000_000, model="cad_backhoe", control_mode="joint",
                 lidars=("roof",), lidar_objects="scene")
    assert seen[-1][-1]["lidar_objects"] == "scene"
    assert _known_fields(GenesisWLConfig, {"lidar_objects": "all"})
