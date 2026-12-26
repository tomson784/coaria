"""Site-machine cameras, reset hygiene, connect-time build and joint_state.

Without Genesis: `joint_state`, the static camera descriptions, the frame hand-over logic of
`SiteJointBackend` over a stand-in renderer, and a kinematic machine without cameras that never
imports Genesis. With Genesis (host CPU backend; skipped without it): the kinematic cad_backhoe
with cameras (sync and deferred: new frames only, copies, acquisition stamps, one render late,
reset into a new epoch, connect builds the scene) and the physical cad_dozer with its ego camera.
"""

import os
import subprocess
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.site_joint import JOINT_SITE_MACHINES, SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.core.contracts import ClockDomain
from coaria.core.machine import MachineCommand
from coaria.joint_io import ConvertingBackend, load_converter
from coaria.rendering.ego_camera import ego_pose, optical_T
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.camera_mounts import EGO_MOUNTS

pytestmark = pytest.mark.skipif(
    not all(CAD_MODELS[m].available() for m in JOINT_SITE_MACHINES),
    reason="assets/models (cad_backhoe, cad_dozer, cad_truck) not present")

MS = 1_000_000  # ns


def _cmd(be, values, seq, ttl_ns=10**9, schema=None):
    st = be.observe().stamp
    S = schema or be.schema
    return MachineCommand(st, st.ns + ttl_ns, seq, S.id, tuple(float(v) for v in values))


def _backend(machine, tmp_path, **kw):
    kw = {"grain_pool": 0, "out_dir": str(tmp_path), **kw}
    cfg, _ = build_scenario(machine, **{"motion": "kinematic", **kw})
    return SiteJointBackend(SiteSimulator(cfg))


# ---------------------------------------------------------------- no Genesis
def test_joint_state_reports_the_work_joints(tmp_path):
    be = _backend("cad_backhoe", tmp_path)
    be.reset()
    be.send_command(_cmd(be, (0, 0.2, 0, 0, 0, 0), 0))
    obs = be.step(20)
    names, pos, vel = be.joint_state(obs)
    assert names == ("swing_joint", "boom_joint", "arm_joint", "bucket_joint")
    assert pos == tuple(be.sim.q[j] for j in names)
    assert vel[1] == pytest.approx(0.2) and vel[0] == vel[2] == vel[3] == 0.0
    # through a converter: the feedback values are still the backend's outputs
    conv = load_converter("sample_skid_drive", be.machine_info())
    cb = ConvertingBackend(be, conv)
    assert cb.joint_state(cb.observe()) == be.joint_state(be.observe())
    truck = _backend("cad_truck", tmp_path)
    assert truck.joint_state(truck.reset())[0] == ("bed_joint",)


def test_camera_descriptions_without_rendering(tmp_path):
    be = _backend("cad_backhoe", tmp_path, cameras=("ego", "side"), camera_res=(160, 96))
    intr = be.camera_intrinsics()
    assert set(intr) == {"ego", "side"}
    ego = intr["ego"]
    assert ego["res"] == (160, 96) and ego["frame_id"] == "camera_ego_optical"
    assert ego["vfov_deg"] == EGO_MOUNTS["cad_backhoe"].vfov_deg
    K = ego["K"]
    assert K.shape == (3, 3) and K[0, 2] == 80 and K[1, 2] == 48
    assert K[1, 1] == pytest.approx(48 / np.tan(np.radians(ego["vfov_deg"]) / 2))
    ext = be.camera_extrinsics()
    assert set(ext) == {"ego"}  # the fixed "side" preset has no body mount
    assert ext["ego"]["parent"] == "swing_link"
    T = ext["ego"]["T"]
    assert np.allclose(T, optical_T(EGO_MOUNTS["cad_backhoe"]))
    sim = be.sim
    pos, _, _ = ego_pose(sim.link_T("swing_link"), sim.ego)
    assert np.allclose((sim.link_T("swing_link") @ T)[:3, 3], pos)
    dozer = _backend("cad_dozer", tmp_path, cameras=("ego",))
    assert dozer.camera_extrinsics()["ego"]["parent"] == "base_link"
    assert _backend("cad_truck", tmp_path, cameras=("side",)).camera_extrinsics() == {}
    rnd = _backend("cad_truck", tmp_path, cameras=("side",), render_randomize=True)
    with pytest.raises(ValueError, match="render_randomize"):
        rnd.camera_intrinsics()
    # fail closed: presets that distort the image have no pinhole CameraInfo
    for r in ("rasterizer", "raytracer"):
        warped = _backend("cad_truck", tmp_path, cameras=("side",), renderer=r,
                          render_quality="camera")
        with pytest.raises(ValueError, match="lens distortion"):
            warped.camera_intrinsics()
    bal = _backend("cad_truck", tmp_path, cameras=("side",), render_quality="balanced")
    assert set(bal.camera_intrinsics()) == {"side"}


def _stand_in_renderer(sim):
    """Replace the Genesis render by images that encode their tick (sync semantics)."""
    def render():
        st = sim._tick * (10**9 // sim.cfg.physics_hz)
        for k, c in enumerate(sim.cfg.cameras):
            sim.frames[c] = np.full((4, 6, 3), (sim._tick + k) % 256, np.uint8)
            sim.frame_stamps[c] = st
    sim._render = render


def test_drain_logic_with_a_stand_in_renderer(tmp_path):
    be = _backend("cad_backhoe", tmp_path, cameras=("ego", "side"))
    sim = be.sim
    _stand_in_renderer(sim)
    with pytest.raises(ValueError):
        be.enable_frame_drain(0)
    be.enable_frame_drain(maxlen=5)
    be.reset()  # (no connect: it would build the Genesis scene) renders the reset frame
    d = be.drain_frames()
    assert [(f.name, f.stamp.ns, f.stamp.epoch) for f, _ in d] == [("camera_ego", 0, 1),
                                                                    ("camera_side", 0, 1)]
    f = d[0][0]
    assert f.frame_id == "camera_ego_optical" and f.encoding == "rgb8"
    assert f.stamp.domain is ClockDomain.SIM and f.shape == (4, 6, 3) and f.dtype == "uint8"
    assert not np.shares_memory(f.payload, sim.frames["ego"])  # a copy
    assert all(isinstance(t, float) for _, t in d)
    for _ in range(4):  # 20 Hz camera at 100 Hz: nothing new before tick 5
        be.step(1)
        assert be.drain_frames() == []
    be.step(1)
    d = be.drain_frames()
    assert [f.stamp.ns for f, _ in d] == [50 * MS, 50 * MS]
    assert int(d[0][0].payload[0, 0, 0]) == 5
    obs = be.step(10)  # two camera ticks in one step: both kept, in acquisition order
    d = be.drain_frames()
    assert [(f.name, f.stamp.ns) for f, _ in d] == [
        ("camera_ego", 100 * MS), ("camera_side", 100 * MS),
        ("camera_ego", 150 * MS), ("camera_side", 150 * MS)]
    assert {s.name: s.stamp.ns for s in obs.sensors} == {"camera_ego": 150 * MS,
                                                         "camera_side": 150 * MS}
    assert be.drain_dropped == 0
    be.step(15)  # 6 frames into a drain of 5: the oldest dropped and counted
    d = be.drain_frames()
    assert len(d) == 5 and be.drain_dropped == 1
    assert d[0][0].stamp.ns == 200 * MS and d[0][0].name == "camera_side"
    assert be.flush_render() == 0  # sync (and the scene is not built)
    be.step(5)  # 2 frames not drained before the reset: dropped and counted
    obs = be.reset()
    assert be.reset_dropped == 2
    d = be.drain_frames()
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in d] == [(0, 2), (0, 2)]
    assert {(s.stamp.ns, s.stamp.epoch) for s in obs.sensors} == {(0, 2)}


def test_reset_clears_the_simulator_frames(tmp_path):
    be = _backend("cad_dozer", tmp_path, cameras=("ego",))
    sim = be.sim
    _stand_in_renderer(sim)
    sim.step(7)
    assert sim.frame_stamps == {"ego": 70 * MS}
    sim.reset()
    assert sim.frames == {} and sim.frame_stamps == {}


def test_kinematic_without_cameras_never_imports_genesis(tmp_path):
    code = (
        "import sys\n"
        "from coaria.backends.genesis_site import SiteSimulator\n"
        "from coaria.backends.site_joint import SiteJointBackend\n"
        "from coaria.backends.site_scenarios import build_scenario\n"
        f"cfg, _ = build_scenario('cad_backhoe', grain_pool=0, motion='kinematic', out_dir={str(tmp_path)!r})\n"
        "be = SiteJointBackend(SiteSimulator(cfg))\n"
        "assert not be.sim.needs_scene\n"
        "be.enable_frame_drain()\n"
        "be.connect()\n"
        "be.step(10)\n"
        "assert be.drain_frames() == [] and be.flush_render() == 0\n"
        "assert not be.sim._built and 'genesis' not in sys.modules\n")
    src = str(Path(__file__).resolve().parents[1] / "src")
    env = {**os.environ, "PYTHONPATH": src}
    r = subprocess.run([sys.executable, "-c", code], check=False, env=env, capture_output=True,
                       text=True, timeout=300)
    assert r.returncode == 0, r.stderr


# ---------------------------------------------------------------- Genesis (CPU)
def _genesis():
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")


def _cam_backend(tmp_path, mode, machine="cad_backhoe", **kw):
    kw = {"cameras": ("ego", "side"), "camera_res": (160, 96), "scenery": False,
          "render_mode": mode, **kw}
    return _backend(machine, tmp_path, **kw)


def _run(be, swing_rate=0.3, steps=(1, 1, 1, 1, 1, 5, 5)):
    """connect, then the step sizes; the drained frames after the reset and after each step."""
    be.enable_frame_drain()
    assert not be.sim._built
    be.connect()
    assert be.sim._built  # connect built the scene (cameras configured)
    out = [be.drain_frames()]
    be.send_command(_cmd(be, (swing_rate,) + (0,) * (len(be.schema.inputs) - 1), 0))
    for n in steps:
        be.step(n)
        out.append(be.drain_frames())
    return out


def test_kinematic_cameras_sync(tmp_path):
    _genesis()
    be = _cam_backend(tmp_path, "sync")
    out = _run(be)
    sim = be.sim
    stamps = [[(f.name, f.stamp.ns, f.stamp.epoch) for f, _ in d] for d in out]
    assert stamps[0] == [("camera_ego", 0, 1), ("camera_side", 0, 1)]
    assert stamps[1:5] == [[]] * 4  # ticks 1..4: no camera tick
    assert stamps[5] == [("camera_ego", 50 * MS, 1), ("camera_side", 50 * MS, 1)]
    assert stamps[6] == [("camera_ego", 100 * MS, 1), ("camera_side", 100 * MS, 1)]
    assert stamps[7] == [("camera_ego", 150 * MS, 1), ("camera_side", 150 * MS, 1)]
    f0 = out[0][0][0]  # ego at t = 0 (on swing_link: its view turns with the swing)
    assert f0.shape == (96, 160, 3) and f0.payload.dtype == np.uint8
    # copies: later renders (the machine swings) do not change what was handed over
    kept = f0.payload.copy()
    assert not np.array_equal(kept, sim.frames["ego"])
    assert np.array_equal(f0.payload, kept)
    last = out[7][0][0]
    assert np.array_equal(last.payload, sim.frames["ego"])
    assert not np.shares_memory(last.payload, sim.frames["ego"])
    assert be.flush_render() == 0
    # reset: nothing of epoch 1 remains, the reset frame carries epoch 2 at t = 0
    be.step(3)
    obs = be.reset()
    assert sim.frame_stamps == {"ego": 0, "side": 0}
    assert {(s.stamp.ns, s.stamp.epoch) for s in obs.sensors} == {(0, 2)}
    d = be.drain_frames()
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in d] == [(0, 2), (0, 2)]
    obs = be.step(5)
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()] == [(50 * MS, 2)] * 2
    names, pos, _ = be.joint_state(obs)
    assert names[0] == "swing_joint" and pos[0] == pytest.approx(sim.q["swing_joint"])


def test_kinematic_cameras_deferred_one_render_late(tmp_path):
    _genesis()
    sync = _run(_cam_backend(tmp_path / "s", "sync"))
    be = _cam_backend(tmp_path / "d", "deferred")
    out = _run(be)
    st = [[f.stamp.ns for f, _ in d] for d in out]
    assert st[0] == [0, 0]  # the first frame of a camera is read at once
    assert st[1:6] == [[]] * 5  # tick 5 rendered, read back at the next camera tick
    assert st[6] == [50 * MS] * 2 and st[7] == [100 * MS] * 2
    for i, j in ((0, 0), (5, 6), (6, 7)):  # the same images as sync, one render late
        for fs, fd in zip(sync[i], out[j], strict=True):
            assert fs[0].name == fd[0].name and fs[0].stamp == fd[0].stamp
            assert np.array_equal(fs[0].payload, fd[0].payload)
    assert be.flush_render() == 2  # the tick-15 images still pending
    d = be.drain_frames()
    assert [f.stamp.ns for f, _ in d] == [150 * MS] * 2
    for fs, fd in zip(sync[7], d, strict=True):
        assert np.array_equal(fs[0].payload, fd[0].payload)
    assert be.flush_render() == 0
    # a pending image is dropped by the reset and counted; the new epoch starts at t = 0
    be.step(5)
    assert be.drain_frames() == []
    obs = be.reset()
    assert be.reset_dropped == 2
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()] == [(0, 2), (0, 2)]
    assert {(s.stamp.ns, s.stamp.epoch) for s in obs.sensors} == {(0, 2)}
    be.step(10)
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()] == [(50 * MS, 2)] * 2


def test_physical_dozer_ego_camera(tmp_path):
    _genesis()
    be = _backend("cad_dozer", tmp_path, motion="dynamic", cameras=("ego",),
                  camera_res=(160, 96), scenery=False)
    be.enable_frame_drain()
    be.connect()
    assert be.sim._built
    d = be.drain_frames()
    assert [(f.name, f.stamp.ns, f.stamp.epoch) for f, _ in d] == [("camera_ego", 0, 1)]
    assert be.camera_extrinsics()["ego"]["parent"] == "base_link"
    be.send_command(_cmd(be, (0.1, 0, 0, 0), 0))
    obs = be.step(10)
    assert [f.stamp.ns for f, _ in be.drain_frames()] == [50 * MS, 100 * MS]
    names, pos, vel = be.joint_state(obs)
    assert names == ("blade_lift_joint", "blade_tilt_joint")
    assert pos[0] == pytest.approx(be.sim.q["blade_lift_joint"])
    assert np.isfinite(vel).all()
    obs = be.reset()
    assert obs.stamp.epoch == 2 and obs.stamp.ns == 0
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()] == [(0, 2)]


def test_physical_without_cameras_builds_at_connect(tmp_path):
    _genesis()
    be = _backend("cad_truck", tmp_path, motion="dynamic")
    assert be.sim.needs_scene and not be.sim._built
    be.connect()
    assert be.sim._built
    assert be.camera_intrinsics() == {} and be.camera_extrinsics() == {}
    assert be.flush_render() == 0 and be.drain_frames() == []
    obs = be.step(2)
    assert obs.stamp.ns == 20 * MS
