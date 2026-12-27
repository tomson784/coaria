"""Backend LiDAR producers.

Without Genesis: the kinematic site machines (cad_backhoe, cad_dozer, cad_truck) behind
`SiteJointBackend` (scan ticks and stamps, points in the LiDAR frame on the terrain surface,
epochs at reset, lockstep keeps every scan, realtime skips counted, bounded drain), the
configuration checks, the static extrinsics and the MachineIoBackend / ConvertingBackend
pass-throughs. With Genesis (host CPU backend; skipped without it): the cad_wl wheel loader
(physical and kinematic) and the physical cad_backhoe.
"""

import os
import subprocess
import sys
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_site import Pile, SiteSimulator
from coaria.backends.lidar_producer import validate_lidar_config
from coaria.backends.site_joint import JOINT_SITE_MACHINES, SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.core.contracts import ClockDomain
from coaria.core.machine import MachineCommand
from coaria.rendering.lidar_model import mount_T
from coaria.rendering.lidar_worker import LidarWorker
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.lidar_mounts import LIDAR_MOUNTS
from coaria.terrain.raycast import heightfield_surface

MS = 1_000_000  # ns

needs_cad = pytest.mark.skipif(
    not all(CAD_MODELS[m].available() for m in JOINT_SITE_MACHINES),
    reason="assets/models (cad_backhoe, cad_dozer, cad_truck) not present")


def _site(machine, tmp_path, big=False, piles=None, **kw):
    kw = {"grain_pool": 0, "out_dir": str(tmp_path), "lidars": ("roof",), **kw}
    cfg, _ = build_scenario(machine, **{"motion": "kinematic", **kw})
    if big:  # the backhoe scenario (10 m x 10 m) is smaller than the generic16 ground ring
        cfg = replace(cfg, terrain_origin=(-15.0, -15.0), terrain_size=(30.0, 30.0))
    if piles is not None:
        cfg = replace(cfg, piles=piles)
    return SiteJointBackend(SiteSimulator(cfg))


def _cmd(be, values, seq, ttl_ns=10**9):
    st = be.observe().stamp
    return MachineCommand(st, st.ns + ttl_ns, seq, be.schema.id, tuple(float(v) for v in values))


def _on_surface(xyz, sensor_T, terrain, tol=0.02):
    """Points of the LiDAR frame, put into the world, lie on the terrain surface."""
    w = xyz[:, :3].astype(float) @ sensor_T[:3, :3].T + sensor_T[:3, 3]
    z = heightfield_surface(terrain.height, terrain.x0, terrain.y0, terrain.cell,
                            w[:, 0], w[:, 1])
    return float(np.max(np.abs(w[:, 2] - z)))


# ---------------------------------------------------------------- no Genesis
@needs_cad
@pytest.mark.parametrize("machine", ["cad_dozer", "cad_truck"])
def test_site_scans_at_the_lidar_ticks_in_the_sensor_frame(machine, tmp_path):
    be = _site(machine, tmp_path, lidar_wait=True)
    assert "lidar_roof" in be.capabilities.sensors
    be.enable_lidar_drain(16)
    be.connect()  # kinematic, no cameras: no Genesis scene
    assert be.drain_lidar() == []  # no scan at t = 0
    for _ in range(9):
        be.step(1)
    assert be.drain_lidar() == [] and be.lidar_stats()["submitted"] == 0
    be.step(1)  # tick 10: the first scan (10 Hz at 100 Hz), inline: handed over in that tick
    (f, t_cap), = be.drain_lidar()
    assert be.flush_lidar() == 0
    assert (f.name, f.frame_id, f.encoding, f.dtype, f.device) == (
        "lidar_roof", "lidar_roof", "xyzi_f32", "float32", "cpu")
    assert f.stamp.ns == 100 * MS and f.stamp.epoch == 1 and f.stamp.domain is ClockDomain.SIM
    xyzi = f.payload
    assert xyzi.dtype == np.float32 and xyzi.shape == f.shape and xyzi.shape[1] == 4
    assert len(xyzi) > 100 and not xyzi.flags.writeable
    assert isinstance(t_cap, float)
    assert np.all((xyzi[:, 3] >= 0) & (xyzi[:, 3] <= 1))
    m = LIDAR_MOUNTS[machine]["roof"]
    sim = be.sim
    T = sim.frame_T(m.parent) @ mount_T(m)
    assert _on_surface(xyzi, T, sim.terrain) < 0.02
    # flat start: the ground lies about one mount height below the (level) LiDAR
    assert float(np.median(xyzi[:, 2])) == pytest.approx(-m.xyz[2], abs=0.05)
    r = np.linalg.norm(xyzi[:, :3], axis=1)
    assert r.min() >= 0.5 and r.max() <= 100.0


@needs_cad
def test_backhoe_lidar_follows_the_swing(tmp_path):
    be = _site("cad_backhoe", tmp_path, big=True, lidar_wait=True,
               piles=(Pile((9.0, 2.0), 3.0, 2.0, 0.5),))  # a pile in the scan ring
    ext = be.lidar_extrinsics()
    assert ext["roof"]["parent"] == "swing_link"
    assert np.allclose(ext["roof"]["T"], mount_T(LIDAR_MOUNTS["cad_backhoe"]["roof"]))
    be.enable_lidar_drain(16)
    be.connect()
    be.send_command(_cmd(be, (0.5, 0, 0, 0, 0, 0), 0))  # swing
    sim = be.sim
    poses = []
    for _ in range(6):  # lockstep: the scan of tick 10 k is taken at the pose after the step
        be.step(10)
        poses.append(sim.link_T("swing_link") @ ext["roof"]["T"])
    be.flush_lidar()
    frames = be.drain_lidar()
    assert [f.stamp.ns for f, _ in frames] == [k * 100 * MS for k in range(1, 7)]
    assert sim.q["swing_joint"] > 0.25
    for (f, _), T in zip(frames, poses, strict=True):
        assert len(f.payload) > 100
        assert _on_surface(f.payload, T, sim.terrain) < 0.02
    # the pose matters (the pile): the last cloud does not fit the pose of the first scan
    assert _on_surface(frames[-1][0].payload, poses[0], sim.terrain) > 0.1


@needs_cad
def test_backhoe_scenario_grid_is_smaller_than_the_generic16_ring(tmp_path):
    """Known limit: the cad_backhoe scenario (10 m x 10 m around the machine) lies inside the
    generic16 ground ring (-15 deg from 2.34 m: about 8.7 m), so almost every beam leaves the
    grid. generic32 (-22.5 deg) reaches the ground inside it."""
    n = {}
    for pat in ("generic16", "generic32"):
        be = _site("cad_backhoe", tmp_path, lidar_wait=True, lidar_pattern=pat)
        be.enable_lidar_drain(4)
        be.connect()
        be.step(10)
        be.flush_lidar()
        n[pat] = len(be.drain_lidar()[0][0].payload)
        be.disconnect()
    assert n["generic32"] > 1000 and n["generic16"] < n["generic32"]


@needs_cad
def test_reset_starts_a_new_epoch_and_drops_the_old_clouds(tmp_path):
    be = _site("cad_truck", tmp_path, lidar_wait=True)
    be.enable_lidar_drain(16)
    be.connect()
    be.step(25)  # scans at 10 and 20, the second possibly still in flight
    obs = be.reset()
    assert obs.stamp.epoch == 2
    assert be.lidar_reset_dropped == 2  # both not handed over (drain or in flight)
    assert be.flush_lidar() == 0 and be.drain_lidar() == []
    be.step(10)
    be.flush_lidar()
    (f, _), = be.drain_lidar()
    assert f.stamp.ns == 100 * MS and f.stamp.epoch == 2
    # the terrain object was replaced by the reset: the cloud is still on the new surface
    m = LIDAR_MOUNTS["cad_truck"]["roof"]
    assert _on_surface(f.payload, be.sim.frame_T("base") @ mount_T(m), be.sim.terrain) < 0.02


@needs_cad
def test_lockstep_wait_keeps_every_scan_of_a_long_step(tmp_path):
    be = _site("cad_dozer", tmp_path, lidar_wait=True)
    be.enable_lidar_drain(32)
    be.connect()
    be.step(100)
    be.flush_lidar()
    frames = be.drain_lidar()
    assert [f.stamp.ns for f, _ in frames] == [k * 100 * MS for k in range(1, 11)]
    assert be.lidar_skipped == 0 and be.lidar_drain_dropped == 0
    caps = [t for _, t in frames]
    assert caps == sorted(caps)


def _slow_factory(delay, started=None):
    def make(name):
        w = LidarWorker()
        scan = w._scan

        def slow(job):
            if started is not None:
                started.set()
            time.sleep(delay)
            return scan(job)
        w._scan_fn = slow
        return w
    return make


@needs_cad
def test_realtime_skips_lidar_ticks_while_the_worker_is_busy(tmp_path):
    be = _site("cad_dozer", tmp_path, lidar_wait=False)
    be._lidar._factory = _slow_factory(0.5)
    be.enable_lidar_drain(32)
    be.connect()
    t0 = time.perf_counter()
    be.step(50)  # 5 LiDAR ticks while the first scan (0.5 s) is in flight
    elapsed = time.perf_counter() - t0
    st = be.lidar_stats()
    assert st["submitted"] + st["skipped"] == 5
    assert st["skipped"] >= 1 and be.lidar_skipped == st["skipped"]
    assert elapsed < 0.5 or st["submitted"] > 1  # the physics thread did not wait for it
    be.flush_lidar()
    frames = be.drain_lidar()
    assert len(frames) == st["submitted"] and frames[0][0].stamp.ns == 100 * MS


@needs_cad
def test_lockstep_waits_for_a_slow_scan(tmp_path):
    be = _site("cad_dozer", tmp_path, lidar_wait=True)
    be._lidar._factory = _slow_factory(0.05)
    be.enable_lidar_drain(32)
    be.connect()
    be.step(30)
    be.flush_lidar()
    assert [f.stamp.ns for f, _ in be.drain_lidar()] == [100 * MS, 200 * MS, 300 * MS]
    assert be.lidar_skipped == 0


@needs_cad
def test_drain_is_bounded_and_counts_drops(tmp_path):
    be = _site("cad_truck", tmp_path, lidar_wait=True)
    with pytest.raises(ValueError):
        be.enable_lidar_drain(0)
    be.enable_lidar_drain(2)
    be.connect()
    be.step(50)
    be.flush_lidar()
    frames = be.drain_lidar()
    assert [f.stamp.ns for f, _ in frames] == [400 * MS, 500 * MS]
    assert be.lidar_drain_dropped == 3


@needs_cad
def test_disconnect_stops_the_worker_and_reconnect_restarts_it(tmp_path):
    be = _site("cad_truck", tmp_path, lidar_wait=False)  # realtime: a worker thread
    be.enable_lidar_drain(4)
    be.connect()
    be.step(10)
    be.flush_lidar()
    assert len(be.drain_lidar()) == 1
    w = be._lidar._workers["roof"]
    assert w._thread.is_alive() and w._thread.name == "coaria-lidar_roof"
    be.disconnect()
    assert not w._thread.is_alive() and be._lidar._workers == {}
    be.connect()
    be.step(10)
    be.flush_lidar()
    (f, _), = be.drain_lidar()
    assert f.stamp.epoch == 2
    be.disconnect()


@needs_cad
def test_no_lidar_means_no_lidar_hand_over(tmp_path):
    be = _site("cad_truck", tmp_path, lidars=())
    assert be.lidar_extrinsics() == {} and be.drain_lidar() == [] and be.flush_lidar() == 0
    assert be.lidar_skipped == 0
    with pytest.raises(ValueError, match="no LiDAR"):
        be.enable_lidar_drain(4)


@needs_cad
def test_site_lidar_configuration_is_checked(tmp_path):
    with pytest.raises(ValueError, match="no LiDAR mount"):
        _site("cad_truck", tmp_path, lidars=("front",))
    with pytest.raises(ValueError, match="lidar_hz"):
        _site("cad_truck", tmp_path, lidar_hz=7)
    with pytest.raises(ValueError, match="lidar_pattern"):
        _site("cad_truck", tmp_path, lidar_pattern="vlp16")
    with pytest.raises(ValueError, match="repeated"):
        _site("cad_truck", tmp_path, lidars=("roof", "roof"))
    with pytest.raises(ValueError, match="no LiDAR mounts for model"):
        validate_lidar_config("local_test_a", ("roof",), 100, 10)  # private models have none
    ext = _site("cad_dozer", tmp_path).lidar_extrinsics()
    assert ext["roof"]["parent"] == "base_link"


@needs_cad
def test_site_kinematic_lidar_never_imports_genesis(tmp_path):
    code = (
        "import sys\n"
        "from coaria.backends.genesis_site import SiteSimulator\n"
        "from coaria.backends.site_joint import SiteJointBackend\n"
        "from coaria.backends.site_scenarios import build_scenario\n"
        f"cfg, _ = build_scenario('cad_dozer', grain_pool=0, motion='kinematic', out_dir={str(tmp_path)!r},\n"
        "                        lidars=('roof',), lidar_wait=True)\n"
        "be = SiteJointBackend(SiteSimulator(cfg))\n"
        "be.enable_lidar_drain(4)\n"
        "be.connect()\n"
        "be.step(10)\n"
        "assert be.flush_lidar() == 0\n"  # lockstep: scanned inline, already handed over
        "assert len(be.drain_lidar()[0][0].payload) > 100\n"
        "be.disconnect()\n"
        "assert 'genesis' not in sys.modules, 'genesis imported'\n")
    env = {**os.environ, "PYTHONPATH": str(Path(__file__).resolve().parents[1] / "src")}
    r = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True,
                       check=False,
                       timeout=120)
    assert r.returncode == 0, r.stderr


@needs_cad
def test_converting_backend_passes_the_lidar_through(tmp_path):
    from coaria.joint_io import ConvertingBackend, load_converter
    be = _site("cad_backhoe", tmp_path, big=True, lidar_wait=True)
    cb = ConvertingBackend(be, load_converter("sample_skid_drive", be.machine_info()))
    assert cb.lidar_extrinsics().keys() == {"roof"}
    cb.enable_lidar_drain(4)
    cb.connect()
    cb.step(10)
    assert len(cb.drain_lidar()) == 1 and cb.lidar_reset_dropped == 0  # lockstep: inline
    assert cb.flush_lidar() == 0


def test_machine_io_backend_passes_the_lidar_through():
    from coaria.machine_io import MachineIoBackend
    calls = []
    inner = SimpleNamespace(
        enable_lidar_drain=lambda n: calls.append(("enable", n)),
        drain_lidar=lambda: ["cloud"], flush_lidar=lambda: 3,
        lidar_extrinsics=lambda: {"roof": {"parent": "rear_body", "T": np.eye(4)}})
    mio = SimpleNamespace(inner=inner)
    MachineIoBackend.enable_lidar_drain(mio, 8)
    assert calls == [("enable", 8)]
    assert MachineIoBackend.drain_lidar(mio) == ["cloud"]
    assert MachineIoBackend.flush_lidar(mio) == 3
    assert MachineIoBackend.lidar_extrinsics(mio)["roof"]["parent"] == "rear_body"
    bare = SimpleNamespace(inner=SimpleNamespace())
    assert MachineIoBackend.drain_lidar(bare) == []
    assert MachineIoBackend.flush_lidar(bare) == 0
    assert MachineIoBackend.lidar_extrinsics(bare) == {}
    with pytest.raises(ValueError, match="no LiDAR"):
        MachineIoBackend.enable_lidar_drain(bare, 8)


def test_wheel_loader_lidar_config_is_checked_and_extrinsics_need_no_connect(tmp_path):
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    with pytest.raises(ValueError, match="no LiDAR mount"):
        GenesisWheelLoaderBackend(GenesisWLConfig(lidars=("front",), out_dir=str(tmp_path)))
    with pytest.raises(ValueError, match="lidar_hz"):
        GenesisWheelLoaderBackend(GenesisWLConfig(lidars=("roof",), lidar_hz=30,
                                                  out_dir=str(tmp_path)))
    with pytest.raises(ValueError, match="lidar_pattern"):
        GenesisWheelLoaderBackend(GenesisWLConfig(lidars=("roof",), lidar_pattern="x",
                                                  out_dir=str(tmp_path)))
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", lidars=("roof",),
                                                   grain_pool=0, out_dir=str(tmp_path)))
    assert "lidar_roof" in be.capabilities.sensors
    ext = be.lidar_extrinsics()  # before connect: from the URDF
    assert set(ext) == {"roof"} and ext["roof"]["parent"] == "rear_body"
    T = ext["roof"]["T"]
    m = LIDAR_MOUNTS["cad_wl"]["roof"]
    # rear_body = ground under the rear axle; the base link sits on the axle (wheel radius up)
    assert np.allclose(T[:3, :3], np.eye(3))
    assert T[2, 3] == pytest.approx(m.xyz[2] + be.spec.wheel_radius, abs=0.05)
    assert be.drain_lidar() == [] and be.flush_lidar() == 0


# ---------------------------------------------------------------- Genesis (host CPU)
def _genesis():
    return pytest.importorskip("genesis")


@pytest.mark.parametrize("motion", ["dynamic", "kinematic"])
def test_wheel_loader_lidar_on_genesis(motion, tmp_path):
    _genesis()
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.core.contracts import Action
    be = GenesisWheelLoaderBackend(GenesisWLConfig(
        model="cad_wl", motion=motion, lidars=("roof",), lidar_wait=True, grain_pool=0,
        out_dir=str(tmp_path)))
    ext_before = be.lidar_extrinsics()["roof"]["T"]
    be.enable_lidar_drain(8)
    be.connect()
    try:
        assert be.drain_lidar() == []
        st = be.observe().stamp
        be.send_action(Action(st, st.ns + 10**9, 0, 1.0, 0.0, 0.0, 0.0))
        be.step(20)
        be.flush_lidar()
        frames = be.drain_lidar()
        assert [(f.name, f.stamp.ns, f.stamp.epoch) for f, _ in frames] == [
            ("lidar_roof", 100 * MS, 1), ("lidar_roof", 200 * MS, 1)]
        xyzi = frames[-1][0].payload
        assert len(xyzi) > 500
        m = LIDAR_MOUNTS["cad_wl"]["roof"]
        p, R = be.base_pose()
        Tb = np.eye(4)
        Tb[:3, :3], Tb[:3, 3] = R, p
        assert _on_surface(xyzi, Tb @ mount_T(m), be._display_terrain(), tol=0.05) < 0.05
        ext = be.lidar_extrinsics()["roof"]
        assert ext["parent"] == "rear_body"
        # the URDF value before connect (q = 0) and the value at the reset pose: same up to
        # the wheel suspension's static compression (physical; about 7 cm on the earlier generated loader)
        assert np.allclose(ext["T"], ext_before, atol=0.1)
        if motion == "dynamic":  # rear_body (machine I/O taps) @ extrinsic = LiDAR pose
            lk = be.sensor_taps().links["rear_body"]
            x, y, z, w = lk.quat_xyzw
            Rq = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                           [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                           [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            Trb = np.eye(4)
            Trb[:3, :3], Trb[:3, 3] = Rq, lk.pos
            assert np.allclose(Trb @ ext["T"], Tb @ mount_T(m), atol=1e-3)
        be.reset()
        assert be.drain_lidar() == []
        be.step(10)
        be.flush_lidar()
        (f, _), = be.drain_lidar()
        assert f.stamp.epoch == 2 and f.stamp.ns == 100 * MS
    finally:
        be.disconnect()


@needs_cad
def test_physical_backhoe_lidar_on_genesis(tmp_path):
    _genesis()
    be = _site("cad_backhoe", tmp_path, big=True, lidar_wait=True, motion="dynamic")
    be.enable_lidar_drain(8)
    be.connect()
    try:
        be.step(20)
        be.flush_lidar()
        frames = be.drain_lidar()
        assert [f.stamp.ns for f, _ in frames] == [100 * MS, 200 * MS]
        sim = be.sim
        T = sim.link_T("swing_link") @ be.lidar_extrinsics()["roof"]["T"]
        assert len(frames[-1][0].payload) > 500
        assert _on_surface(frames[-1][0].payload, T, sim.terrain, tol=0.05) < 0.05
    finally:
        be.disconnect()


@needs_cad
def test_lockstep_scans_inline_in_the_tick_of_the_scan(tmp_path):
    """Lockstep scans on the physics thread (no worker thread); the cloud of
    a LiDAR tick is in the drain when that step returns, so `flush_lidar()` has nothing left."""
    be = _site("cad_dozer", tmp_path, lidar_wait=True)
    be.enable_lidar_drain(16)
    be.connect()
    for k in range(1, 4):
        be.step(10)
        (f, _), = be.drain_lidar()
        assert (f.stamp.ns, f.stamp.epoch) == (k * 100 * MS, 1)
        assert be.flush_lidar() == 0
    w = be._lidar._workers["roof"]
    assert w.inline and w._thread is None
    st = be.lidar_stats()
    assert st["inline"] == 1 and st["scans"] == st["submitted"] == st["delivered"] == 3
    assert st["scan_ms_mean"] > 0 and st["capture_ms_mean"] >= st["scan_ms_mean"]
    be.disconnect()
    assert be.lidar_stats()["scans"] == 3  # kept after the workers are closed
    rt = _site("cad_dozer", tmp_path, lidar_wait=False)
    assert rt._lidar.inline is False and rt.lidar_stats()["inline"] == 0


@needs_cad
def test_inline_and_threaded_lockstep_give_the_same_clouds(tmp_path):
    """Inline (default lockstep) and the threaded lockstep (worker thread, wait for the previous
    scan) give the same clouds bit for bit, with the same stamps, epochs, order and counters,
    across a swing, a reset and a reconnect."""
    from coaria.backends.lidar_producer import LidarProducer

    def run(inline):
        be = _site("cad_backhoe", tmp_path, big=True, lidar_wait=True,
                   piles=(Pile((9.0, 2.0), 3.0, 2.0, 0.5),))
        lp = be._lidar
        be._lidar = LidarProducer(be.machine, lp.names, physics_hz=be.sim.cfg.physics_hz,
                                  lidar_hz=be.sim.cfg.lidar_hz,
                                  pattern=lp.pattern, wait=True, inline=inline)
        be.enable_lidar_drain(64)
        be.connect()
        be.send_command(_cmd(be, (0.5, 0, 0, 0, 0, 0), 0))  # swing
        out = []
        for k in (7, 13, 30, 5):
            be.step(k)
            be.flush_lidar()
            out += be.drain_lidar()
        be.step(5)  # tick 60: one scan, not taken
        be.reset()
        be.step(20)
        be.flush_lidar()
        out += be.drain_lidar()
        st = be.lidar_stats()
        be.disconnect()
        be.connect()  # reconnect: a fresh worker (inline or threaded) after close()
        be.step(20)
        be.flush_lidar()
        again = be.drain_lidar()
        be.disconnect()
        return out, st, again

    a, sa, a2 = run(True)
    b, sb, b2 = run(False)
    assert len(a2) == 2 and len(a2) == len(b2)
    for (fa, _), (fb, _) in zip(a2, b2, strict=True):
        assert (fa.name, fa.stamp, fa.shape) == (fb.name, fb.stamp, fb.shape)
        assert fa.payload.tobytes() == fb.payload.tobytes()
    assert sa["inline"] == 1 and sb["inline"] == 0
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in a] == (
        [(k * 100 * MS, 1) for k in range(1, 6)] + [(100 * MS, 2), (200 * MS, 2)])
    assert len(a) == len(b)
    for (fa, _), (fb, _) in zip(a, b, strict=True):
        assert (fa.name, fa.stamp, fa.frame_id, fa.shape) == (fb.name, fb.stamp, fb.frame_id,
                                                              fb.shape)
        assert fa.payload.tobytes() == fb.payload.tobytes()
    keys = ("submitted", "skipped", "drain_dropped", "reset_dropped", "captures", "scans")
    assert {k: sa[k] for k in keys} == {k: sb[k] for k in keys}
    assert sa["reset_dropped"] == 1 and sa["submitted"] == 8
    # `delivered` (put into the drain): inline every scan, also the one of tick 60 that the
    # reset then drops from the drain; threaded, that scan is usually still in flight at the
    # reset (dropped there, never delivered): timing-dependent, as before
    assert sa["delivered"] == 8 and sb["delivered"] in (7, 8)


# ---------------------------------------------------------------- objects
def _world(xyz, T):
    return xyz[:, :3].astype(float) @ T[:3, :3].T + T[:3, 3]


def _mesh_ranges(objs, T, w):
    """(N,) range of the first mesh hit along the rays from the sensor origin T to the world
    points w (inf: no mesh), over every mesh instance of the snapshot `objs`."""
    from coaria.rendering.lidar_mesh import intersect_group
    r = np.linalg.norm(w - T[:3, 3], axis=1)
    d = (w - T[:3, 3]) / r[:, None]
    best = np.full(len(w), np.inf)
    for g in objs.meshes:
        best = np.minimum(best, intersect_group(g, T[:3, 3], d, 200.0)[0])
    return best, r


def _labels(dbg):
    """(N,) object name per point of a debug record ("" for terrain / ground plane)."""
    nm = np.array(dbg.object_names + ("",))
    return nm[np.where(dbg.labels >= 0, dbg.labels, len(nm) - 1)].astype(str)


def _first_cloud(be, ticks=10):
    be.enable_lidar_drain(8)
    be.connect()
    be.step(ticks)
    (f, _), = be.drain_lidar()
    return f.payload


@needs_cad
def test_site_lidar_objects_all_sees_the_own_machine(tmp_path):
    """cad_backhoe (kinematic, no Genesis), lidar_objects "all": the scan sees the boom / arm /
    bucket of its own machine as their visual meshes (points on the meshes, above the
    terrain); every point lies on the terrain or on a mesh. "off" and "scene" without a grain
    pool see the terrain only, bit for bit as without the option."""
    kw = {"big": True, "lidar_wait": True}
    off = _first_cloud(_site("cad_backhoe", tmp_path, **kw))
    scene = _first_cloud(_site("cad_backhoe", tmp_path, lidar_objects="scene", **kw))
    assert off.tobytes() == scene.tobytes()
    be = _site("cad_backhoe", tmp_path, lidar_objects="all", **kw)
    be.enable_lidar_debug(8)
    pts = _first_cloud(be)
    (dbg, ) = be.drain_lidar_debug()
    sim = be.sim
    T = sim.frame_T("swing_link") @ mount_T(LIDAR_MOUNTS["cad_backhoe"]["roof"])
    assert np.allclose(T, dbg.sensor_T)
    w = _world(pts, T)
    objs = sim.lidar_objects()
    assert objs.n_boxes == 0 and len(objs.meshes) == 1
    z = heightfield_surface(sim.terrain.height, sim.terrain.x0, sim.terrain.y0,
                            sim.terrain.cell, w[:, 0], w[:, 1])
    on_terrain = np.abs(w[:, 2] - z) < 0.02
    lab = _labels(dbg)
    on_mesh = np.char.startswith(lab, "link:")
    best, r = _mesh_ranges(objs, T, w[on_mesh])
    assert np.allclose(best, r, atol=2e-3)  # each object point lies on a mesh
    assert np.all(on_terrain | on_mesh)
    on_work = np.isin(lab, ["link:boom_link", "link:arm_link", "link:bucket_link"])
    assert on_work.sum() > 50
    assert np.all(w[on_work, 2] - z[on_work] > 0.3)  # seen above the ground
    assert be.lidar_stats()["objects_n"] == objs.n_mesh_instances > 10
    # fewer ground points: the own machine shadows part of the ring
    assert (on_terrain & ~on_mesh).sum() < len(off)


@needs_cad
def test_site_lidar_objects_mode_is_checked(tmp_path):
    with pytest.raises(ValueError, match="lidar_objects"):
        _site("cad_truck", tmp_path, lidar_objects="everything")
    with pytest.raises(ValueError, match="lidar_objects"):
        validate_lidar_config("cad_truck", ("roof",), 100, 10, objects="on")


@needs_cad
def test_site_truck_lidar_objects_sees_its_bed_load(tmp_path):
    """cad_truck "all": the links (their visual meshes, the bed included) are seen from the cab
    roof; the vessel load is part of the snapshot as a frame height field."""
    be = _site("cad_truck", tmp_path, lidar_objects="all", lidar_wait=True)
    be.enable_lidar_drain(8)
    be.enable_lidar_debug(8)
    be.connect()
    sim = be.sim
    objs = sim.lidar_objects()
    assert len(objs.fields) == 1 and objs.n_mesh_instances > 5 and objs.n_boxes == 0
    be.step(10)
    (f, _), = be.drain_lidar()
    (dbg, ) = be.drain_lidar_debug()
    T = sim.frame_T("base") @ mount_T(LIDAR_MOUNTS["cad_truck"]["roof"])
    w = _world(f.payload, T)
    on_mesh = np.char.startswith(_labels(dbg), "link:")
    assert on_mesh.sum() > 100
    best, r = _mesh_ranges(objs, T, w[on_mesh])
    assert np.allclose(best, r, atol=2e-3)


def test_wheel_loader_lidar_objects_config_is_checked(tmp_path):
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    with pytest.raises(ValueError, match="lidar_objects"):
        GenesisWheelLoaderBackend(GenesisWLConfig(lidars=("roof",), lidar_objects="yes",
                                                  out_dir=str(tmp_path)))


def test_producer_snapshots_objects_only_when_a_scan_starts():
    from coaria.backends.lidar_producer import LidarProducer
    from coaria.core.contracts import Stamp
    from coaria.rendering.lidar_objects import boxes
    calls = []

    def snap():
        calls.append(1)
        return boxes([(6.0, 0.0, 1.0)], [(1.0, 20.0, 4.0)])  # a wall ahead of the loader

    terrain = SimpleNamespace(height=np.zeros((100, 100)), x0=-10.0, y0=-10.0, cell=0.2,
                              revision=0)
    lp = LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=10, wait=True,
                       objects="scene")
    lp.enable_drain(4)
    st = Stamp(100 * MS, ClockDomain.SIM, 0)
    assert lp.capture(st, terrain, {"base": np.eye(4)}, objects=snap) == 1
    lp.poll()
    (f, _), = lp.drain()
    assert calls == [1] and lp.stats()["objects_n"] == 1
    assert np.isclose(f.payload[:, 0], 5.5 - LIDAR_MOUNTS["cad_wl"]["roof"].xyz[0],
                      atol=1e-5).sum() > 100  # the wall face at x = 5.5 in the base frame
    lp2 = LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=10, wait=True)
    lp2.enable_drain(4)
    lp2.capture(st, terrain, {"base": np.eye(4)})
    lp2.poll()
    (g, _), = lp2.drain()
    assert not np.isclose(g.payload[:, 0], 5.5 - 0.9, atol=1e-5).any()
    lp.close()
    lp2.close()


@needs_cad
@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_cad_wl_lidar_mesh_mode_sees_bucket_cylinders_and_truck_on_genesis(motion, tmp_path):
    """cad_wl in the truck-loading layout, lidar_objects "all" (meshes):
    the raised bucket, a lift cylinder (no collision geometry) and the parked cad_truck's
    visual mesh ("truck:<link>") are in the debug labels; every object point lies on its mesh;
    the bucket points are in front of the machine and raised, the truck points beside it."""
    _genesis()
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
    from coaria.backends.truck_scenario import truck_loading_config
    from coaria.core.contracts import Action
    from coaria.rendering.lidar_mesh import intersect_group
    cfg, _ = truck_loading_config(model="cad_wl", truck="cad_truck", motion=motion,
                                  lidars=("roof",), lidar_wait=True, grain_pool=0,
                                  lidar_objects="all",
                                  lidar_pattern="generic32", out_dir=str(tmp_path),
                                  cameras=("side",), camera_res=(64, 36), camera_hz=1)
    be = GenesisWheelLoaderBackend(cfg)
    be.enable_lidar_drain(16)
    be.enable_lidar_debug(16)
    be.connect()
    try:
        st = be.observe().stamp
        be.send_action(Action(st, st.ns + 10**10, 0, 0.0, 0.0, 0.6, 0.0))  # raise the boom
        be.step(200)
        be.flush_lidar()
        f = be.drain_lidar()[-1][0]
        d = be.drain_lidar_debug()[-1]
        assert d.stamp_ns == f.stamp.ns
        names = {d.object_names[k] for k in np.unique(d.labels[d.labels >= 0])}
        assert any(n.startswith("truck:") for n in names), names
        assert "link:bucket" in names or "link:boom" in names, names
        T = d.sensor_T
        w = _world(f.payload, T)
        objs = be._lidar_objects()
        assert objs.n_boxes == 0 and len(objs.meshes) == 2  # truck mesh, loader links
        nm = np.array(d.object_names + ("",))
        lab = nm[np.where(d.labels >= 0, d.labels, len(nm) - 1)]
        obj = np.char.startswith(lab.astype(str), "truck:") | np.char.startswith(
            lab.astype(str), "link:")  # mesh hits (the bed load is a height field)
        assert obj.sum() > 100
        r = np.linalg.norm(w[obj] - T[:3, 3], axis=1)
        dirs = (w[obj] - T[:3, 3]) / r[:, None]
        best = np.full(len(r), np.inf)
        for g in objs.meshes:
            best = np.minimum(best, intersect_group(g, T[:3, 3], dirs, 200.0)[0])
        # the snapshot is taken again after the scan, at the same tick (no step between)
        assert np.allclose(best, r, atol=2e-3)
        p = be.base_pose()[0]
        bucket = lab == "link:bucket"
        if bucket.any():
            assert np.all(w[bucket, 0] - p[0] > 1.5) and np.all(w[bucket, 2] > 0.5)
        truck = np.char.startswith(lab.astype(str), "truck:")
        assert truck.sum() > 50 and np.all(w[truck, 1] < -7.0)
        # the link meshes sit on the drawn Genesis links (the posing, not only the re-cast)
        if motion == "kinematic":
            be._pose_display()  # the drawn entity at this tick
        lg = next(m for m in objs.meshes if m.names and m.names[0].startswith("link:"))
        dmax, worst = _mesh_vs_genesis_links(lg, be._lidar_links, be.robot)
        assert dmax < 2e-3, (dmax, worst)
        print(f"cad_wl {motion} mesh: {len(w)} points, objects {sorted(names)}, "
              f"stats {be.lidar_stats()}")
    finally:
        be.disconnect()


def _mesh_vs_genesis_links(g, lm, robot):
    """Largest vertex displacement [m] (and its link) between the LiDAR mesh instances `g`
    (from `LinkMeshes` lm) and the drawn Genesis entity's link frames; links Genesis merged
    away (fixed joints) are reached through their fixed parent chain."""
    from coaria.backends.genesis_wl import _np, _quat_to_R
    have = {lk.name for lk in robot.links}
    worst = (0.0, "")
    b = g.bank
    for m, (name, T) in enumerate(zip(g.names, g.T, strict=True)):
        ln, off = name.split(":", 1)[1], np.eye(4)
        while ln not in have:
            j = lm.joints[lm.parent_joint[ln]]
            assert j["type"] == "fixed", (name, j)
            off, ln = j["T"] @ off, j["parent"]
        lk = robot.get_link(ln)
        G = np.eye(4)
        G[:3, 3] = _np(lk.get_pos()).reshape(-1)[:3]
        G[:3, :3] = _quat_to_R(_np(lk.get_quat()).reshape(-1)[:4])
        G = G @ off
        t0, F = int(b.tri0[m]), b.faces[m]
        v = b.v0[t0:t0 + F]
        d = float(np.linalg.norm((v @ T[:3, :3].T + T[:3, 3]) - (v @ G[:3, :3].T + G[:3, 3]),
                                 axis=1).max())
        worst = max(worst, (d, name))
    return worst


@needs_cad
def test_site_physical_truck_mesh_wheels_follow_the_drawn_suspension(tmp_path):
    """Physical site cad_truck, lidar_objects "all": the LiDAR builds its link meshes from
    the same suspension URDF the renderer draws and takes the simulated wheel spin and
    suspension travel (`cad_truck_wheel_q`), so every mesh vertex sits where the drawn Genesis
    entity puts it (`SceneView.pose_scene`), wheels included."""
    _genesis()
    be = _site("cad_truck", tmp_path, lidar_wait=True, motion="dynamic",
               lidar_objects="all", cameras=("ego",), camera_res=(64, 48), camera_hz=1,
               scenery=False)
    be.connect()
    try:
        be.step(100)
        sim = be.sim
        g = sim.lidar_objects().meshes[0]
        assert any("_susp" in j for j in sim._lidar_meshes.joints)
        view = sim._host._view
        view.pose_scene()  # the drawn entity at this tick
        (_, drawn), = view._robots
        d, name = _mesh_vs_genesis_links(g, sim._lidar_meshes, drawn)
        print(f"physical cad_truck mesh vs drawn links: worst {d:.5f} m ({name})")
        assert d < 2e-3, (d, name)
    finally:
        be.disconnect()


def test_cad_wl_physical_link_meshes_follow_the_genesis_links(tmp_path):
    """Physical cad_wl "all": the link poses the LiDAR meshes use (URDF forward kinematics of
    the Genesis dofs and base pose) equal the Genesis link frames."""
    _genesis()
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig, _np
    from coaria.core.contracts import Action
    be = GenesisWheelLoaderBackend(GenesisWLConfig(
        model="cad_wl", lidars=("roof",), lidar_wait=True, grain_pool=0, lidar_objects="all",
        out_dir=str(tmp_path)))
    be.enable_lidar_drain(8)
    be.connect()
    try:
        st = be.observe().stamp
        be.send_action(Action(st, st.ns + 10**10, 0, 0.5, 0.1, 0.2, 0.1))
        be.step(50)
        lb = be._lidar_links
        p, R = be.base_pose()
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, p
        names, idx = be._lidar_dofs
        q = dict(zip(names, (float(v) for v in _np(be.robot.get_dofs_position(idx))),
                     strict=True))
        poses = lb.link_poses(q, T)
        from coaria.backends.genesis_wl import _quat_to_R
        for name in ("front_frame", "boom", "bucket"):  # cad_wl link names
            lk = be.robot.get_link(name)
            assert np.allclose(poses[name][:3, 3], _np(lk.get_pos()), atol=2e-3), name
            assert np.allclose(poses[name][:3, :3], _quat_to_R(_np(lk.get_quat())),
                               atol=2e-3), name
        be.flush_lidar()
        assert len(be.drain_lidar()) == 5
        assert be.lidar_stats()["objects_n"] == len(lb) + 0
    finally:
        be.disconnect()
