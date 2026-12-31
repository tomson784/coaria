"""Site render_mode "split" (coaria.backends.split_render): vis at the
camera step, draw at the next step, read back at the step before the next camera tick; same
stamps and images as "deferred", handed over 4 steps after the acquisition (20 Hz at 100 Hz)
instead of at the next camera tick (5).

Without Genesis: the scheduling (which step does what) over stand-in stages, flush and reset,
and the config checks. With Genesis (skipped without it): the images and stamps of split equal
those of deferred for the same acquisition ticks (kinematic and physical cad_backhoe, with a
depth camera), a draw does not show changes made to the Genesis scene after the vis step, and
flush / reset in the edge states (camera period of one or two ticks; cad_backhoe, cad_dozer,
cad_truck) with the real draw / read back. With depth cameras the depth half of the read back
comes one step earlier (`deferred_readback.prefetch_depth`): its step,
and flush / reset between the two halves, with the same images as deferred.
"""
import contextlib

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.adapters.ros2.backend import make_backend
from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
from coaria.backends.genesis_site import RENDER_MODES_SITE, SiteConfig, SiteSimulator
from coaria.backends.site_joint import JOINT_SITE_MACHINES, SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.core.machine import MachineCommand
from coaria.robots.cad_models import CAD_MODELS

pytestmark = pytest.mark.skipif(
    not all(CAD_MODELS[m].available() for m in JOINT_SITE_MACHINES),
    reason="assets/models (cad_backhoe, cad_dozer, cad_truck) not present")

MS = 1_000_000


def _cmd(be, values, seq, ttl_ns=10**9):
    st = be.observe().stamp
    return MachineCommand(st, st.ns + ttl_ns, seq, be.schema.id, tuple(float(v) for v in values))


def _backend(tmp_path, machine="cad_backhoe", **kw):
    kw = {"grain_pool": 0, "out_dir": str(tmp_path), **kw}
    cfg, _ = build_scenario(machine, **{"motion": "kinematic", **kw})
    return SiteJointBackend(SiteSimulator(cfg))


# ---------------------------------------------------------------- no Genesis
def _stand_in_stages(sim):
    """Replace the three split stages by recorders (no Genesis); the scene counts as built."""
    log, drawn, ticks = [], [], sim.cameras
    sim._built = True

    def vis(stamp):
        log.append(("vis", sim._tick))
        ticks.synced = stamp

    def draw(stamp):
        # as deferred_readback: a camera is never drawn again before its image was read
        assert not drawn, "drawn again before the previous image was read"
        log.append(("draw", sim._tick, stamp))
        ticks.synced = None
        drawn.append(stamp)

    def readback():
        if not drawn:
            return 0
        log.append(("readback", sim._tick, tuple(drawn)))
        for st in drawn:
            for c in sim.cfg.cameras:
                sim.frames[c] = np.full((2, 3, 3), (st // (10 * MS)) % 256, np.uint8)
                sim.frame_stamps[c] = st
        n = len(drawn) * len(sim.cfg.cameras)
        drawn.clear()
        return n

    ticks.vis, ticks.draw, ticks.readback = vis, draw, readback
    ticks.io.has_pending = lambda: bool(drawn)
    return log


def test_split_schedule_vis_draw_readback_on_separate_steps(tmp_path):
    be = _backend(tmp_path, cameras=("ego", "side"), render_mode="split")
    sim = be.sim
    log = _stand_in_stages(sim)
    be.enable_frame_drain()
    be.reset()  # the reset frame: all three parts at once (acquisition t = 0)
    assert log == [("vis", 0), ("draw", 0, 0), ("readback", 0, (0,))]
    assert [(f.name, f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()] == [
        ("camera_ego", 0, 1), ("camera_side", 0, 1)]
    log.clear()
    got = []
    for _ in range(14):
        be.step(1)
        got.append([f.stamp.ns for f, _ in be.drain_frames()])
    # 20 Hz camera at 100 Hz: vis at tick 5 / 10, draw at 6 / 11, read back at 9 / 14 (the
    # step before the next camera tick)
    assert log == [("vis", 5), ("draw", 6, 50 * MS), ("readback", 9, (50 * MS,)),
                   ("vis", 10), ("draw", 11, 100 * MS), ("readback", 14, (100 * MS,))]
    assert got == [[]] * 8 + [[50 * MS] * 2] + [[]] * 4 + [[100 * MS] * 2]
    # flush at the end of a run: the synced frame is drawn and read back at once
    be.step(1)  # tick 15: vis
    log.clear()
    assert be.flush_render() == 2
    assert log == [("draw", 15, 150 * MS), ("readback", 15, (150 * MS,))]
    assert [f.stamp.ns for f, _ in be.drain_frames()] == [150 * MS] * 2
    assert be.flush_render() == 0
    # flush of a drawn frame not read back yet: read back at once
    be.step(6)  # tick 21: vis at 20, draw at 21
    log.clear()
    assert be.flush_render() == 2
    assert log == [("readback", 21, (200 * MS,))]
    be.drain_frames()
    # a frame synced (not drawn) at the reset is dropped and counted, as a deferred one
    be.step(4)  # tick 25: vis
    assert sim.cameras.synced == 250 * MS
    be.reset()
    assert sim.cameras.synced is None and be.reset_dropped == 2
    assert [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()] == [(0, 2), (0, 2)]


def test_split_schedule_order_when_the_camera_period_is_one_tick(tmp_path):
    """camera_hz = physics_hz: each step reads back (k - 2), draws (k - 1), syncs k, in this
    order (a camera is never drawn again before its previous image was read); 50 Hz: the same
    (read back at the step after the draw)."""
    be = _backend(tmp_path, cameras=("ego",), render_mode="split", camera_hz=100)
    log = _stand_in_stages(be.sim)
    be.reset()
    log.clear()
    be.enable_frame_drain()
    be.reset()
    be.drain_frames()
    log.clear()
    be.step(3)
    assert log == [("vis", 1),
                   ("draw", 2, 10 * MS), ("vis", 2),
                   ("readback", 3, (10 * MS,)), ("draw", 3, 20 * MS), ("vis", 3)]
    # flush (drawn 20 ms not read, 30 ms synced): read back, draw, read back; both frames
    # handed over in order (the older is taken before the newer overwrites it)
    log.clear()
    be.drain_frames()
    assert be.flush_render() == 2
    assert log == [("readback", 3, (20 * MS,)), ("draw", 3, 30 * MS), ("readback", 3, (30 * MS,))]
    assert [f.stamp.ns for f, _ in be.drain_frames()] == [20 * MS, 30 * MS]
    assert be.sim.render_discarded == 0
    # the simulator alone (no take): the older frame is read, overwritten and counted
    be.step(2)  # drawn 40 ms, synced 50 ms
    assert be.sim.flush_render() == 2 and be.sim.render_discarded == 1
    assert be.sim.frame_stamps["ego"] == 50 * MS
    be = _backend(tmp_path, cameras=("ego",), render_mode="split", camera_hz=50)
    log = _stand_in_stages(be.sim)
    be.reset()
    log.clear()
    be.step(5)
    assert log == [("vis", 2), ("draw", 3, 20 * MS), ("readback", 4, (20 * MS,)), ("vis", 4),
                   ("draw", 5, 40 * MS)]


def test_split_depth_prefetch_step(tmp_path):
    """With depth cameras the depth half is read at the step before the read back (20 Hz:
    draw 6, depth 8, colour 9); never when the read back is the step after the draw (50 Hz),
    nor without depth cameras."""
    def run(depth, camera_hz=20, steps=14):
        kw = {"depth_cameras": ("ego",)} if depth else {}
        be = _backend(tmp_path, cameras=("ego",), render_mode="split", camera_hz=camera_hz, **kw)
        log = _stand_in_stages(be.sim)
        be.sim.cameras._prefetch_depth = lambda: log.append(("depth", be.sim._tick)) or 1
        be.reset()
        log.clear()
        be.step(steps)
        return log
    assert run(True) == [("vis", 5), ("draw", 6, 50 * MS), ("depth", 8),
                         ("readback", 9, (50 * MS,)), ("vis", 10), ("draw", 11, 100 * MS),
                         ("depth", 13), ("readback", 14, (100 * MS,))]
    assert not any(e[0] == "depth" for e in run(False))
    assert not any(e[0] == "depth" for e in run(True, camera_hz=50, steps=6))


def test_split_config_checks(tmp_path):
    assert RENDER_MODES_SITE == ("sync", "deferred", "split")
    with pytest.raises(ValueError, match="render_mode must be one of"):
        _backend(tmp_path, cameras=("ego",), render_mode="later")
    with pytest.raises(ValueError, match="offscreen"):
        SiteSimulator(SiteConfig(machine="cad_backhoe", cameras=("ego",), render_mode="split",
                                 show_viewer=True, grain_pool=0, out_dir=str(tmp_path),
                                 motion="kinematic"))
    kw = {"backend": "genesis", "joint_converter": "sample_skid_drive"}
    c = BridgeConfig(model="cad_backhoe", cameras=("ego",), render_mode="split", **kw)
    assert c.render_mode == "split"  # realtime: forced split (also what async picks in realtime)
    assert BridgeConfig(mode=BridgeMode.LOCKSTEP, model="cad_backhoe", cameras=("ego",),
                        render_mode="split", **kw).render_mode == "split"
    with pytest.raises(ValueError, match="site machines"):
        BridgeConfig(backend="genesis", model="cad_wl", cameras=("ego",), render_mode="split")
    from importlib.util import find_spec
    if find_spec("genesis") is not None:  # without Genesis make_backend stops before this check
        with pytest.raises(ValueError, match="site machines"):
            make_backend("genesis", 10_000_000, model="cad_wl", cameras=("ego",),
                         render_mode="split")


# ---------------------------------------------------------------- Genesis
def _genesis():
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")


def _frames(tmp_path, mode, motion="kinematic", steps=31, **kw):
    """{(name, stamp ns): payload} of every frame handed over (incl. the flush), the step at
    which each was handed over, and the final joint positions."""
    kw = {"cameras": ("ego", "side"), "camera_res": (160, 96), "scenery": False,
          "render_mode": mode, **kw}
    be = _backend(tmp_path, motion=motion, **kw)
    be.enable_frame_drain()
    be.connect()
    got, when = {}, {}
    n_in = len(be.schema.inputs)
    try:
        be.send_command(_cmd(be, (0.3, 0.2) + (0,) * (n_in - 2), 0))
        for i in range(steps):
            be.step(1)
            for f, _ in be.drain_frames():
                got[(f.name, f.stamp.ns)] = f.payload
                when[(f.name, f.stamp.ns)] = i + 1
        be.flush_render()
        for f, _ in be.drain_frames():
            got[(f.name, f.stamp.ns)] = f.payload
            when[(f.name, f.stamp.ns)] = None
        q = dict(be.sim.q)
    finally:
        be.disconnect()
    return got, when, q


@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_split_images_equal_deferred(tmp_path, motion):
    _genesis()
    D, dw, qd = _frames(tmp_path / "d", "deferred", motion)
    S, sw, qs = _frames(tmp_path / "s", "split", motion)
    assert set(S) == set(D)  # the same acquisition stamps (0, 50, ..., 300 ms)
    assert sorted({st for _, st in S}) == [50 * MS * k for k in range(7)]
    for key in D:
        assert D[key].shape == S[key].shape == (96, 160, 3)
        assert np.array_equal(D[key], S[key]), key  # bit-identical
    assert qs == qd  # rendering does not touch the physics
    # handed over 4 steps after the acquisition (deferred: at the next camera tick, 5)
    for (_, st), i in sw.items():
        k = st // (10 * MS)
        if 0 < k < 30:
            assert i == k + 4 and dw[(_, st)] == k + 5
    # the images move (the machine swings): the test can see a stale draw
    assert not np.array_equal(S[("camera_ego", 0)], S[("camera_ego", 300 * MS)])


def test_split_depth_equals_deferred(tmp_path):
    _genesis()

    def run(mode):
        be = _backend(tmp_path / mode, cameras=("ego",), depth_cameras=("ego",),
                      camera_res=(160, 96), scenery=False, render_mode=mode)
        be.enable_frame_drain()
        be.connect()
        out = {}
        try:
            be.send_command(_cmd(be, (0.3,) + (0,) * (len(be.schema.inputs) - 1), 0))
            be.step(12)
            be.flush_render()
            for f, _ in be.drain_frames():
                out[(f.name, f.encoding, f.stamp.ns)] = f.payload
        finally:
            be.disconnect()
        return out

    D, S = run("deferred"), run("split")
    assert set(D) == set(S)
    assert {e for _, e, _ in S} == {"rgb8", "32FC1"} and len(S) == 2 * 3  # t = 0, 50, 100 ms
    for key in D:
        assert np.array_equal(D[key], S[key]), key


def test_split_depth_prefetch_flush_and_reset(tmp_path):
    """The depth half read at its own step (tick 8 for the frame drawn at 6): the images equal
    a read of both halves at once (deferred) also when flushed right after the depth half; a
    reset between the halves drops the frame and the kept depth."""
    _genesis()
    from coaria.backends import deferred_readback

    def run(mode, stop):
        be = _backend(tmp_path / f"{mode}{stop}", cameras=("ego",), depth_cameras=("ego",),
                      camera_res=(160, 96), scenery=False, render_mode=mode)
        be.enable_frame_drain()
        be.connect()
        be.drain_frames()
        try:
            be.send_command(_cmd(be, (0.3,) + (0,) * (len(be.schema.inputs) - 1), 0))
            n = []
            orig = be.sim.cameras.io.prefetch_depth
            be.sim.cameras.io.prefetch_depth = lambda pipe: n.append(be.sim._tick) or orig(pipe)
            be.step(stop)
            if mode == "split":
                assert n == [8]
                cam = be.sim.cams["ego"]
                r = cam._rasterizer._camera_targets[cam.uid]
                assert r._coaria_depth is not None  # kept until the colour read
            be.flush_render()
            out = {(f.name, f.encoding, f.stamp.ns): f.payload for f, _ in be.drain_frames()}
            if mode == "split":
                assert r._coaria_depth is None
                be.step(5)  # vis 10, drawn at 11, depth at 13 (the colour read at 14)
                assert n == [8, 13] and r._coaria_depth is not None
                be.reset()
                assert r._coaria_depth is None and not deferred_readback.pending(cam)
                assert be.reset_dropped == 1
            return out
        finally:
            be.disconnect()

    D, S = run("deferred", 8), run("split", 8)
    assert set(D) == set(S) == {("camera_ego", "rgb8", 50 * MS), ("camera_ego", "32FC1", 50 * MS)}
    for key in D:
        assert np.array_equal(D[key], S[key]), key


def test_split_draw_ignores_scene_changes_after_vis(tmp_path, monkeypatch):
    """Between vis (step k) and draw (step k + 1) the machine is moved in the Genesis scene
    and the scene is stepped (the step counter moves, as physics does): the draw still shows
    the state of step k. Without the freeze the same draw shows the change (sensitivity)."""
    _genesis()
    from coaria.backends import split_render

    def frame(freeze: bool):
        be = _backend(tmp_path / str(freeze), cameras=("ego", "side"), camera_res=(160, 96),
                      scenery=False, render_mode="split")
        be.connect()
        sim = be.sim
        try:
            sim.step(5)  # tick 5: vis
            assert sim.cameras.synced == 50 * MS
            (_, drawn), = sim._host._view._robots
            joints = [j for j in drawn.joints if j.n_dofs]
            vals = np.array([0.8 if "swing" in j.name or "boom" in j.name else 0.0
                             for j in joints])
            drawn.set_dofs_position(vals, [j.dofs_idx_local[0] for j in joints])
            sim.scene.step()
            if not freeze:
                monkeypatch.setattr(split_render, "frozen", contextlib.nullcontext)
            sim.cameras.draw(sim.cameras.synced)
            monkeypatch.undo()
            sim.cameras.readback()
            return sim.frame_stamps["side"], sim.frames["side"].copy()
        finally:
            be.disconnect()

    ref = _backend(tmp_path / "ref", cameras=("ego", "side"), camera_res=(160, 96),
                   scenery=False, render_mode="deferred")
    ref.connect()
    try:
        ref.sim.step(5)
        ref.sim.flush_render()
        want = ref.sim.frames["side"].copy()
    finally:
        ref.disconnect()
    st, img = frame(True)
    assert st == 50 * MS and np.array_equal(img, want)
    _, moved = frame(False)
    assert not np.array_equal(moved, want)


@pytest.mark.parametrize("machine,camera_hz", [("cad_backhoe", 100), ("cad_dozer", 100),
                                               ("cad_truck", 50)])
def test_split_flush_and_reset_in_the_edge_states(tmp_path, machine, camera_hz):
    """Real draw / read back (deferred_readback's guard against drawing twice): flush while a
    frame is drawn but not read and another synced (camera period of one tick), then reset while a
    frame is synced but not drawn, then a lockstep-style flush before the reset. The frames come
    back in acquisition order, none lost; the reset drops and counts the one before it."""
    _genesis()
    be = _backend(tmp_path, machine, cameras=("ego",), camera_res=(160, 96), scenery=False,
                  render_mode="split", camera_hz=camera_hz)
    be.enable_frame_drain()
    be.connect()
    every = 100 // camera_hz
    try:
        assert [f.stamp.ns for f, _ in be.drain_frames()] == [0]
        be.step(3 * every)
        got = [f.stamp.ns for f, _ in be.drain_frames()]
        if every == 1:  # drawn 20 ms (not read), synced 30 ms
            assert got == [10 * MS] and be.sim.cameras.io.has_pending()
            assert be.sim.cameras.synced == 30 * MS
        assert be.flush_render() >= 1  # no RuntimeError (drawn again before read)
        got += [f.stamp.ns for f, _ in be.drain_frames()]
        assert got == [10 * MS * every * k for k in range(1, 4)]
        assert be.flush_render() == 0
        be.step(every)  # synced, not drawn
        assert be.sim.cameras.synced is not None
        be.reset()
        assert be.reset_dropped == 1 and be.sim.cameras.synced is None
        assert [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()] == [(0, 2)]
        be.step(2 * every)
        be.flush_render()  # the bridge in lockstep: flush and take, then reset
        got = [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()]
        assert got == [(10 * MS * every, 2), (20 * MS * every, 2)]
        be.reset()
        assert [(f.stamp.ns, f.stamp.epoch) for f, _ in be.drain_frames()] == [(0, 3)]
        assert be.reset_dropped == 1 and be.sim.render_discarded == 1
    finally:
        be.disconnect()
