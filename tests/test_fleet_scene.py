"""The scene of the loading demo (`fleet_scene.FleetScene`) behind `FleetSimulator`."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_fleet import (
    POOL_OWNERS,
    FleetConfig,
    FleetSimulator,
    needs_own_scene,
)
from coaria.backends.machine_scene import MachineScene
from coaria.robots.cad_models import CAD_MODELS

MACHINES = ("cad_backhoe", "cad_wl", "cad_truck")
pytestmark = pytest.mark.skipif(not all(CAD_MODELS[m].available() for m in MACHINES),
                                reason="assets/models not present")


def _sim(tmp_path, monkeypatch=None, **kw):
    if monkeypatch is not None:  # without the bodies
        monkeypatch.setattr(FleetSimulator, "_build", lambda self: None)
    return FleetSimulator(FleetConfig(out_dir=str(tmp_path), **{"scenery": False, **kw}))


def test_what_needs_a_scene_of_its_own():
    assert not needs_own_scene(FleetConfig())
    assert not needs_own_scene(FleetConfig(cameras=("overview",), render_quality="balanced"))
    for kw in ({"renderer": "nyx"}, {"renderer": "raytracer"}, {"granular": object()}):
        assert needs_own_scene(FleetConfig(**kw))


@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_four_machines_of_one_scene(monkeypatch, tmp_path, motion):
    sim = _sim(tmp_path, monkeypatch, motion=motion, grain_pool=0)
    w = sim._world
    assert isinstance(w, MachineScene)
    assert list(w.machines) == ["excavator", "loader", "truck_a", "truck_b"]
    assert [list(w.machines)[o] for o in POOL_OWNERS.values()] == list(POOL_OWNERS)
    assert [m.motion for m in w.machines.values()] == [motion] * 2 + ["dynamic"] * 2
    assert sim.exc is w.machines["excavator"].unit and sim.loader is w.machines["loader"].unit
    assert sim.exc_slot is w.machines["excavator"].slot
    assert sim.loader.slot is w.machines["loader"].slot
    for tr in sim.trucks:
        r = sim.routes[tr.name]
        T = tr.T
        assert (T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0])) == pytest.approx(r.start())
        assert tr.load is w.machines[tr.name].bed.load and tr.entity is None


def test_volumes_that_miss_a_truck(monkeypatch, tmp_path):
    """What falls over a board is counted by truck; a reset clears it."""
    sim = _sim(tmp_path, monkeypatch, motion="kinematic", grain_pool=0)
    assert sim.stats == {}
    b = sim.trucks[1]
    v0 = sim.total_volume()
    b.load.add(np.zeros(2), 9.0)
    for _ in range(40):
        b.bed.tick(sim.dt, sim.terrain)
    lost = sim.stats["rim_overflow_truck_b"]
    assert lost > 0.0 and sim.stats == {"rim_overflow": lost, "rim_overflow_truck_b": lost}
    assert sim.total_volume() == pytest.approx(v0 + 9.0) and b.load.volume < 9.0
    sim.reset()
    assert sim.stats == {} and sim.total_volume() == pytest.approx(v0)


def test_bad_options_are_refused_before_a_scene(tmp_path):
    for kw, msg in (({"render_mode": "split"}, "render_mode must be"),
                    ({"cameras": ("side",)}, "unknown cameras"), ({"policy": "x"}, "policy must"),
                    ({"physics_hz": 90}, "multiple of 20"),
                    ({"grain_cohesion": -1.0}, "grain_cohesion")):
        with pytest.raises(ValueError, match=msg):
            _sim(tmp_path, **kw)


# ---------------------------------------------------------------- Genesis (host CPU)
def _state(sim):
    return [sim.t, sim.total_volume(), sim.exc.base_T(), sim.loader.base_T(),
            *(tr.T for tr in sim.trucks)]


def test_grains_follow_a_changed_configuration(monkeypatch, tmp_path):
    sim = _sim(tmp_path, monkeypatch, motion="kinematic", grain_pool=20)
    sim.cfg.grain_spawn_rate = 0.0
    sim.reset()
    assert sim._world._grains.cfg.grain_spawn_rate == 0.0


@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_a_second_episode_repeats_the_first(tmp_path, motion):
    pytest.importorskip("genesis")
    sim = _sim(tmp_path, motion=motion, scenery=True)
    assert sim.n_grains == 60 and set(sim.proxies) == \
        ({"excavator"} if motion == "dynamic" else {"excavator", "loader"})
    runs = []
    for ep in range(2):
        if ep:
            sim.reset()
        assert sim.t == 0.0 and sim.events == []
        for _ in range(40):
            sim.step()
        runs.append(_state(sim))
    for a, b in zip(*runs, strict=True):
        np.testing.assert_allclose(a, b, atol=1e-5)
    # truck A backs in, both follow what their drivers ask for
    a, b = sim.trucks
    assert a.v_cmd < -1.5 and b.v_cmd > 1.5
    assert a.unit.v == pytest.approx(a.v_cmd, abs=0.2)
    assert b.unit.v == pytest.approx(b.v_cmd, abs=0.2)
    assert abs(b.T[2, 3]) < 0.05


def test_pictures_do_not_change_the_motion(tmp_path):
    pytest.importorskip("genesis")
    runs = []
    for cams in ((), ("overview", "follow_a", "ego_loader")):
        sim = _sim(tmp_path, cameras=cams, camera_res=(160, 90), scenery=True, grain_pool=0)
        for _ in range(4):
            sim.step()
        runs.append(_state(sim))
        assert set(sim.frames) == set(cams)
    for a, b in zip(*runs, strict=True):
        np.testing.assert_array_equal(a, b)
    assert sim.frame_stamps == dict.fromkeys(cams, sim.t_ns)
    assert all(f.shape == (90, 160, 3) and f.std() > 5 for f in sim.frames.values())
    assert sim.flush_render() == 0
    before = sim.timing["render"]
    sim._render()  # outside a step: in the timers at once
    assert sim.timing["render"] > before
