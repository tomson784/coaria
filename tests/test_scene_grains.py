"""Rigid grains of a `MachineScene`: where they come from and go to, the ledger, a reset, the
pictures. Genesis on the CPU, but for the settings."""
import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from scene_haul import check_haul, haul_config, run_haul

from coaria.backends.genesis_site import Pile
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.parts.util import _np
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.registry import list_machines

DOZER = MachineEntry("dozer", "cad_dozer", (0.0, 7.0, 0.0), "dynamic")
LOADER = MachineEntry("loader", "cad_wl", (0.0, 0.0, 0.0), "dynamic")
PILES = (Pile((7.5, 0.0), 2.0, 1.1, 0.5), Pile((5.0, 7.0), 1.5, 0.8, 0.3))


@pytest.fixture(autouse=True)
def _models_present():
    if not all(CAD_MODELS[m].available() for m in list_machines()):
        pytest.skip("assets/models not present")


def _scene(tmp_path, *machines, **kw):
    return MachineScene(MachineSceneConfig(**{
        "machines": machines, "piles": PILES, "out_dir": str(tmp_path), "grain_pool": 40, **kw}))


def _dig(scene, steps):
    """Tools down, ahead into the piles: feedback, heights and grains by step, from a reset."""
    obs, out = scene.reset(), []
    for k in range(steps):
        for n, m in scene.machines.items():
            st, inputs = obs[n].stamp, {}
            for c in m.schema.inputs:
                f = 0.4 if c.name in m.drives else -0.5 if k < 60 else 0.5
                inputs[c.name] = f * (c.hi if f > 0 else -c.lo)
            if n == "loader":  # straight ahead
                inputs[m.unit.spec.steer_joint] = 0.0
            m.send_command(m.schema.command(st, st.ns + 100_000_000, k, **inputs))
        obs = scene.step(5)
        out.append(([o.machine.values for o in obs.values()], scene.terrain.height.copy(),
                    scene.total_volume(), scene.grain_summary()["stats"]))
    return out


# ------------------------------------------------------------------ settings, no Genesis scene
def test_number_of_grains(tmp_path):
    assert _scene(tmp_path, LOADER).n_grains == 40
    assert _scene(tmp_path, LOADER, grain_pool=None).n_grains == 60
    none = _scene(tmp_path, LOADER, grain_pool=0)
    assert none.n_grains == 0 and none.grain_summary() is None
    with pytest.raises(ValueError, match="grain_pool must be >= 0"):
        _scene(tmp_path, LOADER, grain_pool=-1)
    with pytest.raises(ValueError, match="grain_cohesion must be >= 0"):
        _scene(tmp_path, LOADER, grain_cohesion=-0.5)


# ------------------------------------------------------------------ Genesis
def test_grains_of_an_excavator_and_of_a_tipped_truck(tmp_path):
    pytest.importorskip("genesis")
    scene = MachineScene(haul_config("kinematic", out_dir=str(tmp_path), grain_pool=40))
    scene.connect()
    check_haul(run_haul(scene), scene.total_volume(), scene.terrain.xs)
    s = scene.grain_summary()
    digger, truck = s["by_machine"]["digger"], s["by_machine"]["truck"]
    assert digger["spawned"] > 20 and digger["to_payload"] > 10 and truck["spawned"] > 40
    assert truck["to_payload"] == 0 and s["dynamic_err_max_m3"] < 1e-12
    assert s["proxy_err_max_m"] < 0.01
    assert s["stats"]["spawned"] == s["active_end"] + sum(
        s["stats"][k] for k in ("to_ground", "to_payload", "to_vessel"))


def test_dynamic_blade_and_bucket_a_reset_and_pictures(tmp_path):
    pytest.importorskip("genesis")
    scene = _scene(tmp_path, LOADER, DOZER)
    scene.connect()
    v0 = scene.total_volume()
    first = _dig(scene, 80)
    by = scene.grain_summary()["by_machine"]
    assert by["loader"]["spawned"] > 10 and by["dozer"]["spawned"] > 10
    assert by["dozer"]["to_payload"] == 0
    assert max(abs(v - v0) for *_, v, _ in first) < 1e-9
    assert scene.grain_summary()["active_end"] > 0  # the reset clears them
    seen = _scene(tmp_path / "seen", LOADER, DOZER, cameras=("follow_dozer",),
                  camera_res=(160, 90))
    seen.connect()
    for again in (_dig(scene, 80), _dig(seen, 80)):
        for a, b in zip(first, again, strict=True):
            assert a[0] == b[0] and np.array_equal(a[1], b[1]) and a[2:] == b[2:]


def test_parked_grains_float_and_used_ones_fall(tmp_path):
    """Parked grains touch nothing and stay where they are; a used one has its weight, until it
    is parked again. A reset parks all of them."""
    pytest.importorskip("genesis")
    scene = _scene(tmp_path, DOZER, grain_pool=12)
    scene.connect()
    scene.reset()
    pool, solver = scene._grains.pool, scene._physics.scene.sim.rigid_solver

    def place(idx, at):
        pool._set(idx, at, np.zeros((len(idx), 3)))

    def fall(ticks=20):
        z = _np(solver.get_links_pos(pool.links))[:, 2].copy()
        for _ in range(ticks):
            scene._physics.scene.step()
        return z - _np(solver.get_links_pos(pool.links))[:, 2]

    used, idle = np.arange(3), np.arange(3, 12)
    half_g_t2 = 0.5 * 9.81 * (20 / scene.cfg.physics_hz) ** 2
    assert fall() == pytest.approx(0.0, abs=1e-5)
    place(used, pool.park[used] + [0.0, 0.0, 3.0])
    down = fall()
    assert down[used] == pytest.approx(half_g_t2, rel=0.1)
    assert down[idle] == pytest.approx(0.0, abs=1e-5)
    place(used, pool.park[used])
    assert fall() == pytest.approx(0.0, abs=1e-5)
    place(used, pool.park[used] + [0.0, 0.0, 3.0])
    scene.reset()
    assert fall() == pytest.approx(0.0, abs=1e-5)
    assert _np(solver.get_links_pos(pool.links)) == pytest.approx(pool.park, abs=1e-4)


def test_grains_are_drawn_where_they_are(tmp_path):
    pytest.importorskip("genesis")
    scene = _scene(tmp_path, piles=(), cameras=("near",), camera_res=(160, 90), scenery=False,
                   camera_fixed={"near": ((0.0, -1.5, 1.0), (0.0, 0.0, 0.1))})
    scene.connect()
    empty = scene.frames["near"].astype(int)
    pool, n = scene._grains.pool, 12
    at = np.column_stack([np.linspace(-0.5, 0.5, n), np.zeros(n), np.full(n, 0.4)])
    taken = pool._spawn(1.0, n, lambda idx: (at, np.zeros((n, 3))))
    assert taken > 0.0
    scene.step(5)
    assert (np.abs(scene.frames["near"] - empty).max(axis=2) > 15).mean() > 0.005
    scene.step(200)  # at rest on the ground: back in the height field
    assert not pool.active.any()
    assert scene.terrain.ground_volume() == pytest.approx(taken, abs=1e-9)
    scene.reset()
    assert np.array_equal(scene.frames["near"], empty)


def test_a_grain_at_rest_over_a_bed_joins_the_load(tmp_path):
    pytest.importorskip("genesis")
    scene = _scene(tmp_path, MachineEntry("t", "cad_truck", motion="dynamic"), piles=())
    scene.connect()
    top = scene.machines["t"].bed.T @ [2.3, 0.0, 0.8, 1.0]
    taken = scene._grains.pool._spawn(
        1.0, 3, lambda idx: (top[:3] + [[0.0, 0.3 * k, 0.0] for k in (-1, 0, 1)],
                             np.zeros((3, 3))))
    scene.step(200)
    assert scene.grain_summary()["stats"]["to_vessel"] == 3
    assert scene.ground_truth()["t"]["payload_volume"] == pytest.approx(taken, abs=1e-9)


def _count_wrench_calls(monkeypatch, solver) -> list:
    calls, apply = [], solver.apply_links_external_wrench
    monkeypatch.setattr(solver, "apply_links_external_wrench",
                        lambda **k: (calls.append(np.array(k["force"])), apply(**k))[1])
    return calls


def test_reactions_go_together_with_the_motion_of_one_by_one(monkeypatch, tmp_path):
    """Two tools in the soil that also release grains: bit for bit the motion of a call per tool in
    its own turn. A tick that raises leaves nothing for the next episode."""
    pytest.importorskip("genesis")
    from coaria.backends import site_physical
    from coaria.backends.parts import link_wrenches, loader_dynamics
    scene = _scene(tmp_path, LOADER, DOZER, grain_cohesion=0.0)
    scene.connect()
    solver = scene._physics.scene.sim.rigid_solver
    calls, waits, place = _count_wrench_calls(monkeypatch, solver), [], solver.set_qpos

    def set_qpos(*a, **k):  # a write to the state
        w = getattr(solver, link_wrenches._ATTR, None)
        waits.append(w is not None and w.any)
        return place(*a, **k)
    monkeypatch.setattr(solver, "set_qpos", set_qpos)
    together = _dig(scene, 60)
    assert waits and not any(waits)  # handed over before it
    n_together = len(calls)
    assert together[-1][3]["spawned"] > 0  # some ticks place grains
    assert np.abs(calls).max() > 0.0

    m = scene.machines["loader"]
    m.unit.apply_tool_wrench(np.full(3, 1e6), np.zeros(3))  # as from a tick that raised
    calls.clear()
    with monkeypatch.context() as mp:
        def one(s, links, f, q):
            s.apply_links_external_wrench(force=f, torque=q, links_idx=links)
        for part in (site_physical, loader_dynamics):
            mp.setattr(part, "add_wrenches", one)
        alone = _dig(scene, 60)
    for a, b in zip(together, alone, strict=True):
        for x, y in zip(a[0], b[0], strict=True):
            np.testing.assert_array_equal(x, y)
        np.testing.assert_array_equal(a[1], b[1])
    assert n_together < len(calls) - 50  # ticks in which both tools had a reaction
