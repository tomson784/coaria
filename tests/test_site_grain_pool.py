"""Rigid grain pool on the site machines
and the `--material` option of scripts/run_site.py.

CPU, no Genesis scene: pool-size resolution (auto 60 for every material on cad_backhoe /
cad_dozer / cad_truck, `grain_pool=0` = T0, no pool with particles, library default 0), the
material rules (MPM with coarse_rock is an error, as in genesis_wl), the dozer blade and the
truck pour spawn (placement, volume taken from the flow, ledger exact). The last tests run short
episodes in Genesis (host CPU backend; skipped without Genesis).
"""

from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_site import SITE_GRANULAR_SCENES, SITE_POOL_MACHINES, SiteSimulator
from coaria.backends.parts.grain_sources import blade_grains, pour_grains
from coaria.backends.site_scenarios import build_scenario
from coaria.terrain.heightfield import MATERIALS
from coaria.terrain.protocol import ledger_errors

GPU = {"granular": "mpm", "device": "gpu"}  # config only: nothing is built in these tests
# pool machines that also have a particle scene (cad_backhoe20 has none)
PARTICLE_MACHINES = [m for m in SITE_POOL_MACHINES if m in SITE_GRANULAR_SCENES]


def _sim(machine, **kw):
    cfg, policy = build_scenario(machine, **{"motion": "kinematic", **kw})
    return SiteSimulator(cfg), policy


# ---------------------------------------------------------------- pool size / material
@pytest.mark.parametrize("machine", SITE_POOL_MACHINES)
@pytest.mark.parametrize("material", sorted(MATERIALS))
def test_auto_pool_is_60_for_every_material_and_0_opts_out(machine, material):
    sim, _ = _sim(machine, material=material, grain_pool=None)
    assert sim.material.name == material
    assert sim.n_grains == 60 and sim.dynamic_layer == "rigid_pool"
    sim, _ = _sim(machine, material=material, grain_pool=0)
    assert sim.n_grains == 0 and sim.dynamic_layer == "t0" and sim.pool is None


def test_library_default_stays_t0():
    """SiteSimulator is embedded headless (ext_topics adapter, geometry probes):
    without an explicit grain_pool it must not build a scene."""
    for m in SITE_POOL_MACHINES:
        sim, _ = _sim(m)
        assert sim.n_grains == 0 and not sim._built


@pytest.mark.parametrize("machine", PARTICLE_MACHINES)
@pytest.mark.parametrize("material", ["soil", "crushed_stone"])
def test_particle_mode_turns_the_pool_off(machine, material):
    sim, _ = _sim(machine, material=material, grain_pool=None, **GPU)
    assert sim.particles and sim.n_grains == 0 and sim.dynamic_layer == "mpm"
    with pytest.raises(ValueError, match="cannot be combined with a particle patch"):
        _sim(machine, material=material, grain_pool=10, **GPU)


@pytest.mark.parametrize("machine", PARTICLE_MACHINES)
def test_particle_mode_with_coarse_rock_is_an_error(machine):
    with pytest.raises(ValueError, match="rocky material"):
        _sim(machine, material="coarse_rock", **GPU)


def test_pool_options_are_checked():
    with pytest.raises(ValueError, match="grain_cohesion"):
        _sim("cad_dozer", grain_pool=None, grain_cohesion=-1.0)
    with pytest.raises(ValueError, match="grain_pool must be >= 0"):
        _sim("cad_dozer", grain_pool=-1)


@pytest.mark.parametrize("material", sorted(MATERIALS))
def test_truck_conveyor_scenario_runs_with_every_material(material):
    """The cad_truck conveyor loading (T0, headless) fills the bed with each material; ledger
    exact with the conveyor inflow."""
    sim, pol = _sim("cad_truck", material=material)
    st = sim.state()
    for _ in range(40 * 20):
        sim.send(pol.act(st))
        st = sim.step(5)
    fed = sim.gt.fed_volume
    assert fed > 1.0 and sim.vessel.volume > 0.5 * fed
    assert sim.total_volume() == pytest.approx(sim.v0 + fed, rel=1e-9)


# ---------------------------------------------------------------- spawn rules (stub pool)
def _stub_pool(sim, n=16, rate=1000.0):
    """GrainPool without a scene on the terrain of `sim` (the attributes __init__ / post_build
    would set)."""
    from coaria.backends.genesis_wl import GrainPool, new_pool_stats
    sim.cfg.grain_spawn_rate = rate
    p = object.__new__(GrainPool)
    p.be = SimpleNamespace(cfg=sim.cfg, terrain=sim.terrain, _tick=0)
    p.n, p.grain = n, sim.material.grain
    p.radius = np.linspace(0.03, 0.05, n)
    p.vol = np.full(n, 2e-4)
    p.links = np.arange(n)
    p.park = np.zeros((n, 3))
    p.active = np.zeros(n, bool)
    p.t_spawn, p.t_rest, p.t_in = np.zeros(n), np.zeros(n), np.zeros(n)
    p.in_bucket_count, p._rate_acc = 0, 0.0
    p.owner = np.zeros(n, int)
    p.owner_stats = {}
    p.stats = new_pool_stats()
    p.placed = []
    p._set = lambda idx, pos, vel: p.placed.append((np.asarray(idx), np.asarray(pos),
                                                    np.asarray(vel)))
    return p


def test_blade_grains_spawn_ahead_of_the_moldboard_and_keep_the_ledger():
    sim, _ = _sim("cad_dozer")
    pool = _stub_pool(sim)
    t = sim.terrain
    g = sim.spec.tool.geometry
    T = sim.link_T(sim.spec.tool.link)
    from coaria.terrain.heightfield import BucketPose
    pose = BucketPose(T[:3, 3], T[:3, :3], np.array([0.8, 0.0, 0.0]))
    v0 = t.total_volume()
    dv = 0.01
    taken = blade_grains(pool, dv, g, pose)
    assert 0 < taken <= sim.cfg.grain_cut_fraction * dv + 1e-15
    assert t.dynamic_volume == pytest.approx(taken)
    assert t.total_volume() == pytest.approx(v0 + taken)  # the caller removed dv from height
    idx, pos, vel = pool.placed[-1]
    pb = (pos - T[:3, 3]) @ T[:3, :3]
    assert np.all(pb[:, 0] > g.edge_xz[0] + 0.1)  # in front of the moldboard face (+x)
    assert np.all(np.abs(pb[:, 1]) < g.width / 2)
    h = t.heights_at(pos[:, 0], pos[:, 1])
    assert np.all(pos[:, 2] > h + pool.radius[idx])
    assert np.all(vel[:, 0] > 0.8)  # blade velocity + forward


def test_pour_grains_leave_the_rear_lip_and_only_take_from_the_pour():
    sim, _ = _sim("cad_truck")
    pool = _stub_pool(sim)
    t = sim.terrain
    V = sim.vessel_T()
    Rv = V[:3, :3]
    lip = V[:3, 3] + Rv @ np.asarray(sim.spec.extra["vessel_lip"])
    out, v, y = 0.005, np.array([0.0, 0.0, -0.3]) - 1.5 * Rv[:, 0], sim.spec.extra["vessel_box"][1]
    taken = pour_grains(pool, out, Rv, lip, v, y)
    assert 0 < taken <= sim.cfg.grain_cut_fraction * out + 1e-15
    assert t.dynamic_volume == pytest.approx(taken)
    _, pos, vel = pool.placed[-1]
    back = Rv @ np.array([-1.0, 0.0, 0.0])
    assert np.all((pos - lip) @ back > 0.15)  # behind the lip, outside the bed
    np.testing.assert_allclose(vel, np.broadcast_to(v, vel.shape))
    assert pour_grains(pool, 0.0, Rv, lip, v, y) == 0.0


def test_grains_over_the_bed_of_a_site_truck_go_to_the_terrain():
    sim, _ = _sim("cad_truck", grain_pool=8)
    at = sim.vessel_T() @ [2.3, 0.0, 0.8, 1.0]
    assert sim._host._grains._to_bed(at[:3], 1e-3) is False and sim.vessel.volume == 0.0


# ---------------------------------------------------------------- Genesis (host CPU)
def _run(machine, seconds, tmp_path, **kw):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    sim, pol = _sim(machine, grain_pool=None, out_dir=str(tmp_path), **kw)
    st = sim.state()
    while sim.t < seconds:
        sim.send(pol.act(st))
        st = sim.step(5)
        ves = sim.vessel.volume if sim.vessel is not None else 0.0
        assert ledger_errors(sim.terrain, sim.v0 + sim.gt.fed_volume, extra_volume=ves) == []
    return sim


def test_backhoe_and_dozer_episodes_with_the_pool_keep_the_ledger(tmp_path):
    """Short episodes (Genesis, CPU): the backhoe and the dozer spawn grains, the ledger is
    exact every control step, dynamic_volume equals the active grains, nothing fell through,
    the proxy follows the tool."""
    for machine, seconds, key in (("cad_backhoe", 14.0, "to_payload"),
                                  ("cad_dozer", 10.0, "to_ground")):
        sim = _run(machine, seconds, tmp_path / machine)
        s = sim.pool_summary()
        assert s["stats"]["spawned"] > 0 and s["stats"][key] > 0, (machine, s["stats"])
        assert s["ledger_errors"] == 0 and s["ledger_checks"] > 0
        assert s["dynamic_err_max_m3"] < 1e-12
        assert s["stats"]["lost_fell"] == 0
        assert s["proxy_err_max_m"] < 0.005
        if machine == "cad_dozer":
            assert sim.terrain.payload_volume == 0.0  # the blade carries nothing
