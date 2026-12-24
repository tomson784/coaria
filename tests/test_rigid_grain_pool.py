"""Rigid grain pool as the default dynamic layer. CPU only, no Genesis scene.

GrainSpec validation, per-material grain volume / mass, the pool-size resolution (default /
opt-out / particle modes), the render worker's view of the resolved config, and the grain bond
forces (cohesion + viscous damping, terrain/grain_cohesion.py).
"""
import dataclasses
import subprocess
import sys
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain.grain_cohesion import (
    BOND_CAP_G,
    DAMPING_DT_MAX,
    cohesion_forces,
    equivalent_radius,
)
from coaria.terrain.heightfield import MATERIALS, GrainSpec, Material
from coaria.terrain.protocol import validate_grain, validate_material


# ---------------------------------------------------------------- GrainSpec
def test_builtin_materials_have_valid_grains():
    for m in MATERIALS.values():
        validate_material(m)
        assert m.grain is not None
    assert MATERIALS["soil"].grain.cohesive  # soil: cohesion + viscosity
    assert not MATERIALS["crushed_stone"].grain.cohesive  # dry
    assert not MATERIALS["coarse_rock"].grain.cohesive
    # display stones stay coarse_rock only
    assert [k for k, m in MATERIALS.items() if m.display_stone_diameter is not None] == ["coarse_rock"]


@pytest.mark.parametrize("kw, msg", [
    ({"diameter": (0.03, 0.1)}, "tunnelling"),
    ({"diameter": (0.2, 0.1)}, "min <= max"),
    ({"porosity": 1.0}, "porosity"),
    ({"friction": 0.0}, "friction"),
    ({"shape": "sphere"}, "shape"),
    ({"rho": -1.0}, "rho"),
    ({"legacy_shape_factor": 1.5}, "legacy_shape_factor"),
    ({"cohesion": -1.0}, "cohesion"),
    ({"viscous_damping": float("nan")}, "viscous_damping"),
    ({"cohesion_range": 0.0}, "cohesion_range"),
    ({"cohesion_range": 0.2}, "cohesion_range"),
])
def test_grain_validation_rejects(kw, msg):
    g = dataclasses.replace(GrainSpec((0.06, 0.1)), **kw)
    with pytest.raises(ValueError, match=msg):
        validate_grain("x", g)


def test_grain_volume_and_mass_per_material():
    from coaria.backends.genesis_wl import grain_pool_draws, grain_unit_solids
    for name in ("soil", "crushed_stone"):
        mat = MATERIALS[name]
        g = mat.grain
        r, _ = grain_pool_draws(g, 60, 0)
        assert g.diameter[0] / 2 <= r.min() and r.max() <= g.diameter[1] / 2
        unit = grain_unit_solids(g.shape)[np.arange(60) % 6]
        vol = g.bulk_volume(r, unit)
        rigid = g.rigid_density(mat.density) * unit * r ** 3
        # rigid mass = ledger mass (bulk volume x bulk density)
        np.testing.assert_allclose(rigid, vol * mat.density, rtol=1e-12)


def test_coarse_rock_pool_draws_are_bit_identical_to_main():
    """Same radii / shades / bulk volumes as the earlier GrainPool (main of 2026-12-09)."""
    from coaria.backends.genesis_wl import grain_pool_draws
    mat = MATERIALS["coarse_rock"]
    for seed, n in ((0, 60), (3, 24)):
        rng = np.random.default_rng(seed + 11)
        d0, d1 = mat.display_stone_diameter
        radius = rng.uniform(d0 / 2, d1 / 2, n)
        shade = rng.uniform(0.75, 1.1, n)
        vol = 4 / 3 * np.pi * radius ** 3 * 0.55 / (1 - mat.porosity)
        r, s = grain_pool_draws(mat.grain, n, seed)
        assert np.array_equal(r, radius) and np.array_equal(s, shade)
        assert np.array_equal(mat.grain.bulk_volume(r, np.zeros(n)), vol)
        assert mat.grain.rigid_density(mat.density) == 2650.0


# ---------------------------------------------------------------- config resolution
def _wl(**kw):
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    return GenesisWheelLoaderBackend(GenesisWLConfig(**kw))


@pytest.mark.parametrize("material", ["soil", "crushed_stone", "coarse_rock"])
def test_pool_is_the_default_for_every_material(material):
    from coaria.backends.genesis_wl import DEFAULT_GRAIN_POOL, dynamic_layer
    be = _wl(material=material)
    assert be.cfg.grain_pool == DEFAULT_GRAIN_POOL
    assert dynamic_layer(be.cfg) == "rigid_pool"
    off = _wl(material=material, grain_pool=0)
    assert off.cfg.grain_pool == 0 and dynamic_layer(off.cfg) == "t0"
    assert _wl(material=material, grain_pool=12).cfg.grain_pool == 12


def test_pool_resolution_with_particles_and_custom_materials():
    from coaria.backends.genesis_wl import GenesisWLConfig, dynamic_layer, resolve_grain_pool
    soil = MATERIALS["soil"]
    gran = GenesisWLConfig(granular="mpm", device="gpu")
    assert resolve_grain_pool(gran, soil) == 0  # particle modes: pool auto-off
    assert dynamic_layer(dataclasses.replace(gran, grain_pool=0)) == "mpm"
    with pytest.raises(ValueError, match="particle patch"):
        resolve_grain_pool(dataclasses.replace(gran, grain_pool=8), soil)
    with pytest.raises(ValueError, match="rocky"):  # unchanged phase-1 error
        _wl(granular="mpm", device="gpu", material="coarse_rock")
    with pytest.raises(ValueError, match=">= 0"):
        resolve_grain_pool(GenesisWLConfig(grain_pool=-1), soil)
    plain = Material("plain", 1500.0, 33.0, 30e3, 6e3)  # registered without a GrainSpec
    assert resolve_grain_pool(GenesisWLConfig(), plain) == 0
    with pytest.raises(ValueError, match="no GrainSpec"):
        resolve_grain_pool(GenesisWLConfig(grain_pool=4), plain)


def test_render_worker_sees_the_resolved_pool():
    """The worker gets the physics process's cfg (grain_pool resolved to an int) and builds the
    same pool / hollow bucket; with the opt-out nothing."""
    be = _wl(material="soil")
    assert isinstance(be.cfg.grain_pool, int) and be.cfg.grain_pool > 0
    assert _wl(material="soil", grain_pool=0).cfg.grain_pool == 0


def test_cut_sink_cap_with_a_soil_grain_pool():
    from coaria.backends.genesis_wl import BucketPose, GenesisWLConfig, GrainPool
    from coaria.robots.wheel_loader import MODELS
    n = 20
    cfg = GenesisWLConfig(grain_spawn_rate=1000.0, grain_bucket_max=12)
    be = SimpleNamespace(cfg=cfg, _tick=0, terrain=SimpleNamespace(dynamic_volume=0.0))
    p = object.__new__(GrainPool)
    p.be, p.n, p.grain = be, n, MATERIALS["soil"].grain
    p.radius = np.full(n, 0.045)
    p.vol = np.full(n, 3.5e-4)
    p.active = np.zeros(n, bool)
    p.t_spawn, p.t_rest, p.t_in = np.zeros(n), np.zeros(n), np.zeros(n)
    p.in_bucket_count, p._rate_acc = 0, 0.0
    p.stats = {"spawned": 0}
    p._set = lambda idx, pos, vel: None
    taken = p.cut_sink(1.0, MODELS["cad_wl"].bucket, BucketPose(np.zeros(3), np.eye(3)))
    assert int(p.active.sum()) == 10  # 1000/s x 0.01 s, below the cap of 12
    assert taken == pytest.approx(10 * 3.5e-4) == be.terrain.dynamic_volume


def test_grains_merge_into_the_truck_bed_only_at_rest_and_keep_the_ledger():
    """GrainPool.update + _grain_to_bed with a stub solver: a grain at rest over
    the bed goes into the bed load, a grain that fell through / timed out in the air / rests on
    the ground goes to the terrain; the volume ledger stays exact."""
    from coaria.backends.genesis_wl import (
        BucketPose,
        GenesisWheelLoaderBackend,
        GenesisWLConfig,
        GrainPool,
        new_pool_stats,
    )
    from coaria.robots.wheel_loader import MODELS
    from coaria.terrain.heightfield import HeightfieldTerrain
    from coaria.terrain.vessel import VesselLoad
    mat = MATERIALS["crushed_stone"]
    terrain = HeightfieldTerrain(20.0, 20.0, 0.1, (-10.0, -10.0), mat)
    T = np.eye(4)
    T[:3, 3] = (2.0, 1.0, 0.0)  # truck frame: bed floor at z = 1.0 over x, y in [-1, 1]
    bed = VesselLoad(((-1.0, 1.0), (-1.0, 1.0), 1.0), mat)
    # world positions / velocities: [rest over the bed, fell through, airborne over the bed
    # past the 12 s age limit, rest on the ground beside the truck]
    pos = np.array([[2.0, 1.0, 1.1], [2.5, 1.0, -2.0], [2.0, 1.5, 3.0], [-4.0, -4.0, 0.05]])
    vel = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, -5.0], [0.0, 0.0, -3.0], [0.0, 0.0, 0.0]])
    solver = SimpleNamespace(get_links_pos=lambda links: pos[links],
                             get_links_vel=lambda links: vel[links])
    be = SimpleNamespace(cfg=GenesisWLConfig(), _tick=1300, terrain=terrain,
                         scene=SimpleNamespace(sim=SimpleNamespace(rigid_solver=solver)),
                         truck_T=T, truck_load=bed)
    n = 4
    p = object.__new__(GrainPool)
    p.be, p.n, p.grain = be, n, mat.grain
    p.radius = np.full(n, 0.04)
    p.vol = np.array([1e-3, 2e-3, 4e-3, 8e-3])
    p.links = np.arange(n)
    p.park = np.zeros((n, 3))
    p.active = np.ones(n, bool)
    p.t_spawn = np.array([10.0, 10.0, 0.0, 10.0])  # now = 13 s: only grain 2 is past 12 s
    p.t_rest = np.array([1.0, 0.0, 0.0, 1.0])  # 0 and 3 at rest for > 0.6 s
    p.t_in = np.zeros(n)
    p.stats = new_pool_stats()
    p._set = lambda idx, pos_, vel_: None
    p.vessel_sink = lambda q, v: GenesisWheelLoaderBackend._grain_to_bed(be, q, v)
    terrain.dynamic_volume = float(p.vol.sum())
    before = terrain.total_volume() + bed.volume
    ground0 = terrain.ground_volume()
    far = BucketPose(np.array([0.0, -9.0, 5.0]), np.eye(3))  # no grain inside the bucket
    p.update(MODELS["cad_wl"].bucket, far, 0.1)
    assert not p.active.any()
    assert bed.volume == pytest.approx(1e-3, abs=1e-15)  # only the grain at rest over the bed
    assert terrain.ground_volume() - ground0 == pytest.approx(2e-3 + 4e-3 + 8e-3, abs=1e-12)
    assert terrain.dynamic_volume == pytest.approx(0.0, abs=1e-15)
    assert terrain.total_volume() + bed.volume == pytest.approx(before, rel=1e-12)
    st = p.stats
    assert (st["to_vessel"], st["to_ground"], st["lost_fell"], st["lost_age"]) == (1, 3, 1, 1)


def test_core_and_terrain_import_without_genesis():
    code = ("import sys, coaria, coaria.terrain.heightfield, coaria.terrain.grain_cohesion, "
            "coaria.terrain.protocol; assert 'genesis' not in sys.modules, 'genesis imported'")
    subprocess.run([sys.executable, "-c", code], check=True)


# ---------------------------------------------------------------- bond forces
def _pair(gap, v=(0.0, 0.0), a=0.04, m=0.4, cohesion=4000.0, rng_=0.02, damp=0.0, dt=0.01):
    pos = np.array([[0.0, 0.0, 0.0], [2 * a + gap, 0.0, 0.0]])
    vel = np.array([[v[0], 0.0, 0.0], [v[1], 0.0, 0.0]])
    return cohesion_forces(pos, vel, np.full(2, a), np.full(2, m), cohesion, rng_, damp, dt)


def test_bond_attracts_within_range_and_vanishes_beyond():
    f = _pair(0.005)
    assert f[0, 0] > 0 and f[1, 0] < 0  # each grain pulled toward the other
    bond = 4000.0 * np.pi * 0.02 ** 2  # R* = a / 2
    assert f[0, 0] == pytest.approx(bond * (1 - 0.005 / 0.02))
    assert _pair(-0.002)[0, 0] == pytest.approx(bond)  # touching: full bond
    assert np.all(_pair(0.02) == 0) and np.all(_pair(0.5) == 0)
    assert np.all(_pair(0.005, cohesion=0.0) == 0)  # dry grains


def test_bond_is_capped():
    f = _pair(0.0, cohesion=1e9, m=0.4)
    assert f[0, 0] == pytest.approx(BOND_CAP_G * 0.2 * 9.81)  # m* = 0.2 kg


def test_viscous_damping_opposes_the_relative_velocity():
    f = _pair(0.01, v=(0.0, 1.0), cohesion=0.0, damp=10.0)  # j moves away from i
    assert f[0, 0] > 0 and f[1, 0] < 0  # i dragged along, j held back
    assert f[0, 0] == pytest.approx(0.5 * 10.0 * 0.2 * 1.0)  # w = 0.5, c = 10 x m*
    f2 = _pair(0.01, v=(1.0, 1.0), cohesion=0.0, damp=10.0)  # moving together: no damping
    assert np.allclose(f2, 0)


def test_damping_cannot_overshoot_with_many_neighbours():
    rng = np.random.default_rng(1)
    n = 30
    pos = rng.uniform(-0.1, 0.1, (n, 3))  # dense clump: many neighbours each
    vel = rng.normal(0, 1, (n, 3))
    a, m, dt = np.full(n, 0.04), rng.uniform(0.2, 0.6, n), 0.01
    f = cohesion_forces(pos, vel, a, m, 0.0, 0.02, 1e4, dt)
    # per grain the applied damping rate is bounded: |dv| over the tick <= max relative speed
    dv = f / m[:, None] * dt
    rel = np.abs(vel[None] - vel[:, None]).max()
    assert np.abs(dv).max() <= DAMPING_DT_MAX * rel + 1e-12


def test_pair_forces_sum_to_zero():
    rng = np.random.default_rng(0)
    n = 40
    pos = rng.uniform(-0.3, 0.3, (n, 3))
    vel = rng.normal(0, 1, (n, 3))
    a = equivalent_radius(rng.uniform(0.03, 0.06, n), np.full(n, 2.5))
    m = rng.uniform(0.1, 1.0, n)
    f = cohesion_forces(pos, vel, a, m, 4000.0, 0.02, 10.0, 0.01)
    assert np.abs(f).sum() > 0
    np.testing.assert_allclose(f.sum(0), 0.0, atol=1e-9)
    assert cohesion_forces(pos[:1], vel[:1], a[:1], m[:1], 4000.0, 0.02, 10.0, 0.01).shape \
        == (1, 3)


def test_spin_damping_opposes_relative_spin_and_balances():
    from coaria.terrain.grain_cohesion import cohesion_wrench
    pos = np.array([[0.0, 0.0, 0.0], [0.09, 0.0, 0.0]])
    om = np.array([[0.0, 0.0, 5.0], [0.0, 0.0, -5.0]])
    f, tau = cohesion_wrench(pos, np.zeros((2, 3)), np.full(2, 0.04), np.full(2, 0.4), 0.0,
                             0.02, 10.0, 0.01, om)
    assert np.allclose(f, 0)
    assert tau[0, 2] < 0 < tau[1, 2]  # each grain's spin pulled toward the other's
    np.testing.assert_allclose(tau.sum(0), 0.0, atol=1e-12)
    _, tau0 = cohesion_wrench(pos, np.zeros((2, 3)), np.full(2, 0.04), np.full(2, 0.4), 0.0,
                              0.02, 10.0, 0.01, np.tile([0.0, 0.0, 5.0], (2, 1)))
    assert np.allclose(tau0, 0)  # spinning together: nothing to damp
