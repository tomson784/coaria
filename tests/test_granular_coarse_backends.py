"""Coarse particles (psize 0.2 / 0.3 m on the 0.1 m grid) in the backends: auto grid
density and budget, MPM substeps, hold tolerance, the narrow-bucket check and the coarse
profiles. No Genesis scene is built (CPU, no GPU needed)."""
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.genesis_granular import (
    GranularOptions,
    check_tool_width,
    particle_domain,
    resolve_budget,
    resolve_grid_density,
)
from coaria.terrain.granular import GranularPatchSpec
from coaria.terrain.granular_profile import GranularProfile, load_profile

ROOT = Path(__file__).resolve().parents[1]
COARSE = ("coarse_0.2.yaml", "coarse_0.3.yaml", "fleet_loader_cut_coarse.yaml")


# ---------------------------------------------------------------- helpers
def test_resolve_grid_density_auto_and_explicit():
    assert resolve_grid_density(0.05, 0) == 10.0
    assert resolve_grid_density(0.05, None) == 10.0
    assert resolve_grid_density(0.2, 0) == 2.5
    assert resolve_grid_density(0.3, 0) == pytest.approx(5 / 3)
    assert resolve_grid_density(0.05, 20) == 20.0  # explicit kept (0.05 x 20 = 1)
    with pytest.raises(ValueError, match="must not be smaller than a particle"):
        resolve_grid_density(0.2, 10.0)
    with pytest.raises(ValueError, match="> 0"):
        resolve_grid_density(0.05, -1.0)


def test_resolve_budget_scales_with_the_volume():
    assert resolve_budget(0.05, 0) == 32768
    assert resolve_budget(0.2, 0) == 512
    assert resolve_budget(0.3, 0) == 152
    assert resolve_budget(0.05, 0, 24576) == 24576
    assert resolve_budget(0.2, 1000) == 1000  # explicit kept
    with pytest.raises(ValueError):
        resolve_budget(0.05, -1)


def test_tool_width_check():
    check_tool_width("cad_backhoe", 0.36, 0.05)
    check_tool_width("wide", 0.70, 0.2)
    check_tool_width("x", 0.6, 0.2)  # exactly 3 particles
    for ps in (0.2, 0.3):
        with pytest.raises(ValueError, match=r"tool: t0") as e:
            check_tool_width("cad_backhoe", 0.36, ps, "excavator")
        assert "excavator" in str(e.value)


def test_domain_usable_box_does_not_depend_on_the_grid():
    """Genesis confines the particles to the bounds +- 3 cells: what the padding adds is taken
    back, the usable box stays region (+ margin) +- 0.02 at grid density 2.5 too."""
    sp = GranularPatchSpec("mpm", (1.0, -2.0, 5.0, 2.0), 0.0, 3.0, 0.2, 512)
    for gd in (10.0, 2.5, 5 / 3):
        lo, hi = particle_domain(sp, GranularOptions(kind="mpm", grid_density=gd, margin=0.0))
        pad = 3.0 / gd
        assert np.allclose(np.add(lo, pad), (0.98, -2.02, -0.02))
        assert np.allclose(np.subtract(hi, pad), (5.02, 2.02, 3.02))


def test_in_domain_coarse_uses_the_usable_box():
    """Coarse MPM: a position in the 3 / grid_density padding (outside the box Genesis keeps the
    particles in) is rejected; psize <= cell keeps the padded bounds as before."""
    from coaria.backends.genesis_granular import in_domain
    sp = GranularPatchSpec("mpm", (1.0, -2.0, 5.0, 2.0), 0.0, 3.0, 0.2, 512)
    go = GranularOptions(kind="mpm", grid_density=2.5, margin=0.0)
    p = np.array([[0.5, 0.0, 1.0],    # 0.5 m outside the region in x
                  [3.0, 0.0, -0.5],   # below z_lo
                  [3.0, 0.0, 1.0],    # inside
                  [1.01, 2.01, 0.01]])  # within the 0.02 m slack
    assert in_domain(p, sp, go).tolist() == [False, False, True, True]
    fine = GranularPatchSpec("mpm", (1.0, -2.0, 5.0, 2.0), 0.0, 3.0, 0.05, 32768)
    go10 = GranularOptions(kind="mpm", grid_density=10.0, margin=0.0)
    q = np.array([[0.8, 0.0, 1.0], [3.0, 0.0, -0.25], [0.6, 0.0, 1.0]])
    assert in_domain(q, fine, go10).tolist() == [True, True, False]  # padded 0.32 m, unchanged


# ---------------------------------------------------------------- wheel loader
def test_wl_auto_values_and_mpm_substeps():
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu"))
    c = be.cfg
    # psize <= cell: the values used so far, substeps as given (not raised to the MPM bound)
    assert (c.particle_budget, c.granular_grid_density, be._substeps) == (32768, 10.0, 2)
    for ps in (0.1,):  # (0.025 overflows the 32768 default with the small pile, as before)
        be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                       granular_psize=ps))
        assert (be.cfg.particle_budget, be.cfg.granular_grid_density, be._substeps) == \
            (32768, 10.0, 2)
    for ps, budget, gd in ((0.2, 512, 2.5), (0.3, 152, 5 / 3)):
        for scheme in ("cut", "region"):
            be = GenesisWheelLoaderBackend(GenesisWLConfig(
                granular="mpm", device="gpu", granular_psize=ps, granular_scheme=scheme))
            c = be.cfg
            assert c.particle_budget == budget == be.particle_config.spec.budget
            assert c.granular_grid_density == pytest.approx(gd)
            assert be._substeps == 2  # the coarse grid needs no more than the default
    # explicit values are kept
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                   particle_budget=40000,
                                                   granular_grid_density=20.0))
    assert (be.cfg.particle_budget, be.cfg.granular_grid_density, be._substeps) == (40000, 20.0,
                                                                                    2)
    # coarse: raised to the bound (here 0.2 x 5 = 1 allowed; ceil(0.01 / (0.02 / 5)) = 3)
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                   granular_psize=0.2, granular_grid_density=5))
    assert be._substeps == 3
    with pytest.raises(ValueError, match="smaller than a particle"):
        GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                  granular_psize=0.2, granular_grid_density=10))
    # T0: untouched (default substeps, no resolution)
    t0 = GenesisWheelLoaderBackend(GenesisWLConfig())
    assert t0._substeps == 2 and t0.cfg.particle_budget == 0


def _loader_hold(be, pose):
    from coaria.backends.wl_scene import LoaderScene
    parts = LoaderScene(be).particles
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = pose.rotation, pose.origin
    return parts._hold(parts.tools[0], {"bucket": T})


def test_wl_hold_tolerance_is_capped():
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.terrain.granular import bucket_hold_mask
    from coaria.terrain.heightfield import BucketPose
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                   granular_psize=0.2))
    a = np.radians(-60.0)  # curled: the mouth faces up, the heap zone (tol) applies
    R = np.array([[np.cos(a), 0.0, np.sin(a)], [0.0, 1.0, 0.0], [-np.sin(a), 0.0, np.cos(a)]])
    pose = BucketPose(np.zeros(3), R)
    g = be.spec.bucket
    p = np.random.default_rng(0).uniform(-2.0, 2.0, (20000, 3))
    rep = float(be.material.repose_angle_deg)
    got = _loader_hold(be, pose)(p)
    assert np.array_equal(got, bucket_hold_mask(p @ R, g, 0.05, rep, R[2, :]))
    assert not np.array_equal(got, bucket_hold_mask(p @ R, g, 0.2, rep, R[2, :]))


@pytest.mark.parametrize("name, budget, gd", [("coarse_0.2.yaml", 512, 2.5),
                                              ("coarse_0.3.yaml", 152, 5 / 3)])
def test_wl_coarse_profiles(name, budget, gd):
    pytest.importorskip("yaml")
    from coaria.backends.genesis_wl import (
        GenesisWheelLoaderBackend,
        GenesisWLConfig,
        apply_granular_profile,
    )
    c = apply_granular_profile(GenesisWLConfig(device="gpu"),
                               load_profile(ROOT / "configs/granular" / name))
    be = GenesisWheelLoaderBackend(c)
    assert (be.cfg.granular, be.cfg.granular_scheme) == ("mpm", "cut")
    assert be.cfg.particle_budget == budget
    assert be.cfg.granular_grid_density == pytest.approx(gd)


# ---------------------------------------------------------------- site machines
@pytest.fixture
def cad_site():
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    if not all(m.available() for m in CAD_MODELS.values()):
        pytest.skip("assets/models machines not present")


def test_site_warns_on_raised_substeps(cad_site):
    # user decision 2-c (2026-12-09): --granular-substeps 2 at grid 10 still runs 5, not silently
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    from coaria.terrain.granular_profile import SubstepsRaisedWarning
    cfg, _ = build_scenario("cad_backhoe", granular="mpm", device="gpu", granular_substeps=2,
                            motion="kinematic")
    with pytest.warns(SubstepsRaisedWarning, match="genesis_site: MPM substeps raised from "
                      "the requested 2 to 5"):
        sim = SiteSimulator(cfg)
    assert (sim.cfg.granular_substeps, sim.particle_config.substeps) == (2, 5)
    rep = sim.granular_summary()  # report.json "particle_mode"
    assert (rep["mpm_substeps_requested"], rep["mpm_substeps_used"]) == (2, 5)


@pytest.mark.parametrize("ps", [0.2, 0.3])
@pytest.mark.parametrize("scheme", ["region", "cut"])
def test_backhoe_rejects_coarse_particles(cad_site, ps, scheme):
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, _ = build_scenario("cad_backhoe", granular="mpm", device="gpu", granular_psize=ps,
                            granular_scheme=scheme, motion="kinematic")
    with pytest.raises(ValueError, match="cad_backhoe: bucket width 0.36 m"):
        SiteSimulator(cfg)


def test_backhoe_coarse_profile_maps_to_t0(cad_site):
    pytest.importorskip("yaml")
    from coaria.backends.genesis_site import granular_profile_kwargs
    p = load_profile(ROOT / "configs/granular/coarse_0.2.yaml")
    assert granular_profile_kwargs("cad_backhoe", p) == {"granular": "t0"}
    assert granular_profile_kwargs("cad_dozer", p) == {"granular": "t0"}
    assert granular_profile_kwargs("cad_truck", p) == {"granular": "t0"}


@pytest.mark.parametrize("machine, ref", [("cad_dozer", 24576), ("cad_truck", 40960)])
def test_site_auto_values(cad_site, machine, ref):
    from coaria.backends.genesis_site import SITE_PARTICLE_BUDGET, SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    assert SITE_PARTICLE_BUDGET[machine] == ref
    for ps, gd in ((0.05, 10.0), (0.2, 2.5), (0.3, 5 / 3)):
        cfg, _ = build_scenario(machine, granular="mpm", device="gpu", granular_psize=ps,
                                motion="kinematic")
        sim = SiteSimulator(cfg)
        assert sim.particle_config.spec.budget == sim.cfg.particle_budget == resolve_budget(ps, 0, ref)
        assert sim.cfg.granular_grid_density == pytest.approx(gd)
        assert sim.particle_config.substeps == 5  # granular_substeps; the grid bound is lower
    cfg, _ = build_scenario(machine, granular="mpm", device="gpu", particle_budget=50000,
                            granular_grid_density=20.0, motion="kinematic")
    sim = SiteSimulator(cfg)
    pc = sim.particle_config
    assert (pc.spec.budget, pc.substeps) == (50000, 10)
    cfg, _ = build_scenario(machine, granular="mpm", device="gpu", granular_psize=0.2,
                            granular_grid_density=10.0, motion="kinematic")
    with pytest.raises(ValueError, match="smaller than a particle"):
        SiteSimulator(cfg)


def test_site_hold_tolerance_is_capped(cad_site):
    """The truck bed classifier uses hold_tol (0.05), not the 0.2 m psize."""
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    from coaria.terrain.granular_lifecycle import vessel_hold_mask
    cfg, _ = build_scenario("cad_truck", granular="mpm", device="gpu", granular_psize=0.2,
                            motion="kinematic")
    sim = SiteSimulator(cfg)
    V = np.eye(4)
    box = sim.spec.extra["vessel_box"]
    parts = sim._host.particles
    fn = parts._hold(parts.tools[0], {"bed": V})
    rng = np.random.default_rng(1)
    p = rng.uniform((-1.0, -2.0, -0.5), (6.0, 2.0, 3.0), (4000, 3))
    assert np.array_equal(fn(p), vessel_hold_mask(p, V, box, height=2.5, tol=0.05))
    assert not np.array_equal(fn(p), vessel_hold_mask(p, V, box, height=2.5, tol=0.2))


# ---------------------------------------------------------------- fleet
def _fleet_stub(**kw):
    from types import SimpleNamespace

    from coaria.backends.fleet_own_scene import OwnSceneFleet
    from coaria.backends.genesis_fleet import FleetConfig
    from coaria.backends.render_setup import quality_of
    cfg = FleetConfig(**{"motion": "kinematic", "resistance": "simple", **kw})
    sim = OwnSceneFleet.__new__(OwnSceneFleet)
    sim.cfg, sim.quality, sim.dt = cfg, quality_of(cfg), 1.0 / cfg.physics_hz
    sim.trucks = [SimpleNamespace(name="truck_a"), SimpleNamespace(name="truck_b")]
    return sim


def _prof(psize, **machines):
    return GranularProfile.from_dict({"solver": "mpm", "psize": psize, "machines": machines})


def test_fleet_auto_budget_and_substeps():
    sim = _fleet_stub(granular=_prof(0.05, loader={"tool": "cut"}), device="gpu")
    sim._init_granular()
    assert (sim._gspec.budget, sim._substeps) == (32768, 5)
    sim = _fleet_stub(granular=_prof(0.2, loader={"tool": "cut"}), device="gpu")
    sim._init_granular()
    assert (sim._gspec.budget, sim._substeps, sim._gprof.grid_density) == (512, 5, 2.5)
    p = GranularProfile.from_dict({"solver": "mpm", "psize": 0.2, "budget": 900,
                                   "machines": {"loader": {"tool": "cut"}}})
    sim = _fleet_stub(granular=p, device="gpu")
    sim._init_granular()
    assert sim._gspec.budget == 900


def test_fleet_narrow_excavator_bucket_raises():
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_backhoe"].available():
        pytest.skip("assets/models machines not present")
    with pytest.raises(ValueError, match="cad_backhoe: bucket width"):
        _fleet_stub(granular=_prof(0.2, excavator={"tool": "cut"}), excavator="cad_backhoe",
                    device="gpu")._init_granular()


def test_fleet_hold_tolerance_is_capped():
    from types import SimpleNamespace

    from coaria.robots.wheel_loader import MODELS
    from coaria.terrain.granular import bucket_hold_mask
    sim = _fleet_stub(granular=_prof(0.2, loader={"tool": "cut"}), device="gpu")
    sim._init_granular()
    sim.loader = SimpleNamespace(tool_geometry=MODELS[sim.cfg.loader].bucket)
    sim.material = SimpleNamespace(repose_angle_deg=35.0)
    a = np.radians(-60.0)  # curled bucket: the heap zone uses the tolerance
    T = np.eye(4)
    T[:3, :3] = [[np.cos(a), 0.0, np.sin(a)], [0.0, 1.0, 0.0], [-np.sin(a), 0.0, np.cos(a)]]
    R = T[:3, :3]
    p = np.random.default_rng(2).uniform(-2.0, 2.0, (20000, 3))
    g = sim.loader.tool_geometry
    got = sim._hold_fn("loader", T)(p)
    assert np.array_equal(got, bucket_hold_mask(p @ R, g, 0.05, 35.0, R[2, :]))
    assert not np.array_equal(got, bucket_hold_mask(p @ R, g, 0.2, 35.0, R[2, :]))


def test_fleet_coarse_profile():
    pytest.importorskip("yaml")
    p = load_profile(ROOT / "configs/granular/fleet_loader_cut_coarse.yaml")
    assert (p.psize, p.grid_density, p.budget) == (0.2, 2.5, 0)
    sim = _fleet_stub(granular=p, device="gpu")
    sim._init_granular()
    assert set(sim._gtools) == {"loader"} and sim._gspec.budget == 512


@pytest.mark.parametrize("name", COARSE)
def test_coarse_configs_load(name):
    pytest.importorskip("yaml")
    p = load_profile(ROOT / "configs/granular" / name)
    assert p.solver == "mpm" and p.psize in (0.2, 0.3) and p.budget == 0
    assert p.psize * p.grid_density <= 1.0 + 1e-9
    assert p.for_machine("excavator", "excavator").tool == "t0"
    for key in ("wheel_loader", "loader"):
        if key in p.machines:
            assert p.machines[key].tool == "cut"
    GranularPatchSpec("mpm", (0.0, 0.0, 4.0, 4.0), 0.0, 3.0, p.psize, 512).validate()
