"""How the particles are drawn under the ray tracer.

The Genesis 1.5.0 ray tracer has no path for particles drawn as spheres (a `Points` shape); the
backends draw them as the surface reconstructed from them (`levelset`) there, say so, and keep
the spheres for the rasterizer presets. No Genesis scene is built (CPU, no GPU needed)."""
import warnings

import pytest

pytest.importorskip("numpy")

from coaria.backends.genesis_granular import (
    RAYTRACE_GRANULAR_VIS,
    granular_vis_note,
    srgb_to_linear,
    vis_for_renderer,
)

RASTER = ("fast", "balanced", "camera")  # qualities of the rasterizer


def test_vis_for_renderer():
    assert RAYTRACE_GRANULAR_VIS == "levelset"
    for vis in ("particle", "levelset"):
        assert vis_for_renderer(vis, "rasterizer") == vis
        assert vis_for_renderer(vis, "raytracer") == "levelset"
    with pytest.raises(ValueError, match="granular_vis"):
        vis_for_renderer("spheres", "raytracer")
    assert granular_vis_note("levelset", "levelset") is None
    assert "reconstructed" in granular_vis_note("particle", "levelset")


def test_srgb_to_linear():
    assert srgb_to_linear((0.0, 1.0, 0.04045)) == pytest.approx((0.0, 1.0, 0.04045 / 12.92))
    assert srgb_to_linear((0.55,))[0] == pytest.approx(0.2633, abs=1e-4)  # crushed_stone grey


def test_particle_surface_per_renderer():
    gs = pytest.importorskip("genesis")
    if not getattr(gs, "_initialized", False):  # surfaces need gs.EPS (as tests/test_raytracer.py)
        gs.init(backend=gs.cpu, logging_level="warning")
    from coaria.backends.genesis_granular import GranularOptions, particle_surface
    col = (0.55, 0.55, 0.53)
    s = particle_surface(col, GranularOptions(kind="mpm", vis="particle"))
    assert isinstance(s, gs.surfaces.Default) and s.vis_mode == "particle"
    s = particle_surface(col, GranularOptions(kind="mpm", vis="levelset"))
    assert isinstance(s, gs.surfaces.Default) and s.vis_mode is None
    s = particle_surface(col, GranularOptions(kind="mpm", vis="levelset", renderer="raytracer"))
    # no vis_mode: the reconstructed surface (a set vis_mode pins the particles as Points)
    assert isinstance(s, gs.surfaces.Plastic) and s.vis_mode is None and s.roughness == 0.9
    assert s.get_rgba().color[:3] == pytest.approx(srgb_to_linear(col))


def test_quality_presets_renderer():
    from coaria.rendering.quality import render_quality
    assert render_quality("camera", "raytracer").renderer == "raytracer"
    for q in RASTER:
        assert render_quality(q).renderer != "raytracer"


def test_wl_warns_under_the_ray_tracer_only():
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    with pytest.warns(UserWarning, match="'particle' -> 'levelset'"):
        GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                  renderer="raytracer"))
    with warnings.catch_warnings():
        warnings.filterwarnings("error", message="granular_vis")
        for q in RASTER:
            GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                      render_quality=q))
        GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                  renderer="raytracer",
                                                  granular_vis="levelset"))


@pytest.fixture
def cad_site():
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    if not all(m.available() for m in CAD_MODELS.values()):
        pytest.skip("assets/models machines not present")


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_dozer", "cad_truck"])
def test_site_particles_under_the_ray_tracer(cad_site, machine):
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, _ = build_scenario(machine, granular="mpm", device="gpu", renderer="raytracer",
                            motion="kinematic")
    with pytest.warns(UserWarning, match="'particle' -> 'levelset'"):
        sim = SiteSimulator(cfg)  # used to raise "not available with the ray-traced preset"
    o = sim._granular_opts()
    assert (o.vis, o.vis_requested, o.renderer) == ("levelset", "particle", "raytracer")
    cfg, _ = build_scenario(machine, granular="mpm", device="gpu", render_quality="camera",
                            motion="kinematic")
    assert SiteSimulator(cfg)._granular_opts().vis == "particle"  # rasterizer: spheres


def test_fleet_particles_under_the_ray_tracer():
    from types import SimpleNamespace

    from coaria.backends.fleet_own_scene import OwnSceneFleet
    from coaria.backends.genesis_fleet import FleetConfig
    from coaria.backends.render_setup import quality_of
    from coaria.terrain.granular_profile import GranularProfile

    def stub(q):
        prof = GranularProfile.from_dict({"solver": "mpm", "psize": 0.05,
                                          "machines": {"loader": {"tool": "cut"}}})
        r, q = ("raytracer", "camera") if q == "raytracer" else ("rasterizer", q)
        cfg = FleetConfig(granular=prof, device="gpu", renderer=r, render_quality=q,
                          motion="kinematic", resistance="simple")
        sim = OwnSceneFleet.__new__(OwnSceneFleet)
        sim.cfg, sim.quality, sim.dt = cfg, quality_of(cfg), 1.0 / cfg.physics_hz
        sim.trucks = [SimpleNamespace(name="truck_a"), SimpleNamespace(name="truck_b")]
        return sim

    sim = stub("raytracer")
    with pytest.warns(UserWarning, match="'particle' -> 'levelset'"):
        sim._init_granular()  # used to raise "not available with the ray-traced preset"
    assert sim.particles
    o = sim._granular_opts()
    assert (o.vis, o.vis_requested, o.renderer) == ("levelset", "particle", "raytracer")
    sim = stub("fast")
    sim._init_granular()
    assert sim._granular_opts().vis == "particle"


def test_empty_particle_surface_is_parked_under_the_ray_tracer():
    """An empty reconstructed surface becomes one degenerate triangle far below the ground (the
    fleet hang of 2026-12-10); a non-empty one is unchanged."""
    import numpy as np
    pytest.importorskip("genesis")
    import genesis.utils.particle as pu

    from coaria.backends.render_setup import PARKED_SURFACE, _park_empty_particle_surfaces
    orig = pu.particles_to_mesh
    try:
        _park_empty_particle_surfaces()
        _park_empty_particle_surfaces()  # idempotent: wrapped once
        assert pu.particles_to_mesh is not orig and pu.particles_to_mesh._coaria_parked
        m = pu.particles_to_mesh(np.zeros((0, 3)), 0.025, "levelset")
        assert len(m.faces) == 1 and np.allclose(m.vertices, PARKED_SURFACE)
        g = np.stack(np.meshgrid(*[np.arange(4) * 0.05] * 3, indexing="ij"), -1).reshape(-1, 3)
        m = pu.particles_to_mesh(g, 0.025, "levelset")
        assert len(m.faces) > 1 and m.vertices[:, 2].min() > -1.0
    finally:
        pu.particles_to_mesh = orig
