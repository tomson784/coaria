"""Particles of a `MachineScene` (`scene_particles`): what a configuration may ask for. No Genesis
scene is built."""
from dataclasses import replace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_granular import GranularOptions
from coaria.backends.genesis_site import Pile
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.scene_particles import ParticleConfig, ParticleTool
from coaria.robots.cad_models import CAD_MODELS
from coaria.terrain.granular import GranularPatchSpec
from coaria.terrain.heightfield import HeightfieldTerrain

pytestmark = pytest.mark.skipif(not all(m.available() for m in CAD_MODELS.values()),
                                reason="assets/models machines not present")


LOADER = (MachineEntry("digger", "cad_wl", (-3.0, 0.0, 0.0)),)
CUT, REGION = ParticleTool("cut"), ParticleTool("region")


def _config(tool=CUT, name="digger", psize=0.05, grid_density=10.0, **kw):
    pc = ParticleConfig({name: tool}, GranularPatchSpec("mpm", (3.0, -2.0, 7.0, 2.0), 0.0, 3.0,
                                                        psize, 40000),
                        GranularOptions(kind="mpm", margin=0.0, grid_density=grid_density))
    return MachineSceneConfig(**{
        "machines": (MachineEntry("digger", "cad_backhoe", (0.0, 0.0, 0.0)),
                     MachineEntry("truck", "cad_truck", (0.0, 8.0, 0.0))),
        "piles": (Pile((5.0, 0.0), 1.2, 0.8),), "grain_pool": 0, "device": "gpu",
        "particles": pc, **kw})


@pytest.mark.parametrize("cfg, msg", [
    (_config(device="cpu"), "device='gpu'"),
    (_config(grain_pool=5), "rigid grains and particles"),
    (_config(material="coarse_rock"), "rocky"),
    (_config(name="dozer"), "no machine"),
    (_config(ParticleTool("unload")), "not for 'digger'"),
    (_config(name="truck"), "not for 'truck'"),
    (_config(device="cuda"), "'cpu' or 'gpu'"),
    (_config(psize=0.2), "cannot hold particles"),
    (_config(machines=LOADER, psize=0.2), "must not be smaller than a particle"),
    (_config(machines=LOADER, psize=0.2, grid_density=5.0, physics_hz=20,
             cell=0.1), "substeps are not"),
    (_config(REGION, machines=LOADER, resistance="wedge"), "already resist its bucket"),
], ids=lambda v: v if isinstance(v, str) else "")
def test_what_a_scene_with_particles_refuses(cfg, msg):
    with pytest.raises(ValueError, match=msg):
        MachineScene(cfg)


def _two_tools(a: ParticleTool, b: ParticleTool, second="loader", **kw):
    cfg = _config(machines=(MachineEntry("digger", "cad_backhoe", (0.0, 0.0, 0.0)),
                            MachineEntry("loader", "cad_wl", (12.0, 0.0, 180.0)),
                            MachineEntry("truck", "cad_truck", (0.0, 8.0, 0.0))), **kw)
    return replace(cfg, particles=replace(cfg.particles, tools={"digger": a, second: b}))


@pytest.mark.parametrize("b, second, msg", [
    (ParticleTool("unload"), "truck", "cannot share"),
    (ParticleTool("region", region=(4.0, -1.0, 6.0, 1.0)), "loader", "overlap"),
    (ParticleTool("region", region=(5.0, -1.0, 7.5, 1.0)), "loader", "not inside"),
])
def test_what_machines_with_a_common_patch_refuse(b, second, msg):
    a = ParticleTool("region", region=(3.0, -2.0, 5.0, 2.0))
    with pytest.raises(ValueError, match=msg):
        MachineScene(_two_tools(a, b, second))


def test_several_machines_share_a_patch():
    a = ParticleTool("region", region=(3.0, -2.0, 5.0, 2.0))
    b = ParticleTool("region", region=(5.0, -2.0, 7.0, 2.0))
    parts = MachineScene(_two_tools(a, b))._particles
    assert parts.shared and [t.patch.region for t in parts.tools] == [a.region, b.region]
    assert not MachineScene(_config())._particles.shared
    with pytest.raises(ValueError, match="no machine has them"):
        cfg = _config()
        MachineScene(replace(cfg, particles=replace(cfg.particles, tools={})))


@pytest.mark.parametrize("kw", [{"scheme": "melt"}, {"scheme": "region", "start": "never"}])
def test_a_tool_names_a_known_scheme(kw):
    with pytest.raises(ValueError, match="must be one of"):
        ParticleTool(**kw)


def test_a_region_must_fit_the_budget_and_hold_material():
    tool = ParticleTool("region", start="reset")
    MachineScene(_config(tool))
    cfg = _config(tool)
    small = replace(cfg.particles, spec=replace(cfg.particles.spec, budget=10))
    with pytest.raises(ValueError, match="budget 10"):
        MachineScene(replace(cfg, particles=small))
    with pytest.raises(ValueError, match="holds no material"):
        MachineScene(replace(cfg, piles=()))


def test_a_region_that_outgrows_the_budget_in_a_run_does_not_start():
    from test_site_granular import _np_patch
    parts = MachineScene(_config(REGION, machines=LOADER))._particles
    (tool,) = parts.tools
    terrain = HeightfieldTerrain(10.0, 10.0, 0.1, (0.0, -5.0))
    parts.terrain, parts.patch = terrain, _np_patch(parts.pc.spec)
    parts._edge = lambda t: np.array([5.0, 0.0, 0.2])
    terrain.height += 1.0  # 16 m3 in the region: 128000 particles, budget 40000
    volume = terrain.total_volume()
    parts._life(tool, tool.targets())
    assert not parts.active and parts.log["region_skipped"] == {"digger": 1}
    assert terrain.total_volume() == volume
    terrain.height -= 0.8
    terrain.payload_volume = 1e-3  # material in the bucket
    parts._life(tool, tool.targets())
    assert not parts.active and parts.log["region_blocked_payload_ticks"] == {"digger": 1}
    terrain.payload_volume = 5e-7  # the rest that a dump leaves does not matter
    parts._life(tool, tool.targets())
    assert parts.active and parts.log["region_skipped"] == {"digger": 1}


@pytest.mark.parametrize("scheme, resistance", [("region", "simple"), ("cut", "wedge")])
def test_particles_that_resist_leave_the_automatic_resistance_simple(scheme, resistance):
    assert MachineScene(_config(ParticleTool(scheme))).cfg.resistance == resistance
