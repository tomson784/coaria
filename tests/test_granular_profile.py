"""Per-machine particle profile (coaria.terrain.granular_profile) and its mapping onto the
wheel-loader and site-machine configs. No Genesis."""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from coaria.terrain.granular_profile import (
    GranularProfile,
    MachineGranular,
    SubstepsRaisedWarning,
    canonical_kind,
    load_profile,
    mpm_substeps,
    resolve_mpm_substeps,
)

ROOT = Path(__file__).resolve().parents[1]


def test_lookup_name_kind_alias_default():
    p = GranularProfile(solver="mpm", machines={
        "loader_2": MachineGranular(tool="region"),
        "wheel_loader": MachineGranular(tool="cut"),
        "backhoe": MachineGranular(tool="cut", spawn="cut"),
        "default": MachineGranular(tool="t0"),
    })
    assert p.for_machine("loader_2", "wheel_loader").tool == "region"  # by name
    assert p.for_machine("loader_1", "wheel_loader").tool == "cut"  # by kind
    assert p.for_machine("zx", "excavator").spawn == "cut"  # by an alias of the kind
    assert p.for_machine("d1", "dozer").tool == "t0"  # default
    assert GranularProfile().for_machine("x", "dump_truck") == MachineGranular()  # T0
    assert canonical_kind("truck") == "dump_truck"


def test_carrier_is_the_old_name_of_dump_truck():
    """Contract 0.4.0: kind "carrier" still works, with a warning."""
    with pytest.warns(DeprecationWarning, match="carrier"):
        assert canonical_kind("carrier") == "dump_truck"
    with pytest.warns(DeprecationWarning, match="carrier"):
        p = GranularProfile.from_dict({"solver": "mpm", "machines": {"carrier": {"bed": "unload"}}})
    assert p.for_machine("cad_truck", "dump_truck").bed == "unload"
    with pytest.raises(ValueError, match="both"):
        GranularProfile.from_dict({"solver": "mpm", "machines": {
            "carrier": {"bed": "t0"}, "dump_truck": {"bed": "unload"}}})


@pytest.mark.parametrize("bad", [
    {"solver": "sph"},
    {"solver": "mpm", "machines": {"dozer": {"bed": "unload"}}},  # bed: trucks only
    {"solver": "mpm", "machines": {"wheel_loader": {"bed": "unload"}}},  # bed: trucks only
    {"solver": "mpm", "machines": {"dump_truck": {"tool": "cut"}}},
    {"solver": "mpm", "machines": {"excavator": {"tool": "cut", "spawn": "air"}}},
    {"solver": "mpm", "machines": {"excavator": {"tool": "cut", "speed": 1}}},
    {"solver": "t0", "machines": {"excavator": {"tool": "cut"}}},  # particles need a solver
    {"solver": "mpm", "psize": 0},
    {"solver": "mpm", "unknown": 1},
])
def test_invalid_profiles(bad):
    with pytest.raises(ValueError):
        GranularProfile.from_dict(bad)


def test_shipped_profiles_load(tmp_path):
    pytest.importorskip("yaml")
    for f in sorted((ROOT / "configs/granular").iterdir()):
        p = load_profile(f)
        assert p.solver == "mpm"
    p = load_profile(ROOT / "configs/granular/hybrid_dig.yaml")
    assert p.for_machine("wl", "wheel_loader") == MachineGranular("cut", "bucket", "t0")
    assert p.for_machine("cad_truck", "dump_truck").bed == "t0"
    # JSON round trip
    j = tmp_path / "p.json"
    j.write_text(json.dumps(p.to_dict()))
    assert load_profile(j) == p
    with pytest.raises(TypeError):
        (tmp_path / "list.json").write_text("[1, 2]")
        load_profile(tmp_path / "list.json")


def test_wheel_loader_mapping():
    pytest.importorskip("numpy")
    from coaria.backends.genesis_wl import GenesisWLConfig, apply_granular_profile
    cfg = GenesisWLConfig()
    p = GranularProfile.from_dict({"solver": "mpm", "psize": 0.04, "budget": 1000,
                                   "machines": {"wheel_loader": {"tool": "cut",
                                                                 "spawn": "cut"}}})
    c = apply_granular_profile(cfg, p)
    assert (c.granular, c.granular_scheme, c.granular_spawn) == ("mpm", "cut", "cut")
    assert (c.granular_psize, c.particle_budget) == (0.04, 1000)
    assert apply_granular_profile(cfg, GranularProfile()).granular == "t0"
    with pytest.raises(TypeError):
        apply_granular_profile(cfg, {"solver": "mpm"})


def test_site_mapping():
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_site import granular_profile_kwargs
    p = load_profile(ROOT / "configs/granular/region_first_version.json")
    kb = granular_profile_kwargs("cad_backhoe", p)
    assert kb["granular"] == "mpm" and kb["granular_scheme"] == "region"
    assert granular_profile_kwargs("cad_truck", p)["granular"] == "mpm"  # bed: unload
    assert granular_profile_kwargs("cad_dozer", p)["granular"] == "mpm"
    h = GranularProfile.from_dict({"solver": "mpm", "machines": {
        "excavator": {"tool": "cut"}, "dump_truck": {"bed": "t0"}}})
    assert granular_profile_kwargs("cad_backhoe", h)["granular_scheme"] == "cut"
    assert granular_profile_kwargs("cad_truck", h) == {"granular": "t0"}
    assert granular_profile_kwargs("cad_dozer", h) == {"granular": "t0"}
    pbd = GranularProfile.from_dict({"solver": "pbd", "machines": {"excavator": {"tool": "cut"}}})
    with pytest.raises(ValueError):
        granular_profile_kwargs("cad_backhoe", pbd)


def test_mpm_substeps_follow_the_grid():
    # Genesis 1.5.0 MPMSolver: suggested substep dt = 2e-2 * dx
    assert mpm_substeps(0.01, 10.0, 5) == 5     # 0.002 s = bound at dx 0.1
    assert mpm_substeps(0.01, 20.0, 5) == 10    # dx 0.05 -> 0.001 s
    assert mpm_substeps(0.01, 20.0, 12) == 12   # never fewer than requested
    assert mpm_substeps(0.01, 5.0, 1) == 3
    for bad in ((0.0, 10.0, 5), (0.01, 0.0, 5), (0.01, 10.0, 0)):
        with pytest.raises(ValueError):
            mpm_substeps(*bad)


def test_raised_substeps_warn_once_with_both_values():
    # user decision 2-c (2026-12-09): the raise is kept, but never silent
    import warnings
    with pytest.warns(SubstepsRaisedWarning, match="requested 2 to 5") as rec:
        assert resolve_mpm_substeps(0.01, 10.0, 2, "test_once") == 5
    assert len(rec) == 1
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert resolve_mpm_substeps(0.01, 10.0, 2, "test_once") == 5  # once per run
        assert resolve_mpm_substeps(0.01, 10.0, 5, "test_once") == 5  # not raised: silent
        assert resolve_mpm_substeps(0.01, 10.0, 7, "test_once") == 7
    with pytest.warns(SubstepsRaisedWarning, match="requested 3 to 5"):
        assert resolve_mpm_substeps(0.01, 10.0, 3, "test_once") == 5


def test_fleet_warns_on_raised_substeps():
    pytest.importorskip("numpy")
    fl = _fleet_stub(granular=GranularProfile.from_dict(
        {"solver": "mpm", "machines": {"loader": {"tool": "cut"}}}), device="gpu",
        granular_substeps=3)
    with pytest.warns(SubstepsRaisedWarning, match="genesis_fleet: .*requested 3 to 5"):
        fl._init_granular()
    assert (fl.cfg.granular_substeps, fl._substeps) == (3, 5)


def _fleet_stub(**kw):
    """OwnSceneFleet with only what _init_granular reads (no scene, no Genesis)."""
    from types import SimpleNamespace

    from coaria.backends.fleet_own_scene import OwnSceneFleet
    from coaria.backends.genesis_fleet import FleetConfig
    from coaria.backends.render_setup import quality_of
    # "simple": what "auto" stands for in the kinematic motion model (resolved in __init__)
    cfg = FleetConfig(**{"motion": "kinematic", "resistance": "simple", **kw})
    sim = OwnSceneFleet.__new__(OwnSceneFleet)
    sim.cfg, sim.quality, sim.dt = cfg, quality_of(cfg), 1.0 / cfg.physics_hz
    sim.trucks = [SimpleNamespace(name="truck_a"), SimpleNamespace(name="truck_b")]
    return sim


def test_fleet_particle_options_are_validated():
    pytest.importorskip("numpy")
    from coaria.backends.genesis_fleet import default_granular_region

    def prof(**m):
        return GranularProfile.from_dict({"solver": "mpm", "grid_density": 20,
                                          "machines": m})
    sim = _fleet_stub(granular=None)
    sim._init_granular()
    assert sim.particles is False and sim.proxies == {}
    # t0 everywhere: no particle tools, nothing to build
    sim = _fleet_stub(granular=prof(excavator={"tool": "t0"}, loader={"tool": "t0"}),
                      device="gpu")
    sim._init_granular()
    assert sim._gtools == {} and sim.particles is False
    # tool "region" is offered since 2026-12-09 (tests/test_granular_blade_fleet_region.py)
    bad = [(prof(excavator={"tool": "region"}), "cpu", ValueError),
           (prof(excavator={"tool": "cut"}, dump_truck={"bed": "unload"}), "gpu", ValueError),
           (prof(excavator={"tool": "cut"}), "cpu", ValueError),
           ({"solver": "mpm"}, "gpu", TypeError)]
    for p, dev, err in bad:
        with pytest.raises(err):
            _fleet_stub(granular=p, device=dev)._init_granular()
    # both tools cut: one box around both regions, substeps raised to the grid's bound
    sim = _fleet_stub(granular=prof(excavator={"tool": "cut"}, loader={"tool": "cut"}),
                      device="gpu")
    sim._init_granular()
    assert set(sim._gtools) == {"excavator", "loader"}
    assert sim._substeps == 10
    ex, lo = (default_granular_region(sim.cfg, n) for n in ("excavator", "loader"))
    b = sim._gspec.region
    assert b[0] <= min(ex[0], lo[0]) and b[1] <= min(ex[1], lo[1])
    assert b[2] >= max(ex[2], lo[2]) and b[3] >= max(ex[3], lo[3])
    with pytest.raises(ValueError):
        default_granular_region(sim.cfg, "dozer")
