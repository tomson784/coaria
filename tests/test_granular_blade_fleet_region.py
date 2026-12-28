"""Two particle combinations added 2026-12-09: the dozer blade with the
hybrid "cut" scheme (`BladeFeeder`) and the fleet with the "region" scheme. No Genesis: the
particle entity is NumPy arrays (tests/test_granular_hybrid.py)."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain.granular import GranularPatchSpec
from coaria.terrain.granular_lifecycle import BladeFeeder
from coaria.terrain.granular_profile import GranularProfile, load_profile
from coaria.terrain.heightfield import BucketGeometry, BucketPose, HeightfieldTerrain

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_granular_hybrid import _np_patch

ROOT = Path(__file__).resolve().parents[1]
PS = 0.05
VP = PS ** 3


def _blade():
    """cad_dozer-like blade: envelope behind the face (x 0 .. 0.32), push mode."""
    return BucketGeometry(profile_xz=((0.0, -0.07), (0.06, -0.45), (0.32, -0.45), (0.32, 0.79),
                                      (0.06, 0.79), (0.0, 0.07)),
                          edge_xz=(0.32, -0.45), lip_xz=(0.30, 0.79), width=2.0, mode="push")


def _windrow():
    t = HeightfieldTerrain(8.0, 4.0, 0.1, (0.0, -2.0))
    for x in (3.0, 3.6):
        t.add_pile((x, 0.0), 0.8, 0.4, 0.2)
    return t


def _T(x: float, z: float = 0.45) -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = (x, 0.0, z)  # edge at (x + 0.32, 0, z - 0.45)
    return T


def test_blade_feeder_converts_the_band_in_front_keeping_the_ledger():
    t = _windrow()
    spec = GranularPatchSpec("mpm", (0.5, -1.8, 7.5, 1.8), 0.0, 2.0, PS, 30000)
    pt = _np_patch(spec)
    fd = BladeFeeder(pt, _blade(), spec.region, ahead=1.0)
    total0 = t.total_volume()
    T = _T(1.9)  # edge at x 2.22, band x 2.17 .. 3.22
    assert fd.convert(t, T) == 0  # disarmed: nothing
    fd.arm(t)
    n = fd.convert(t, T)
    assert n > 0 and pt.n_active == n and pt.check(t) == []
    assert t.total_volume() == pytest.approx(total0, rel=1e-12)
    pos = pt.entity.pos[pt.entity.active]
    # in place, in the band in front of the face, above the edge level (z 0), at rest
    assert pos[:, 0].min() >= 2.22 - 0.05 - 0.05 and pos[:, 0].max() <= 3.22 + 0.05
    assert np.all(np.abs(pos[:, 1]) <= 1.0 + 0.1 + 0.05) and pos[:, 2].min() >= PS / 2 - 1e-9
    assert np.allclose(pt.entity.vel[pt.entity.active], 0.0)
    # the band is bare now (only the sub-particle remainder spread back)
    i0, i1 = int((2.25 - t.x0) / 0.1), int((3.15 - t.x0) / 0.1)
    assert t.height[i0:i1, 15:25].max() < 0.01
    assert fd.carry < VP
    # all of them are held (in front of the face, on bare ground); nothing merges
    hold = fd.hold_fn(t, T)
    assert hold(pos).all()
    assert pt.merge(t, hold).count == 0
    # behind the face, sunk into the windrow ahead, or past the blade end: not held
    q = np.array([[2.0, 0.0, 0.05], [3.8, 0.0, 0.1], [2.6, 1.5, 0.05], [2.6, 0.0, 0.05]])
    assert hold(q).tolist() == [False, False, False, True]
    # a second call converts only what is new (nothing: the band is bare)
    assert fd.convert(t, T) == 0
    # the blade advances 0.3 m: the next strip of the windrow
    assert fd.convert(t, _T(2.2)) > 0
    assert t.total_volume() == pytest.approx(total0, rel=1e-12) and pt.check(t) == []
    # disarmed: nothing held, no payload; particles on the ground merge into T0
    rel = fd.disarm(t)
    assert rel.count == 0 and t.payload_volume == 0.0
    assert not fd.hold_fn(t, T)(pos).any()
    pt.entity.pos[pt.entity.active, 2] = PS / 2  # (the NumPy entity has no gravity)
    pt.merge(t, fd.hold_fn(t, T))
    assert pt.n_active == 0 and t.dynamic_volume == 0.0
    assert t.total_volume() == pytest.approx(total0, rel=1e-12)


def test_blade_feeder_only_above_the_edge_and_bounded_by_slots_and_domain():
    t = _windrow()
    spec = GranularPatchSpec("mpm", (0.5, -1.8, 7.5, 1.8), 0.0, 2.0, PS, 200)
    pt = _np_patch(spec)
    fd = BladeFeeder(pt, _blade(), spec.region, in_domain=lambda p: p[:, 1] < 0.5, ahead=1.0)
    fd.arm(t)
    total0 = t.total_volume()
    h0 = t.height.copy()
    T = _T(1.9, z=0.45 + 0.2)  # edge 0.2 m above the ground
    n = fd.convert(t, T)
    assert 0 < n <= 200 and pt.n_active == n
    pos = pt.entity.pos[pt.entity.active]
    assert np.all(pos[:, 1] < 0.5) and pos[:, 2].min() >= 0.2
    # below the edge level T0 is untouched; the rest of the slab went back (slots / domain)
    assert np.all(t.height >= np.minimum(h0, 0.2) - 1e-12)
    assert fd.carry > 0
    assert t.total_volume() == pytest.approx(total0, rel=1e-12) and pt.check(t) == []


def test_blade_feeder_with_the_t0_push_keeps_the_ledger():
    """T0 still runs the blade (push mode); it only finds the remainders and pushes them ahead
    into the band, where the next convert picks them up."""
    t = _windrow()
    spec = GranularPatchSpec("mpm", (0.5, -1.8, 7.5, 1.8), 0.0, 2.0, PS, 30000)
    pt = _np_patch(spec)
    geom = _blade()
    fd = BladeFeeder(pt, geom, spec.region, ahead=1.0)
    fd.arm(t)
    total0 = t.total_volume()
    x = 1.6
    for k in range(60):
        x += 0.02
        T = _T(x)
        t.interact(geom, BucketPose(T[:3, 3], T[:3, :3], np.array([1.0, 0.0, 0.0])), 0.01)
        if k % 5 == 0:
            fd.convert(t, T)
            pt.merge(t, fd.hold_fn(t, T))
        assert t.total_volume() == pytest.approx(total0, rel=1e-12) and pt.check(t) == []
    assert pt.n_active > 0 and t.payload_volume == 0.0


def test_blade_hold_band_reaches_under_the_blade_with_the_face_proxy():
    """2026-12-20 (cad_dozer `cut`, 0.05 m particles): with the proxy on the drawn face the
    hold band behind the edge ended 5 cm behind the face (0.235 m). When the blade was raised,
    particles dropped from the hollow of the face and spread back under it; those past the
    band merged into their 0.1 m T0 cell and buried the held particles in the same cell
    (centre below the raised T0 surface), which merged next, and so on through the windrow.
    The band now reaches under the whole blade (`blade_hold_behind`: behind + its depth)."""
    from dataclasses import replace

    from coaria.terrain.granular_lifecycle import blade_hold_behind
    face = ((0.30, -0.445), (0.20, -0.29), (0.135, 0.14), (0.28, 0.75))  # curves back 0.185 m
    geom = replace(_blade(), blade_face_xz=face)
    assert blade_hold_behind(_blade()) == 0.05  # no face: the chord proxy, as before
    assert blade_hold_behind(geom) == pytest.approx(0.05 + 0.32)  # the envelope x 0 .. 0.32

    def run(hold_behind):
        t = HeightfieldTerrain(4.0, 2.0, 0.1, (0.0, -1.0))
        spec = GranularPatchSpec("mpm", (0.5, -0.9, 3.5, 0.9), 0.0, 2.0, PS, 100)
        pt = _np_patch(spec)
        fd = BladeFeeder(pt, geom, spec.region, hold_behind=hold_behind)
        fd.arm(t)
        T = _T(1.68, z=0.45 + 0.6)  # raised 0.6 m; edge above x 2.0
        # one 0.1 m cell (x 1.7 .. 1.8) on the ground behind the edge: three particles 0.25 ..
        # 0.29 m behind it (spread back under the blade), one 0.22 m behind it
        pos = np.array([[1.71, -0.05, PS / 2], [1.73, -0.05, PS / 2], [1.75, -0.05, PS / 2],
                        [1.78, -0.05, PS / 2]])
        pt.spawn(t, pos, None)
        for _ in range(3):
            pt.merge(t, fd.hold_fn(t, T))
        return pt.n_active

    # band 0.235 m: the three behind merge (+3.75 cm on the cell), then the fourth, buried
    assert run(0.235) == 0
    assert run(blade_hold_behind(geom)) == 4  # under the blade: all held while armed


def test_blade_feeder_rejects_bad_options():
    pt = _np_patch(GranularPatchSpec("mpm", (0.5, -1.8, 7.5, 1.8), 0.0, 2.0, PS, 10))
    with pytest.raises(ValueError):
        BladeFeeder(pt, _blade(), (0.5, -1.8, 7.5, 1.8), ahead=0.0)
    with pytest.raises(ValueError):
        BladeFeeder(pt, _blade(), (1.0, 0.0, 0.5, 1.0))


def test_profile_allows_the_dozer_cut():
    p = GranularProfile.from_dict({"solver": "mpm", "machines": {"dozer": {"tool": "cut"}}})
    assert p.for_machine("cad_dozer", "dozer").tool == "cut"
    pytest.importorskip("yaml")
    for name, tool, psize in (("dozer_cut.yaml", "cut", 0.05), ("dozer_cut_0.1.yaml", "cut", 0.1)):
        q = load_profile(ROOT / "configs/granular" / name)
        assert q.for_machine("cad_dozer", "dozer").tool == tool and q.psize == psize
    for name, psize in (("fleet_region.yaml", 0.05), ("fleet_region_0.1.yaml", 0.1)):
        q = load_profile(ROOT / "configs/granular" / name)
        assert q.for_machine("loader", "wheel_loader").tool == "region" and q.psize == psize
        assert q.for_machine("excavator", "excavator").tool == "region"


def test_site_mapping_and_options_for_the_dozer_cut():
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_site import SiteSimulator, granular_profile_kwargs
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.cad_models import CAD_MODELS
    p = GranularProfile.from_dict({"solver": "mpm", "machines": {"dozer": {"tool": "cut"}}})
    kw = granular_profile_kwargs("cad_dozer", p)
    assert kw["granular"] == "mpm" and kw["granular_scheme"] == "cut"
    r = GranularProfile.from_dict({"solver": "mpm", "machines": {"dozer": {"tool": "region"}}})
    assert granular_profile_kwargs("cad_dozer", r)["granular_scheme"] == "region"
    if not all(m.available() for m in CAD_MODELS.values()):
        pytest.skip("assets/models machines not present")
    cfg, _ = build_scenario("cad_dozer", device="gpu", **{"motion": "kinematic", **kw})
    sim = SiteSimulator(cfg)  # no Genesis scene in __init__
    assert sim.cfg.granular_scheme == "cut" and sim._host.particles.tools[0].life.trigger.mode == "edge_in_region"
    # the truck has no tool scheme
    with pytest.raises(ValueError, match="excavator .* and the dozer"):
        cfg, _ = build_scenario("cad_truck", device="gpu", granular="mpm", granular_scheme="cut",
                                motion="kinematic")
        SiteSimulator(cfg)


# ------------------------------------------------------------------ fleet "region"
def _fleet_stub(**kw):
    from test_granular_profile import _fleet_stub as stub
    return stub(**kw)


CAD = {"excavator": "cad_backhoe", "loader": "cad_wl", "truck": "cad_truck"}


def test_fleet_region_patches_fit_their_share_of_the_budget():
    from coaria.backends.genesis_fleet import (
        LOADER_PILE,
        LOADER_Y,
        _fleet_terrain,
        default_region_patch,
    )
    p = GranularProfile.from_dict({"solver": "mpm", "budget": 65536, "machines": {
        "loader": {"tool": "region"}, "excavator": {"tool": "region"}}})
    sim = _fleet_stub(granular=p, device="gpu", **CAD)
    sim._init_granular()
    assert sim.particles and set(sim._rspecs) == {"excavator", "loader"} and not sim.feeders
    t = _fleet_terrain(sim.cfg)
    for n, sp in sim._rspecs.items():
        assert 0 < sp.required(t) <= 65536 // 2
        b = sim._gspec.region
        r = sim._gregions[n]
        assert b[0] <= r[0] and b[1] <= r[1] and b[2] >= r[2] and b[3] >= r[3]
        assert sim._lives[n].trigger.cooldown_s == 2.0
    lo = sim._gregions["loader"]
    toe = LOADER_PILE.center[0] - LOADER_PILE.radius
    assert lo[0] == pytest.approx(toe - 0.3) and toe < lo[2] <= toe + 3.3
    assert lo[1] < LOADER_Y - 1.2 and lo[3] > LOADER_Y + 1.2  # the three dig lines
    with pytest.raises(ValueError):
        default_region_patch(sim.cfg, "dozer", 1000, PS)
    with pytest.raises(ValueError, match="fits"):
        default_region_patch(sim.cfg, "loader", 1, PS)
    # mixed: the loader region, the excavator cut
    m = GranularProfile.from_dict({"solver": "mpm", "machines": {
        "loader": {"tool": "region"}, "excavator": {"tool": "cut"}}})
    sim = _fleet_stub(granular=m, device="gpu", **CAD)
    sim._init_granular()
    assert set(sim._rspecs) == {"loader"} and set(sim._gtools) == {"loader", "excavator"}


def _region_fleet(t, budget=60000):
    """Stub with the particle state of a fleet: a NumPy patch, no Genesis, no machines."""
    from types import SimpleNamespace
    p = GranularProfile.from_dict({"solver": "mpm", "budget": budget, "machines": {
        "loader": {"tool": "region"}, "excavator": {"tool": "t0"}}})
    sim = _fleet_stub(granular=p, device="gpu", **CAD)
    sim._init_granular()
    sim.terrain = t
    sim.patch = _np_patch(sim._gspec)
    sim.t = 0.0
    sim.v0 = t.total_volume()
    sim.loader = SimpleNamespace(slot=SimpleNamespace(payload_volume=0.0))
    sim.exc_slot = SimpleNamespace(payload_volume=0.0)
    for tr in sim.trucks:
        tr.load = SimpleNamespace(volume=0.0)
    return sim


def test_fleet_region_activate_release_keeps_the_ledger():
    from coaria.backends.genesis_fleet import LOADER_Y, _fleet_terrain
    t = _fleet_terrain(_fleet_stub(**CAD).cfg)
    sim = _region_fleet(t)
    total0 = t.total_volume()
    x0, _y0, x1, _y1 = sim._gregions["loader"]
    inside = np.array([x0 + 0.5, LOADER_Y, 0.2])
    # a T0 payload blocks the activation
    t.payload_volume = 0.1
    sim._region_life("loader", inside)
    assert not sim._region_active["loader"]
    t.payload_volume = 5e-7  # the residue a T0 dump leaves does not block it
    total0 += 5e-7
    sim._region_life("loader", inside)
    assert sim._region_active["loader"] and sim.patch.n_active > 0
    n = sim.patch.n_active
    assert sim.patch.check(t) == [] and t.total_volume() == pytest.approx(total0, rel=1e-12)
    assert n * VP == pytest.approx(sim.granular_log["region_converted_m3"]["loader"])
    # the bucket "holds" the particles above z 1.0 (the NumPy entity does not move them)
    sim._hold_fn = lambda name, T: (lambda p: p[:, 2] > 1.0)
    sim._gtool_targets = lambda: {"loader": np.eye(4)}  # the particle tools
    held = int((sim.patch.entity.pos[sim.patch.entity.active][:, 2] > 1.0).sum())
    assert held > 0
    sim._region_life("loader", np.array([x1 + 0.5, LOADER_Y, 0.2]))  # the edge leaves
    assert not sim._region_active["loader"] and sim.patch.n_active == 0
    assert t.payload_volume == pytest.approx(held * VP + 5e-7)
    assert sim.granular_log["region_blocked_payload_ticks"]["loader"] == 1
    assert t.total_volume() == pytest.approx(total0, rel=1e-12) and t.dynamic_volume == 0.0
    ev = [e for e in sim.granular_log["events"] if e[1] == "loader"]
    assert [e[2] for e in ev] == ["activate", "release"]
    # cooldown: no new patch at once, and not with the payload in the bucket
    sim._region_life("loader", inside)
    assert not sim._region_active["loader"]


def test_fleet_region_skips_when_slots_are_short():
    from coaria.backends.genesis_fleet import LOADER_Y, _fleet_terrain
    t = _fleet_terrain(_fleet_stub(**CAD).cfg)
    sim = _region_fleet(t)
    need = sim._rspecs["loader"].required(t)
    sim.patch.spawn(t.__class__(1.0, 1.0, 0.1, (0.0, 0.0)), np.zeros((sim._gspec.budget - need + 1,
                                                                       3)) + 9.0)
    x0 = sim._gregions["loader"][0]
    sim._region_life("loader", np.array([x0 + 0.5, LOADER_Y, 0.2]))
    assert not sim._region_active["loader"] and sim.granular_log["region_skipped"]["loader"] == 1


def test_release_selected_splits_payload_ground_and_keeps_the_rest():
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (0.0, 0.0))
    pt = _np_patch(GranularPatchSpec("mpm", (0.5, 0.5, 3.5, 3.5), 0.0, 2.6, PS, 100))
    pos = np.column_stack([np.linspace(0.6, 3.4, 30), np.full(30, 2.0), np.full(30, 0.5)])
    pt.spawn(t, pos)
    pos[:5, 2] = 1.5
    pt.entity.pos[:30] = pos
    total0 = t.total_volume()
    rel = pt.release_selected(t, lambda p: p[:, 0] < 2.0, lambda p: p[:, 2] > 1.0)
    n_sel = int((pos[:, 0] < 2.0).sum())
    assert rel.n_payload == 5 and rel.n_ground == n_sel - 5
    assert pt.n_active == 30 - n_sel and pt.check(t) == []
    assert t.total_volume() == pytest.approx(total0, rel=1e-12)
    assert pt.release_selected(t, lambda p: np.zeros(len(p), bool), lambda p: p[:, 2] > 9).count \
        == 0


def test_fleet_summary_reports_the_region_scheme():
    p = GranularProfile.from_dict({"solver": "mpm", "machines": {
        "loader": {"tool": "region"}, "excavator": {"tool": "cut"}}})
    sim = _fleet_stub(granular=p, device="gpu", **CAD)
    sim._init_granular()
    sim.patch = None
    out = sim.granular_summary()
    assert out["scheme"] == "region" and out["schemes"] == {"loader": "region",
                                                             "excavator": "cut"}
    assert out["kind"] == "mpm" and out["psize"] == 0.05
    sys.path.insert(0, str(ROOT / "scripts"))
    import video_coverage
    rep = {"models": {"excavator": "cad_backhoe", "loader": "cad_wl"}, "particle_mode": out}
    assert video_coverage.classify(rep)[:2] == ("fleet_cad", "mpm_region")
    c = GranularProfile.from_dict({"solver": "mpm", "machines": {"loader": {"tool": "cut"}}})
    sim = _fleet_stub(granular=c, device="gpu", **CAD)
    sim._init_granular()
    sim.patch = None
    rep["particle_mode"] = sim.granular_summary()
    assert rep["particle_mode"]["scheme"] == "cut"
    assert video_coverage.classify(rep)[1] == "mpm_cut"
    # the site dozer with "cut": the report's particle_mode.scheme
    site = {"machine": "cad_dozer", "granular": "mpm",
            "particle_mode": {"kind": "mpm", "scheme": "cut", "psize": 0.05}}
    assert video_coverage.classify(site)[:2] == ("cad_dozer", "mpm_cut")
