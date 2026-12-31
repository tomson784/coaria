"""Ground that can be dug as a setting of a scene (`dig_area`, `ground_soil`;
`coaria.terrain.dig_area`): values, run script, configuration files, drawing and the built-in motion
that digs a trench. No Genesis scene, no ROS."""
import warnings

import pytest

np = pytest.importorskip("numpy")

from test_resistance_option import ROOT, _needs, _refused, _script

from coaria import sim_config as S
from coaria.terrain.dig_area import (
    PitWatch,
    check_dig_area,
    dig_area_report,
    dig_rectangle,
    open_dig_area,
)
from coaria.terrain.firm import scene_firm_soil
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

SOIL = MATERIALS["soil"]
AREA = (3.0, 0.0, 5.0, 3.0, 2.0)
TYPED = ("--material", "soil", "--dig-area", *(f"{v:g}" for v in AREA))
FILE = ROOT / "configs/sim/dig_area.toml"


def ground(area=AREA, soil="firm"):
    t = HeightfieldTerrain(14.0, 10.0, 0.1, (-4.0, -5.0), SOIL)
    open_dig_area(t, area, soil)
    return t


def dig(t, x, y, depth):
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    q = (X > x[0]) & (X < x[1]) & (Y > y[0]) & (Y < y[1])
    t.height[q] = -depth
    if t.firm is not None:
        t.firm[q] = np.minimum(t.firm[q], -depth)
    t.revision += 1
    return q


# ----------------------------------------------------------------------------------- values
def test_values():
    assert check_dig_area(None) is None
    assert check_dig_area([3, 0, 5, 3, 2]) == AREA
    assert dig_rectangle(AREA) == ((0.5, 5.5), (-1.5, 1.5))
    t = ground()
    assert t.ground_wall == 1.5 and t.base[t.diggable].max() == t.base.min() == -2.0
    assert t.diggable.sum() * t.cell_area == pytest.approx(15.0)
    loose = ground(soil="loose")
    assert loose.firm is None and not loose.ground_wall


@pytest.mark.parametrize("area, soil, reason", [
    ((1, 2, 3), "firm", "must be x, y, length, width, depth"),
    ((1, 2, 3, 4, float("nan")), "firm", "must be x, y, length, width, depth"),
    ((1, 2, 3, 4, "5"), "firm", "must be x, y, length, width, depth"),
    ((1, 2, 0, 4, 5), "firm", "must be greater than 0"),
    ((1, 2, 3, 4, -5), "firm", "must be greater than 0"),
    (AREA, "hard", "ground_soil: unknown soil 'hard'"),
    (None, "hard", "ground_soil: unknown soil 'hard'")])
def test_values_that_do_not_fit(area, soil, reason):
    with pytest.raises(ValueError, match=reason):
        check_dig_area(area, soil)


def test_the_area_must_stay_inside_the_terrain():
    ground((7.4, 0.0, 5.0, 3.0, 1.0))  # up to 9.9 of 10 m
    for x in (7.5, -1.5):
        with pytest.raises(ValueError, match="must stay 0.1 m inside the terrain"):
            ground((x, 0.0, 5.0, 3.0, 1.0))


def test_firm_ground_needs_a_material_that_has_it():
    f = scene_firm_soil
    assert f(SOIL, "loose", (), None, False, "firm") is SOIL.firm
    assert f(SOIL, "loose", (), None, False, "loose") is None
    stone = MATERIALS["crushed_stone"]
    assert f(stone, "loose", (), None, False, "loose") is None
    with pytest.raises(ValueError, match="no firm soil for the ground of dig_area: use material "
                                         "soil, or ground_soil 'loose'"):
        f(stone, "loose", (), None, False, "firm")
    with pytest.raises(ValueError, match="no pile is firm .* and the ground is loose"):
        f(SOIL, "loose", (), {"swell": 1.3}, False, "loose")
    with pytest.raises(ValueError, match="cannot be combined with particles"):
        f(SOIL, "loose", (), None, True, "firm")


# ----------------------------------------------------------------------- report and warning
def test_report_and_warning():
    t, watch = ground(), PitWatch()
    assert dig_area_report(t, None, "firm", None) is None
    wheels = [("a", np.array([[-2.0, 0.0], [3.0, 0.0]])), ("b", np.array([[-2.0, 0.0]]))]
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        watch.update(t, wheels, 0.05)
        dig(t, (2.0, 4.0), (-0.5, 0.5), 0.05)  # as deep as a wheel may sink in loose soil
        watch.update(t, wheels, 0.05)
    dig(t, (2.0, 4.0), (-0.5, 0.5), 0.8)
    with pytest.warns(RuntimeWarning, match="'a' stands over a pit"):
        watch.update(t, wheels, 0.05)
    with warnings.catch_warnings():  # once per machine
        warnings.simplefilter("error")
        watch.update(t, wheels, 0.05)
    assert dig_area_report(t, AREA, "firm", watch) == {
        "area": list(AREA), "soil": "firm", "wall_m": 1.5, "deepest_m": 0.8,
        "pit_m3": pytest.approx(1.6), "over_pit_s": {"a": 0.1}}


# ----------------------------------------------------------------------------------- scenes
def test_scenes_with_it(tmp_path):
    _needs("cad_backhoe", "cad_dozer")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    from coaria.backends.site_config import Pile
    from coaria.backends.site_scenarios import build_scenario
    kw = {"material": "soil", "out_dir": str(tmp_path), "motion": "kinematic", "dig_area": AREA}
    sim = SiteSimulator(build_scenario("cad_backhoe", grain_pool=None, **kw)[0])
    assert sim.n_grains == 0  # automatic: none
    assert sim.dig_area_report()["pit_m3"] == 0 and sim.firm_soil_report()["loosened_m3"] == 0
    x, y = sim.cfg.terrain_origin
    assert not sim.cfg.piles and x <= -0.5 and y <= -2.5
    # without the setting nothing changes
    plain = SiteSimulator(build_scenario("cad_backhoe", **{**kw, "dig_area": None})[0])
    assert plain.cfg.piles and plain.terrain.diggable is None and plain.dig_area_report() is None
    with pytest.raises(ValueError, match="only for excavators, and with pit_entry for bulldozers, not 'cad_dozer'"):
        build_scenario("cad_dozer", **kw)
    for bad in ({"grain_pool": 60}, {"granular": "mpm", "device": "gpu"}):
        with pytest.raises(ValueError, match="cannot be combined"):
            SiteSimulator(build_scenario("cad_backhoe", **kw, **bad)[0])

    def scene(model="cad_backhoe", piles=(), **k):
        return MachineScene(MachineSceneConfig(
            machines=(MachineEntry("a", model, motion="kinematic"),), piles=piles,
            material="soil", out_dir=str(tmp_path), dig_area=AREA, cell=0.1, **k))
    # a loose pile on firm ground, also after a reset
    s = scene(piles=(Pile((3.0, 0.0), 1.0, 0.8, 0.0),))
    t = s.terrain
    assert t.firm_volume() == pytest.approx(15.0 * 2.0) and t.height.max() > 0.7
    dig(t, (2.0, 4.0), (-0.5, 0.5), 0.8)
    assert s.dig_area_report()["deepest_m"] == pytest.approx(0.8)
    s.connect()
    s.reset()
    assert s.dig_area_report()["deepest_m"] == 0.0
    with pytest.raises(ValueError, match="machine 'a': dig_area is only for scenes with excavators and "
                                         "dump trucks"):
        scene("cad_dozer")
    with pytest.raises(ValueError, match="dig_area cannot be combined with grains"):
        scene(grain_pool=10)
    scene(grain_pool=0)


# ---------------------------------------------------------------------------- the trench
@pytest.mark.parametrize("model, area, soil, depth", [
    ("cad_backhoe", AREA, "firm", 0.35), ("cad_backhoe20", (6.0, 0.0, 9.0, 4.0, 3.0), "firm", 0.4),
    ("cad_backhoe", AREA, "loose", 0.2)])
def test_the_built_in_motion_digs_a_trench(tmp_path, model, area, soil, depth):
    _needs(model)
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, policy = build_scenario(model, cycles=2, material="soil", motion="kinematic",
                                 dig_area=area, ground_soil=soil, out_dir=str(tmp_path))
    sim = SiteSimulator(cfg)
    start, st = sim.terrain.total_volume(), sim.state()
    for _ in range(20 * 70):
        sim.send(policy.act(st))
        st = sim.step(5)
        if policy.phase == "done":
            break
    r = sim.dig_area_report()
    assert policy.phase == "done" and not policy.timeouts
    assert r["deepest_m"] > depth and r["pit_m3"] > 0.1 and r["over_pit_s"] == {}
    assert sim.terrain.total_volume() == pytest.approx(start, rel=1e-9)
    assert sim.terrain.height.max() > 0.1  # the heap beside the trench


def test_a_swing_that_does_not_arrive_is_reported_once():
    _needs("cad_backhoe")
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.site_commands import SiteState
    policy = build_scenario("cad_backhoe", material="soil", dig_area=AREA)[1]
    q = {"swing": 1.0, "boom": 0.0, "arm": 0.0, "bucket": 0.0}
    for k in range(20 * 62):
        policy.act(SiteState(t=0.05 * k, x=0.0, y=0.0, yaw=0.0, v=0.0, joints=q,
                             conveyor_on=False))
        if policy.phase == "penetrate":
            break
    assert [p for p, _ in policy.timeouts] == ["to_dig"]


def test_a_machine_package(monkeypatch):
    _needs("cad_backhoe")
    import dataclasses

    from coaria.backends import site_scenarios as D
    from coaria.backends.site_config import SiteConfig
    from coaria.robots.site_machines import site_machine
    common = {"machine": "cad_backhoe", "material": "soil", "motion": "kinematic"}
    over = {"size": 0.8, "dump_z": 1.2, "dig_speed": 0.2}  # its size does not scale the lengths
    cfg, dig = D._excavator_scenario("cad_backhoe", site_machine("cad_backhoe"), common, "", 2, 1.5,
                                     over)
    assert isinstance(cfg, SiteConfig)
    sc = D._trench_scenario(dataclasses.replace(cfg, dig_area=(4.0, 0.0, 7.0, 4.0, 2.0)), dig, 1.5,
                            over)[1].sc
    assert sc.reach == pytest.approx((5.4, 3.75)) and sc.depth == pytest.approx(1.5)
    assert (sc.dump_z, sc.dig_speed, sc.size) == (1.2, 0.2, 0.8)


def test_an_area_without_the_trench(monkeypatch, tmp_path, capsys):
    _needs("cad_backhoe")
    from coaria.backends.site_scenarios import build_scenario
    for x, length in ((3.05, 1.1), (1.9, 3.4)):  # exactly the limits of the message
        build_scenario("cad_backhoe", material="soil", dig_area=(x, 0.0, length, 3.0, 2.0))[1].check()
    far = ("--material", "soil", "--dig-area", "9", "0", "3", "3", "1")
    err = _refused(monkeypatch, tmp_path, capsys, S.SITE, *far)
    assert "dig_area does not hold the trench of the built-in motion of cad_backhoe" in err
    assert "Traceback" not in err
    cfg, _ = _script(monkeypatch, tmp_path, S.SITE, *far, "--policy", "idle")
    assert cfg.dig_area == [9.0, 0.0, 3.0, 3.0, 1.0]


# ------------------------------------------------------------------- run script and files
def test_options(monkeypatch, tmp_path, capsys):
    _needs("cad_backhoe", "cad_dozer")
    cfg, settings = _script(monkeypatch, tmp_path, S.SITE)
    assert cfg.dig_area is None and "dig_area" not in settings["world"]
    assert "ground_soil" not in settings["method"]
    cfg, settings = _script(monkeypatch, tmp_path, S.SITE, *TYPED)
    assert (tuple(cfg.dig_area), cfg.ground_soil) == (AREA, "firm")
    assert settings["world"]["dig_area"] == list(AREA)
    # the written settings give the same scene
    again = tmp_path / "again.toml"
    again.write_text(S._toml(settings))
    assert _script(monkeypatch, tmp_path, S.SITE, "--config", str(again))[0] == cfg
    cfg, settings = _script(monkeypatch, tmp_path, S.SITE, *TYPED, "--ground-soil", "loose")
    assert cfg.ground_soil == settings["method"]["ground_soil"] == "loose"
    assert _script(monkeypatch, tmp_path, S.SITE, *TYPED, "--swell", "1.4")[0].firm_soil == {
        "swell": 1.4}
    for argv, reason in (
            (("--ground-soil", "loose"), "--ground-soil: there is no --dig-area"),
            (TYPED[2:], "'crushed_stone' has no firm soil for the ground of dig_area"),
            ((*TYPED, "--pile-soil", "firm"), "the scene has no pile of it"),
            ((*TYPED, "--grains", "20"), "cannot be combined with grains"),
            ((*TYPED, "--machine", "cad_dozer"), "only for excavators, and with pit_entry for bulldozers, not 'cad_dozer'"),
            ((*TYPED[:-1], "0"), "must be greater than 0"),
            ((*TYPED, "--ground-soil", "loose", "--swell", "1.4"), "the ground is loose")):
        err = _refused(monkeypatch, tmp_path, capsys, S.SITE, *argv).splitlines()[-1]
        assert err.startswith(f"{S.SITE}: error: ") and reason in err, err


def test_the_shipped_file_and_typed_options(monkeypatch, tmp_path, capsys):
    _needs("cad_backhoe")
    script, args = S.script_for(str(FILE), [])
    cfg, _ = _script(monkeypatch, tmp_path, script, *args)
    assert (script, tuple(cfg.dig_area), cfg.ground_soil) == (S.SITE, AREA, "firm")
    path = tmp_path / "a.toml"
    path.write_text(FILE.read_text().replace("# swell ", "swell "))
    capsys.readouterr()
    # the ground stays firm: the values are used
    cfg, _ = _script(monkeypatch, tmp_path, script, "--config", str(path), "--pile-soil", "loose")
    assert cfg.firm_soil == {"swell": 1.25} and not capsys.readouterr().err
    cfg, _ = _script(monkeypatch, tmp_path, script, "--config", str(path), "--ground-soil", "loose")
    assert (cfg.ground_soil, cfg.firm_soil) == ("loose", None)
    assert "method.swell = 1.25 is not used with --ground-soil loose" in capsys.readouterr().err


@pytest.mark.parametrize("value", ["[1.0, 2.0]", "[3.0, 0.0, 5.0, 3.0, 0.0]", '"3 0 5 3 2"',
                                   "[3.0, 0.0, 5.0, true, 2.0]"])
def test_values_of_a_file(tmp_path, value):
    path = tmp_path / "a.toml"
    path.write_text(FILE.read_text().replace("[3.0, 0.0, 5.0, 3.0, 2.0]", value))
    with pytest.raises(S.ConfigError, match=r"world.dig_area must be \[x, y, length, width, "):
        S.read(str(path))


@pytest.mark.parametrize("layout, model", [("truck_loading", "cad_wl"), ("single_machine", "cad_wl")])
def test_other_scenes_do_not_take_it(tmp_path, layout, model):
    path = tmp_path / "a.toml"
    truck = '[[machines]]\nname = "t"\nmodel = "cad_truck"\n' if layout == "truck_loading" else ""
    pose = "pose = { x = 0, y = 0 }\n" if layout == "free" else ""
    path.write_text(f'format = "{S.FORMAT}"\n[world]\nlayout = "{layout}"\nmaterial = "soil"\n'
                    f'dig_area = [3.0, 0.0, 5.0, 3.0, 2.0]\n[[machines]]\nname = "a"\n'
                    f'model = "{model}"\n{pose}{truck}')
    with pytest.raises(S.ConfigError, match="world.dig_area is not used"):
        S.script_for(str(path), [])


# ---------------------------------------------------------------------------------- drawing
def test_tiles_replace_the_floor():
    pytest.importorskip("trimesh")
    from coaria.backends import scene_assets as A
    whole = (slice(None), slice(None))
    plain = HeightfieldTerrain(14.0, 10.0, 0.1, (-4.0, -5.0), SOIL)
    assert A.floor_hole(plain) is None and not A.terrain_tile_arrays(plain, whole)[3].any()
    t = ground()
    x0, x1, y0, y1 = A.floor_hole(t)
    assert (x0, x1, y0, y1) == pytest.approx((0.45, 5.55, -1.55, 1.55))
    Z, mask = A.terrain_tile_arrays(t, whole)[2:]
    assert np.array_equal(mask, t.diggable) and np.allclose(Z[mask], A.FLOOR_Z)
    q = dig(t, (2.0, 4.0), (-0.5, 0.5), 0.8)
    Z = A.terrain_tile_arrays(t, whole)[2]
    assert np.allclose(Z[q], -0.78) and np.allclose(Z[t.diggable & ~q], A.FLOOR_Z)
    for field in ("pit", "river"):
        meshes = A.field_scenery(field, (3.0, 0.0), 0, [], hole=(x0, x1, y0, y1))
        full = A.field_scenery(field, (3.0, 0.0), 0, [])
        assert meshes[1].area == pytest.approx(full[1].area - (x1 - x0) * (y1 - y0), rel=0.01)
        c = meshes[1].triangles_center
        assert not ((c[:, 0] > x0) & (c[:, 0] < x1) & (c[:, 1] > y0) & (c[:, 1] < y1)).any()
        assert np.array_equal(meshes[0].vertices, full[0].vertices)
        # the colours at the cells are those of the floor around the area
        col = A.floor_colors(field, (3.0, 0.0), 0, t.xs, t.ys)
        assert col.shape == (*t.height.shape, 3)


def test_the_checkered_ground_without_scenery():
    pytest.importorskip("trimesh")
    from coaria.backends import scene_assets as A
    x0, x1, y0, y1 = hole = A.floor_hole(ground())
    m = A.checker_floor(hole)
    size = m.bounds[1] - m.bounds[0]
    assert (size[:2] > 120).all() and size[2] == 0
    assert m.area == pytest.approx(size[0] * size[1] - (x1 - x0) * (y1 - y0))
    assert (m.face_normals[:, 2] > 0.99).all() and len(np.unique(m.visual.vertex_colors, axis=0)) == 2


def test_a_tile_beside_a_dug_cell_is_drawn_again():
    pytest.importorskip("trimesh")
    from coaria.backends.scene_assets import TerrainTiles
    h = np.zeros((65, 33))
    for beside, want in ((False, ["terrain_1"]), (True, ["terrain_0", "terrain_1"])):
        tiles = TerrainTiles(h.shape)
        tiles.dirty(h, beside)
        g = h.copy()
        g[33, 5] = -0.5  # the first tile ends at cell 32
        assert [k for k, _ in tiles.dirty(g, beside)] == want
        assert tiles.dirty(g, beside) == []


def test_the_colour_of_ground_that_is_dug_and_not_dug():
    from coaria.backends.parts.scene_draw import _colour_base
    plain = HeightfieldTerrain(14.0, 10.0, 0.1, (-4.0, -5.0), SOIL)
    assert _colour_base(plain) is plain.base
    for soil in ("firm", "loose"):
        t = ground(soil=soil)
        assert np.allclose(t.height - _colour_base(t), 0.0)
        q = dig(t, (2.0, 4.0), (-0.5, 0.5), 0.8)
        d = t.height - _colour_base(t)
        X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
        beside = ((X > 1.9) & (X < 4.1) & (Y > -0.5) & (Y < 0.5)) \
            | ((X > 2.0) & (X < 4.0) & (Y > -0.6) & (Y < 0.6))  # the edge of the walls
        assert beside.sum() == q.sum() + 60
        assert (d[beside] > 0.05).all() and np.allclose(d[~beside], 0.0)
