"""Machines that go down into the ground that can be dug (`pit_entry`, `dig_ramp`;
`coaria.terrain.pit_entry`): what carries them, settings, run scripts and the sample motion. No
Genesis scene, no ROS."""
import copy
import math
import pickle
import warnings

import pytest

np = pytest.importorskip("numpy")

from test_resistance_option import ROOT, _needs, _refused, _script

from coaria import sim_config as S
from coaria.terrain import pit_entry as P
from coaria.terrain.dig_area import PitWatch, check_pit_entry, dig_area_report, open_dig_area
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

SOIL = MATERIALS["soil"]
AREA = (6.0, 0.0, 12.0, 6.0, 1.0)  # x 0 to 12, y -3 to 3
FILE = ROOT / "configs/sim/pit_entry.toml"
TYPED = ("--material", "soil", "--dig-area", *(f"{v:g}" for v in AREA))


def ground(ramp=None, pit_entry=True, soil="firm"):
    t = HeightfieldTerrain(20.0, 12.0, 0.1, (-4.0, -6.0), SOIL)
    open_dig_area(t, AREA, soil, pit_entry, ramp)
    return t


def dig(t, x, y, depth):
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    q = (X > x[0]) & (X < x[1]) & (Y > y[0]) & (Y < y[1])
    t.height[q] = -depth
    if t.firm is not None:
        t.firm[q] = np.minimum(t.firm[q], -depth)
    t.revision += 1


def pit():
    t = ground()
    dig(t, (2.0, 10.0), (-2.0, 2.0), 1.0)
    return t


# ----------------------------------------------------------------------- what carries machines
def test_without_it_nothing_changes():
    t = ground(pit_entry=False)
    dig(t, (2.0, 10.0), (-2.0, 2.0), 1.0)
    assert t.pit_box is None and t.carrying_height is t.height and t.support_floor == 0.0
    assert t.support_heights_at(np.array([6.0]), np.array([0.0]))[0] == 0.0
    assert P.pit_way(t, 1.0, 0.0) == {} and not P.floor_open(t, np.array([6.0]), np.zeros(1)).any()
    with pytest.raises(ValueError, match="no ground can be dug"):
        HeightfieldTerrain(5.0, 5.0, 0.1).enter_pits()


def test_machines_stand_on_the_bottom_and_on_ramps():
    t = ground(ramp=4.0)
    assert t.pit_box == pytest.approx((0.0, 12.0, -3.0, 3.0))
    x = np.array([-1.0, 2.0, 6.0, 10.0, 13.0, 99.0])
    want = [0.0, -0.5, -1.0, -0.5, 0.0, 0.0]
    for way in (None, (1.0, 0.0)):
        assert t.support_heights_at(x, 0 * x, way) == pytest.approx(want, abs=0.03)
    assert dig_area_report(t, AREA, "firm", PitWatch())["pit_m3"] == pytest.approx(
        6.0 * (12.0 - 4.0), rel=0.02)
    assert t.total_volume() == pytest.approx(HeightfieldTerrain.total_volume(ground(ramp=4.0)))


def test_walls_carry_like_slopes():
    t = pit()
    line = np.arange(-1.0, 13.0, 0.02)
    along = t.support_heights_at(line, 0 * line, (1.0, 0.0))
    assert along.min() == -1.0 and along.max() == 0.0
    # nearest cells: the height of neighbours differs by the slope over a cell at most
    assert np.abs(along[5:] - along[:-5]).max() <= P.SUPPORT_SLOPE * 0.1 + 1e-9
    side = t.support_heights_at(line, 0 * line, (0.0, 1.0))  # the wall is before the machine
    assert np.abs(side[5:] - side[:-5]).max() <= P.SIDE_SLOPE * 0.1 + 1e-9
    # beside a wall that runs along the way: level ground half a metre from it
    y = np.full(line.shape, 1.4)
    inside = (line > 5) & (line < 7)
    assert np.allclose(t.support_heights_at(line, y, (1.0, 0.0))[inside], -1.0)
    # soil above the ground stays as steep as it is
    t.height[t.xs > 14.0] = 0.8
    t.revision += 1
    assert t.support_heights_at(np.array([13.9, 14.1]), np.zeros(2), (1.0, 0.0)).tolist() == [0.0, 0.8]


def test_it_follows_the_digging_and_copies():
    t = pit()
    at = (np.array([6.0]), np.array([0.0]))
    first = t.carrying_height
    assert t.carrying_height is first and t.support_heights_at(*at)[0] == -1.0
    dig(t, (4.0, 8.0), (-1.0, 1.0), 0.6)
    assert t.support_heights_at(*at)[0] == pytest.approx(-0.6)
    for other in (copy.deepcopy(t), pickle.loads(pickle.dumps(t))):
        assert other.pit_box == t.pit_box and np.array_equal(other.carrying_height, t.carrying_height)


@pytest.mark.parametrize("tracks", [False, True])
def test_numba_and_numpy_give_the_same(monkeypatch, tracks):
    pytest.importorskip("numba")
    t = pit()
    if tracks:
        t.enter_pits(tracks_press=True)
        t.height[(t.xs > 3.0) & (t.xs < 6.0)] += 0.2
    dig(t, (5.0, 6.0), (-3.0, 0.5), 0.45)
    t.height[(t.xs > 12.5) & (t.xs < 14.0)] = 0.5
    t.revision += 1
    r = np.random.default_rng(3)
    x, y = r.uniform(-5, 17, 400), r.uniform(-7, 7, 400)
    a = r.uniform(-math.pi, math.pi, 400)
    s, lat = np.linspace(-0.9, 0.9, 9), np.array([-0.2, 0.0, 0.2])

    def results():
        t._carrying = {}
        way = np.cos(a), np.sin(a)
        return (t.carrying(tracks), t.support_heights_at(x, y, way, tracks),
                *P.support_lines(t, x, y, *way, s, lat, tracks, one_slope=tracks))
    fast = results()
    monkeypatch.setattr(P, "_NB", {"cones": P._np_cones, "way": P._np_way, "lines": None})
    for one, two in zip(fast, results(), strict=True):
        assert np.allclose(one, two, atol=1e-12, rtol=0)


def test_tracks_press_through_loose_soil():
    t = ground(ramp=4.0)
    t.enter_pits(tracks_press=True)
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    for x, spilled in ((5.0, 0.2), (7.0, 0.5)):
        t.height[(abs(X - x) < 0.5) & (abs(Y) < 1.0)] += spilled
    t.revision += 1
    x, y = np.array([5.0, 7.0, 6.0]), np.zeros(3)
    assert t.support_heights_at(x, y) == pytest.approx([-0.8, -0.5, -1.0])  # wheels: on the surface
    assert t.support_heights_at(x, y, tracks=True) == pytest.approx([-1.0, -0.8, -1.0])  # 0.3 m at most
    assert copy.deepcopy(t).tracks_press
    t.enter_pits()
    assert t.support_heights_at(x, y, tracks=True) == pytest.approx([-0.8, -0.5, -1.0])
    with pytest.raises(ValueError, match="no firm soil"):
        ground(soil="loose").enter_pits(tracks_press=True)


def test_one_slope_for_both_tracks():
    t = ground(ramp=4.0)
    s, lat = np.linspace(-0.9, 0.9, 9), np.zeros(1)
    # one track on the ramp, the other on the bottom
    at = np.array([2.0, 6.0]), np.zeros(2), np.ones(2), np.zeros(2), s, lat
    each, both = P.support_lines(t, *at), P.support_lines(t, *at, one_slope=True)
    assert each[0] == pytest.approx([-0.25, 0.0], abs=0.02)
    assert both[0] == pytest.approx([each[0].mean()] * 2)
    assert np.all(both[1] >= each[1] - 1e-9) and both[2] == pytest.approx(each[2])


def test_wheel_boxes_and_track_plates():
    from coaria.backends.parts.wheel_support import wheel_support_poses
    from coaria.backends.site_physical import PIT_RISE, track_plate_poses
    t = ground(ramp=4.0)
    pos = np.array([[-3.0, 0, 0], [-1.0, 0, 0], [2.0, 0, 0], [6.0, 0, 0]])
    quat = np.tile([math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0], (4, 1))  # axle along -y
    active, top, _, q = wheel_support_poses(t, pos, quat)
    assert active.tolist() == [False, True, True, True]  # out before the floor ends
    assert top[1:] == pytest.approx([0.0, -0.5, -1.0], abs=0.04)
    assert 2 * abs(math.asin(q[2, 2] if abs(q[2, 2]) > abs(q[2, 1]) else q[2, 1])) \
        == pytest.approx(math.atan(0.25), abs=0.03)

    def plates(x, prev):
        T = np.eye(4)
        T[0, 3] = x
        return track_plate_poses(t, T, 2.0, 0.5, 3.0, 0.5, 0.05, np.full(2, prev), 0.002,
                                 lambda k: (-50.0, 0.0, -3.0))
    assert not plates(-3.5, 0.0)[0].any()
    active, top, *_, target = plates(6.0, 0.0)
    assert active.all() and top == pytest.approx([-1.0, -1.0]) and target == pytest.approx(top)
    T = np.eye(4)  # an infinite threshold: plates in the pit only, not on this heap
    T[0, 3] = 16.0
    t.height[t.xs > 14.5] = 0.5
    t.revision += 1
    assert not track_plate_poses(t, T, 2.0, 0.5, 3.0, 0.5, math.inf, np.zeros(2), 0.002,
                                 lambda k: (-50.0, 0.0, -3.0))[0].any()
    top = plates(6.0, -1.2)[1]  # below: it rises, not faster than PIT_RISE
    assert top == pytest.approx([-1.2 + PIT_RISE] * 2)


def test_boxes_stay_where_that_carries_the_same():
    q = np.array([[1.0, 0.0, 0.0, 0.0]])
    c = np.array([[1.0, 2.0, -0.5]])
    h = P.SupportHold(0.3)
    assert h.moved(c, q) and not h.moved(c + [[0.2, 0.0, 0.0]], q)
    assert h.moved(c + [[0.31, 0.0, 0.0]], q)  # it is there now
    assert not h.moved(c + [[0.31, 0.0, 0.0]], q)
    assert h.moved(c + [[0.31, 0.11, 0.0]], q)  # across
    assert h.moved(c + [[0.31, 0.11, 0.001]], q)  # another plane
    tilt = np.array([[math.cos(0.001), 0.0, math.sin(0.001), 0.0]])
    assert h.moved(c + [[0.31, 0.11, 0.001]], tilt)
    h.forget()
    assert h.moved(c + [[0.31, 0.11, 0.001]], tilt)


# ----------------------------------------------------------------------------------- values
@pytest.mark.parametrize("area, entry, ramp, reason", [
    (None, True, None, "needs ground that can be dug"), (AREA, False, 4.0, "dig_ramp needs pit_entry"),
    (AREA, True, 2.9, "must be 3 or more"), (AREA, True, float("nan"), "must be 3 or more"),
    (AREA, True, 6.1, "two ramps of 6.1 m do not fit the dig_area of 12 m length and 1 m depth")])
def test_values_that_do_not_fit(area, entry, ramp, reason):
    with pytest.raises(ValueError, match=reason):
        check_pit_entry(area, entry, ramp)
    check_pit_entry(AREA, True, 6.0)


@pytest.mark.parametrize("entry, support, soil, reason", [
    (True, "deep", "firm", "unknown value 'deep'"), (False, "firm", "firm", "needs pit_entry"),
    (True, "firm", "loose", "needs firm ground")])
def test_track_support_that_does_not_fit(entry, support, soil, reason):
    with pytest.raises(ValueError, match=reason):
        check_pit_entry(AREA, entry, None, support, soil)
    check_pit_entry(AREA, True, None, "firm")


def test_the_report_names_the_time_on_walls():
    t, watch = pit(), PitWatch()
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        watch.update(t, [("a", np.array([[6.0, 0.0]]))], 0.05)
    with pytest.warns(RuntimeWarning, match="'a' crosses a wall of a pit"):
        watch.update(t, [("a", np.array([[2.05, 0.0]]))], 0.05)
    r = dig_area_report(t, AREA, "firm", watch)
    assert r["over_wall_s"] == {"a": 0.05} and "over_pit_s" not in r


# ----------------------------------------------------------------------------------- scenes
def config(tmp_path, *machines, **kw):
    from coaria.backends.machine_scene import MachineEntry, MachineSceneConfig
    kw = {"dig_area": AREA, "pit_entry": True, "dig_ramp": 4.0,
          "terrain_origin": (-12.0, -8.0), "terrain_size": (36.0, 16.0), **kw}
    return MachineSceneConfig(machines=tuple(MachineEntry(*m, motion="kinematic")
                                             for m in machines), material="soil", cell=0.1,
                              out_dir=str(tmp_path), **kw)


@pytest.mark.parametrize("model", ["cad_wl", "cad_dozer", "cad_truck", "cad_backhoe20"])
def test_a_machine_drives_through_the_pit(tmp_path, model):
    _needs(model)
    from coaria.backends.machine_scene import MachineScene
    from coaria.backends.site_scenarios import pit_routes
    from coaria.policies.pit_drive import PitDrive
    scene = MachineScene(config(tmp_path, ("a", model, (-6.0, 0.0, 0.0)),
                                dig_area=(8.0, 0.0, 16.0, 6.0, 1.0)))
    scene.connect()
    m = scene.machines["a"]
    policy = PitDrive({"a": m.schema}, pit_routes(scene.cfg))
    volume, first, z = scene.total_volume(), m.unit.base_T()[2, 3], []
    with warnings.catch_warnings():
        warnings.simplefilter("error", RuntimeWarning)  # no wall
        for _ in range(20 * 60):
            for name, cmd in policy.act(scene.observe()).items():
                scene.machines[name].send_command(cmd)
            scene.step(5)
            z.append(m.unit.base_T()[2, 3] - first)
            if policy.done:
                break
    assert policy.done and m.unit.base_T()[0, 3] > 16.0
    assert min(z) == pytest.approx(-1.0, abs=0.05) and z[-1] == pytest.approx(0.0, abs=0.02)
    assert scene.total_volume() == pytest.approx(volume, rel=1e-9)


def test_wheels_stay_on_loose_soil_that_tracks_press_through(tmp_path):
    _needs("cad_truck", "cad_backhoe20")
    from coaria.backends.machine_scene import MachineScene
    scene = MachineScene(config(tmp_path, ("t", "cad_truck", (-6.0, 4.0, 0.0)),
                                ("e", "cad_backhoe20", (-6.0, -4.0, 0.0)), track_support="firm"))
    scene.connect()
    for _ in range(2):  # also after a reset
        scene.reset()
        t = scene.terrain
        assert t.tracks_press
        t.height += 0.2
        t.revision += 1
        for name, z in (("t", 0.2), ("e", 0.0)):
            u = scene.machines[name].unit
            u.place_base(t)
            assert u.gt.base_z == pytest.approx(z, abs=0.01)


def test_machine_packages_on_wheels_are_not_on_tracks():
    from types import SimpleNamespace as N

    from coaria.robots.site_machines import on_tracks
    for kind, extra, tracks in (("dump_truck", {}, False), ("dozer", {}, True),
                                ("custom", {"locomotion": {"type": "wheels"}}, False),
                                ("custom", {"locomotion": {"type": "tracks"}}, True)):
        assert on_tracks(N(kind=kind, extra=extra)) is tracks


def test_scenes_that_do_not_fit(tmp_path):
    _needs("cad_wl")
    from coaria.backends.machine_scene import MachineScene
    from coaria.backends.site_scenarios import pit_routes
    inside = config(tmp_path, ("a", "cad_wl", (6.0, 0.0, 0.0)))
    with pytest.raises(ValueError, match="'a': starts in the pit of dig_area"):
        MachineScene(inside)
    beside = ("a", "cad_wl", (-6.0, 0.0, 0.0))
    with pytest.raises(ValueError, match=r"not 'cad_wl' \(others need pit_entry\)"):
        MachineScene(config(tmp_path, beside, pit_entry=False, dig_ramp=None))
    with pytest.raises(ValueError, match="cannot be combined with grains"):
        MachineScene(config(tmp_path, beside, grain_pool=10))
    with pytest.raises(ValueError, match="needs machines that go down"):
        pit_routes(config(tmp_path, beside, pit_entry=False, dig_ramp=None))
    for pose in ((-6.0, 0.0, math.pi), (-6.0, 5.0, 0.0), (-6.0, 0.0, 0.5)):
        with pytest.raises(ValueError, match="no machine starts beside an end of dig_area"):
            pit_routes(config(tmp_path, ("a", "cad_wl", pose)))
    back = pit_routes(config(tmp_path, ("a", "cad_wl", (18.0, 0.0, math.pi)),
                             ("b", "cad_wl", (-6.0, 5.5, 0.0))))
    assert list(back) == ["a"] and (back["a"].middle, back["a"].end) == pytest.approx((12.0, 23.0))


# --------------------------------------------------------------------- thin cuts of a bulldozer
CUT = {"material": "soil", "motion": "kinematic", "dig_area": (9.0, 0.0, 12.0, 5.0, 1.0),
       "pit_entry": True, "track_support": "firm"}


def test_a_bulldozer_cuts_the_ground_in_layers(tmp_path):
    _needs("cad_dozer")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, policy = build_scenario("cad_dozer", cycles=9, out_dir=str(tmp_path), **CUT)
    assert policy.sc.passes == 2 and not cfg.piles
    policy.check()
    sim = SiteSimulator(cfg)
    assert sim.terrain.tracks_press
    X, Y = np.meshgrid(sim.terrain.xs, sim.terrain.ys, indexing="ij")
    volume, depth = sim.terrain.total_volume(), []
    for _ in range(20 * 90):
        k = policy.k
        sim.send(policy.act(sim.state()))
        sim.step(5)
        if policy.k > k:
            level = -sim.terrain.height[(abs(X - 9.0) < 4.0) & (abs(Y) < 1.0)]
            depth.append(np.median(level))
            assert level.max() < 0.1 * policy.k + 0.1
        if policy.phase == "done":
            break
    assert policy.phase == "done" and not policy.stall_retries
    assert depth == pytest.approx([0.1, 0.2], abs=0.04)
    assert sim.terrain.total_volume() == pytest.approx(volume, rel=1e-9)


def test_the_line_of_the_edge():
    _needs("cad_dozer")
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.site_commands import SiteState
    _, policy = build_scenario("cad_dozer", **CUT)
    assert [policy.line(x) for x in (2.0, 3.2, 9.0, 14.8, 16.0)] == pytest.approx(
        [0.0, -0.05, -0.1, -0.05, 0.0])
    policy.k = 1
    assert policy.line(9.0) == pytest.approx(-0.2)
    x, z = policy.edge(1.0, 0.0, 0.0, 0.0)
    up = policy.edge(1.0, 0.5, 0.1, 0.0)
    assert x > 2.0 and up[1] == pytest.approx(0.5 + math.sin(0.1) * (x - 1.0) + math.cos(0.1) * z)
    # stuck: the line of this pass goes up, also above the ground
    policy.reset()
    for i in range(20 * 30):
        policy.act(SiteState(0.05 * i, 3.0, 0.0, 0.0, 0.0, {"lift": 0.0}))
    assert policy.raised > 0.1 and policy.line(9.0) == pytest.approx(policy.raised - 0.1)
    assert policy.stall_retries[-1][1] == pytest.approx(policy.raised)


@pytest.mark.parametrize("area", [(9.0, 0.0, 3.0, 5.0, 1.0), (9.0, 0.0, 12.0, 2.0, 1.0),
                                  (4.0, 0.0, 12.0, 5.0, 1.0)])
def test_areas_that_do_not_hold_the_cut(area):
    _needs("cad_dozer")
    from coaria.backends.site_scenarios import build_scenario
    _, policy = build_scenario("cad_dozer", **{**CUT, "dig_area": area})
    with pytest.raises(ValueError, match="does not hold the cut of the built-in motion of cad_dozer"):
        policy.check()


# ------------------------------------------------------------------- run scripts and files
def test_options(monkeypatch, tmp_path, capsys):
    _needs("cad_backhoe", "cad_wl", "cad_dozer")
    cfg, settings = _script(monkeypatch, tmp_path, S.SITE)
    assert (cfg.pit_entry, cfg.dig_ramp) == (False, None)
    assert "pit_entry" not in settings["method"] or settings["method"]["pit_entry"] is False
    cfg, _ = _script(monkeypatch, tmp_path, S.SITE, "--material", "soil", "--dig-area", "9", "0", "8",
                     "3", "1", "--pit-entry", "--dig-ramp", "3", "--policy", "idle")
    assert (cfg.pit_entry, cfg.dig_ramp) == (True, 3.0) and cfg.track_support == "surface"
    cfg, _ = _script(monkeypatch, tmp_path, S.SITE, "--machine", "cad_dozer", *TYPED[:2], "--dig-area",
                     "9", "0", "12", "5", "1", "--pit-entry", "--track-support", "firm")
    assert cfg.track_support == "firm" and not cfg.piles
    _, settings = _script(monkeypatch, tmp_path, S.SITE, "--machine", "cad_dozer", *TYPED[:2],
                          "--dig-area", "9", "0", "12", "5", "1", "--pit-entry", "--cycles", "1")
    assert settings["machines"][0]["demo"] == {"cycles": 1}
    path = tmp_path / "cut.toml"
    path.write_text(S._toml(settings))
    assert _script(monkeypatch, tmp_path, S.SITE, "--config", str(path))[1] == settings
    _, settings = _script(monkeypatch, tmp_path, S.SITE, "--machine", "cad_dozer", "--cycles", "1")
    assert "demo" not in settings["machines"][0]
    for argv, reason in (
            (("--pit-entry",), "pit_entry needs ground that can be dug"),
            ((*TYPED, "--dig-ramp", "4"), "dig_ramp needs pit_entry"),
            ((*TYPED, "--track-support", "firm"), "track_support 'firm' needs pit_entry"),
            ((*TYPED, "--machine", "cad_dozer", "--pit-entry"), "does not hold the cut"),
            ((*TYPED, "--pit-entry", "--dig-ramp", "2"), "dig_ramp must be 3 or more"),
            ((*TYPED, "--pit-entry", "--dig-ramp", "4"), "the built-in motion has no trench")):
        err = _refused(monkeypatch, tmp_path, capsys, S.SITE, *argv).splitlines()[-1]
        assert err.startswith(f"{S.SITE}: error: ") and reason in err, err


def test_short_options_stay(monkeypatch, tmp_path):
    _needs("cad_backhoe")
    area = TYPED[3:]
    cfg, _ = _script(monkeypatch, tmp_path, S.SITE, "--material", "soil", "--dig", *area, "--policy",
                     "idle")
    assert tuple(cfg.dig_area) == AREA
    assert _script(monkeypatch, tmp_path, S.SITE, "--material", "soil", "--pi", "firm")[0].pile_soil \
        == "firm"


def test_the_shipped_file(monkeypatch, tmp_path):
    _needs("cad_dozer", "cad_wl")
    script, args = S.script_for(str(FILE), [])
    cfg, settings = _script(monkeypatch, tmp_path, script, *args)
    assert script == S.SCENE and cfg.pit_entry and cfg.dig_ramp == 4.0
    again = tmp_path / "again.toml"
    again.write_text(S._toml(settings))
    assert _script(monkeypatch, tmp_path, S.SCENE, "--config", str(again))[0] == cfg


@pytest.mark.parametrize("old, new, reason", [
    ("pit_entry   = true", "pit_entry   = 1", "method.pit_entry must be"),
    ("dig_ramp       = 4.0", 'dig_ramp       = "4"', "world.dig_ramp must be")])
def test_values_of_a_file(tmp_path, old, new, reason):
    text = FILE.read_text()
    assert old in text
    path = tmp_path / "a.toml"
    path.write_text(text.replace(old, new))
    with pytest.raises(S.ConfigError, match=reason):
        S.read(str(path))


# ------------------------------------------------------------------------------ ROS bridges
def test_the_scene_bridge_takes_it(capsys):
    _needs("cad_dozer", "cad_wl")
    from coaria.adapters.ros2.scene_config import describe, parse_args, scene_from_args
    argv = ["--config", str(FILE), "--motion", "kinematic"]
    a = parse_args(argv)
    assert not {"world.dig_ramp", "method.pit_entry", "method.track_support"} & set(a.skipped)
    scene = scene_from_args(a)
    assert (scene.cfg.pit_entry, scene.cfg.dig_ramp, scene.cfg.track_support) == (True, 4.0, "surface")
    assert scene.terrain.pit_box is not None and not scene.terrain.tracks_press
    assert "pit_entry=on dig_ramp=4 track_support=surface" in "".join(describe(a, scene))
    assert scene_from_args(parse_args([*argv, "--track-support", "firm"])).terrain.tracks_press
    with pytest.raises(SystemExit):
        parse_args(["--config", str(FILE.with_name("free_scene.toml")), "--pit-entry"])
    assert "pit_entry needs ground that can be dug" in capsys.readouterr().err


def test_the_bridge_of_one_machine_takes_it(monkeypatch):
    _needs("cad_backhoe", "cad_dozer")
    from types import SimpleNamespace

    from coaria.adapters.ros2 import backend as B
    from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping, dig_area_text
    kw = {"dig_area": (9.0, 0.0, 12.0, 5.0, 1.0), "pit_entry": True, "dig_ramp": 4.0,
          "track_support": "firm"}
    c = config_from_mapping({**kw, "pit_entry": "true", "dig_ramp": "4"})
    assert {k: getattr(c, k) for k in kw} == kw
    assert dig_area_text(c).endswith("pit_entry=on dig_ramp=4 track_support=firm")
    plain = config_from_mapping({})
    assert (plain.pit_entry, plain.dig_ramp, plain.track_support) == (False, None, "surface")
    for change, reason in (({"dig_area": None}, "pit_entry needs ground"),
                           ({"pit_entry": False}, "'firm' needs pit_entry"),
                           ({"dig_ramp": 2.0}, "must be 3 or more"),
                           ({"ground_soil": "loose"}, "needs firm ground")):
        with pytest.raises(ValueError, match=reason):
            BridgeConfig(**{**kw, **change})
    monkeypatch.setattr(B, "importlib", SimpleNamespace(
        util=SimpleNamespace(find_spec=lambda name: object())))
    kw.update(control_mode="joint", motion="kinematic", material="soil")
    for model in ("cad_backhoe", "cad_dozer"):
        t = B.make_backend("genesis", B.GENESIS_TICK_NS, model=model, **kw).sim.terrain
        assert t.pit_box is not None and t.tracks_press and t.height.min() == pytest.approx(-1.0)
    with pytest.raises(ValueError, match="starts in the pit of dig_area"):
        B.make_backend("genesis", B.GENESIS_TICK_NS, model="cad_dozer",
                       **{**kw, "dig_area": (0.0, 0.0, 12.0, 5.0, 1.0)})
    with pytest.raises(ValueError, match="pit_entry needs ground"):
        B.make_backend("genesis", B.GENESIS_TICK_NS, model="cad_dozer", **{**kw, "dig_area": None})
    with pytest.raises(ValueError, match="with pit_entry for bulldozers, not 'cad_truck'"):
        B.make_backend("genesis", B.GENESIS_TICK_NS, model="cad_truck", **kw)


# ------------------------------------------------------------------ thin cuts of a wheel loader
STRIP = {"dig_area": (8.0, 0.0, 14.0, 10.0, 1.0), "terrain_origin": (-10.0, -9.0),
         "terrain_size": (36.0, 18.0), "dig_ramp": None}


def test_wheel_loaders_cut_the_ground_in_layers(tmp_path):
    """Two of them from both ends; the height of the edge stays at the line."""
    _needs("cad_wl")
    from coaria.backends.machine_scene import MachineScene
    from coaria.backends.site_scenarios import strip_cuts
    from coaria.policies.loader_cut import StripCut
    scene = MachineScene(config(tmp_path, ("a", "cad_wl", (-7.0, 2.5, 0.017)),
                                ("b", "cad_wl", (23.0, -2.5, math.pi)), **STRIP))
    scene.connect()
    cuts = strip_cuts(scene.cfg)
    assert [way for _, way in cuts.values()] == [1.0, -1.0]
    policy = StripCut({n: m.schema for n, m in scene.machines.items()}, cuts)
    volume, load, off, beside = scene.total_volume(), dict.fromkeys(cuts, 0.0), [], []
    for _ in range(20 * 110):
        states = {n: scene.machines[n].state() for n in cuts}
        for name, cmd in policy.act(scene.observe(), states).items():
            scene.machines[name].send_command(cmd)
        scene.step(5)
        for n, (p, way) in cuts.items():
            m = scene.machines[n]
            load[n] = max(load[n], m.payload_volume)
            x = way * m.unit.edge[0]
            if p.phase == "cut" and x > p.x0:
                off.append(m.unit.edge[2] - p.line(x))
                beside.append(way * m.unit.edge[1] - p.sc.lane_y)
        if policy.done:
            break
    assert policy.done and not any(p.timeouts or p.stall_retries for p, _ in cuts.values())
    assert min(load.values()) > 1.0 and np.abs(off).max() < 0.1
    assert np.abs(beside).max() < 0.1
    X, Y = np.meshgrid(scene.terrain.xs, scene.terrain.ys, indexing="ij")
    for x, y in ((6.5, 2.5), (9.5, -2.5)):
        level = scene.terrain.height[(abs(X - x) < 1.5) & (abs(Y - y) < 0.8)]
        assert np.median(level) == pytest.approx(-0.2, abs=0.04)
    assert scene.total_volume() == pytest.approx(volume, rel=1e-9)


def test_the_arm_puts_the_edge_at_a_height(tmp_path):
    _needs("cad_wl")
    from coaria.backends.site_scenarios import strip_cuts
    policy, _ = strip_cuts(config(tmp_path, ("a", "cad_wl", (-7.0, 2.5, 0.0)), **STRIP))["a"]
    z = policy.spec.wheel_radius
    for pitch in (-0.05, 0.0, 0.05):
        for height in (-0.2, -0.1, 0.0, 0.1):
            boom, bucket = policy.arm(z, pitch, height)
            assert policy.edge(0.0, z, pitch, boom, bucket)[1] == pytest.approx(height, abs=1e-3)
            assert boom >= 0.0
    # down only when the floor of the bucket is over the area, and never deeper than the area
    assert policy.x0 > 1.0 + 1.2 and policy.line(policy.x0) == 0.0
    policy.k = 5
    assert policy.line(0.5 * (policy.x0 + policy.x1)) == pytest.approx(-0.2)


def test_cuts_that_do_not_fit(tmp_path):
    _needs("cad_wl")
    from coaria.backends.site_scenarios import strip_cuts
    at = ("a", "cad_wl", (-7.0, 2.5, 0.0))
    for machine, over, message in (
            (at, {"pit_entry": False}, "needs machines that go down"),
            (at, {"dig_ramp": 4.0}, "not with --dig-ramp"),
            (at, {"dig_area": (4.0, 0.0, 4.0, 10.0, 1.0)}, "does not hold the cut of 'a'"),
            (at, {"dig_area": (8.0, 2.5, 14.0, 2.8, 1.0)}, "does not hold the cut of 'a'"),
            (at, {"terrain_size": (28.0, 18.0)}, "must reach 6.5 m past it"),
            (("a", "cad_wl", (-4.0, 2.5, 0.0)), {}, "must start at least 6.4 m before"),
            (("a", "cad_wl", (-7.0, 2.5, math.pi)), {}, "no wheel loader starts"),
            (("a", "cad_wl", (-7.0, 2.5, 0.05)), {}, "no wheel loader starts"),
            (("a", "cad_dozer", (-7.0, 2.5, 0.0)), {}, "no wheel loader starts")):
        with pytest.raises(ValueError, match=message):
            strip_cuts(config(tmp_path, machine, **{**STRIP, **over}))


def test_a_stuck_wheel_loader_raises_the_line(tmp_path):
    _needs("cad_wl")
    from coaria.backends.site_scenarios import strip_cuts
    from coaria.robots.site_commands import SiteState
    policy, _ = strip_cuts(config(tmp_path, ("a", "cad_wl", (-60.0, 2.5, 0.0)), **STRIP))["a"]
    still = {"steer": 0.0, "boom": 0.0, "bucket": 0.0}

    def state(t, x):
        return SiteState(t, x, 2.5, 0.0, 0.0, still, z=policy.spec.wheel_radius)
    middle = 0.5 * (policy.x0 + policy.x1)
    policy.act(state(0.0, -60.0))
    for i in range(1, 20 * 100):  # a start far away gets the time that it needs
        policy.act(state(0.05 * i, middle - policy.reach))
    assert policy.phase == "cut" and not policy.timeouts and len(policy.stall_retries) > 10
    assert policy.raised == pytest.approx(0.02 * len(policy.stall_retries))
    assert policy.line(middle) == pytest.approx(policy.raised - 0.1)
    policy._bucket = (-1.0, 0.7)
    with pytest.raises(ValueError, match="bucket joint from -1.6 to 0.45"):
        policy.check()
