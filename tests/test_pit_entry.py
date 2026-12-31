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


def test_numba_and_numpy_give_the_same(monkeypatch):
    pytest.importorskip("numba")
    t = pit()
    dig(t, (5.0, 6.0), (-3.0, 0.5), 0.45)
    t.height[(t.xs > 12.5) & (t.xs < 14.0)] = 0.5
    t.revision += 1
    r = np.random.default_rng(3)
    x, y = r.uniform(-5, 17, 400), r.uniform(-7, 7, 400)
    a = r.uniform(-math.pi, math.pi, 400)
    s, lat = np.linspace(-0.9, 0.9, 9), np.array([-0.2, 0.0, 0.2])

    def results():
        t._carrying = None
        return (t.carrying_height, t.support_heights_at(x, y, (np.cos(a), np.sin(a))),
                *P.support_lines(t, x, y, np.cos(a), np.sin(a), s, lat))
    fast = results()
    monkeypatch.setattr(P, "_NB", {"cones": P._np_cones, "way": P._np_way, "lines": None})
    for one, two in zip(fast, results(), strict=True):
        assert np.allclose(one, two, atol=1e-12, rtol=0)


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
    kw = {"dig_area": AREA, "pit_entry": True, "dig_ramp": 4.0, **kw}
    return MachineSceneConfig(machines=tuple(MachineEntry(*m, motion="kinematic")
                                             for m in machines), material="soil", terrain_origin=(-12.0, -8.0),
                              terrain_size=(36.0, 16.0), cell=0.1, out_dir=str(tmp_path), **kw)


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


# ------------------------------------------------------------------- run scripts and files
def test_options(monkeypatch, tmp_path, capsys):
    _needs("cad_backhoe", "cad_wl", "cad_dozer")
    cfg, settings = _script(monkeypatch, tmp_path, S.SITE)
    assert (cfg.pit_entry, cfg.dig_ramp) == (False, None)
    assert "pit_entry" not in settings["method"] or settings["method"]["pit_entry"] is False
    cfg, _ = _script(monkeypatch, tmp_path, S.SITE, "--material", "soil", "--dig-area", "3", "0", "8",
                     "3", "1", "--pit-entry", "--dig-ramp", "3", "--policy", "idle")
    assert (cfg.pit_entry, cfg.dig_ramp) == (True, 3.0)
    for argv, reason in (
            (("--pit-entry",), "pit_entry needs ground that can be dug"),
            ((*TYPED, "--dig-ramp", "4"), "dig_ramp needs pit_entry"),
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
