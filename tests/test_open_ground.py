"""Diggable ground (`HeightfieldTerrain.open_ground`): digging below the flat ground, T0."""
import copy
import pickle
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain import heightfield as hf
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketGeometry,
    BucketPose,
    HeightfieldTerrain,
)
from coaria.terrain.protocol import ledger_errors

SOIL = MATERIALS["soil"]
DT = 0.01
BUCKET = BucketGeometry(((0.0, 0.0), (0.8, 0.0), (0.8, 0.6), (0.1, 0.6), (-0.1, 0.3)),
                        (0.8, 0.0), (0.8, 0.6), 0.9)


@pytest.fixture(params=["numba", "numpy"])
def kernel(request, monkeypatch):
    if request.param == "numba":
        pytest.importorskip("numba")
        monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
    else:
        monkeypatch.setenv("COARIA_TERRAIN_KERNEL", "numpy")
    assert hf.kernel_name() == request.param


def ground(cell=0.1, depth=4.0, area=((-5.0, 5.0), (-3.0, 3.0)), firm=True, wall=1.5, **kw):
    t = HeightfieldTerrain(16.0, 10.0, cell, (-8.0, -5.0), SOIL, **kw)
    t.open_ground(*area, depth, firm=firm, wall=wall)
    return t


def slot(t, depth, half=0.5):
    """A trench along x, cut at once; the soil goes to the ledger as payload."""
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    q = (np.abs(X) < 3.0) & (np.abs(Y) < half)
    v = t.ground_volume()
    t.height[q] = -depth
    if t.firm is not None:
        t.firm[q] = -depth
    t.payload_volume += v - t.ground_volume()


def settle(t, n=600):
    for _ in range(n):
        t.relax(iterations=2)


def top_width(t):
    return float((t.height[t.nx // 2] < -0.05).sum() * t.cell)


# ---------------------------------------------------------------- the ground itself
@pytest.mark.parametrize("firm", [True, False])
def test_the_ground_looks_as_before(firm):
    t = ground(firm=firm, depth=2.0)
    assert (t.height == 0.0).all() and t.ground_level == 0.0
    assert t.base.min() == -2.0 and (t.base[~t.diggable] == 0.0).all()
    assert t.diggable.sum() == 100 * 60
    assert t.height_at(100.0, 0.0) == 0.0 and t.heights_at(np.array([-50.0]), np.zeros(1))[0] == 0.0
    assert t.total_volume() == pytest.approx(10 * 6 * 2.0 * (1.25 if firm else 1.0))
    v = t.total_volume()
    settle(t, 5)
    assert t.revision == 1 and (t.height == 0.0).all() and ledger_errors(t, v) == []


def test_without_it_nothing_can_be_dug():
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (-2.0, -2.0), SOIL, base_height=0.5)
    assert t.diggable is None and t.ground_level == t.base_mean == 0.5
    assert t.support_floor == -np.inf
    assert t.heights_at(np.array([9.0]), np.zeros(1))[0] == 0.5


def test_a_second_area_and_a_loose_one():
    t = ground(area=((-6.0, -2.0), (-3.0, 3.0)), depth=1.0, wall=0.5)
    t.open_ground((2.0, 6.0), (-3.0, 3.0), 2.0, firm=False)
    assert t.diggable.sum() == 2 * 40 * 60 and t.ground_wall == 0.5  # that of the firm area
    with pytest.raises(ValueError, match="one value for all"):
        t.open_ground((-1.0, 1.0), (-3.0, 3.0), 1.0, wall=1.0)
    with pytest.raises(ValueError, match="not flat"):
        t.open_ground((-5.0, -3.0), (-1.0, 1.0), 2.0, wall=0.5)
    assert t.ground_level == 0.0 and t.base.min() == -2.0
    i, k, j = int((-4 + 8) / 0.1), int((4 + 8) / 0.1), t.ny // 2
    assert t.firm[i, j] == 0.0 and t.firm[k, j] == t.base[k, j] == -2.0
    assert (t.firm >= t.base).all() and (t.firm <= t.height).all()


@pytest.mark.parametrize("level", [0.1, 0.2, 0.3, 1.3, -0.7])
def test_any_height_of_the_ground(level):
    t = HeightfieldTerrain(16.0, 10.0, 0.1, (-8.0, -5.0), SOIL, base_height=level)
    t.open_ground((-2.0, 2.0), (-2.0, 2.0), 1.0)
    settle(t, 5)
    assert (t.height == level).all() and t.ground_level == level


@pytest.mark.parametrize("firm", [True, False])
def test_a_pile_leaves_the_pits_beside_it(firm):
    t = ground()
    slot(t, 1.0)
    v = t.total_volume()
    t.add_pile((-6.5, 3.5), 0.5, 0.3, firm=firm)
    assert t.height.min() == -1.0 and 0.0 < t.total_volume() - v < 0.15


def test_a_pile_stands_on_the_ground():
    for firm in (False, True):
        t = ground(firm=False, depth=2.0)
        t.add_pile((0.0, 0.0), 2.0, 1.0, 0.5, firm=firm)
        assert t.height.max() == pytest.approx(1.0) and t.height.min() == 0.0
        far = np.hypot(*np.meshgrid(t.xs, t.ys, indexing="ij")) > 2.1
        if firm:  # loose ground around the pile stays loose
            assert (t.firm == t.base)[far].all() and t.firm.max() == t.height.max()


def test_copies_keep_it():
    t = ground()
    old = t.__getstate__()
    for k in ("diggable", "_ground_level", "_firm_ground", "ground_wall"):
        old.pop(k)
    for c in (copy.deepcopy(t), pickle.loads(pickle.dumps(t))):
        assert c.ground_level == 0.0 and (c.diggable == t.diggable).all() and c.ground_wall == 1.5
    c = HeightfieldTerrain.__new__(HeightfieldTerrain)
    c.__setstate__(old)
    assert c.diggable is None and c.ground_level == c.base_mean


@pytest.mark.parametrize("bad, text", [
    ({"depth": 0.0}, "depth"), ({"depth": np.nan}, "depth"), ({"wall": -1.0}, "wall"),
    ({"x": (1.0, 1.0)}, "rectangle"), ({"x": (0.0, np.inf)}, "rectangle"),
    ({"wall": np.inf}, "wall"), ({"depth": np.inf}, "depth"),
    ({"x": (-8.0, 0.0)}, "border"), ({"y": (0.0, 5.0)}, "border"),
    ({"x": (0.0, 8.0)}, "border"), ({"y": (-5.0, 0.0)}, "border"),
    ({"x": (-7.95, 0.0)}, "border"),
    ({"x": (0.01, 0.02)}, "no cell")])
def test_values_are_checked(bad, text):
    t = HeightfieldTerrain(16.0, 10.0, 0.1, (-8.0, -5.0), SOIL)
    kw = {"x": (-2.0, 2.0), "y": (-2.0, 2.0), "depth": 1.0, **bad}
    with pytest.raises(ValueError, match=text):
        t.open_ground(**kw)
    assert t.diggable is None and t.revision == 0


def test_the_ground_must_be_flat_and_the_material_have_firm_soil():
    t = HeightfieldTerrain(16.0, 10.0, 0.1, (-8.0, -5.0), SOIL)
    t.add_pile((0.0, 0.0), 1.0, 0.5)
    with pytest.raises(ValueError, match="not flat"):
        t.open_ground((-2.0, 2.0), (-2.0, 2.0), 1.0)
    t = HeightfieldTerrain(16.0, 10.0, 0.1, (-8.0, -5.0), MATERIALS["crushed_stone"])
    with pytest.raises(ValueError, match="crushed_stone.*no firm soil"):
        t.open_ground((-2.0, 2.0), (-2.0, 2.0), 1.0)
    t.open_ground((-2.0, 2.0), (-2.0, 2.0), 1.0, firm=False)


# ---------------------------------------------------------------- walls
@pytest.mark.parametrize("cell", [0.1, 0.2])
@pytest.mark.parametrize("depth", [0.5, 1.0, 1.5])
def test_firm_walls_stand_upright(kernel, cell, depth):
    t = ground(cell)
    v = t.total_volume()
    slot(t, depth)
    h = t.height.copy()
    settle(t, 20)
    assert (t.height == h).all() and ledger_errors(t, v) == []


@pytest.mark.parametrize("cell", [0.1, 0.2])
def test_too_high_walls_break_back_to_a_slope(kernel, cell):
    t = ground(cell)
    v = t.total_volume()
    slot(t, 3.0)
    settle(t)
    assert ledger_errors(t, v) == []
    assert 1.8 < top_width(t) < 3.2 and t.height.min() < -2.0
    # the firm soil: upright up to the wall height, FirmSoil.angle_deg above it
    f, s = t.firm[t.nx // 2], t.height[t.nx // 2]
    for k in range(1, 6):
        d = max(float((f[k:] - s[:-k]).max()), float((f[:-k] - s[k:]).max()))
        assert d <= 1.5 + k * cell * np.tan(np.radians(60.0)) + 0.01


def test_loose_walls_stand_at_the_angle_of_repose():
    t = ground(firm=False)
    v = t.total_volume()
    slot(t, 1.0)
    settle(t)
    s = t.height[t.nx // 2]
    assert np.abs(np.diff(s)).max() <= 0.1 * np.tan(np.radians(SOIL.repose_angle_deg)) + 0.003
    assert ledger_errors(t, v) == []


def test_a_firm_pile_keeps_its_own_angle():
    a = ground()
    b = HeightfieldTerrain(16.0, 10.0, 0.1, (-8.0, -5.0), SOIL)
    for t in (a, b):
        t.add_pile((0.0, 0.0), 1.0, 1.4, 0.9, firm=True)  # steeper than 60 deg
        settle(t, 200)
    assert b.height.max() - b.height.min() > 1.0
    assert np.abs(a.height - b.height).max() < 1e-12


def test_how_far_a_wall_breaks(kernel):
    t = ground()
    i, j = t.nx // 2, t.ny // 2
    t.height[i, j] = t.firm[i, j] = -3.0  # one cell
    t.relax(iterations=1)
    b = t.firm < 0.0
    assert [int(b[i + 1:, j].sum()), int(b[:i, j].sum()), int(b[i, j + 1:].sum())] == [8, 8, 8]
    assert int(np.diag(b[i + 1:, j + 1:]).sum()) == int(np.diag(b[i:, j + 1:][1:]).sum()) == 6
    for depth, breaks in ((1.67, False), (1.68, True)):  # 1.5 + 0.1 tan 60 deg
        t = ground()
        slot(t, depth)
        t.relax(iterations=1)
        assert bool((t.firm[t.height > -1.0] < 0.0).any()) is breaks


def test_a_tool_at_the_wall_or_in_the_slot(kernel):
    def broken(blocked):
        t = ground()
        slot(t, 3.0)
        t.relax(iterations=1, blocked=blocked(t.height < -1.0))
        return (t.firm < 0.0) & (t.firm > -2.9)
    all_ = broken(lambda hole: np.zeros_like(hole))
    assert all_.any()
    assert not broken(lambda hole: ~hole).any()  # what the tool covers does not break
    assert not broken(lambda hole: hole).any()  # and it holds the wall beside it


def test_a_firm_pile_at_the_edge_does_not_break_the_ground():
    for y in (1.4, 1.5):
        t = ground()
        t.add_pile((0.0, y), 1.0, 0.6, firm=True)
        v = t.total_volume()
        slot(t, 1.0)
        hole = t.height == -1.0
        settle(t, 100)
        assert t.firm[~hole].min() > -1e-6 and ledger_errors(t, v) == []


def test_numba_gives_the_bits_of_numpy(monkeypatch):
    pytest.importorskip("numba")
    done = []
    for name in ("numba", "numpy"):
        monkeypatch.setenv("COARIA_TERRAIN_KERNEL", name)
        t = ground(area=((-3.0, 4.0), (-3.0, 2.0)))
        X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
        for d, r in ((2.0, 1.5), (3.3, 0.8)):  # a round pit with a step
            q = np.hypot(X - 0.4, Y + 0.3) < r
            t.height[q] = t.firm[q] = -d
        bl = np.hypot(X - 1.9, Y) < 0.4  # a tool at the wall
        for k in range(150):
            t.relax(iterations=2, blocked=bl if k < 50 else None)
        done.append((t.height, t.firm))
    assert (done[0][0] == done[1][0]).all() and (done[0][1] == done[1][1]).all()
    assert done[0][1].min() < -3.0


# ---------------------------------------------------------------- tools and spoil
@pytest.mark.parametrize("firm", [True, False])
def test_a_bucket_digs_below_the_ground(kernel, firm):
    t = ground(firm=firm, depth=1.0)
    v = t.total_volume()
    for layer in range(6):  # drags along x, each a little deeper than the last, down to the base
        for k in range(300):
            o = np.array([-2.5 + 0.015 * k, 0.0, -0.2 * (layer + 1)])
            t.interact(BUCKET, BucketPose(o, np.eye(3), np.array([1.5, 0.0, 0.0])), DT)
            if k % 5 == 0:
                t.relax(iterations=2)
            assert ledger_errors(t, v) == []
        t.outside_volume += t.payload_volume  # carried away
        t.payload_volume = 0.0
    assert t.height.min() < -0.8 and (t.height >= t.base).all()
    assert (t.height[~t.diggable] >= 0.0).all()


def pour(t, y, volume=2.0):
    t._deposit_heap((-0.5, y), (0.5, y), volume)


def test_soil_beside_a_trench_does_not_pass_through_the_ground():
    t = ground()
    slot(t, 1.0)
    v = t.total_volume()
    hole = t.height < -0.5
    pour(t, 2.0)
    assert (t.height[hole] == -1.0).all() and t.height.max() > 0.3
    assert t.total_volume() == pytest.approx(v + 2.0, rel=1e-12)
    pour(t, 0.9)  # near the edge: it runs in over the edge
    assert (t.height[hole] == -1.0).all()
    settle(t, 300)
    assert t.height[hole].max() > -0.95


@pytest.mark.parametrize("depth, y, volume, into", [
    (0.3, 2.0, 3.0, False),  # a shallow pit is a pit
    (0.05, 1.2, 1.0, True),  # a scrape is not
    (1.0, 0.55, 0.5, True), (1.0, 0.75, 0.5, False)])  # at the edge
def test_what_lands_in_the_trench(depth, y, volume, into):
    t = ground()
    slot(t, depth)
    hole = t.height < -0.01
    pour(t, y, volume)
    assert bool((t.height[hole] > -depth).any()) is into


def test_soil_dumped_across_the_edge_fills_the_trench():
    t = ground()
    slot(t, 1.0)
    t._deposit_heap((0.0, 0.0), (0.0, 1.2), 0.5)
    assert t.height[t.nx // 2, t.ny // 2] > -1.0


@pytest.mark.parametrize("deep, volume", [(1.0, 0.3), (0.15, 0.1)])
def test_soil_stays_in_the_pit_it_lands_in(deep, volume):
    t = ground()
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    a, b = ((np.abs(X) < 3.0) & (np.abs(Y - y) < 0.5) for y in (-1.0, 0.8))
    t.height[a] = t.firm[a] = -deep
    t.height[b] = t.firm[b] = -3.0
    pour(t, -1.0, volume)
    assert (t.height[b] == -3.0).all() and t.height[a].max() > -deep


@pytest.mark.parametrize("width", [0.36, 0.9])
@pytest.mark.parametrize("length", [0.7, 1.2])
def test_soil_pressed_down_in_a_trench_stays_below(width, length):
    t = ground()
    slot(t, 1.0, width / 2)
    t.payload_volume, t.outside_volume = 0.0, t.payload_volume
    hole = t.height < -0.5
    g = BucketGeometry(((0.0, 0.0), (length, 0.0), (length, 0.6), (0.0, 0.6)), (length, 0.0),
                       (length, 0.6), width)
    moved = 0.0
    for k in range(10):
        moved += t.interact(g, BucketPose(np.array([0.0, 0.0, -1.0 - 0.01 * k]), np.eye(3),
                                          np.array([0.0, 0.0, -1.0])), DT).displaced
    assert moved > 0.0 and (t.height[~hole] == 0.0).all()


def test_connected_parts():
    cells = np.array([list(r) for r in ("##.#", ".#.#", ".###", "#..."[:4])]) == "#"
    seeds = np.zeros_like(cells)
    assert not hf._connected(cells, seeds).any()
    seeds[0, 0] = True
    want = cells.copy()
    want[3, 0] = False
    assert (hf._connected(cells, seeds) == want).all()


def drag(t, z, x, v=0.1):
    """The digging force (N) at the edge positions `x` of a bucket dragged along x."""
    f = {}
    for k in range(round((x[-1] - 1.5) / (v * DT)) + 1):
        e = 1.5 + k * v * DT
        rep = t.interact(BUCKET, BucketPose(np.array([e - 0.8, 0.0, z]), np.eye(3),
                                            np.array([v, 0.0, 0.0])), DT)
        t.payload_volume = 0.0  # carried away
        if x and abs(e - x[0]) < 0.5 * v * DT:
            f[x.pop(0)] = float(np.linalg.norm(rep.force))
    return np.array(list(f.values()))


@pytest.mark.parametrize("cell", [0.1, 0.2])
def test_the_digging_force_holds_up_to_the_border_of_the_area(kernel, cell):
    x = [2.0, 2.5, 2.7, 2.75, 2.8, 2.85, 2.875, 2.9, 2.95, 2.975, 2.99]
    near, far = (drag(ground(cell, area=((-5.0, b), (-3.0, 3.0)), resistance="wedge"), -0.3,
                      list(x)) for b in (3.0, 6.0))
    assert len(near) == len(x) and far.min() > 5e3
    assert np.allclose(near, far, rtol=0.15)


def test_the_digging_force_goes_on_below_the_bottom_of_the_area(kernel):
    f = [drag(ground(depth=0.5, resistance="wedge"), z, [2.0]) for z in (-0.55, -0.59, -0.61, -0.7)]
    assert min(f) > 0.9 * max(f) > 0.0


def test_a_pile_beside_the_area_resists_as_without_it(kernel):
    from coaria.terrain.resistance import WedgeResistance
    got = []
    for t in (ground(area=((-5.0, 0.0), (-3.0, 3.0))),
              HeightfieldTerrain(16.0, 10.0, 0.1, (-8.0, -5.0), SOIL)):
        t.add_pile((4.0, 0.0), 2.0, 1.2)
        for z in (-0.09, -0.11):
            pose = BucketPose(np.array([1.7, 0.0, z]), np.eye(3), np.array([1.0, 0.0, 0.0]))
            got.append(WedgeResistance().observe(t, BUCKET, pose).h)
    assert (got[0] == got[2]).all() and (got[1] == got[3]).all() and got[1].max() > 0.3


@pytest.mark.parametrize("gap", [0.5, 1.0, 1.5])
def test_soil_from_a_fresh_hole_does_not_reach_a_trench(gap):
    t = ground()
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    hole = (np.abs(X) < 3.0) & (Y > 0.45 + gap) & (Y < 1.45 + gap)
    t.height[hole] = t.firm[hole] = -1.0
    g = BucketGeometry(((0.0, 0.0), (0.8, 0.0), (0.8, 0.6), (0.0, 0.6)), (0.8, 0.0), (0.8, 0.6), 0.9)
    moved = 0.0
    for k in range(40):
        moved += t.interact(g, BucketPose(np.array([0.0, 0.0, -0.01 * (k + 1)]), np.eye(3),
                                          np.array([0.0, 0.0, -1.0])), DT).displaced
    assert moved > 0.1 and (t.height[hole] == -1.0).all() and t.height.max() > 0.1


def test_soil_that_falls_into_a_trench_stays_there():
    t = ground()
    slot(t, 1.0)
    pour(t, 0.0, 0.5)
    assert t.height[t.nx // 2, t.ny // 2] > -0.8
    assert (t.height[np.abs(t.xs) < 3.0][:, np.abs(t.ys) > 0.6] == 0.0).all()


# ---------------------------------------------------------------- machines stand on the ground
def test_supports_do_not_see_the_hole(kernel):
    from coaria.backends.parts.wheel_support import wheel_support_poses
    t = ground()
    flat = HeightfieldTerrain(16.0, 10.0, 0.1, (-8.0, -5.0), SOIL)
    slot(t, 1.0)
    x, y = np.array([0.0, 0.0, 50.0]), np.array([0.0, 2.0, 0.0])
    assert t.heights_at(x, y).tolist() == [-1.0, 0.0, 0.0]
    assert t.support_heights_at(x, y).tolist() == [0.0, 0.0, 0.0]
    for at in (0.0, 0.5):  # over the trench and at its edge
        assert t.support_plane((0.0, at), (0.0, 1.0), 0.9, 0.2) == pytest.approx((0.0, 0.0, 0.0))
    pos = np.array([[0.0, 0.0, 0.8], [0.0, 0.6, 0.8]])
    q = np.tile([np.sqrt(0.5), 0.0, np.sqrt(0.5), 0.0], (2, 1))  # the axle along x
    active, a, _, _ = wheel_support_poses(t, pos, q, kernel=kernel)
    assert not active.any() and np.abs(a).max() < 1e-12
    for g in (t, flat):  # spoil beside it: no higher than without the trench
        g.add_pile((0.0, 1.7), 0.6, 0.3)
    assert t.height.min() == -1.0
    got, want = (wheel_support_poses(g, pos, q, kernel=kernel) for g in (t, flat))
    assert got[0].tolist() == want[0].tolist() == [False, True]
    for k in (1, 2, 3):
        assert np.allclose(got[k][1], want[k][1], atol=1e-12)


def test_an_own_terrain_gets_its_support_heights(kernel):
    from coaria.backends.parts.wheel_support import wheel_support_poses

    class Raised(HeightfieldTerrain):
        def support_heights_at(self, x, y):
            return np.maximum(self.heights_at(x, y), 0.5)
    active, a, *_ = wheel_support_poses(Raised(4.0, 4.0, 0.1, (-2.0, -2.0), SOIL), np.zeros((1, 3)),
                                        np.array([[1.0, 0.0, 0.0, 0.0]]), kernel=kernel)
    assert active.all() and a[0] == pytest.approx(0.5)


def test_track_plates_stay_at_the_ground():
    from coaria.backends.site_physical import track_plate_poses

    def plates(t, y):
        T = np.eye(4)
        T[:2, :2], T[1, 3] = [[0.0, -1.0], [1.0, 0.0]], y  # heading along y, across the trench
        return track_plate_poses(t, T, 1.6, 0.4, 2.0, 0.2, 0.15, np.zeros(2), 1.0,
                                 lambda k: (0.0, 0.0, -9.0))
    t = ground()
    flat = HeightfieldTerrain(16.0, 10.0, 0.1, (-8.0, -5.0), SOIL)
    slot(t, 1.0)
    active, top, *_ = plates(t, 0.0)
    assert not active.any() and (top == 0.0).all()
    for g in (t, flat):
        g.add_pile((0.0, 1.5), 0.95, 0.6)
    assert t.height.min() == -1.0
    got, want = plates(t, 0.6), plates(flat, 0.6)
    assert got[0].all() and want[0].all()
    for a, b in zip(got, want):
        assert np.allclose(a, b, atol=1e-12)


def test_kinematic_machines_stay_at_the_ground():
    from coaria.backends.parts.loader_kinematics import KinematicLoader
    from coaria.backends.site_unit import SiteUnit
    t = ground()
    slot(t, 1.0)
    spec = SimpleNamespace(kind="excavator", extra={}, track_length=2.0, track_gauge=1.6)
    u = SimpleNamespace(spec=spec, x=0.0, y=0.4, yaw=1.0, gt=SimpleNamespace())
    SiteUnit.place_base(u, t)
    assert u.gt.base_z == u.gt.pitch == u.gt.roll == 0.0
    w = SimpleNamespace(spec=SimpleNamespace(steer_joint="s", wheel_radius=0.7), q={"s": 0.0},
                        x=-1.5, y=0.0, yaw=0.0, Lr=1.5, Lf=1.5)
    t = ground()
    slot(t, 1.0, 1.5)  # wider than the machine
    KinematicLoader.place(w, t)
    assert w.base_z == 0.7 and w.pitch == 0.0


def test_a_machine_may_start_beside_the_area(monkeypatch):
    from coaria.backends.parts import scene_start
    t = ground()
    m = SimpleNamespace(name="a")
    monkeypatch.setattr(scene_start, "support_points", lambda _: np.array([[6.0, 0.0], [6.5, 0.0]]))
    scene_start.check_start([m], t)
    t.add_pile((6.0, 0.0), 0.8, 0.8)
    with pytest.raises(ValueError, match="on a pile"):
        scene_start.check_start([m], t)


def test_the_ground_outside_the_grid_stays():
    from coaria.terrain.granular import OverlayTerrainView
    view = OverlayTerrainView(ground(), None)
    assert view.ground_level == 0.0 and view.heights_at(np.array([99.0]), np.array([0.0]))[0] == 0.0


def test_the_lidar_ground_outside_the_grid_stays():
    pytest.importorskip("numba")
    from coaria.backends.lidar_producer import LidarProducer
    from coaria.core.contracts import ClockDomain, Stamp
    from coaria.robots.lidar_mounts import LIDAR_MOUNTS
    t = ground()
    assert t.base_mean < -0.5
    lp = LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=10, wait=True)
    try:
        lp.enable_drain(4)
        T = np.eye(4)
        T[0, 3] = 20.0  # beside the grid
        lp.capture(Stamp(100_000_000, ClockDomain.SIM, 0), t, {"base": T})
        lp.poll()
        (frame, _), = lp.drain()
    finally:
        lp.close()
    below = frame.payload[:, 2] < -0.5
    low = np.sort(frame.payload[below, 2])
    assert len(low) > 1000
    assert np.median(low) == pytest.approx(-LIDAR_MOUNTS["cad_wl"]["roof"].xyz[2], abs=0.1)
