"""Firm soil of the T0 terrain (`HeightfieldTerrain.firm`): the ledger in loose volume, the swell of
what is dug, loose soil that flows over firm soil, faces that break off. NumPy only."""
import copy
import pickle

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain import heightfield as hf
from coaria.terrain.heightfield import (
    MATERIALS,
    RELAX_ACTIVE_MIN_CELLS,
    BucketGeometry,
    BucketPose,
    FirmSoil,
    HeightfieldTerrain,
)
from coaria.terrain.protocol import ledger_errors, validate_material
from coaria.terrain.vessel import VesselLoad

SOIL = MATERIALS["soil"]
SWELL = SOIL.firm.swell
REPOSE = np.tan(np.radians(SOIL.repose_angle_deg))
OUTLINE = ((0.0, 0.0), (1.2, 0.0), (1.2, 0.9), (0.1, 0.9), (-0.1, 0.4))  # open towards +x
BUCKET = BucketGeometry(OUTLINE, (1.2, 0.0), (1.2, 0.9), 2.0)
BLADE = BucketGeometry(((0.0, 0.0), (0.2, 0.0), (0.2, 1.0), (0.0, 1.0)), (0.2, 0.0), (0.2, 1.0),
                       2.0, mode="push")


@pytest.fixture(params=["numba", "numpy"])
def kernel(request, monkeypatch):
    if request.param == "numba":
        pytest.importorskip("numba")
        monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
    else:
        monkeypatch.setenv("COARIA_TERRAIN_KERNEL", "numpy")
    assert hf.kernel_name() == request.param


def terrain(size=8.0, cell=0.1, relaxation="isotropic", **kw):
    return HeightfieldTerrain(size, size, cell, (-size / 2, -size / 2), SOIL,
                              relaxation=relaxation, **kw)


def firm_block(t, mask, height):
    """Firm soil with vertical sides on the cells of `mask`."""
    t.firm = np.where(mask, t.base + height, t.base)
    t.height = np.maximum(t.height, t.firm)


def drive(t, geom, start, velocity, steps, dt=0.02, relax=True, curl=0.0):
    """The tool moves without turning (curl: angle to the ground); the ledger is checked in every step."""
    v0, reps = t.total_volume(), []
    v = np.asarray(velocity, float)
    c, s = np.cos(curl), np.sin(curl)
    R = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
    for k in range(steps):
        pose = BucketPose(np.asarray(start, float) + v * k * dt, R, v)
        reps.append(t.interact(geom, pose, dt))
        assert ledger_errors(t, v0) == []
        if relax:
            t.relax_local(pose.origin)
            if k % 3 == 0:
                t.relax()
            assert ledger_errors(t, v0) == []
    return reps


def test_soil_is_loose_unless_asked():
    t = terrain()
    t.add_pile((0, 0), 2.0, 1.0)
    assert t.firm is None and t.firm_volume() == 0.0
    assert t.ground_volume() == float(np.sum(t.height - t.base)) * t.cell_area
    assert VesselLoad(((-1.0, 1.0), (-1.0, 1.0), 0.0), SOIL).hf.firm is None
    for name in ("crushed_stone", "coarse_rock"):
        t = HeightfieldTerrain(4, 4, 0.2, material=MATERIALS[name])
        with pytest.raises(ValueError, match="no firm soil"):
            t.add_pile((2, 2), 1.0, 1.0, firm=True)


def test_values_are_checked():
    for kw in ({"swell": 0.9}, {"swell": float("nan")}, {"angle_deg": 0.0}, {"angle_deg": 90.0}):
        with pytest.raises(ValueError, match="FirmSoil"):
            FirmSoil(**kw)
    import dataclasses
    with pytest.raises(TypeError, match="FirmSoil"):
        validate_material(dataclasses.replace(SOIL, firm=1.25))


def test_a_firm_pile_counts_as_the_loose_soil_that_it_gives():
    a, b = terrain(), terrain()
    a.add_pile((0, 0), 2.0, 1.0, 0.5)
    b.add_pile((0, 0), 2.0, 1.0, 0.5, firm=True)
    np.testing.assert_array_equal(a.height, b.height)
    assert b.firm_volume() == pytest.approx(a.ground_volume(), rel=1e-12)
    assert b.ground_volume() == pytest.approx(SWELL * a.ground_volume(), rel=1e-12)
    b.add_pile((3, 3), 0.5, 0.2)  # loose
    assert b.firm_volume() == pytest.approx(a.ground_volume(), rel=1e-12)
    c = terrain(firm_soil=FirmSoil(swell=1.4))
    c.add_pile((0, 0), 2.0, 1.0, 0.5, firm=True)
    assert c.ground_volume() == pytest.approx(1.4 * a.ground_volume(), rel=1e-12)


def test_a_firm_cut_swells_and_a_loose_one_does_not(kernel):
    """A blade takes 0.2 m off a block: 0.2 m loose, then firm, then 0.1 m loose on firm."""
    for loose, firm_cut in ((0.2, 0.0), (0.0, 0.2), (0.1, 0.1)):
        t = terrain()
        firm_block(t, np.ones(t.height.shape, bool), 1.0 - loose)
        t.height[:] = 1.0
        rep = t.interact(BLADE, BucketPose(np.array([0.0, 0.0, 0.8]), np.eye(3),
                                           np.array([0.5, 0.0, 0.0])), 0.02)
        cells = int((t.firm < 1.0 - loose - 1e-12).sum()) if firm_cut else None
        space = np.sum(np.minimum(t.height, 1.0) < 1.0 - 1e-9)
        assert rep.contact_depth == pytest.approx(0.2)
        area = (cells or space) * t.cell_area
        assert rep.cut_volume == pytest.approx(area * (0.2 - firm_cut + SWELL * firm_cut), rel=1e-9)


@pytest.mark.parametrize("cell", [0.1, 0.2])
@pytest.mark.parametrize("geom, start, velocity", [
    (BUCKET, (-3.5, 0, 0.1), (1.0, 0, 0)), (BUCKET, (-1.0, 0, 2.0), (0.1, 0, -0.6)),
    (BUCKET, (2.0, 0.3, 0.2), (-0.8, 0.1, 0)), (BLADE, (-3.5, 0, 0.5), (1.0, 0, 0)),
], ids=["into", "down", "back", "blade"])
def test_digging_keeps_the_ledger(kernel, geom, start, velocity, cell):
    t = terrain(cell=cell)
    t.add_pile((0.5, 0), 2.0, 1.2, 1.6, firm=True)
    t.deposit(0.5, 0.0, 0.4, 0.8)
    before = t.firm_volume()
    drive(t, geom, start, velocity, 150)
    assert t.firm_volume() < before - 0.05
    dug = before - t.firm_volume()  # space in place -> loose soil
    loose = float(np.sum(t.height - t.firm)) * t.cell_area + t.payload_volume + t.outside_volume
    assert loose == pytest.approx(0.4 + SWELL * dug, rel=1e-9)


def test_soil_swells_once(kernel):
    """The soil in the bucket is put down and dug again: it stays as much as it was."""
    t = terrain()
    t.add_pile((0.5, 0), 2.0, 1.0, 1.6, firm=True)
    drive(t, BUCKET, (-3.0, 0, 0.1), (1.0, 0, 0), 100, curl=0.5)
    v, t.payload_volume = t.payload_volume, 0.0
    assert v > 0.3
    u = terrain()
    u.add_pile((3.5, 3.5), 0.4, 0.2, firm=True)  # firm soil elsewhere
    u.deposit(0.0, 0.0, v, 0.6)
    u.relax(iterations=50)
    firm = u.firm.copy()
    drive(u, BLADE, (-2.0, 0, 0.0), (1.0, 0, 0), 100)
    np.testing.assert_array_equal(u.firm, firm)
    assert u.ground_volume() - SWELL * u.firm_volume() == pytest.approx(v, rel=1e-9)


def test_the_opening_share_sees_the_soil_in_place(kernel, monkeypatch):
    """The columns that are split between the opening and the shell are as high as they stood,
    not as high as the loose soil they give."""
    tops, share = [], HeightfieldTerrain._opening_share

    def record(self, geom, pose, pb, d, bottom, top, t_hi, hit):
        tops.append((bottom.copy(), top.copy(), hit.copy()))
        return share(self, geom, pose, pb, d, bottom, top, t_hi, hit)
    monkeypatch.setattr(HeightfieldTerrain, "_opening_share", record)
    t = terrain()
    firm_block(t, np.ones(t.height.shape, bool), 1.0)
    rep = t.interact(BUCKET, BucketPose(np.array([0.0, 0.0, 0.7]), np.eye(3),
                                        np.array([1.0, 0.0, 0.0])), 0.02)
    (bottom, top, hit), = tops
    assert hit.any() and bottom[hit].min() == pytest.approx(0.7) and np.allclose(top, 1.0)
    assert rep.contact_depth == pytest.approx(0.3)
    assert rep.cut_volume == pytest.approx(SWELL * (1.0 - bottom).sum() * t.cell_area, rel=1e-9)


def test_a_sink_that_puts_soil_back(kernel):
    """The soil comes back loose: the net cut counts loose soil, the depth the surface."""
    t = terrain()
    firm_block(t, np.ones(t.height.shape, bool), 1.0)
    v0 = t.total_volume()

    def sink(volume, geom, pose):
        i, j, removed, new_h = t.last_cut
        back = np.where(removed > 0, 0.1, 0.0)
        t.height[i:i + new_h.shape[0], j:j + new_h.shape[1]] += back
        return float(back.sum()) * t.cell_area
    t.cut_sink = sink
    rep = t.interact(BLADE, BucketPose(np.array([0.0, 0.0, 0.7]), np.eye(3),
                                       np.array([0.5, 0.0, 0.0])), 0.02)
    cells = int((t.firm < 0.99).sum())
    assert rep.contact_depth == pytest.approx(0.2)
    assert rep.cut_volume == pytest.approx(cells * t.cell_area * (SWELL * 0.3 - 0.1), rel=1e-9)
    assert ledger_errors(t, v0) == []


@pytest.mark.parametrize("cell", [0.1, 0.2])
@pytest.mark.parametrize("relaxation", ["axis", "isotropic"])
def test_a_heap_at_a_firm_wall_stays(relaxation, cell):
    """A half cone below the angle of repose lies against a wall 2 m high: it does not move, and
    a steeper one comes to rest at the angle of repose along the wall."""
    pytest.importorskip("numba")  # 6000 iterations
    t = terrain(6.4, cell, relaxation, firm_soil=FirmSoil(SWELL, 89.0))
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    wall = X < -1.6
    firm_block(t, wall, 2.0)
    r = np.hypot(X + 1.6, Y)
    heap = np.maximum(0.0, 0.8 - np.tan(np.radians(28.0)) * r)
    t.height = np.where(wall, t.height, heap)
    before = t.height.copy()
    t.relax(iterations=6000)
    assert np.abs(t.height - before).max() < 1e-9
    v0 = t.total_volume()
    t.height = np.where(wall, t.height, np.maximum(0.0, 1.2 - 1.2 * r))
    v0 = t.total_volume()
    t.relax(iterations=6000)
    assert t.total_volume() == pytest.approx(v0, rel=1e-9)
    along = t.height[np.argmax(~wall[:, 0])]  # the row of cells at the wall
    steep = np.degrees(np.arctan(np.abs(np.diff(along)).max() / cell))
    assert SOIL.repose_angle_deg - 6.0 < steep < SOIL.repose_angle_deg + 3.0


@pytest.mark.parametrize("azimuth", [0.0, 22.5, 45.0])
def test_loose_soil_does_not_stick_to_a_steep_firm_slope(kernel, azimuth):
    t = terrain(6.0, firm_soil=FirmSoil(SWELL, 60.0))
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    a = np.radians(azimuth)
    d = X * np.cos(a) + Y * np.sin(a)
    t.firm = np.clip(1.5 - np.tan(np.radians(48.0)) * (d + 1.0), 0.0, 1.5)
    t.height = t.firm + 0.03
    v0 = t.total_volume()
    t.relax(iterations=600)
    face = (t.firm > 0.4) & (t.firm < 1.2) & (np.abs(X) < 2.0) & (np.abs(Y) < 2.0)
    assert face.any() and (t.height - t.firm)[face].max() < 0.006
    assert t.total_volume() == pytest.approx(v0, rel=1e-9)


@pytest.mark.parametrize("cell", [0.1, 0.2])
def test_faces_break_off_down_to_their_angle(kernel, cell):
    t = terrain(8.0, cell)
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    firm_block(t, np.hypot(X, Y) < 1.6, 2.0)
    v0 = t.total_volume()
    for _ in range(400):
        t.relax()
    assert ledger_errors(t, v0) == []
    lim = np.tan(np.radians(SOIL.firm.angle_deg)) * cell
    for axis in (0, 1):
        z, h = np.swapaxes(t.firm, 0, axis), np.swapaxes(t.height, 0, axis)
        assert (z[1:] - h[:-1]).max() < 1.05 * lim and (z[:-1] - h[1:]).max() < 1.05 * lim
    assert t.firm.max() == pytest.approx(2.0)  # the middle still stands
    # as steep in every direction (the firm soil above the heap at its foot)
    r = np.linspace(0, 3.5, 700)
    u = copy.copy(t)
    u.height = t.firm
    edge = [r[np.argmax(u.heights_at(r * np.cos(b), r * np.sin(b)) < 1.7)]
            for b in np.radians(np.arange(0, 91, 15))]
    assert max(edge) - min(edge) < 1.5 * cell


def test_a_blocked_cell_neither_breaks_off_nor_takes_soil(kernel):
    t = terrain(4.0)
    X, _ = np.meshgrid(t.xs, t.ys, indexing="ij")
    firm_block(t, X < 0, 1.0)
    t.shove_blocked = (X > 0) & (X < 0.5)  # a tool stands at the wall
    before = t.height.copy(), t.firm.copy()
    for _ in range(50):
        assert t.relax() == 0.0
    np.testing.assert_array_equal(t.height, before[0])
    np.testing.assert_array_equal(t.firm, before[1])
    t.shove_blocked = None
    t.relax()
    assert t.firm.min() >= 0 and (t.firm < before[1]).any()


@pytest.mark.parametrize("relaxation", ["axis", "isotropic"])
def test_without_firm_soil_under_it_loose_soil_flows_as_before(kernel, relaxation):
    """`firm` at the base: the same bits as without it, in a pile that is dug."""
    a, b = terrain(relaxation=relaxation), terrain(relaxation=relaxation)
    assert a.height.size >= RELAX_ACTIVE_MIN_CELLS
    b.firm = b.base.copy()
    for t in (a, b):
        t.add_pile((0.5, 0), 2.5, 1.5, 0.3)
        drive(t, BUCKET, (-3.0, 0, 0.1), (1.0, 0, 0), 120)
    np.testing.assert_array_equal(a.height, b.height)
    assert (a.payload_volume, a.revision, a.total_volume()) == \
        (b.payload_volume, b.revision, b.total_volume())
    np.testing.assert_array_equal(b.firm, b.base)


def test_numba_gives_the_bits_of_numpy(monkeypatch):
    pytest.importorskip("numba")
    rng = np.random.default_rng(5)
    for k in range(12):
        nx, ny = (int(v) for v in rng.integers(3, 70, 2))
        t = HeightfieldTerrain(nx * 0.1, ny * 0.1, 0.1, material=SOIL)
        t.firm = rng.random((nx, ny)) * rng.choice([0.0, 0.3, 1.5])
        t.height = t.firm + rng.random((nx, ny)) * rng.choice([0.0, 0.05, 0.6])
        blocked = rng.random((nx, ny)) < 0.1 if k % 2 else None
        out = []
        for name in ("numba", "numpy"):
            monkeypatch.setenv("COARIA_TERRAIN_KERNEL", name)
            u = copy.deepcopy(t)
            moved = u.relax(iterations=3, blocked=blocked)
            moved += u.relax(iterations=4, tol=0.005, rate=0.4,
                             window=(1, nx, 0, ny - 1),
                             blocked=None if blocked is None else blocked[1:nx, 0:ny - 1])
            out.append((moved, u.height, u.firm))
        assert out[0][0] == out[1][0]
        np.testing.assert_array_equal(out[0][1], out[1][1])
        np.testing.assert_array_equal(out[0][2], out[1][2])
        assert u.total_volume() == pytest.approx(t.total_volume(), rel=1e-12)


def test_active_windows_leave_nothing_out(kernel):
    t = terrain(12.0)
    t.add_pile((-3, -3), 1.5, 1.5, 1.3, firm=True)
    t.add_pile((3, 2), 1.5, 1.5, 0.2)
    a, b = copy.deepcopy(t), copy.deepcopy(t)
    none = np.zeros(t.height.shape, bool)
    for _ in range(40):
        a.relax()
        b.relax(blocked=none)  # every cell
    np.testing.assert_array_equal(a.height, b.height)
    np.testing.assert_array_equal(a.firm, b.firm)


def test_ledger_check_finds_firm_soil_that_was_left_standing():
    t = terrain()
    t.add_pile((0, 0), 2.0, 1.0, 0.5, firm=True)
    v0 = t.total_volume()
    assert ledger_errors(t, v0) == []
    t.height = np.minimum(t.height, 0.5)  # without lowering firm
    assert any("firm soil above the surface" in e for e in ledger_errors(t, t.total_volume()))
    t.firm = t.base - 0.1
    assert any("firm soil below base" in e for e in ledger_errors(t, t.total_volume()))


def test_copies_and_older_states():
    t = terrain()
    t.add_pile((0, 0), 2.0, 1.0, 0.5, firm=True)
    for u in (copy.deepcopy(t), pickle.loads(pickle.dumps(t))):
        assert u.firm is not t.firm
        assert u.total_volume() == t.total_volume()
    state = terrain().__getstate__()
    del state["firm"], state["firm_soil"]
    u = HeightfieldTerrain.__new__(HeightfieldTerrain)
    u.__setstate__(state)
    assert u.firm is None and u.total_volume() == 0.0
    t.base = np.full(t.height.shape, 0.2)
    assert t.firm.min() == 0.2
