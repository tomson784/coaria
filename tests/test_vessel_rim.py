"""Vessel rim: material above a wall top (+ repose slope to the wall face) falls over the wall
(exact ledger), and the vessel-load display mesh is closed at the walls. CPU only."""
import pytest

np = pytest.importorskip("numpy")

from coaria.robots.dump_truck import CAD_TRUCK
from coaria.terrain.heightfield import MATERIALS
from coaria.terrain.vessel import VesselLoad

MAT = MATERIALS["crushed_stone"]
TAN = np.tan(np.radians(MAT.repose_angle_deg))


def _dump_near_y0(vl: VesselLoad, vol: float = 4.7, n: int = 40) -> list:
    """A bucket-wide dump 0.3 m from the y0 wall in several parts, settling between them
    (like the 20 Hz terrain tick). Returns the overflow (points, volumes) of every settle."""
    y = CAD_TRUCK.bed_y[0] + 0.3
    out = []
    for _ in range(n):
        vl.add_segment(np.array([-1.3, y]), np.array([1.3, y]), vol / n)
        out.append(vl.settle(iterations=3, rate=0.3))
    for _ in range(200):
        out.append(vl.settle(iterations=3, rate=0.3))
    return out


def _border_excess(vl: VesselLoad) -> float:
    """Largest border height above its cap (wall top + tan x distance to the wall face)."""
    cap = vl.border_cap()
    border = np.isfinite(cap)
    return float((vl.hf.height - cap)[border].max())


def test_border_never_exceeds_wall_top_plus_repose_and_ledger_is_exact():
    vl = VesselLoad(CAD_TRUCK.bed_box, MAT, wall_heights=CAD_TRUCK.wall_heights)
    out = _dump_near_y0(vl)
    over = sum(float(v.sum()) for _, v in out)
    assert over > 0.1  # a 4.7 m3 dump 0.3 m from the wall does not all stay in the bed
    assert vl.volume + over == pytest.approx(4.7, rel=1e-12)
    assert _border_excess(vl) <= 1e-12
    rim = CAD_TRUCK.rim_z
    # the y0 border row: at most one half-cell repose step above the rim
    assert vl.hf.height[:, 0].max() <= rim + TAN * (vl.hf.ys[0] - CAD_TRUCK.bed_y[0]) + 1e-12
    # the overflow lands outside the y0 wall
    pts = np.concatenate([p for p, v in out if len(v)])
    assert (pts[:, 1] < CAD_TRUCK.bed_y[0]).all()


def test_cap_uses_wall_face_distance_and_front_guard_is_higher():
    vl = VesselLoad(CAD_TRUCK.bed_box, MAT, wall_heights=CAD_TRUCK.wall_heights)
    cap = vl.border_cap()
    f, s, g = CAD_TRUCK.floor_z, CAD_TRUCK.side_height, CAD_TRUCK.guard_height
    h = vl.hf
    i = h.nx // 2
    assert cap[i, 0] == pytest.approx(f + s + TAN * (h.ys[0] - CAD_TRUCK.bed_y[0]))
    # the grid ends 4 cm short of the +y wall (23 cells for 2.34 m): larger distance there
    assert cap[i, -1] == pytest.approx(f + s + TAN * (CAD_TRUCK.bed_y[1] - h.ys[-1]))
    assert cap[i, -1] > cap[i, 0]
    j = h.ny // 2
    assert cap[-1, j] == pytest.approx(f + g + TAN * (CAD_TRUCK.bed_x[1] - h.xs[-1]))
    assert cap[-1, j] > cap[0, j]  # front guard above the tailgate
    assert cap[-1, 0] == pytest.approx(min(cap[-1, j], cap[i, 0]), abs=0.02)  # corner: lower
    assert np.isinf(cap[1:-1, 1:-1]).all()


def test_overflow_over_the_front_guard_needs_more_material():
    vl = VesselLoad(CAD_TRUCK.bed_box, MAT, wall_heights=CAD_TRUCK.wall_heights)
    x1 = CAD_TRUCK.bed_x[1] - 0.3
    vl.add_segment(np.array([x1, -0.6]), np.array([x1, 0.6]), 1.0)
    for _ in range(300):
        _pts, vols = vl.settle()
        assert len(vols) == 0  # 1 m3 against the guard stays below guard top + slope
    assert vl.volume == pytest.approx(1.0, rel=1e-12)
    assert vl.hf.height[-1].max() > CAD_TRUCK.rim_z  # higher than a side board would allow


def test_without_wall_heights_behaviour_is_unchanged():
    a = VesselLoad(CAD_TRUCK.bed_box, MAT)
    b = VesselLoad(CAD_TRUCK.bed_box, MAT)
    y = CAD_TRUCK.bed_y[0] + 0.3
    for v in (a, b):
        v.add_segment(np.array([-1.3, y]), np.array([1.3, y]), 4.7)
    for _ in range(100):
        a.hf.relax(iterations=3, rate=0.3)
        pts, vols = b.settle(iterations=3, rate=0.3)
        assert len(vols) == 0 and pts.shape == (0, 2)
    np.testing.assert_array_equal(a.hf.height, b.hf.height)
    assert b.border_cap() is None
    assert b.hf.height[:, 0].max() > CAD_TRUCK.rim_z + 0.5  # the old infinitely tall wall


def _edges_used_once(m) -> np.ndarray:
    e = np.sort(m.edges, axis=1)
    u, c = np.unique(e, axis=0, return_counts=True)
    return u[c == 1]


def test_vessel_load_mesh_reaches_the_walls_and_is_closed_down_to_the_floor():
    pytest.importorskip("trimesh")
    from coaria.backends.scene_assets import vessel_load_mesh
    vl = VesselLoad(CAD_TRUCK.bed_box, MAT, wall_heights=CAD_TRUCK.wall_heights)
    h = vl.hf
    col = np.full((h.nx, h.ny, 3), 0.5)
    assert vessel_load_mesh(vl, col) is None  # empty bed
    h.height += 0.5  # full bed
    h.height[20, 0] = CAD_TRUCK.rim_z + 0.05  # a bump at the wall
    m = vessel_load_mesh(vl, col)
    lo, hi = m.bounds
    assert lo[:2] == pytest.approx([CAD_TRUCK.bed_x[0], CAD_TRUCK.bed_y[0]])
    assert hi[:2] == pytest.approx([CAD_TRUCK.bed_x[1], CAD_TRUCK.bed_y[1]])  # no 4 cm gap
    assert lo[2] == pytest.approx(vl.floor)
    # every open edge lies on the floor: the sides are closed by skirts
    open_e = _edges_used_once(m)
    assert len(open_e) > 0 and np.allclose(m.vertices[open_e.ravel(), 2], vl.floor)
    # skirts face outwards: wall-face triangles have horizontal normals pointing out of the box
    n, c = m.face_normals, m.triangles_center
    y0 = np.isclose(m.vertices[m.faces][:, :, 1], CAD_TRUCK.bed_y[0]).all(1)
    assert y0.any() and (n[y0, 1] < -0.99).all()
    assert (c[y0, 2] <= h.height.max() + 0.02 + 1e-9).all()


def test_vessel_load_mesh_partial_load_is_closed_where_drawn():
    pytest.importorskip("trimesh")
    from coaria.backends.scene_assets import vessel_load_mesh
    vl = VesselLoad(CAD_TRUCK.bed_box, MAT, wall_heights=CAD_TRUCK.wall_heights)
    _dump_near_y0(vl, vol=3.0, n=20)
    m = vessel_load_mesh(vl, np.full((vl.hf.nx, vl.hf.ny, 3), 0.5))
    open_e = _edges_used_once(m)
    z = m.vertices[open_e.ravel(), 2]
    # open edges: on the floor (skirt bottoms) or where the drawn surface meets the bare floor
    # (both vertices at most min_depth + lift above it); never at the top of a heap
    assert (z <= vl.floor + 0.01 + 0.02 + 1e-9).all()
    assert m.vertices[:, 2].max() > vl.floor + 0.5


def test_corner_cells_spill_over_the_side_wall_not_the_tailgate():
    # tailgate and side boards have the same height: a tied corner cell goes over the side board
    vl = VesselLoad(CAD_TRUCK.bed_box, MAT, wall_heights=CAD_TRUCK.wall_heights)
    h = vl.hf
    h.height[0, 0] = h.height[0, -1] = CAD_TRUCK.rim_z + 0.5
    pts, vols = vl.spill_over_rim(offset=0.4)
    assert len(vols) == 2
    assert pts[:, 0] == pytest.approx([h.xs[0]] * 2)  # x kept: not pushed behind the tailgate
    assert sorted(pts[:, 1]) == pytest.approx([CAD_TRUCK.bed_y[0] - 0.4, CAD_TRUCK.bed_y[1] + 0.4])
    # tailgate-only cells still go out behind the tailgate
    h.height[0, h.ny // 2] = CAD_TRUCK.rim_z + 0.5
    pts, _ = vl.spill_over_rim(offset=0.4)
    assert pts[0] == pytest.approx([CAD_TRUCK.bed_x[0] - 0.4, h.ys[h.ny // 2]])


def test_deposit_cone_is_exact_and_peaked():
    from coaria.terrain.heightfield import HeightfieldTerrain
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (0.0, 0.0), MAT)
    v0 = t.total_volume()
    t.deposit_cone(2.0, 2.0, 0.05, radius=0.5)
    assert t.total_volume() == pytest.approx(v0 + 0.05, rel=1e-12)
    d = t.height - t.base
    i, j = np.unravel_index(np.argmax(d), d.shape)
    assert abs(t.xs[i] - 2.0) <= 0.05 and abs(t.ys[j] - 2.0) <= 0.05
    ring = d[np.isclose(np.hypot(*np.meshgrid(t.xs - 2.0, t.ys - 2.0, indexing="ij")), 0.4,
                        atol=0.05)]
    assert ring.max() < 0.5 * d.max()  # not a flat slab
    # partly outside the grid: still exact; fully outside: outside_volume
    t.deposit_cone(0.0, 0.0, 0.03, radius=0.5)
    t.deposit_cone(-5.0, -5.0, 0.02, radius=0.5)
    assert t.outside_volume == pytest.approx(0.02)
    assert t.total_volume() == pytest.approx(v0 + 0.10, rel=1e-12)
