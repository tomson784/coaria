"""LiDAR objects besides the terrain (pure NumPy, no Genesis)."""

import pytest

np = pytest.importorskip("numpy")

from coaria.rendering.lidar_model import LidarPattern, scan_heightfield
from coaria.rendering.lidar_objects import (
    IntersectStats,
    LidarObjects,
    boxes,
    concat,
    intersect,
    spheres,
    surface_samples,
    urdf_joints,
    urdf_link_poses,
    vessel_field,
)
from coaria.robots.dump_truck import CAD_TRUCK, pose_matrix
from coaria.terrain.heightfield import MATERIALS
from coaria.terrain.vessel import VesselLoad


def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def test_ray_box_distance_and_normal_axis_aligned():
    obj = boxes([(5.0, 0.0, 0.0)], [(2.0, 2.0, 2.0)])
    d = np.array([[1.0, 0, 0], [-1.0, 0, 0], [0, 1.0, 0], [np.cos(0.1), np.sin(0.1), 0]])
    t, n = intersect(obj, np.zeros(3), d, 100.0)
    assert t[0] == pytest.approx(4.0)
    assert np.allclose(n[0], (-1, 0, 0))
    assert np.isinf(t[1]) and np.isinf(t[2]) and np.allclose(n[1:3], 0)
    assert t[3] == pytest.approx(4.0 / np.cos(0.1))
    assert np.allclose(n[3], (-1, 0, 0))


def test_ray_box_rotated_and_top_face():
    # a box turned 45 deg about z: its corner points at the origin, sqrt(2) closer
    obj = boxes([(5.0, 0.0, 0.0)], [(2.0, 2.0, 2.0)], R=[_rz(np.pi / 4)])
    t, n = intersect(obj, np.zeros(3), np.array([[1.0, 0, 0]]), 100.0)
    assert t[0] == pytest.approx(5.0 - np.sqrt(2.0))
    # straight down onto a box top
    obj = boxes([(0.0, 0.0, 0.0)], [(1.0, 1.0, 1.0)])
    t, n = intersect(obj, np.array([0.1, 0.2, 3.0]), np.array([[0, 0, -1.0]]), 100.0)
    assert t[0] == pytest.approx(2.5) and np.allclose(n[0], (0, 0, 1))


def test_box_in_a_frame_moves_with_the_pose():
    T = pose_matrix(10.0, 3.0, np.pi / 2)
    obj = boxes([(1.0, 0.0, 0.5)], [(0.2, 0.2, 1.0)], T)
    assert np.allclose(obj.box_c[0], (10.0, 4.0, 0.5))
    o = np.array([10.0, 0.0, 0.5])
    t, n = intersect(obj, o, np.array([[0, 1.0, 0]]), 100.0)
    assert t[0] == pytest.approx(3.9)
    assert np.allclose(n[0], (0, -1, 0), atol=1e-12)


def test_box_containing_the_origin_is_skipped_and_counted():
    obj = boxes([(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)], [(2.0, 2.0, 2.0), (1.0, 1.0, 1.0)])
    st = IntersectStats()
    t, _ = intersect(obj, np.zeros(3), np.array([[1.0, 0, 0], [-1.0, 0, 0]]), 100.0, st)
    assert st.inside == 1
    assert t[0] == pytest.approx(4.5) and np.isinf(t[1])


def test_ray_sphere_and_nearest_object_wins():
    obj = concat(spheres([(5.0, 0.0, 0.0)], 1.0), boxes([(8.0, 0.0, 0.0)], [(1, 1, 1)]),
                 boxes([(0.0, 6.0, 0.0)], [(1, 1, 1)]))
    d = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]])
    t, n = intersect(obj, np.zeros(3), d, 100.0)
    assert t[0] == pytest.approx(4.0) and np.allclose(n[0], (-1, 0, 0))
    assert t[1] == pytest.approx(5.5) and np.allclose(n[1], (0, -1, 0))
    assert np.isinf(t[2])
    # beyond rmax: nothing
    t, _ = intersect(obj, np.zeros(3), d, 3.0)
    assert np.all(np.isinf(t))


def _brute(o, d, c, R, h, sc, sr):
    """Reference: every ray against every box (slabs) and sphere."""
    t = np.full(len(d), np.inf)
    for k in range(len(c)):
        ob = R[k].T @ (o - c[k])
        db = d @ R[k]
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (-h[k] - ob) / db
            t2 = (h[k] - ob) / db
        lo = np.nanmax(np.minimum(t1, t2), axis=1)
        hi = np.nanmin(np.maximum(t1, t2), axis=1)
        ok = (hi >= lo) & (lo >= 0)
        t = np.where(ok, np.minimum(t, lo), t)
    for k in range(len(sc)):
        v = sc[k] - o
        tc = d @ v
        disc = sr[k] ** 2 - (v @ v - tc * tc)
        t0 = tc - np.sqrt(np.maximum(disc, 0))
        ok = (disc >= 0) & (t0 >= 0)
        t = np.where(ok, np.minimum(t, t0), t)
    return t


@pytest.mark.parametrize("seed", [3, 4, 5])
def test_broad_phase_matches_brute_force(seed):
    """The azimuth-sorted broad phase loses no hit: same distances as testing every ray
    against every box / sphere (random boxes all around, also across the +-pi azimuth seam,
    one overhead, plus a vertical ray)."""
    rng = np.random.default_rng(seed)
    c = rng.uniform(-8, 8, (40, 3))
    c[0] = (-6.0, 0.05, 0.0)  # straddles azimuth +-pi
    c[1] = (0.0, 0.0, 6.0)  # overhead
    s = rng.uniform(0.2, 2.0, (40, 3))
    R = np.array([_rz(a) for a in rng.uniform(0, np.pi, 40)])
    sc = rng.uniform(-8, 8, (15, 3))
    sr = rng.uniform(0.1, 1.0, 15)
    obj = concat(boxes(c, s, R=R), spheres(sc, sr))
    d = rng.normal(size=(4000, 3))
    d[0] = (0, 0, 1.0)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    o = np.array([0.3, -0.2, 0.1])
    keep = ~np.all(np.abs(np.einsum("kji,kj->ki", R, o - c)) <= s / 2, axis=1)
    t1, _ = intersect(obj, o, d, 100.0)
    t2 = _brute(o, d, c[keep], R[keep], s[keep] / 2, sc, sr)
    assert np.isfinite(t1).sum() > 300 and np.isfinite(t1[0])
    assert np.allclose(t1, t2, rtol=0, atol=1e-9, equal_nan=False) or np.array_equal(
        np.isinf(t1), np.isinf(t2))
    fin = np.isfinite(t2)
    assert np.array_equal(np.isfinite(t1), fin)
    assert np.allclose(t1[fin], t2[fin], atol=1e-9)


def _flat(nx=200, ny=200, cell=0.2, z=0.0):
    return np.full((nx, ny), z), -nx * cell / 2, -ny * cell / 2, cell


def test_scan_takes_the_nearer_of_terrain_and_objects():
    h, x0, y0, cell = _flat()
    pat = LidarPattern("t", (-10.0, -5.0, 0.0), 360, 0.5, 60.0)
    T = np.eye(4)
    T[2, 3] = 2.0
    base = scan_heightfield(h, x0, y0, cell, T, pat)
    # a wall 6 m ahead (x), 4 m high: the beams that hit it stop there
    wall = boxes([(6.5, 0.0, 2.0)], [(1.0, 4.0, 4.0)])
    pts = scan_heightfield(h, x0, y0, cell, T, pat, objects=wall)
    on_wall = np.abs(pts[:, 0] - 6.0) < 1e-6
    assert on_wall.sum() > 10
    # the forward channel at 0 deg hits nothing without the wall, the wall with it
    assert len(pts) > len(base)
    # no point lies behind the wall within its y extent and height
    behind = (pts[:, 0] > 6.0 + 1e-6) & (np.abs(pts[:, 1]) < 2.0) & (pts[:, 2] + 2.0 < 4.0)
    assert not behind.any()
    # the wall's intensity: normal incidence at 6 m -> cos * 1
    i = pts[on_wall & (np.abs(pts[:, 1]) < 1e-6) & (np.abs(pts[:, 2]) < 1e-6), 3]
    assert i.size == 1 and i[0] == pytest.approx(1.0)


def test_scan_without_objects_is_bit_identical():
    rng = np.random.default_rng(0)
    h = rng.uniform(0, 1.5, (120, 90))
    pat = LidarPattern("t", (-15.0, -7.0, -1.0, 3.0), 512, 0.5, 80.0)
    T = np.eye(4)
    T[:3, 3] = (1.0, 2.0, 4.0)
    a = scan_heightfield(h, -12.0, -9.0, 0.2, T, pat, ground_z=0.0)
    for objs in (None, LidarObjects(), concat()):
        b = scan_heightfield(h, -12.0, -9.0, 0.2, T, pat, ground_z=0.0, objects=objs)
        assert a.tobytes() == b.tobytes()
    # xyzirt too
    a = scan_heightfield(h, -12.0, -9.0, 0.2, T, pat, fields="xyzirt", scan_period_s=0.1)
    b = scan_heightfield(h, -12.0, -9.0, 0.2, T, pat, fields="xyzirt", scan_period_s=0.1,
                         objects=LidarObjects())
    assert a.tobytes() == b.tobytes()


def test_object_closer_than_rmin_blocks_the_beam():
    h, x0, y0, cell = _flat()
    pat = LidarPattern("t", (-30.0,), 8, 0.5, 60.0)
    T = np.eye(4)
    T[2, 3] = 2.0
    roof = boxes([(0.0, 0.0, 1.85)], [(3.0, 3.0, 0.1)])  # 0.1 m below the sensor
    assert len(scan_heightfield(h, x0, y0, cell, T, pat)) == 8
    assert len(scan_heightfield(h, x0, y0, cell, T, pat, objects=roof)) == 0


def test_xyzirt_ring_time_of_object_points():
    h, x0, y0, cell = _flat()
    pat = LidarPattern("t", (-5.0, 0.0), 64, 0.5, 60.0)
    T = np.eye(4)
    T[2, 3] = 2.0
    wall = boxes([(10.0, 0.0, 2.0)], [(1.0, 30.0, 6.0)])
    a = scan_heightfield(h, x0, y0, cell, T, pat, objects=wall)
    b = scan_heightfield(h, x0, y0, cell, T, pat, objects=wall, fields="xyzirt",
                         scan_period_s=0.1)
    assert np.array_equal(a, b[:, :4])
    k = np.round(np.arctan2(b[:, 1], b[:, 0]) / (2 * np.pi / 64)) % 64
    assert np.allclose(b[:, 5], k * 0.1 / 64, atol=1e-7)


def test_vessel_load_is_seen_in_the_truck_frame():
    T = pose_matrix(20.0, 5.0, np.pi / 2)
    vl = VesselLoad(CAD_TRUCK.bed_box, MATERIALS["crushed_stone"],
                    wall_heights=CAD_TRUCK.wall_heights)
    empty = vessel_field(vl, T)
    assert empty.n_boxes == 0 and len(empty.fields) == 1 and empty.names == ("load",)
    o = T[:3, :3] @ np.array([0.0, 0.0, 8.0]) + T[:3, 3]  # 8 m above the bed centre
    down = np.array([[0, 0, -1.0]])
    t, n = intersect(empty, o, down, 100.0)
    assert t[0] == pytest.approx(8.0 - CAD_TRUCK.floor_z, abs=1e-6)  # the floor
    assert np.allclose(n[0], (0, 0, 1), atol=1e-9)
    vl.hf.height[:] += 0.5  # a flat 0.5 m load
    vl.hf.revision += 1
    t, _ = intersect(vessel_field(vl, T), o, down, 100.0)
    assert t[0] == pytest.approx(8.0 - CAD_TRUCK.floor_z - 0.5, abs=1e-6)
    vl.hf.height[20:33, 6:17] += 0.3  # a mound (not level: the height-field march)
    vl.hf.revision += 1
    t, n = intersect(vessel_field(vl, T), o, down, 100.0)
    assert t[0] == pytest.approx(8.0 - CAD_TRUCK.floor_z - 0.8, abs=2e-3)
    assert np.allclose(n[0], (0, 0, 1), atol=1e-6)
    t, _ = intersect(empty, o, down, 100.0)  # the snapshot copied the heights
    assert t[0] == pytest.approx(8.0 - CAD_TRUCK.floor_z, abs=1e-6)


def test_surface_samples_cover_large_triangles():
    tri = np.array([[[0, 0, 0], [4, 0, 0], [0, 4, 0]]], dtype=float)
    p = surface_samples(tri, 0.5)
    assert len(p) > 30 and np.all(p[:, 0] + p[:, 1] <= 4 + 1e-9)
    assert np.any(np.linalg.norm(p - (1.3, 1.3, 0), axis=1) < 0.3)


URDF = """<robot name="r">
  <link name="base"><collision><origin xyz="0 0 0.5"/><geometry><box size="2 1 1"/></geometry>
  </collision></link>
  <link name="arm"><collision><origin xyz="1 0 0"/><geometry><cylinder radius="0.1" length="2"/>
  </geometry></collision></link>
  <link name="wheel"><collision><geometry><sphere radius="0.4"/></geometry></collision></link>
  <link name="deco"/>
  <link name="follower"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
  </link>
  <joint name="lift" type="revolute"><parent link="base"/><child link="arm"/>
    <origin xyz="0 0 1"/><axis xyz="0 1 0"/><limit lower="-1" upper="1"/></joint>
  <joint name="spin" type="continuous"><parent link="base"/><child link="wheel"/>
    <origin xyz="-1 0 0"/><axis xyz="0 1 0"/></joint>
  <joint name="fix" type="fixed"><parent link="base"/><child link="deco"/></joint>
  <joint name="mim" type="prismatic"><parent link="base"/><child link="follower"/>
    <origin xyz="0 2 0"/><axis xyz="0 0 1"/><mimic joint="lift" multiplier="2" offset="0.5"/>
  </joint>
</robot>"""


def test_urdf_link_poses_follow_joints_mimic_and_continuous():
    """`urdf_link_poses` (shared by the LiDAR link meshes): revolute and mimic prismatic joints
    move their links; continuous joints only with `continuous=True`."""
    import xml.etree.ElementTree as ET
    joints, parent = urdf_joints(ET.fromstring(URDF))
    links = ("base", "arm", "wheel", "follower")
    B = pose_matrix(3.0, 0.0, 0.0)
    P = urdf_link_poses(joints, parent, links, {"lift": 0.0, "spin": 1.0}, B)
    assert np.allclose(P["base"], B)
    assert np.allclose(P["arm"][:3, 3], (3.0, 0, 1.0))
    assert np.allclose(P["wheel"][:3, :3], np.eye(3))  # continuous at 0 by default
    Pc = urdf_link_poses(joints, parent, links, {"spin": 1.0}, B, continuous=True)
    assert not np.allclose(Pc["wheel"][:3, :3], np.eye(3))
    # mimic prismatic: 2 * lift + 0.5 along z
    assert np.allclose(P["follower"][:3, 3], (3.0, 2.0, 0.5))
    P2 = urdf_link_poses(joints, parent, links, {"lift": 0.5}, B)
    assert np.allclose(P2["follower"][:3, 3], (3.0, 2.0, 1.5))
    # the arm turned about y by 0.5 rad: a point 1 m along its x moves on the circle
    tip = P2["arm"] @ np.array([1.0, 0, 0, 1])
    assert np.allclose(tip[:3], (3.0 + np.cos(0.5), 0.0, 1.0 - np.sin(0.5)))


def test_link_meshes_skip_unresolved_package_meshes():
    """An unresolvable package:// mesh is skipped and reported, not guessed."""
    from coaria.rendering.lidar_mesh import LinkMeshes
    lm = LinkMeshes('<robot name="m"><link name="b"><visual><geometry><mesh filename='
                    '"package://x/y.stl"/></geometry></visual></link></robot>', warm_up=False)
    assert len(lm) == 0 and lm.skipped and lm.skipped[0][0] == "b"


def test_frame_heightfield_is_open_below_its_floor_plate():
    """A loaded (non-level) and an empty (level) field are both solid only from `thickness`
    below the lowest cell up to the surface: no phantom wall under a raised bed."""
    from coaria.rendering.lidar_objects import FrameHeightfield, LidarObjects
    level = np.full((20, 10), 1.0)
    loaded = level.copy()
    loaded[5, 5] = 1.3
    for h in (level, loaded):
        objs = LidarObjects(fields=(FrameHeightfield(h, 0.0, 0.0, 0.1, np.eye(4)),))
        side = np.array([[1.0, 0.0, 0.0]])
        t, n = intersect(objs, (-1.0, 0.5, 0.95), side, 50.0)  # into the plate's side
        assert t[0] == pytest.approx(1.0) and np.allclose(n[0], (-1, 0, 0))
        for z in (0.5, -5.0):  # under the plate: nothing
            t, _ = intersect(objs, (-1.0, 0.5, z), side, 50.0)
            assert np.isinf(t[0])
        # from under the footprint, pointing down or sideways: nothing
        t, _ = intersect(objs, (1.0, 0.5, -3.0), np.array([[0, 0, -1.0], [1.0, 0, 0]]), 50.0)
        assert np.isinf(t).all()
        # from under the footprint, pointing up: the plate's underside
        t, n = intersect(objs, (1.0, 0.5, -3.0), np.array([[0, 0, 1.0]]), 50.0)
        assert t[0] == pytest.approx(3.9) and np.allclose(n[0], (0, 0, -1))
        # from above: the surface
        t, _ = intersect(objs, (0.55, 0.55, 5.0), np.array([[0, 0, -1.0]]), 50.0)
        assert t[0] == pytest.approx(5.0 - h[5, 5], abs=2e-3)
