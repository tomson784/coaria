"""LiDAR pattern, sensor model and mounts."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")

from coaria.rendering.lidar_model import (
    LIDAR_FIELDS,
    PRESETS,
    HmaxCache,
    LidarPattern,
    lidar_pattern,
    make_sensor_T,
    mount_T,
    ring_time,
    scan,
    scan_heightfield,
)
from coaria.robots.kinematics import rpy_matrix
from coaria.robots.lidar_mounts import LIDAR_MOUNTS, LidarMount, lidar_mount
from coaria.terrain.granular import OverlayTerrainView
from coaria.terrain.heightfield import HeightfieldTerrain
from coaria.terrain.raycast import coarse_radius_cells, dilate_max


def flat(size=40.0, cell=0.1, z=0.0):
    t = HeightfieldTerrain(size, size, cell, (-size / 2, -size / 2), base_height=z)
    return t


def pose(xyz, rpy_deg=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*np.radians(rpy_deg))
    T[:3, 3] = xyz
    return T


def test_presets():
    g16, g32 = PRESETS["generic16"], PRESETS["generic32"]
    assert g16.elevations_deg == tuple(float(v) for v in range(-15, 16, 2))
    assert g16.channels == 16 and g16.n_azimuth == 1024 and (g16.rmin, g16.rmax) == (0.5, 100.0)
    assert g32.channels == 32 and g32.elevations_deg[0] == -22.5
    assert g32.elevations_deg[-1] == 22.5 and g32.n_azimuth == 1024
    assert lidar_pattern() is g16 and lidar_pattern("generic32") is g32
    assert lidar_pattern(g32) is g32
    with pytest.raises(ValueError):
        lidar_pattern("vlp16")
    with pytest.raises(ValueError):
        LidarPattern("bad", (), 10)
    with pytest.raises(ValueError):
        LidarPattern("bad", (0.0,), 10, rmin=5.0, rmax=1.0)


def test_directions_convention():
    p = LidarPattern("t", (-10.0, 0.0, 30.0), 4)
    d = p.directions()
    assert d.shape == (12, 3)
    np.testing.assert_allclose(np.linalg.norm(d, axis=1), 1.0)
    # channel-major rows; azimuth 0 = +x, counter-clockwise (+y at 90 deg)
    np.testing.assert_allclose(d[4], [1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(d[5], [0, 1, 0], atol=1e-12)
    np.testing.assert_allclose(d[6], [-1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(d[8], [np.cos(np.radians(30)), 0, np.sin(np.radians(30))])
    assert d[0, 2] < 0
    with pytest.raises(ValueError):
        d[0, 0] = 2.0  # read-only (shared cache)


def test_flat_ground_points_in_sensor_frame_and_intensity():
    t = flat()
    T = pose((1.0, 2.0, 2.0), (0, 0, 90))  # yawed 90 deg: sensor x = world y
    pts = scan(t, T, "generic16")
    assert pts.dtype == np.float32 and pts.shape[1] == 4
    # 8 downward channels; the rays within the 40 m grid hit, upward ones never
    assert 0 < len(pts) <= 8 * 1024
    np.testing.assert_allclose(pts[:, 2], -2.0, atol=1e-4)  # ground 2 m below the sensor
    r = np.linalg.norm(pts[:, :3], axis=1)
    assert r.min() >= 0.5
    # intensity = cos(incidence) * min(1, (10/r)^2); on flat ground cos = 2 / r
    np.testing.assert_allclose(pts[:, 3], (2.0 / r) * np.minimum(1.0, (10.0 / r) ** 2),
                               atol=1e-4)
    assert pts[:, 3].min() >= 0 and pts[:, 3].max() <= 1
    # world points from the sensor frame lie on the ground
    w = pts[:, :3].astype(float) @ T[:3, :3].T + T[:3, 3]
    np.testing.assert_allclose(w[:, 2], 0.0, atol=1e-4)
    # -15 deg channel at 2 m: range 2 / sin(15) = 7.73 m; -1 and -3 deg leave the grid
    assert r.min() == pytest.approx(2.0 / np.sin(np.radians(15)), abs=1e-3)
    assert r.max() < 2.0 / np.sin(np.radians(4))


def test_pile_occludes_and_view_compatible():
    t = flat()
    t.add_pile((6.0, 0.0), 2.5, 2.0)
    T = pose((0.0, 0.0, 1.5))
    pts = scan(t, T, "generic32")
    ahead = pts[(np.abs(np.arctan2(pts[:, 1], pts[:, 0])) < 0.05)]
    # beams toward the pile hit it before reaching the far ground behind it
    assert np.linalg.norm(ahead[:, :3], axis=1).max() < 8.6
    v = OverlayTerrainView(t, None)
    np.testing.assert_array_equal(scan(v, T, "generic32"), pts)
    np.testing.assert_array_equal(
        scan_heightfield(t.height, t.x0, t.y0, t.cell, T, PRESETS["generic32"]), pts)


def test_rmin_and_noise():
    t = flat()
    T = pose((0.0, 0.0, 0.3))
    near = scan(t, T, LidarPattern("n", (-89.0, -60.0), 8, rmin=0.5, rmax=10.0))
    assert len(near) == 0  # the ground is inside rmin: no points at rmin
    T = pose((0.0, 0.0, 2.0))
    a = scan(t, T, "generic16")
    b = scan(t, T, "generic16")
    np.testing.assert_array_equal(a, b)  # deterministic by default
    with pytest.raises(ValueError):
        scan(t, T, "generic16", noise_std=0.02)
    n1 = scan(t, T, "generic16", noise_std=0.02, rng=np.random.default_rng(3))
    n2 = scan(t, T, "generic16", noise_std=0.02, rng=np.random.default_rng(3))
    np.testing.assert_array_equal(n1, n2)
    assert len(n1) == len(a)
    dr = np.linalg.norm(n1[:, :3], axis=1) - np.linalg.norm(a[:, :3], axis=1)
    assert 0.01 < dr.std() < 0.03
    # noise is along the beam: directions unchanged
    np.testing.assert_allclose(n1[:, :3] / np.linalg.norm(n1[:, :3], axis=1, keepdims=True),
                               a[:, :3] / np.linalg.norm(a[:, :3], axis=1, keepdims=True),
                               atol=1e-5)


def test_tilted_sensor():
    t = flat()
    T = pose((0.0, 0.0, 2.0), (0, 20, 0))  # pitched 20 deg nose down (positive pitch)
    pts = scan(t, T, "generic16")
    w = pts[:, :3].astype(float) @ T[:3, :3].T + T[:3, 3]
    np.testing.assert_allclose(w[:, 2], 0.0, atol=1e-4)
    fwd = np.abs(np.arctan2(pts[:, 1], pts[:, 0])) < 0.01
    back = np.abs(np.abs(np.arctan2(pts[:, 1], pts[:, 0])) - np.pi) < 0.01
    assert fwd.sum() > back.sum()  # more channels hit ahead than behind


def test_hmax_cache():
    t = flat()
    t.add_pile((3.0, 0.0), 2.0, 1.0)
    c = HmaxCache()
    g = c.for_terrain(t)
    np.testing.assert_array_equal(g, dilate_max(t.height, coarse_radius_cells(t.cell, 1.0)))
    assert c.for_terrain(t) is g and c.builds == 1
    assert c.for_terrain(OverlayTerrainView(t, None)) is g  # a view of the same terrain
    t.add_pile((-3.0, 0.0), 2.0, 1.0)  # revision changes
    g2 = c.for_terrain(t)
    assert g2 is not g and c.builds == 2
    assert c.for_terrain(t, coarse_step=0.5) is not g2 and c.builds == 3
    assert c.for_terrain(flat()) is not None and c.builds == 4  # another terrain object
    T = pose((0.0, 0.0, 2.0))
    np.testing.assert_array_equal(scan(t, T, "generic16", hmax_grid=c.for_terrain(t)),
                                  scan(t, T, "generic16"))
    with pytest.raises(ValueError):
        g2[0, 0] = 1.0


def test_mount_transform_convention():
    m = LidarMount("base", (1.0, 0.5, 2.0), (10.0, 20.0, 30.0))
    T = mount_T(m)
    np.testing.assert_allclose(T[:3, :3], rpy_matrix(*np.radians([10, 20, 30])))
    np.testing.assert_allclose(T[:3, 3], [1.0, 0.5, 2.0])
    parent = pose((5.0, 0.0, 0.0), (0, 0, 90))
    S = make_sensor_T(parent, LidarMount("base", (1.0, 0.0, 2.0)))
    np.testing.assert_allclose(S[:3, 3], [5.0, 1.0, 2.0], atol=1e-12)
    np.testing.assert_allclose(S[:3, 0], [0, 1, 0], atol=1e-12)


def test_lidar_mounts_table():
    expected = {"cad_wl", "cad_backhoe", "cad_backhoe20", "cad_dozer",
                "cad_truck"}
    assert set(LIDAR_MOUNTS) == expected
    for model, mounts in LIDAR_MOUNTS.items():
        m = mounts["roof"]
        assert m.rpy_deg == (0.0, 0.0, 0.0) and m.note
        assert m.parent == ("swing_link" if model in ("cad_backhoe", "cad_backhoe20") else "base")
        assert 1.5 < m.xyz[2] < 3.5
    assert lidar_mount("cad_dozer") is LIDAR_MOUNTS["cad_dozer"]["roof"]
    for private in ("local_test_a", "local_test_b"):
        with pytest.raises(ValueError):
            lidar_mount(private)
    with pytest.raises(ValueError):
        lidar_mount("cad_wl", "front")
    o = lidar_mount("cad_wl", override={"parent": "base", "xyz": [0, 0, 3], "rpy_deg": [0, 5, 0]})
    assert o.xyz == (0.0, 0.0, 3.0) and o.rpy_deg == (0.0, 5.0, 0.0)
    assert lidar_mount("cad_wl", override=o) is o
    with pytest.raises(ValueError):
        LidarMount.from_dict({"xyz": [0, 0, 1], "fov": 3})
    with pytest.raises(ValueError):
        LidarMount("base", (0.0, 1.0))


def test_ground_outside_the_grid_returns_from_the_flat_ground():
    """With `ground_z` a beam that leaves a small grid returns from the drawn ground
    plane around it (same height); without it the beam has no return."""
    import numpy as np

    from coaria.rendering.lidar_model import lidar_pattern, scan_heightfield
    pat = lidar_pattern("generic16")
    h = np.zeros((40, 40))  # 4 m x 4 m around the sensor: the -15 deg ring lands at ~9 m
    T = np.eye(4)
    T[:3, 3] = (2.0, 2.0, 2.5)
    none = scan_heightfield(h, 0.0, 0.0, 0.1, T, pat)
    flat = scan_heightfield(h, 0.0, 0.0, 0.1, T, pat, ground_z=0.0)
    assert len(none) == 0
    assert len(flat) > 1000
    assert np.allclose(flat[:, 2], -2.5, atol=1e-4)  # level sensor 2.5 m above the ground
    assert np.all((flat[:, 3] >= 0) & (flat[:, 3] <= 1))
    # a grid that covers the ring gives the same cloud as the plane (both flat at z = 0)
    big = scan_heightfield(np.zeros((400, 400)), -18.0, -18.0, 0.1, T, pat, ground_z=0.0)
    assert len(big) == len(flat)
    assert np.allclose(np.sort(big[:, 0]), np.sort(flat[:, 0]), atol=2e-3)


def test_ground_plane_before_the_grid_side_has_no_phantom_wall():
    # Sensor 20 m outside a flat 10 m grid: rays meet the plane before the grid's side.
    h = np.zeros((100, 100))
    T = np.eye(4)
    T[:3, 3] = (-20.0, 5.0, 2.0)
    pts = scan_heightfield(h, 0.0, 0.0, 0.1, T, "generic16", ground_z=0.0)
    z_world = pts[:, 2] + 2.0
    assert len(pts) > 0
    assert np.all(np.abs(z_world) < 1e-6)


def test_beam_blocked_inside_rmin_gives_no_plane_return():
    # Sensor buried 0.3 m inside a tall block at the grid edge: every beam is blocked inside
    # rmin (0.5 m) and must not come back from the ground plane outside the grid.
    h = np.full((10, 10), 3.0)
    T = np.eye(4)
    T[:3, 3] = (0.2, 0.5, 2.7)
    pts = scan_heightfield(h, 0.0, 0.0, 0.1, T, "generic16", ground_z=0.0)
    assert len(pts) == 0


# ------------------------------------------------------------------ ring / time
def test_xyzirt_fields_ring_and_time_from_the_beam():
    """fields "xyzirt": the first four columns are the xyzi scan bit for
    bit; ring = channel index, time = azimuth index / n_azimuth * period (nominal: one pose)."""
    assert LIDAR_FIELDS == ("xyzi", "xyzirt")
    t = flat()
    T = pose((1.0, 2.0, 2.0), (3, -2, 40))
    xyzi = scan(t, T, "generic16")
    ext = scan(t, T, "generic16", fields="xyzirt", scan_period_s=0.1)
    assert ext.dtype == np.float32 and ext.shape == (len(xyzi), 6)
    assert ext[:, :4].tobytes() == xyzi.tobytes()  # default output unchanged
    pat = PRESETS["generic16"]
    ring, tm = ext[:, 4], ext[:, 5]
    assert np.array_equal(ring, np.rint(ring)) and ring.min() >= 0 and ring.max() < 16
    assert tm.min() >= 0.0 and tm.max() < 0.1
    # the point's direction in the sensor frame recovers its beam (noise-free scan)
    d = ext[:, :3].astype(float)
    el = np.degrees(np.arctan2(d[:, 2], np.hypot(d[:, 0], d[:, 1])))
    np.testing.assert_allclose(el, np.asarray(pat.elevations_deg)[ring.astype(int)], atol=1e-3)
    az = np.mod(np.arctan2(d[:, 1], d[:, 0]), 2 * np.pi)
    k = np.rint(az / (2 * np.pi / pat.n_azimuth)) % pat.n_azimuth
    np.testing.assert_allclose(tm, k * 0.1 / pat.n_azimuth, atol=1e-7)
    # 8 downward channels -> rings 0..7 only; every ring has points around 360 deg
    assert set(np.unique(ring).astype(int)) <= set(range(8))
    # range noise moves the point along its beam: ring / time unchanged
    noisy = scan(t, T, "generic16", fields="xyzirt", scan_period_s=0.1,
                 rng=np.random.default_rng(0), noise_std=0.05)
    assert noisy.shape[1] == 6 and noisy[:, 4].max() < 16 and noisy[:, 5].max() < 0.1


def test_ring_time_helper_and_refusals():
    p = LidarPattern("t", (-10.0, 0.0, 30.0), 4)
    rt = ring_time(p, np.array([0, 5, 11]), 0.2)
    np.testing.assert_allclose(rt, [[0, 0.0], [1, 0.05], [2, 0.15]])
    t = flat()
    with pytest.raises(ValueError, match="scan_period_s"):
        scan(t, pose((0, 0, 2)), "generic16", fields="xyzirt")
    with pytest.raises(ValueError, match="scan_period_s"):
        scan(t, pose((0, 0, 2)), "generic16", fields="xyzirt", scan_period_s=0.0)
    with pytest.raises(ValueError, match="fields"):
        scan(t, pose((0, 0, 2)), "generic16", fields="xyzrgb")
    # xyzi ignores the period
    assert scan(t, pose((0, 0, 2)), "generic16", scan_period_s=0.1).shape[1] == 4
