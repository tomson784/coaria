"""Height field ray casting against a brute-force 5 mm march."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain import raycast
from coaria.terrain.heightfield import HeightfieldTerrain
from coaria.terrain.raycast import (
    coarse_radius_cells,
    dilate_max,
    heightfield_normals,
    heightfield_surface,
    kernel_name,
    raycast_heightfield,
    warm_up,
)

BRUTE_STEP = 0.005


def brute(h, x0, y0, cell, o, dirs, rmin, rmax, step=BRUTE_STEP):
    """First sample at or below the surface inside the grid box, marching from 0 in `step`;
    inf if none or if it is closer than rmin. Also returns the deepest penetration below the
    surface along the ray (to tell grazing rays)."""
    nx, ny = h.shape
    t = np.arange(0.0, rmax + step, step)
    out = np.full(len(dirs), np.inf)
    depth = np.zeros(len(dirs))
    for k0 in range(0, len(dirs), 64):
        d = dirs[k0:k0 + 64]
        p = o + t[None, :, None] * d[:, None]
        inside = ((p[..., 0] >= x0) & (p[..., 0] <= x0 + nx * cell)
                  & (p[..., 1] >= y0) & (p[..., 1] <= y0 + ny * cell))
        f = p[..., 2] - heightfield_surface(h, x0, y0, cell, p[..., 0], p[..., 1])
        below = (f <= 0) & inside
        has = below.any(1)
        r = np.where(has, t[np.argmax(below, 1)], np.inf)
        r[r < rmin] = np.inf
        out[k0:k0 + 64] = r
        depth[k0:k0 + 64] = np.max(np.where(inside, -f, 0.0), axis=1)
    return out, depth


def sphere_dirs(n_az, elevations_deg):
    el = np.radians(np.asarray(elevations_deg, float))[:, None]
    az = np.linspace(0, 2 * np.pi, n_az, endpoint=False)[None]
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az),
                     np.sin(el) * np.ones_like(az)], -1).reshape(-1, 3)


def pile_terrain(seed=0):
    t = HeightfieldTerrain(12.0, 10.0, 0.1, (-4.0, -5.0))
    t.add_pile((4.0, 0.0), 3.0, 1.8, 0.5, 1.0)
    t.add_pile((-1.5, 3.0), 1.2, 0.6)
    rng = np.random.default_rng(seed)
    t.height += np.abs(rng.normal(0.0, 0.01, t.height.shape))
    return t


def missed_depth(h, x0, y0, cell, o, d, t_end, step=BRUTE_STEP):
    """Deepest penetration below the surface on the brute-force samples before t_end (what a
    ray reported as reaching t_end has skipped over)."""
    nx, ny = h.shape
    t = np.arange(0.0, min(t_end, 1e3), step)
    p = o + t[:, None] * d
    inside = ((p[:, 0] >= x0) & (p[:, 0] <= x0 + nx * cell)
              & (p[:, 1] >= y0) & (p[:, 1] <= y0 + ny * cell))
    f = p[:, 2] - heightfield_surface(h, x0, y0, cell, p[:, 0], p[:, 1])
    return float(np.max(np.where(inside, -f, 0.0), initial=0.0))


def assert_agrees(h, x0, y0, cell, o, dirs, r, ref, *, max_disagree, max_skipped_depth):
    """Ranges within 1 cm of the 5 mm march; a ray that disagrees (hit/miss or a later hit)
    may only have skipped a grazing dip shallower than max_skipped_depth."""
    with np.errstate(invalid="ignore"):
        close = np.abs(r - ref) < 0.01
    bad = ~((np.isfinite(r) == np.isfinite(ref)) & (~np.isfinite(r) | close))
    assert bad.sum() <= max_disagree, bad.sum()
    for k in np.flatnonzero(bad):
        if r[k] < ref[k] - 0.01:
            # an earlier hit than the 5 mm march: a real crossing of a dip the 5 mm samples
            # stepped over (the surface is crossed within 1 mm of r, found with 0.1 mm steps)
            t = r[k] + np.arange(-0.001, 0.001, 1e-4)
            p = o + t[:, None] * dirs[k]
            f = p[:, 2] - heightfield_surface(h, x0, y0, cell, p[:, 0], p[:, 1])
            assert f.min() <= 0 < f.max()
            assert missed_depth(h, x0, y0, cell, o, dirs[k], r[k] + BRUTE_STEP,
                                step=1e-4) < BRUTE_STEP
            continue
        end = r[k] - 0.01 if np.isfinite(r[k]) else 1e3
        assert missed_depth(h, x0, y0, cell, o, dirs[k], end) < max_skipped_depth


def compare(h, x0, y0, cell, o, dirs, rmin=0.5, rmax=40.0, **kw):
    r = raycast_heightfield(h, x0, y0, cell, o, dirs, rmin, rmax, **kw)
    ref, depth = brute(h, x0, y0, cell, np.asarray(o, float), dirs, rmin, rmax)
    mism = np.isfinite(r) != np.isfinite(ref)
    both = np.isfinite(r) & np.isfinite(ref)
    return r, ref, depth, mism, both


def test_dilate_max_matches_naive():
    rng = np.random.default_rng(1)
    h = rng.normal(size=(17, 23))
    for r in (0, 1, 3, 30):
        got = dilate_max(h, r)
        ref = np.empty_like(h)
        for i in range(h.shape[0]):
            for j in range(h.shape[1]):
                ref[i, j] = h[max(i - r, 0):i + r + 1, max(j - r, 0):j + r + 1].max()
        np.testing.assert_array_equal(got, ref)
    assert coarse_radius_cells(0.1, 1.0) == 11
    with pytest.raises(ValueError):
        dilate_max(h, -1)


def test_flat_field_analytic():
    h = np.full((100, 80), 0.25)
    o = np.array([1.0, -0.5, 2.25])
    dirs = sphere_dirs(64, [-30, -10, -2, 0, 5])
    r = raycast_heightfield(h, -5.0, -4.0, 0.1, o, dirs, 0.5, 100.0)
    down = dirs[:, 2] < 0
    t_plane = (0.25 - o[2]) / dirs[down, 2]
    p = o + t_plane[:, None] * dirs[down]
    inside = (p[:, 0] >= -5) & (p[:, 0] <= 5) & (p[:, 1] >= -4) & (p[:, 1] <= 4)
    np.testing.assert_allclose(r[down][inside], t_plane[inside], atol=1e-9)
    assert np.all(np.isinf(r[down][~inside]))  # the plane outside the grid is not cast
    assert np.all(np.isinf(r[~down]))
    # straight down (no xy component)
    r = raycast_heightfield(h, -5.0, -4.0, 0.1, o, [[0, 0, -1.0]], 0.5, 100.0)
    assert r[0] == pytest.approx(2.0)


def test_pile_matches_brute_force_from_inside():
    t = pile_terrain()
    o = np.array([0.0, 0.0, 2.5])
    dirs = sphere_dirs(256, np.arange(-45, 16, 4))
    r, ref, _, _, _ = compare(t.height, t.x0, t.y0, t.cell, o, dirs)
    assert np.isfinite(ref).sum() > 300 and (~np.isfinite(ref)).sum() > 300
    assert_agrees(t.height, t.x0, t.y0, t.cell, o, dirs, r, ref,
                  max_disagree=int(0.005 * len(dirs)), max_skipped_depth=0.01)


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_random_rough_terrain_matches_brute_force(seed):
    rng = np.random.default_rng(seed)
    h = np.cumsum(np.cumsum(rng.normal(0, 0.02, (60, 50)), 0), 1) * 0.1
    h += rng.normal(0, 0.05, h.shape)
    x0, y0, cell = -3.0, -2.5, 0.1
    o = np.array([0.3, 0.2, float(h.max()) + 0.8])
    dirs = rng.normal(size=(1500, 3))
    dirs[:, 2] = -np.abs(dirs[:, 2]) * 0.6
    dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
    r, ref, _, _, both = compare(h, x0, y0, cell, o, dirs, rmin=0.0, rmax=20.0)
    assert both.sum() > 500
    # very rough ground (5 cm noise per 10 cm cell): a one-cell step skips some grazing dips
    assert_agrees(h, x0, y0, cell, o, dirs, r, ref,
                  max_disagree=int(0.02 * len(dirs)), max_skipped_depth=0.05)
    # a finer step converges to the 5 mm march
    rf = raycast_heightfield(h, x0, y0, cell, o, dirs, 0.0, 20.0, fine_step=cell / 10)
    assert_agrees(h, x0, y0, cell, o, dirs, rf, ref,
                  max_disagree=int(0.002 * len(dirs)), max_skipped_depth=0.005)


def test_rays_from_outside_the_grid_and_steep_wall():
    h = np.zeros((40, 40))
    h[20:, :] = 2.0  # a vertical step along x = x0 + 2.0
    x0, y0, cell = 0.0, 0.0, 0.1
    o = np.array([-3.0, 2.0, 1.0])  # outside the grid, below the top of the step
    dirs = sphere_dirs(90, [-20, -5, 0, 5, 10])
    r, ref, _, mism, both = compare(h, x0, y0, cell, o, dirs, rmin=0.1, rmax=30.0)
    assert not mism.any()
    assert np.abs(r[both] - ref[both]).max() < 0.01
    # straight at the wall: the bilinear ramp is between the cell centres 1.95 and 2.05,
    # z = 1.0 at x = 2.0 -> range 5.0
    r = raycast_heightfield(h, x0, y0, cell, o, [[1.0, 0, 0]], 0.1, 30.0)
    assert r[0] == pytest.approx(5.0, abs=1e-3)


def test_rays_entering_the_grid_side_below_the_edge_hit_the_side():
    h = np.full((20, 20), 1.0)
    o = np.array([-1.0, 1.0, 0.5])  # outside, below the surface level
    r = raycast_heightfield(h, 0.0, 0.0, 0.1, o, [[1.0, 0, 0]], 0.1, 10.0)
    assert r[0] == pytest.approx(1.0)


def test_upward_rays_leaving_rays_and_range_limits():
    t = pile_terrain()
    o = np.array([0.0, 0.0, 2.5])
    up = sphere_dirs(32, [1, 30, 89])
    assert np.all(np.isinf(raycast_heightfield(t.height, t.x0, t.y0, t.cell, o, up, 0.5, 100)))
    # rays that leave the grid before reaching the ground do not hit the plane beyond
    shallow = sphere_dirs(32, [-0.5])
    r = raycast_heightfield(np.zeros((30, 30)), -1.5, -1.5, 0.1, o, shallow, 0.5, 1000.0)
    assert np.all(np.isinf(r))
    # rmax cuts the ray
    down = np.array([[np.cos(np.radians(-10)), 0, np.sin(np.radians(-10))]])
    full = raycast_heightfield(np.zeros((200, 20)), -1.0, -1.0, 0.1, o, down, 0.5, 100.0)
    assert full[0] == pytest.approx(2.5 / np.sin(np.radians(10)), abs=1e-6)
    assert np.isinf(raycast_heightfield(np.zeros((200, 20)), -1.0, -1.0, 0.1, o, down, 0.5,
                                        full[0] - 0.1)[0])


def test_hit_inside_rmin_gives_no_return():
    h = np.zeros((50, 50))
    o = np.array([2.5, 2.5, 0.3])
    r = raycast_heightfield(h, 0.0, 0.0, 0.1, o, [[0, 0, -1.0]], 0.5, 10.0)
    assert np.isinf(r[0])  # blocked at 0.3 < rmin, not a point at rmin
    o_under = np.array([2.5, 2.5, -0.2])
    r = raycast_heightfield(h, 0.0, 0.0, 0.1, o_under, sphere_dirs(8, [-10, 10]), 0.5, 10.0)
    assert np.all(np.isinf(r))


def test_cached_hmax_grid_and_options():
    t = pile_terrain()
    o = np.array([0.0, 0.0, 2.5])
    dirs = sphere_dirs(128, [-15, -7, -1])
    hc = dilate_max(t.height, coarse_radius_cells(t.cell, 1.0))
    a = raycast_heightfield(t.height, t.x0, t.y0, t.cell, o, dirs, 0.5, 50.0)
    b = raycast_heightfield(t.height, t.x0, t.y0, t.cell, o, dirs, 0.5, 50.0, hmax_grid=hc)
    np.testing.assert_array_equal(a, b)
    c = raycast_heightfield(t.height, t.x0, t.y0, t.cell, o, dirs, 0.5, 50.0, coarse_step=0.37,
                            chunk=1)
    both = np.isfinite(a) & np.isfinite(c)
    assert (np.isfinite(a) != np.isfinite(c)).sum() <= 2
    assert np.abs(a[both] - c[both]).max() < 0.005
    with pytest.raises(ValueError):
        raycast_heightfield(t.height, t.x0, t.y0, t.cell, o, dirs, 0.5, 50.0, hmax_grid=hc[1:])
    with pytest.raises(ValueError):
        raycast_heightfield(t.height, t.x0, t.y0, t.cell, o, dirs, 0.5, 50.0, fine_step=0.2)
    assert raycast_heightfield(t.height, t.x0, t.y0, t.cell, o, np.zeros((0, 3)), 0.5,
                               50.0).shape == (0,)


def test_normals():
    xs = (np.arange(30) + 0.5) * 0.1
    h = 0.5 * xs[:, None] + np.zeros((30, 20))  # slope 0.5 along x
    n = heightfield_normals(h, 0.0, 0.0, 0.1, np.array([1.0, 2.2]), np.array([1.0, 0.5]))
    np.testing.assert_allclose(n, np.tile(np.array([-0.5, 0, 1]) / np.sqrt(1.25), (2, 1)),
                               atol=1e-12)


def test_numba_and_numpy_kernels_give_the_same_bits(monkeypatch):
    pytest.importorskip("numba")
    rng = np.random.default_rng(3)
    hits = 0
    for case in range(60):
        nx, ny = rng.integers(1, 120, 2)
        cell = (0.05, 0.1, 0.2)[case % 3]
        x0, y0 = rng.uniform(-9.0, 3.0, 2)
        h = np.cumsum(rng.normal(0.0, 0.05, (nx, ny)), axis=0) + rng.normal(
            0.0, (0.0, 0.02, 0.5)[case // 3 % 3], (nx, ny))
        o = np.array([x0 + rng.uniform(-0.3, 1.3) * nx * cell,
                      y0 + rng.uniform(-0.3, 1.3) * ny * cell,
                      h.max() + rng.uniform(0.0, 4.0) if case % 2 else rng.uniform(-3.0, 3.0)])
        d = rng.normal(size=(300, 3))
        d[:40, case % 3] = 0.0
        d[40:60], d[60:80] = (0.0, 0.0, -1.0), (1.0, 0.0, 0.0)
        d /= np.linalg.norm(d, axis=1)[:, None]
        kw = {"coarse_step": (1.0, 0.37, 2.5)[case // 2 % 3], "fine_step": (1.0, 0.3)[case % 2] * cell}
        got = []
        for kernel in ("numpy", "numba"):
            monkeypatch.setenv("COARIA_LIDAR_TERRAIN_KERNEL", kernel)
            assert kernel_name() == kernel
            got.append((raycast_heightfield(h, x0, y0, cell, o, d, 0.5 * (case % 2), 30.0, **kw),
                        dilate_max(h, case % 7)))
        assert got[0][0].tobytes() == got[1][0].tobytes()
        assert np.array_equal(got[0][1], got[1][1])
        hits += np.isfinite(got[0][0]).sum()
    assert hits > 1000


def test_warm_up_leaves_nothing_to_compile_for_a_scan(monkeypatch):
    pytest.importorskip("numba")
    from coaria.rendering.lidar_model import HmaxCache, scan_heightfield
    monkeypatch.delenv("COARIA_LIDAR_TERRAIN_KERNEL", raising=False)
    warm_up()
    cast, dilate = raycast._nb()
    before = len(cast.signatures), len(dilate.signatures)
    h = np.zeros((40, 30))
    h.flags.writeable = False
    T = np.eye(4)
    T[:3, 3] = 2.0, 1.5, 2.0
    scan_heightfield(h, 0.0, 0.0, 0.1, T, "generic16", hmax_grid=HmaxCache().get(1, h, 0.1))
    assert (len(cast.signatures), len(dilate.signatures)) == before
