"""NumPy fast paths of the T0 terrain (active-window relax, ...) against reference copies of
the earlier whole-grid implementations. Pure NumPy: no Genesis."""
import copy
from functools import partial

import pytest

np = pytest.importorskip("numpy")

import coaria.terrain.heightfield as hfm
from coaria.terrain.heightfield import HeightfieldTerrain as Terrain

# the references are those of the relaxation "axis" ("isotropic": test_relaxation.py)
HeightfieldTerrain = partial(Terrain, relaxation="axis")


# ------------------------------------------------------------------ reference implementations
def ref_relax(t, iterations=2, rate=0.25, window=None, tol=None, blocked=None):
    """HeightfieldTerrain.relax before the active-window fast path (every cell, every call)."""
    tan = np.tan(np.radians(t.material.repose_angle_deg))
    max_dh = tan * t.cell
    moved = 0.0
    if window is None:
        h, base = t.height, t.base
    else:
        i0, i1, j0, j1 = window
        h, base = t.height[i0:i1, j0:j1], t.base[i0:i1, j0:j1]
    for _ in range(iterations):
        for axis in (0, 1):
            dh = np.diff(h, axis=axis)
            excess = np.abs(dh) - max_dh
            flux = np.where(excess > 0, np.sign(dh) * excess * rate, 0.0)
            if blocked is not None:
                pair = (blocked[1:, :] | blocked[:-1, :]) if axis == 0 \
                    else (blocked[:, 1:] | blocked[:, :-1])
                flux = np.where(pair, 0.0, flux)
            if axis == 0:
                src_hi = h[1:, :] - base[1:, :]
                src_lo = h[:-1, :] - base[:-1, :]
            else:
                src_hi = h[:, 1:] - base[:, 1:]
                src_lo = h[:, :-1] - base[:, :-1]
            flux = np.where(flux > 0, np.minimum(flux, src_hi * 0.5),
                            np.maximum(flux, -src_lo * 0.5))
            if axis == 0:
                h[1:, :] -= flux
                h[:-1, :] += flux
            else:
                h[:, 1:] -= flux
                h[:, :-1] += flux
            moved += float(np.abs(flux).sum())
        if tol is not None:
            d0, d1 = np.abs(np.diff(h, axis=0)), np.abs(np.diff(h, axis=1))
            if blocked is not None:
                d0 = np.where(blocked[1:, :] | blocked[:-1, :], 0.0, d0)
                d1 = np.where(blocked[:, 1:] | blocked[:, :-1], 0.0, d1)
            ex = max(float(d0.max(initial=0.0)), float(d1.max(initial=0.0))) - max_dh
            if ex < tol:
                break
    if moved > 0:
        t.revision += 1
    return moved * t.cell_area


# ------------------------------------------------------------------ helpers
def _random_terrain(rng, nx=None, ny=None):
    nx = int(rng.integers(50, 150)) if nx is None else nx
    ny = int(rng.integers(50, 150)) if ny is None else ny
    t = HeightfieldTerrain(nx * 0.1, ny * 0.1, 0.1, (-1.0, 2.0),
                           base_height=float(rng.uniform(-1, 1)))
    for _ in range(int(rng.integers(0, 5))):  # piles, some cut by the grid border
        t.add_pile((rng.uniform(-1.5, nx * 0.1 - 0.5), rng.uniform(1.5, ny * 0.1 + 2.5)),
                   rng.uniform(0.2, 3.0), rng.uniform(0.05, 1.5), length=rng.uniform(0, 2))
    if rng.random() < 0.3:  # cells slightly below base (the clamp refills them)
        k = rng.integers(0, t.height.size, 20)
        t.height.flat[k] -= rng.uniform(0, 0.01, 20)
    if rng.random() < 0.3:  # rough strip along a border
        t.height[-3:] += rng.uniform(0, 0.5, t.height[-3:].shape)
    if rng.random() < 0.3:  # single spikes
        k = rng.integers(0, t.height.size, 5)
        t.height.flat[k] += rng.uniform(0, 1.0, 5)
    return t


def _same_relax(t, r, **kw):
    m1 = t.relax(**kw)
    m2 = ref_relax(r, **kw)
    assert np.array_equal(t.height, r.height)
    assert t.revision == r.revision
    # only the summation order of the moved volume differs (float-equal, not bitwise)
    assert m1 == pytest.approx(m2, rel=1e-12, abs=0.0)
    return m1


# ------------------------------------------------------------------ relax
def test_relax_active_windows_match_whole_grid_randomized():
    rng = np.random.default_rng(1234)
    calls = 0
    for _ in range(150):
        t = _random_terrain(rng)
        r = copy.deepcopy(t)
        for _ in range(int(rng.integers(1, 6))):
            _same_relax(t, r, iterations=int(rng.integers(1, 4)), rate=float(rng.uniform(0.1, 0.5)))
            calls += 1
            if rng.random() < 0.5:  # local edits between calls (as a dig does)
                x, y = rng.uniform(-1, t.nx * 0.1 - 1), rng.uniform(2, t.ny * 0.1 + 2)
                for s in (t, r):
                    s.deposit(x, y, 0.2, 0.15)
    assert calls > 300


def test_relax_regions_at_border_and_corners():
    t = HeightfieldTerrain(12.0, 9.0, 0.1)
    nx, ny = t.height.shape
    for i, j in ((0, 0), (nx - 1, ny - 1), (0, ny // 2), (nx // 2, ny - 1), (nx - 1, 0)):
        t.height[i, j] += 1.0  # spikes in corners and on edges
    r = copy.deepcopy(t)
    wins = t._active_windows(np.tan(np.radians(t.material.repose_angle_deg)) * t.cell, 4)
    assert len(wins) == 5
    assert any(w[0] == 0 and w[2] == 0 for w in wins) and any(w[1] == nx and w[3] == ny
                                                              for w in wins)
    for _ in range(40):
        _same_relax(t, r)


def test_relax_multiple_regions_split_and_merge():
    t = HeightfieldTerrain(20.0, 20.0, 0.1)
    max_dh = np.tan(np.radians(t.material.repose_angle_deg)) * t.cell
    t.add_pile((4.0, 4.0), 1.0, 1.5)
    t.add_pile((16.0, 4.0), 1.0, 1.5)
    t.add_pile((10.0, 16.0), 1.0, 1.5)
    wins = t._active_windows(max_dh, 4)
    assert len(wins) == 3
    # windows are pairwise disjoint
    for a in range(len(wins)):
        for b in range(a + 1, len(wins)):
            wa, wb = wins[a], wins[b]
            assert wa[1] <= wb[0] or wb[1] <= wa[0] or wa[3] <= wb[2] or wb[3] <= wa[2]
    # active cells (a spike and its 4 neighbours) 2 * steps + 1 rows apart: separate windows;
    # 2 * steps rows apart: one window
    for gap, n in ((11, 2), (10, 1)):
        s = HeightfieldTerrain(6.0, 6.0, 0.1)
        s.height[20, 30] = s.height[20 + gap, 30] = 1.0
        assert len(s._active_windows(max_dh, 4)) == n
        r = copy.deepcopy(s)
        for _ in range(10):
            _same_relax(s, r)
    r = copy.deepcopy(t)
    for _ in range(60):
        _same_relax(t, r, iterations=int(np.random.default_rng(_).integers(1, 4)))


def test_relax_flat_and_settled_grid_is_a_noop():
    t = HeightfieldTerrain(10.0, 10.0, 0.1, base_height=0.3)
    rev = t.revision
    assert t.relax() == 0.0 and t.revision == rev
    assert t._active_windows(0.07, 4) == []


def test_relax_window_tol_blocked_and_small_grids_unchanged():
    rng = np.random.default_rng(7)
    for _ in range(30):
        t = _random_terrain(rng)
        r = copy.deepcopy(t)
        w = (5, t.nx - 7, 3, t.ny - 4)
        _same_relax(t, r, iterations=12, rate=0.4, window=w, tol=0.005)
        blk = rng.random((w[1] - w[0], w[3] - w[2])) < 0.05
        _same_relax(t, r, iterations=12, rate=0.4, window=w, tol=0.005, blocked=blk)
        _same_relax(t, r, iterations=2, blocked=rng.random(t.height.shape) < 0.05)
        _same_relax(t, r, iterations=0)
    small = _random_terrain(rng, 30, 20)  # below RELAX_ACTIVE_MIN_CELLS: every cell
    assert small.height.size < hfm.RELAX_ACTIVE_MIN_CELLS
    r = copy.deepcopy(small)
    for _ in range(5):
        _same_relax(small, r, iterations=3, rate=0.3)


def test_relax_keeps_the_ledger_exact():
    t = HeightfieldTerrain(15.0, 12.0, 0.1)
    t.add_pile((3.0, 3.0), 2.0, 2.0)
    t.add_pile((12.0, 9.0), 2.0, 2.0)
    v0 = t.total_volume()
    for _ in range(200):
        t.relax()
    assert abs(t.total_volume() - v0) < 1e-9 * v0


# ------------------------------------------------------------------ display colours
def ref_terrain_colors(height, base, cell, rgb, *, noise, pile_height, noise_amp=0.04,
                       floor_rgb=(0.60, 0.57, 0.52), detail=False, shade=(0.78, 0.3), h0=None,
                       fnoise=None):
    """rendering.shading.terrain_colors before the window version (whole grid)."""
    dh = height - base
    rgb = np.asarray(rgb, float)
    sh = np.clip(dh / max(pile_height, 1e-3), 0, 1)[..., None]
    col = rgb[None, None] * (shade[0] + shade[1] * sh + noise[..., None] * noise_amp)
    if detail:
        fn = fnoise if fnoise is not None else noise
        col = col * (1.0 + 0.10 * fn[..., None])
        gx, gy = np.gradient(height, cell)
        slope = np.clip(np.hypot(gx, gy) / 1.2, 0, 1)[..., None]
        col = col * (1.0 - 0.14 * slope) * (1.0 + slope * np.array([0.05, 0.0, -0.05]))
        lap = (np.roll(height, 1, 0) + np.roll(height, -1, 0) + np.roll(height, 1, 1)
               + np.roll(height, -1, 1) - 4 * height) / (cell * cell)
        col = col * (1.0 - 0.10 * np.clip(lap / 8.0, 0, 1))[..., None]
        if h0 is not None:
            dist = np.clip(np.abs(height - h0) / 0.05, 0, 1)[..., None]
            col = col * (1.0 - 0.12 * dist) * (1.0 + dist * np.array([0.0, -0.01, -0.03]))
    a = np.clip(dh / 0.05, 0, 1)[..., None]
    col = a * col + (1 - a) * np.asarray(floor_rgb)
    return np.clip(col, 0, 1)


def _bitwise(a, b):
    return a.shape == b.shape and a.dtype == b.dtype and a.tobytes() == b.tobytes()


@pytest.mark.parametrize("detail", [False, True])
def test_terrain_colors_windows_equal_whole_grid_bitwise(detail):
    pytest.importorskip("trimesh")  # scene_assets imports trimesh
    from coaria.backends.scene_assets import TerrainTiles
    from coaria.rendering.shading import (
        fractal_noise,
        terrain_colors,
        terrain_colors_window,
        terrain_tile_colors,
    )
    rng = np.random.default_rng(5)
    for trial in range(12):
        t = _random_terrain(rng)
        if trial % 3 == 0:  # steep walls and pits on the grid border (wrap-around Laplacian)
            t.height[0, :] += 2.0
            t.height[:, -1] -= 0.5
        nx, ny = t.height.shape
        h0 = None if trial % 2 else t.height + rng.normal(0, 0.03, t.height.shape)
        kw = {"noise": rng.normal(0, 1, (nx, ny)), "pile_height": float(rng.uniform(0.5, 3)),
              "noise_amp": 0.05, "shade": (0.8, 0.25), "detail": detail, "h0": h0,
              "fnoise": None if trial % 4 == 1 else fractal_noise((nx, ny), rng)}
        ref = ref_terrain_colors(t.height, t.base, t.cell, (0.45, 0.33, 0.22), **kw)
        assert _bitwise(terrain_colors(t.height, t.base, t.cell, (0.45, 0.33, 0.22), **kw), ref)
        tiles = [sl for _, sl in TerrainTiles((nx, ny), tile=int(rng.integers(8, 40))).dirty(
            t.height)]
        edge = [sl for sl in tiles if sl[0].start == 0 or sl[1].start == 0
                or sl[0].stop == nx or sl[1].stop == ny]
        assert edge
        for sl in tiles:  # every tile, grid-edge tiles included
            got = terrain_colors_window(t.height, t.base, t.cell, (0.45, 0.33, 0.22), sl, **kw)
            assert _bitwise(got, np.ascontiguousarray(ref[sl])), sl
        # odd windows: single rows / columns, corners, the whole grid
        for sl in ((slice(0, 1), slice(0, ny)), (slice(nx - 1, nx), slice(3, 9)),
                   (slice(2, 9), slice(ny - 1, ny)), (slice(0, 2), slice(0, 2)),
                   (slice(nx - 2, nx), slice(ny - 2, ny)), (slice(0, nx), slice(0, ny))):
            got = terrain_colors_window(t.height, t.base, t.cell, (0.45, 0.33, 0.22), sl, **kw)
            assert _bitwise(got, np.ascontiguousarray(ref[sl])), sl
        some = tiles[:: max(len(tiles) // 3, 1)]
        for frac in (0.0, 1.0):  # per-window and whole-grid-then-slice
            for sl, got in zip(some, terrain_tile_colors(
                    t.height, t.base, t.cell, (0.45, 0.33, 0.22), some, full_fraction=frac,
                    **kw), strict=True):
                assert np.array_equal(got, ref[sl])
    assert terrain_tile_colors(t.height, t.base, t.cell, (0.4, 0.3, 0.2), [], **kw) == []


def test_terrain_tile_arrays_equal_whole_grid_slices():
    pytest.importorskip("trimesh")
    from coaria.backends.scene_assets import TerrainTiles, terrain_tile_arrays
    t = _random_terrain(np.random.default_rng(3))
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    Z, m = t.height + 0.02, (t.height - t.base) > 0.005
    for _, sl in TerrainTiles(t.height.shape, tile=16).dirty(t.height):
        x, y, z, mm = terrain_tile_arrays(t, sl)
        for a, b in ((x, X[sl]), (y, Y[sl]), (z, Z[sl]), (mm, m[sl])):
            assert _bitwise(a, np.ascontiguousarray(b))


# ------------------------------------------------------------------ cached base mean
def test_base_mean_cache_and_invalidation():
    from coaria.terrain.granular import OverlayTerrainView
    rng = np.random.default_rng(11)
    t = HeightfieldTerrain(6.0, 4.0, 0.1, (1.0, -2.0), base_height=0.37)
    assert t.base_mean == float(t.base.mean())
    xs, ys = rng.uniform(-3, 10, 500), rng.uniform(-6, 5, 500)
    out = ~((xs >= 1) & (xs < 7) & (ys >= -2) & (ys < 2))
    assert out.any() and (~out).any()
    assert np.array_equal(t.heights_at(xs, ys)[out], np.full(out.sum(), t.base.mean()))
    assert t.height_at(-50.0, 0.0) == float(t.base.mean())
    # base is read-only: an in-place write cannot leave the cache stale
    with pytest.raises(ValueError):
        t.base[0, 0] = 5.0
    with pytest.raises(ValueError):
        t.base += 1.0
    # assigning a new base refreshes the cache (and keeps a private copy)
    new = rng.uniform(-1, 1, t.base.shape)
    t.base = new
    new[0, 0] = 99.0
    assert t.base[0, 0] != 99.0
    assert t.base_mean == float(t.base.mean()) and t.height_at(-50.0, 0.0) == t.base_mean
    assert np.array_equal(t.heights_at(xs, ys)[out], np.full(out.sum(), t.base.mean()))
    with pytest.raises(ValueError):
        t.base = np.zeros((3, 3))
    t.height = t.base + 0.1  # height stays writable
    t.height[0, 0] += 1.0
    view = OverlayTerrainView(t, None)
    assert np.array_equal(view.heights_at(xs, ys)[out], np.full(out.sum(), t.base.mean()))
    c = copy.deepcopy(t)
    assert c.base_mean == t.base_mean and not c.base.flags.writeable
    import pickle
    p = pickle.loads(pickle.dumps(t))
    assert p.base_mean == t.base_mean and not p.base.flags.writeable


# ------------------------------------------------------------------ volumes
def test_volumes_equal_separate_calls():
    t = _random_terrain(np.random.default_rng(2))
    t.payload_volume, t.outside_volume, t.dynamic_volume = 0.123, 4.5e-3, 1.7
    g, tot = t.volumes()
    assert g == t.ground_volume() and tot == t.total_volume()
    ref = float(np.sum(t.height - t.base)) * t.cell_area
    assert g == ref and tot == ref + 0.123 + 4.5e-3 + 1.7


def test_relax_every_cell_paths_are_bit_identical_including_moved_volume():
    """window / tol / blocked / small grids use the in-place kernel on the given cells: the
    same bits as the allocating reference, the returned volume included."""
    rng = np.random.default_rng(21)
    for _ in range(20):
        t = _random_terrain(rng)
        r = copy.deepcopy(t)
        w = (3, t.nx - 2, 4, t.ny - 5)
        blk = rng.random((w[1] - w[0], w[3] - w[2])) < 0.05
        for kw in ({"window": w, "iterations": 12, "rate": 0.4, "tol": 0.005},
                   {"window": w, "iterations": 12, "rate": 0.4, "tol": 0.005, "blocked": blk},
                   {"iterations": 3, "blocked": rng.random(t.height.shape) < 0.05}):
            assert t.relax(**kw) == ref_relax(r, **kw)
            assert _bitwise(t.height, r.height) and t.revision == r.revision
    t = HeightfieldTerrain(3.0, 2.0, 0.1)  # small grid with a NaN cell
    t.add_pile((1.5, 1.0), 0.8, 0.6)
    t.height[4, 7] = np.nan
    r = copy.deepcopy(t)
    t.relax(iterations=3)
    ref_relax(r, iterations=3)
    assert np.array_equal(t.height, r.height, equal_nan=True)


@pytest.mark.parametrize("inplace_min", [0, 10 ** 9])
def test_relax_both_kernels_match_reference(monkeypatch, inplace_min):
    monkeypatch.setattr(hfm, "RELAX_INPLACE_MIN_CELLS", inplace_min)
    rng = np.random.default_rng(99)
    for _ in range(25):
        t = _random_terrain(rng)
        r = copy.deepcopy(t)
        w = (2, t.nx - 3, 1, t.ny - 1)
        blk = rng.random((w[1] - w[0], w[3] - w[2])) < 0.05
        for kw in ({"iterations": 2}, {"iterations": 3, "rate": 0.3},
                   {"window": w, "iterations": 12, "rate": 0.4, "tol": 0.005, "blocked": blk}):
            m1, m2 = t.relax(**kw), ref_relax(r, **kw)
            assert _bitwise(t.height, r.height) and t.revision == r.revision
            assert m1 == pytest.approx(m2, rel=1e-12, abs=0.0)
            if "window" in kw:
                assert m1 == m2


def test_relax_active_windows_nan_cells_match_whole_grid():
    """A NaN height (or base) cell far from any slope: the whole-grid clamp spreads NaN into
    the neighbouring cells, so the active-window path must include it."""
    for where in ("height", "base"):
        t = HeightfieldTerrain(12.0, 9.0, 0.1)  # above RELAX_ACTIVE_MIN_CELLS
        assert t.height.size >= hfm.RELAX_ACTIVE_MIN_CELLS
        t.add_pile((2.0, 2.0), 1.0, 1.0)
        if where == "height":
            t.height[90, 70] = np.nan
        else:
            b = t.base.copy()
            b[90, 70] = np.nan
            t.base = b
        r = copy.deepcopy(t)
        for _ in range(5):
            t.relax(iterations=2)
            ref_relax(r, iterations=2)
            assert _bitwise(t.height, r.height) and t.revision == r.revision
        assert np.isnan(t.height[90:, 70]).sum() > 1  # NaN did spread (as in the reference)


def test_relax_signed_zero_outside_windows_is_value_equal():
    """Documented difference: a -0.0 cell outside every window stays -0.0 (the whole-grid
    `h += 0.0` makes it +0.0); the values compare equal."""
    t = HeightfieldTerrain(12.0, 9.0, 0.1, base_height=0.0)
    t.add_pile((2.0, 2.0), 1.0, 1.0)
    t.height[100, 80] = -0.0  # == base, on flat ground far from the pile
    assert t._active_windows(0.07, 4) and all(w[1] < 100 for w in t._active_windows(0.07, 4))
    r = copy.deepcopy(t)
    t.relax()
    ref_relax(r)
    assert np.array_equal(t.height, r.height)
    assert np.signbit(t.height[100, 80]) and not np.signbit(r.height[100, 80])


def test_pickle_drops_work_buffers_and_reads_legacy_state():
    import pickle
    t = _random_terrain(np.random.default_rng(4))
    t.relax()
    assert t._buffers
    c = pickle.loads(pickle.dumps(t))
    assert c._buffers == {} and t._buffers
    assert copy.deepcopy(t)._buffers == {}
    _same_relax(c, copy.deepcopy(t))  # still works after the round trip
    # state of a terrain pickled before `base` became a property
    state = {k: v for k, v in t.__dict__.items() if k not in ("_base", "_base_mean", "_buffers")}
    state["base"] = np.array(t.base)
    old = Terrain.__new__(Terrain)
    old.__setstate__(state)
    assert old.base_mean == t.base_mean and not old.base.flags.writeable
    assert np.array_equal(old.base, t.base)
