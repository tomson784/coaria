"""Ray casting against the T0 height field (pure NumPy).

The surface is the bilinear interpolation of the heights at the cell centres (the surface of
the display mesh): cell [i, j] has its centre at (x0 + (i + 0.5) * cell, y0 + (j + 0.5) * cell),
as `HeightfieldTerrain`. In the half-cell border between the outer centres and the grid edge
the surface is extended flat (indices clamped). Nothing exists outside the grid's xy extent
[x0, x0 + nx * cell] x [y0, y0 + ny * cell]: a ray that leaves it does not hit (the
`base_mean` plane of `heights_at` is not ray cast). The terrain is a solid block below the
surface, so a ray that enters the grid's side below the surface hits the side at its entry.

Method (`raycast_heightfield`), vectorised over the rays:

1. Each ray is clipped to the grid's xy box, to the z slab [min(height), max(height)] and to
   [0, rmax].
2. Coarse level: the clipped interval is cut into segments of length `coarse_step`. A segment
   can only contain a surface point if its lowest end is at or below the maximum of the heights
   within its reach; `dilate_max(height, coarse_radius_cells(cell, coarse_step))` gives that
   maximum (conservatively) at the cell of the segment start, so the other segments are skipped.
3. Fine level: the candidate segments of each ray are marched in order with a step of at most
   one cell; at the first sample at or below the surface the crossing is refined by bisection
   (8 halvings of the bracketing step).

The first crossing is reported. A crossing closer than `rmin` (including a ray that starts
below the surface) gives no return (`inf`), as a real LiDAR whose beam is blocked inside its
minimum range. Like any marcher with a finite step, a ray that dips below the surface for less
than the fine step between two samples (a grazing ray over a crest) can be missed.
"""
from __future__ import annotations

import numpy as np

BISECTION_STEPS = 8


def coarse_radius_cells(cell: float, coarse_step: float) -> int:
    """Radius (cells) of the `dilate_max` filter that `raycast_heightfield` needs for
    `coarse_step`: a segment of that length reaches ceil(coarse_step / cell) cells, plus one
    for the bilinear neighbours."""
    if cell <= 0 or coarse_step <= 0:
        raise ValueError("cell and coarse_step must be positive")
    return int(np.ceil(coarse_step / cell - 1e-9)) + 1


def dilate_max(height: np.ndarray, radius_cells: int) -> np.ndarray:
    """Max filter over the (2r+1) x (2r+1) cell box around every cell (separable sliding max,
    clipped at the grid edge). Returns a new float array of the same shape."""
    h = np.asarray(height, dtype=float)
    if h.ndim != 2:
        raise ValueError("height must be 2-D")
    r = int(radius_cells)
    if r < 0:
        raise ValueError("radius_cells must be >= 0")
    out = h.copy()
    for axis in (0, 1):
        src = out
        out = src.copy()
        n = src.shape[axis]
        for k in range(1, min(r, n - 1) + 1):
            if axis == 0:
                np.maximum(out[k:], src[:-k], out=out[k:])
                np.maximum(out[:-k], src[k:], out=out[:-k])
            else:
                np.maximum(out[:, k:], src[:, :-k], out=out[:, k:])
                np.maximum(out[:, :-k], src[:, k:], out=out[:, :-k])
    return out


def _bilinear_terms(height, x0, y0, cell, x, y):
    nx, ny = height.shape
    u = (np.asarray(x) - x0) / cell - 0.5
    v = (np.asarray(y) - y0) / cell - 0.5
    i = np.floor(u)
    j = np.floor(v)
    fu = np.clip(u - i, 0.0, 1.0)
    fv = np.clip(v - j, 0.0, 1.0)
    i = i.astype(np.int64)
    j = j.astype(np.int64)
    i0 = np.clip(i, 0, nx - 1)
    i1 = np.clip(i + 1, 0, nx - 1)
    j0 = np.clip(j, 0, ny - 1)
    j1 = np.clip(j + 1, 0, ny - 1)
    # flat extension in the half-cell border: both neighbours clamp to the same cell
    fu = np.where(i0 == i1, 0.0, fu)
    fv = np.where(j0 == j1, 0.0, fv)
    return (height[i0, j0], height[i1, j0], height[i0, j1], height[i1, j1]), fu, fv


def heightfield_surface(height: np.ndarray, x0: float, y0: float, cell: float,
                        x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Bilinear surface height over the cell centres at (x, y) (clamped outside the centres;
    the caller decides what lies outside the grid)."""
    (h00, h10, h01, h11), fu, fv = _bilinear_terms(height, x0, y0, cell, x, y)
    return (h00 * (1 - fu) * (1 - fv) + h10 * fu * (1 - fv)
            + h01 * (1 - fu) * fv + h11 * fu * fv)


def heightfield_normals(height: np.ndarray, x0: float, y0: float, cell: float,
                        x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Upward unit normals (..., 3) of the bilinear surface at (x, y)."""
    (h00, h10, h01, h11), fu, fv = _bilinear_terms(height, x0, y0, cell, x, y)
    dzdx = ((h10 - h00) * (1 - fv) + (h11 - h01) * fv) / cell
    dzdy = ((h01 - h00) * (1 - fu) + (h11 - h10) * fu) / cell
    n = np.stack([-dzdx, -dzdy, np.ones_like(dzdx)], axis=-1)
    return n / np.linalg.norm(n, axis=-1, keepdims=True)


def _slab(o: float, d: np.ndarray, lo: float, hi: float) -> tuple[np.ndarray, np.ndarray]:
    """Entry / exit parameters of the rays o + t d through lo <= coordinate <= hi."""
    par = np.abs(d) < 1e-12
    with np.errstate(divide="ignore", invalid="ignore"):
        ta = (lo - o) / d
        tb = (hi - o) / d
    tn = np.where(par, np.where((lo <= o) & (o <= hi), -np.inf, np.inf), np.minimum(ta, tb))
    tf = np.where(par, np.where((lo <= o) & (o <= hi), np.inf, -np.inf), np.maximum(ta, tb))
    return tn, tf


def _z_bounds(oz: float, dz: np.ndarray, hmin: float, hmax: float):
    """Interval of t outside of which the ray o + t d cannot have its first crossing inside the
    grid: above hmax nothing is hit; a descending ray started at or above hmin has crossed by
    z = hmin; an ascending ray cannot newly cross above hmax. A ray started below the surface is
    not clipped at its start (its first crossing is at t = 0, or at the grid side it enters)."""
    with np.errstate(divide="ignore", invalid="ignore"):
        to_top = (hmax - oz) / dz
        to_bottom = (hmin - oz) / dz
    if oz > hmax:
        t0 = np.where(dz < 0, to_top, np.inf)
    else:
        t0 = np.full(dz.shape, -np.inf)
    t1 = np.where(dz < 0, to_bottom if oz >= hmin else np.inf,
                  np.where(dz > 0, to_top, np.inf if oz <= hmax else -np.inf))
    return t0, t1


def raycast_heightfield(height: np.ndarray, x0: float, y0: float, cell: float,
                        origin, dirs, rmin: float, rmax: float, *, coarse_step: float = 1.0,
                        hmax_grid: np.ndarray | None = None, fine_step: float | None = None,
                        chunk: int = 4) -> np.ndarray:
    """Distances (N,) along the unit world directions `dirs` (N, 3) from `origin` (3,) to the
    first crossing of the height field surface; `inf` where the ray does not hit within
    [rmin, rmax] inside the grid (see the module doc).

    `hmax_grid` may be passed by a caller that caches it per terrain revision; it must be
    `dilate_max(height, coarse_radius_cells(cell, coarse_step))` (the shape is checked, the
    content is trusted). `fine_step` (default: one cell) must not exceed one cell. `chunk` is the
    number of candidate segments marched per ray and pass (performance only).
    """
    h = np.asarray(height, dtype=float)
    if h.ndim != 2 or h.size == 0:
        raise ValueError("height must be a non-empty 2-D array")
    cell = float(cell)
    coarse_step = float(coarse_step)
    if cell <= 0 or coarse_step <= 0:
        raise ValueError("cell and coarse_step must be positive")
    fs = cell if fine_step is None else float(fine_step)
    if not 0 < fs <= cell:
        raise ValueError("fine_step must be in (0, cell]")
    if not 0 <= rmin <= rmax:
        raise ValueError("need 0 <= rmin <= rmax")
    o = np.asarray(origin, dtype=float).reshape(3)
    d = np.asarray(dirs, dtype=float).reshape(-1, 3)
    n = len(d)
    out = np.full(n, np.inf)
    if n == 0:
        return out
    nx, ny = h.shape
    if hmax_grid is None:
        hmax_grid = dilate_max(h, coarse_radius_cells(cell, coarse_step))
    elif np.shape(hmax_grid) != h.shape:
        raise ValueError(f"hmax_grid shape {np.shape(hmax_grid)} != height shape {h.shape}")
    hc = np.asarray(hmax_grid, dtype=float)

    # 1. clip to the grid box, the z slab and [0, rmax]
    xt0, xt1 = _slab(o[0], d[:, 0], x0, x0 + nx * cell)
    yt0, yt1 = _slab(o[1], d[:, 1], y0, y0 + ny * cell)
    zt0, zt1 = _z_bounds(o[2], d[:, 2], float(h.min()), float(h.max()))
    entry = np.maximum.reduce([xt0, yt0, np.zeros(n)])
    t0 = np.maximum(entry, zt0)
    # a ray that enters the grid side below the surface hits the side at its entry
    t1 = np.minimum.reduce([xt1, yt1, np.maximum(zt1, entry), np.full(n, float(rmax))])
    act = np.flatnonzero(t1 >= t0)
    if not len(act):
        return out
    t0, t1, da = t0[act], t1[act], d[act]

    def lookup(grid, px, py):
        i = np.clip(np.floor((px - x0) / cell).astype(np.int64), 0, nx - 1)
        j = np.clip(np.floor((py - y0) / cell).astype(np.int64), 0, ny - 1)
        return grid[i, j]

    def above(t, dd):  # signed height of the ray points above the surface
        p = o + t[..., None] * dd
        return p[..., 2] - heightfield_surface(h, x0, y0, cell, p[..., 0], p[..., 1])

    # 2. coarse segments [t0 + k S, min(t0 + (k + 1) S, t1)]
    nseg = np.maximum(np.ceil((t1 - t0) / coarse_step - 1e-12).astype(np.int64), 1)
    k_all = np.arange(int(nseg.max()))
    ta = t0[:, None] + k_all[None] * coarse_step
    valid = k_all[None] < nseg[:, None]
    tb = np.minimum(ta + coarse_step, t1[:, None])
    pa = o + ta[..., None] * da[:, None]
    zlow = np.minimum(pa[..., 2], o[2] + tb * da[:, None, 2])
    flag = valid & (zlow <= lookup(hc, pa[..., 0], pa[..., 1]))
    nflag = flag.sum(axis=1)
    # candidate segment indices of each ray, in order along the ray (padding after them)
    segs = np.argsort(~flag, axis=1, kind="stable")[:, :max(int(nflag.max()), 1)]

    # 3. fine march of the candidate segments, `chunk` segments per ray and pass
    nfine = int(np.ceil(coarse_step / fs - 1e-9))
    steps = np.arange(nfine + 1) * fs
    rows = np.arange(len(act))
    res = np.full(len(act), np.inf)
    for c0 in range(0, segs.shape[1], chunk):
        pend = rows[nflag[rows] > c0]
        if not len(pend):
            break
        cols = np.arange(c0, min(c0 + chunk, segs.shape[1]))
        sg = segs[pend][:, cols]  # (m, C)
        ok = cols[None] < nflag[pend][:, None]
        sa = ta[pend[:, None], sg]
        sb = tb[pend[:, None], sg]
        tt = np.minimum(sa[..., None] + steps, sb[..., None])  # (m, C, F)
        f = above(tt, da[pend][:, None, None])
        below = (f <= 0) & ok[..., None]
        m, cc, ff = tt.shape
        flat = below.reshape(m, cc * ff)
        first = np.argmax(flat, axis=1)
        hit = flat[np.arange(m), first]
        if not hit.any():
            continue
        hr = np.flatnonzero(hit)
        fi = first[hr]
        tflat = tt.reshape(m, cc * ff)[hr]
        b = tflat[np.arange(len(hr)), fi]
        at_start = (fi % ff) == 0  # only possible at the very start of the ray interval
        a = np.where(at_start, b, tflat[np.arange(len(hr)), np.maximum(fi - 1, 0)])
        dh = da[pend[hr]]
        for _ in range(BISECTION_STEPS):
            mid = 0.5 * (a + b)
            up = above(mid, dh) > 0
            a = np.where(up, mid, a)
            b = np.where(up, b, mid)
        res[pend[hr]] = np.where(at_start, b, 0.5 * (a + b))
        nflag[pend[hr]] = 0  # done
    res[res < rmin] = np.inf
    out[act] = res
    return out


__all__ = ["BISECTION_STEPS", "coarse_radius_cells", "dilate_max", "heightfield_normals",
           "heightfield_surface", "raycast_heightfield"]
