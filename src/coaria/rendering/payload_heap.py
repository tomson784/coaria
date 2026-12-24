"""Display shape of the material in a bucket: a heap, not an extruded prism (display only).

The ledger gives the payload as a cross-section in the bucket frame (``fill_polygon``: x-z
polygon, free surface perpendicular to gravity, a repose heap above the overflow level). The
earlier display extruded that polygon over the bucket width (a prism): flat faces, sharp
edges, the heap standing as a vertical face at the side plates. Here the cross-section is
sampled in columns along gravity and the top surface is shaped across the width:

- the part above the bucket profile (the heap over the side plates) is a loaf across the
  width (flat crest, shoulders down to the side plates at most 1.5 x the repose slope, the
  volume kept), close to the ledger's ridge of constant height (before 2026-12-09 the heap
  stood about twice as high in the middle and drew a pyramid); a column holding more than
  those shoulders is clipped to RAMP_FILL of what they hold, so in such frames the drawn
  volume is below the ledger (before 2026-12-19 the shoulders were scaled into a tent: a
  spike in a narrow excavator bucket),
- the free surface gets a slight crown and a smooth noise (amplitude from the material,
  e.g. the rock size), tapered to zero at the side plates and where the top follows a wall,
- the bottom follows the polygon (hidden inside the bucket shell).

``coaria.backends.scene_assets.heap_mesh`` turns the result into a mesh, and
``surface_points`` places display rocks on the visible top.

Kernel (2026-12-17): numba (`@njit(cache=True)`, serial) for the per-column parts (column
extents, wall distance, loaf-height bisection) when numba can be imported (numba==0.68.1, `sim`
extra; imported lazily, only here), else NumPy. The noise stays NumPy (its vectorised sin was
about as fast as a scalar numba loop). `COARIA_PAYLOAD_HEAP_KERNEL=numpy` forces NumPy. The two
agree up to float rounding: the bisection sums in a scalar loop where NumPy uses a BLAS dot
product (and may take the other branch at a near tie); the per-column volume normalisation
absorbs it (tests/test_numba_payload_heap_vis.py). Display only, so the NumPy fallback is
silent. The first call compiles (or loads from numba's cache) the kernels; `warm_up()` does it
ahead of time. Timing: benchmarks/bench_numba_payload_heap.py.
"""
from __future__ import annotations

import os
from dataclasses import dataclass

import numpy as np


@dataclass
class HeapSurface:
    """Top and bottom of the payload on an (nt, ny) grid, bucket frame (x, y, z)."""

    top: np.ndarray  # (nt, ny, 3)
    bottom: np.ndarray  # (nt, ny, 3)
    free: np.ndarray  # (nt,) 1 where the top is a free surface (not against a wall)
    thickness: np.ndarray  # (nt, ny) top - bottom along gravity
    noise: np.ndarray  # (nt, ny) second noise field (colour), about unit std
    up: np.ndarray  # (3,) world up in the bucket frame (the columns run along it)


def _column_extent(pt: np.ndarray, pw: np.ndarray, t: np.ndarray):
    """Lowest / highest crossing of the lines t = const with the closed polygon (pt, pw).
    NaN where a line misses the polygon."""
    a_t, b_t = pt, np.roll(pt, -1)
    a_w, b_w = pw, np.roll(pw, -1)
    lo_t, hi_t = np.minimum(a_t, b_t), np.maximum(a_t, b_t)
    hit = (t[:, None] >= lo_t[None] - 1e-9) & (t[:, None] <= hi_t[None] + 1e-9)
    dt = b_t - a_t
    f = np.where(np.abs(dt) > 1e-12, (t[:, None] - a_t[None]) / np.where(
        np.abs(dt) > 1e-12, dt, 1.0)[None], 0.0)
    f = np.clip(f, 0.0, 1.0)
    w = a_w[None] + f * (b_w - a_w)[None]
    # vertical edges (dt ~ 0) span both of their end heights
    w2 = np.where(np.abs(dt)[None] <= 1e-12, b_w[None], w)
    lo = np.fmin(np.where(hit, w, np.inf).min(1), np.where(hit, w2, np.inf).min(1))
    hi = np.fmax(np.where(hit, w, -np.inf).max(1), np.where(hit, w2, -np.inf).max(1))
    miss = ~hit.any(1)
    lo[miss], hi[miss] = np.nan, np.nan
    return lo, hi


def _seg_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Distance of points p (N, 2) to the segments a-b (M, 2) -> (N, M)."""
    d = b - a
    L2 = np.maximum((d * d).sum(1), 1e-12)
    s = np.clip(((p[:, None] - a[None]) * d[None]).sum(2) / L2[None], 0.0, 1.0)
    q = a[None] + s[..., None] * d[None]
    return np.linalg.norm(p[:, None] - q, axis=2)


def _waves(rng: np.random.Generator, n: int = 7, lmin: float = 0.25, lmax: float = 0.9):
    """Random plane waves (unit-std sum) for a smooth, seed-stable 3-D noise."""
    lam = rng.uniform(lmin, lmax, n)
    k = rng.normal(0, 1, (n, 3))
    k *= (2 * np.pi / lam / np.linalg.norm(k, axis=1))[:, None]
    return k, rng.uniform(0, 2 * np.pi, n), np.sqrt(2.0 / n)


def _noise(p: np.ndarray, waves) -> np.ndarray:
    k, ph, a = waves
    return a * np.sin(p @ k.T + ph).sum(-1)


def _trap_weights(n: int) -> np.ndarray:
    """Weights (sum 1) of the trapezoid rule on n evenly spaced samples: the mean that a mesh
    interpolating the samples linearly has (the end samples count half)."""
    w = np.ones(n)
    w[0] = w[-1] = 0.5
    return w / w.sum()


# Fraction of what the shoulder ramps hold (their trapezoid mean across the width) a column of
# the width heap may show; the rest is not drawn (display only, 2026-12-19). Below 1 so that
# the loaf under the ramps can still reach it (the smooth minimum stays below the ramps).
RAMP_FILL = 0.95


def _clip_to_ramps(excess: np.ndarray, ramp: np.ndarray, w: np.ndarray) -> np.ndarray:
    """Per-column excess clipped to RAMP_FILL x the ramps' mean (unchanged without ramps:
    repose ~0 draws the bare loaf)."""
    cap = float(ramp @ w)
    if cap <= 1e-12:
        return excess
    return np.minimum(excess, RAMP_FILL * cap)


def _width_heap(excess: np.ndarray, y: np.ndarray, half_w: float, tan: float,
                steep: float = 1.5) -> np.ndarray:
    """Heap across the width, (nt, ny), its mean over y (trapezoid rule, as the mesh) equal to
    ``excess`` per column.

    The ledger counts the heap above the overflow level as a ridge of constant height across
    the whole width (`HeightfieldTerrain.bucket_capacity`). Until 2026-12-09 the display let
    the heap rise from the side plates at the angle of repose to a plateau, and above what
    those ramps hold it scaled the ramps: the same volume stood about twice as high in the
    middle and read as a pyramid. Now the shape is a loaf (1 - s^4: flat crest) under shoulder
    ramps of ``steep`` x tan(repose) from the side plates (1.5, the cap the heap along the
    bucket uses in `rounded_heap_points`), joined by a smooth minimum; the loaf's height is
    solved per column. A column holding more than those ramps is clipped to RAMP_FILL x what
    they hold (`_clip_to_ramps`; 2026-12-19, before: the ramps were scaled into a tent about
    twice as high as the excess, a spike in a narrow bucket): in those frames the drawn volume
    is below the ledger (display only)."""
    excess = np.asarray(excess, float)
    y = np.asarray(y, float)
    hw = max(half_w, 1e-9)
    w = _trap_weights(len(y))
    loaf = 1 - (y / hw) ** 4
    ramp = steep * max(float(tan), 0.0) * (hw - np.abs(y))
    excess = _clip_to_ramps(excess, ramp, w)
    kk = 0.05 * hw  # rounding of the loaf -> shoulder corner (m)

    def shape(c):  # smooth min(c * loaf, ramp), clipped at 0 (both are 0 at the plates)
        a = c[:, None] * loaf[None]
        return np.clip(0.5 * (a + ramp[None] - np.sqrt((a - ramp[None]) ** 2 + kk * kk)),
                       0.0, None)
    big = 10.0 * (float(ramp.max()) + float(excess.max(initial=0.0))) + 1.0
    lo = np.zeros_like(excess)
    hi = np.full_like(excess, big)
    for _ in range(50):  # loaf height c with mean(shape(c)) = excess (monotone in c)
        mid = 0.5 * (lo + hi)
        low = shape(mid) @ w < excess
        lo = np.where(low, mid, lo)
        hi = np.where(low, hi, mid)
    heap = shape(hi)
    got = heap @ w
    ok = got > 1e-12
    out = np.where(ok[:, None], heap * (excess / np.where(ok, got, 1.0))[:, None], 0.0)
    # no ramps to stand under (repose ~0, or rounding): the bare loaf
    bare = (~ok) & (excess > 0)
    if bare.any():
        out[bare] = excess[bare, None] * (loaf / max(float(loaf @ w), 1e-12))[None]
    return out


# ---------------------------------------------------------------------------- numba kernels
_NB: dict = {}


def kernel_name() -> str:
    """"numba" or "numpy": the kernel `heap_surface` uses (COARIA_PAYLOAD_HEAP_KERNEL=numpy
    forces NumPy; numba when it can be imported)."""
    if os.environ.get("COARIA_PAYLOAD_HEAP_KERNEL", "").lower() == "numpy":
        return "numpy"
    return "numba" if _numba_kernels() is not None else "numpy"


def _numba_kernels():
    if "k" in _NB:
        return _NB["k"]
    try:
        from numba import njit
    except ImportError:  # optional: NumPy path
        _NB["k"] = None
        return None
    from coaria.numba_cache import cache_ok
    cache = cache_ok(kernel_name, __name__)  # False: no writable cache dir (compile per process)

    @njit(cache=cache, nogil=True)
    def column_extent(pt, pw, t, lo, hi):  # pragma: no cover - compiled
        n = pt.shape[0]
        for i in range(t.shape[0]):
            ti = t[i]
            l1 = np.inf
            l2 = np.inf
            h1 = -np.inf
            h2 = -np.inf
            anyhit = False
            for e in range(n):
                at = pt[e]
                bt = pt[(e + 1) % n]
                aw = pw[e]
                bw = pw[(e + 1) % n]
                if not (ti >= min(at, bt) - 1e-9 and ti <= max(at, bt) + 1e-9):
                    continue
                anyhit = True
                dt = bt - at
                if abs(dt) > 1e-12:
                    f = (ti - at) / dt
                    f = min(max(f, 0.0), 1.0)
                    w = aw + f * (bw - aw)
                    w2 = w
                else:
                    w = aw  # f = 0
                    w2 = bw
                # NaN-propagating min / max, as ndarray.min / .max (numba's min() is not)
                if w < l1 or w != w:  # noqa: PLR0124
                    l1 = w
                if w2 < l2 or w2 != w2:  # noqa: PLR0124
                    l2 = w2
                if w > h1 or w != w:  # noqa: PLR0124
                    h1 = w
                if w2 > h2 or w2 != w2:  # noqa: PLR0124
                    h2 = w2
            if anyhit:  # np.fmin / np.fmax: NaN only when both are NaN
                lo[i] = l2 if l1 != l1 else (l1 if l2 != l2 else min(l1, l2))  # noqa: PLR0124
                hi[i] = h2 if h1 != h1 else (h1 if h2 != h2 else max(h1, h2))  # noqa: PLR0124
            else:
                lo[i] = np.nan
                hi[i] = np.nan

    @njit(cache=cache, nogil=True)
    def wall_dist_min(px, pz, ax, az, bx, bz, out):  # pragma: no cover - compiled
        for i in range(px.shape[0]):
            best = np.inf
            for m in range(ax.shape[0]):
                dx = bx[m] - ax[m]
                dz = bz[m] - az[m]
                L2 = max(dx * dx + dz * dz, 1e-12)
                s = ((px[i] - ax[m]) * dx + (pz[i] - az[m]) * dz) / L2
                s = min(max(s, 0.0), 1.0)
                ex = px[i] - (ax[m] + s * dx)
                ez = pz[i] - (az[m] + s * dz)
                d = np.sqrt(ex * ex + ez * ez)
                if d < best or d != d:  # noqa: PLR0124 - NaN-propagating, as ndarray.min
                    best = d
            out[i] = best

    @njit(cache=cache, nogil=True)
    def width_heap(excess, loaf, ramp, w, kk, big, out):  # pragma: no cover - compiled
        ny = loaf.shape[0]
        k2 = kk * kk
        lw = 0.0
        for j in range(ny):
            lw += loaf[j] * w[j]
        lw = max(lw, 1e-12)
        for i in range(excess.shape[0]):
            ex = excess[i]
            lo = 0.0
            hi = big
            for _ in range(50):  # same 50 halvings as the NumPy path
                mid = 0.5 * (lo + hi)
                m = 0.0
                for j in range(ny):
                    a = mid * loaf[j]
                    r = ramp[j]
                    d = a - r
                    v = 0.5 * (a + r - np.sqrt(d * d + k2))
                    v = max(v, 0.0)
                    m += v * w[j]
                if m < ex:
                    lo = mid
                else:
                    hi = mid
            got = 0.0
            for j in range(ny):
                a = hi * loaf[j]
                r = ramp[j]
                d = a - r
                v = 0.5 * (a + r - np.sqrt(d * d + k2))
                v = max(v, 0.0)
                out[i, j] = v
                got += v * w[j]
            if got > 1e-12:
                sc = ex / got
                for j in range(ny):
                    out[i, j] *= sc
            elif ex > 0.0:  # no ramps to stand under: the bare loaf
                for j in range(ny):
                    out[i, j] = ex * (loaf[j] / lw)
            else:
                for j in range(ny):
                    out[i, j] = 0.0

    _NB["k"] = (column_extent, wall_dist_min, width_heap)
    return _NB["k"]


def warm_up() -> str:
    """Compile / load the numba kernels now (a no-op with the NumPy path): the kernel name."""
    k = kernel_name()
    if k == "numba":
        sq = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
        heap_surface(sq, sq, (sq[2], sq[3]), 0.5, (0.0, 1.0), 35.0, nt=4, ny=3)
    return k


def _column_extent_nb(pt, pw, t):
    lo, hi = np.empty(len(t)), np.empty(len(t))
    _NB["k"][0](np.ascontiguousarray(pt, float), np.ascontiguousarray(pw, float),
                np.ascontiguousarray(t, float), lo, hi)
    return lo, hi


def _width_heap_nb(excess, y, half_w, tan, steep: float = 1.5):
    """`_width_heap` with the numba kernel (the same clip, loaf, ramps, 50 halvings and
    rescale)."""
    excess = np.ascontiguousarray(excess, float)
    y = np.asarray(y, float)
    hw = max(half_w, 1e-9)
    w = _trap_weights(len(y))
    loaf = 1 - (y / hw) ** 4
    ramp = steep * max(float(tan), 0.0) * (hw - np.abs(y))
    excess = np.ascontiguousarray(_clip_to_ramps(excess, ramp, w))
    big = 10.0 * (float(ramp.max()) + float(excess.max(initial=0.0))) + 1.0
    out = np.empty((len(excess), len(y)))
    _NB["k"][2](excess, loaf, ramp, w, 0.05 * hw, big, out)
    return out


def heap_surface(poly: np.ndarray, prof: np.ndarray, opening, half_w: float, up_xz,
                 repose_deg: float, *, noise_amp: float = 0.03, crown: float = 0.04,
                 seed: int = 0, nt: int = 32, ny: int = 17,
                 shrink: float = 1.0) -> HeapSurface | None:
    """Heap-shaped payload over the fill polygon ``poly`` (bucket-frame x-z).

    prof: bucket profile (x-z); opening: (edge_xz, lip_xz), the profile edges on the line
    between them are the open front (a free surface there, not a wall). half_w: half the
    drawn width. up_xz: world up in the bucket frame (x, z). shrink: scale about the polygon
    centroid (keeps the drawing inside the bucket shell). repose_deg: bounds the shoulders of the
    heap at the side plates (`_width_heap`). None for a polygon without area."""
    poly = np.asarray(poly, float)
    prof = np.asarray(prof, float)
    use_nb = kernel_name() == "numba"
    col_ext = _column_extent_nb if use_nb else _column_extent
    if len(poly) < 3:
        return None
    x, z = poly[:, 0], poly[:, 1]
    if abs(0.5 * (np.dot(x, np.roll(z, -1)) - np.dot(z, np.roll(x, -1)))) < 1e-4:
        return None
    u = np.asarray(up_xz, float)
    u = u / max(np.linalg.norm(u), 1e-9)
    tv = np.array([u[1], -u[0]])
    pt, pw = poly @ tv, poly @ u
    t = np.linspace(pt.min(), pt.max(), nt)
    lo, hi = col_ext(pt, pw, t)
    lo = np.where(np.isnan(lo), pw.min(), lo)
    hi = np.where(np.isnan(hi), lo, np.maximum(hi, lo))
    _, phi = col_ext(prof @ tv, prof @ u, t)
    struck = np.clip(np.where(np.isnan(phi), lo, phi), lo, hi)
    excess = hi - struck  # heap part above the profile (above the side plates)

    # free surface: the top of the column is not on a wall of the profile
    e, lip = (np.asarray(v, float) for v in opening)
    a_, b_ = prof, np.roll(prof, -1, axis=0)
    ol = lip - e
    on = np.linalg.norm(ol)
    nrm = np.array([-ol[1], ol[0]]) / max(on, 1e-9)
    on_open = (np.abs((a_ - e) @ nrm) < 0.03) & (np.abs((b_ - e) @ nrm) < 0.03)
    walls = ~on_open
    top_xz = t[:, None] * tv + hi[:, None] * u
    if walls.any() and use_nb:
        aw, bw = a_[walls], b_[walls]
        dmin = np.empty(nt)
        _NB["k"][1](np.ascontiguousarray(top_xz[:, 0]), np.ascontiguousarray(top_xz[:, 1]),
                    np.ascontiguousarray(aw[:, 0]), np.ascontiguousarray(aw[:, 1]),
                    np.ascontiguousarray(bw[:, 0]), np.ascontiguousarray(bw[:, 1]), dmin)
        free = (dmin > 0.01).astype(float)
    elif walls.any():
        free = (_seg_dist(top_xz, a_[walls], b_[walls]).min(1) > 0.01).astype(float)
    else:
        free = np.ones(nt)
    free = np.convolve(np.pad(free, 1, mode="edge"), [0.25, 0.5, 0.25], mode="valid")

    y = np.linspace(-half_w, half_w, ny)
    s = y / max(half_w, 1e-9)
    heap = (_width_heap_nb if use_nb else _width_heap)(excess, y, half_w,
                                                       np.tan(np.radians(repose_deg)))

    rng = np.random.default_rng(seed)
    w_shape, w_col = _waves(rng), _waves(rng, lmin=0.15, lmax=0.6)
    thick = hi - lo
    fade = free * np.clip(thick / 0.15, 0, 1)
    taper = 1 - s ** 4  # zero at the side plates
    crown_t = crown * fade[:, None] * (1 - 3 * s[None] ** 2)  # zero mean across the width
    base_xz = t[:, None] * tv + struck[:, None] * u
    p3 = np.stack([np.repeat(base_xz[:, None, 0], ny, 1), np.repeat(y[None], nt, 0),
                   np.repeat(base_xz[:, None, 1], ny, 1)], -1)
    n_shape = _noise(p3, w_shape)
    bump = noise_amp * n_shape * (fade[:, None] * taper[None])
    smooth = struck[:, None] + heap - lo[:, None]  # thickness without crown / noise
    w_top = np.maximum(struck[:, None] + heap + crown_t + bump, lo[:, None])
    # keep each column's volume: the clip at the bottom (thin columns) adds material
    # (trapezoid weights: the mesh interpolates the samples linearly; the sample mean drew
    # thin payloads ~6 % too large)
    wy = _trap_weights(ny)
    got = (w_top - lo[:, None]) @ wy
    scale = np.where(got > 1e-9, (smooth @ wy) / np.maximum(got, 1e-9), 1.0)
    w_top = lo[:, None] + (w_top - lo[:, None]) * scale[:, None]

    def to3(w: np.ndarray) -> np.ndarray:
        xz = t[:, None, None] * tv + w[..., None] * u  # (nt, ny, 2)
        out = np.stack([xz[..., 0], np.repeat(y[None], nt, 0), xz[..., 1]], -1)
        if shrink != 1.0:
            cen = poly.mean(0)
            out[..., 0] = cen[0] + (out[..., 0] - cen[0]) * shrink
            out[..., 2] = cen[1] + (out[..., 2] - cen[1]) * shrink
        return out

    return HeapSurface(top=to3(w_top), bottom=to3(np.repeat(lo[:, None], ny, 1)), free=free,
                       thickness=w_top - lo[:, None], noise=_noise(p3, w_col),
                       up=np.array([u[0], 0.0, u[1]]))


def surface_points(surf: HeapSurface, a: np.ndarray, s: np.ndarray):
    """Points on the top at fractional grid coordinates a in [0, 1] (along the columns) and
    s in [-1, 1] (across the width): (position (N, 3), free weight (N,), thickness (N,))."""
    nt, ny = surf.top.shape[:2]
    fi = np.clip(a, 0, 1) * (nt - 1)
    fj = (np.clip(s, -1, 1) + 1) / 2 * (ny - 1)
    i0 = np.minimum(fi.astype(int), nt - 2)
    j0 = np.minimum(fj.astype(int), ny - 2)
    di, dj = (fi - i0)[:, None], (fj - j0)[:, None]

    def lerp(g):
        g = g if g.ndim == 3 else g[..., None]
        v = (g[i0, j0] * (1 - di) * (1 - dj) + g[i0 + 1, j0] * di * (1 - dj)
             + g[i0, j0 + 1] * (1 - di) * dj + g[i0 + 1, j0 + 1] * di * dj)
        return v if v.shape[1] > 1 else v[:, 0]
    free = surf.free[i0] * (1 - di[:, 0]) + surf.free[i0 + 1] * di[:, 0]
    return lerp(surf.top), free, lerp(surf.thickness)


__all__ = ["HeapSurface", "heap_surface", "kernel_name", "surface_points", "warm_up"]
