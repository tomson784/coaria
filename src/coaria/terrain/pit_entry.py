"""What carries machines that go down into pits (`pit_entry` of the simulator configurations,
`HeightfieldTerrain.enter_pits`): the ground, with two limits below the level of the flat ground.

- Along the way of a wheel or track it is nowhere steeper than `SUPPORT_SLOPE` (`along_the_way`): a
  machine that drives against or over the wall of a pit goes over it like over a slope, instead of being
  thrown up or tipping over.
- In any direction it is nowhere steeper than `SIDE_SLOPE` (`carrying_surface`): a machine that comes
  too near to a wall beside it is tilted, not lifted at once.

Loose soil carries wheels and tracks at its surface. With `track_support` "firm" tracks press through it,
at most `PRESS_MAX`, down to the firm soil under it: a bulldozer then does not climb onto the soil that
it spills. The soil itself is not moved.

An approximation of COARIA, the values are assumed. NumPy, and numba where it can be imported (the
same heights to rounding)."""
from __future__ import annotations

from typing import Any

import numpy as np

SUPPORT_SLOPE = 0.45  # rise over run (24 deg)
SIDE_SLOPE = 2.0  # rise over run
PRESS_MAX = 0.3  # m of loose soil that tracks press through
_NB: dict[str, Any] = {}


def _py_cones(s: np.ndarray, straight: float, diagonal: float) -> None:
    """Raise `s` in place to the cones that fall by `straight` per cell and `diagonal` per
    diagonal step from every cell: one pass from each corner."""
    n, m = s.shape
    for i in range(n):
        for j in range(m):
            v = s[i, j]
            if i > 0:
                v = max(v, s[i - 1, j] - straight)
                if j > 0:
                    v = max(v, s[i - 1, j - 1] - diagonal)
                if j < m - 1:
                    v = max(v, s[i - 1, j + 1] - diagonal)
            if j > 0:
                v = max(v, s[i, j - 1] - straight)
            s[i, j] = v
    for i in range(n - 1, -1, -1):
        for j in range(m - 1, -1, -1):
            v = s[i, j]
            if i < n - 1:
                v = max(v, s[i + 1, j] - straight)
                if j > 0:
                    v = max(v, s[i + 1, j - 1] - diagonal)
                if j < m - 1:
                    v = max(v, s[i + 1, j + 1] - diagonal)
            if j < m - 1:
                v = max(v, s[i, j + 1] - straight)
            s[i, j] = v


def _np_cones(s: np.ndarray, straight: float, diagonal: float) -> None:
    """`_py_cones` in NumPy: one cell further per round, until nothing rises."""
    while True:
        p = np.pad(s, 1, constant_values=-np.inf)
        near = np.maximum.reduce([p[:-2, 1:-1], p[2:, 1:-1], p[1:-1, :-2], p[1:-1, 2:]])
        far = np.maximum.reduce([p[:-2, :-2], p[:-2, 2:], p[2:, :-2], p[2:, 2:]])
        up = np.maximum(near - straight, far - diagonal)
        if not (up > s + 1e-12).any():
            return
        np.maximum(s, up, out=s)


def _py_way(height: np.ndarray, x0: float, y0: float, cell: float, level: float, slope: float,
            x: np.ndarray, y: np.ndarray, fx: np.ndarray, fy: np.ndarray,
            out: np.ndarray) -> None:
    """Raise `out` (the heights at the points x, y) to what lies before and behind them along (fx, fy),
    less `slope` times the distance; ground counts up to `level`."""
    nx, ny = height.shape
    for p in range(len(x)):
        k = 1
        while level - slope * k * cell > out[p]:
            for sign in (-1.0, 1.0):
                i = int(np.floor((x[p] + sign * k * cell * fx[p] - x0) / cell))
                j = int(np.floor((y[p] + sign * k * cell * fy[p] - y0) / cell))
                h = height[i, j] if 0 <= i < nx and 0 <= j < ny else level
                out[p] = max(out[p], min(h, level) - slope * k * cell)
            k += 1


def _np_way(height: np.ndarray, x0: float, y0: float, cell: float, level: float, slope: float,
            x: np.ndarray, y: np.ndarray, fx: np.ndarray, fy: np.ndarray,
            out: np.ndarray) -> None:
    """`_py_way` in NumPy."""
    nx, ny = height.shape
    k = 1
    while len(x) and level - slope * k * cell > out.min():
        for sign in (-1.0, 1.0):
            i = np.floor((x + sign * k * cell * fx - x0) / cell).astype(int)
            j = np.floor((y + sign * k * cell * fy - y0) / cell).astype(int)
            h = np.full(len(x), level)
            ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
            h[ok] = np.minimum(height[i[ok], j[ok]], level)
            np.maximum(out, h - slope * k * cell, out=out)
        k += 1


def _py_lines(height: np.ndarray, x0: float, y0: float, cell: float, level: float, limit: float,
              x: np.ndarray, y: np.ndarray, fx: np.ndarray, fy: np.ndarray, s: np.ndarray,
              lat: np.ndarray, given: float, slope: np.ndarray, middle: np.ndarray,
              highest: np.ndarray) -> None:
    """`support_lines` for the grid `height`; writes the last three arguments. given: the slope of all
    lines, NaN: each has its own."""
    nx, ny = height.shape
    sm = s - s.mean()
    hs = np.empty(len(s))
    for w in range(len(x)):
        for k in range(len(s)):
            best = -np.inf
            for q in range(len(lat)):
                px = x[w] + s[k] * fx[w] - lat[q] * fy[w]
                py = y[w] + s[k] * fy[w] + lat[q] * fx[w]
                i, j = int(np.floor((px - x0) / cell)), int(np.floor((py - y0) / cell))
                h = height[i, j] if 0 <= i < nx and 0 <= j < ny else level
                n = 1
                while level - limit * n * cell > h:
                    for sign in (-1.0, 1.0):
                        i = int(np.floor((px + sign * n * cell * fx[w] - x0) / cell))
                        j = int(np.floor((py + sign * n * cell * fy[w] - y0) / cell))
                        g = height[i, j] if 0 <= i < nx and 0 <= j < ny else level
                        h = max(h, min(g, level) - limit * n * cell)
                    n += 1
                best = max(best, h)
            hs[k] = best
        mean = hs.mean()
        rise = (hs * sm).sum() / (sm * sm).sum() if np.isnan(given) else given
        slope[w], middle[w], highest[w] = rise, mean + (hs - mean - rise * sm).max(), hs.max()


def _kernel(name: str):
    if name not in _NB:
        try:
            from numba import njit
        except ImportError:  # optional
            _NB[name] = {"cones": _np_cones, "way": _np_way, "lines": None}[name]
        else:
            from coaria.numba_cache import cache_ok
            f = {"cones": _py_cones, "way": _py_way, "lines": _py_lines}[name]
            _NB[name] = njit(cache=cache_ok(_py_cones, __name__), nogil=True)(f)
    return _NB[name]


def carrying_surface(height: np.ndarray, level: float, cell: float,
                     window: tuple[int, int, int, int]) -> np.ndarray:
    """`height` with the ground below `level` in the cells i0:i1, j0:j1 raised to `SIDE_SLOPE`. The
    cells around the window must be at `level` or higher; soil above `level` stays as it is."""
    i0, i1, j0, j1 = window
    i0, j0 = max(i0 - 1, 0), max(j0 - 1, 0)
    part = height[i0:i1 + 1, j0:j1 + 1]
    s = np.minimum(part, level)
    step = SIDE_SLOPE * cell
    _kernel("cones")(s, step, step * 2.0 ** 0.5)
    out = height.copy()
    out[i0:i1 + 1, j0:j1 + 1] = np.maximum(part, s)
    return out


def along_the_way(terrain: Any, x: np.ndarray, y: np.ndarray, heights: np.ndarray,
                  way: tuple[Any, Any], tracks: bool = False) -> np.ndarray:
    """`heights` of `terrain.carrying(tracks)` at the points x, y, raised to `SUPPORT_SLOPE` along
    `way`: the x and y part of the unit heading, numbers or arrays that broadcast to x."""
    t, shape = terrain, np.shape(x)
    x, y, fx, fy = (np.ascontiguousarray(np.broadcast_to(a, shape), dtype=float).ravel()
                    for a in (x, y, *way))
    out = np.array(heights, dtype=float).ravel()
    _kernel("way")(t.carrying(tracks), t.x0, t.y0, t.cell, t.ground_level, SUPPORT_SLOPE,
                   x, y, fx, fy, out)
    return out.reshape(shape)


def support_lines(terrain: Any, x: np.ndarray, y: np.ndarray, fx: np.ndarray, fy: np.ndarray,
                  s: np.ndarray, lat: np.ndarray, tracks: bool = False,
                  one_slope: bool = False) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The line under each of n wheels or tracks at x, y with the unit heading (fx, fy): the
    least-squares line through the heights that carry it (`along_the_way`; samples `s` along the
    heading, the highest of `lat` across it), raised to its highest sample. tracks: as in
    `HeightfieldTerrain.carrying`. one_slope: all lines have the mean of the slopes: the two tracks of
    a stiff machine then carry along their whole length, not at three points. Returns (slope, height in
    the middle, highest sample), each (n,)."""
    t = terrain
    # copies: a read-only array is another type for numba, compiled again
    x, y, fx, fy, s, lat = (np.array(a, dtype=float, order="C") for a in (x, y, fx, fy, s, lat))
    kernel = _kernel("lines")
    if kernel is not None:
        out = np.empty((3, len(x)))
        for given in (np.nan, None)[:1 + one_slope]:
            kernel(t.carrying(tracks), t.x0, t.y0, t.cell, t.ground_level, SUPPORT_SLOPE, x, y, fx,
                   fy, s, lat, float(out[0].mean()) if given is None else given, out[0], out[1],
                   out[2])
        return out[0], out[1], out[2]
    a, b, sa, la = fx[:, None, None], fy[:, None, None], s[None, :, None], lat[None, None, :]
    hs = t.support_heights_at(x[:, None, None] + sa * a - la * b, y[:, None, None] + sa * b + la * a,
                              way=(a, b), tracks=tracks).max(axis=2)
    sm, mean = s - s.mean(), hs.mean(1, keepdims=True)
    slope = (hs - mean) @ sm / (sm @ sm)
    if one_slope:
        slope = np.full_like(slope, slope.mean())
    return slope, mean[:, 0] + (hs - mean - slope[:, None] * sm).max(1), hs.max(1)


def warm_up() -> None:
    """Compile / load the kernels now, not in the first tick."""
    _kernel("cones")(np.zeros((3, 3)), 1.0, 1.4)
    p = np.zeros(1)
    _kernel("way")(np.zeros((3, 3)), 0.0, 0.0, 1.0, 0.0, 1.0, p, p, p, p, np.zeros(1))
    if (lines := _kernel("lines")) is not None:
        two = np.array([0.0, 1.0])
        lines(np.zeros((3, 3)), 0.0, 0.0, 1.0, 0.0, 1.0, p, p, p, p, two, p, np.nan, *np.zeros((3, 1)))


def pit_way(terrain: Any, fx: Any, fy: Any, tracks: bool = False) -> dict[str, Any]:
    """The keywords `way` and `tracks` for `support_heights_at` of a machine with the heading (fx, fy),
    empty where machines do not go down into pits (a terrain of another kind does not know them)."""
    if getattr(terrain, "pit_box", None) is None:
        return {}
    press = tracks and getattr(terrain, "tracks_press", False)
    return {"way": (fx, fy), **({"tracks": True} if press else {})}


def floor_open(terrain: Any, x: np.ndarray, y: np.ndarray, margin: float = 0.0) -> np.ndarray:
    """Whether the points are in the part of the terrain without a fixed floor, or nearer to it than
    `margin` (m): there a dynamic machine stands on its wheel boxes or track plates only."""
    box = getattr(terrain, "pit_box", None)
    if box is None:
        return np.zeros(np.shape(x), bool)
    x0, x1, y0, y1 = box
    return (x > x0 - margin) & (x < x1 + margin) & (y > y0 - margin) & (y < y1 + margin)


class SupportHold:
    """Which of the wheel boxes / track plates of a machine have to move. A box that would slide by less
    than `slack` (m; `ACROSS` across the heading) within the plane of its top face carries the same where it is, and moving a body
    costs the physics engine more than the whole support calculation."""

    ACROSS = 0.1  # m
    OFF_PLANE = 5e-4  # m, rad: the same plane
    TURN = 0.03  # rad within the plane

    def __init__(self, slack: float) -> None:
        self.slack = slack
        self._at: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None

    def forget(self) -> None:
        """The boxes have been put somewhere else (a reset)."""
        self._at = None

    def moved(self, centre: np.ndarray, quat: np.ndarray) -> bool:
        """Whether boxes of the poses (n, 3), (n, 4: w, x, y, z) have to be set; if so they are taken as
        set."""
        w, x, y, z = quat.T
        ex = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)], 1)
        ez = np.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], 1)
        if self._at is not None:
            c0, ex0, ez0 = self._at
            d = centre - c0
            along, off = np.abs((d * ex0).sum(1)), np.abs((d * ez0).sum(1))
            across = np.abs((np.cross(ez0, ex0) * d).sum(1))
            if (off.max() < self.OFF_PLANE and np.abs(ez - ez0).max() < self.OFF_PLANE
                    and np.abs(ex - ex0).max() < self.TURN and along.max() < self.slack
                    and across.max() < self.ACROSS):
                return False
        self._at = (centre.copy(), ex, ez)
        return True


__all__ = ["PRESS_MAX", "SIDE_SLOPE", "SUPPORT_SLOPE", "SupportHold", "along_the_way", "carrying_surface",
           "floor_open", "pit_way", "support_lines", "warm_up"]
