"""Display colours of a terrain height field (vertex colours; display only, no physics).

`detail=False` reproduces the earlier look (height shade + white noise). `detail=True` adds
multi-scale albedo noise, slope colour (steeper faces darker and warmer), crease darkening (a
cheap ambient-occlusion stand-in from the Laplacian) and disturbed ground (cells whose height
changed since the start: freshly cut or dumped material, darker and slightly moister).
"""
from __future__ import annotations

import numpy as np


def fractal_noise(shape: tuple[int, int], rng: np.random.Generator,
                  scales=(1, 4, 16, 48), weights=(0.35, 0.3, 0.2, 0.15)) -> np.ndarray:
    """Sum of bilinear-upsampled white noise at several cell scales, unit std (approx.)."""
    nx, ny = shape
    out = np.zeros(shape)
    for s, w in zip(scales, weights, strict=True):
        gx, gy = nx // s + 2, ny // s + 2
        g = rng.normal(0, 1, (gx, gy))
        x = np.arange(nx) / s
        y = np.arange(ny) / s
        x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
        fx, fy = (x - x0)[:, None], (y - y0)[None, :]
        out += w * ((g[x0][:, y0] * (1 - fx) + g[x0 + 1][:, y0] * fx) * (1 - fy)
                    + (g[x0][:, y0 + 1] * (1 - fx) + g[x0 + 1][:, y0 + 1] * fx) * fy)
    return out / np.sqrt(np.sum(np.square(weights)))


def terrain_colors(height: np.ndarray, base: np.ndarray, cell: float, rgb, *,
                   noise: np.ndarray, pile_height: float, noise_amp: float = 0.04,
                   floor_rgb=(0.60, 0.57, 0.52), detail: bool = False,
                   shade=(0.78, 0.3),
                   h0: np.ndarray | None = None, fnoise: np.ndarray | None = None) -> np.ndarray:
    """(nx, ny, 3) colours in [0, 1]. `base`: ground level without material; `h0`: height at
    the start (disturbed ground); `fnoise`: fractal noise field (same shape)."""
    full = (slice(0, height.shape[0]), slice(0, height.shape[1]))
    return terrain_colors_window(height, base, cell, rgb, full, noise=noise,
                                 pile_height=pile_height, noise_amp=noise_amp,
                                 floor_rgb=floor_rgb, detail=detail, shade=shade, h0=h0,
                                 fnoise=fnoise)


def terrain_colors_window(height: np.ndarray, base: np.ndarray, cell: float, rgb,
                          window: tuple[slice, slice], *, noise: np.ndarray, pile_height: float,
                          noise_amp: float = 0.04, floor_rgb=(0.60, 0.57, 0.52),
                          detail: bool = False, shade=(0.78, 0.3),
                          h0: np.ndarray | None = None,
                          fnoise: np.ndarray | None = None) -> np.ndarray:
    """`terrain_colors(...)[window]` without colouring the rest of the grid (same values, bit
    for bit). `window`: (rows, cols) slices with step 1; the inputs are whole grids, also
    `floor_rgb` if it is not one colour.

    Every term is per cell except two neighbour terms of `detail=True`, which read one cell
    around the window: the slope (`np.gradient`: central differences inside the grid,
    one-sided on its border rows / columns) and the crease term (Laplacian with the
    wrap-around neighbours of `np.roll` on the grid border)."""
    nx, ny = height.shape
    i0, i1, _ = window[0].indices(nx)
    j0, j1, _ = window[1].indices(ny)
    sl = (slice(i0, i1), slice(j0, j1))
    hw = height[sl]
    dh = hw - base[sl]
    rgb = np.asarray(rgb, float)
    sh = np.clip(dh / max(pile_height, 1e-3), 0, 1)[..., None]
    col = rgb[None, None] * (shade[0] + shade[1] * sh + noise[sl][..., None] * noise_amp)
    if detail:
        fn = fnoise if fnoise is not None else noise
        col = col * (1.0 + 0.10 * fn[sl][..., None])
        # gradient on the window plus a 1-cell halo (clipped to the grid: on the grid border
        # the window edge is the grid edge and np.gradient is one-sided in both)
        a0, a1 = max(i0 - 1, 0), min(i1 + 1, nx)
        b0, b1 = max(j0 - 1, 0), min(j1 + 1, ny)
        gx, gy = np.gradient(height[a0:a1, b0:b1], cell)
        inner = (slice(i0 - a0, i1 - a0), slice(j0 - b0, j1 - b0))
        gx, gy = gx[inner], gy[inner]
        slope = np.clip(np.hypot(gx, gy) / 1.2, 0, 1)[..., None]  # ~50 deg -> 1
        col = col * (1.0 - 0.14 * slope) * (1.0 + slope * np.array([0.05, 0.0, -0.05]))
        # Laplacian with np.roll's neighbours (index modulo the grid size)
        ri = np.arange(i0 - 1, i1 + 1) % nx
        ci = np.arange(j0 - 1, j1 + 1) % ny
        hh = height[np.ix_(ri, ci)]
        lap = (hh[:-2, 1:-1] + hh[2:, 1:-1] + hh[1:-1, :-2]
               + hh[1:-1, 2:] - 4 * hh[1:-1, 1:-1]) / (cell * cell)
        col = col * (1.0 - 0.10 * np.clip(lap / 8.0, 0, 1))[..., None]  # creases (concave)
        if h0 is not None:
            dist = np.clip(np.abs(hw - h0[sl]) / 0.05, 0, 1)[..., None]
            col = col * (1.0 - 0.12 * dist) * (1.0 + dist * np.array([0.0, -0.01, -0.03]))
    a = np.clip(dh / 0.05, 0, 1)[..., None]
    floor = np.asarray(floor_rgb)
    col = a * col + (1 - a) * (floor[sl] if floor.ndim == 3 else floor)
    return np.clip(col, 0, 1)


def terrain_tile_colors(height: np.ndarray, base: np.ndarray, cell: float, rgb,
                        windows: list[tuple[slice, slice]], *, full_fraction: float = 0.5,
                        **kw) -> list[np.ndarray]:
    """Colours of several windows (e.g. the dirty display tiles), each equal to
    `terrain_colors(...)[window]`. When the windows cover more than `full_fraction` of the
    grid, the whole grid is coloured once and sliced (cheaper than per-window halos)."""
    if not windows:
        return []
    nx, ny = height.shape
    cells = sum(len(range(*w[0].indices(nx))) * len(range(*w[1].indices(ny))) for w in windows)
    if cells > full_fraction * nx * ny:
        col = terrain_colors(height, base, cell, rgb, **kw)
        return [col[w] for w in windows]
    return [terrain_colors_window(height, base, cell, rgb, w, **kw) for w in windows]


__all__ = ["fractal_noise", "terrain_colors", "terrain_colors_window", "terrain_tile_colors"]
