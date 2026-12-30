"""Procedural visual assets (trimesh only): quarry scenery, rocks, terrain and payload meshes.

Display only. Nothing here takes part in the volume ledger or the physics contact model,
except `rock_mesh`, whose convex hull is also used as the rigid rock collision shape.
"""
from __future__ import annotations

from functools import lru_cache

import numpy as np
import trimesh


def _colors(rgb: np.ndarray) -> np.ndarray:
    rgb = np.clip(rgb, 0, 1)
    return np.concatenate([(rgb * 255).astype(np.uint8),
                           np.full((len(rgb), 1), 255, np.uint8)], 1)


def grid_mesh(X: np.ndarray, Y: np.ndarray, Z: np.ndarray, rgb: np.ndarray,
              mask: np.ndarray | None = None) -> trimesh.Trimesh | None:
    """Triangulated height grid. With `mask`, only quads touching a masked-in vertex are kept
    and unreferenced vertices are dropped (less data to upload). None if nothing is left."""
    nx, ny = Z.shape
    v = np.stack([X, Y, Z], -1).reshape(-1, 3)
    col = rgb.reshape(-1, 3)
    i = np.arange(nx * ny).reshape(nx, ny)
    a, b, c, d = i[:-1, :-1], i[1:, :-1], i[1:, 1:], i[:-1, 1:]
    if mask is not None:
        q = mask[:-1, :-1] | mask[1:, :-1] | mask[1:, 1:] | mask[:-1, 1:]
        a, b, c, d = a[q], b[q], c[q], d[q]
    a, b, c, d = a.ravel(), b.ravel(), c.ravel(), d.ravel()
    if len(a) == 0:
        return None
    f = np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])
    if mask is not None:
        used = np.unique(f)
        remap = np.full(nx * ny, -1, np.int64)
        remap[used] = np.arange(len(used))
        v, col, f = v[used], col[used], remap[f]
    m = trimesh.Trimesh(v, f, process=False)
    m.visual.vertex_colors = _colors(col)
    return m


def vessel_load_mesh(vl, rgb: np.ndarray, lift: float = 0.02,
                     min_depth: float = 0.01) -> trimesh.Trimesh | None:
    """Closed display mesh of a `VesselLoad` (vessel frame). The cell-centre grid is extended by
    a ring of vertices on the inner wall faces (the vessel box, so no gap to the walls) with the
    edge-cell heights, and vertical skirts go from that ring down to the floor wherever the
    border quad is drawn. Below the rim the walls hide the skirts; above the rim they show the
    face of the heap instead of an open sheet. rgb: (nx, ny, 3) cell colours. Display only."""
    h = vl.hf
    (bx0, bx1), (by0, by1) = vl.box_x, vl.box_y
    xe = np.concatenate([[bx0], h.xs, [bx1]])
    ye = np.concatenate([[by0], h.ys, [by1]])
    Z = np.pad(h.height, 1, mode="edge") + lift
    col = np.pad(np.asarray(rgb, float), ((1, 1), (1, 1), (0, 0)), mode="edge").reshape(-1, 3)
    mask = np.pad(h.height - h.base, 1, mode="edge") > min_depth
    nx, ny = Z.shape
    X, Y = np.meshgrid(xe, ye, indexing="ij")
    i = np.arange(nx * ny).reshape(nx, ny)
    q = mask[:-1, :-1] | mask[1:, :-1] | mask[1:, 1:] | mask[:-1, 1:]
    if not q.any():
        return None
    a, b, c, d = i[:-1, :-1][q], i[1:, :-1][q], i[1:, 1:][q], i[:-1, 1:][q]
    faces = [np.stack([a, b, c], 1), np.stack([a, c, d], 1)]
    # perimeter counter-clockwise seen from above: (vertex k, vertex k+1, drawn border quad)
    ring = [(i[:-1, 0], i[1:, 0], q[:, 0]), (i[-1, :-1], i[-1, 1:], q[-1, :]),
            (i[1:, -1][::-1], i[:-1, -1][::-1], q[:, -1][::-1]),
            (i[0, 1:][::-1], i[0, :-1][::-1], q[0, :][::-1])]
    top = np.stack([X, Y, Z], -1).reshape(-1, 3)
    bot = top.copy()
    bot[:, 2] = vl.floor
    nv = nx * ny
    for p0, p1, keep in ring:
        p0, p1 = p0[keep], p1[keep]
        # outward normals: (top p0, bottom p0, bottom p1), (top p0, bottom p1, top p1)
        faces += [np.stack([p0, p0 + nv, p1 + nv], 1), np.stack([p0, p1 + nv, p1], 1)]
    f = np.concatenate(faces)
    v = np.concatenate([top, bot])
    colv = np.concatenate([col, col * 0.8])
    used = np.unique(f)
    remap = np.full(len(v), -1, np.int64)
    remap[used] = np.arange(len(used))
    m = trimesh.Trimesh(v[used], remap[f], process=False)
    m.visual.vertex_colors = _colors(colv[used])
    return m


class TerrainTiles:
    """Terrain display split into tiles of `tile` cells (one debug mesh per tile). Only tiles
    whose heights changed since they were last drawn are rebuilt, so the per-frame mesh upload
    to the renderer scales with the changed area, not with the whole grid. Neighbouring tiles
    share their edge vertices (no cracks). Display only."""

    def __init__(self, shape: tuple[int, int], tile: int = 32, eps: float = 1e-4) -> None:
        nx, ny = shape
        self.eps = eps
        self.tiles = [(slice(i0, min(i0 + tile, nx - 1) + 1), slice(j0, min(j0 + tile, ny - 1) + 1))
                      for i0 in range(0, nx - 1, tile) for j0 in range(0, ny - 1, tile)]
        self.last: np.ndarray | None = None

    def dirty(self, height: np.ndarray, beside: bool = False
              ) -> list[tuple[str, tuple[slice, slice]]]:
        """Keys and index slices of the tiles to redraw; remembers `height` as drawn. `beside`:
        also the tiles beside a changed cell, for colours that depend on the neighbours."""
        if self.last is None:
            out = list(enumerate(self.tiles))
            self.last = height.copy()
        else:
            ch = np.abs(height - self.last) > self.eps
            if beside:
                ch = _spread(ch)
            out = [(k, sl) for k, sl in enumerate(self.tiles) if ch[sl].any()]
            for _, sl in out:  # tiles below eps keep their reference (no silent drift)
                self.last[sl] = height[sl]
        return [(f"terrain_{k}", sl) for k, sl in out]


def terrain_tile_arrays(t, sl: tuple[slice, slice], z_offset: float = 0.02,
                        min_depth: float = 0.005):
    """X, Y, Z (height + z_offset) and the material mask (height - base > min_depth) of one
    display tile: the same values as slicing whole-grid arrays, without building them. Ground
    that can be dug is always drawn, in place of the floor of the scenery (`floor_hole`) and at
    its height while it is not dug."""
    X, Y = np.meshgrid(t.xs[sl[0]], t.ys[sl[1]], indexing="ij")
    h = t.height[sl]
    Z, mask = h + z_offset, (h - t.base[sl]) > min_depth
    if t.diggable is not None:
        i0, i1, j0, j1 = _dig_cells(t)
        i, j = (np.arange(t.height.shape[k])[sl[k]] for k in (0, 1))
        rim = np.ix_((i >= i0 - 1) & (i <= i1 + 1), (j >= j0 - 1) & (j <= j1 + 1))
        Z[rim] = np.where(np.abs(h[rim] - t.ground_level) < 1e-9, t.ground_level + FLOOR_Z, Z[rim])
        mask = mask | t.diggable[sl]
    return X, Y, Z, mask


def _spread(a: np.ndarray) -> np.ndarray:
    """The largest value of each cell and its four neighbours."""
    p = np.pad(a, 1, mode="edge")
    return np.maximum.reduce([a, p[:-2, 1:-1], p[2:, 1:-1], p[1:-1, :-2], p[1:-1, 2:]])


def _dig_cells(t) -> tuple[int, int, int, int]:
    """First and last cell along x and y of the ground that can be dug."""
    i, j = np.flatnonzero(t.diggable.any(1)), np.flatnonzero(t.diggable.any(0))
    return int(i[0]), int(i[-1]), int(j[0]), int(j[-1])


def floor_hole(t) -> tuple[float, float, float, float] | None:
    """x0, x1, y0, y1 of the floor that the tiles of the terrain replace, None if no ground can be
    dug: the rectangle of `HeightfieldTerrain.open_ground` with the cell around it."""
    if t.diggable is None:
        return None
    i0, i1, j0, j1 = _dig_cells(t)
    return float(t.xs[i0 - 1]), float(t.xs[i1 + 1]), float(t.ys[j0 - 1]), float(t.ys[j1 + 1])


# ---------------------------------------------------------------- floors
FLOOR_Z = -0.005  # m, of the drawn floor


def _on_grid(xs: np.ndarray, ys: np.ndarray, F: np.ndarray, x: np.ndarray,
             y: np.ndarray) -> np.ndarray:
    """`F` (nx, ny, 3) on the regular grid xs, ys, linear between its points, at all x and y."""
    def at(g, v):
        u = np.clip((v - g[0]) / (g[1] - g[0]), 0.0, len(g) - 1.0)
        i = np.minimum(u.astype(int), len(g) - 2)
        return i, u - i
    (i, u), (j, w) = at(xs, x), at(ys, y)
    u, w = u[:, None, None], w[None, :, None]
    return (F[np.ix_(i, j)] * (1 - u) + F[np.ix_(i + 1, j)] * u) * (1 - w) \
        + (F[np.ix_(i, j + 1)] * (1 - u) + F[np.ix_(i + 1, j + 1)] * u) * w


def _floor_mesh(xs, ys, col, inside, hole) -> trimesh.Trimesh:
    """Flat floor on the grid xs, ys with the colours `col`; `inside(X, Y)`: the part that is
    drawn, None: all. `hole`: a rectangle (x0, x1, y0, y1) left out."""
    def part(x, y, c):
        X, Y = np.meshgrid(x, y, indexing="ij")
        return grid_mesh(X, Y, np.full(X.shape, FLOOR_Z), c,
                         None if inside is None else inside(X, Y))
    if hole is None:
        return part(xs, ys, col)
    x0, x1, y0, y1 = hole
    out = []
    for (a, b), (c, d) in (((-np.inf, x0), (-np.inf, np.inf)), ((x1, np.inf), (-np.inf, np.inf)),
                           ((x0, x1), (-np.inf, y0)), ((x0, x1), (y1, np.inf))):
        a, b, c, d = max(a, xs[0]), min(b, xs[-1]), max(c, ys[0]), min(d, ys[-1])
        if a < b and c < d:
            x = np.concatenate([[a], xs[(xs > a) & (xs < b)], [b]])
            y = np.concatenate([[c], ys[(ys > c) & (ys < d)], [d]])
            out.append(part(x, y, _on_grid(xs, ys, col, x, y)))
    return trimesh.util.concatenate([m for m in out if m is not None])


def checker_floor(hole, half: float = 60.0, square: float = 0.5) -> trimesh.Trimesh:
    """Flat checkered ground around the rectangle `hole` (x0, x1, y0, y1), at least `half` m to
    each side, like the ground plane of Genesis."""
    def lines(a, b):
        n = np.arange(np.floor((a - half) / square), np.ceil((b + half) / square) + 1) * square
        return np.unique(np.concatenate([n, [a, b]]))
    x0, x1, y0, y1 = hole
    xs, ys = lines(x0, x1), lines(y0, y1)
    X, Y = np.meshgrid(0.5 * (xs[1:] + xs[:-1]), 0.5 * (ys[1:] + ys[:-1]), indexing="ij")
    i, j = np.nonzero(~((X > x0) & (X < x1) & (Y > y0) & (Y < y1)))
    odd = (np.floor(X[i, j] / square) + np.floor(Y[i, j] / square)) % 2 > 0
    # four vertices per square: its colour does not run into the next one
    v = np.stack([np.stack([xs[i + a], ys[j + b], np.full(len(i), FLOOR_Z)], 1)
                  for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))], 1).reshape(-1, 3)
    k = 4 * np.arange(len(i))[:, None]
    f = np.concatenate([k + [0, 1, 2], k + [0, 2, 3]])
    m = trimesh.Trimesh(v, f, process=False)
    col = np.where(odd[:, None], (0.20, 0.30, 0.40), (0.10, 0.20, 0.30))
    m.visual.vertex_colors = _colors(np.repeat(col, 4, 0))
    return m


def floor_colors(field: str, center, seed: int, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """(len(x), len(y), 3) colours of the floor of `field_scenery` at all x and y."""
    floor = {"pit": _quarry_floor_grid, "river": _river_floor_grid}[field]
    return _on_grid(*floor(center=center, seed=seed + 1), x, y)


# ---------------------------------------------------------------- quarry scenery
def quarry_pit_field(center=(8.0, 0.0), floor_radius=38.0, extent=170.0, res=1.5, seed=0):
    """Heights of the terraced open-pit walls on a regular grid: xs, ys, Z, plus the per-cell
    radius (outline-normalised), face parameter and noise used for colouring. The same field is
    drawn (`quarry_pit`) and used as the static collision heightfield of the fleet demo."""
    rng = np.random.default_rng(seed)
    xs = np.arange(-extent, extent + res, res) + center[0]
    ys = np.arange(-extent, extent + res, res) + center[1]
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    ang = np.arctan2(Y - center[1], X - center[0])
    # irregular pit outline
    wob = 1 + 0.12 * np.sin(3 * ang + 0.7) + 0.06 * np.sin(7 * ang + 2.1)
    r = np.hypot(X - center[0], Y - center[1]) / wob
    bench_w, bench_h, face = 10.0, 7.0, 3.5  # m bench width, bench height, face width
    k = np.clip((r - floor_radius) / bench_w, 0, None)
    level = np.floor(k)
    frac = k - level
    face_t = np.clip((frac * bench_w) / face, 0, 1)  # steep face at the start of each bench
    Z = (level + face_t) * bench_h
    Z = np.minimum(Z, 6 * bench_h)
    noise = rng.normal(0, 1, X.shape)
    noise = (noise + np.roll(noise, 1, 0) + np.roll(noise, 1, 1) + np.roll(noise, -1, 0)) / 4
    Z = np.where(r > floor_radius, Z + 0.35 * noise * (Z > 0.5), Z)
    return xs, ys, Z, r, face_t, noise


def quarry_floor_radius(center, floor_radius, x, y) -> float:
    """Distance from `center` to the toe of the pit wall in the direction of (x, y)."""
    ang = np.arctan2(y - center[1], x - center[0])
    return floor_radius * (1 + 0.12 * np.sin(3 * ang + 0.7) + 0.06 * np.sin(7 * ang + 2.1))


def quarry_pit(center=(8.0, 0.0), floor_radius=38.0, extent=170.0, res=1.5,
               seed=0) -> trimesh.Trimesh:
    """Terraced open-pit walls (benches) around a flat working floor (display mesh)."""
    xs, ys, Z, r, face_t, noise = quarry_pit_field(center, floor_radius, extent, res, seed)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    # strata colours: benches tan, faces grey, oxidised bands
    tan = np.array([0.66, 0.60, 0.50])
    grey = np.array([0.52, 0.50, 0.48])
    rust = np.array([0.60, 0.45, 0.33])
    is_face = (face_t < 1) & (face_t > 0)
    band = (np.sin(Z * 0.9) > 0.6)[..., None]
    col = np.where(is_face[..., None], grey, tan)
    col = np.where(band & is_face[..., None], rust, col)
    col = col * (0.9 + 0.1 * noise[..., None])
    mask = r > floor_radius - 2
    return grid_mesh(X, Y, Z, col, mask)


def quarry_floor(center=(8.0, 0.0), radius=45.0, res=1.0, seed=1, hole=None) -> trimesh.Trimesh:
    """Gravel working floor, visual only. `hole`: a rectangle (x0, x1, y0, y1) left out."""
    return _floor_mesh(*_quarry_floor_grid(center, radius, res, seed), None, hole)


def _quarry_floor_grid(center=(8.0, 0.0), radius=45.0, res=1.0, seed=1):
    """xs, ys and colours of `quarry_floor`."""
    rng = np.random.default_rng(seed)
    xs = np.arange(-radius, radius + res, res) + center[0]
    ys = np.arange(-radius, radius + res, res) + center[1]
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    n = rng.normal(0, 1, X.shape)
    base = np.array([0.60, 0.57, 0.52])
    tracks = 0.07 * np.sin(Y * 0.8) * (np.abs(X - center[0]) < 25)
    return xs, ys, base[None, None] * (0.92 + 0.05 * n[..., None] - tracks[..., None])


def stockpile(center, radius, height, color, seed) -> trimesh.Trimesh:
    rng = np.random.default_rng(seed)
    res = radius / 20
    xs = np.arange(-radius, radius + res, res)
    X, Y = np.meshgrid(xs, xs, indexing="ij")
    r = np.hypot(X, Y)
    Z = np.clip(height * (1 - r / radius), 0, None) + 0.08 * rng.normal(0, 1, X.shape) * (r < radius)
    Z = np.maximum(Z, 0)
    col = np.asarray(color)[None, None] * (0.85 + 0.15 * rng.random(X.shape)[..., None])
    return grid_mesh(X + center[0], Y + center[1], Z, col, r < radius * 1.05)


def crusher_plant() -> trimesh.Trimesh:
    """Simplified hopper + conveyor + frame, placed at the side of the floor. Visual only."""
    parts = []

    def box(ext, pos, color, rot=None):
        b = trimesh.creation.box(extents=ext)
        if rot is not None:
            b.apply_transform(rot)
        b.apply_translation(pos)
        b.visual.vertex_colors = _colors(np.tile(color, (len(b.vertices), 1)))
        parts.append(b)
    steel = np.array([0.85, 0.65, 0.15])
    dark = np.array([0.25, 0.25, 0.27])
    x0, y0 = 6.0, 22.0
    for dx in (-2.0, 2.0):
        for dy in (-2.0, 2.0):
            box((0.4, 0.4, 5.0), (x0 + dx, y0 + dy, 2.5), steel)
    box((5.0, 5.0, 0.4), (x0, y0, 5.2), steel)
    hopper = trimesh.creation.cone(radius=3.2, height=3.0, sections=4)
    hopper.apply_transform(trimesh.transformations.rotation_matrix(np.pi, (1, 0, 0)))
    hopper.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 4, (0, 0, 1)))
    hopper.apply_translation((x0, y0, 8.4))
    hopper.visual.vertex_colors = _colors(np.tile(dark, (len(hopper.vertices), 1)))
    parts.append(hopper)
    rot = trimesh.transformations.rotation_matrix(np.radians(-18), (1, 0, 0))
    box((1.4, 24.0, 0.3), (x0, y0 + 13.0, 5.0), dark, rot)
    for k in range(5):
        y = y0 + 4 + 4.5 * k
        h = 5.0 + (y - y0 - 13) * np.tan(np.radians(18))
        if h > 0.5:
            box((0.3, 0.3, h), (x0, y, h / 2), steel)
    return trimesh.util.concatenate(parts)


# belt conveyor with feed hopper of assets/models (coaria.robots.cad_models "cad_conveyor"):
# model-frame points of the belt (estimated from the mesh: hopper at x 0..3, head end at x 8.1)
CAD_CONVEYOR_TAIL = (3.0, -0.18, 3.05)
CAD_CONVEYOR_HEAD = (8.05, -0.18, 4.0)


@lru_cache(maxsize=4)
def _cad_mesh(name: str) -> trimesh.Trimesh:
    from coaria.robots.cad_models import cad_model, merged_mesh
    return merged_mesh(cad_model(name))


def cad_model_mesh(name: str, T: np.ndarray | None = None) -> trimesh.Trimesh:
    """Merged display mesh of a static assets/models machine at its zero pose, moved by T."""
    m = _cad_mesh(name).copy()
    if T is not None:
        m.apply_transform(T)
    return m


def cad_conveyor_pose(head, tail) -> np.ndarray:
    """Pose of the CAD conveyor whose belt head lands on `head`, turned toward tail -> head."""
    head, tail = np.asarray(head, float), np.asarray(tail, float)
    d = head[:2] - tail[:2]
    yaw = float(np.arctan2(d[1], d[0]))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    T = np.eye(4)
    T[:3, :3] = R
    hl = np.asarray(CAD_CONVEYOR_HEAD)
    T[:3, 3] = head - R @ hl
    T[2, 3] = 0.0  # stands on the ground
    return T


def cad_conveyor_points(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """World tail and head of the belt of a CAD conveyor at pose T."""
    return tuple((T @ np.array([*p, 1.0]))[:3] for p in (CAD_CONVEYOR_TAIL, CAD_CONVEYOR_HEAD))


def cad_plant() -> trimesh.Trimesh:
    """The CAD belt conveyor + hopper in place of `crusher_plant` (hopper at (6, 22), belt
    running away from the floor along +y). Visual only."""
    T = np.eye(4)
    T[:3, :3] = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
    T[:3, 3] = (6.0, 22.0 - 1.5, 0.0)
    return cad_model_mesh("cad_conveyor", T)


# ---------------------------------------------------------------- river-type gravel pit
RIVER_PIT_AXES = (64.0, 50.0)  # m, semi-axes (x, y) of the excavated working floor (toe)
RIVER_PLAIN_Z = 5.0  # m, flood plain above the working floor
_RIVER_SLOPE = 2.5  # horizontal run per m of rise of the excavated banks (gentle, unbenched)


def _river_toe_norm(X, Y, center):
    """Elliptic distance to the pit outline (1 at the toe of the bank), slightly irregular."""
    dx, dy = X - center[0], Y - center[1]
    ang = np.arctan2(dy, dx)
    wob = 1 + 0.06 * np.sin(2 * ang + 0.4) + 0.04 * np.sin(5 * ang + 1.3)
    return np.hypot(dx / RIVER_PIT_AXES[0], dy / RIVER_PIT_AXES[1]) / wob


def river_pit_field(center=(8.0, 0.0), extent=170.0, res=1.5, seed=0):
    """Heights of a former-river gravel pit on a regular grid (z = 0: working floor):
    an elliptic excavation in the flat flood plain (+5 m) with gentle sandy-gravel banks; along
    +y a levee (+3 m) and the river (water level +3 m, bed +1 m) with low wooded hills on the far
    side; on -x an older excavation flooded by ground water (pond). Returns xs, ys, Z and a dict of
    per-cell fields used for colouring and water. Same field for display and collision."""
    rng = np.random.default_rng(seed)
    xs = np.arange(-extent, extent + res, res) + center[0]
    ys = np.arange(-extent, extent + res, res) + center[1]
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    u, v = X - center[0], Y - center[1]
    noise = rng.normal(0, 1, X.shape)
    noise = (noise + np.roll(noise, 1, 0) + np.roll(noise, 1, 1) + np.roll(noise, -1, 0)) / 4
    # excavated basin: distance beyond the toe along the ellipse normal (approx.)
    t = _river_toe_norm(X, Y, center)
    d_out = (t - 1.0) * min(RIVER_PIT_AXES)  # m outside the toe (approx.)
    bank = np.clip(d_out / _RIVER_SLOPE, 0, RIVER_PLAIN_Z)
    plain = RIVER_PLAIN_Z + 0.25 * noise + 0.4 * np.sin(u / 23.0) * np.cos(v / 31.0)
    Z = np.where(bank < RIVER_PLAIN_Z, bank, plain)
    # levee along +y, then the river channel, then the far bank rising to hills
    river_c = 128.0 + 6.0 * np.sin(u / 40.0)
    dv = v - river_c
    levee = 3.0 * np.clip(1 - np.abs(dv + 22.0) / 6.0, 0, 1)
    Z = Z + np.where(t > 1.3, levee, 0)
    channel = np.abs(dv) < 16.0
    bed = 1.0 + 0.4 * (np.abs(dv) / 16.0) ** 2 + 0.15 * noise
    Z = np.where(channel, bed, Z)
    far = dv >= 16.0
    hills = RIVER_PLAIN_Z + np.clip(dv - 16.0, 0, None) * 0.35 \
        + 4.0 * np.sin(u / 17.0 + 1.0) * np.clip((dv - 16.0) / 20.0, 0, 1)
    Z = np.where(far, np.minimum(hills, 30.0), Z)
    # older excavation on -x, flooded (ground water at +1.5 m)
    pond_t = np.hypot((u + 112.0) / 26.0, (v + 30.0) / 20.0)
    pond = pond_t < 1.25
    Z = np.where(pond, np.minimum(Z, -0.5 + 6.0 * np.clip(pond_t - 0.9, 0, None) * 2.0), Z)
    water = np.where(channel, 3.0, np.where(pond, 1.5, -np.inf))
    info = {"t": t, "noise": noise, "dv": dv, "levee": levee, "far": far, "pond": pond,
            "water": water, "bank": (bank < RIVER_PLAIN_Z) & ~channel & ~far & ~pond,
            "bank_z": bank}
    return xs, ys, Z, info


def river_pit(center=(8.0, 0.0), extent=170.0, res=1.5, seed=0) -> trimesh.Trimesh:
    """Display mesh of `river_pit_field` without the working floor (banks, plain, levee, river
    bed, hills, pond): layered alluvium on the excavated banks, grass / bare ground on the plain."""
    xs, ys, Z, f = river_pit_field(center, extent, res, seed)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    n = f["noise"][..., None]
    sand = np.array([0.70, 0.62, 0.48])
    gravel = np.array([0.55, 0.54, 0.51])
    topsoil = np.array([0.42, 0.34, 0.25])
    grass = np.array([0.38, 0.46, 0.27])
    dry = np.array([0.56, 0.53, 0.38])
    wet = np.array([0.40, 0.40, 0.38])
    forest = np.array([0.22, 0.31, 0.19])
    road = np.array([0.62, 0.60, 0.56])
    # excavated banks: horizontal sand / gravel layers (fluvial bedding), topsoil at the top
    layer = (np.sin(Z * 2.6 + 0.8 * np.sin(X / 13.0)) > 0.1)[..., None]
    banks = np.where(layer, sand, gravel)
    banks = np.where((f["bank_z"] > RIVER_PLAIN_Z - 0.8)[..., None], topsoil, banks)
    plain_mix = np.clip(0.5 + 0.6 * f["noise"] + 0.3 * np.sin(X / 9.0) * np.cos(Y / 11.0), 0, 1)
    plain = grass * plain_mix[..., None] + dry * (1 - plain_mix[..., None])
    col = np.where(f["bank"][..., None], banks, plain)
    col = np.where((f["levee"] > 2.6)[..., None], road, col)  # gravel track on the levee crest
    col = np.where((Z < f["water"] + 0.4)[..., None], wet, col)  # river bed, pond shore
    col = np.where((f["far"] & (Z > RIVER_PLAIN_Z + 2.0))[..., None], forest, col)
    col = col * (0.9 + 0.1 * n)
    mask = f["t"] > 0.95
    return grid_mesh(X, Y, Z, col, mask)


def river_water(center=(8.0, 0.0), extent=170.0, res=1.5, seed=0) -> trimesh.Trimesh | None:
    """Flat water surfaces of the river and the flooded pond (display only)."""
    xs, ys, Z, f = river_pit_field(center, extent, res, seed)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    W = np.where(np.isfinite(f["water"]), f["water"], 0.0)
    wet = np.isfinite(f["water"]) & (Z < W)
    river = np.array([0.30, 0.40, 0.42])
    pondc = np.array([0.24, 0.36, 0.34])
    col = np.where(f["pond"][..., None], pondc, river) * (0.96 + 0.04 * f["noise"][..., None])
    return grid_mesh(X, Y, W, col, wet)


def river_floor(center=(8.0, 0.0), res=1.0, seed=1, hole=None) -> trimesh.Trimesh:
    """Working floor of rounded river gravel (grey, slightly bluish). `hole`: a rectangle (x0, x1,
    y0, y1) left out."""
    return _floor_mesh(*_river_floor_grid(center, res, seed),
                       lambda X, Y: _river_toe_norm(X, Y, center) < 1.04, hole)


def _river_floor_grid(center=(8.0, 0.0), res=1.0, seed=1):
    """xs, ys and colours of `river_floor`."""
    rng = np.random.default_rng(seed)
    hx, hy = RIVER_PIT_AXES[0] * 1.12, RIVER_PIT_AXES[1] * 1.12
    xs = np.arange(-hx, hx + res, res) + center[0]
    ys = np.arange(-hy, hy + res, res) + center[1]
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    n = rng.normal(0, 1, X.shape)
    base = np.array([0.57, 0.57, 0.56])
    damp = 0.08 * (np.sin(X / 7.0 + 1.0) * np.sin(Y / 5.0) > 0.7)  # damp patches
    tracks = 0.05 * np.sin(X * 0.7) * (np.abs(Y - center[1]) < 18)
    return xs, ys, base[None, None] * (0.93 + 0.05 * n[..., None] - damp[..., None]
                                       - tracks[..., None])


def trees(points: np.ndarray, seed: int = 0) -> trimesh.Trimesh | None:
    """Low-poly trees (trunk + one or two crown cones) at `points` (N,3), display only."""
    if len(points) == 0:
        return None
    rng = np.random.default_rng(seed)
    parts, cols = [], []
    for p in points:
        h = rng.uniform(6.0, 13.0)
        trunk = trimesh.creation.cylinder(radius=0.18 * h / 9, height=h * 0.35, sections=6)
        trunk.apply_translation((p[0], p[1], p[2] + h * 0.175))
        parts.append(trunk)
        cols.append(np.tile([0.30, 0.22, 0.15], (len(trunk.vertices), 1)))
        green = np.array([0.20, 0.33, 0.17]) * rng.uniform(0.85, 1.2)
        for k, (rr, hh, z0) in enumerate(((0.35, 0.55, 0.25), (0.25, 0.4, 0.55))):
            if k and rng.random() < 0.4:
                continue
            c = trimesh.creation.cone(radius=rr * h, height=hh * h, sections=7)
            c.apply_translation((p[0], p[1], p[2] + z0 * h))
            parts.append(c)
            cols.append(np.tile(green, (len(c.vertices), 1)))
    m = trimesh.util.concatenate(parts)
    m.visual.vertex_colors = _colors(np.concatenate(cols))
    return m


def river_trees(center=(8.0, 0.0), seed=0, n=90) -> trimesh.Trimesh | None:
    """Trees on the flood plain (clear of the pit), dense along the levee and the far bank."""
    xs, ys, Z, f = river_pit_field(center, seed=seed)
    rng = np.random.default_rng(seed + 7)
    res = xs[1] - xs[0]
    pts = []
    for _ in range(n * 20):
        i, j = rng.integers(2, len(xs) - 2), rng.integers(2, len(ys) - 2)
        t, dv = f["t"][i, j], f["dv"][i, j]
        near_water = (-34 < dv < -26) or (16 < dv < 40)
        ok = (t > 1.45 and not f["pond"][i, j] and np.isinf(f["water"][i, j])
              and (near_water or rng.random() < 0.12))
        if ok:
            pts.append((xs[i] + rng.uniform(-res, res) / 2, ys[j] + rng.uniform(-res, res) / 2,
                        Z[i, j] - 0.2))
        if len(pts) >= n:
            break
    return trees(np.asarray(pts), seed)


def screening_plant() -> trimesh.Trimesh:
    """Simplified wash and screening plant (inclined screen deck on a frame, sand washer,
    product conveyor), at the side of the floor like `crusher_plant`. Visual only."""
    parts = []

    def add(m, rgb):
        m.visual.vertex_colors = _colors(np.tile(rgb, (len(m.vertices), 1)))
        parts.append(m)
    steel = np.array([0.20, 0.45, 0.62])
    dark = np.array([0.25, 0.25, 0.27])
    x0, y0 = 6.0, 22.0
    for dx in (-2.5, 2.5):
        for dy in (-1.6, 1.6):
            add(_box_between((x0 + dx, y0 + dy, 0.0), (x0 + dx, y0 + dy, 4.2), 0.35, 0.35,
                             up=(1.0, 0.0, 0.0)), steel)
    tilt = trimesh.transformations.rotation_matrix(np.radians(-15), (0, 1, 0))
    deck = trimesh.creation.box(extents=(6.5, 3.4, 1.2))
    deck.apply_transform(tilt)
    deck.apply_translation((x0, y0, 5.0))
    add(deck, steel)
    for k in range(3):  # screen decks (dark slots on the side)
        sl = trimesh.creation.box(extents=(6.0, 3.5, 0.08))
        sl.apply_transform(tilt)
        sl.apply_translation((x0, y0, 4.7 + 0.35 * k))
        add(sl, dark)
    tank = trimesh.creation.cylinder(radius=1.6, height=2.4, sections=16)
    tank.apply_translation((x0 + 5.5, y0 - 1.0, 1.2))
    add(tank, steel * 0.9)
    parts.append(conveyor_mesh((x0 + 3.5, y0 + 1.0, 3.2), (x0 + 3.5, y0 + 15.0, 7.0)))
    return trimesh.util.concatenate(parts)


# ---------------------------------------------------------------- field selection
FIELDS = ("pit", "river")
# stockpile colours of the river field (sorted products): sand, pea gravel, washed cobbles
_RIVER_PILES = ((0.74, 0.64, 0.47), (0.58, 0.57, 0.54), (0.50, 0.50, 0.49))


def field_heights(field: str, center, seed: int = 0):
    """xs, ys, Z of the static ground around the working floor (for collision heightfields)."""
    if field == "pit":
        xs, ys, Z, *_ = quarry_pit_field(center=center, seed=seed)
    elif field == "river":
        xs, ys, Z, _ = river_pit_field(center=center, seed=seed)
    else:
        raise ValueError(f"unknown field {field!r}; one of {FIELDS}")
    return xs, ys, Z


def field_scenery(field: str, center, seed: int, piles, plant: bool | str = False,
                  hole=None) -> list:
    """Background display meshes of the field. `piles`: [((x, y), radius, height, rgb)] (world);
    the river field keeps their places and sizes but uses its own product colours.
    `plant`: the processing plant at the side of the floor (True: crusher / wash and screening
    of the field; "cad": the assets/models belt conveyor with hopper). `hole`: a rectangle
    (x0, x1, y0, y1) of the floor that is left out (`floor_hole`)."""
    if plant == "cad":
        return field_scenery(field, center, seed, piles, False, hole) + [cad_plant()]
    if field == "pit":
        out = [quarry_pit(center=center, seed=seed), quarry_floor(
            center=center, seed=seed + 1, hole=hole)]
        out += [stockpile(c, r, h, rgb, 2 + k) for k, (c, r, h, rgb) in enumerate(piles)]
        if plant:
            out.append(crusher_plant())
        return out
    if field == "river":
        out = [river_pit(center=center, seed=seed),
               river_floor(center=center, seed=seed + 1, hole=hole),
               river_water(center=center, seed=seed), river_trees(center=center, seed=seed)]
        out += [stockpile(c, r, h, _RIVER_PILES[k % len(_RIVER_PILES)], 2 + k)
                for k, (c, r, h, _rgb) in enumerate(piles)]
        if plant:
            out.append(screening_plant())
        return [m for m in out if m is not None]
    raise ValueError(f"unknown field {field!r}; one of {FIELDS}")


# ---------------------------------------------------------------- rocks
def rock_mesh(seed: int, radius: float = 1.0, subdivisions: int = 1) -> trimesh.Trimesh:
    """Low-poly convex rock (jittered icosphere hull), unit-ish size scaled by radius."""
    rng = np.random.default_rng(seed)
    s = trimesh.creation.icosphere(subdivisions=subdivisions, radius=1.0)
    v = s.vertices * rng.uniform(0.75, 1.15, (len(s.vertices), 1))
    v *= rng.uniform([0.8, 0.7, 0.55], [1.1, 1.0, 0.85])  # flattened, angular
    hull = trimesh.Trimesh(v * radius, process=True).convex_hull
    return hull


def clod_mesh(seed: int, radius: float = 1.0, subdivisions: int = 1) -> trimesh.Trimesh:
    """Low-poly rounded soil clod (convex): milder jitter and flattening than `rock_mesh`."""
    rng = np.random.default_rng(seed)
    s = trimesh.creation.icosphere(subdivisions=subdivisions, radius=1.0)
    v = s.vertices * rng.uniform(0.9, 1.08, (len(s.vertices), 1))
    v *= rng.uniform([0.9, 0.85, 0.75], [1.05, 1.0, 0.95])  # rounded, slightly flattened
    return trimesh.Trimesh(v * radius, process=True).convex_hull


def grain_mesh(shape: str, seed: int) -> trimesh.Trimesh:
    """Unit-radius convex mesh of a rigid pool grain (GrainSpec.shape)."""
    if shape == "clod":
        return clod_mesh(seed)
    if shape == "angular":
        return rock_mesh(seed)
    raise ValueError(f"unknown grain shape {shape!r}")


class RockInstancer:
    """Concatenates many rock instances into one mesh (for terrain surface / payload display)."""

    def __init__(self, n_shapes: int = 6, seed: int = 0) -> None:
        # 12-vertex shapes keep thousands of display instances cheap to upload and draw
        self.shapes = [rock_mesh(seed + k, subdivisions=0) for k in range(n_shapes)]

    def build(self, pos: np.ndarray, radius: np.ndarray, shape_id: np.ndarray,
              yaw: np.ndarray, rgb: np.ndarray, R: np.ndarray | None = None,
              origin: np.ndarray | None = None) -> trimesh.Trimesh | None:
        if len(pos) == 0:
            return None
        verts, faces, cols = [], [], []
        off = 0
        for k, shp in enumerate(self.shapes):
            sel = np.flatnonzero(shape_id == k)
            if len(sel) == 0:
                continue
            c, s_ = np.cos(yaw[sel]), np.sin(yaw[sel])
            v = shp.vertices[None]  # (1, V, 3)
            vx = v[..., 0] * c[:, None] - v[..., 1] * s_[:, None]
            vy = v[..., 0] * s_[:, None] + v[..., 1] * c[:, None]
            vv = np.stack([vx, vy, v[..., 2].repeat(len(sel), 0)], -1) * radius[sel, None, None]
            vv = vv + pos[sel, None, :]
            nV = shp.vertices.shape[0]
            verts.append(vv.reshape(-1, 3))
            faces.append((shp.faces[None] + (off + np.arange(len(sel)) * nV)[:, None, None])
                         .reshape(-1, 3))
            cols.append(np.repeat(rgb[sel], nV, axis=0))
            off += len(sel) * nV
        v = np.concatenate(verts)
        if R is not None:
            v = v @ R.T + origin
        m = trimesh.Trimesh(v, np.concatenate(faces), process=False)
        m.visual.vertex_colors = _colors(np.concatenate(cols))
        return m


# ---------------------------------------------------------------- payload
def heap_mesh(surf, rgb, color_amp: float = 0.08) -> trimesh.Trimesh | None:
    """Closed mesh of a payload heap (`coaria.rendering.payload_heap.HeapSurface`): rough top,
    bottom along the bucket, side walls in the side-plate planes and at the column ends."""
    if surf is None:
        return None
    top, bot = surf.top, surf.bottom
    nt, ny = top.shape[:2]
    v = np.concatenate([top.reshape(-1, 3), bot.reshape(-1, 3)])
    i = np.arange(nt * ny).reshape(nt, ny)
    j = i + nt * ny  # bottom

    def grid(g, flip):
        a, b, c, d = g[:-1, :-1], g[1:, :-1], g[1:, 1:], g[:-1, 1:]
        f = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3),
                            np.stack([a, c, d], -1).reshape(-1, 3)])
        return f[:, ::-1] if flip else f

    def strip(p, q, flip):  # quads between the vertex rows p (top) and q (bottom)
        f = np.concatenate([np.stack([p[:-1], q[:-1], q[1:]], -1),
                            np.stack([p[:-1], q[1:], p[1:]], -1)])
        return f[:, ::-1] if flip else f
    f = np.concatenate([grid(i, False), grid(j, True),
                        strip(i[:, 0], j[:, 0], False), strip(i[:, -1], j[:, -1], True),
                        strip(i[0], j[0], True), strip(i[-1], j[-1], False)])
    # surface shade: albedo noise, slightly lighter on the free top (loose material)
    shade = 0.9 + color_amp * np.clip(surf.noise, -2, 2)
    shade = shade * (0.95 + 0.05 * surf.free[:, None])
    col = np.asarray(rgb, float)[None, None] * shade[..., None]
    cols = np.concatenate([col.reshape(-1, 3), (col * 0.85).reshape(-1, 3)])
    m = trimesh.Trimesh(v, f, process=False)
    m.visual.vertex_colors = _colors(np.clip(cols, 0, 1))
    return m


# ---------------------------------------------------------------- conveyor (display only)
def _box_between(a: np.ndarray, b: np.ndarray, w: float, h: float, up=(0.0, 0.0, 1.0)):
    """Box with its long axis from a to b (width w across, height h)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    L = float(np.linalg.norm(d))
    x = d / L
    z = np.asarray(up, float) - np.dot(up, x) * x
    if np.linalg.norm(z) < 1e-6:
        z = np.array([1.0, 0.0, 0.0])
    z /= np.linalg.norm(z)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = (a + b) / 2
    return trimesh.creation.box(extents=(L, w, h), transform=T)


def conveyor_mesh(tail, head, width: float = 0.9, ground: float = 0.0) -> trimesh.Trimesh:
    """Inclined belt conveyor: belt, side stringers, idler frames, legs, head/tail pulleys and a
    feed hopper at the tail. Visual only (the material flow is computed by the simulator)."""
    tail, head = np.asarray(tail, float), np.asarray(head, float)
    d = head - tail
    u = d / np.linalg.norm(d)
    side = np.cross([0.0, 0.0, 1.0], u)
    side /= np.linalg.norm(side)
    parts, cols = [], []

    def add(m, rgb):
        parts.append(m)
        cols.append(np.tile(rgb, (len(m.vertices), 1)))
    belt_c, steel, dark = (0.12, 0.12, 0.12), (0.62, 0.58, 0.20), (0.30, 0.30, 0.32)
    add(_box_between(tail, head, width, 0.04), belt_c)
    for s in (-1, 1):
        off = s * (width / 2 + 0.08) * side
        add(_box_between(tail + off + [0, 0, 0.05], head + off + [0, 0, 0.05], 0.08, 0.22),
            steel)
    n_leg = max(2, int(np.linalg.norm(d[:2]) / 3.0))
    for k in range(1, n_leg + 1):
        p = tail + d * (k / (n_leg + 0.5))
        for s in (-1, 1):
            top = p + s * (width / 2 + 0.08) * side
            add(_box_between(np.array([top[0], top[1], ground]), top, 0.12, 0.12,
                             up=tuple(u)), steel)
    for c in (head, tail):
        cyl = trimesh.creation.cylinder(radius=0.25, height=width + 0.2, sections=16)
        R = np.eye(4)
        R[:3, :3] = np.column_stack([u, np.cross(side, u), side])
        R[:3, :3] = np.column_stack([np.cross(side, [0, 0, 1.0]), [0, 0, 1.0], side]) \
            if abs(np.dot(side, [0, 0, 1.0])) < 0.99 else np.eye(3)
        R[:3, 3] = c - [0, 0, 0.18]
        add(cyl.apply_transform(R), dark)
    # head chute and tail feed hopper
    add(_box_between(head + 0.3 * u + [0, 0, -0.3], head + 0.6 * u + [0, 0, -1.0], width + 0.3,
                     0.08, up=tuple(u)), steel)
    hop = trimesh.creation.cone(radius=1.3, height=1.4, sections=4)
    hop.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
    hop.apply_translation(tail + [0, 0, 1.3])
    add(hop, steel)
    m = trimesh.util.concatenate(parts)
    m.visual.vertex_colors = _colors(np.concatenate(cols))
    return m


def truck_mesh(spec) -> trimesh.Trimesh:
    """Display mesh of a dump truck spec in the truck frame: the assets/models truck or a
    dump-truck machine package's URDF."""
    from coaria.robots.dump_truck import TRUCKS
    if spec.name not in TRUCKS:
        raise ValueError(f"no display mesh for truck {spec.name!r} (cad_truck or a dump-truck "
                         "machine package)")
    return cad_model_mesh(spec.name)
