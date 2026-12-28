"""Local particle patch <-> T0 heightfield exchange (experimental, opt-in).

A *granular patch* is a fixed local box of the terrain whose material is simulated by a particle
solver (Genesis MPM / PBD in `coaria.backends.genesis_granular`) for a while, then handed
back to the T0 heightfield. This module holds the simulator-free part:

- `GranularPatchSpec`: region, particle size, preallocated particle budget, solver kind.
- `columns_to_particles`: T0 columns of the region -> lattice particle positions. Each column
  of bulk volume V gives N = floor(V / psize^3) particles and loses exactly N * psize^3; the
  remainder (< psize^3 per column) stays in T0. Coarse particles (psize = k cell, k >= 2):
  the same per k x k block of cells instead of per column.
- `particles_to_columns`: particle positions -> payload (inside the bucket), the cell below each
  particle (coarse particles: spread over their footprint), or `outside_volume` (outside the
  grid, non-finite, fell through the floor).
- `surface_proxy` / `display_height` / `OverlayTerrainView`: a heightfield built from the
  particles for display and (future) sensors. It is NOT the ledger: the visible bulk of settled
  particles is larger than their counted volume (one estimate: about +33 %, docs/granular_entities.md §4).
- `GranularPatch` protocol and `NullPatch` (T0, nothing moves).
- Hybrid "cut" scheme: `cut_to_particles` turns what the tool cut out of T0
  this tick into particles, `settle_mask` picks the particles that reached the T0 surface and go
  back into the column under them. T0 keeps the in-situ material; only cut material is particles.

Particle size vs. terrain cell (`lattice_ratio`): either psize = cell / m (m >= 1 integer: an
m x m lattice per cell, the original scheme) or psize = k cell (k >= 2 integer: one particle per
k x k block of cells, "coarse" particles, e.g. 0.2 / 0.3 m on a 0.1 m grid). Every function here
behaves exactly as before for psize <= cell.

Ledger rule: one particle is psize^3 of T0 loose bulk volume. While particles are active their
volume is in `terrain.dynamic_volume` (the caller adds / removes it with the values returned
here), so `ledger_errors` keeps holding exactly (floating point, rel 1e-9).

References: docs/references.md [1] [2] (particles only where the tool works; simplified).

Pure Python + NumPy. No simulator imports.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable

import numpy as np

from coaria.terrain.heightfield import polygon_area
from coaria.terrain.tool_plates import PLATE_THICKNESS

KINDS = ("t0", "mpm", "pbd")
PARTICLE_KINDS = ("mpm", "pbd")


def lattice_ratio(cell: float, psize: float, tol: float = 1e-6) -> tuple[int, int]:
    """(m, k) with psize = k cell / m: (m, 1) when the cell is m >= 1 particles wide (psize <=
    cell), (1, k) when a particle is k >= 2 cells wide. Raises ValueError for any other ratio
    (tolerance `tol` on cell / psize resp. psize / cell)."""
    if not (cell > 0 and psize > 0):
        raise ValueError("cell and psize must be > 0")
    r = cell / psize
    if r >= 1.0 - tol:
        m = round(r)
        if m >= 1 and abs(r - m) <= tol:
            return int(m), 1
    else:
        k = round(psize / cell)
        if k >= 2 and abs(psize / cell - k) <= tol:
            return 1, int(k)
    raise ValueError(f"terrain cell {cell} must be an integer multiple of psize {psize} "
                     f"(cell = m psize), or psize an integer multiple k >= 2 of the cell "
                     f"(psize = k cell)")


def _blocks(si: slice, sj: slice, k: int) -> tuple[np.ndarray, int, int]:
    """Block id (ni, nj) of each cell of the index ranges si x sj for k x k blocks aligned to
    the global grid (block (i // k, j // k)), numbered from the block of (si.start, sj.start);
    returns (bid, number of blocks along i, along j). Blocks at the range edges are partial."""
    a = np.arange(si.start, si.stop) // k - si.start // k
    b = np.arange(sj.start, sj.stop) // k - sj.start // k
    nbi = int(a[-1]) + 1 if len(a) else 0
    nbj = int(b[-1]) + 1 if len(b) else 0
    return a[:, None] * nbj + b[None, :], nbi, nbj


def _footprint(x: np.ndarray, y: np.ndarray, grid: Any, psize: float
               ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Cells under the psize x psize footprint centred on (x, y) (N,): indices I, J (N, n, n)
    and area-overlap weights W (N, n, n), clipped to the grid and renormalised so that each
    particle's weights sum to 1 (a particle whose footprint is wholly off the grid gets W = 0;
    callers pass on-grid centres). n = ceil(psize / cell) + 1. grid: x0, y0, cell, nx, ny."""
    c = grid.cell
    n = int(np.ceil(psize / c - 1e-9)) + 1
    off = np.arange(n)

    def axis(u: np.ndarray, u0: float, nu: int) -> tuple[np.ndarray, np.ndarray]:
        lo = u - psize / 2
        i = np.floor((lo - u0) / c).astype(np.int64)[:, None] + off  # (N, n)
        e0 = u0 + i * c
        w = np.clip(np.minimum(u[:, None] + psize / 2, e0 + c) - np.maximum(lo[:, None], e0),
                    0.0, c)
        w = np.where((i >= 0) & (i < nu), w, 0.0)
        s = w.sum(axis=1, keepdims=True)
        return np.clip(i, 0, nu - 1), np.divide(w, s, out=np.zeros_like(w), where=s > 0)
    i, wx = axis(np.asarray(x, np.float64), grid.x0, grid.nx)
    j, wy = axis(np.asarray(y, np.float64), grid.y0, grid.ny)
    I = np.broadcast_to(i[:, :, None], (len(i), n, n))
    J = np.broadcast_to(j[:, None, :], (len(j), n, n))
    return I, J, wx[:, :, None] * wy[:, None, :]


@dataclass(frozen=True, slots=True)
class GranularPatchSpec:
    """Local particle patch. Region (x0, y0, x1, y1) in world m, aligned to the terrain cells by
    `cells()`. z_lo / z_hi bound the particle domain (z_hi: ceiling the bucket must not pass
    while holding particles). psize: particle spacing (m, lattice sampler). budget: number of
    particles preallocated at build time (never grown at run time)."""
    kind: str = "t0"
    region: tuple[float, float, float, float] = (0.0, 0.0, 1.0, 1.0)
    z_lo: float = 0.0
    z_hi: float = 2.6
    psize: float = 0.05
    budget: int = 32768

    @property
    def particle_volume(self) -> float:
        return self.psize ** 3

    def validate(self, terrain: Any | None = None) -> None:
        if self.kind not in KINDS:
            raise ValueError(f"granular kind must be one of {KINDS}, got {self.kind!r}")
        if not self.psize > 0:
            raise ValueError("psize must be > 0")
        if self.budget <= 0:
            raise ValueError("particle budget must be > 0")
        x0, y0, x1, y1 = self.region
        if not (x1 > x0 and y1 > y0):
            raise ValueError(f"invalid region {self.region}")
        if not self.z_hi > self.z_lo:
            raise ValueError("z_hi must be > z_lo")
        if terrain is not None:
            lattice_ratio(terrain.cell, self.psize)
            gx1 = terrain.x0 + terrain.nx * terrain.cell
            gy1 = terrain.y0 + terrain.ny * terrain.cell
            eps = 1e-9
            if x0 < terrain.x0 - eps or y0 < terrain.y0 - eps or x1 > gx1 + eps or y1 > gy1 + eps:
                raise ValueError(f"region {self.region} is not inside the terrain grid "
                                 f"({terrain.x0}, {terrain.y0}, {gx1}, {gy1})")

    def cells(self, terrain: Any) -> tuple[slice, slice]:
        """Index slices of the terrain cells whose centres lie inside the region."""
        x0, y0, x1, y1 = self.region
        i0 = int(np.ceil((x0 - terrain.x0) / terrain.cell - 0.5 - 1e-9))
        i1 = int(np.floor((x1 - terrain.x0) / terrain.cell - 0.5 + 1e-9)) + 1
        j0 = int(np.ceil((y0 - terrain.y0) / terrain.cell - 0.5 - 1e-9))
        j1 = int(np.floor((y1 - terrain.y0) / terrain.cell - 0.5 + 1e-9)) + 1
        i0, j0 = max(i0, 0), max(j0, 0)
        i1, j1 = min(i1, terrain.nx), min(j1, terrain.ny)
        return slice(i0, max(i0, i1)), slice(j0, max(j0, j1))

    def outline(self, terrain: Any) -> tuple[float, float, float, float]:
        """The region widened or cut to the edges of its cells: no particle that
        `columns_to_particles` makes lies outside it."""
        si, sj = self.cells(terrain)
        c = terrain.cell
        return tuple(round(float(v), 9) for v in (
            terrain.x0 + si.start * c, terrain.y0 + sj.start * c,
            terrain.x0 + si.stop * c, terrain.y0 + sj.stop * c))

    def counts(self, terrain: Any) -> np.ndarray:
        """Particles per region column that `columns_to_particles` would create now, shape of
        the region cells. Coarse particles (psize = k cell, k >= 2): the count of each k x k
        block (aligned to the global grid, partial at the region edge) is stored at its first
        member cell (lowest i, then j), the other member cells hold 0; the sum is the total."""
        si, sj = self.cells(terrain)
        dh = np.maximum(terrain.height[si, sj] - terrain.base[si, sj], 0.0)
        v = dh * terrain.cell ** 2
        k = (lattice_ratio(terrain.cell, self.psize)[1]
             if self.psize > terrain.cell * (1 + 1e-9) else 1)
        if k == 1:
            # tiny relative guard so that an exact multiple of psize^3 is not lost to rounding
            return np.floor(v / self.particle_volume * (1 + 1e-12)).astype(np.int64)
        bid, nbi, nbj = _blocks(si, sj, k)
        vb = np.bincount(bid.ravel(), v.ravel(), minlength=nbi * nbj)
        return _anchor(bid, np.floor(vb / self.particle_volume * (1 + 1e-12)).astype(np.int64))

    def required(self, terrain: Any) -> int:
        return int(self.counts(terrain).sum())


@dataclass
class Conversion:
    """Result of `columns_to_particles`."""
    pos: np.ndarray  # (N, 3) float64 lattice positions, world m
    counts: np.ndarray  # (ni, nj) particles per region column
    volume: float  # m^3 moved out of T0 (= N * psize^3 exactly)
    remainder: float  # m^3 left in the region columns (< psize^3 per column)


def columns_to_particles(terrain: Any, spec: GranularPatchSpec,
                         z_offset: float = 0.0) -> Conversion:
    """Convert the region columns of `terrain` into lattice particle positions.

    Each column of bulk volume V gives N = floor(V / psize^3) particles stacked from `base`
    upward on an m x m lattice (m = cell / psize) inside the cell footprint; exactly N psize^3
    is removed from the column (height lowered by N psize^3 / cell^2). Coarse particles (psize
    = k cell, k >= 2): the same per k x k block of region cells (aligned to the global grid,
    partial at the region edge; see `GranularPatchSpec.counts`): N = floor(V_block / psize^3)
    particles stacked one per layer at the block centre (mean of its member cell centres) from
    the highest member base upward; exactly N psize^3 is taken out of the member cells in
    proportion to their volume (remainder < psize^3 per block). Raises ValueError, without
    touching the terrain, if the total exceeds the budget (no silent truncation). Bumps
    `revision`. The caller adds `volume` to `terrain.dynamic_volume` when the particles become
    active."""
    spec.validate(terrain)
    si, sj = spec.cells(terrain)
    counts = spec.counts(terrain)
    n = int(counts.sum())
    if n > spec.budget:
        raise ValueError(f"region holds {n} particles ({n * spec.particle_volume:.3f} m^3) but "
                         f"the budget is {spec.budget} ({spec.budget * spec.particle_volume:.3f} "
                         f"m^3); shrink the region or raise the budget")
    c, p = terrain.cell, spec.psize
    m, kb = lattice_ratio(c, p)
    if kb > 1:
        return _blocks_to_particles(terrain, spec, si, sj, kb, n, z_offset)
    per_layer = m * m
    pos = np.empty((n, 3), np.float64)
    if n:
        ii, jj = np.nonzero(counts)
        cnt = counts[ii, jj]
        col = np.repeat(np.arange(len(cnt)), cnt)  # column of each particle
        start = np.concatenate([[0], np.cumsum(cnt)[:-1]])
        k = np.arange(n) - start[col]  # rank inside its column
        layer, slot = k // per_layer, k % per_layer
        gi = ii[col] + si.start
        gj = jj[col] + sj.start
        pos[:, 0] = terrain.x0 + gi * c + ((slot % m) + 0.5) * p
        pos[:, 1] = terrain.y0 + gj * c + ((slot // m) + 0.5) * p
        pos[:, 2] = terrain.base[gi, gj] + (layer + 0.5) * p + z_offset
    moved = counts * spec.particle_volume
    terrain.height[si, sj] -= moved / (c * c)
    # never below base by rounding (the column held at least N psize^3)
    terrain.height[si, sj] = np.maximum(terrain.height[si, sj], terrain.base[si, sj])
    terrain.revision += 1
    rem = float(np.sum(terrain.height[si, sj] - terrain.base[si, sj])) * c * c
    return Conversion(pos, counts, n * spec.particle_volume, rem)


def _blocks_to_particles(terrain: Any, spec: GranularPatchSpec, si: slice, sj: slice, k: int,
                         n: int, z_offset: float) -> Conversion:
    """`columns_to_particles` for psize = k cell (k >= 2), see there."""
    c, p, vp = terrain.cell, spec.psize, spec.particle_volume
    h, base = terrain.height[si, sj], terrain.base[si, sj]
    dh = np.maximum(h - base, 0.0)
    bid, nbi, nbj = _blocks(si, sj, k)
    nb_all = nbi * nbj
    ids = bid.ravel()
    vb = np.bincount(ids, (dh * c * c).ravel(), minlength=nb_all)
    nb = np.floor(vb / vp * (1 + 1e-12)).astype(np.int64)
    members = np.bincount(ids, minlength=nb_all)
    xc = terrain.x0 + (np.arange(si.start, si.stop) + 0.5) * c
    yc = terrain.y0 + (np.arange(sj.start, sj.stop) + 0.5) * c
    X, Y = np.meshgrid(xc, yc, indexing="ij")
    bx = np.bincount(ids, X.ravel(), minlength=nb_all) / np.maximum(members, 1)
    by = np.bincount(ids, Y.ravel(), minlength=nb_all) / np.maximum(members, 1)
    bz = np.full(nb_all, -np.inf)
    np.maximum.at(bz, ids, base.ravel())
    pos = np.empty((n, 3), np.float64)
    if n:
        blk = np.repeat(np.arange(nb_all), nb)
        start = np.concatenate([[0], np.cumsum(nb)[:-1]])
        layer = np.arange(n) - start[blk]
        pos[:, 0] = bx[blk]
        pos[:, 1] = by[blk]
        pos[:, 2] = bz[blk] + (layer + 0.5) * p + z_offset
    frac = np.divide(nb * vp, vb, out=np.zeros(nb_all), where=vb > 0)
    terrain.height[si, sj] -= dh * frac[bid]
    terrain.height[si, sj] = np.maximum(terrain.height[si, sj], base)
    terrain.revision += 1
    rem = float(np.sum(terrain.height[si, sj] - terrain.base[si, sj])) * c * c
    return Conversion(pos, _anchor(bid, nb), n * vp, rem)


def _anchor(bid: np.ndarray, nb: np.ndarray) -> np.ndarray:
    """Per-block counts stored at each block's first member cell (`GranularPatchSpec.counts`)."""
    out = np.zeros(bid.shape, np.int64)
    _, first = np.unique(bid.ravel(), return_index=True)
    out.ravel()[first] = nb
    return out


@dataclass
class Release:
    """Result of `particles_to_columns` (m^3 and counts)."""
    to_payload: float = 0.0
    to_ground: float = 0.0
    to_outside: float = 0.0
    n_payload: int = 0
    n_ground: int = 0
    n_outside: int = 0  # outside the grid, non-finite or below the floor

    @property
    def volume(self) -> float:
        return self.to_payload + self.to_ground + self.to_outside

    @property
    def count(self) -> int:
        return self.n_payload + self.n_ground + self.n_outside


def particles_to_columns(terrain: Any, pos: np.ndarray, psize: float,
                         in_bucket: np.ndarray | None = None,
                         floor_tol: float | None = None) -> Release:
    """Hand active particles back to T0: in-bucket ones to `payload_volume`, the others to the
    cell under each particle (count * psize^3 / cell^2 added to its height); particles outside
    the grid, non-finite, or more than `floor_tol` below the base go to `outside_volume`
    (counted, never dropped silently). Coarse particles (psize > cell): psize^3 is spread over
    the cells under the particle's psize x psize footprint (area-overlap weights, clipped to the
    grid and renormalised, so the total stays exact) instead of one cell (+0.8 m on one 0.1 m
    cell for a 0.2 m particle). floor_tol default: min(2 psize, 0.2) m (= 2 psize up to psize
    0.1; capped so a coarse particle that sank 0.4-0.6 m below the base is not taken for
    ground). Bumps `revision`. The caller removes `Release.volume` from
    `terrain.dynamic_volume`."""
    pos = np.asarray(pos, np.float64).reshape(-1, 3)
    vp = psize ** 3
    tol = min(2.0 * psize, 0.2) if floor_tol is None else floor_tol
    fin = np.isfinite(pos).all(axis=1)
    inb = np.zeros(len(pos), bool) if in_bucket is None else np.asarray(in_bucket, bool) & fin
    q = np.where(fin[:, None], pos, 0.0)
    i = np.floor((q[:, 0] - terrain.x0) / terrain.cell).astype(np.int64)
    j = np.floor((q[:, 1] - terrain.y0) / terrain.cell).astype(np.int64)
    on_grid = fin & (i >= 0) & (i < terrain.nx) & (j >= 0) & (j < terrain.ny)
    below = np.zeros(len(pos), bool)
    below[on_grid] = q[on_grid, 2] < terrain.base[i[on_grid], j[on_grid]] - tol
    ground = on_grid & ~below & ~inb
    outside = ~inb & ~ground
    out = Release(n_payload=int(inb.sum()), n_ground=int(ground.sum()),
                  n_outside=int(outside.sum()))
    out.to_payload = out.n_payload * vp
    out.to_ground = out.n_ground * vp
    out.to_outside = out.n_outside * vp
    if out.n_ground:
        add = np.zeros_like(terrain.height)
        if psize > terrain.cell * (1 + 1e-9):
            I, J, W = _footprint(q[ground, 0], q[ground, 1], terrain, psize)
            np.add.at(add, (I.ravel(), J.ravel()), W.ravel() * (vp / terrain.cell ** 2))
        else:
            np.add.at(add, (i[ground], j[ground]), vp / (terrain.cell * terrain.cell))
        terrain.height += add
    terrain.payload_volume += out.to_payload
    terrain.outside_volume += out.to_outside
    terrain.revision += 1
    return out


def cut_to_particles(terrain: Any, i0: int, j0: int, removed: np.ndarray, bottom: np.ndarray,
                     psize: float, max_count: int, phase: int = 0) -> np.ndarray:
    """Lattice positions for material the tool has just cut out of T0 (hybrid "cut" scheme).

    removed[a, b]: height (m) taken this tick from cell (i0 + a, j0 + b); bottom[a, b]: the new
    T0 height there (the slab lay between bottom and bottom + removed). Returns N particle
    positions, N = min(floor(sum(removed) cell^2 / psize^3), max_count), spread over the cells
    in proportion to their removed volume (largest remainder) and stacked from the slab bottom
    upward on the m x m lattice of each cell (m = cell / psize). `phase` rotates the first
    lattice slot, so slabs cut on consecutive ticks do not start on the same spot. Coarse
    particles (psize = k cell, k >= 2): N is spread over the k x k blocks of the global grid
    (largest remainder by the block's removed volume); a block's particles stand one per layer
    at the centre of its cut cells, from their mean slab bottom upward (`phase` unused).
    Positions only: the caller takes exactly N psize^3 out of the cut (the rest stays with
    T0)."""
    vp = psize ** 3
    removed = np.maximum(np.asarray(removed, np.float64), 0.0)
    vol = removed * terrain.cell ** 2
    total = float(vol.sum())
    n = int(min(np.floor(total / vp * (1 + 1e-12)), max(int(max_count), 0)))
    if n <= 0:
        return np.empty((0, 3))
    if psize > terrain.cell * (1 + 1e-9):
        kb = lattice_ratio(terrain.cell, psize)[1]
        return _cut_blocks(terrain, i0, j0, vol, np.asarray(bottom, np.float64), psize, kb, n)
    cnt = _largest_remainder(vol.ravel(), n).reshape(vol.shape)
    m = round(terrain.cell / psize)
    per_layer = m * m
    ii, jj = np.nonzero(cnt)
    c = cnt[ii, jj]
    col = np.repeat(np.arange(len(c)), c)
    start = np.concatenate([[0], np.cumsum(c)[:-1]])
    k = np.arange(n) - start[col] + int(phase)
    layer, slot = (k - int(phase)) // per_layer, k % per_layer
    gi, gj = ii[col] + i0, jj[col] + j0
    pos = np.empty((n, 3))
    pos[:, 0] = terrain.x0 + gi * terrain.cell + ((slot % m) + 0.5) * psize
    pos[:, 1] = terrain.y0 + gj * terrain.cell + ((slot // m) + 0.5) * psize
    pos[:, 2] = np.asarray(bottom, np.float64)[ii[col], jj[col]] + (layer + 0.5) * psize
    return pos


def _largest_remainder(vol: np.ndarray, n: int) -> np.ndarray:
    """n split over the entries of `vol` (>= 0, sum > 0) in proportion (largest remainder)."""
    want = vol / float(vol.sum()) * n
    cnt = np.floor(want).astype(np.int64)
    short = n - int(cnt.sum())
    if short > 0:
        cnt[np.argsort(-(want - cnt), kind="stable")[:short]] += 1
    return cnt


def _cut_blocks(terrain: Any, i0: int, j0: int, vol: np.ndarray, bottom: np.ndarray,
                psize: float, k: int, n: int) -> np.ndarray:
    """`cut_to_particles` for psize = k cell (k >= 2), see there."""
    na, nb_ = vol.shape
    bid, nbi, nbj = _blocks(slice(i0, i0 + na), slice(j0, j0 + nb_), k)
    ids = bid.ravel()
    nbl = nbi * nbj
    cnt = _largest_remainder(np.bincount(ids, vol.ravel(), minlength=nbl), n)
    cut = (vol > 0).ravel().astype(np.float64)
    c = terrain.cell
    X, Y = np.meshgrid(terrain.x0 + (np.arange(i0, i0 + na) + 0.5) * c,
                       terrain.y0 + (np.arange(j0, j0 + nb_) + 0.5) * c, indexing="ij")
    nc = np.maximum(np.bincount(ids, cut, minlength=nbl), 1.0)
    bx = np.bincount(ids, cut * X.ravel(), minlength=nbl) / nc
    by = np.bincount(ids, cut * Y.ravel(), minlength=nbl) / nc
    bz = np.bincount(ids, cut * bottom.ravel(), minlength=nbl) / nc
    blk = np.repeat(np.arange(nbl), cnt)
    start = np.concatenate([[0], np.cumsum(cnt)[:-1]])
    layer = np.arange(n) - start[blk]
    return np.column_stack([bx[blk], by[blk], bz[blk] + (layer + 0.5) * psize])


def bucket_fill_lattice(geom: Any, psize: float, margin: float | None = None) -> np.ndarray:
    """Lattice points (M, 3, bucket frame) inside the bucket interior, deepest first.

    Interior: the outline of the collision plates (`plate_profile_xz`: `plate_outline_xz`,
    else the visible shell, else `profile_xz`), shrunk by `margin` from every edge and from the
    side walls. Default: the plate thickness + psize / 4, so every centre starts in the
    cavity, clear of the plate slabs (`coaria.terrain.tool_plates.PLATE_THICKNESS`; with
    psize / 2 alone the outer rows of 0.05 m particles started halfway through the plates and
    some were pushed out through the plates, 2026-12-18), and the 0.36 m cad_backhoe bucket
    still has 3 slots across for 0.1 m particles. Ordered by distance
    from the mouth line (edge -> lip), farthest first, then by z: filling the slots in order
    fills the bucket from the back wall towards the opening (hybrid "cut" scheme, spawn
    "bucket"). Pure geometry."""
    m = PLATE_THICKNESS + psize / 4 if margin is None else margin
    prof = np.asarray(getattr(geom, "plate_profile_xz", None) or geom.profile_xz, np.float64)
    lo, hi = prof.min(0), prof.max(0)
    def axis(a: float, b: float) -> np.ndarray:  # a, a + psize, ... <= b (rounding-safe)
        n = int(np.floor((b - a) / psize + 1e-9)) + 1 if b >= a - 1e-12 else 0
        return a + psize * np.arange(max(n, 0))
    xs = axis(lo[0] + m, hi[0] - m)
    zs = axis(lo[1] + m, hi[1] - m)
    half = geom.width / 2 - m
    ys = axis(-half, half)
    if len(xs) == 0 or len(zs) == 0 or len(ys) == 0:
        return np.empty((0, 3))
    X, Z = np.meshgrid(xs, zs, indexing="ij")
    xz = np.column_stack([X.ravel(), Z.ravel()])
    area2 = float(np.dot(prof[:, 0], np.roll(prof[:, 1], -1))
                  - np.dot(prof[:, 1], np.roll(prof[:, 0], -1)))
    sgn = 1.0 if area2 >= 0 else -1.0
    ok = np.ones(len(xz), bool)
    for k in range(len(prof)):
        a, b = prof[k], prof[(k + 1) % len(prof)]
        d = b - a
        ln = float(np.hypot(*d))
        if ln < 1e-12:
            continue
        n_in = sgn * np.array([-d[1], d[0]]) / ln
        ok &= (xz - a) @ n_in >= m - 1e-9
    xz = xz[ok]
    mouth = getattr(geom, "plate_mouth_xz", None) or (geom.edge_xz, geom.lip_xz)
    a, b = np.asarray(mouth[0], np.float64), np.asarray(mouth[1], np.float64)
    t = b - a
    nrm = np.array([t[1], -t[0]]) / max(float(np.hypot(*t)), 1e-12)
    depth = np.abs((xz - a) @ nrm)
    o = np.lexsort((xz[:, 1], -depth))
    xz = xz[o]
    pts = np.repeat(xz, len(ys), axis=0)
    yy = np.tile(ys, len(xz))
    return np.column_stack([pts[:, 0], yy, pts[:, 1]])


def settle_mask(pos: np.ndarray, terrain: Any, psize: float,
                held: np.ndarray | None = None, tol: float = 0.0) -> np.ndarray:
    """Particles to hand back to T0 now (hybrid "cut" scheme): not held by a tool, and either
    resting on or sunk into the heightfield (particle bottom z - psize/2 <= T0 height of its
    cell + tol; coarse particles, psize > cell: the highest T0 cell under their psize x psize
    footprint, so a particle resting on a slope or a ridge narrower than itself is caught), or
    lost (non-finite, off the grid). Genesis particles do not collide with T0,
    so a particle that reaches the T0 surface is merged into the column under it at once
    instead of falling through to the solver floor. `particles_to_columns` does the ledger:
    on-grid ones to their cell, lost ones to `outside_volume`."""
    pos = np.asarray(pos, np.float64).reshape(-1, 3)
    fin = np.isfinite(pos).all(axis=1)
    q = np.where(fin[:, None], pos, 0.0)
    i = np.floor((q[:, 0] - terrain.x0) / terrain.cell).astype(np.int64)
    j = np.floor((q[:, 1] - terrain.y0) / terrain.cell).astype(np.int64)
    on = fin & (i >= 0) & (i < terrain.nx) & (j >= 0) & (j < terrain.ny)
    touch = np.zeros(len(pos), bool)
    if psize > terrain.cell * (1 + 1e-9) and on.any():
        I, J, W = _footprint(q[on, 0], q[on, 1], terrain, psize)
        under = np.where(W > 0, terrain.height[I, J], -np.inf).reshape(len(I), -1).max(axis=1)
    else:
        under = terrain.height[i[on], j[on]]
    touch[on] = q[on, 2] - psize / 2 <= under + tol
    free = np.ones(len(pos), bool) if held is None else ~np.asarray(held, bool)
    return free & (touch | ~on)


def _shrunk_outline(geom: Any, m: float) -> np.ndarray:
    """`plate_profile_xz` (convex) moved in by m from every edge, CCW (half-plane clipping)."""
    prof = np.asarray(getattr(geom, "plate_profile_xz", None) or geom.profile_xz, np.float64)
    if polygon_area(prof) < 0:
        prof = prof[::-1]
    poly = prof.copy()
    for k in range(len(prof)):
        a, b = prof[k], prof[(k + 1) % len(prof)]
        d = b - a
        ln = float(np.hypot(*d))
        if ln < 1e-12 or len(poly) == 0:
            continue
        n_in = np.array([-d[1], d[0]]) / ln
        f = (poly - a) @ n_in - m
        out = []
        for i in range(len(poly)):
            j = (i + 1) % len(poly)
            if f[i] >= 0:
                out.append(poly[i])
            if f[i] * f[j] < 0:
                out.append(poly[i] + (poly[j] - poly[i]) * (f[i] / (f[i] - f[j])))
        poly = np.asarray(out).reshape(-1, 2)
    return poly


def clamp_into_plates(pb: np.ndarray, geom: Any, psize: float,
                      margin: float | None = None) -> np.ndarray:
    """Points (N, 3, bucket frame) moved into the interior of the collision plates: the
    `bucket_fill_lattice` interior (the plate outline and the side walls moved in by
    `margin`, default the plate thickness + psize / 4). Points inside stay; the others go to
    the nearest interior point (x-z) and |y| is clipped. `CutFeeder` (spawn "bucket") puts
    the particles past the lattice there instead of at the cut position: the T0 cut covers
    `profile_xz`, and on the backhoe buckets that hull reaches over the pin bosses, above
    the top plate, so particles spawned at the cut position started outside the drawn
    bucket and in front of its opening (cad_backhoe 0.1 m particles, 2026-12-19)."""
    m = PLATE_THICKNESS + psize / 4 if margin is None else margin
    pb = np.array(pb, np.float64).reshape(-1, 3)
    half = max(float(geom.width) / 2 - m, 0.0)
    pb[:, 1] = np.clip(pb[:, 1], -half, half)
    poly = _shrunk_outline(geom, m)
    if len(poly) == 0:
        return pb
    if len(poly) < 3:
        c = poly.mean(0)
        pb[:, 0], pb[:, 2] = c[0], c[1]
        return pb
    xz = pb[:, [0, 2]]
    best = np.full(len(xz), np.inf)
    near = xz.copy()
    inside = np.ones(len(xz), bool)
    for k in range(len(poly)):
        a, b = poly[k], poly[(k + 1) % len(poly)]
        d = b - a
        L2 = float(d @ d)
        if L2 < 1e-24:
            continue
        inside &= (xz - a) @ np.array([-d[1], d[0]]) >= 0.0
        t = np.clip((xz - a) @ d / L2, 0.0, 1.0)
        c = a + t[:, None] * d
        dist = np.hypot(*(xz - c).T)
        upd = dist < best
        best[upd], near[upd] = dist[upd], c[upd]
    out = ~inside
    pb[out, 0], pb[out, 2] = near[out, 0], near[out, 1]
    return pb


def plate_hold_volume(geom: Any) -> float:
    """Volume (m^3) the plate outline encloses: area of `plate_profile_xz` x width. The most
    `bucket_hold_mask` counts as held while its heap zone is off (the opening facing the pile,
    i.e. while digging). `CutFeeder` bounds the particles it spawns by it on geometries with a
    `plate_lip_xz` (the backhoe buckets; other tools keep the T0 capacity): with the T0 capacity
    alone (`profile_xz`, the hull over the pin bosses of the backhoe buckets) the held volume
    never reached the room while digging, the feeder kept spawning into a bucket already full
    and the overpacked payload burst out of the opening (cad_backhoe 0.1 m particles,
    2026-12-19)."""
    prof = np.asarray(getattr(geom, "plate_profile_xz", None) or geom.profile_xz, np.float64)
    return abs(polygon_area(prof)) * float(geom.width)


def bucket_hold_mask(pb: np.ndarray, geom: Any, tol: float, repose_deg: float,
                     up_b: np.ndarray, min_up: float = 0.3) -> np.ndarray:
    """Particles (N,3, bucket frame) the bucket holds: inside the extruded outline of the
    collision plates (`plate_profile_xz`; exact, no widening: the plates lie inside it, so a
    particle touching the outside of a plate has its centre outside and is not counted) OR
    heaped above the mouth.

    Mouth = the opening of the plate outline, `plate_mouth_xz` (edge_xz -> lip_xz, or
    edge_xz -> plate_lip_xz when the plates follow the inner outline; the same mouth the plates
    use, so no wedge between the plate outline and the heap). Heap zone (only when the mouth's outward normal has a world
    up component > `min_up`, i.e. the bucket is curled; never while the opening faces the pile):
    beyond the mouth line by at most heap_factor * min(s, L - s) * tan(repose) + tol, where s is
    the position along the mouth (a triangular ridge over the mouth, the T0 heap shape measured
    from the mouth line instead of the horizontal free surface: an approximation), with s in
    [-tol, L + tol] and |y| <= width / 2. `up_b`: world up expressed in the bucket frame.
    Pure geometry, no physics; used for the in-bucket ground truth and the release split."""
    pb = np.asarray(pb, np.float64).reshape(-1, 3)
    prof = np.asarray(getattr(geom, "plate_profile_xz", None) or geom.profile_xz, np.float64)
    xz = pb[:, [0, 2]]
    in_w = np.abs(pb[:, 1]) <= geom.width / 2
    inside = in_w.copy()
    area2 = float(np.dot(prof[:, 0], np.roll(prof[:, 1], -1)) - np.dot(prof[:, 1], np.roll(prof[:, 0], -1)))
    sgn = 1.0 if area2 >= 0 else -1.0  # inward normal side for CCW (+) / CW (-) polygons
    for k in range(len(prof)):
        a, b = prof[k], prof[(k + 1) % len(prof)]
        d = b - a
        ln = float(np.hypot(*d))
        if ln < 1e-12:
            continue
        n_in = sgn * np.array([-d[1], d[0]]) / ln
        inside &= (xz - a) @ n_in >= 0.0
    mouth = getattr(geom, "plate_mouth_xz", None) or (geom.edge_xz, geom.lip_xz)
    a, b = np.asarray(mouth[0], np.float64), np.asarray(mouth[1], np.float64)
    m = b - a
    L = float(np.hypot(*m))
    if L < 1e-9:
        return inside
    t_hat = m / L
    n_out = np.array([t_hat[1], -t_hat[0]])
    if np.dot(prof.mean(0) - a, n_out) > 0:
        n_out = -n_out
    up = np.asarray(up_b, np.float64)
    if n_out[0] * up[0] + n_out[1] * up[2] <= min_up:
        return inside
    s = (xz - a) @ t_hat
    dist = (xz - a) @ n_out
    sc = np.clip(s, 0.0, L)
    h = float(getattr(geom, "heap_factor", 1.0)) * np.minimum(sc, L - sc) \
        * np.tan(np.radians(repose_deg)) + tol
    heap = in_w & (s >= -tol) & (s <= L + tol) & (dist > 0) & (dist <= h)
    return inside | heap


def _splat_centres(q: np.ndarray, terrain: Any, psize: float) -> np.ndarray:
    """One copy of each particle (N, 3) per terrain cell whose centre lies under its psize x
    psize footprint, placed at that cell centre (same z). Off-grid cells are kept (the caller
    drops what is outside its region)."""
    c = terrain.cell
    n = int(np.ceil(psize / c)) + 2
    off = np.arange(n)
    i = np.floor((q[:, 0] - psize / 2 - terrain.x0) / c - 0.5).astype(np.int64)[:, None] + off
    j = np.floor((q[:, 1] - psize / 2 - terrain.y0) / c - 0.5).astype(np.int64)[:, None] + off
    xc = terrain.x0 + (i + 0.5) * c
    yc = terrain.y0 + (j + 0.5) * c
    # half-open [centre - psize / 2, centre + psize / 2): exactly k cells per axis for k cell
    ix = (xc >= q[:, :1] - psize / 2 - 1e-9) & (xc < q[:, :1] + psize / 2 - 1e-9)
    iy = (yc >= q[:, 1:2] - psize / 2 - 1e-9) & (yc < q[:, 1:2] + psize / 2 - 1e-9)
    m = ix[:, :, None] & iy[:, None, :]
    X = np.broadcast_to(xc[:, :, None], m.shape)[m]
    Y = np.broadcast_to(yc[:, None, :], m.shape)[m]
    Z = np.broadcast_to(q[:, 2, None, None], m.shape)[m]
    return np.column_stack([X, Y, Z])


def surface_proxy(pos: np.ndarray, terrain: Any, spec: GranularPatchSpec,
                  smooth: int = 1, gap: float | None = None) -> np.ndarray:
    """Display / sensor heights of the region cells from particle positions: per cell the top of
    the ground-connected particle stack + psize / 2, never below the T0 height of that cell;
    cells without such particles keep the T0 height. A stack is ground-connected when its lowest
    particle is within `gap` of the cell's T0 height and the vertical gaps
    between consecutive particles are <= `gap`; particles above the first larger gap (falling,
    thrown, carried by the bucket but not classified in-bucket) are ignored, so they do not
    raise whole cells (vertical "walls"). `smooth` passes of 3x3 mean over the covered cells.
    gap default: max(min(3 psize, 0.3), 1.5 psize) = 3 psize up to psize 0.1; 0.3 m at 0.2 and
    0.45 m at 0.3 (3 psize = 0.6 / 0.9 m would let thrown or carried coarse particles raise
    cells; at least 1.5 psize keeps a stack of touching particles, spacing psize, connected).
    Coarse particles (psize > cell) count in every cell whose centre lies under their
    psize x psize footprint (k x k cells), not only the cell of their centre (no one-cell
    spikes). NOT a ledger quantity (settled particles look larger than their counted volume)."""
    si, sj = spec.cells(terrain)
    h0 = terrain.height[si, sj].copy()
    pos = np.asarray(pos, np.float64).reshape(-1, 3)
    if len(pos) == 0 or h0.size == 0:
        return h0
    fin = np.isfinite(pos).all(axis=1)
    q = pos[fin]
    if spec.psize > terrain.cell * (1 + 1e-9):
        q = _splat_centres(q, terrain, spec.psize)
    i = np.floor((q[:, 0] - terrain.x0) / terrain.cell).astype(np.int64) - si.start
    j = np.floor((q[:, 1] - terrain.y0) / terrain.cell).astype(np.int64) - sj.start
    ok = (i >= 0) & (i < h0.shape[0]) & (j >= 0) & (j < h0.shape[1])
    i, j, z = i[ok], j[ok], q[ok, 2]
    g = max(min(3.0 * spec.psize, 0.3), 1.5 * spec.psize) if gap is None else gap
    cid = i * h0.shape[1] + j
    o = np.lexsort((z, cid))
    cid, z, i, j = cid[o], z[o], i[o], j[o]
    first = np.ones(len(z), bool)
    first[1:] = cid[1:] != cid[:-1]
    # a break: the lowest particle floats above the cell's T0 surface, or a gap inside the stack
    brk = np.where(first, z - spec.psize / 2 > h0[i, j] + g, False)
    brk[1:] |= ~first[1:] & (z[1:] - z[:-1] > g)
    cs = np.cumsum(brk)
    start = np.maximum.accumulate(np.where(first, np.arange(len(z)), 0))
    keep = (cs - cs[start] + brk[start]) == 0
    top = np.full(h0.shape, -np.inf)
    np.maximum.at(top, (i[keep], j[keep]), z[keep] + spec.psize / 2)
    has = np.isfinite(top)
    top = np.where(has, top, h0)
    for _ in range(max(0, smooth)):
        pad = np.pad(top, 1, mode="edge")
        hp = np.pad(has.astype(float), 1, mode="constant")
        num = np.zeros_like(top)
        den = np.zeros_like(top)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                w = hp[1 + di:1 + di + top.shape[0], 1 + dj:1 + dj + top.shape[1]]
                num += w * pad[1 + di:1 + di + top.shape[0], 1 + dj:1 + dj + top.shape[1]]
                den += w
        top = np.where(has, num / np.maximum(den, 1e-12), top)
    return np.maximum(top, h0)


@runtime_checkable
class GranularPatch(Protocol):
    """What the backend and the display need of a particle patch.

    state: "idle" (all particles parked, T0 holds everything) or "active".
    held_volume(): m^3 of T0 bulk currently carried by active particles (== the patch's share of
    `terrain.dynamic_volume`). surface_heights(): region overlay for display / sensors (None when
    idle, or when the implementation computes it only for a consumer that asked for it, e.g.
    `GenesisParticlePatch.want_overlay`). surface_revision increases whenever the overlay
    changes."""
    spec: GranularPatchSpec
    state: str
    surface_revision: int

    def held_volume(self) -> float: ...
    def active_count(self) -> int: ...
    def surface_heights(self) -> np.ndarray | None: ...


class NullPatch:
    """T0 (default): no particles, nothing overlaid."""

    def __init__(self, spec: GranularPatchSpec | None = None) -> None:
        self.spec = spec or GranularPatchSpec()
        self.state = "idle"
        self.surface_revision = 0

    def held_volume(self) -> float:
        return 0.0

    def active_count(self) -> int:
        return 0

    def surface_heights(self) -> np.ndarray | None:
        return None


def display_height(terrain: Any, patch: GranularPatch | None) -> np.ndarray:
    """T0 height with the patch overlay (a copy when overlaid, else `terrain.height` itself).
    Display / sensor consumers (async render, ray tracer mirror, future LiDAR) read this, not
    `terrain.height`, when a patch is active."""
    if patch is None:
        return terrain.height
    s = patch.surface_heights()
    if s is None:
        return terrain.height
    h = terrain.height.copy()
    si, sj = patch.spec.cells(terrain)
    h[si, sj] = s
    return h


class OverlayTerrainView:
    """Read-only view of a terrain whose `height` is `display_height` and whose `revision`
    combines the terrain and patch revisions (both increase monotonically, so the sum changes
    whenever either does). Every other attribute is the terrain's own. Display only."""

    def __init__(self, terrain: Any, patch: GranularPatch | None) -> None:
        self._t = terrain
        self._p = patch
        self.height = display_height(terrain, patch)
        self.revision = terrain.revision + (patch.surface_revision if patch is not None else 0)

    def heights_at(self, x, y):
        i = np.floor((np.asarray(x) - self._t.x0) / self._t.cell).astype(int)
        j = np.floor((np.asarray(y) - self._t.y0) / self._t.cell).astype(int)
        ok = (i >= 0) & (i < self._t.nx) & (j >= 0) & (j < self._t.ny)
        bm = getattr(self._t, "base_mean", None)  # cached on HeightfieldTerrain
        out = np.full(np.shape(i), float(self._t.base.mean()) if bm is None else bm)
        out[ok] = self.height[i[ok], j[ok]]
        return out

    def __getattr__(self, name: str):
        return getattr(self._t, name)


__all__ = ["KINDS", "PARTICLE_KINDS", "Conversion", "GranularPatch", "GranularPatchSpec",
           "NullPatch", "OverlayTerrainView", "Release", "bucket_fill_lattice", "bucket_hold_mask",
           "clamp_into_plates", "columns_to_particles", "cut_to_particles", "display_height",
           "lattice_ratio", "particles_to_columns", "plate_hold_volume", "settle_mask",
           "surface_proxy"]
