"""Load in a vessel (dump-truck bed): a small T0 heightfield in the
vessel frame with walls at the grid border (relaxation keeps material inside). Exact ledger.

Without `wall_heights` the border acts as an infinitely tall wall: material dumped near a wall
can pile against it to any height (the old behaviour, kept for vessels whose wall heights are not
known). With `wall_heights`, `spill_over_rim()` caps every border cell at its wall top plus the
repose slope over the distance from the cell centre to the inner wall face; the excess falls
over the wall and is returned (vessel frame) so the caller can put it on the terrain.

Pure NumPy, no simulator imports.
"""
from __future__ import annotations

import numpy as np

from coaria.terrain.heightfield import HeightfieldTerrain, Material

# Base radius (m) of the cone in which material that fell over a bed wall is put on the terrain
# (HeightfieldTerrain.deposit_cone); callers centre it this far outside the outer board face, so
# the cone starts at the board. Display / ledger only: the terrain is not a collider for the
# trucks (genesis_fleet) and the pile is not a rigid body.
RIM_SPILL_RADIUS = 0.5


class VesselLoad:
    def __init__(self, box, material: Material, cell: float = 0.1,
                 wall_heights: tuple[float, float, float, float] | None = None,
                 relaxation: str = "isotropic") -> None:
        """box = ((x0, x1), (y0, y1), floor_z) of the inner floor in the vessel frame.
        wall_heights = heights above the floor of the walls at x0, x1, y0, y1 (None: walls of
        unlimited height, no rim spill). relaxation: as in `HeightfieldTerrain`."""
        (x0, x1), (y0, y1), floor = box
        self.hf = HeightfieldTerrain(x1 - x0, y1 - y0, cell, (x0, y0), material,
                                     base_height=floor, relaxation=relaxation)
        self.floor = floor
        self.box_x, self.box_y = (float(x0), float(x1)), (float(y0), float(y1))
        self.wall_heights = None if wall_heights is None else tuple(float(w) for w in wall_heights)
        self._cap = None if wall_heights is None else self._border_cap()

    def _border_cap(self) -> np.ndarray:
        """Highest allowed surface per cell (inf for interior cells): wall top + tan(repose) x
        distance from the cell centre to the inner wall face; a corner cell takes the lower of
        its two walls."""
        h = self.hf
        tan = np.tan(np.radians(h.material.repose_angle_deg))
        hx0, hx1, hy0, hy1 = self.wall_heights
        cap = np.full((h.nx, h.ny), np.inf)
        (bx0, bx1), (by0, by1) = self.box_x, self.box_y
        f = self.floor
        cap[0, :] = np.minimum(cap[0, :], f + hx0 + tan * (h.xs[0] - bx0))
        cap[-1, :] = np.minimum(cap[-1, :], f + hx1 + tan * (bx1 - h.xs[-1]))
        cap[:, 0] = np.minimum(cap[:, 0], f + hy0 + tan * (h.ys[0] - by0))
        cap[:, -1] = np.minimum(cap[:, -1], f + hy1 + tan * (by1 - h.ys[-1]))
        return cap

    def border_cap(self) -> np.ndarray | None:
        """Copy of the per-cell surface cap (inf inside), None without wall heights."""
        return None if self._cap is None else self._cap.copy()

    def spill_over_rim(self, offset: float = 0.4) -> tuple[np.ndarray, np.ndarray]:
        """Cap the border cells at their wall top (+ repose slope to the wall face) and return
        the excess as (points (N, 2) in the vessel frame, volumes (N,)): one point per spilling
        border cell, `offset` m outside the inner wall face (walls + fall). Ledger: the returned
        volumes sum exactly to the volume removed from the load. Empty without wall heights."""
        if self._cap is None:
            return np.zeros((0, 2)), np.zeros(0)
        h = self.hf
        ex = np.maximum(h.height - self._cap, 0.0)  # 0 inside (cap = inf)
        ii, jj = np.nonzero(ex > 0)
        if len(ii) == 0:
            return np.zeros((0, 2)), np.zeros(0)
        h.height[ii, jj] -= ex[ii, jj]
        h.revision += 1
        vols = ex[ii, jj] * h.cell_area
        x, y = h.xs[ii].copy(), h.ys[jj].copy()
        # push each point out through the wall whose cap is binding (the lowest wall top); a
        # corner cell whose walls tie (tailgate = side board) goes over the side wall (y0 / y1
        # listed first, argmin takes the first minimum): loading comes over the sides
        (bx0, bx1), (by0, by1) = self.box_x, self.box_y
        hx0, hx1, hy0, hy1 = self.wall_heights
        last_i, last_j = h.nx - 1, h.ny - 1
        cand = np.stack([np.where(jj == 0, hy0, np.inf), np.where(jj == last_j, hy1, np.inf),
                         np.where(ii == 0, hx0, np.inf), np.where(ii == last_i, hx1, np.inf)])
        side = np.argmin(cand, 0)
        x = np.where(side == 2, bx0 - offset, np.where(side == 3, bx1 + offset, x))
        y = np.where(side == 0, by0 - offset, np.where(side == 1, by1 + offset, y))
        return np.column_stack([x, y]), vols

    def settle(self, iterations: int = 3, rate: float = 0.3,
               offset: float = 0.4) -> tuple[np.ndarray, np.ndarray]:
        """Repose relaxation inside the vessel, then `spill_over_rim(offset)`."""
        self.hf.relax(iterations=iterations, rate=rate)
        return self.spill_over_rim(offset)

    @property
    def volume(self) -> float:
        return self.hf.ground_volume()

    def centroid(self) -> np.ndarray:
        """Centre of mass of the load in the vessel frame (uniform bulk density): x, y weighted
        by the column heights above the floor, z at half the weighted column height. The floor
        centre (at floor height) when empty."""
        h = self.hf
        d = np.maximum(h.height - self.floor, 0.0)
        tot = float(d.sum())
        if tot <= 1e-12:
            return np.array([float(h.xs.mean()), float(h.ys.mean()), self.floor])
        return np.array([float(d.sum(1) @ h.xs) / tot, float(d.sum(0) @ h.ys) / tot,
                         self.floor + 0.5 * float((d * d).sum()) / tot])

    def inside(self, p: np.ndarray, margin: float = 0.0) -> bool:
        h = self.hf
        return (h.x0 + margin <= p[0] <= h.x0 + h.nx * h.cell - margin) and \
            (h.y0 + margin <= p[1] <= h.y0 + h.ny * h.cell - margin)

    def add(self, p: np.ndarray, vol: float) -> None:
        self.hf.deposit(float(p[0]), float(p[1]), vol, radius=0.25)

    def add_segment(self, a: np.ndarray, b: np.ndarray, vol: float, n: int = 12) -> None:
        """Spread `vol` evenly along the segment a-b (vessel frame, points inside)."""
        for s in (np.arange(n) + 0.5) / n:
            p = a + s * (b - a)
            self.hf.deposit(float(p[0]), float(p[1]), vol / n, radius=0.15)

    def remove(self, vol: float) -> float:
        v = self.volume
        if v <= 1e-12:
            return 0.0
        take = min(vol, v)
        h = self.hf
        h.height = h.base + (h.height - h.base) * (1 - take / v)
        h.revision += 1
        return take

    def surface(self, p: np.ndarray) -> float:
        return float(self.hf.height_at(float(p[0]), float(p[1])))

    def max_height(self) -> float:
        return float(self.hf.height.max())
