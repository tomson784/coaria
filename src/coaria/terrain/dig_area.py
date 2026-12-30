"""The part of the flat ground that can be dug (`dig_area` and `ground_soil` of the simulator
configurations): its values, its ground in the terrain and what a run records about it."""
from __future__ import annotations

import math
import warnings
from collections.abc import Iterable, Sequence
from typing import Any

import numpy as np

from coaria.core.naming import check_pile_soil
from coaria.terrain.heightfield import HeightfieldTerrain

PIT_DEPTH = 0.1  # m below the ground from which a machine counts as standing over a pit


def check_dig_area(area: Sequence[float] | None, soil: str = "firm") -> tuple[float, ...] | None:
    """`area` as (x, y, length, width, depth), None without one. ValueError if it does not fit.
    x, y: its centre; length along x, width along y, depth: how deep it can be dug (m)."""
    check_pile_soil(soil, "ground_soil")
    if area is None:
        return None
    v = tuple(area)
    if len(v) != 5 or not all(isinstance(a, (int, float)) and math.isfinite(a) for a in v):
        raise ValueError(f"dig_area must be x, y, length, width, depth in m (got {list(v)})")
    if min(v[2:]) <= 0:
        raise ValueError("dig_area: length, width and depth must be greater than 0 "
                         f"(got {', '.join(f'{a:g}' for a in v[2:])})")
    return tuple(map(float, v))


def dig_rectangle(area: Sequence[float]) -> tuple[tuple[float, float], tuple[float, float]]:
    """((x0, x1), (y0, y1)) of a `dig_area`."""
    x, y, length, width, _ = area
    return (x - length / 2, x + length / 2), (y - width / 2, y + width / 2)


def open_dig_area(terrain: HeightfieldTerrain, area: Sequence[float], soil: str) -> None:
    """Make the ground of the area diggable, before the piles (`HeightfieldTerrain.open_ground`)."""
    x, y = dig_rectangle(area)
    t, c = terrain, terrain.cell
    end = (t.x0 + t.nx * c, t.y0 + t.ny * c)
    if x[0] < t.x0 + c - 1e-9 or x[1] > end[0] - c + 1e-9 \
            or y[0] < t.y0 + c - 1e-9 or y[1] > end[1] - c + 1e-9:
        raise ValueError(f"dig_area (x {x[0]:g} to {x[1]:g} m, y {y[0]:g} to {y[1]:g} m) must stay "
                         f"{c:g} m inside the terrain (x {t.x0:g} to {end[0]:g} m, "
                         f"y {t.y0:g} to {end[1]:g} m)")
    t.open_ground(x, y, area[4], firm=soil == "firm")


class PitWatch:
    """How long each machine stood with a wheel or track over a pit. Machines stay at the height
    of the ground there, so a run in which that happens is not a usable one: it warns once per
    machine. The support points come from the caller."""

    def __init__(self) -> None:
        self.seconds: dict[str, float] = {}

    def update(self, terrain: HeightfieldTerrain, machines: Iterable[tuple[str, np.ndarray]],
               dt: float) -> None:
        level = terrain.ground_level - PIT_DEPTH
        for name, p in machines:
            if (terrain.heights_at(p[:, 0], p[:, 1]) < level).any():
                if name not in self.seconds:
                    warnings.warn(f"machine {name!r} stands over a pit: it does not go down into "
                                  "it", RuntimeWarning, stacklevel=2)
                self.seconds[name] = self.seconds.get(name, 0.0) + dt


def dig_area_report(terrain: HeightfieldTerrain, area: Sequence[float] | None, soil: str,
                    watch: PitWatch | None) -> dict[str, Any] | None:
    """What a run records about the area, None without one. `pit_m3`: the space below the ground;
    `deepest_m`: the depth of its lowest cell; `over_pit_s`: `PitWatch` by machine."""
    if area is None:
        return None
    d = np.maximum(terrain.ground_level - terrain.height, 0.0)
    return {"area": list(area), "soil": soil, "wall_m": terrain.ground_wall or None,
            "deepest_m": float(d.max()), "pit_m3": float(d.sum()) * terrain.cell_area,
            "over_pit_s": {n: round(s, 2) for n, s in watch.seconds.items()} if watch else {}}


__all__ = ["PIT_DEPTH", "PitWatch", "check_dig_area", "dig_area_report", "dig_rectangle",
           "open_dig_area"]
