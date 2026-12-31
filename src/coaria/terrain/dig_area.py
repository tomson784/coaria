"""The part of the flat ground that can be dug (`dig_area`, `ground_soil`, `pit_entry`, `dig_ramp`
and `track_support` of the simulator configurations): its values, its ground in the terrain and what
a run records."""
from __future__ import annotations

import math
import warnings
from collections.abc import Iterable, Sequence
from typing import Any

import numpy as np

from coaria.core.naming import check_pile_soil
from coaria.terrain.heightfield import HeightfieldTerrain

PIT_DEPTH = 0.1  # m below the ground from which a machine counts as standing over a pit
TRACK_SUPPORTS = ("surface", "firm")
RAMP_MIN = 3.0  # smallest `dig_ramp`: 1 m down in 3 m (18 deg)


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


def check_pit_entry(area: Sequence[float] | None, pit_entry: bool, dig_ramp: float | None,
                    track_support: str = "surface", soil: str = "firm") -> None:
    """ValueError if `pit_entry`, `dig_ramp` or `track_support` do not fit the (checked) `dig_area`."""
    if pit_entry and area is None:
        raise ValueError("pit_entry needs ground that can be dug (dig_area)")
    if track_support not in TRACK_SUPPORTS:
        raise ValueError(f"track_support: unknown value {track_support!r} (one of "
                         f"{', '.join(TRACK_SUPPORTS)})")
    if track_support == "firm" and not pit_entry:
        raise ValueError("track_support 'firm' needs pit_entry")
    if track_support == "firm" and soil != "firm":
        raise ValueError("track_support 'firm' needs firm ground (ground_soil 'firm')")
    if dig_ramp is None:
        return
    if not pit_entry:
        raise ValueError("dig_ramp needs pit_entry: without it no machine goes down the ramp")
    if not (math.isfinite(dig_ramp) and dig_ramp >= RAMP_MIN):
        raise ValueError(f"dig_ramp must be {RAMP_MIN:g} or more (m of length per m of depth; got "
                         f"{dig_ramp:g})")
    length, depth = area[2], area[4]
    if 2.0 * dig_ramp * depth > length:
        raise ValueError(f"dig_ramp: two ramps of {dig_ramp * depth:g} m do not fit the dig_area of "
                         f"{length:g} m length and {depth:g} m depth")


def dig_rectangle(area: Sequence[float]) -> tuple[tuple[float, float], tuple[float, float]]:
    """((x0, x1), (y0, y1)) of a `dig_area`."""
    x, y, length, width, _ = area
    return (x - length / 2, x + length / 2), (y - width / 2, y + width / 2)


def open_dig_area(terrain: HeightfieldTerrain, area: Sequence[float], soil: str,
                  pit_entry: bool = False, dig_ramp: float | None = None,
                  track_support: str = "surface") -> None:
    """Make the ground of the area diggable, before the piles (`HeightfieldTerrain.open_ground`).
    pit_entry: machines go down into it. dig_ramp: it is a pit already, with a ramp of 1 m in
    `dig_ramp` m at each end along x. track_support: "firm": tracks press through loose soil."""
    x, y = dig_rectangle(area)
    t, c = terrain, terrain.cell
    end = (t.x0 + t.nx * c, t.y0 + t.ny * c)
    if x[0] < t.x0 + c - 1e-9 or x[1] > end[0] - c + 1e-9 \
            or y[0] < t.y0 + c - 1e-9 or y[1] > end[1] - c + 1e-9:
        raise ValueError(f"dig_area (x {x[0]:g} to {x[1]:g} m, y {y[0]:g} to {y[1]:g} m) must stay "
                         f"{c:g} m inside the terrain (x {t.x0:g} to {end[0]:g} m, "
                         f"y {t.y0:g} to {end[1]:g} m)")
    t.open_ground(x, y, area[4], firm=soil == "firm")
    if dig_ramp is not None:
        down = np.minimum(t.xs - x[0], x[1] - t.xs) / dig_ramp
        surface = t.ground_level - np.clip(down, 0.0, area[4])[:, None]
        t.height = np.where(t.diggable, surface, t.height)
        if t.firm is not None:
            t.firm = np.minimum(t.firm, t.height)
        t.revision += 1
    if pit_entry:
        t.enter_pits(tracks_press=track_support == "firm")


class PitWatch:
    """How long each machine stood with a wheel or track over a pit. Machines stay at the height
    of the ground there, so a run in which that happens is not a usable one: it warns once per
    machine. The support points come from the caller. With `pit_entry` the machines go down: then it
    is the time on ground steeper than what carries them (`terrain.pit_entry`), such as a wall."""

    def __init__(self) -> None:
        self.seconds: dict[str, float] = {}

    def update(self, terrain: HeightfieldTerrain, machines: Iterable[tuple[str, np.ndarray]],
               dt: float) -> None:
        why = "stands over a pit: it does not go down into it" if terrain.pit_box is None else \
            "crosses a wall of a pit: it goes over it like over a slope"
        for name, p in machines:
            x, y = p[:, 0], p[:, 1]
            if (terrain.support_heights_at(x, y) - terrain.heights_at(x, y) > PIT_DEPTH).any():
                if name not in self.seconds:
                    warnings.warn(f"machine {name!r} {why}", RuntimeWarning, stacklevel=2)
                self.seconds[name] = self.seconds.get(name, 0.0) + dt


def dig_area_report(terrain: HeightfieldTerrain, area: Sequence[float] | None, soil: str,
                    watch: PitWatch | None) -> dict[str, Any] | None:
    """What a run records about the area, None without one. `pit_m3`: the space below the ground;
    `deepest_m`: the depth of its lowest cell; `over_pit_s`: `PitWatch` by machine, with
    `pit_entry` `over_wall_s` instead."""
    if area is None:
        return None
    d = np.maximum(terrain.ground_level - terrain.height, 0.0)
    over = "over_pit_s" if terrain.pit_box is None else "over_wall_s"
    return {"area": list(area), "soil": soil, "wall_m": terrain.ground_wall or None,
            "deepest_m": float(d.max()), "pit_m3": float(d.sum()) * terrain.cell_area,
            over: {n: round(s, 2) for n, s in watch.seconds.items()} if watch else {}}


__all__ = [
    "PIT_DEPTH",
    "TRACK_SUPPORTS",
    "PitWatch",
    "check_dig_area",
    "check_pit_entry",
    "dig_area_report",
    "dig_rectangle",
    "open_dig_area",
]
