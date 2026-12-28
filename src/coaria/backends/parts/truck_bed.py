"""Material that reaches the load of a dump-truck bed, or leaves it over a wall, the same rules
for every scene: a tool's spill (`spill_into_beds`), a grain (`grain_into_bed`), the relaxation
of the load (`settle_bed`) and the pour of a tipped bed (`pour_tipped`). No Genesis import.

A bed is anything with `T` (frame of the load in the world, 4 x 4), `load` (`VesselLoad`) and
`spec` (`DumpTruckSpec`): a `DumpTruck`, a `Bed` made for the call (both in the truck frame, a
bed that does not tip), or the `HingedBed` of a truck that tips. What a scene counts, which grain
hook it offers and how fast its loads relax are arguments."""
from __future__ import annotations

from collections.abc import Callable, Iterable
from typing import NamedTuple

import numpy as np

from coaria.backends.parts.tool import tool_edge
from coaria.robots.dump_truck import DumpTruckSpec, truck_spec
from coaria.terrain.heightfield import BucketGeometry, BucketPose, HeightfieldTerrain, Material
from coaria.terrain.vessel import RIM_SPILL_RADIUS, VesselLoad

SPILL_SAMPLES = 16  # fall lines across the cutting edge
SPILL_EDGE_INSET = 0.15  # m, outermost end of the spill line inside each bucket side
BED_MARGIN = 0.05  # m, a fall line this close to a wall misses the bed
NEAR_BED = (1.5, 1.0)  # m along / across: a miss this close to a bed is a side spill
GRAIN_BELOW_FLOOR = 0.05  # m, a grain this far under the floor still lies on it
POUR_TIP = 0.35  # rad, a bed tipped further than this pours over its rear edge
POUR_RATE = 1.8  # m3/s per rad beyond POUR_TIP


class Bed(NamedTuple):
    """Truck bed of a scene without a `DumpTruck`."""
    T: np.ndarray
    load: VesselLoad
    spec: DumpTruckSpec


class HingedBed:
    """Tipping bed of a dump truck (`unit`: a `site_unit.SiteUnit` of that kind) with its load in
    the frame of the bed link, so the load tips with it. `rim`: what is heaped above a board falls
    over it (from the next `clear` on); without it the load has no limit. `pours`: a tipped bed pours
    (not while its load is particles). `overflow`: how much did
    [m3] since the last `clear`. `settle_every`: ticks between two relaxations of the load."""

    rim = pours = True
    settle_every = 1

    def __init__(self, unit, material: Material, relaxation: str = "isotropic") -> None:
        self.unit, self.material, self.relaxation = unit, material, relaxation
        self.spec = truck_spec(unit.spec.name)
        self.clear()

    def clear(self) -> None:
        """An empty bed; the unit carries the mass of this load from now on."""
        self.load = self.unit.vessel = VesselLoad(
            self.unit.spec.extra["vessel_box"], self.material,
            wall_heights=self.spec.wall_heights if self.rim else None,
            relaxation=self.relaxation)
        self.overflow = 0.0
        self._ticks = 0

    @property
    def T(self) -> np.ndarray:
        return self.unit.link_T(self.unit.spec.extra["vessel_link"])

    @property
    def tip(self) -> float:
        """Tipping angle [rad], 0: the bed is down."""
        return -self.unit.q[self.unit.spec.joints["vessel"]]

    def tick(self, dt: float, terrain: HeightfieldTerrain, grains: Callable | None = None) -> None:
        """The load of one tick: poured when tipped (`grains`: as in `pour_tipped`), then
        relaxed."""
        due = self._ticks % self.settle_every == 0
        self._ticks += 1
        if self.load.volume <= 0.0:
            return
        if self.pours:
            pour_tipped(self.load, self.T, self.unit.spec.extra["vessel_lip"], self.tip, dt,
                        terrain, grains)
        if due:
            self.overflow += settle_bed(self, terrain, iterations=2, rate=0.3)


def spill_into_beds(beds: Iterable, out: float, geom: BucketGeometry, pose: BucketPose,
                    count_missed: Callable[[float], None],
                    grains: Callable[[float, BucketGeometry, BucketPose], float] | None = None,
                    ) -> float:
    """Part of the spill `out` (m3) of a tool that does not fall on the terrain (the return value
    of a terrain spill hook): where the fall line (straight down from the cutting edge, sampled
    across the bucket width) lies over a bed it joins that bed's load.

    `count_missed(volume)` is called per bed for the part that passes beside it, also when
    another bed takes that part. `grains`: spill hook of a grain pool, offered the whole spill
    when no bed is near."""
    e = tool_edge(geom, pose.origin, pose.rotation)
    half = pose.rotation @ np.array([0.0, geom.width / 2 - SPILL_EDGE_INSET, 0.0])
    s = (np.arange(SPILL_SAMPLES) + 0.5) / SPILL_SAMPLES
    pts = (e - half)[None] + s[:, None] * (2 * half)[None]
    taken = 0.0
    near_any = False
    for bed in beds:
        Tinv = np.linalg.inv(bed.T)
        loc = pts @ Tinv[:3, :3].T + Tinv[:3, 3]
        load = bed.load
        inside = np.array([load.inside(q, margin=BED_MARGIN) for q in loc]) \
            & (loc[:, 2] > load.floor)
        if inside.any():
            part = (out - taken) * float(inside.mean())
            idx = np.flatnonzero(inside)
            load.add_segment(loc[idx[0], :2], loc[idx[-1], :2], part)
            taken += part
        near = (loc[:, 0] > load.box_x[0] - NEAR_BED[0]) \
            & (loc[:, 0] < load.box_x[1] + NEAR_BED[0]) \
            & (loc[:, 1] > load.box_y[0] - NEAR_BED[1]) \
            & (loc[:, 1] < load.box_y[1] + NEAR_BED[1])
        near_any |= bool(near.any())
        miss = near & ~inside
        if miss.any():
            count_missed(out * float(miss.mean()))
    if grains is not None and not near_any:
        taken += grains(out - taken, geom, pose)
    return taken


def grain_into_bed(beds: Iterable, p: np.ndarray, vol: float):
    """The first bed over whose floor the world point `p` lies, with the grain volume `vol`
    added to its load there; None (nothing added) when there is none."""
    for bed in beds:
        T, load = bed.T, bed.load
        loc = T[:3, :3].T @ (np.asarray(p, float) - T[:3, 3])
        if load.inside(loc) and loc[2] > load.floor - GRAIN_BELOW_FLOOR:
            load.add(loc[:2], vol)
            return bed
    return None


def settle_bed(bed, terrain: HeightfieldTerrain, *, iterations: int, rate: float) -> float:
    """Relax a bed load (`iterations`, `rate`: `VesselLoad.settle`); what stands above a wall top
    (+ repose slope) falls over the wall onto the terrain just outside it, at the bed's current
    pose. Returns that volume (ledger: bed -> terrain, exact)."""
    spec = bed.spec
    pts, vols = bed.load.settle(
        iterations=iterations, rate=rate,
        offset=spec.outer_half_width - spec.bed_y[1] + RIM_SPILL_RADIUS)
    if not len(vols):
        return 0.0
    T = bed.T
    w = pts @ T[:2, :2].T + T[:2, 3]
    for (x, y), v in zip(w, vols):
        terrain.deposit_cone(float(x), float(y), float(v), radius=RIM_SPILL_RADIUS)
    return float(vols.sum())


def pour_tipped(load: VesselLoad, T: np.ndarray, lip, tip: float, dt: float,
                terrain: HeightfieldTerrain,
                grains: Callable[[float, np.ndarray], float] | None = None) -> None:
    """What a bed tipped by `tip` rad pours in `dt` over its rear edge onto the terrain. `T`: frame
    of the load, `lip`: the edge in it. `grains(volume, edge in the world)`: the part that leaves
    as grains instead."""
    if tip <= POUR_TIP or load.volume <= 1e-6:
        return
    out = load.remove(POUR_RATE * (tip - POUR_TIP) * dt)
    p = T[:3, 3] + T[:3, :3] @ np.asarray(lip)
    if grains is not None:
        out -= min(max(grains(out, p), 0.0), out)
    terrain.deposit(float(p[0]), float(p[1]), out, radius=0.5)
    terrain.relax_local(p, half=3.0, max_iter=6)
