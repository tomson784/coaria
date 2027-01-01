"""Material that reaches the load of a dump-truck bed, or leaves it over a wall, the same rules
for every scene: a tool's spill (`spill_into_beds`), a grain (`grain_into_bed`), the relaxation
of the load (`settle_bed`) and the pour of a tipped bed (`pour_tipped`: `terrain.bed_flow`). No
Genesis import.

A bed is anything with `T` (frame of the load in the world, 4 x 4), `load` (`VesselLoad`) and
`spec` (`DumpTruckSpec`): a `Bed` made for the call (in the truck frame, a bed that does not
tip), or the `HingedBed` of a truck that tips. What a scene counts, which grain
hook it offers and how fast its loads relax are arguments."""
from __future__ import annotations

from collections.abc import Callable, Iterable
from typing import NamedTuple

import numpy as np

from coaria.backends.parts.tool import tool_edge
from coaria.robots.dump_truck import DumpTruckSpec, truck_spec
from coaria.terrain.bed_flow import GRAVITY, LEVEL_TIP, BedFlow
from coaria.terrain.heightfield import BucketGeometry, BucketPose, HeightfieldTerrain, Material
from coaria.terrain.vessel import RIM_SPILL_RADIUS, VesselLoad

SPILL_SAMPLES = 16  # fall lines across the cutting edge
SPILL_EDGE_INSET = 0.15  # m, outermost end of the spill line inside each bucket side
BED_MARGIN = 0.05  # m, a fall line this close to a wall misses the bed
NEAR_BED = (1.5, 1.0)  # m along / across: a miss this close to a bed is a side spill
GRAIN_BELOW_FLOOR = 0.05  # m, a grain this far under the floor still lies on it
POUR_PART = 0.3  # m, the pour lands in parts this wide across the bed


class Bed(NamedTuple):
    """Truck bed that does not tip, in the frame of its truck."""
    T: np.ndarray
    load: VesselLoad
    spec: DumpTruckSpec


class HingedBed:
    """Tipping bed of a dump truck (`unit`: a `site_unit.SiteUnit` of that kind) with its load in
    the frame of the bed link, so the load tips with it. What is heaped above a board falls over
    it; `overflow`: how much did [m3] since the last `clear`, without what a tipped bed loses over
    its tailgate (a part of the pour). `pours`: the load of a tipped bed
    moves and pours (not while it is particles). `settle_every`: ticks between two relaxations
    of the load of a level bed."""

    pours = True
    settle_every = 1

    def __init__(self, unit, material: Material, relaxation: str = "isotropic") -> None:
        self.unit, self.material, self.relaxation = unit, material, relaxation
        self.spec = truck_spec(unit.spec.name)
        self.clear()

    def clear(self) -> None:
        """An empty bed; the unit carries the mass of this load from now on."""
        self.load = self.unit.vessel = VesselLoad(
            self.unit.spec.extra["vessel_box"], self.material,
            wall_heights=self.spec.wall_heights, relaxation=self.relaxation)
        self.flow = BedFlow(self.load, self.spec.wall_heights[0])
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
        """The load of one tick: in a tipped bed it moves and pours (`grains`: as in
        `pour_tipped`), in a level one its slopes relax."""
        due = self._ticks % self.settle_every == 0
        self._ticks += 1
        if self.load.volume <= 0.0:
            return
        tip = self.tip
        if self.pours and tip > LEVEL_TIP:
            pour_tipped(self.flow, self.T, self.unit.spec.extra["vessel_lip"], tip, dt, terrain,
                        grains)
            self.overflow += spill_over_boards(self, terrain, tailgate=False)
            return
        self.flow.stop()
        if due:
            self.overflow += settle_bed(self, terrain, iterations=2, rate=0.3)


def spill_into_beds(beds: Iterable, out: float, geom: BucketGeometry, pose: BucketPose,
                    count_missed: Callable[[float], None],
                    grains: Callable[[float, BucketGeometry, BucketPose], float] | None = None,
                    ) -> float:
    """Part of the spill `out` (m3) of a tool that does not fall on the terrain (the return value
    of a terrain spill hook): where the fall line (straight down from the cutting edge, sampled
    across the bucket width) lies over a bed it joins that bed's load; every sample counts once.

    `count_missed(volume)` is called for the part that falls near a bed and into none.
    `grains`: spill hook of a grain pool, offered the whole spill
    when no bed is near."""
    e = tool_edge(geom, pose.origin, pose.rotation)
    half = pose.rotation @ np.array([0.0, geom.width / 2 - SPILL_EDGE_INSET, 0.0])
    s = (np.arange(SPILL_SAMPLES) + 0.5) / SPILL_SAMPLES
    pts = (e - half)[None] + s[:, None] * (2 * half)[None]
    taken = 0.0
    free = np.ones(SPILL_SAMPLES, bool)  # fall lines over no bed so far
    near = np.zeros(SPILL_SAMPLES, bool)
    for bed in beds:
        Tinv = np.linalg.inv(bed.T)
        loc = pts @ Tinv[:3, :3].T + Tinv[:3, 3]
        load = bed.load
        inside = free & np.array([load.inside(q, margin=BED_MARGIN) for q in loc]) \
            & (loc[:, 2] > load.floor)
        if inside.any():
            part = out * float(inside.mean())
            idx = np.flatnonzero(inside)
            load.add_segment(loc[idx[0], :2], loc[idx[-1], :2], part)
            taken += part
            free &= ~inside
        near |= (loc[:, 0] > load.box_x[0] - NEAR_BED[0]) \
            & (loc[:, 0] < load.box_x[1] + NEAR_BED[0]) \
            & (loc[:, 1] > load.box_y[0] - NEAR_BED[1]) \
            & (loc[:, 1] < load.box_y[1] + NEAR_BED[1])
    miss = near & free
    if miss.any():
        count_missed(out * float(miss.mean()))
    if grains is not None and not near.any():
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
    """Relax a bed load (`iterations`, `rate`: as in `VesselLoad.settle`), then
    `spill_over_boards`."""
    bed.load.hf.relax(iterations=iterations, rate=rate)
    return spill_over_boards(bed, terrain)


def spill_over_boards(bed, terrain: HeightfieldTerrain, *, tailgate: bool = True) -> float:
    """What stands above a wall top (+ repose slope) falls over the wall onto the terrain just
    outside it, at the bed's current pose. Returns that volume (ledger: bed -> terrain, exact), without
    `tailgate` only what went over the other three walls."""
    spec = bed.spec
    pts, vols = bed.load.spill_over_rim(
        spec.outer_half_width - spec.bed_y[1] + RIM_SPILL_RADIUS)
    if not len(vols):
        return 0.0
    T = bed.T
    w = pts @ T[:2, :2].T + T[:2, 3]
    for (x, y), v in zip(w, vols):
        terrain.deposit_cone(float(x), float(y), float(v), radius=RIM_SPILL_RADIUS)
    if not tailgate:
        vols = vols[pts[:, 0] >= bed.load.box_x[0]]
    return float(vols.sum())


def pour_tipped(flow: BedFlow, T: np.ndarray, lip, tip: float, dt: float,
                terrain: HeightfieldTerrain,
                grains: Callable[[float, np.ndarray, np.ndarray], float] | None = None) -> float:
    """The load of a bed tipped by `tip` rad moves for `dt`; what leaves over the rear edge falls
    onto the terrain, from the edge with the speed it slides at. `T`: frame of the load, `lip`:
    the edge in it. `grains(volume, edge, velocity)` (world): the part that leaves as grains
    instead. Returns the volume that left the bed."""
    parts, speed = flow.step(tip, dt)
    out = float(parts.sum())
    if out <= 0.0:
        return 0.0
    R = T[:3, :3]
    p, v = T[:3, 3] + R @ np.asarray(lip), -speed * R[:, 0]
    if grains is not None:
        parts = parts * (1.0 - min(max(grains(out, p, v), 0.0), out) / out)
    land = _landing(p, v, terrain)
    hf = flow.load.hf
    n = max(round(hf.ny * hf.cell / POUR_PART), 1)
    for idx in np.array_split(np.arange(hf.ny), n):
        x, y = land[:2] + (float(hf.ys[idx].mean()) - lip[1]) * R[:2, 1]
        terrain.deposit(float(x), float(y), float(parts[idx].sum()), radius=POUR_PART / 2)
    terrain.relax_local(land, half=3.0, max_iter=6)
    return out


def _landing(p: np.ndarray, v: np.ndarray, terrain: HeightfieldTerrain) -> np.ndarray:
    """Where a free fall from `p` with the velocity `v` meets the terrain (`p` when that is
    higher)."""
    z, q = float(terrain.height_at(p[0], p[1])), p
    for _ in range(3):
        t = (v[2] + np.sqrt(max(v[2] ** 2 + 2.0 * GRAVITY * (p[2] - z), 0.0))) / GRAVITY
        q = p + v * max(t, 0.0)
        z = float(terrain.height_at(q[0], q[1]))
    return np.array([q[0], q[1], z])
