"""Belt conveyor beside a truck lane, the same for every scene: a constant flow of material leaves
the belt at its head, falls (ballistic, no drag) and lands in the bed of a dump truck under it, or
on the terrain. No Genesis import; the mesh builders (`scene_assets`) are imported when used.

A bed is anything with `T` (frame of the load in the world, 4 x 4) and `load` (`VesselLoad`), as in
`parts.truck_bed`."""
from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from coaria.terrain.heightfield import HeightfieldTerrain, Material

GRAVITY = 9.81
BELOW_FLOOR = 0.5  # m, material this far under the floor of a bed still lands in it
SPILL_RADIUS = 0.4  # m, cone of what misses the beds


@dataclass
class ConveyorConfig:
    tail: tuple[float, float, float] = (0.0, -15.0, 0.9)
    head: tuple[float, float, float] = (0.0, -1.2, 5.2)
    belt_speed: float = 2.0  # m/s
    flow: float = 0.25  # m^3/s bulk volume while running (provisional)
    width: float = 0.9
    model: str = "simple"  # display: "simple" belt, or "cad" (assets/models conveyor + hopper;
    # tail / head then come from `cad_conveyor_config`)


class Conveyor:
    """`on`: whether it runs, off after a reset. `fed` / `spilled`: m3 that left the belt since
    the reset, and the part of it that missed the beds."""

    def __init__(self, cfg: ConveyorConfig, material: Material) -> None:
        self.cfg, self.material = cfg, material
        self.reset()

    def reset(self) -> None:
        self.on = False
        self.fed = self.spilled = 0.0

    def _release(self) -> tuple[np.ndarray, np.ndarray]:
        """Where the material leaves the belt, and its velocity."""
        head, tail = np.asarray(self.cfg.head, float), np.asarray(self.cfg.tail, float)
        u = (head - tail) / np.linalg.norm(head - tail)
        return head + 0.25 * u, self.cfg.belt_speed * u

    def _land(self, beds: Sequence, terrain: HeightfieldTerrain):
        """(landing point, bed under it or None, the point in the frame of its load)."""
        p0, v0 = self._release()
        frames = [(bed, bed.T) for bed in beds]
        z_land = float(terrain.height_at(p0[0], p0[1]))
        for _ in range(3):
            dz = p0[2] - z_land
            tf = (v0[2] + np.sqrt(max(v0[2] ** 2 + 2 * GRAVITY * dz, 0.0))) / GRAVITY
            p = p0 + v0 * tf + np.array([0, 0, -0.5 * GRAVITY * tf * tf])
            bed, V, pv = _under(frames, p)
            if bed is not None:
                z_land = float((V[:3, 3] + V[:3, :3] @ np.array(
                    [pv[0], pv[1], bed.load.surface(pv)]))[2])
            else:
                z_land = float(terrain.height_at(p[0], p[1]))
        return p, bed, pv

    def landing_point(self, beds: Sequence, terrain: HeightfieldTerrain) -> np.ndarray:
        return self._land(beds, terrain)[0]

    def stream_points(self, n: int, phase: float, beds: Sequence,
                      terrain: HeightfieldTerrain) -> np.ndarray:
        """Points along the falling stream, for display."""
        p0, v0 = self._release()
        dz = p0[2] - self.landing_point(beds, terrain)[2]
        tf = (v0[2] + np.sqrt(max(v0[2] ** 2 + 2 * GRAVITY * dz, 0.0))) / GRAVITY
        tau = ((np.arange(n) / n + phase) % 1.0) * tf
        return p0 + v0 * tau[:, None] + np.outer(-0.5 * GRAVITY * tau * tau, [0, 0, 1.0])

    def tick(self, dt: float, beds: Sequence, terrain: HeightfieldTerrain) -> None:
        """The flow of one tick into the bed under the stream, else onto the terrain."""
        if not self.on:
            return
        vol = self.cfg.flow * dt
        p, bed, pv = self._land(beds, terrain)
        self.fed += vol
        if bed is not None and pv[2] > bed.load.floor - BELOW_FLOOR:
            bed.load.add(pv, vol)
        else:
            terrain.deposit(float(p[0]), float(p[1]), vol, radius=SPILL_RADIUS)
            self.spilled += vol

    def static_meshes(self) -> list[tuple]:
        """(key, mesh) of the conveyor and the pile at its tail."""
        from coaria.backends import scene_assets as A
        c = self.cfg
        if c.model == "cad":
            mesh = A.cad_model_mesh("cad_conveyor", A.cad_conveyor_pose(c.head, c.tail))
        else:
            mesh = A.conveyor_mesh(c.tail, c.head, c.width)
        return [("conveyor", mesh),
                ("conveyor_pile", A.stockpile((c.tail[0] - 3.5, c.tail[1] - 2.5), 4.0, 2.4,
                                              self.material.color, 9))]


class ConveyorFlow:
    """Stones that show the running flow of `conveyor`, on the belt and in the falling stream."""

    ON_BELT, IN_STREAM = 260, 160

    def __init__(self, conveyor: Conveyor, rng: np.random.Generator, seed: int) -> None:
        from coaria.backends.scene_assets import RockInstancer
        self.conveyor = conveyor
        self._instancer = RockInstancer(seed=seed)
        m = 600
        self._r = rng.uniform(0.05, 0.09, m)
        self._shape = rng.integers(0, 6, m)
        self._yaw = rng.uniform(0, 2 * np.pi, m)
        self._jitter = rng.normal(0, 1, (m, 3))
        self._rgb = np.clip(np.asarray(conveyor.material.color)[None]
                            * rng.uniform(0.7, 1.15, (m, 1)), 0, 1)

    def mesh(self, t: float, beds: Sequence, terrain: HeightfieldTerrain):
        """The stones at time `t` [s], None while the conveyor stands."""
        cv = self.conveyor
        if not cv.on:
            return None
        head, tail = np.asarray(cv.cfg.head, float), np.asarray(cv.cfg.tail, float)
        L = float(np.linalg.norm(head - tail))
        u = (head - tail) / L
        side = np.cross([0.0, 0.0, 1.0], u)
        side /= np.linalg.norm(side)
        nb, ns = self.ON_BELT, self.IN_STREAM
        along = (np.arange(nb) * (L / nb) + cv.cfg.belt_speed * t) % L
        belt = tail + np.outer(along, u) + np.outer(self._jitter[:nb, 0] * 0.18, side) \
            + np.array([0, 0, 0.08])
        stream = cv.stream_points(ns, (t * 3.1) % 1.0, beds, terrain) \
            + self._jitter[nb:nb + ns] * np.array([0.12, 0.12, 0.05])
        k = nb + ns
        return self._instancer.build(np.vstack([belt, stream]), self._r[:k], self._shape[:k],
                                     self._yaw[:k], self._rgb[:k])


def _under(frames: Sequence[tuple], p: np.ndarray):
    """Of `frames` (bed, its T): the bed whose walls enclose the world point `p`, its T and `p` in
    the frame of its load; three None without one."""
    for bed, T in frames:
        q = T[:3, :3].T @ (p - T[:3, 3])
        if bed.load.inside(q):
            return bed, T, q
    return None, None, None


__all__ = ["Conveyor", "ConveyorConfig", "ConveyorFlow"]
