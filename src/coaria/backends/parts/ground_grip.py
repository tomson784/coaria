"""The friction of wheels and tracks from the soil under them (`terrain.grip`), in the Genesis scene
of the simulated bodies. Genesis takes the larger friction of two bodies in contact, so the ground, the
boxes under the wheels and the plates under the tracks get the smallest one and every wheel or
roller carries that of its soil. Other bodies keep theirs."""
from __future__ import annotations

from collections.abc import Iterable
from typing import Any

import numpy as np

from coaria.backends.parts.util import _np
from coaria.terrain.grip import loose_share
from coaria.terrain.heightfield import GripValues, HeightfieldTerrain

SMALLEST = 0.01  # friction; Genesis takes no smaller one
STEP = 0.005  # a change of the friction below this waits
STILL = 0.05  # m/s: a slower wheel or roller stands (the machine sways on it)
GRIP_HZ = 20  # how often it looks at the soil and the slip, as often as the soil changes


def _running_gear(unit: Any) -> tuple[Any, list[int], list[Any], float, bool]:
    """(entity, solver indices of the wheel or roller links, boxes or plates, radius, track) of a
    dynamic unit."""
    body = getattr(unit, "phys", None)
    if body is None:  # a wheel loader
        return unit.entity, list(unit.d.wheel_links), list(unit.supports), \
            unit.spec.wheel_radius, False
    if hasattr(body, "roller_links"):
        start = body.entity.link_start
        # rollers also stand in for the wheels of a machine package
        wheels = body.sim.spec.extra.get("locomotion", {}).get("type") in ("wheels", "articulated")
        return body.entity, [start + k for k in body.roller_links], list(body.plates), \
            body.p.roller_radius, not wheels
    return body.entity, list(body.wheel_links), list(body.supports), \
        body.truck.spec.wheel_radius, False


class SoilGrip:
    """Of the `units` (name, dynamic unit) in the built `scene`; `ground`: what they stand on. Call
    `update` before each scene step; it acts at `GRIP_HZ`."""

    def __init__(self, scene: Any, ground: Iterable[Any], units: Iterable[tuple[str, Any]],
                 values: GripValues, physics_hz: int) -> None:
        self.solver, self.values = scene.sim.rigid_solver, values
        self.every = max(1, round(physics_hz / GRIP_HZ))  # ticks
        self.dt = self.every / physics_hz
        self.names: list[str] = []
        links, owner, radius, track, geoms, of_link, low = [], [], [], [], [], [], list(ground)
        for name, unit in units:
            entity, idx, boxes, r, is_track = _running_gear(unit)
            self.names.append(name)
            low += boxes
            for k in idx:
                lk = entity.links[k - entity.link_start]
                g = range(lk.geom_start, lk.geom_end)
                geoms += g
                of_link += [len(links)] * len(g)
                links.append(k)
                owner.append(len(self.names) - 1)
                radius.append(r)
                track.append(is_track)
        for e in low:
            e.set_friction(SMALLEST)
        self.links, self.geoms = np.array(links, int), np.array(geoms, int)
        self._of_link, self.owner = np.array(of_link, int), np.array(owner, int)
        self.radius, t = np.array(radius), np.array(track)
        self.firm = np.where(t, values.track_firm, values.tire_firm)
        self.loose = np.where(t, values.track_loose, values.tire_loose)
        # the friction the geoms were built with: the ratio of Genesis scales it
        self._built = _np(self.solver.get_geoms_friction(self.geoms)).astype(float).reshape(-1)
        self.restart()

    def restart(self) -> None:
        """After a reset of the scene (Genesis sets the ratios back to 1)."""
        self.mu = np.full(len(self.links), np.nan)
        n = len(self.names)
        self.ticks = self.looks = 0
        self._loose = np.zeros(n)  # sums over the looks of the mean over the wheels
        self._slid, self._went = np.zeros(n), np.zeros(n)  # m

    def _mean(self, v: np.ndarray) -> np.ndarray:
        """Mean over the wheels of each machine."""
        n = len(self.names)
        return np.bincount(self.owner, v, n) / np.bincount(self.owner, minlength=n)

    def update(self, terrain: HeightfieldTerrain) -> None:
        self.ticks += 1
        if (self.ticks - 1) % self.every:
            return
        s = self.solver
        pos = _np(s.get_links_pos(self.links))
        share = loose_share(terrain, pos[:, 0], pos[:, 1])
        mu = self.firm + share * (self.loose - self.firm)
        if not np.all(np.abs(mu - self.mu) <= STEP):  # also nan: the first look
            self.mu = mu
            s.set_geoms_friction_ratio(
                (mu[self._of_link] / self._built).astype(np.float32), self.geoms)
        v, w = _np(s.get_links_vel(self.links)), _np(s.get_links_ang(self.links))
        # speed of the lowest point of the wheel over the ground
        slide = np.hypot(v[:, 0] - w[:, 1] * self.radius, v[:, 1] + w[:, 0] * self.radius)
        speed = np.hypot(v[:, 0], v[:, 1])
        self.looks += 1
        self._loose += self._mean(share)
        self._slid += self._mean(np.where(slide > STILL, slide, 0.0)) * self.dt
        self._went += self._mean(np.where(speed > STILL, speed, 0.0)) * self.dt

    def report(self) -> dict[str, dict[str, float]]:
        """By machine since the reset, means over its wheels or rollers: share of the time on loose soil,
        distance they slid over the ground and distance they travelled (m)."""
        n = max(self.looks, 1)
        return {name: {"on_loose": float(self._loose[k] / n), "slid_m": float(self._slid[k]),
                       "travelled_m": float(self._went[k])} for k, name in enumerate(self.names)}


__all__ = ["SoilGrip"]
