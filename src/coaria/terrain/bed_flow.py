"""Flow of the load of a tipped dump-truck bed: it slides on the floor, its slopes fall by their angle
to the horizontal, and it leaves under the tailgate. Exact ledger.

Depth-averaged flow along the bed with one speed per row of cells across it (the form of the
Savage-Hutter equations): gravity along the floor, friction of the soil on steel, active earth
pressure from the slope of the surface, momentum carried upwind. The tailgate is hinged at its
top edge and hangs plumb, so a bed tipped by t opens a gap of 2 H sin(t / 2) (H: its height).

Pure NumPy, no simulator imports.
"""
from __future__ import annotations

import numpy as np

from coaria.terrain.resistance import soil_strength
from coaria.terrain.vessel import VesselLoad

GRAVITY = 9.81
LEVEL_TIP = 0.02  # rad, a bed tipped less than this is level
RELAX_SWEEPS, RELAX_RATE = 4, 0.3  # slopes per step
# highest speeds in cells per step, to the rear and to the front: together no more than a cell holds
CFL = (0.9, 0.1)
THIN = 1e-6  # m, a thinner layer has no momentum of its own
MAX_SLOPE = 1.4  # rad, steepest surface towards the rear, in the frame of the bed


class BedFlow:
    """The motion of `load` (`VesselLoad`; bed frame x forward, hinge at the rear).
    `tailgate`: height [m] of the tailgate."""

    def __init__(self, load: VesselLoad, tailgate: float) -> None:
        self.load, self.tailgate = load, float(tailgate)
        m = load.hf.material
        soil = soil_strength(m)
        self.repose = np.radians(m.repose_angle_deg)
        self.friction = float(np.tan(np.radians(soil.tool_friction_deg)))
        self.pressure = float(np.tan(np.pi / 4 - np.radians(soil.friction_deg) / 2) ** 2)
        self.stop()

    def stop(self) -> None:
        """The load is at rest."""
        self.speed = np.zeros(self.load.hf.nx + 1)  # m/s along x at the faces between the rows
        self._wet = np.zeros(self.load.hf.nx, bool)  # the faces (but the front wall) with soil

    def gap(self, tip: float) -> float:
        """Opening [m] under the tailgate of a bed tipped by `tip` rad."""
        return 2.0 * self.tailgate * float(np.sin(max(tip, 0.0) / 2.0))

    def step(self, tip: float, dt: float) -> tuple[np.ndarray, float]:
        """The load over `dt` in a bed tipped by `tip` rad. Returns what left over the rear edge
        by column across the bed [m3] and its speed along the floor [m/s, > 0 to the rear]."""
        hf = self.load.hf
        h = hf.height - hf.base
        self._accelerate(h.mean(1), tip, dt)
        out = self._move(h, self.gap(tip), dt)
        self._relax(h, tip)
        hf.height = hf.base + h
        hf.revision += 1
        return out, -float(self.speed[0])

    def _accelerate(self, depth: np.ndarray, tip: float, dt: float) -> None:
        """One explicit step of the speeds; the friction can stop the soil, not turn it back."""
        c = self.load.hf.cell
        sin, cos = np.sin(tip), np.cos(tip)
        at_face = np.append(depth[0], (depth[1:] + depth[:-1]) / 2)
        wet = at_face > THIN
        # soil that has just reached a face moves as fast as the soil behind it
        u = self.speed.copy()
        u[:-1] = np.where(wet & ~self._wet, np.minimum(u[1:], 0.0), u[:-1])
        self._wet = wet
        slope = np.zeros(len(u))
        slope[1:-1] = np.diff(depth) / c
        slope[0] = depth[0] / c  # nothing behind the rear edge holds the soil
        u = u - GRAVITY * (sin + self.pressure * cos * slope) * dt
        u = np.sign(u) * np.maximum(np.abs(u) - self.friction * GRAVITY * cos * dt, 0.0)
        ahead, behind = np.append(u[1:], u[-1]), np.append(u[0], u[:-1])
        u = u - dt * u * np.where(u < 0.0, ahead - u, u - behind) / c
        u[:-1][~wet] = 0.0
        u[-1] = 0.0  # the front wall
        self.speed = np.clip(u, -CFL[0] * c / dt, CFL[1] * c / dt)

    def _move(self, h: np.ndarray, gap: float, dt: float) -> np.ndarray:
        """Carry the soil along with the speeds; at the rear edge no thicker than `gap`."""
        c, u = self.load.hf.cell, self.speed
        q = np.zeros((len(u), h.shape[1]))  # m2/s through the faces
        q[1:-1] = np.where(u[1:-1, None] < 0.0, h[1:], h[:-1]) * u[1:-1, None]
        u[0] = min(u[0], 0.0)
        q[0] = np.minimum(h[0], gap) * u[0]
        h += (q[:-1] - q[1:]) * (dt / c)
        return -q[0] * dt * c

    def _relax(self, h: np.ndarray, tip: float) -> None:
        """Slopes along the bed steeper than the angle of repose to the horizontal fall, those
        across it as in a level bed. In a bed steeper than that angle no slope holds, how fast
        the soil goes is a matter of its sliding: only slopes against the tip fall."""
        c, phi = self.load.hf.cell, self.repose
        rear, front = -np.tan(min(phi + tip, MAX_SLOPE)) * c, np.tan(max(phi - tip, 0.0)) * c
        side = np.tan(phi) * c
        for _ in range(RELAX_SWEEPS):
            for lo, hi, least, most in ((h[:-1], h[1:], rear, front),
                                        (h[:, :-1], h[:, 1:], -side, side)):
                d = hi - lo
                f = (np.maximum(d - most, 0.0) + np.minimum(d - least, 0.0)) * RELAX_RATE
                f = np.clip(f, -RELAX_RATE * lo, RELAX_RATE * hi)
                lo += f
                hi -= f


__all__ = ["LEVEL_TIP", "BedFlow"]
