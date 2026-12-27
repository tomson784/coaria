"""The force of a digging resistance model other than "simple" on the tool link of a dynamic
machine: one rule for every host.

- The resistance acts at the cutting edge. Its size and direction belong to the low-passed
  direction of the edge velocity (`ResistanceParts.against`): the horizontal part stays horizontal
  and the breakout acts down, however the edge turns.
- Its size belongs to the edge speed after the tick, not before it (`resisting_force`). A tool
  whose joints are at their torque limit is a light body in front of a large force: with the speed
  before the tick, the force turns it back, vanishes, and returns when the joints push it on.
  A blocked tool creeps, it is not held. If the edge does move back for a tick, the force goes
  down from its last value and does not start again from zero.
- `clamp` (and `rise`, the largest growth in this tick) limit the resistance only. The weight of
  the payload acts whole, at the centroid of the bucket profile.
- The vertical force of the soil wedge is logged by the model, it does not act here.
"""
from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from coaria.terrain.resistance import V_SMOOTH, ResistanceParts


@dataclass(frozen=True)
class ToolWrench:
    force: np.ndarray  # N, world, at the link origin
    torque: np.ndarray  # N m, world, about the link origin
    loads: list[tuple[np.ndarray, np.ndarray]]  # (point, force): edge, payload centroid
    resistance: float  # N, applied size of the resistance
    clamped: bool  # `clamp` limits the resistance in this tick


def _cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """np.cross of two vectors, the same bits in a fraction of its time."""
    ax, ay, az = a.tolist()
    bx, by, bz = b.tolist()
    return np.array([ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx])


def resisting_force(full: float, speed: float, speed_last: float, last: float, mass: float,
                    dt: float) -> float:
    """The resistance full * v / sqrt(v^2 + V_SMOOTH^2) (N) at the speed v that a body of `mass`
    has at the end of the tick under it. What else drives the body is taken from its last tick:
    speed_last -> speed under the resistance `last`. At a steady speed it is the resistance at that
    speed, whatever the mass. A mass below the true one delays changes of the force: a body that
    is suddenly blocked is then turned back for some ticks, the longer the smaller the mass."""
    free = 2.0 * speed - speed_last + last * dt / mass  # end speed without a resistance
    if free <= 0.0 or full <= 0.0:
        return 0.0
    k, lo, hi = full * dt / mass, 0.0, free
    for _ in range(40):  # v + k v / sqrt(v^2 + V_SMOOTH^2) rises with v
        v = 0.5 * (lo + hi)
        if v + k * v / math.hypot(v, V_SMOOTH) < free:
            lo = v
        else:
            hi = v
    return (free - 0.5 * (lo + hi)) * mass / dt


def tool_wrench(parts: ResistanceParts | None, weight: np.ndarray, edge: np.ndarray,
                centroid: np.ndarray, origin: np.ndarray, velocity: np.ndarray,
                velocity_last: np.ndarray, direction: np.ndarray, last: float,
                mass: float | Callable[[np.ndarray], float], dt: float, clamp: float,
                rise: float = np.inf) -> ToolWrench:
    """parts: of the model in this tick, None without a tool on the terrain. weight: of the payload
    (N, world). velocity, velocity_last: of the edge in this tick and the one before; direction:
    the same, low-passed. last: `resistance` of the tick before (N). mass: of the edge (kg), or a
    function of the unit direction of the resistance that gives it; called only when there is a
    resistance above 1 N. clamp: largest resistance (N), 0: no limit; rise: largest growth of it in
    this tick (N)."""
    weight, v = np.asarray(weight, float), np.asarray(velocity, float)
    pull = np.zeros(3) if parts is None else parts.against(direction)
    full = float(np.linalg.norm(pull))
    applied, limit = 0.0, clamp if clamp > 0 else np.inf
    if full > 0.0:
        u = -pull / full
        along = float(v @ u)
        if along <= 0.0:  # moving back: no growth
            rise = 0.0
        if callable(mass):  # reading it is slow; a smaller resistance does not depend on it
            mass = mass(u) if max(full, last) > 1.0 else 1.0
        applied = min(resisting_force(full, along, float(np.asarray(velocity_last, float) @ u),
                                      last, mass, dt), limit, last + rise)
        pull = -applied * u
    torque = _cross(edge - origin, pull) + _cross(centroid - origin, weight)
    return ToolWrench(pull + weight, torque, [(edge, pull), (centroid, weight)], applied,
                      applied >= limit)
