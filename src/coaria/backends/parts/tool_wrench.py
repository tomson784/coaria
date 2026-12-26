"""The force of a digging resistance model other than "simple" on the tool link of a dynamic
machine: one rule for every host.

- The resistance (cutting + passive part of the StepReport) acts at the cutting edge, against the
  low-passed direction of the edge velocity.
- Its size belongs to the edge speed after the tick, not before it (`resisting_force`). A tool
  whose joints are at their torque limit is a light body in front of a large force: with the speed
  before the tick, the force turns it back, vanishes, and returns when the joints push it on.
  A blocked tool creeps, it is not held. If the edge does move back for a tick, the force goes
  down from its last value and does not start again from zero.
- `clamp` (and `rise`, the largest value in this tick) limit the resistance only. The weight of
  the payload acts whole, at the centroid of the bucket profile.
- The vertical force of the soil wedge is logged by the model, it does not act here.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from coaria.terrain.heightfield import StepReport
from coaria.terrain.resistance import V_SMOOTH


@dataclass(frozen=True)
class ToolWrench:
    force: np.ndarray  # N, world, at the link origin
    torque: np.ndarray  # N m, world, about the link origin
    loads: list[tuple[np.ndarray, np.ndarray]]  # (point, force): edge, payload centroid
    resistance: float  # N, applied size of the resistance
    full: float  # N, the resistance without its factor near standstill
    clamped: bool  # `clamp` limits the resistance in this tick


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


def tool_wrench(rep: StepReport, edge: np.ndarray, centroid: np.ndarray, origin: np.ndarray,
                velocity: np.ndarray, velocity_last: np.ndarray, direction: np.ndarray,
                last: float, full_last: float, mass: float, dt: float, clamp: float,
                rise: float = np.inf) -> ToolWrench:
    """velocity, velocity_last: of the edge in this tick and the one before; direction: the same,
    low-passed. last, full_last: `resistance` and `full` of the tick before (N). mass: of the edge along
    `direction` (kg). clamp: largest resistance (N), 0: no limit; rise: largest resistance of this
    tick (N)."""
    weight = np.asarray(rep.force_weight, float)
    size = float(np.linalg.norm(np.asarray(rep.force_cut, float)
                                + np.asarray(rep.force_passive, float)))
    v, d = np.asarray(velocity, float), np.asarray(direction, float)
    d_len, v_len = float(np.linalg.norm(d)), float(np.linalg.norm(v))
    u = d / d_len if d_len > 1e-6 else np.zeros(3)
    along = float(v @ u)
    clamp = clamp if clamp > 0 else np.inf
    if along > 0.0:
        full = size * math.hypot(v_len, V_SMOOTH) / v_len
    else:  # the terrain gives no resistance in this tick
        full, rise = full_last, min(rise, last)
    applied = min(resisting_force(full, along, float(np.asarray(velocity_last, float) @ u), last,
                                  mass, dt), clamp, rise)
    resist = -applied * u
    torque = np.cross(edge - origin, resist) + np.cross(centroid - origin, weight)
    return ToolWrench(resist + weight, torque, [(edge, resist), (centroid, weight)], applied,
                      full, applied >= clamp)
