"""Digging resistance of a tool on the T0 heightfield: the force the soil puts on the tool.

`HeightfieldTerrain(..., resistance=NAME or object)` chooses the model (`DiggingResistance`). A
model only reads the terrain and returns forces; heights, payload and the volume ledger do not
depend on it. The payload weight is added by the terrain, the same for every model.

- `SimpleResistance` ("simple", the default): proportional to the height removed per tick, plus
  the Rankine passive pressure on a full buried bucket or a blade.
- `WedgeResistance` ("wedge"): a trial soil wedge in front of the tool on the height profile
  ahead (the earth-moving equation, docs/references.md [13]), with a speed term, the penetration
  of the cutting edge or the teeth, the friction of the soil in a part-filled bucket and the
  shear of soil lifted by an edge moving up.

All soil and edge values are uncalibrated. NumPy, and numba where it can be imported (the same bits).
"""
from __future__ import annotations

import os
from collections.abc import Callable
from dataclasses import dataclass, field
from functools import lru_cache
from typing import TYPE_CHECKING, Any, Protocol, runtime_checkable

import numpy as np

if TYPE_CHECKING:
    from coaria.terrain.heightfield import (
        BucketGeometry,
        BucketPose,
        FirmSoil,
        HeightfieldTerrain,
        Material,
        StepReport,
    )

GRAVITY = 9.81
FILTER_TAU = 0.1  # s, low-pass of the resistance and of the speed into the opening
V_SMOOTH = 0.05  # m/s, the force falls to zero below about this edge speed
EDGE_THICKNESS = 0.03  # m, cutting edge or teeth (uncalibrated; the edge term is proportional)

# wedge model
SLICES = 5  # across the tool width
SAMPLES = 16  # points of the profile ahead, the edge included ...
NEAR_SAMPLES = (3, 5)  # ... of which up to SLUMP_X, and from there up to SLUMP_FIT_X
TRIAL_ANGLES = 16
LOOK_AHEAD = (1.0, 6.0)  # m, limits of 5 x the depth
SLUMP_X = 0.3  # m, the surface nearer than this has slumped to the edge ...
SLUMP_FIT_X = 0.9  # m, ... and is replaced by the line through the surface from there to here
RAKE_MIN = np.radians(15.0)  # flatter plates count as this
WEDGE_SUM_MAX = np.radians(145.0)  # rake + phi + delta: a steeper plate carries a dead soil wedge
TRIAL_MIN, TRIAL_MAX, TRIAL_GAP = np.radians((6.0, 85.0, 3.0))  # failure plane, gap to 180 deg
DEPTH_MIN = 1e-3  # m, no force below this depth
EDGE_DEPTH_MAX = 1.5  # m, depth limit of the bearing pressure on the edge
SPEED_MAX = 3.0  # m/s, limit of the speed term
PHI_MAX_DEG = 60.0  # largest internal friction angle the wedge can use


@dataclass(frozen=True, slots=True)
class SoilStrength:
    """Shear strength of a material for the wedge model and `bed_flow`. Uncalibrated values."""

    friction_deg: float  # phi, internal friction angle (not the angle of repose in general)
    tool_friction_deg: float  # delta, soil on the steel of the tool or bed
    cohesion: float = 0.0  # c, Pa
    adhesion: float = 0.0  # ca, Pa, soil on the tool
    edge_factor: float = 1.0  # scale of the edge penetration term


def soil_strength(material: Material) -> SoilStrength:
    """`material.strength`, or without one: phi = angle of repose (at most PHI_MAX_DEG),
    delta = 2/3 phi, no cohesion and no adhesion."""
    if material.strength is not None:
        return material.strength
    phi = min(material.repose_angle_deg, PHI_MAX_DEG)
    return SoilStrength(phi, 2.0 * phi / 3.0)


@dataclass
class ResistanceParts:
    """Force of a model on the tool and what it is made of (for logs; never in an Observation).

    `cut` and `passive` are world vectors. The sizes below are of the wedge model (0 with
    another one), low-passed and for the present direction of motion, `vertical` too: |cut| =
    `total` x `low_speed`. `push`, `lift` and `forward` give the resistance to an edge moving in any
    other direction (`against`)."""

    cut: np.ndarray = field(default_factory=lambda: np.zeros(3))  # N, world
    passive: np.ndarray = field(default_factory=lambda: np.zeros(3))  # N, world
    wedge: float = 0.0  # N, soil wedge in front of the tool
    speed: float = 0.0  # N, accelerating the soil
    edge: float = 0.0  # N, penetration of the edge or the teeth
    fill: float = 0.0  # N, soil sliding into a part-filled bucket
    breakout: float = 0.0  # N, soil sheared off by an edge moving up
    low_speed: float = 0.0  # 0..1, factor of the force near standstill
    vertical: float = 0.0  # N, up; of the wedge and the adhesion on the plate, not in `cut`
    depth: float = 0.0  # m, surface above the edge
    edge_depth: float = 0.0  # m, the same for the edge term: without a berm ahead of a blade
    rake: float = 0.0  # rad, working plate to the horizontal
    failure_angle: float = 0.0  # rad, failure plane to the horizontal (mean of the slices)
    push: float = 0.0  # N, horizontal resistance to an edge moving straight into the opening
    lift: float = 0.0  # N, downward resistance to an edge moving straight up
    forward: np.ndarray = field(default_factory=lambda: np.zeros(3))  # unit, horizontal, into it

    @property
    def total(self) -> float:
        """N, of the horizontal parts and the breakout, which acts down."""
        return float(np.hypot(self.wedge + self.speed + self.edge + self.fill, self.breakout))

    def against(self, direction: np.ndarray) -> np.ndarray:
        """Resistance (N, world) to an edge moving along `direction` (any length), without the
        factor near standstill. The horizontal part acts against `forward` and the breakout down,
        each with its own share of the direction: soil in front of a tool that turns up does not
        press it down."""
        d = np.asarray(direction, float)
        n = float(np.linalg.norm(d))
        if n < 1e-9:
            return np.zeros(3)
        out = -self.push * max(float(d @ self.forward), 0.0) / n * self.forward
        out[2] -= self.lift * max(float(d[2]), 0.0) / n
        return out


# log columns of ResistanceParts -> (unit, meaning). Forces: of the last physics tick
PART_COLUMNS: dict[str, tuple[str, str]] = {
    "R_wedge_kN": ("kN", "soil wedge in front of the tool"),
    "R_speed_kN": ("kN", "accelerating the soil"),
    "R_edge_kN": ("kN", "penetration of the cutting edge or the teeth"),
    "R_fill_kN": ("kN", "soil sliding into a part-filled bucket"),
    "R_breakout_kN": ("kN", "soil sheared off by an edge moving up"),
    "R_low_speed": ("-", "factor near standstill, of every part of the digging force"),
    "R_vertical_kN": ("kN", "vertical part of the wedge (+ up), not in the digging force"),
    "R_depth_m": ("m", "surface above the edge"),
    "R_edge_depth_m": ("m", "the same for the edge term: without a berm ahead of a blade"),
    "R_rake_deg": ("deg", "working plate to the horizontal"),
    "R_failure_deg": ("deg", "failure plane to the horizontal"),
}


def part_values(p: ResistanceParts | None) -> list[float]:
    """The values of PART_COLUMNS, all 0 without a tool interaction (None)."""
    p = p or ResistanceParts()
    return [p.wedge / 1e3, p.speed / 1e3, p.edge / 1e3, p.fill / 1e3, p.breakout / 1e3,
            p.low_speed, p.vertical / 1e3, p.depth, p.edge_depth, float(np.degrees(p.rake)),
            float(np.degrees(p.failure_angle))]


@runtime_checkable
class DiggingResistance(Protocol):
    """A digging resistance model. It keeps nothing between calls: what one tool needs from tick
    to tick is in the state object of `new_state` (one per tool, also on a shared terrain).

    Per tick the terrain calls `observe` before it cuts, then `force` after cut, fill and spill.
    `force` finds the low-passed cut depth and front height in `terrain.depth_filtered` and
    `terrain.surcharge_filtered`. Neither call may change the terrain, the pose or the report.
    """

    name: str

    def new_state(self) -> Any: ...
    def observe(self, terrain: HeightfieldTerrain, geom: BucketGeometry,
                pose: BucketPose) -> Any: ...
    def force(self, terrain: HeightfieldTerrain, geom: BucketGeometry, pose: BucketPose,
              report: StepReport, ahead: Any, state: Any, dt: float) -> ResistanceParts: ...


class SimpleResistance:
    """F_cut = cut_resistance * width * depth + fill_resistance * payload_volume, opposite to
    the edge velocity (depth: per-tick cut depth, low-passed with tau 0.1 s), smoothed near zero
    speed. A full bucket pushed into the pile, or a blade, adds the Rankine passive pressure on
    its front. References: docs/references.md [9] (passive pressure). Provisional values."""

    name = "simple"

    def new_state(self) -> None:
        return None

    def observe(self, terrain, geom, pose) -> None:
        return None

    def force(self, terrain, geom, pose, report, ahead, state, dt) -> ResistanceParts:
        m = terrain.material
        f_cut, f_pas = np.zeros(3), np.zeros(3)
        v = pose.velocity
        speed = float(np.linalg.norm(v))
        if terrain.depth_filtered > 1e-4:
            mag = m.cut_resistance * geom.width * terrain.depth_filtered \
                + m.fill_resistance * terrain.payload_volume
            f_cut -= mag * v / np.sqrt(speed * speed + 0.05 ** 2)
        # 0.5 * Kp * rho * g * H^2 * width, opposing the horizontal edge motion
        hs = terrain.surcharge_filtered
        if hs > 1e-3:
            sphi = np.sin(np.radians(m.repose_angle_deg))
            kp = (1 + sphi) / (1 - sphi)
            mag_s = 0.5 * kp * m.density * 9.81 * hs * hs * geom.width
            vh = np.array([v[0], v[1], 0.0])
            sh = float(np.linalg.norm(vh))
            f_pas -= mag_s * vh / np.sqrt(sh * sh + 0.05 ** 2)
        return ResistanceParts(cut=f_cut, passive=f_pas)


# ---------------------------------------------------------------------------- wedge model
@dataclass(frozen=True, slots=True)
class ToolShape:
    """What the wedge model uses of a tool; angles at zero link rotation (`tool_shape`)."""

    width: float  # m
    forward: float  # +1 / -1: side of the link x axis the opening (or the blade) faces
    opening_height: float  # m, edge to lip
    floor_angle: float  # rad, rake of the floor plate (a blade: of its lower face)
    opening_angle: float  # rad, rake of the plane edge - lip (a blade: of its lower face)
    side_area: float  # m^2, struck side profile
    edge_width: float  # m, all teeth, or the whole edge
    push: bool  # a blade


@lru_cache(maxsize=64)
def tool_shape(geom: BucketGeometry) -> ToolShape:
    edge, lip = np.asarray(geom.edge_xz, float), np.asarray(geom.lip_xz, float)
    prof = np.asarray(geom.profile_xz, float)
    opening = lip - edge
    normal = np.array([opening[1], -opening[0]])
    if normal @ (0.5 * (edge + lip) - prof.mean(0)) < 0:
        normal = -normal
    forward = 1.0 if normal[0] > 0 else -1.0

    def rake(q: np.ndarray) -> float:  # of a plate running from the edge along q
        return float(np.arctan2(q[1], -forward * q[0]))

    push = geom.mode == "push"
    if push:  # chord of the lowest 0.3 m of the face
        face = np.asarray(geom.blade_face_xz, float) if geom.blade_face_xz \
            else np.stack([edge, lip])
        dist = np.hypot(*(face - edge).T)
        far = np.flatnonzero(dist >= 0.3)
        floor = opening = face[far[0] if len(far) else int(np.argmax(dist))] - edge
    else:  # along the outline both ways from the edge; the way turned from the opening
        dist = np.hypot(*(prof - edge).T)
        reach = min(0.4 * float(np.ptp(prof[:, 0])), float(dist.max()))
        start, n, best = int(np.argmin(dist)), len(prof), -1.0
        for step in (-1, 1):
            k = next(j % n for j in range(start + step, start + step * (n + 1), step)
                     if dist[j % n] >= reach)
            q = prof[k] - edge
            turn = abs(float(np.arctan2(q[0] * opening[1] - q[1] * opening[0], q @ opening)))
            if turn > best:
                best, floor = turn, q
    floor_angle, opening_angle = rake(floor), rake(opening)
    if geom.rake_deg is not None:
        floor_angle = float(np.radians(geom.rake_deg))
        if push:  # one face
            opening_angle = floor_angle
    edge_width = geom.edge_width
    if edge_width is None:
        edge_width = sum(y1 - y0 for _, y0, y1 in geom.tooth_plates_xz) or geom.width
    return ToolShape(float(geom.width), forward, float(np.hypot(*(lip - edge))), floor_angle,
                     opening_angle, geom.struck_capacity / geom.width, float(edge_width), push)


@dataclass(slots=True)
class SoilAhead:
    """Soil in front of the edge before the cut: h (slices, points) is the height of the surface
    above the edge at the distances x (points; x[0] = 0) along `forward` (horizontal, unit).
    firm: the same up to the top of the firm soil, near the edge only; None: all soil is loose."""

    x: np.ndarray
    h: np.ndarray
    forward: np.ndarray
    firm: np.ndarray | None = None


def forward_direction(geom: BucketGeometry, rotation: np.ndarray) -> np.ndarray:
    """Horizontal unit direction in which the tool digs: perpendicular to the edge, towards the
    side its opening (or blade face) has at zero curl. It does not turn round with the curl."""
    f = np.array([rotation[1, 1], -rotation[0, 1]])
    return f * (tool_shape(geom).forward / max(float(np.hypot(f[0], f[1])), 1e-9))


def undo_slump(x: np.ndarray, h: np.ndarray) -> np.ndarray:
    """The surface at the edge as if the cut face had not slumped: the line through the surface
    0.3-0.9 m ahead, extended back; at most the largest height read in the first 0.3 m, at least
    the height read (x[0], the column in the cut itself, is not read).

    Limit: where the ground falls away ahead, the largest height is the one of the first point,
    one cell ahead, so the depth reads too low by about cell x slope. That is much in a shallow
    cut on coarse cells."""
    near = x <= SLUMP_X
    near[1] = True
    top = h[:, near][:, 1:].max(1)
    fit = (x > SLUMP_X) & (x <= SLUMP_FIT_X)
    if fit.sum() < 2:
        fit = np.argsort(np.abs(x - 0.5 * (SLUMP_X + SLUMP_FIT_X)))[:3]
    xm = float(x[fit].mean())
    dx = x[fit] - xm
    slope = (h[:, fit] * dx).sum(1) / float((dx * dx).sum())
    line = (h[:, fit].mean(1) - slope * xm)[:, None] + slope[:, None] * x[near][None]
    out = h.copy()
    out[:, near] = np.maximum(np.minimum(line, top[:, None]), h[:, near] * (x[near] > 0))
    return out


def bearing_factors(phi: float) -> tuple[float, float]:
    """(Nq, Nc) of a strip footing (Prandtl, Reissner), phi in rad."""
    t = float(np.tan(phi))
    nq = float(np.exp(np.pi * t) * np.tan(np.pi / 4 + phi / 2) ** 2)
    return nq, (nq - 1.0) / t if t > 1e-6 else 2.0 + np.pi


def solve_wedge(x: np.ndarray, h: np.ndarray, rake: float, phi: float, delta: float, c: float,
                ca: float, gamma: float, plate_area: float = np.inf, side_width: float = 0.0,
                n_angles: int = TRIAL_ANGLES) -> tuple[np.ndarray, np.ndarray]:
    """Least force of a soil wedge on a plate, per slice: (P in N per m width, failure angle).

    x (N,) from 0, h (S, N) >= 0: surface above the edge. rake, phi, delta in rad; c, ca in Pa;
    gamma in N/m^3. The surface is level beyond the profile, so every trial plane reaches it.
    plate_area: limit of the area of the soil above the plate (m^2). side_width > 0: adds the
    friction and cohesion on the two side faces of the wedge of a tool this wide."""
    a = rake + delta + phi
    hi = min(np.pi - a - TRIAL_GAP, TRIAL_MAX)
    b = np.linspace(min(TRIAL_MIN, hi / 2), hi, n_angles)
    tan_b = np.tan(b)
    k = _nb()
    if k is not None and side_width <= 0 and len(x) <= 128:
        # the trigonometry stays NumPy: that of numba can differ in the last bit
        return k[1](x, h, b, tan_b, np.sin(a + b), np.sin(phi + b), np.cos(b),
                    np.cos(rake + phi + b), float(np.tan(rake)), float(np.sin(rake)),
                    float(np.cos(phi)), float(c), float(ca), float(gamma), float(plate_area))
    g = h[:, None, :] - x[None, None, :] * tan_b[None, :, None]  # slices, angles, points
    above = np.logical_and.accumulate(g > 0, axis=2)  # until the plane leaves the soil
    dx = np.diff(x)
    g0, g1 = g[:, :, :-1], g[:, :, 1:]
    whole = above[:, :, 1:]
    last = above[:, :, :-1] & ~whole
    frac = np.where(last, g0 / np.where(last, g0 - g1, 1.0), 0.0)
    area = ((whole * 0.5 * (g0 + g1) + 0.5 * last * g0 * frac) * dx).sum(2)
    exit_x = ((whole + frac) * dx).sum(2)
    rest = np.where(above[:, :, -1], g[:, :, -1], 0.0)  # level surface beyond the profile
    area += 0.5 * rest * rest / tan_b
    exit_x += rest / tan_b
    d = h[:, 0]
    area += np.clip(0.5 * d * d / np.tan(rake), 0.0, plate_area)[:, None]
    s = np.sin(a + b)
    p = (gamma * area * np.sin(phi + b) + c * exit_x / np.cos(b) * np.cos(phi)
         - ca * d[:, None] * np.cos(rake + phi + b) / np.sin(rake)) / s
    if side_width > 0:  # earth pressure at rest, mean depth d / 3
        tau = gamma * (1.0 - np.sin(phi)) * d / 3.0 * np.tan(phi) + c
        p += 2.0 * area * tau[:, None] * np.cos(phi) / s / side_width
    k = p.argmin(1)
    return p[np.arange(len(k)), k], b[k]


@dataclass
class WedgeState:
    """Low-pass values of one tool."""

    speed_in: float = 0.0  # m/s, into the opening
    sizes: np.ndarray = field(default_factory=lambda: np.zeros(6))  # N: wedge .. breakout, vertical


@dataclass(frozen=True)
class WedgeResistance:
    """Trial soil wedge on the profile ahead of the tool, plus speed, edge, fill and breakout.

    Resistance: u_f (wedge + speed + edge + fill) horizontally, against the opening, and
    u_z breakout downwards, with the direction u of the edge velocity: u_f into the opening, u_z
    up, both 0 when negative. So there is none while the tool backs away, moves along its edge or
    goes straight down. A bucket's plate turns from the floor to the plane edge - lip as it fills,
    and so does its friction from steel to soil. Rakes below 15 deg count as 15 deg: a flat floor
    plate has no angle effect."""

    edge_thickness: float = EDGE_THICKNESS  # m, of a tool without its own
    side_faces: bool = False  # soil also shears at the two sides of the wedge

    name = "wedge"

    def new_state(self) -> WedgeState:
        return WedgeState()

    def observe(self, terrain: HeightfieldTerrain, geom: BucketGeometry,
                pose: BucketPose) -> SoilAhead:
        """The profile ahead on the present heights. A slice ends at the border of the grid (its
        last height goes on level), and soil is counted down to `terrain.base` at most. While the
        edge is in ground that can be dug (`HeightfieldTerrain.open_ground`), the ground around
        it counts as the same soil: it resists too, although nothing cuts it."""
        base = terrain.base
        if terrain.diggable is not None:
            e = pose.origin + pose.rotation @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
            i = int(np.floor((e[0] - terrain.x0) / terrain.cell))
            j = int(np.floor((e[1] - terrain.y0) / terrain.cell))
            if 0 <= i < terrain.nx and 0 <= j < terrain.ny and terrain.diggable[i, j]:
                base = np.where(terrain.diggable, base, -np.inf)
                base.flags.writeable = False  # as `HeightfieldTerrain.base`
        x, h, fwd = self._profile(terrain, terrain.height, base, geom, pose)
        if terrain.firm is None:
            return SoilAhead(x, h, fwd)
        # the points near the edge are the same ones: only the far ones depend on the heights
        firm = self._profile(terrain, terrain.firm, base, geom, pose)[1]
        return SoilAhead(x, h, fwd, firm[:, :1 + sum(NEAR_SAMPLES)])

    @staticmethod
    def _profile(t: HeightfieldTerrain, height: np.ndarray, base: np.ndarray,
                 geom: BucketGeometry, pose: BucketPose) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """x, h and forward of `SoilAhead` under the surface `height`, down to `base`."""
        R = pose.rotation
        ex, ey, ez = pose.origin + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
        fwd = forward_direction(geom, R)
        y = ((np.arange(SLICES) + 0.5) / SLICES - 0.5) * geom.width
        x0, y0 = ex + y * R[0, 1], ey + y * R[1, 1]
        k = _nb()
        if k is not None:
            got = k[0](height, base, x0, y0, float(fwd[0]), float(fwd[1]), float(ez), t.x0,
                       t.y0, t.cell)
            if got[2]:
                return got[0], got[1], fwd

        def surface(dist: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
            """Soil above the edge (linear between the cell centres), and inside the grid."""
            u = (x0[:, None] + dist * fwd[0] - t.x0) / t.cell
            w = (y0[:, None] + dist * fwd[1] - t.y0) / t.cell
            ok = (u >= 0) & (u < t.nx) & (w >= 0) & (w < t.ny)
            i, j = np.floor(u - 0.5), np.floor(w - 0.5)
            fi, fj = u - 0.5 - i, w - 0.5 - j
            i, j = i.astype(int), j.astype(int)
            i0, i1 = np.clip(i, 0, t.nx - 1), np.clip(i + 1, 0, t.nx - 1)
            j0, j1 = np.clip(j, 0, t.ny - 1), np.clip(j + 1, 0, t.ny - 1)

            def soil(a: np.ndarray, b: np.ndarray) -> np.ndarray:
                return height[a, b] - np.maximum(base[a, b], ez)
            h = (1 - fi) * ((1 - fj) * soil(i0, j0) + fj * soil(i0, j1)) \
                + fi * ((1 - fj) * soil(i1, j0) + fj * soil(i1, j1))
            return np.where(ok, h, 0.0), ok

        step = 1.01 * t.cell
        reach = min(max(5.0 * float(surface(np.array([step]))[0].max()), LOOK_AHEAD[0]),
                    LOOK_AHEAD[1])
        # the points undo_slump reads do not move with the reach: a higher surface reads deeper
        n0, n1 = NEAR_SAMPLES
        if step < SLUMP_X:
            near = np.concatenate([np.linspace(step, SLUMP_X, n0),
                                   np.linspace(SLUMP_X, SLUMP_FIT_X, n1 + 1)[1:]])
        else:  # coarse cells
            near = np.linspace(step, 3.0 * step, n0 + n1)
        far = np.linspace(near[-1], max(reach, near[-1] + t.cell), SAMPLES - n0 - n1)
        x = np.concatenate([[0.0], near, far[1:]])
        h, ok = surface(x)
        ok[:, 0] = True
        if not ok.all():  # hold the last height inside; a slice that starts outside is empty
            last = np.maximum.accumulate(np.where(np.logical_and.accumulate(ok, axis=1),
                                                  np.arange(SAMPLES), 0), axis=1)
            h = np.where(last > 0, np.take_along_axis(h, last, axis=1), 0.0)
        return x, np.maximum(undo_slump(x, h), 0.0), fwd

    def sizes(self, geom: BucketGeometry, rotation: np.ndarray, material: Material,
              ahead: SoilAhead, payload: float, speed_in: float,
              firm: FirmSoil | None = None) -> ResistanceParts:
        """The sizes of the parts without any low-pass: wedge, speed, edge, fill and vertical for an
        edge moving straight into the opening at `speed_in`, breakout for one moving straight up (so
        `total` is not the force of any motion). `force` sets `cut`. Soil ahead that is partly
        `firm` has the cohesion and the density of both, by their shares near the edge; the edge
        itself is in the firm soil once this reaches 0.1 m above it. Soil in the bucket is
        loose."""
        out = ResistanceParts()
        tool, soil = tool_shape(geom), soil_strength(material)
        h = ahead.h
        out.depth = d = float(h[:, 0].mean())
        if d <= DEPTH_MIN:
            return out
        # the berm a blade pushes is the wedge's, not the edge's. A bucket goes into the pile
        # itself: the ground behind the pile says nothing about its edge
        out.edge_depth = d_e = float(h.min(1).mean()) if tool.push else d
        phi, delta = np.radians(soil.friction_deg), np.radians(soil.tool_friction_deg)
        density = material.density
        gamma = density * GRAVITY
        c, ca, fill, plate_area = soil.cohesion, soil.adhesion, 0.0, np.inf
        mu = float(np.tan(delta))
        if not tool.push:  # soil above the lip slides over the bucket
            h = np.minimum(h, tool.opening_height)
            fill = min(max(payload / max(geom.struck_capacity, 1e-9), 0.0), 1.0)
            delta = delta + fill * (phi - delta)
            ca = ca + fill * (c - ca)
            plate_area = tool.side_area
        gamma_load, c_edge, gamma_edge = gamma, c, gamma
        if ahead.firm is not None and firm is not None:
            near = h[:, :ahead.firm.shape[1]]  # of a bucket: up to its lip
            part = np.minimum(ahead.firm, near)
            share = float(part.sum()) / float(near.sum())
            at_edge = min(float(part[:, 0].mean()) / 0.1, 1.0)
            c, c_edge = (c + s * (firm.cohesion - c) for s in (share, at_edge))
            density *= 1.0 + share * (firm.swell - 1.0)
            gamma, gamma_edge = density * GRAVITY, gamma * (1.0 + at_edge * (firm.swell - 1.0))
        out.rake = rake = self.rake(tool, rotation, fill, phi, delta)
        p, b = solve_wedge(ahead.x, h, rake, phi, delta, c, ca, gamma, plate_area,
                           tool.width if self.side_faces else 0.0)
        w = tool.width / len(p)
        d0 = h[:, 0]
        stick = ca * float(d0.sum()) * w
        sin_rd, cos_rd = np.sin(rake + delta), np.cos(rake + delta)
        out.wedge = max(float(p.sum()) * w * sin_rd + stick / np.tan(rake), 0.0)
        v = min(max(speed_in, 0.0), SPEED_MAX)
        inertia = float((d0 * np.cos(phi) * np.sin(rake)
                         / (np.sin(rake + b) * np.sin(rake + delta + phi + b))).sum()) \
            * density * v * v * w
        out.speed = max(inertia * sin_rd, 0.0)
        out.vertical = stick - (float(p.sum()) * w + inertia) * cos_rd
        out.failure_angle = float(b.mean())
        nq, nc = bearing_factors(phi)
        q_e = gamma_edge * min(d_e, EDGE_DEPTH_MAX) * nq + c_edge * nc * min(d_e / 0.1, 1.0)
        thickness = self.edge_thickness if geom.edge_thickness is None else geom.edge_thickness
        out.edge = soil.edge_factor * thickness * tool.edge_width * q_e
        d = float(d0.mean())
        over_plate = min(max(0.5 * d * d / np.tan(rake), 0.0), plate_area)
        if not tool.push:  # the payload behind the soil that is already in the wedge
            out.fill = (1.0 - fill) * mu * gamma_load * max(payload - over_plate * tool.width, 0.0)
        # upwards: a vertical front face and two side faces of the soil above the plate
        length = min(max(d / np.tan(rake), 0.0), plate_area / max(d, DEPTH_MIN))
        shear = c * d + 0.5 * (1.0 - np.sin(phi)) * gamma * d * d * np.tan(phi)
        out.breakout = float(shear * (tool.width + 2.0 * length))
        return out

    @staticmethod
    def rake(tool: ToolShape, rotation: np.ndarray, fill: float, phi: float,
             delta: float) -> float:
        """Working plate to the horizontal (rad): a blade's face, or between a bucket's floor
        (empty) and its opening plane (full); held within 15 deg .. 145 deg - phi - delta."""
        R = rotation
        n = max(float(np.hypot(R[1, 1], R[0, 1])), 1e-9)
        nose_down = tool.forward * float(np.arctan2(
            -R[2, 0], (R[0, 0] * R[1, 1] - R[1, 0] * R[0, 1]) / n))
        plate = tool.floor_angle + fill * (tool.opening_angle - tool.floor_angle)
        return float(min(max(plate + nose_down, RAKE_MIN), WEDGE_SUM_MAX - phi - delta))

    def force(self, terrain, geom, pose, report, ahead, state, dt) -> ResistanceParts:
        """Low-passed sizes, for the edge velocity."""
        v = np.asarray(pose.velocity, float)
        speed = float(np.linalg.norm(v))
        v_in = float(v[:2] @ ahead.forward)
        a = min(dt / FILTER_TAU, 1.0)
        state.speed_in += a * (max(v_in, 0.0) - state.speed_in)
        out = self.sizes(geom, pose.rotation, terrain.material, ahead, terrain.payload_volume,
                         state.speed_in, terrain.firm_soil)
        now = np.array([out.wedge, out.speed, out.edge, out.fill, out.breakout, out.vertical])
        state.sizes = state.sizes + a * (now - state.sizes)
        into = max(v_in, 0.0) / speed if speed > 0 else 0.0
        up = max(float(v[2]), 0.0) / speed if speed > 0 else 0.0
        out.wedge, out.speed, out.edge, out.fill = (float(s) * into for s in state.sizes[:4])
        out.breakout, out.vertical = float(state.sizes[4]) * up, float(state.sizes[5]) * into
        smooth = float(np.sqrt(speed * speed + V_SMOOTH ** 2))
        out.low_speed = speed / smooth
        out.push, out.lift = float(state.sizes[:4].sum()), float(state.sizes[4])
        out.forward = np.array([*ahead.forward, 0.0])
        out.cut = out.low_speed * out.against(v)
        return out


# ---------------------------------------------------------------------------- numba kernels
# The profile ahead (`WedgeResistance.observe`) and the trial wedges (`solve_wedge`) compiled:
# the same operations in the same order as the NumPy code above, so the same bits. The switches are
# those of the terrain (heightfield.py): COARIA_TERRAIN_KERNEL=numpy, or no numba.
_NB: dict = {}


def _nb():
    """(profile, wedge), or None: NumPy is forced or numba is missing."""
    if os.environ.get("COARIA_TERRAIN_KERNEL", "").lower() == "numpy":
        return None
    if "k" not in _NB:
        _NB["k"] = _compile()
    return _NB["k"]


def warm_up() -> None:
    """Compile the kernels, or load them from the cache, now instead of at the first dig."""
    k = _nb()
    if k is None:
        return
    base = np.zeros((8, 8))
    base.flags.writeable = False  # as `HeightfieldTerrain.base`
    row = np.zeros(SLICES)
    k[0](np.ones((8, 8)), base, row, row, 1.0, 0.0, 0.0, 0.0, 0.0, 0.1)
    solve_wedge(np.arange(3.0), np.ones((2, 3)), 0.5, 0.5, 0.3, 0.0, 0.0, 1.0)


def _compile():
    try:
        from numba import njit
    except ImportError:  # optional: the NumPy code
        return None
    from coaria.numba_cache import cache_ok
    opts = {"cache": cache_ok(warm_up, __name__), "nogil": True, "error_model": "numpy"}
    n0, n1 = NEAR_SAMPLES
    n_near, n_far = n0 + n1, SAMPLES - n0 - n1

    @njit(**opts)
    def lin(out, at, start, stop, n, skip):  # pragma: no cover - compiled
        """np.linspace(start, stop, n)[skip:] into out[at:]."""
        step = (stop - start) / (n - 1)
        for i in range(skip, n):
            out[at + i - skip] = stop if i == n - 1 else i * step + start

    @njit(**opts)
    def soil(height, base, ez, i, j):  # pragma: no cover - compiled
        b = base[i, j]
        return height[i, j] - (max(b, ez))

    @njit(**opts)
    def surface(height, base, ox, oy, fx, fy, ez, tx, ty, cell, dist):  # pragma: no cover
        """(soil above the edge, inside the grid) of `observe`, at one point."""
        nx, ny = height.shape
        u = (ox + dist * fx - tx) / cell
        w = (oy + dist * fy - ty) / cell
        if not (u >= 0 and u < nx and w >= 0 and w < ny):
            return 0.0, False
        i, j = np.floor(u - 0.5), np.floor(w - 0.5)
        fi, fj = u - 0.5 - i, w - 0.5 - j
        i0, i1 = max(int(i), 0), min(int(i) + 1, nx - 1)
        j0, j1 = max(int(j), 0), min(int(j) + 1, ny - 1)
        return ((1 - fi) * ((1 - fj) * soil(height, base, ez, i0, j0)
                            + fj * soil(height, base, ez, i0, j1))
                + fi * ((1 - fj) * soil(height, base, ez, i1, j0)
                        + fj * soil(height, base, ez, i1, j1))), True

    @njit(**opts)
    def profile(height, base, x0, y0, fx, fy, ez, tx, ty, cell):  # pragma: no cover - compiled
        """`observe` after the points of the edge: (x, h, done); done is False where the line of
        `undo_slump` needs the NumPy code (very coarse cells)."""
        ns = len(x0)
        step = 1.01 * cell
        top = -np.inf
        for s in range(ns):
            top = max(top, surface(height, base, x0[s], y0[s], fx, fy, ez, tx, ty, cell, step)[0])
        reach = min(max(5.0 * top, LOOK_AHEAD[0]), LOOK_AHEAD[1])
        x = np.zeros(SAMPLES)
        if step < SLUMP_X:
            lin(x, 1, step, SLUMP_X, n0, 0)
            lin(x, 1 + n0, SLUMP_X, SLUMP_FIT_X, n1 + 1, 1)
        else:
            lin(x, 1, step, 3.0 * step, n_near, 0)
        end = x[n_near]
        lin(x, 1 + n_near, end, max(reach, end + cell), n_far, 1)
        h = np.empty((ns, SAMPLES))
        near = x <= SLUMP_X
        near[1] = True
        fit = (x > SLUMP_X) & (x <= SLUMP_FIT_X)
        nf = fit.sum()
        if nf < 2 or nf >= 8:
            return x, h, False
        xm = 0.0
        for i in range(SAMPLES):
            if fit[i]:
                xm += x[i]
        xm = xm / nf
        sq = 0.0
        for i in range(SAMPLES):
            if fit[i]:
                sq += (x[i] - xm) * (x[i] - xm)
        for s in range(ns):
            inside = True
            for i in range(SAMPLES):
                v, ok = surface(height, base, x0[s], y0[s], fx, fy, ez, tx, ty, cell, x[i])
                inside = inside and (ok or i == 0)
                # outside: the last height goes on level; a slice that starts outside is empty
                h[s, i] = v if inside else (h[s, i - 1] if i > 1 else 0.0)
            top, mean, slope = -np.inf, 0.0, 0.0
            for i in range(SAMPLES):
                if near[i] and i > 0:
                    top = max(top, h[s, i])
                if fit[i]:
                    mean += h[s, i]
                    slope += h[s, i] * (x[i] - xm)
            slope = slope / sq
            mean = mean / nf - slope * xm
            for i in range(SAMPLES):
                if near[i]:
                    read = h[s, i] if x[i] > 0 else 0.0
                    h[s, i] = max(min(mean + slope * x[i], top), read)
                h[s, i] = max(h[s, i], 0.0)
        return x, h, True

    @njit(**opts)
    def total(a, n):  # pragma: no cover - compiled
        """a[:n].sum() in the order of NumPy (n <= 128)."""
        if n < 8:
            r = 0.0
            for i in range(n):
                r += a[i]
            return r
        r0, r1, r2, r3, r4, r5, r6, r7 = a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]
        i = 8
        while i < n - n % 8:
            r0 += a[i]
            r1 += a[i + 1]
            r2 += a[i + 2]
            r3 += a[i + 3]
            r4 += a[i + 4]
            r5 += a[i + 5]
            r6 += a[i + 6]
            r7 += a[i + 7]
            i += 8
        r = ((r0 + r1) + (r2 + r3)) + ((r4 + r5) + (r6 + r7))
        while i < n:
            r += a[i]
            i += 1
        return r

    @njit(**opts)
    def wedge(x, h, b, tan_b, sin_ab, sin_pb, cos_b, cos_rpb, tan_rake, sin_rake, cos_phi,
              c, ca, gamma, plate_area):  # pragma: no cover - compiled
        """`solve_wedge` without side faces, from the angles b and the sines and cosines."""
        ns, n = h.shape
        force, angle = np.empty(ns), np.empty(ns)
        da, de = np.empty(n - 1), np.empty(n - 1)
        for s in range(ns):
            d = h[s, 0]
            plate = min(max(0.5 * d * d / tan_rake, 0.0), plate_area)
            best, best_p = 0, np.inf
            for k in range(len(b)):
                g0 = d - x[0] * tan_b[k]
                above = g0 > 0
                for i in range(n - 1):
                    g1 = h[s, i + 1] - x[i + 1] * tan_b[k]
                    dx = x[i + 1] - x[i]
                    if above and g1 > 0:
                        da[i], de[i] = 0.5 * (g0 + g1) * dx, dx
                    elif above:  # the plane leaves the soil here
                        frac = g0 / (g0 - g1)
                        da[i], de[i] = 0.5 * g0 * frac * dx, frac * dx
                        above = False
                    else:
                        da[i], de[i] = 0.0, 0.0
                    g0 = g1
                rest = g0 if above else 0.0
                area = total(da, n - 1) + 0.5 * rest * rest / tan_b[k]
                exit_x = total(de, n - 1) + rest / tan_b[k]
                area += plate
                p = (gamma * area * sin_pb[k] + c * exit_x / cos_b[k] * cos_phi
                     - ca * d * cos_rpb[k] / sin_rake) / sin_ab[k]
                if p < best_p:
                    best, best_p = k, p
            force[s], angle[s] = best_p, b[best]
        return force, angle

    return profile, wedge


RESISTANCE_MODELS: dict[str, Callable[[], DiggingResistance]] = {
    SimpleResistance.name: SimpleResistance, WedgeResistance.name: WedgeResistance}


def resistance_model(model: str | DiggingResistance) -> DiggingResistance:
    """The model of a name in RESISTANCE_MODELS, or `model` itself if it is one."""
    if isinstance(model, str):
        if model not in RESISTANCE_MODELS:
            raise ValueError(f"unknown digging resistance {model!r} "
                             f"(one of {', '.join(RESISTANCE_MODELS)})")
        return RESISTANCE_MODELS[model]()
    if isinstance(model, type) or not isinstance(model, DiggingResistance):
        raise TypeError("resistance must be a name or an object with name, new_state, observe "
                        "and force (coaria.terrain.resistance.DiggingResistance)")
    return model


__all__ = ["EDGE_THICKNESS", "PART_COLUMNS", "RESISTANCE_MODELS", "DiggingResistance", "ResistanceParts",
           "SimpleResistance", "SoilAhead", "SoilStrength", "ToolShape", "WedgeResistance",
           "WedgeState", "part_values", "resistance_model", "soil_strength", "tool_shape"]
