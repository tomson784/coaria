"""Tool-agnostic particle-patch lifecycle and vessel exchange (experimental, opt-in).

The wheel loader (`genesis_wl`) and the site machines (`genesis_site`, particle mode) share:

- `PatchTrigger` / `PatchLifecycle`: when to turn the patch region into particles and when to
  hand them back to T0. The decision only; the caller performs it (`GenesisParticlePatch`
  `activate` / `release`). The `edge_in_region` rule is the one of the wheel loader
  (`genesis_wl._granular_tick` before this module): activate when the tool point enters the
  region with the gate open (no T0 payload, material in the region), release when it leaves the
  region after having entered it or rises above the ceiling, then wait `cooldown_s`.
- `classify_none`: classifier for tools that carry nothing (dozer blade): every particle goes to
  the ground cell under it.
- `to_frame` / `to_world`: rigid transforms of (N, 3) points with a 4x4 pose.
- `vessel_hold_mask`, `vessel_to_particles`, `particles_to_vessel`: dump-truck bed <-> particles
  with the exact ledger (one particle = psize^3 of loose bulk volume, as in
  `coaria.terrain.granular`).
- `CutFeeder`: the hybrid "cut" scheme for one tool (T0 cut -> particles in the tool, settled
  particles -> T0, held particles -> T0 payload when the tool leaves the particle domain).
- `BladeFeeder`: the hybrid "cut" scheme for a dozer blade (the material in the band in front
  of the blade becomes particles in place, the particles it pushes stay particles, the ones it
  leaves behind go back to T0).

Pure Python + NumPy. No simulator imports.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np

from coaria.terrain.granular import (
    Conversion,
    GranularPatchSpec,
    Release,
    _footprint,
    bucket_fill_lattice,
    clamp_into_plates,
    columns_to_particles,
    cut_to_particles,
    plate_hold_volume,
)

TRIGGER_MODES = ("edge_in_region", "at_reset", "event")
ACTIVATE = "activate"
RELEASE = "release"


@dataclass(frozen=True, slots=True)
class PatchTrigger:
    """When a patch becomes particles and when it goes back to T0.

    region: (x0, y0, x1, y1) world m, the tool point is "inside" when x0 <= x <= x1 and
    y0 <= y <= y1 (closed box, as in the wheel loader). ceiling_z: release (and never activate)
    while the tool point is above this height (None: no ceiling). cooldown_s: wait after a
    release before the next activation. mode:
      - "edge_in_region": activate when the tool point is inside, below the ceiling, the cooldown
        has run out and the gate is open; release when it leaves the region after having entered
        it, or above the ceiling (wheel loader, backhoe).
      - "at_reset": the caller activates at reset (small pile / windrow); `tick` never
        activates, and releases with the same rule as "edge_in_region".
      - "event": activate on event "activate" (below the ceiling, cooldown run out, gate open),
        release on event "release" or above the ceiling (dump truck: tip start / settled)."""
    region: tuple[float, float, float, float]
    ceiling_z: float | None = None
    cooldown_s: float = 2.0
    mode: str = "edge_in_region"

    def __post_init__(self) -> None:
        if self.mode not in TRIGGER_MODES:
            raise ValueError(f"trigger mode must be one of {TRIGGER_MODES}, got {self.mode!r}")
        x0, y0, x1, y1 = self.region
        if not (x1 > x0 and y1 > y0):
            raise ValueError(f"invalid trigger region {self.region}")
        if self.cooldown_s < 0:
            raise ValueError("cooldown_s must be >= 0")

    def inside(self, p: np.ndarray) -> bool:
        x0, y0, x1, y1 = self.region
        return bool(x0 <= p[0] <= x1 and y0 <= p[1] <= y1)

    def above_ceiling(self, p: np.ndarray) -> bool:
        return self.ceiling_z is not None and bool(p[2] > self.ceiling_z)


class PatchLifecycle:
    """State of the trigger (entered flag, cooldown). `tick` returns the decision and assumes the
    caller performs it in the same tick: "activate" marks the region as entered (edge mode),
    "release" starts the cooldown."""

    def __init__(self, trigger: PatchTrigger) -> None:
        self.trigger = trigger
        self.entered = False
        self.cooldown = 0.0

    def reset(self) -> None:
        self.entered = False
        self.cooldown = 0.0

    def tick(self, dt: float, point: np.ndarray, active: bool,
             gate: bool | Callable[[], bool] = True, event: str | None = None) -> str | None:
        """One control tick. point: tool point (world m, e.g. the cutting edge). active: the
        patch currently holds particles. gate: extra activation condition, a bool or a callable
        evaluated only when every other activation condition holds (it may be costly). event:
        "activate" / "release" / None (used in "event" mode only)."""
        tr = self.trigger
        if event not in (None, ACTIVATE, RELEASE):
            raise ValueError(f"unknown event {event!r}")
        inside = tr.inside(point)
        ceiling = tr.above_ceiling(point)
        self.cooldown = max(0.0, self.cooldown - dt)
        if active:
            if tr.mode == "event":
                leave = event == RELEASE or ceiling
            else:
                self.entered |= inside
                leave = (self.entered and not inside) or ceiling
            if leave:
                self.entered = False
                self.cooldown = tr.cooldown_s
                return RELEASE
            return None
        if tr.mode == "at_reset":
            return None
        want = inside if tr.mode == "edge_in_region" else event == ACTIVATE
        if want and not ceiling and self.cooldown == 0.0 and (gate() if callable(gate) else gate):
            self.entered = tr.mode == "edge_in_region"
            return ACTIVATE
        return None


def classify_none(pos: np.ndarray) -> np.ndarray:
    """Classifier of a tool that carries nothing (dozer blade): no particle is held."""
    return np.zeros(len(np.asarray(pos).reshape(-1, 3)), bool)


def to_frame(pos_world: np.ndarray, T: np.ndarray) -> np.ndarray:
    """(N, 3) world points -> the frame whose 4x4 pose (frame -> world) is T."""
    T = np.asarray(T, np.float64)
    return (np.asarray(pos_world, np.float64).reshape(-1, 3) - T[:3, 3]) @ T[:3, :3]


def to_world(pos_local: np.ndarray, T: np.ndarray) -> np.ndarray:
    """(N, 3) points of the frame with 4x4 pose T (frame -> world) -> world."""
    T = np.asarray(T, np.float64)
    return np.asarray(pos_local, np.float64).reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]


def vessel_hold_mask(pos_world: np.ndarray, T_vessel: np.ndarray, box,
                     height: float = np.inf, tol: float = 0.0) -> np.ndarray:
    """Particles inside the vessel box. box = ((x0, x1), (y0, y1), floor_z) of the inner floor
    in the vessel frame (`VesselLoad`, `SiteMachineSpec.extra["vessel_box"]`); T_vessel: pose of
    the vessel frame in the world. Inside: x0 - tol <= x <= x1 + tol, same for y, and
    floor_z - tol <= z <= floor_z + height + tol (vessel frame). Non-finite rows are outside.
    Pure geometry (no walls are checked); used for the release split after a dump."""
    (x0, x1), (y0, y1), fz = box
    pb = to_frame(pos_world, T_vessel)
    fin = np.isfinite(pb).all(axis=1)
    q = np.where(fin[:, None], pb, 0.0)
    return fin & (q[:, 0] >= x0 - tol) & (q[:, 0] <= x1 + tol) & (q[:, 1] >= y0 - tol) \
        & (q[:, 1] <= y1 + tol) & (q[:, 2] >= fz - tol) & (q[:, 2] <= fz + height + tol)


def vessel_spec(vessel: Any, psize: float, budget: int, kind: str = "mpm",
                z_hi: float = 6.0) -> GranularPatchSpec:
    """Patch spec covering the whole vessel grid (vessel frame)."""
    h = vessel.hf
    return GranularPatchSpec(kind, (h.x0, h.y0, h.x0 + h.nx * h.cell, h.y0 + h.ny * h.cell),
                             float(vessel.floor), float(z_hi), float(psize), int(budget))


def vessel_to_particles(vessel: Any, psize: float, budget: int,
                        kind: str = "mpm") -> Conversion:
    """Turn the vessel load into lattice particles (positions in the vessel frame; the caller
    maps them to the world with `to_world` and gives them the bed velocity). Exactly
    `Conversion.volume` = N psize^3 leaves the vessel; the remainder (< psize^3 per vessel cell)
    stays in it. Raises ValueError, vessel untouched, if the load exceeds the budget."""
    return columns_to_particles(vessel.hf, vessel_spec(vessel, psize, budget, kind))


def particles_to_vessel(vessel: Any, pos_vessel: np.ndarray, psize: float) -> float:
    """Put particles (vessel frame, already classified as held, e.g. `vessel_hold_mask`) into
    the vessel load: psize^3 each, added to the vessel cell under the particle (indices clamped
    to the vessel grid, so a particle on a wall still counts). Coarse particles (psize > vessel
    cell): spread over the cells under the psize x psize footprint (centre clamped into the
    grid, area-overlap weights clipped to it and renormalised). Returns the volume added
    (= N psize^3, exact up to floating point). Non-finite rows raise ValueError (the caller
    classifies them as outside first)."""
    p = np.asarray(pos_vessel, np.float64).reshape(-1, 3)
    if not np.isfinite(p).all():
        raise ValueError("non-finite particle positions cannot go into the vessel")
    if len(p) == 0:
        return 0.0
    h = vessel.hf
    vp = psize ** 3
    add = np.zeros_like(h.height)
    if psize > h.cell * (1 + 1e-9):
        x = np.clip(p[:, 0], h.x0, h.x0 + h.nx * h.cell)
        y = np.clip(p[:, 1], h.y0, h.y0 + h.ny * h.cell)
        I, J, W = _footprint(x, y, h, psize)
        np.add.at(add, (I.ravel(), J.ravel()), W.ravel() * (vp / h.cell_area))
    else:
        i = np.clip(np.floor((p[:, 0] - h.x0) / h.cell).astype(np.int64), 0, h.nx - 1)
        j = np.clip(np.floor((p[:, 1] - h.y0) / h.cell).astype(np.int64), 0, h.ny - 1)
        np.add.at(add, (i, j), vp / h.cell_area)
    h.height += add
    h.revision += 1
    return len(p) * vp


SPAWN_MODES = ("bucket", "cut")


class CutFeeder:
    """Hybrid "cut" scheme for one digging tool.

    While armed, the T0 cut of the tool becomes particles (`HeightfieldTerrain.cut_sink`,
    `cut_exclusive`: what is not turned into particles is pushed ahead by T0, never put into
    the T0 payload). `refresh` (terrain rate) merges the particles that reached the T0 surface
    and refreshes the in-tool volume; `disarm` turns the held particles into the T0 payload
    (the tool is about to leave the particle domain).

    patch: a particle patch with `spawn`, `merge`, `release_held`, `update`, `free_slots`,
    `in_bucket_volume`, `spec` (`GenesisParticlePatch`). geom: the tool's BucketGeometry.
    spawn: "bucket" = on a lattice inside the tool from the back wall (past the lattice the
    cut location; moved inside the plates, `clamp_into_plates`, when the geometry has a
    `plate_lip_xz`), "cut" = where the material was cut. in_domain: callable(N x 3 world)
    -> bool mask of positions the particle solver accepts (outside ones stay with T0).

    carry (coarse particles): with psize^3 large against the cut of one tick (0.008 m^3 at
    psize 0.2), floor(cut / psize^3) is often 0 and, with `cut_exclusive`, the cut not turned
    into particles is pushed ahead: up to all of the dig is lost to the bucket. With carry on,
    the sink takes the whole cut (bounded by the room left in the tool), spawns
    floor(taken / psize^3) particles and puts what was not spawned back onto the cut cells in
    proportion to what each lost (the top of the slab stays in T0): the remainder (< psize^3)
    plus any position `in_domain` rejected or the spawn did not take (computed from the count
    actually spawned). The tool cuts it again
    on the next tick together with the new cut, so it is never lost and the ledger stays exact
    at all times (the remainder is T0 ground volume, not hidden state: `terrain.dynamic_volume`
    keeps being exactly the active particles, `GenesisParticlePatch.check`). If the tool lifts
    away first, the remainder simply stays on the ground. `self.carry`: m^3 put back on the last
    tick (telemetry), `self.carried`: total m^3 put back since `reset`. The terrain reports
    the net cut: `StepReport.cut_volume` / `contact_depth` exclude what the sink put back (so
    the re-cut of the carry is not counted twice, nor drives the cutting force up). carry=None (default):
    on when psize > the terrain cell, off otherwise (psize <= cell: unchanged behaviour); the
    carry is never used when the room or the free slots, not the cut, bound the spawn.
    Pure NumPy; the patch is duck-typed."""

    def __init__(self, patch: Any, geom: Any, spawn: str = "bucket",
                 in_domain: Callable[[np.ndarray], np.ndarray] | None = None,
                 carry: bool | None = None) -> None:
        if spawn not in SPAWN_MODES:
            raise ValueError(f"spawn must be one of {SPAWN_MODES}, got {spawn!r}")
        self.patch = patch
        self.geom = geom
        self.spawn = spawn
        self.in_domain = in_domain
        self.armed = False
        self.pending = 0.0  # m^3 spawned since the last in-tool refresh
        # m^3 this tool holds (set by `refresh`, or by the caller when several tools share
        # one patch and `patch.in_bucket_volume` counts them all)
        self.held_volume = 0.0
        self.phase = 0
        self.use_carry = carry
        self.carry = 0.0  # m^3 put back onto the cut cells on the last tick (in T0)
        self.carried = 0.0  # total m^3 put back since reset
        self._lattice = None
        self._plate_cap: float | None = None  # plate_hold_volume(geom), see `sink`
        self._terrain: Any = None
        # pose -> pose whose velocity the spawned particles get (None: the tool pose as is; a
        # kinematic machine sets a "calm" one that drops the velocity of a pose jump)
        self.calm: Callable[[Any], Any] | None = None

    def reset(self, terrain: Any | None = None) -> None:
        self.armed = False
        self.pending = 0.0
        self.held_volume = 0.0
        self.carry = self.carried = 0.0
        self.phase = 0
        if terrain is not None:
            self._unhook(terrain)

    def _unhook(self, terrain: Any) -> None:
        if getattr(terrain.cut_sink, "__self__", None) is self:
            terrain.cut_sink, terrain.cut_exclusive = None, False

    def arm(self, terrain: Any) -> None:
        self.armed = True
        self.pending = 0.0
        self._terrain = terrain
        terrain.cut_sink, terrain.cut_exclusive = self.sink, True

    def disarm(self, terrain: Any, hold: Callable[[np.ndarray], np.ndarray]):
        """Held particles -> T0 payload; T0 takes the cut again (and with it any carry left on
        the cut cells). Returns the Release."""
        rel = self.patch.release_held(terrain, hold)
        self.armed = False
        self.carry = 0.0
        self._unhook(terrain)
        return rel

    def refresh(self, terrain: Any, hold: Callable[[np.ndarray], np.ndarray]) -> None:
        """Terrain rate: settled particles -> T0, then the in-tool volume / display refresh."""
        self.patch.merge(terrain, hold)
        self.patch.update(terrain, hold)
        self.held_volume = self.patch.in_bucket_volume
        self.pending = 0.0

    def sink(self, dv: float, geom: Any, pose: Any) -> float:
        """`HeightfieldTerrain.cut_sink` (set by `arm`): spawn the cut as particles, up to the
        bucket capacity minus what the tool holds and the free slots. Reads the cut cells from
        `terrain.last_cut`. The capacity is the T0 one (`terrain.last_capacity`); for a geometry
        whose plates have their own lip (`plate_lip_xz`: the backhoe buckets) it is bounded by
        `plate_hold_volume`, and spawn positions past the lattice are moved inside the plates
        (`clamp_into_plates`, 2026-12-19). Other tools (cad_wl, ...) are unchanged. Returns the
        volume taken: spawned * psize^3 (exact), plus with the carry (class doc) the remainder
        put back onto the cut cells."""
        terrain = self._terrain
        self.carry = 0.0
        if terrain.last_cut is None:
            return 0.0
        i0, j0, removed, new_h = terrain.last_cut
        pt = self.patch
        ps = pt.spec.psize
        vp = ps ** 3
        # plates with their own lip (the backhoe buckets: T0's profile_xz closes over the pin
        # bosses, well past the plates): the T0 capacity, but never more than the plate outline
        # holds (`plate_hold_volume`); past it the held volume cannot reach the room while
        # digging and the feeder would overfill the bucket. Other tools keep the T0 capacity.
        bounded = getattr(geom, "plate_lip_xz", None) is not None
        cap = terrain.last_capacity
        if bounded:
            if self._plate_cap is None:
                self._plate_cap = plate_hold_volume(geom)
            cap = min(cap, self._plate_cap)
        room = max(cap - self.held_volume - self.pending, 0.0)
        avail = min(dv, room)
        n_cut = int(np.floor(avail / vp * (1 + 1e-12)))
        free = pt.free_slots()
        n_max = min(n_cut, free)
        carry = self.use_carry if self.use_carry is not None else ps > terrain.cell * (1 + 1e-9)
        carry = carry and room >= vp and n_cut < free
        n = 0
        if n_max > 0:
            self.phase += 1
            pos = cut_to_particles(terrain, i0, j0, removed, new_h, ps, n_max, phase=self.phase)
            if self.spawn == "bucket":
                if self._lattice is None:
                    self._lattice = bucket_fill_lattice(geom, ps)
                k0 = round((self.held_volume + self.pending) / vp)
                lat = self._lattice[k0:k0 + len(pos)]
                R = np.asarray(pose.rotation)
                if len(lat):  # deepest free slots first; the cut location only past the lattice
                    pos[:len(lat)] = pose.origin + lat @ R.T
                if bounded and len(pos) > len(lat):  # past the lattice: the cut location, moved inside
                    rest = (pos[len(lat):] - pose.origin) @ R  # the plates (clamp_into_plates)
                    pos[len(lat):] = pose.origin + clamp_into_plates(rest, geom, ps) @ R.T
            if self.in_domain is not None:
                pos = pos[self.in_domain(pos)]
            vel = (self.calm(pose) if self.calm is not None else pose).velocity
            n = pt.spawn(terrain, pos, vel)
            self.pending += n * vp
        # carry: what was cut but not spawned (the sub-particle remainder and any positions the
        # solver rejected or the spawn did not take) goes back onto the cut cells (<= the cut)
        rest = max(avail - n * vp, 0.0) if carry else 0.0
        if rest > 0.0:
            self._put_back(terrain, i0, j0, removed, rest)
        return n * vp + rest

    def _put_back(self, terrain: Any, i0: int, j0: int, removed: np.ndarray,
                  vol: float) -> None:
        """Return `vol` m^3 (<= the cut) onto the cut cells in proportion to their removed
        height (T0 ground volume, exact up to floating point)."""
        r = np.maximum(np.asarray(removed, np.float64), 0.0)
        tot = float(r.sum())
        if tot <= 0.0:
            return
        a, b = r.shape
        terrain.height[i0:i0 + a, j0:j0 + b] += r * (vol / (tot * terrain.cell ** 2))
        self.carry = vol
        self.carried += vol


def blade_hold_behind(geom: Any, behind: float = 0.05) -> float:
    """`BladeFeeder.hold_behind` for a blade whose particle proxy lies on the drawn face
    (`BucketGeometry.blade_face_xz`): `behind` plus the depth of the blade behind its cutting
    edge (blade frame x, the forward axis at zero pitch: edge x - the rearmost x of the T0
    envelope `profile_xz`, or of the face if that lies further back; cad_dozer 0.32 m, so
    0.37 m). The particles in the hollow of the face lie over the ground behind the edge
    (up to 0.185 m on cad_dozer); when the blade is raised they drop and spread back under
    it. With the band ending just behind the face (0.235 m, 2026-12-19) the first ones that
    passed it merged into their T0 cell, which buried (centre below the T0 surface) the held
    0.05 m particles sharing that 0.1 m cell; the merges ran forward through the whole
    windrow at the raise (~10.4 s instead of the reverse, ~12.6 s) and the still armed
    feeder converted the merged material again (converted 2.6 -> 5.0 m^3). Under the blade
    nothing is left behind: the particles it passes over leave the band behind its back.
    Without a face (the provisional chord proxy lies in front of the edge): `behind`."""
    face = getattr(geom, "blade_face_xz", None)
    if not face:
        return behind
    back = min(float(np.min(np.asarray(face)[:, 0])),
               float(np.min(np.asarray(geom.profile_xz)[:, 0])))
    return behind + max(float(geom.edge_xz[0]) - back, 0.0)


class BladeFeeder:
    """Hybrid "cut" scheme for a dozer blade.

    Why not `CutFeeder`: the T0 envelope of a blade (`BucketGeometry.profile_xz`, mode "push")
    lies BEHIND the moldboard face (blade frame x 0 .. 0.32 m on cad_dozer), so the T0 cut is
    material the blade body passes through; particles spawned there sit behind the proxy plates
    and are left behind. A blade carries nothing (no room, no bucket lattice): what it moves is
    the material in front of its face. So, while armed:

    - `convert` (terrain rate): the T0 material in the band in front of the blade face (along
      the horizontal blade axis s in [-`behind`, `ahead`] from the cutting edge, across the
      blade width + `side`, inside `region`) and ABOVE the cutting-edge level (never below the
      base) becomes particles in place, at rest (`cut_to_particles` on the slab, as for a cut);
      exactly n psize^3 leaves T0, n bounded by the free slots and the solver domain; what is
      not spawned (the sub-particle remainder, rejected positions) is put back onto the slab
      cells in proportion to what each lost (as the `CutFeeder` carry). The particles the blade
      pushes therefore always rest on bare ground (the solver floor), never inside T0 material
      (Genesis particles do not collide with T0).
    - `hold_fn`: the particles the blade is pushing are "held" (not merged into T0): in front of
      the face (s in [-`hold_behind`, `ahead` + `hold_extra`], |lateral| <= width / 2 + side + psize,
      below the blade top + 1 m) and not sunk into T0 (centre at or above the T0 surface under
      it). Everything else that touches T0 merges into it (`GenesisParticlePatch.merge`): the
      berm left behind when the blade lifts or backs out, material spilled past the blade ends,
      particles pushed past the band into T0 material ahead.
    - `disarm`: nothing goes to a payload (the blade has none); the particles settle by `merge`.

    T0 still runs the blade's own `interact` (push mode): it only finds what `convert` left
    (the remainders) and pushes it ahead as before, where the next `convert` picks it up.
    patch: duck-typed (`spawn`, `free_slots`, `spec`), the `GenesisParticlePatch` of the site.
    geom: the blade's BucketGeometry (edge_xz, lip_xz, width); poses are 4x4 tool-link frames
    (the frame of geom). in_domain: callable(N x 3 world) -> bool mask of positions the solver
    accepts. Pure NumPy."""

    def __init__(self, patch: Any, geom: Any, region: tuple[float, float, float, float],
                 in_domain: Callable[[np.ndarray], np.ndarray] | None = None,
                 ahead: float = 1.5, behind: float = 0.05, side: float = 0.1,
                 hold_extra: float = 0.5, hold_behind: float | None = None) -> None:
        if not (ahead > 0 and behind >= 0 and side >= 0 and hold_extra >= 0):
            raise ValueError("BladeFeeder: ahead > 0, behind / side / hold_extra >= 0")
        if hold_behind is not None and hold_behind < 0:
            raise ValueError("BladeFeeder: hold_behind >= 0")
        x0, y0, x1, y1 = region
        if not (x1 > x0 and y1 > y0):
            raise ValueError(f"invalid region {region}")
        self.patch = patch
        self.geom = geom
        self.region = tuple(float(v) for v in region)
        self.in_domain = in_domain
        self.ahead, self.behind, self.side, self.hold_extra = ahead, behind, side, hold_extra
        # hold band behind the cutting edge (default `behind`): with the proxy on the drawn
        # face, the depth of the blade (`blade_hold_behind`)
        self.hold_behind = behind if hold_behind is None else float(hold_behind)
        self.spawn = "front"  # report only (the profile's spawn is not used for a blade)
        self.armed = False
        self.pending = 0.0  # CutFeeder interface (the site refresh resets it)
        self.held_volume = 0.0  # m^3 in front of the blade at the last refresh (set by caller)
        self.carry = 0.0  # m^3 put back onto the slab cells by the last convert
        self._terrain: Any = None
        self.clear_totals()

    def clear_totals(self) -> None:
        """At the start of an episode."""
        self.phase = 0
        self.carried = 0.0
        self.converted = 0.0  # m^3 turned into particles
        self.n_converted = 0

    def reset(self, terrain: Any | None = None) -> None:
        """Disarm. The totals (`converted`, `n_converted`, `carried`) stay: the site calls this
        before its final ledger (`SiteSimulator.release_patch`)."""
        self.armed = False
        self.pending = self.held_volume = self.carry = 0.0

    def arm(self, terrain: Any) -> None:
        self.armed = True
        self._terrain = terrain

    def disarm(self, terrain: Any, hold: Callable[[np.ndarray], np.ndarray] | None = None
               ) -> Release:
        """Stop converting. A blade holds no payload: returns an empty Release; the particles
        left in front of it merge into T0 as they touch it."""
        self.armed = False
        return Release()

    def _frame(self, T: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
        """(cutting edge world point, horizontal forward unit, lateral unit, blade top z)."""
        T = np.asarray(T, np.float64)
        g = self.geom
        e = T[:3, :3] @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]]) + T[:3, 3]
        lip = T[:3, :3] @ np.array([g.lip_xz[0], 0.0, g.lip_xz[1]]) + T[:3, 3]
        f = T[:2, 0].copy()
        n = float(np.hypot(*f))
        f = f / n if n > 1e-9 else np.array([1.0, 0.0])
        return e, f, np.array([-f[1], f[0]]), float(max(lip[2], e[2]))

    def _band(self, terrain: Any, T: np.ndarray, ahead: float, extra: float
              ) -> tuple[int, int, np.ndarray, float] | None:
        """(i0, j0, cell mask of the window, edge level) of the band in front of the blade,
        clipped to the region (cell centres inside it); None if empty."""
        e, f, lat, _ = self._frame(T)
        half = self.geom.width / 2 + self.side + extra
        corners = np.array([e[:2] + a * f + b * lat for a in (-self.behind, ahead)
                            for b in (-half, half)])
        x0, y0, x1, y1 = self.region
        lo = np.maximum(corners.min(0), (x0, y0))
        hi = np.minimum(corners.max(0), (x1, y1))
        c = terrain.cell
        i0 = max(int(np.floor((lo[0] - terrain.x0) / c)), 0)
        i1 = min(int(np.ceil((hi[0] - terrain.x0) / c)) + 1, terrain.nx)
        j0 = max(int(np.floor((lo[1] - terrain.y0) / c)), 0)
        j1 = min(int(np.ceil((hi[1] - terrain.y0) / c)) + 1, terrain.ny)
        if i1 <= i0 or j1 <= j0:
            return None
        X, Y = np.meshgrid(terrain.xs[i0:i1], terrain.ys[j0:j1], indexing="ij")
        dx, dy = X - e[0], Y - e[1]
        s_ = dx * f[0] + dy * f[1]
        w_ = np.abs(dx * lat[0] + dy * lat[1])
        m = (s_ >= -self.behind) & (s_ <= ahead) & (w_ <= half) & (X >= x0) & (X <= x1) \
            & (Y >= y0) & (Y <= y1)
        if not m.any():
            return None
        return i0, j0, m, float(e[2])

    def convert(self, terrain: Any, T: np.ndarray) -> int:
        """Armed only: T0 material above the cutting-edge level in the band in front of the
        blade (pose T) -> particles in place, at rest. Returns the number spawned; the ledger
        stays exact (class doc)."""
        self.carry = 0.0
        if not self.armed:
            return 0
        band = self._band(terrain, T, self.ahead, 0.0)
        if band is None:
            return 0
        i0, j0, m, ze = band
        a, b = m.shape
        h = terrain.height[i0:i0 + a, j0:j0 + b]
        floor = np.maximum(terrain.base[i0:i0 + a, j0:j0 + b], ze)
        removed = np.where(m, np.maximum(h - floor, 0.0), 0.0)
        vp = self.patch.spec.psize ** 3
        total = float(removed.sum()) * terrain.cell ** 2
        n_max = min(int(np.floor(total / vp * (1 + 1e-12))), int(self.patch.free_slots()))
        if n_max <= 0:
            return 0
        bottom = h - removed
        self.phase += 1
        pos = cut_to_particles(terrain, i0, j0, removed, bottom, self.patch.spec.psize, n_max,
                               phase=self.phase)
        if self.in_domain is not None and len(pos):
            pos = pos[self.in_domain(pos)]
        if len(pos) == 0:
            return 0
        terrain.height[i0:i0 + a, j0:j0 + b] = bottom
        n = int(self.patch.spawn(terrain, pos, None))
        rest = total - n * vp
        if rest > 0.0:  # the remainder (< psize^3 unless slots / domain bound n) goes back
            terrain.height[i0:i0 + a, j0:j0 + b] += removed * (rest / total)
            self.carry = rest
            self.carried += rest
        terrain.revision += 1
        self.converted += n * vp
        self.n_converted += n
        return n

    def hold_fn(self, terrain: Any, T: np.ndarray) -> Callable[[np.ndarray], np.ndarray]:
        """Classifier (world positions -> bool) of the particles the blade at pose T is pushing
        (class doc); nothing is held while disarmed."""
        if not self.armed:
            return classify_none
        e, f, lat, top = self._frame(T)
        ps = self.patch.spec.psize
        half = self.geom.width / 2 + self.side + ps
        s_max = self.ahead + self.hold_extra

        def held(p: np.ndarray) -> np.ndarray:
            p = np.asarray(p, np.float64).reshape(-1, 3)
            fin = np.isfinite(p).all(axis=1)
            q = np.where(fin[:, None], p, 0.0)
            dx, dy = q[:, 0] - e[0], q[:, 1] - e[1]
            s_ = dx * f[0] + dy * f[1]
            w_ = np.abs(dx * lat[0] + dy * lat[1])
            i = np.floor((q[:, 0] - terrain.x0) / terrain.cell).astype(np.int64)
            j = np.floor((q[:, 1] - terrain.y0) / terrain.cell).astype(np.int64)
            on = fin & (i >= 0) & (i < terrain.nx) & (j >= 0) & (j < terrain.ny)
            under = np.full(len(q), np.inf)
            under[on] = terrain.height[i[on], j[on]]
            return on & (s_ >= -self.hold_behind) & (s_ <= s_max) & (w_ <= half) \
                & (q[:, 2] <= top + 1.0) & (q[:, 2] >= under)
        return held

    def summary(self) -> dict:
        return {"converted_m3": self.converted, "n_converted": self.n_converted,
                "carried_m3": self.carried, "ahead_m": self.ahead, "behind_m": self.behind,
                "side_m": self.side, "hold_extra_m": self.hold_extra,
                "hold_behind_m": self.hold_behind}


__all__ = ["ACTIVATE", "RELEASE", "SPAWN_MODES", "TRIGGER_MODES", "BladeFeeder", "CutFeeder",
           "PatchLifecycle", "PatchTrigger", "blade_hold_behind",
           "classify_none", "particles_to_vessel", "to_frame", "to_world", "vessel_hold_mask",
           "vessel_spec", "vessel_to_particles"]
