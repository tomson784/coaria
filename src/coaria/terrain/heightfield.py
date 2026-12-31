"""T0 terrain: heightfield as the single bulk-material ledger plus a scalar bucket payload.

NumPy, with optional numba kernels for the hot loops (see "numba kernels" below; numba is
imported lazily, only when available: COARIA_TERRAIN_KERNEL=numpy forces the NumPy code).
No simulator imports. Mass accounting:

    total_volume = cell_area * sum(height - base) + payload + dynamic + outside

`dynamic_volume` is bulk volume currently carried by simulator particles (e.g. the rigid grain
pool, T1);
`outside_volume` records material deposited outside the grid so nothing disappears silently.
All volumes are loose soil. Firm (undisturbed) soil is optional (`add_pile(firm=True)`): it lies
between `base` and `firm`, loose soil between `firm` and `height`, and 1 m^3 of it counts, and is
cut, as `FirmSoil.swell` m^3 of loose soil:

    total_volume = cell_area * (sum(height - base) + (swell - 1) * sum(firm - base)) + ...

Nothing turns loose soil into firm soil. Code that lowers `height` must lower `firm` with it.
Tools dig down to `base`. Flat ground is `base` itself, so only the soil on it can be dug, unless
`open_ground` makes a part of it diggable: there `base` is the bottom of that soil, and
`ground_level` stays the height of the ground around it. Machines stand on `ground_level` or
higher (`support_heights_at`), so they do not go down into a pit, unless `enter_pits` lets them.
Hooks `cut_sink` / `spill_sink` let a particle layer take part of the cut / spilled volume; the
part they do not take is handled by the heightfield as before (no double counting).
This is an operability model (scoop / carry / dump), not a soil-mechanics model. The force on the
tool is a separate, exchangeable model (terrain/resistance.py) that only reads the heights.
References: docs/references.md [1] [2] [6] (heightfield + dynamic soil only where the tool
works, after AGX Terrain and OperaSim-PhysX; no voxels, failure wedge or aggregate bodies
here) and docs/algorithms.md section 12.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from functools import lru_cache

import numpy as np

from coaria.core.naming import check_relaxation, renamed_fields
from coaria.terrain.resistance import (
    DiggingResistance,
    ResistanceParts,
    SoilStrength,
    resistance_model,
)
from coaria.terrain.resistance import warm_up as warm_up_resistance

GRAIN_SHAPES = ("angular", "clod")
# Soil that lands no deeper than this (m) below the ground lands on the ground, not in a pit
LANDING_DEPTH = 0.1
# Smallest rigid grain diameter (m): the hollow-bucket plates are 5 cm thick and a substep is
# 5 ms; smaller grains risk tunnelling through them.
MIN_GRAIN_DIAMETER = 0.06


@dataclass(frozen=True, slots=True)
class GrainSpec:
    """Rigid grains of the T1 pool: the representative dynamic layer of a material.

    A grain of radius r (uniform in diameter / 2) has the convex shape `shape` scaled by r. The
    bulk volume it carries in the ledger is its solid volume / (1 - porosity); the solid volume is
    the exact hull volume of its shape (unit radius, from the mesh) x r^3, or, with
    `legacy_shape_factor` f, f x the sphere volume (the earlier coarse_rock, kept bit for bit).
    The rigid density defaults to the bulk density / (1 - porosity), so the rigid mass equals the
    ledger mass of the grain; `rho` overrides it (coarse_rock: 2650 kg/m^3, rock solid).
    Provisional, illustrative values (not calibrated).
    """

    diameter: tuple[float, float]  # m, (min, max)
    porosity: float = 0.0  # packing porosity of the pile a grain stands for (not in-grain):
    # ledger bulk volume = solid volume / (1 - porosity)
    friction: float = 0.9  # Genesis rigid friction coefficient
    shape: str = "angular"  # "angular" (jittered, flattened hull) | "clod" (rounded lump)
    rho: float | None = None  # kg/m^3 of the rigid body; None = bulk density / (1 - porosity)
    legacy_shape_factor: float | None = None  # solid = f x sphere volume (coarse_rock legacy)
    # cohesion / viscous damping between grains (terrain/grain_cohesion.py; Genesis has none): bond
    # strength per reduced contact area [Pa] (kPa-equivalent), the gap over which a bond decays
    # to zero [m], and the damping rate of the relative (linear and angular) velocity of bonded
    # grains [1/s].
    # 0 = dry, free grains. Visually tuned (soil holds small clumps), not calibrated.
    cohesion: float = 0.0
    cohesion_range: float = 0.02
    viscous_damping: float = 0.0

    @property
    def cohesive(self) -> bool:
        return self.cohesion > 0 or self.viscous_damping > 0

    def bulk_volume(self, radius, unit_solid):
        """Bulk (ledger) volume per grain, m^3. radius, unit_solid: arrays (solid volume of the
        shape at unit radius); unit_solid is ignored with `legacy_shape_factor`."""
        r = np.asarray(radius, float)
        if self.legacy_shape_factor is not None:
            solid = 4 / 3 * np.pi * r ** 3 * self.legacy_shape_factor
        else:
            solid = np.asarray(unit_solid, float) * r ** 3
        return solid / (1 - self.porosity)

    def rigid_density(self, bulk_density: float) -> float:
        return float(self.rho) if self.rho is not None else bulk_density / (1 - self.porosity)


@dataclass(frozen=True, slots=True)
class FirmSoil:
    """Firm soil: in place and not dug yet (bank soil). Not calibrated."""
    swell: float = 1.25  # loose volume / firm volume of the same soil
    angle_deg: float = 60.0  # exposed firm faces steeper than this break off (assumed;
    # the walls of a pit in the ground: `open_ground`)
    # Pa, of the "wedge" digging resistance, instead of `SoilStrength.cohesion` (assumed)
    cohesion: float = 6e3

    def __post_init__(self) -> None:
        if not (np.isfinite(self.swell) and self.swell >= 1.0):
            raise ValueError(f"FirmSoil.swell must be >= 1 (got {self.swell!r})")
        if not 0.0 < self.angle_deg < 90.0:
            raise ValueError("FirmSoil.angle_deg must be between 0 and 90 degrees "
                             f"(got {self.angle_deg!r})")
        if not (np.isfinite(self.cohesion) and self.cohesion >= 0.0):
            raise ValueError(f"FirmSoil.cohesion must be >= 0 Pa (got {self.cohesion!r})")


@dataclass(frozen=True, slots=True)
class GripValues:
    """Friction between the ground and wheels or tracks, for `ground_grip` "soil" (`terrain.grip`):
    the largest pull / the weight on them. Not calibrated."""
    tire_firm: float
    tire_loose: float
    track_firm: float
    track_loose: float

    def __post_init__(self) -> None:
        for k in ("tire_firm", "tire_loose", "track_firm", "track_loose"):
            v = getattr(self, k)
            if not 0.05 <= v <= 2.0:
                raise ValueError(f"GripValues.{k} must be between 0.05 and 2 (got {v!r})")


@renamed_fields(rock_diameter=("display_stone_diameter", None))  # old name
@dataclass(frozen=True, slots=True)
class Material:
    name: str
    density: float  # kg/m^3, loose bulk density (provisional)
    repose_angle_deg: float  # angle of repose used by relaxation
    cut_resistance: float  # N/m^2 per unit cutting-face area (provisional, not calibrated)
    fill_resistance: float  # N per m^3 already in bucket (provisional)
    color: tuple[float, float, float] = (0.55, 0.42, 0.3)
    # m, display stones: terrain-surface and payload rock instances (coarse material only)
    display_stone_diameter: tuple[float, float] | None = None
    porosity: float = 0.4  # bulk volume = solid volume / (1 - porosity)
    # rigid grains of the default dynamic layer; None = no rigid pool (T0 only)
    grain: GrainSpec | None = None
    # shear strength for the "wedge" digging resistance and the load of a tipped truck bed
    # (uncalibrated); None = from the angle of repose (`resistance.soil_strength`)
    strength: SoilStrength | None = None
    # the soil before it is dug; None = piles of this material are always loose
    firm: FirmSoil | None = None
    # friction of wheels and tracks with `ground_grip` "soil"; None: the material has no values
    grip: GripValues | None = None


# Coefficients of traction of a table that lecture notes on earthmoving share (for example Assakkaf,
# ENCE 420, chapter 6): dry clay loam 0.50-0.70 (tires) and 0.90 (tracks), wet clay loam 0.40-0.50 and 0.70,
# wet sand and gravel 0.30-0.40 and 0.35, loose dry sand 0.20-0.30 and 0.30.
_FIRM_GRIP = {"tire_firm": 0.6, "track_firm": 0.9}  # dry clay loam

MATERIALS: dict[str, Material] = {
    # soil clods: a clod is bulk soil (packing porosity 0, rigid density = bulk density)
    "soil": Material("soil", 1600.0, 34.0, 40e3, 8e3, (0.45, 0.33, 0.22),
                     grain=GrainSpec((0.06, 0.12), porosity=0.0, friction=0.8, shape="clod",
                                     cohesion=4000.0, cohesion_range=0.02,
                                     viscous_damping=10.0),
                     strength=SoilStrength(34.0, 22.0, cohesion=3e3, adhesion=1.5e3),
                     # swell: typical handbook value of earth (Caterpillar, Earthwork Volumes:
                     # 1900-2020 kg/m^3 in place, 1510-1600 loose); angle: assumed
                     firm=FirmSoil(swell=1.25, angle_deg=60.0, cohesion=6e3),
                     # loose: assumed, between wet clay loam and loose dry sand
                     grip=GripValues(**_FIRM_GRIP, tire_loose=0.45, track_loose=0.6)),
    # representative crushed-stone grains (larger than real C-40 aggregate; provisional)
    "crushed_stone": Material("crushed_stone", 1700.0, 40.0, 70e3, 12e3, (0.55, 0.55, 0.53),
                              grain=GrainSpec((0.06, 0.10), porosity=0.4, friction=0.9),
                              strength=SoilStrength(40.0, 26.0),
                              # loose: wet sand and gravel
                              grip=GripValues(**_FIRM_GRIP, tire_loose=0.35, track_loose=0.35)),
    # blasted / primary-crusher feed, 10-20 cm rocks (illustrative values)
    "coarse_rock": Material("coarse_rock", 1750.0, 42.0, 110e3, 15e3, (0.52, 0.49, 0.45),
                            display_stone_diameter=(0.10, 0.20), porosity=0.42,
                            grain=GrainSpec((0.10, 0.20), porosity=0.42, friction=0.9,
                                            rho=2650.0, legacy_shape_factor=0.55),
                            strength=SoilStrength(42.0, 28.0)),
}


@dataclass(frozen=True, slots=True)
class BucketGeometry:
    """Bucket interior/envelope cross-section, extruded along the bucket-frame y axis.

    profile_xz: convex polygon (CCW in x-z) in the bucket link frame. x points out of the
    opening at zero curl, z up. edge_xz: cutting edge. lip_xz: upper lip of the opening.
    """
    profile_xz: tuple[tuple[float, float], ...]
    edge_xz: tuple[float, float]
    lip_xz: tuple[float, float]
    width: float  # m, outer width
    heap_factor: float = 1.0  # scale of the repose-angle heap above the overflow level
    # surplus placement: cost of moving material sideways past the tool ends relative to
    # forward (1 = isotropic; a dozer blade keeps most of its load in front, > 1)
    side_spill_cost: float = 1.0
    # how cut material is handled (all keep the volume ledger exact):
    # "attitude": the payload is limited by what the bucket holds in its current attitude
    #   (free / confined by the pile in front); the rest is pushed ahead (wheel loader).
    # "drive": while the edge cuts and moves into the opening, the cut chip is driven into the
    #   bucket up to its interior volume and held there by the soil flow; the attitude limit
    #   applies again once the bucket stops cutting (backhoe drag).
    # "push": the tool carries nothing; cut material stays in the heightfield as a surcharge
    #   berm in front of the tool along its motion, at the angle of repose (dozer blade).
    mode: str = "attitude"
    # outer outline of the visible shell when profile_xz is larger than the drawn tool (a hull
    # that includes the brackets behind the back wall of cad_wl, or the pin bosses above the
    # top plate of cad_backhoe). The particle side follows it when plate_outline_xz is not
    # set (`plate_profile_xz`: collision plates, spawn lattice, hold test; particles held in
    # the wedge between the hull and the shell were drawn through the back of the bucket,
    # 2026-12-18), and so does the payload drawing without an inner outline. The T0 ledger
    # always uses profile_xz.
    shell_profile_xz: tuple[tuple[float, float], ...] | None = None
    # the inner faces of the plates (coaria.robots.bucket_outline), for drawing (and for
    # building plate_outline_xz of cad_wl; never read by the simulation). profile_xz /
    # shell_profile_xz are outer outlines; a payload drawn on them lies on the outer skin of
    # the bucket and shows through its back and floor (2026-12-09). Preferred for drawing.
    inner_profile_xz: tuple[tuple[float, float], ...] | None = None
    # outer outline of the particle collision plates when neither the shell nor profile_xz
    # fits: the shell of cad_wl is the hull of the side plates, and its curved back wall and
    # heel between them lie 5-9 cm inside it, so plates on the shell held particles drawn
    # through the back wall at mid-width (2026-12-18); the backhoe buckets likewise
    # (2026-12-19). Convex, CCW; the cutting edge and the lip (plate_lip_xz when set) on it
    # (`coaria.robots.bucket_outline.plate_outline_on_inner` / `plate_outline_with_mouth`).
    plate_outline_xz: tuple[tuple[float, float], ...] | None = None
    # the lip of plate_outline_xz when lip_xz is not on it: lip_xz of the backhoe buckets is
    # on the hull over the pin bosses, above the top plate; the plates' opening ends at the
    # top plate's front edge (`plate_mouth_xz`). Ignored without plate_outline_xz.
    plate_lip_xz: tuple[float, float] | None = None
    # the drawn base edge between the teeth when the cutting edge is a row of teeth (edge_xz =
    # the tips). The floor plate starts there and one plate per drawn tooth covers the rest
    # (`tooth_plates_xz`), so no plate lies in the gaps between the teeth (cad_backhoe,
    # 2026-12-19: the floor plate ran from the tips, 0.12 m past the drawn base edge, and held
    # particles drawn between the teeth). The plate outline, its mouth and the hold test keep
    # the tip corner. Ignored without plate_outline_xz.
    tooth_base_xz: tuple[float, float] | None = None
    # one particle plate per drawn tooth: (convex x-z polygon of the tooth's side view, y0,
    # y1), from the base edge to the tip (`coaria.robots.bucket_outline.tooth_row`)
    tooth_plates_xz: tuple[tuple[tuple[tuple[float, float], ...], float, float], ...] = ()
    # drawn front face of a dozer blade (mode "push"), from the cutting edge to the top: the
    # particle proxy's moldboard plates lie on it (`tool_plates.blade_face_plates`). The T0
    # side (profile_xz, edge_xz, lip_xz) is unchanged.
    blade_face_xz: tuple[tuple[float, float], ...] | None = None
    # opt-in (a machine package's [tool] side_pour): the bucket also pours over a
    # side plate when it tilts sideways (side-dump bucket). The struck capacity takes the
    # overflow level down by (width / 2) sin(roll), the heap goes linearly over 0.1 rad of
    # roll, and the spill lands along the lower side plate. False (every built-in tool): roll is taken as
    # small, as before (bit-identical).
    side_pour: bool = False
    # for the "wedge" digging resistance only (a machine package's [tool] keys of the same names);
    # None = its default thickness, the angle and the width it derives from the outline
    edge_thickness: float | None = None  # m, cutting edge or teeth
    rake_deg: float | None = None  # floor plate (blade: its face) to the horizontal, zero rotation
    edge_width: float | None = None  # m, whole edge, or all teeth together

    @property
    def struck_capacity(self) -> float:
        return polygon_area(np.asarray(self.profile_xz)) * self.width

    @property
    def plate_profile_xz(self) -> tuple[tuple[float, float], ...]:
        """Outer outline of the particle collision plates (`thickness` thick, inwards):
        plate_outline_xz when set, else the visible shell, else profile_xz. Only
        plate_outline_xz is fitted to the drawn walls; the shell and profile_xz are outer
        hulls, and walls drawn inside them between the side plates (cad_backhoe) can show
        particles held by the plates."""
        return self.plate_outline_xz or self.shell_profile_xz or self.profile_xz

    @property
    def plate_mouth_xz(self) -> tuple[tuple[float, float], tuple[float, float]]:
        """(cutting edge, lip) of the opening of `plate_profile_xz`: lip_xz, or plate_lip_xz
        with plate_outline_xz."""
        if self.plate_outline_xz and self.plate_lip_xz:
            return self.edge_xz, self.plate_lip_xz
        return self.edge_xz, self.lip_xz


BLADE_V_TAU = 0.2  # s, low-pass of a blade's edge velocity for `_blade_off_axis` (provisional)


def polygon_area(p: np.ndarray) -> float:
    x, z = p[:, 0], p[:, 1]
    # np.concatenate((v[1:], v[:1])) == np.roll(v, -1) (same values, contiguous; cheaper call)
    return 0.5 * float(np.dot(x, np.concatenate((z[1:], z[:1])))
                       - np.dot(z, np.concatenate((x[1:], x[:1]))))


@lru_cache(maxsize=64)
def _opening_faces(geom: BucketGeometry) -> tuple[bool, ...]:
    """Per profile face (vertex k -> k + 1): True if it lies along the opening, i.e. both its
    ends within max(0.02 m, 3 % of the opening) of the segment edge_xz - lip_xz."""
    prof = np.asarray(geom.profile_xz, float)
    e, l = np.asarray(geom.edge_xz, float), np.asarray(geom.lip_xz, float)
    seg = l - e
    L2 = max(float(seg @ seg), 1e-12)
    tol = max(0.02, 0.03 * float(np.sqrt(L2)))

    def near(q):
        t = min(max(float((q - e) @ seg) / L2, 0.0), 1.0)
        return float(np.linalg.norm(q - (e + t * seg))) <= tol
    n = len(prof)
    return tuple(near(prof[k]) and near(prof[(k + 1) % n]) for k in range(n))


# fill_polygon: in a bucket narrower than its opening the heap above the overflow level blends
# into the confined / overfull shape over h_sw .. (1 + HEAP_BLEND) h_sw of its height (display
# only, 2026-12-19)
HEAP_BLEND = 1.0


def rounded_heap_points(a: np.ndarray, b: np.ndarray, up: np.ndarray, area: float,
                        tan: float, h_max: float, n: int = 17, passes: int = 12,
                        steep: float = 1.5) -> np.ndarray:
    """Points of a rounded heap of cross-section ``area`` standing on the segment a -> b
    (bucket-frame x-z), to insert between a and b (display only).

    The shape is the trapezoid with sides at the angle of repose (``tan``) and a flat top that
    holds ``area``; beyond the repose triangle, the triangle blends into a loaf (1 - x^4) over
    half a triangle's area more (area at most that of the earlier apex of height ``h_max``).
    It is then smoothed (``passes`` x [1/4, 1/2, 1/4], ends kept at 0) so that the crest and
    the edges of the flat top are rounded, and scaled back to ``area`` (trapezoid rule over the
    inserted vertices = the polygon area added); its ends are then kept at most ``steep`` x the
    repose slope, the middle raised to keep the area. Returns (n, 2), ordered from a to b; empty
    for no area, no span, tan or h_max ~0 (nothing drawn above the overflow level)."""
    a, b, up = (np.asarray(v, float) for v in (a, b, up))
    span = float(np.linalg.norm(b - a))
    s = np.linspace(0.0, 1.0, n + 2)
    x = (s - 0.5) * span
    ramp = tan * (span / 2 - np.abs(x))
    tri = span * span * tan / 4
    if area <= 0 or span <= 1e-9 or not tan > 1e-9 or not h_max > 0:
        return np.zeros((0, 2))
    if area < tri:  # flat top at H: area = span H - H^2 / tan
        H = (span - np.sqrt(max(span * span - 4 * area / tan, 0.0))) * tan / 2
        prof = np.minimum(ramp, H)
    else:  # beyond repose: blend the repose triangle into a loaf (1 - x^4, flat crest);
        # both are scaled to the area below, so the blend is continuous at `tri`
        al = min((area - tri) / (0.5 * tri), 1.0)
        prof = (1 - al) * ramp / tri + al * (1 - (x / (span / 2)) ** 4) / (0.8 * span)
    for _ in range(passes):
        prof[1:-1] = 0.25 * prof[:-2] + 0.5 * prof[1:-1] + 0.25 * prof[2:]
    got = float(np.trapezoid(prof, x))
    want = min(area, h_max * span / 2)
    if got > 1e-12:
        prof *= want / got
    # ends at most `steep` x the repose slope in the world (as the width heap,
    # rendering.payload_heap): a tall heap on a short or tilted opening would otherwise fall to
    # the lip / cutting edge in a wall (2026-12-09). The middle is raised to keep the area;
    # what even the steep ramps cannot hold is not drawn.
    # in world terms: the opening a -> b rises g per unit length along gravity's up (and runs
    # hz horizontally), so the slope of base + heap seen from each end is bounded separately
    g = float(np.dot(b - a, up)) / span
    hz = np.sqrt(max(1.0 - g * g, 0.0))
    ca = max(steep * tan * hz - g, 0.2 * tan)  # from a (heap height per unit length)
    cb = max(steep * tan * hz + g, 0.2 * tan)  # from b
    cap = np.minimum(ca * (x + span / 2), cb * (span / 2 - x))
    if want > 1e-12:
        # at most 0.95 x what even the steepest allowed heap holds (the rest would run off the
        # opening; display only, the ledger is unchanged). Clipped, not switched: until
        # 2026-12-19 `want` fell from the full cap to 0.95 x cap once it reached it, and the
        # heap shrank by a fifth of its height in one frame.
        want = min(want, 0.95 * float(np.trapezoid(cap, x)))
    if want > 1e-12:
        kk = 0.05 * float(cap.max())

        def shaped(c: float) -> np.ndarray:
            q = c * prof
            return np.maximum(0.5 * (q + cap - np.sqrt((q - cap) ** 2 + kk * kk)), 0.0)

        lo, hi = 0.0, 1.0
        while float(np.trapezoid(shaped(hi), x)) < want and hi < 1e6:
            hi *= 2.0
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if float(np.trapezoid(shaped(mid), x)) < want else (lo, mid)
        q = shaped(hi)
        got = float(np.trapezoid(q, x))
        if got > 1e-12:
            prof = q * (want / got)
    pts = a[None] + s[:, None] * (b - a)[None] + prof[:, None] * up[None]
    return pts[1:-1]


def _column_span(pt: np.ndarray, pw: np.ndarray, t: np.ndarray):
    """Lowest / highest crossing of the lines t = const with the closed polygon (pt, pw);
    NaN where a line misses it (vertical edges span both end heights)."""
    a_t, b_t, a_w, b_w = pt, np.roll(pt, -1), pw, np.roll(pw, -1)
    hit = ((t[:, None] >= np.minimum(a_t, b_t)[None] - 1e-9)
           & (t[:, None] <= np.maximum(a_t, b_t)[None] + 1e-9))
    dt = b_t - a_t
    flat = np.abs(dt) <= 1e-12
    f = np.clip((t[:, None] - a_t[None]) / np.where(flat, 1.0, dt)[None], 0.0, 1.0)
    w = np.where(flat[None], a_w[None], a_w[None] + f * (b_w - a_w)[None])
    w2 = np.where(flat[None], b_w[None], w)
    lo = np.minimum(np.where(hit, w, np.inf), np.where(hit, w2, np.inf)).min(1)
    hi = np.maximum(np.where(hit, w, -np.inf), np.where(hit, w2, -np.inf)).max(1)
    miss = ~hit.any(1)
    lo[miss], hi[miss] = np.nan, np.nan
    return lo, hi


def blend_fill(pa: np.ndarray, pb: np.ndarray, up: np.ndarray, alpha: float) -> np.ndarray:
    """Cross-section between the fill polygons ``pa`` (alpha 0) and ``pb`` (alpha 1), bucket
    frame x-z (display only).

    Both are cut in columns along ``up`` (at their vertices, and just beside them so that a
    wall stays a wall); each column keeps the lower end of the two and blends the upper ends
    linearly. The result is one column-wise polygon (lower chain, then the upper chain back);
    a column outside one polygon counts there as empty. Its area is (1 - alpha) area(pa) +
    alpha area(pb) for polygons that are one interval per column (the bucket interior seen
    along gravity); an overhang is filled, as `rendering.payload_heap` draws columns anyway."""
    pa, pb = np.asarray(pa, float), np.asarray(pb, float)
    if alpha <= 0.0 or len(pb) < 3:
        return pa
    if alpha >= 1.0 or len(pa) < 3:
        return pb
    u = np.asarray(up, float)
    u = u / max(float(np.linalg.norm(u)), 1e-9)
    tv = np.array([u[1], -u[0]])
    ta, tb = pa @ tv, pb @ tv
    t0, t1 = min(ta.min(), tb.min()), max(ta.max(), tb.max())
    eps = 1e-6 * max(t1 - t0, 1e-9)
    tv_ = np.concatenate([ta, tb])
    t = np.unique(np.clip(np.concatenate([tv_ - eps, tv_, tv_ + eps]), t0, t1))
    lo_a, hi_a = _column_span(ta, pa @ u, t)
    lo_b, hi_b = _column_span(tb, pb @ u, t)
    lo = np.fmin(lo_a, lo_b)
    hi_a = np.where(np.isnan(hi_a), lo, hi_a)
    hi_b = np.where(np.isnan(hi_b), lo, hi_b)
    hi = np.maximum((1.0 - alpha) * hi_a + alpha * hi_b, lo)
    w = np.concatenate([lo, hi[::-1]])
    tt = np.concatenate([t, t[::-1]])
    return tt[:, None] * tv[None] + w[:, None] * u[None]


def clip_halfplane(p: np.ndarray, n: np.ndarray, c: float) -> np.ndarray:
    """Clip polygon (N,2) to n.p <= c."""
    out = []
    d = p @ n - c
    for i in range(len(p)):
        j = (i + 1) % len(p)
        if d[i] <= 0:
            out.append(p[i])
        if (d[i] <= 0) != (d[j] <= 0):
            out.append(p[i] + d[i] / (d[i] - d[j]) * (p[j] - p[i]))
    return np.asarray(out) if out else np.zeros((0, 2))


def clip_below(p: np.ndarray, level: float) -> np.ndarray:
    """Clip polygon (N,2) to z <= level (Sutherland-Hodgman, one plane)."""
    out = []
    n = len(p)
    for i in range(n):
        a, b = p[i], p[(i + 1) % n]
        ina, inb = a[1] <= level, b[1] <= level
        if ina:
            out.append(a)
        if ina != inb:
            t = (level - a[1]) / (b[1] - a[1])
            out.append(a + t * (b - a))
    return np.asarray(out) if out else np.zeros((0, 2))


# ---------------------------------------------------------------------------- numba kernels
# Optional compiled versions of the hot loops (numba==0.68.1, `sim` extra; imported lazily and
# only here, so the module stays importable without it). COARIA_TERRAIN_KERNEL=numpy forces the
# NumPy code (also used when numba cannot be imported). The kernels follow the NumPy operations
# one by one (same IEEE operations in the same order per element, NaN / signed-zero choice of
# np.maximum / np.minimum, NumPy's pairwise summation for the sums), so the ledger paths give the
# same bits:
# - repose relaxation (`_relax_block`): heights and the returned moved volume bit-identical
#   (NaN cells: same positions; the NaN sign bit only where one operand is NaN: for
#   NaN op NaN, NumPy's result depends on its SIMD lane / tail position and CPU dispatch);
# - interact's column clip (t_lo / t_hi / hit per column, new heights, removed volume) and
#   bucket_capacity's clip_below: bit-identical (the bucket-frame column points `pb = P @ R`
#   and polygon_area, which go through BLAS, stay NumPy). The footprint AABB corners are
#   computed in the kernel (plain products and sums; NumPy's R @ v may use FMA in BLAS): they
#   only bound the cell window, so at most a column on its very edge could be visited or not;
# - fill_polygon's plane fill (display only): the 30-step bisection with the polygon area
#   summed in a loop instead of BLAS dot: equal up to float rounding (the vertices agree to
#   ~1e-9 m in the worst case of a comparison flipping at a near-tie).
_NB: dict = {}


def kernel_name() -> str:
    """"numba" or "numpy": the kernels the terrain uses now (COARIA_TERRAIN_KERNEL=numpy forces
    NumPy; numba is used when it can be imported)."""
    if os.environ.get("COARIA_TERRAIN_KERNEL", "").lower() == "numpy":
        return "numpy"
    return "numba" if _numba_kernels() is not None else "numpy"


def _nb():
    """The numba kernels, or None (NumPy forced, or numba missing)."""
    if os.environ.get("COARIA_TERRAIN_KERNEL", "").lower() == "numpy":
        return None
    return _numba_kernels()


def warm_up() -> None:
    """Compile / load (cache=True) the numba kernels now, so the first tick does not pay for it
    (a no-op with the NumPy kernels). Called by the first HeightfieldTerrain of a process."""
    k = _nb()
    if k is None:
        return
    # the array types the terrain passes (read-only base, window views, blocked or not)
    t = HeightfieldTerrain(1.0, 1.0, 0.1)
    t.height[4:6, 4:6] += 1.0
    t.relax(iterations=1)
    t.relax(iterations=1, window=(1, 9, 1, 9), tol=0.005, blocked=np.zeros((8, 8), bool))
    t.relax(iterations=1, window=(1, 9, 1, 9), tol=0.005)
    t.relax(iterations=1, window=(1, 9, 1, 9), tol=0.005,  # blocked as a view (relax_local)
            blocked=np.zeros((10, 10), bool)[1:9, 1:9])
    t.shove_blocked = np.zeros(t.height.shape, bool)
    t.relax(iterations=1)
    iso = HeightfieldTerrain(1.0, 1.0, 0.1, relaxation="isotropic")
    iso.relax(iterations=1)
    iso.relax(iterations=1, window=(1, 9, 1, 9), tol=0.005)
    iso.relax(iterations=1, blocked=np.zeros((10, 10), bool))
    iso.relax(iterations=1, window=(1, 9, 1, 9), blocked=np.zeros((10, 10), bool)[1:9, 1:9])
    iso._active_windows(0.1, 4, True)
    sq = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    sq_ro = sq.copy()  # interact passes _profile_array (read-only)
    sq_ro.setflags(write=False)
    warm_up_resistance()
    k.clip_below_nb(sq, 0.5)
    k.plane_fill(sq, np.array([0.0, 1.0]), 1.0, 0.5)
    for prof in (sq, sq_ro):
        k.corners(prof, 0.5, np.zeros(3), np.eye(3))
        k.columns(np.zeros((2, 2, 3)), prof, 0.0, 1.0, t.height[1:3, 1:3], t.base[1:3, 1:3],
                  0.5)


def _warm_up_firm() -> None:
    """`warm_up` of what firm soil adds, by the first firm soil of a process."""
    if _NB.get("warm_firm") or _nb() is None:
        return
    _NB["warm_firm"] = True
    b = np.zeros((10, 10), bool)
    for relaxation in ("isotropic", "axis"):
        t = HeightfieldTerrain(1.0, 1.0, 0.1, relaxation=relaxation, firm_soil=FirmSoil())
        t.add_pile((0.5, 0.5), 0.3, 0.5, firm=True)
        for bl in (None, b):
            t.relax(iterations=1, blocked=bl)
            t.relax(iterations=1, window=(1, 9, 1, 9), tol=0.005,
                    blocked=None if bl is None else bl[1:9, 1:9])
        t._active_windows(0.1, 4, relaxation == "isotropic", t.firm)
    t = HeightfieldTerrain(1.0, 1.0, 0.1, firm_soil=FirmSoil())
    t.open_ground((0.2, 0.8), (0.2, 0.8), 0.5, wall=0.1)
    t.height[5, 5] = t.firm[5, 5] = -0.4
    for bl in (None, b):
        t.relax(iterations=1, blocked=bl)


def _numba_kernels():
    if "k" in _NB:
        return _NB["k"]
    try:
        from numba import njit
    except ImportError:  # optional: the NumPy code
        _NB["k"] = None
        return None

    from coaria.numba_cache import cache_ok

    g = globals()
    k = _Kernels()
    # no writable cache dir (read-only install, no NUMBA_CACHE_DIR): compile per process
    cache = cache_ok(_py_npmax, __name__)
    for name in _KERNEL_NAMES:  # module globals: the kernels call each other through them
        # (closures over dispatchers would change numba's cache key every run)
        g["_nbk_" + name] = njit(cache=cache, nogil=True)(g["_py_" + name])
        setattr(k, name, g["_nbk_" + name])
    _NB["k"] = k
    return k


class _Kernels:
    """The compiled kernels (attributes named as in _KERNEL_NAMES)."""


_KERNEL_NAMES = ("npmax", "npmin", "nan_add", "nan_sub", "pw_leaf", "pairwise", "sweep", "settled", "relax",
                 "iso_sweep", "iso_active", "iso_relax", "firm_cross", "firm_sweep", "firm_relax", "firm_fail", "ground_fail", "clip_below_nb", "clip_hp_area", "plane_fill", "corners",
                 "columns")
# set to the compiled kernels by _numba_kernels (None until then)
_nbk_npmax = _nbk_npmin = _nbk_nan_add = _nbk_nan_sub = _nbk_pw_leaf = _nbk_pairwise = _nbk_sweep = _nbk_settled = None
_nbk_clip_hp_area = _nbk_iso_sweep = _nbk_firm_cross = _nbk_firm_sweep = None


# kernel sources (compiled by _numba_kernels with njit(cache=True, nogil=True); never called
# as Python). They call each other through the `_nbk_*` globals set there.
def _py_npmax(a, b):  # pragma: no cover - compiled; np.maximum: NaN propagates, tie -> b
    if np.isnan(a):
        return a
    if np.isnan(b):
        return b
    return a if a > b else b  # noqa: FURB136 (not max(): the tie must give b)


def _py_npmin(a, b):  # pragma: no cover - compiled; np.minimum: NaN propagates, tie -> b
    if np.isnan(a):
        return a
    if np.isnan(b):
        return b
    return a if a < b else b  # noqa: FURB136 (not min(): the tie must give b)


def _py_nan_add(a, b):  # pragma: no cover - compiled; a + b, a NaN operand as x86 returns it
    if np.isnan(a):
        return a
    if np.isnan(b):
        return b
    return a + b


def _py_nan_sub(a, b):  # pragma: no cover - compiled; a - b, a NaN operand as x86 returns it
    if np.isnan(a):
        return a
    if np.isnan(b):
        return b
    return a - b


def _py_pw_leaf(a, i0, n):  # pragma: no cover - compiled
    if n < 8:
        res = 0.0
        for i in range(n):
            res += a[i0 + i]
        return res
    r0, r1, r2, r3 = a[i0], a[i0 + 1], a[i0 + 2], a[i0 + 3]
    r4, r5, r6, r7 = a[i0 + 4], a[i0 + 5], a[i0 + 6], a[i0 + 7]
    i = 8
    while i < n - (n % 8):
        r0 += a[i0 + i]
        r1 += a[i0 + i + 1]
        r2 += a[i0 + i + 2]
        r3 += a[i0 + i + 3]
        r4 += a[i0 + i + 4]
        r5 += a[i0 + i + 5]
        r6 += a[i0 + i + 6]
        r7 += a[i0 + i + 7]
        i += 8
    res = ((r0 + r1) + (r2 + r3)) + ((r4 + r5) + (r6 + r7))
    while i < n:
        res += a[i0 + i]
        i += 1
    return res


def _py_pairwise(a, i0, n):  # pragma: no cover - compiled
    """NumPy's pairwise sum (DOUBLE_pairwise_sum) of a[i0:i0+n] (contiguous float64), the
    order np.ndarray.sum uses on a contiguous array: blocks of <= 128 with 8 accumulators,
    halves split at a multiple of 8 above. Iterative (a recursive function is not cached
    by numba)."""
    if n <= 128:
        return _nbk_pw_leaf(a, i0, n)
    si = np.empty(128, np.int64)
    sn = np.empty(128, np.int64)
    ss = np.empty(128, np.int64)  # 0: new, 1: left pushed, 2: right pushed
    vals = np.empty(128)
    top, nv = 0, 0
    si[0], sn[0], ss[0] = i0, n, 0
    while top >= 0:
        i, m = si[top], sn[top]
        if m <= 128:
            vals[nv] = _nbk_pw_leaf(a, i, m)
            nv += 1
            top -= 1
            continue
        m2 = m // 2
        m2 -= m2 % 8
        if ss[top] == 0:
            ss[top] = 1
            top += 1
            si[top], sn[top], ss[top] = i, m2, 0
        elif ss[top] == 1:
            ss[top] = 2
            top += 1
            si[top], sn[top], ss[top] = i + m2, m - m2, 0
        else:
            vals[nv - 2] = vals[nv - 2] + vals[nv - 1]
            nv -= 1
            top -= 1
    return vals[0]


def _py_sweep(h, base, blocked, has_blocked, axis, rate, max_dh, flux):  # pragma: no cover
    """One axis sweep of _relax_block in place; returns sum |flux| (NumPy order)."""
    nx, ny = h.shape
    if axis == 0:
        mx, my = nx - 1, ny
    else:
        mx, my = nx, ny - 1
    if mx <= 0 or my <= 0:
        return 0.0
    for i in range(mx):
        for j in range(my):
            if axis == 0:
                i2, j2 = i + 1, j
            else:
                i2, j2 = i, j + 1
            hi = h[i2, j2]
            lo = h[i, j]
            dh = hi - lo
            ex = abs(dh) - max_dh
            f = 0.0
            if ex > 0:
                s = 1.0 if dh > 0 else (-1.0 if dh < 0 else 0.0)
                f = s * ex * rate
            if has_blocked and (blocked[i2, j2] or blocked[i, j]):
                f = 0.0
            # NaN operands are passed through explicitly as x86 SSE (NumPy) propagates them:
            # LLVM does not preserve the sign of a NaN through arithmetic (it may fold
            # -(x) * 0.5 into x * -0.5), and NaN cells should give NumPy's bits too (not
            # guaranteed where two NaNs meet: NumPy's own choice varies with SIMD position)
            if f > 0:
                b2 = base[i2, j2]
                if np.isnan(hi):
                    c = hi
                elif np.isnan(b2):
                    c = b2
                else:
                    c = (hi - b2) * 0.5
                f = _nbk_npmin(f, c)
            else:
                b1 = base[i, j]
                if np.isnan(lo):
                    c = -lo
                elif np.isnan(b1):
                    c = -b1
                else:
                    c = (-(lo - b1)) * 0.5
                f = _nbk_npmax(f, c)
            flux[i * my + j] = f
    # h[k+1] -= flux, then h[k] += flux (the NumPy statement order, per cell)
    for i in range(nx):
        for j in range(ny):
            v = h[i, j]
            if axis == 0:
                if i >= 1:
                    v = _nbk_nan_sub(v, flux[(i - 1) * my + j])
                if i < mx:
                    v = _nbk_nan_add(v, flux[i * my + j])
            else:
                if j >= 1:
                    v = _nbk_nan_sub(v, flux[i * my + j - 1])
                if j < my:
                    v = _nbk_nan_add(v, flux[i * my + j])
            h[i, j] = v
    n = mx * my
    for q in range(n):
        flux[q] = abs(flux[q])
    return 0.0 + _nbk_pairwise(flux, 0, n)


def _py_settled(h, blocked, has_blocked, max_dh, tol):  # pragma: no cover - compiled
    nx, ny = h.shape
    res = np.zeros(2)
    for axis in range(2):
        acc = 0.0  # max(initial=0.0), NaN propagates
        for i in range(nx - 1 if axis == 0 else nx):
            for j in range(ny if axis == 0 else ny - 1):
                i2, j2 = (i + 1, j) if axis == 0 else (i, j + 1)
                d = abs(h[i2, j2] - h[i, j])
                if has_blocked and (blocked[i2, j2] or blocked[i, j]):
                    d = 0.0
                if not np.isnan(acc) and (np.isnan(d) or d > acc):
                    acc = d
        res[axis] = acc
    m0, m1 = res[0], res[1]
    mx = m1 if m1 > m0 else m0  # noqa: FURB136 (Python max(m0, m1), NaN in m1 ignored)
    return (mx - max_dh) < tol


def _py_iso_sweep(h, base, blocked, has_blocked, axis, rate, max_dh, flux, cross, count):
    # pragma: no cover - compiled
    """One axis sweep of the "isotropic" relaxation in place (`_iso_relax_block`): (sum |flux|,
    largest excess). Plain loops over rows, which the compiler vectorizes."""
    nx, ny = h.shape
    mx, my = (nx - 1, ny) if axis == 0 else (nx, ny - 1)
    if mx <= 0 or my <= 0:
        return 0.0, 0.0
    # per cell: sum and number of the differences across the axis (`_cross_slope`)
    for i in range(nx):
        if axis == 0:
            for j in range(ny):
                cross[i, j] = 0.0
                count[i, j] = 0.0
            for j in range(ny - 1):
                cross[i, j] = h[i, j + 1] - h[i, j]
                count[i, j] = 1.0
            if has_blocked:
                for j in range(ny - 1):
                    if blocked[i, j + 1] or blocked[i, j]:
                        cross[i, j] = 0.0
                        count[i, j] = 0.0
            # in place from the right: cell j = pair j + pair j - 1
            for j in range(ny - 1, 0, -1):
                cross[i, j] = cross[i, j] + cross[i, j - 1]
                count[i, j] = count[i, j] + count[i, j - 1]
        else:
            for j in range(ny):
                a = h[i + 1, j] - h[i, j] if i + 1 < nx else 0.0
                b = h[i, j] - h[i - 1, j] if i >= 1 else 0.0
                cross[i, j] = a + b
                count[i, j] = (1.0 if i + 1 < nx else 0.0) + (1.0 if i >= 1 else 0.0)
            if has_blocked:
                for j in range(ny):
                    a = b = n = 0.0
                    if i + 1 < nx and not (blocked[i + 1, j] or blocked[i, j]):
                        a = h[i + 1, j] - h[i, j]
                        n += 1.0
                    if i >= 1 and not (blocked[i, j] or blocked[i - 1, j]):
                        b = h[i, j] - h[i - 1, j]
                        n += 1.0
                    cross[i, j] = a + b
                    count[i, j] = n
    lim = max_dh * max_dh
    di, dj = (1, 0) if axis == 0 else (0, 1)
    top = 0.0
    for i in range(mx):
        n_active = 0
        for j in range(my):
            dh = h[i + di, j + dj] - h[i, j]
            n = count[i, j] + count[i + di, j + dj]
            t = (cross[i, j] + cross[i + di, j + dj]) / (max(1.0, n))
            g2 = dh * dh + t * t
            flux[i * my + j] = g2
            n_active += g2 > lim
        for j in range(my):
            g2 = flux[i * my + j]
            f = 0.0
            if n_active and g2 > lim:
                dh = h[i + di, j + dj] - h[i, j]
                f = dh * (1.0 - max_dh / np.sqrt(g2))
                if has_blocked and (blocked[i + di, j + dj] or blocked[i, j]):
                    f = 0.0
                top = max(top, abs(f))
                f = f * rate
            if f > 0:  # not below base
                c = (h[i + di, j + dj] - base[i + di, j + dj]) * 0.5
                f = min(c, f)
            else:
                c = -(h[i, j] - base[i, j]) * 0.5
                f = max(c, f)
            flux[i * my + j] = f
    for i in range(mx):
        if axis == 0:
            for j in range(my):
                h[i + 1, j] -= flux[i * my + j]
            for j in range(my):
                h[i, j] += flux[i * my + j]
        else:
            for j in range(my):
                h[i, j + 1] -= flux[i * my + j]
            for j in range(my):
                h[i, j] += flux[i * my + j]
    n = mx * my
    for q in range(n):
        flux[q] = abs(flux[q])
    return 0.0 + _nbk_pairwise(flux, 0, n), top


def _py_iso_active(h, base, lim, c0, c1, act):  # pragma: no cover - compiled
    """`act` of `_active_windows` for the "isotropic" relaxation. c0, c1: work arrays."""
    nx, ny = h.shape
    for i in range(nx):  # per cell: largest difference to a neighbour along each axis
        for j in range(ny):
            act[i, j] = not (h[i, j] >= base[i, j])
            c1[i, j] = 0.0
        for j in range(ny):
            a = abs(h[i + 1, j] - h[i, j]) if i + 1 < nx else 0.0
            b = abs(h[i, j] - h[i - 1, j]) if i >= 1 else 0.0
            c0[i, j] = max(b, a)
        for j in range(ny - 1):
            c1[i, j] = abs(h[i, j + 1] - h[i, j])
        for j in range(ny - 1, 0, -1):
            c1[i, j] = max(c1[i, j - 1], c1[i, j])
    for i in range(nx):
        for j in range(ny):
            if i + 1 < nx:
                d, t = h[i + 1, j] - h[i, j], max(c1[i, j], c1[i + 1, j])
                if d * d + t * t > lim:
                    act[i, j] = act[i + 1, j] = True
            if j + 1 < ny:
                d, t = h[i, j + 1] - h[i, j], max(c0[i, j], c0[i, j + 1])
                if d * d + t * t > lim:
                    act[i, j] = act[i, j + 1] = True


def _py_iso_relax(h, base, blocked, has_blocked, iterations, rate, max_dh, tol):
    # pragma: no cover - compiled
    nx, ny = h.shape
    flux = np.empty(max(nx * ny, 1))
    cross, count = np.empty((nx, ny)), np.empty((nx, ny))
    moved = 0.0
    for _ in range(iterations):
        m0, e0 = _nbk_iso_sweep(h, base, blocked, has_blocked, 0, rate, max_dh, flux, cross, count)
        m1, e1 = _nbk_iso_sweep(h, base, blocked, has_blocked, 1, rate, max_dh, flux, cross, count)
        moved += m0
        moved += m1
        if e0 < tol and e1 < tol:
            break
    return moved


def _py_firm_cross(d, loose):  # pragma: no cover - compiled
    """`_firm_part` of one pair: d: neighbour - cell, loose: of the neighbour."""
    if d <= 0.0 or loose >= d:
        return d, 1.0
    c = max(loose, 0.0)
    return c, c / d


def _py_firm_sweep(h, firm, blocked, has_blocked, axis, rate, max_dh, flux, cross, count):
    # pragma: no cover - compiled
    """`_py_iso_sweep` over firm soil (`_firm_cross_slope`): (sum |flux|, largest |flux| / rate)."""
    nx, ny = h.shape
    di, dj = (1, 0) if axis == 0 else (0, 1)
    mx, my = nx - di, ny - dj
    if mx <= 0 or my <= 0:
        return 0.0, 0.0
    for i in range(nx):
        for j in range(ny):
            s = n = 0.0
            up, down = i + dj, j + di  # the neighbours across the axis
            if up < nx and down < ny and not (has_blocked and (blocked[up, down] or blocked[i, j])):
                c, w = _nbk_firm_cross(h[up, down] - h[i, j], h[up, down] - firm[up, down])
                s, n = s + c, n + w
            up, down = i - dj, j - di
            if up >= 0 and down >= 0 and not (has_blocked and (blocked[up, down] or blocked[i, j])):
                c, w = _nbk_firm_cross(h[up, down] - h[i, j], h[up, down] - firm[up, down])
                s, n = s - c, n + w
            cross[i, j], count[i, j] = s, n
    lim = max_dh * max_dh
    top = 0.0
    for i in range(mx):
        for j in range(my):
            a, b = h[i, j], h[i + di, j + dj]
            dh = b - a
            t = (cross[i, j] + cross[i + di, j + dj]) / max(1.0, count[i, j] + count[i + di, j + dj])
            g2 = dh * dh + t * t
            f = 0.0
            if g2 > lim and not (has_blocked and (blocked[i + di, j + dj] or blocked[i, j])):
                f = dh * (1.0 - max_dh / np.sqrt(g2)) * rate
            if f > 0:  # loose soil only
                f = min((b - firm[i + di, j + dj]) * 0.5, f)
            else:
                f = max(-(a - firm[i, j]) * 0.5, f)
            top = max(top, abs(f))
            flux[i * my + j] = f
    for i in range(mx):
        for j in range(my):
            h[i + di, j + dj] -= flux[i * my + j]
    for i in range(mx):
        for j in range(my):
            h[i, j] += flux[i * my + j]
    n = mx * my
    for q in range(n):
        flux[q] = abs(flux[q])
    return 0.0 + _nbk_pairwise(flux, 0, n), top / rate


def _py_firm_relax(h, firm, blocked, has_blocked, iterations, rate, max_dh, tol):
    # pragma: no cover - compiled
    nx, ny = h.shape
    flux = np.empty(max(nx * ny, 1))
    cross, count = np.empty((nx, ny)), np.empty((nx, ny))
    moved = 0.0
    for _ in range(iterations):
        m0, e0 = _nbk_firm_sweep(h, firm, blocked, has_blocked, 0, rate, max_dh, flux, cross, count)
        m1, e1 = _nbk_firm_sweep(h, firm, blocked, has_blocked, 1, rate, max_dh, flux, cross, count)
        moved += m0
        moved += m1
        if e0 < tol and e1 < tol:
            break
    return moved


def _py_firm_fail(h, firm, base, blocked, has_blocked, rate, max_dh, out):
    # pragma: no cover - compiled
    """`_firm_failure` into `out`; True if any cell breaks off."""
    nx, ny = h.shape
    some = False
    for i in range(nx):
        for j in range(ny):
            out[i, j] = 0.0
            z = firm[i, j]
            if z <= base[i, j] or (has_blocked and blocked[i, j]):
                continue
            a = b = 0.0
            if i + 1 < nx and not (has_blocked and blocked[i + 1, j]):
                a = max(a, z - h[i + 1, j])
            if i >= 1 and not (has_blocked and blocked[i - 1, j]):
                a = max(a, z - h[i - 1, j])
            if j + 1 < ny and not (has_blocked and blocked[i, j + 1]):
                b = max(b, z - h[i, j + 1])
            if j >= 1 and not (has_blocked and blocked[i, j - 1]):
                b = max(b, z - h[i, j - 1])
            g = np.sqrt(a * a + b * b)
            if g > max_dh:
                out[i, j] = min((g - max_dh) * rate, z - base[i, j])
                some = True
    return some


def _py_ground_fail(h, firm, base, ground, level, wall, step, reach, blocked, has_blocked, rate, out):
    # pragma: no cover - compiled
    """`_ground_failure` into `out`; True if any cell breaks off."""
    nx, ny = h.shape
    some = False
    for i in range(nx):
        for j in range(ny):
            out[i, j] = 0.0
            z = firm[i, j]
            if not ground[i, j] or z > level + 1e-9 or z <= base[i, j] or (has_blocked and blocked[i, j]):
                continue
            low = np.inf
            for di in range(-1, 2):
                for dj in range(-1, 2):
                    if di == 0 and dj == 0:
                        continue
                    s = step * np.sqrt(float(di * di + dj * dj))
                    for k in range(1, reach + 1):
                        a, b = i + k * di, j + k * dj
                        if a < 0 or a >= nx or b < 0 or b >= ny:
                            break
                        if has_blocked and blocked[a, b]:
                            continue
                        low = min(low, h[a, b] + k * s)
            over = z - low - wall
            if over > 1e-9:
                out[i, j] = min(max(over * rate, min(over, BREAK_MIN)), z - base[i, j])
                some = True
    return some


def _py_relax(h, base, blocked, has_blocked, iterations, rate, max_dh, tol, has_tol):
    # pragma: no cover - compiled
    nx, ny = h.shape
    flux = np.empty(max(nx * ny, 1))
    moved = 0.0
    for _ in range(iterations):
        for axis in range(2):
            moved += _nbk_sweep(h, base, blocked, has_blocked, axis, rate, max_dh, flux)
        if has_tol and _nbk_settled(h, blocked, has_blocked, max_dh, tol):
            break
    return moved


def _py_clip_below_nb(p, level):  # pragma: no cover - compiled
    n = p.shape[0]
    out = np.empty((2 * n, 2))
    m = 0
    for i in range(n):
        j = (i + 1) % n
        ax, az, bx, bz = p[i, 0], p[i, 1], p[j, 0], p[j, 1]
        ina, inb = az <= level, bz <= level
        if ina:
            out[m, 0], out[m, 1] = ax, az
            m += 1
        if ina != inb:
            t = (level - az) / (bz - az)
            out[m, 0], out[m, 1] = ax + t * (bx - ax), az + t * (bz - az)
            m += 1
    return out[:m].copy()


def _py_clip_hp_area(p, d, c, out):  # pragma: no cover - compiled
    """clip_halfplane(p, n, c) with d = p @ n (into `out`), returns (count, |area|)."""
    n = p.shape[0]
    m = 0
    for i in range(n):
        j = (i + 1) % n
        di, dj = d[i] - c, d[j] - c
        if di <= 0:
            out[m, 0], out[m, 1] = p[i, 0], p[i, 1]
            m += 1
        if (di <= 0) != (dj <= 0):
            t = di / (di - dj)
            out[m, 0] = p[i, 0] + t * (p[j, 0] - p[i, 0])
            out[m, 1] = p[i, 1] + t * (p[j, 1] - p[i, 1])
            m += 1
    if m < 3:
        return m, 0.0
    s1 = 0.0
    s2 = 0.0
    for i in range(m):
        j = (i + 1) % m
        s1 += out[i, 0] * out[j, 1]
        s2 += out[i, 1] * out[j, 0]
    return m, abs(0.5 * (s1 - s2))


def _py_plane_fill(prof, nrm, top, target):  # pragma: no cover - compiled
    n = prof.shape[0]
    d = np.empty(n)
    lo = np.inf
    for i in range(n):
        d[i] = prof[i, 0] * nrm[0] + prof[i, 1] * nrm[1]
        lo = min(lo, d[i])
    hi = top
    out = np.empty((2 * n, 2))
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        m, a = _nbk_clip_hp_area(prof, d, mid, out)
        if a < target:
            lo = mid
        else:
            hi = mid
    m, a = _nbk_clip_hp_area(prof, d, hi, out)
    return out[:m].copy()


def _py_corners(prof, half_w, o, R):  # pragma: no cover - compiled
    """Min / max of o + R @ (px, +-half_w, pz) over the profile (footprint AABB)."""
    lo = np.full(3, np.inf)
    hi = np.full(3, -np.inf)
    for k in range(prof.shape[0]):
        for sy in (-half_w, half_w):
            for r in range(3):
                v = o[r] + (R[r, 0] * prof[k, 0] + R[r, 1] * sy + R[r, 2] * prof[k, 1])
                lo[r] = min(lo[r], v)
                hi[r] = max(hi[r], v)
    return lo, hi


def _py_columns(pb, prof, d0, d2, sub, basew, half_w):  # pragma: no cover - compiled
    """interact's clip of each column's vertical line against the convex profile:
    (t_hi, hit, footprint, new_h, removed, removed.sum() (NumPy order), any hit)."""
    nx, ny = sub.shape
    n = prof.shape[0]
    t_hi = np.empty((nx, ny))
    hit = np.zeros((nx, ny), np.bool_)
    foot = np.zeros((nx, ny), np.bool_)
    new_h = np.empty((nx, ny))
    removed = np.empty((nx, ny))
    any_hit = False
    for i in range(nx):
        for j in range(ny):
            p0, p1, p2 = pb[i, j, 0], pb[i, j, 1], pb[i, j, 2]
            tl = -np.inf
            th = np.inf
            for k in range(n):
                k2 = (k + 1) % n
                a0, a1 = prof[k, 0], prof[k, 1]
                ex, ez = prof[k2, 0] - a0, prof[k2, 1] - a1
                nx_, nz_ = -ez, ex
                s0 = (p0 - a0) * nx_ + (p2 - a1) * nz_
                ds = d0 * nx_ + d2 * nz_
                if abs(ds) < 1e-12:
                    if s0 < 0:
                        tl, th = np.inf, -np.inf
                    continue
                t = -s0 / ds
                if ds > 0:
                    tl = _nbk_npmax(tl, t)
                else:
                    th = _nbk_npmin(th, t)
            t_hi[i, j] = th
            inside = abs(p1 + 0.0) <= half_w
            fp = inside and th > tl
            s = sub[i, j]
            hj = fp and s > tl
            foot[i, j] = fp
            hit[i, j] = hj
            if hj:
                any_hit = True
                nh = _nbk_npmax(tl, basew[i, j])
                new_h[i, j] = nh
                removed[i, j] = s - nh
            else:
                new_h[i, j] = s
                removed[i, j] = 0.0
    tot = 0.0 + _nbk_pairwise(removed.ravel(), 0, nx * ny)
    return t_hi, hit, foot, new_h, removed, tot, any_hit


@lru_cache(maxsize=64)
def _profile_array(geom: BucketGeometry) -> np.ndarray:
    """geom.profile_xz as a read-only float64 (N, 2) array (numba paths)."""
    a = np.ascontiguousarray(np.asarray(geom.profile_xz, float))
    a.setflags(write=False)
    return a


def _clip_below(p: np.ndarray, level: float) -> np.ndarray:
    k = _nb()
    if k is None:
        return clip_below(p, level)
    return k.clip_below_nb(np.ascontiguousarray(p, dtype=float), float(level))


@dataclass
class BucketPose:
    """World pose of bucket link: origin (3,), rotation matrix (3,3) columns = link axes."""
    origin: np.ndarray
    rotation: np.ndarray
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # edge velocity, world


@dataclass
class StepReport:
    cut_volume: float = 0.0  # m^3 removed from heightfield this step
    to_payload: float = 0.0
    pushed: float = 0.0  # deposited ahead of / beside the edge (bucket full, or `displaced`)
    # part of cut_volume that the outer shell (floor, back, side plates) of a bucket swept, not
    # its opening ("drive" / "attitude"): shoved ahead of the pushing face (`_shove`), included
    # in `pushed`, never taken in (2026-12-16)
    displaced: float = 0.0
    capacity: float = 0.0  # m^3 the bucket can hold this step (confined or free)
    spilled: float = 0.0  # payload returned to the heightfield
    force: np.ndarray = field(default_factory=lambda: np.zeros(3))  # on bucket, world, N
    # parts of `force` (world, N; force == force_cut + force_passive + force_weight): cutting /
    # filling resistance, Rankine passive pressure of a full bucket pushed into the pile (zero with
    # the "wedge" resistance: all in force_cut), payload weight (HeightfieldTerrain._reaction)
    force_cut: np.ndarray = field(default_factory=lambda: np.zeros(3))
    force_passive: np.ndarray = field(default_factory=lambda: np.zeros(3))
    force_weight: np.ndarray = field(default_factory=lambda: np.zeros(3))
    contact_depth: float = 0.0
    surcharge_height: float = 0.0  # m of material against the front of a full, buried bucket


# whole-grid relax(): below this many cells, relax every cell (finding the active windows costs
# more than it saves on small grids such as truck beds)
RELAX_ACTIVE_MIN_CELLS = 2048
# blocks of at least this many cells are relaxed with reused buffers (fewer, larger temporaries
# do not pay for the extra ufunc calls on small blocks)
RELAX_INPLACE_MIN_CELLS = 8192


_NO_BLOCK = np.zeros((1, 1), bool)  # numba relax: placeholder for blocked=None


def _runs(idx: np.ndarray, margin: int, n: int) -> list[tuple[int, int]]:
    """Sorted indices -> [lo, hi) runs of the indices dilated by `margin`, clipped to [0, n).
    Runs are split where the dilated ranges do not overlap."""
    cut = np.flatnonzero(np.diff(idx) > 2 * margin)
    lo = np.concatenate([idx[:1], idx[cut + 1]])
    hi = np.concatenate([idx[cut], idx[-1:]])
    return [(max(int(a) - margin, 0), min(int(b) + 1 + margin, n)) for a, b in zip(lo, hi)]


def _relax_block(h: np.ndarray, base: np.ndarray, iterations: int, rate: float, max_dh: float,
                 tol: float | None, blocked: np.ndarray | None, scratch) -> float:
    """Repose relaxation of `h` in place; moved volume / cell_area. Large blocks use the
    buffer-reusing kernel, small ones the allocating expressions (fewer ufunc calls); both
    compute the same bits (and the numba kernel, when enabled, too)."""
    k = _nb()
    if k is not None:
        has_b = blocked is not None
        return k.relax(h, base, blocked if has_b else _NO_BLOCK, has_b, int(iterations),
                       float(rate), float(max_dh), 0.0 if tol is None else float(tol),
                       tol is not None)
    if h.size >= RELAX_INPLACE_MIN_CELLS:
        return _relax_block_inplace(h, base, iterations, rate, max_dh, tol, blocked, scratch)
    moved = 0.0
    for _ in range(iterations):
        for axis in (0, 1):
            dh = np.diff(h, axis=axis)  # h[k+1] - h[k]
            excess = np.abs(dh) - max_dh
            flux = np.where(excess > 0, np.sign(dh) * excess * rate, 0.0)
            if blocked is not None:
                pair = (blocked[1:, :] | blocked[:-1, :]) if axis == 0 \
                    else (blocked[:, 1:] | blocked[:, :-1])
                flux = np.where(pair, 0.0, flux)
            # positive flux: from k+1 to k
            # do not dig below base
            if axis == 0:
                src_hi = h[1:, :] - base[1:, :]
                src_lo = h[:-1, :] - base[:-1, :]
            else:
                src_hi = h[:, 1:] - base[:, 1:]
                src_lo = h[:, :-1] - base[:, :-1]
            flux = np.where(flux > 0, np.minimum(flux, src_hi * 0.5),
                            np.maximum(flux, -src_lo * 0.5))
            if axis == 0:
                h[1:, :] -= flux
                h[:-1, :] += flux
            else:
                h[:, 1:] -= flux
                h[:, :-1] += flux
            moved += float(np.abs(flux).sum())
        if tol is not None and _settled(h, max_dh, tol, blocked):
            break
    return moved


def _cross_slope(h: np.ndarray, axis: int, blocked: np.ndarray | None) -> np.ndarray:
    """Height difference per cell across `axis` at every neighbour pair along `axis`: the mean of
    the (up to 4) differences of its two cells to their neighbours on both sides. Pairs with a
    blocked cell and the outside of the grid do not count."""
    if axis == 1:
        return _cross_slope(h.T, 0, None if blocked is None else blocked.T).T
    d, ok = np.diff(h, axis=1), np.ones((h.shape[0], max(h.shape[1] - 1, 0)))
    if blocked is not None:
        pair = blocked[:, 1:] | blocked[:, :-1]
        d, ok = np.where(pair, 0.0, d), np.where(pair, 0.0, ok)
    s, n = np.zeros(h.shape), np.zeros(h.shape)
    for a, b in ((s, d), (n, ok)):
        a[:, :-1] += b
        a[:, 1:] += b
    return (s[:-1] + s[1:]) / np.maximum(n[:-1] + n[1:], 1.0)


def _iso_excess(h: np.ndarray, axis: int, max_dh: float,
                blocked: np.ndarray | None) -> np.ndarray:
    """"isotropic" relaxation: signed excess height of every neighbour pair along `axis`.

    The slope at the pair is the length g of the whole gradient (dh along the axis, `_cross_slope`
    across it), so the steepest direction decides, whatever its angle to the grid. Where
    g > max_dh, the part of the excess g - max_dh that falls along the axis moves:
    dh * (1 - max_dh / g). On a slope along the axis that is |dh| - max_dh, as in "axis"."""
    dh = np.diff(h, axis=axis)
    t = _cross_slope(h, axis, blocked)
    g2 = dh * dh + t * t
    m = g2 > max_dh * max_dh
    if blocked is not None:
        m &= ~((blocked[1:, :] | blocked[:-1, :]) if axis == 0
               else (blocked[:, 1:] | blocked[:, :-1]))
    return np.where(m, dh * (1.0 - max_dh / np.sqrt(np.where(m, g2, 1.0))), 0.0)


def _iso_relax_block(h: np.ndarray, base: np.ndarray, iterations: int, rate: float,
                     max_dh: float, tol: float | None, blocked: np.ndarray | None) -> float:
    """`_relax_block` of the "isotropic" relaxation: flux = `_iso_excess` * rate per pair, with
    the same clamp at `base`. tol: stop after an iteration that found no larger excess."""
    tol = 0.0 if tol is None else float(tol)
    k = _nb()
    if k is not None:
        has_b = blocked is not None
        return k.iso_relax(h, base, blocked if has_b else _NO_BLOCK, has_b, int(iterations),
                           float(rate), float(max_dh), tol)
    moved = 0.0
    for _ in range(iterations):
        top = 0.0
        for axis in (0, 1):
            ex = _iso_excess(h, axis, max_dh, blocked)
            top = max(top, float(np.abs(ex).max(initial=0.0)))
            hi, lo, bhi, blo = (h[1:, :], h[:-1, :], base[1:, :], base[:-1, :]) if axis == 0 \
                else (h[:, 1:], h[:, :-1], base[:, 1:], base[:, :-1])
            flux = ex * rate
            flux = np.where(flux > 0, np.minimum(flux, (hi - bhi) * 0.5),
                            np.maximum(flux, -(lo - blo) * 0.5))
            hi -= flux
            lo += flux
            moved += float(np.abs(flux).sum())
        if top < tol:
            break
    return moved


def _firm_part(d: np.ndarray, loose: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """What a neighbour that stands `d` higher (d < 0: lower) counts in the slope of a cell, and
    with which weight: only the loose soil on it, since nothing comes down from firm soil."""
    up = (d > 0) & (loose < d)
    c = np.where(up, np.maximum(loose, 0.0), d)
    return c, np.where(up, c / np.where(up, d, 1.0), 1.0)


def _firm_cross_slope(h: np.ndarray, loose: np.ndarray, axis: int,
                      blocked: np.ndarray | None) -> np.ndarray:
    """`_cross_slope` over firm soil. Loose soil at the foot of a firm wall does not lie on a
    slope as steep as the wall: the wall counts with the loose soil on it only (`_firm_part`)."""
    if axis == 1:
        return _firm_cross_slope(h.T, loose.T, 0, None if blocked is None else blocked.T).T
    d = np.diff(h, axis=1)
    right, w_right = _firm_part(d, loose[:, 1:])
    left, w_left = _firm_part(-d, loose[:, :-1])
    if blocked is not None:
        pair = blocked[:, 1:] | blocked[:, :-1]
        right, w_right, left, w_left = (np.where(pair, 0.0, a)
                                        for a in (right, w_right, left, w_left))
    s, n = np.zeros(h.shape), np.zeros(h.shape)
    s[:, :-1] += right
    n[:, :-1] += w_right
    s[:, 1:] -= left
    n[:, 1:] += w_left
    return (s[:-1] + s[1:]) / np.maximum(n[:-1] + n[1:], 1.0)


def _firm_relax_block(h: np.ndarray, firm: np.ndarray, iterations: int, rate: float,
                      max_dh: float, tol: float | None, blocked: np.ndarray | None) -> float:
    """`_iso_relax_block` of the loose soil on `firm`. Where every cell has as much loose soil as
    it stands above its neighbours (no firm soil on a flat base), it gives the same bits."""
    tol = 0.0 if tol is None else float(tol)
    k = _nb()
    if k is not None:
        has_b = blocked is not None
        return k.firm_relax(h, firm, blocked if has_b else _NO_BLOCK, has_b, int(iterations),
                            float(rate), float(max_dh), tol)
    moved = 0.0
    for _ in range(iterations):
        top = 0.0
        for axis in (0, 1):
            loose = h - firm
            dh = np.diff(h, axis=axis)
            t = _firm_cross_slope(h, loose, axis, blocked)
            g2 = dh * dh + t * t
            m = g2 > max_dh * max_dh
            if blocked is not None:
                m &= ~((blocked[1:, :] | blocked[:-1, :]) if axis == 0
                       else (blocked[:, 1:] | blocked[:, :-1]))
            flux = np.where(m, dh * (1.0 - max_dh / np.sqrt(np.where(m, g2, 1.0))), 0.0) * rate
            hi, lo, up, down = (h[1:, :], h[:-1, :], loose[1:, :], loose[:-1, :]) if axis == 0 \
                else (h[:, 1:], h[:, :-1], loose[:, 1:], loose[:, :-1])
            flux = np.where(flux > 0, np.minimum(flux, up * 0.5), np.maximum(flux, -down * 0.5))
            top = max(top, float(np.abs(flux).max(initial=0.0)) / rate)
            hi -= flux
            lo += flux
            moved += float(np.abs(flux).sum())
        if top < tol:
            break
    return moved


def _firm_failure(h: np.ndarray, firm: np.ndarray, base: np.ndarray, rate: float, max_dh: float,
                  blocked: np.ndarray | None) -> np.ndarray | None:
    """Thickness of the firm soil that breaks off per cell, None: none does. The steps from the
    firm soil of a cell down to the surface of its neighbours along the two axes make its slope;
    `rate` of what exceeds max_dh breaks off. Buried faces do not count."""
    k = _nb()
    if k is not None:
        out = np.empty(h.shape)
        has_b = blocked is not None
        some = k.firm_fail(h, firm, base, blocked if has_b else _NO_BLOCK, has_b, float(rate),
                           float(max_dh), out)
        return out if some else None
    s = h if blocked is None else np.where(blocked, np.inf, h)
    step = []
    for axis in (0, 1):
        a, z, n = np.zeros(h.shape), np.swapaxes(firm, 0, axis), np.swapaxes(s, 0, axis)
        v = np.swapaxes(a, 0, axis)  # view
        v[:-1] = np.maximum(v[:-1], z[:-1] - n[1:])
        v[1:] = np.maximum(v[1:], z[1:] - n[:-1])
        step.append(a)
    g = np.sqrt(step[0] * step[0] + step[1] * step[1])
    m = (g > max_dh) & (firm > base)
    if blocked is not None:
        m &= ~blocked
    return np.where(m, np.minimum((g - max_dh) * rate, firm - base), 0.0) if m.any() else None


# Least thickness (m) that breaks off per iteration, so that the last millimetres do not creep
BREAK_MIN = 0.002


def _ground_failure(h: np.ndarray, firm: np.ndarray, base: np.ndarray, ground: np.ndarray,
                    level: float, wall: float, step: float, rate: float,
                    blocked: np.ndarray | None) -> np.ndarray | None:
    """Thickness of the firm ground (the cells `ground` with firm <= level) that breaks off per
    cell, None: none does. It stands upright up to `wall` m (plus one `step`) above the surface
    around it; above that it slopes, `step` m per cell. Looks along the 8 directions of the grid."""
    deep = level - float(h[ground].min()) - wall
    if deep <= 1e-9:
        return None  # nowhere deeper than an upright wall
    reach = min(int(np.ceil(deep / step)) + 1, max(h.shape))
    k_ = _nb()
    if k_ is not None:
        out = np.empty(h.shape)
        has_b = blocked is not None
        some = k_.ground_fail(h, firm, base, ground, float(level), float(wall), float(step), reach,
                              blocked if has_b else _NO_BLOCK, has_b, float(rate), out)
        return out if some else None
    s = h if blocked is None else np.where(blocked, np.inf, h)
    nx, ny = h.shape
    low = np.full(h.shape, np.inf)
    for di in range(-1, 2):
        for dj in range(-1, 2):
            if di == 0 and dj == 0:
                continue
            d = step * np.sqrt(float(di * di + dj * dj))
            for k in range(1, reach + 1):
                a, b = k * di, k * dj
                if abs(a) >= nx or abs(b) >= ny:
                    break
                to = low[max(-a, 0):nx - max(a, 0), max(-b, 0):ny - max(b, 0)]
                np.minimum(to, s[max(a, 0):nx + min(a, 0), max(b, 0):ny + min(b, 0)] + k * d, out=to)
    over = firm - low - wall
    m = ground & (firm <= level + 1e-9) & (firm > base) & (over > 1e-9)
    if blocked is not None:
        m &= ~blocked
    if not m.any():
        return None
    return np.where(m, np.minimum(np.maximum(over * rate, np.minimum(over, BREAK_MIN)),
                                  firm - base), 0.0)


def _connected(cells: np.ndarray, seeds: np.ndarray) -> np.ndarray:
    """The parts of `cells` (bool, connected along the grid axes) that hold a cell of `seeds`."""
    got, n = cells & seeds, -1
    runs = []
    for a in (cells, cells.T):  # number the runs of cells along each axis
        start = ~a
        start[:, 0] = True
        runs.append(np.cumsum(start.ravel()).reshape(a.shape))
    while n != (n := int(got.sum())) and n:
        got = cells & (np.bincount(runs[0].ravel(), got.ravel()) > 0)[runs[0]]
        got = cells & (np.bincount(runs[1].ravel(), got.T.ravel()) > 0)[runs[1]].T
    return got


def _settled(h: np.ndarray, max_dh: float, tol: float, blocked: np.ndarray | None) -> bool:
    """Largest slope excess over unblocked pairs below tol (relax early stop)."""
    d0, d1 = np.abs(np.diff(h, axis=0)), np.abs(np.diff(h, axis=1))
    if blocked is not None:
        d0 = np.where(blocked[1:, :] | blocked[:-1, :], 0.0, d0)
        d1 = np.where(blocked[:, 1:] | blocked[:, :-1], 0.0, d1)
    ex = max(float(d0.max(initial=0.0)), float(d1.max(initial=0.0))) - max_dh
    return ex < tol


def _relax_block_inplace(h: np.ndarray, base: np.ndarray, iterations: int, rate: float,
                         max_dh: float, tol: float | None, blocked: np.ndarray | None,
                         scratch) -> float:
    """Repose relaxation of `h` in place (a view of the height grid); moved volume / cell_area.

    Per neighbour pair (k, k+1) along each axis in turn, with dh = h[k+1] - h[k]:
    excess = |dh| - max_dh; flux = sign(dh) * excess * rate where excess > 0, else 0 (0 on
    blocked pairs); clamped to min(flux, (h - base)[k+1] / 2) if flux > 0, else
    max(flux, -(h - base)[k] / 2) (never digs below base); h[k+1] -= flux; h[k] += flux.
    The temporaries live in `scratch(key, shape, dtype)` buffers (same operations and
    operation order as the allocating NumPy expressions, so the same bits)."""
    moved = 0.0
    for _ in range(iterations):
        for axis in (0, 1):
            if axis == 0:
                hi, lo, bhi, blo = h[1:, :], h[:-1, :], base[1:, :], base[:-1, :]
            else:
                hi, lo, bhi, blo = h[:, 1:], h[:, :-1], base[:, 1:], base[:, :-1]
            shp = hi.shape
            dh, ex, flux = (scratch(k, shp, float) for k in ("r_dh", "r_ex", "r_flux"))
            a, c = scratch("r_a", shp, float), scratch("r_c", shp, float)
            m = scratch("r_m", shp, bool)
            np.subtract(hi, lo, out=dh)
            np.abs(dh, out=ex)
            np.subtract(ex, max_dh, out=ex)  # excess
            np.sign(dh, out=flux)
            np.multiply(flux, ex, out=flux)
            np.multiply(flux, rate, out=flux)
            np.greater(ex, 0, out=m)
            np.logical_not(m, out=m)  # not (excess > 0), NaN included
            np.copyto(flux, 0.0, where=m)
            if blocked is not None:
                pair = (blocked[1:, :] | blocked[:-1, :]) if axis == 0 \
                    else (blocked[:, 1:] | blocked[:, :-1])
                np.copyto(flux, 0.0, where=pair)
            # positive flux: from k+1 to k; do not dig below base
            np.subtract(hi, bhi, out=a)
            np.multiply(a, 0.5, out=a)
            np.minimum(flux, a, out=a)
            np.subtract(lo, blo, out=c)
            np.negative(c, out=c)
            np.multiply(c, 0.5, out=c)
            np.maximum(flux, c, out=c)
            np.greater(flux, 0, out=m)
            np.copyto(c, a, where=m)  # c = clamped flux
            hi -= c
            lo += c
            moved += float(np.abs(c, out=c).sum())
        if tol is not None and _settled(h, max_dh, tol, blocked):
            break
    return moved


class HeightfieldTerrain:
    """Regular grid heightfield. Index [i, j] -> x = x0 + (i + .5) * cell, y = y0 + (j + .5) * cell."""

    def __init__(self, size_x: float, size_y: float, cell: float, origin=(0.0, 0.0),
                 material: Material = MATERIALS["soil"], base_height: float = 0.0,
                 resistance: str | DiggingResistance = "simple",
                 relaxation: str = "isotropic", firm_soil: FirmSoil | None = None) -> None:
        check_relaxation(relaxation)
        if cell <= 0 or size_x <= 0 or size_y <= 0:
            raise ValueError("invalid terrain dimensions")
        self.cell = float(cell)
        self.nx, self.ny = round(size_x / cell), round(size_y / cell)
        self.x0, self.y0 = float(origin[0]), float(origin[1])
        self.material = material
        # top of the firm soil per cell (base <= firm <= height), None: all soil is loose. Made by
        # `add_pile(firm=True)` and `open_ground`; firm_soil: its values, None = those of the material
        self.firm: np.ndarray | None = None
        self.firm_soil = material.firm if firm_soil is None else firm_soil
        # the cells of `open_ground`, None: the ground cannot be dug; the height of the ground
        # around them, None: `base_mean`; how high (m) firm ground stands upright
        self.diggable: np.ndarray | None = None
        self._ground_level: float | None = None
        # `enter_pits`: x0, x1, y0, y1 (m) of the ground that can be dug; None: machines stay above it
        self.pit_box: tuple[float, float, float, float] | None = None
        self.tracks_press = False  # `enter_pits`: tracks press through loose soil
        self._carrying: dict[bool, tuple[int, np.ndarray]] = {}  # tracks -> (revision, `carrying`)
        self._firm_ground = False
        self.ground_wall = 0.0
        self.base = np.full((self.nx, self.ny), float(base_height))
        self.height = self.base.copy()
        # how `relax` measures a slope: "axis" along the grid axes | "isotropic" by its gradient
        self.relaxation = relaxation
        self.payload_volume = 0.0
        self.outside_volume = 0.0
        self.dynamic_volume = 0.0  # owned by a particle layer (see module doc)
        self.blocked: np.ndarray | None = None
        # the force on the tool: a name of resistance.RESISTANCE_MODELS, or an own object
        self.resistance = resistance_model(resistance)
        # what the model keeps of the tool from tick to tick; None = a new one at the next
        # interact (per-tool state)
        self.resistance_state = None
        self.last_resistance: ResistanceParts | None = None  # of the last interact (logs)
        self.depth_filtered = 0.0  # low-passed height removed per tick (every model; per tool)
        self.surcharge_filtered = 0.0  # low-passed surcharge height (the same)
        self.cut_sink = None  # callable(volume, geom, pose) -> volume taken
        # cut_exclusive: what the cut_sink does not take is pushed ahead, never put into
        # payload_volume (hybrid particle "cut" scheme: the tool's load is particles only).
        # last_cut: (i0, j0, removed, new_height) of the current cut, set just before cut_sink
        # is called (removed / new_height are arrays over the cells i0.., j0..); last_capacity:
        # the bucket capacity of the current interact. Read by a cut_sink; not ledger state.
        # A cut_sink may put part of the cut back onto those cells (counted in its return
        # value); StepReport.cut_volume / contact_depth then report the net cut.
        self.cut_exclusive = False
        # bucket-frame unit direction of the last edge motion at >= 0.05 m/s (set by interact on
        # every such tick; per-tool state, swapped like `blocked`; used by _opening_share and
        # _shove for slower edges)
        self.sweep_dir: np.ndarray | None = None
        # the bucket shoved material with its shell and has not moved on (>= 0.05 m/s) or taken
        # anything in since: its footprint stays blocked for relaxation (per-tool state)
        self.shove_hold = False
        # the footprint of a bucket whose shell shoves (whole-grid relax; per-tool state, set
        # by interact) and that of the other tools of a shared terrain (set by a scene
        # of several machines around the tick of each and the whole-grid relax)
        self.shove_blocked: np.ndarray | None = None
        self.other_blocked: np.ndarray | None = None
        # a blade's edge velocity low-passed (world frame, time constant BLADE_V_TAU; per-tool
        # state): `_blade_off_axis` decides on it, so a physical blade's contact jitter does
        # not count as moving along its length / pressed down
        self.blade_v: np.ndarray | None = None
        self.last_cut: tuple | None = None
        self.last_capacity = 0.0
        self.spill_sink = None  # callable(volume, geom, pose) -> volume taken
        self.revision = 0
        self._buffers: dict[str, np.ndarray] = {}  # work buffers (see _scratch)
        xs = self.x0 + (np.arange(self.nx) + 0.5) * cell
        ys = self.y0 + (np.arange(self.ny) + 0.5) * cell
        self.xs, self.ys = xs, ys
        if not _NB.get("warm"):  # first terrain of the process: compile / load the numba
            _NB["warm"] = True  # kernels at setup, not in the first tick (no-op with NumPy)
            warm_up()

    # ---------------- setup / accounting ----------------
    @property
    def base(self) -> np.ndarray:
        """Where the soil ends: no tool digs deeper (read-only array: assign a new array to
        change it, so that `base_mean` stays in step)."""
        return self._base

    @base.setter
    def base(self, value) -> None:
        b = np.array(value, dtype=float)  # own copy: nobody else can write to it
        if b.shape != (self.nx, self.ny):
            raise ValueError(f"base shape {b.shape} != grid {(self.nx, self.ny)}")
        b.flags.writeable = False
        self._base = b
        self._base_mean = float(b.mean())
        if self.firm is not None:
            self.firm = np.maximum(self.firm, b)

    def __getstate__(self) -> dict:  # copy / pickle: the work buffers are not part of the state
        state = self.__dict__.copy()
        state["_buffers"] = {}
        state["_carrying"] = {}
        return state

    def __setstate__(self, state: dict) -> None:  # copy / pickle: keep `base` read-only
        state = dict(state)
        state.setdefault("_buffers", {})
        state.setdefault("relaxation", "axis")
        state.setdefault("firm", None)
        state.setdefault("firm_soil", None)
        state.setdefault("diggable", None)
        state.setdefault("_ground_level", None)
        state.setdefault("pit_box", None)
        state.setdefault("tracks_press", False)
        state["_carrying"] = {}
        state.setdefault("_firm_ground", False)
        state.setdefault("ground_wall", 0.0)
        legacy = state.pop("base", None)  # state pickled before `base` became a property
        self.__dict__.update(state)
        if legacy is not None:
            self.base = legacy
        else:
            self._base.flags.writeable = False

    @property
    def base_mean(self) -> float:
        """Mean of `base`; cached, `base` is read-only."""
        return self._base_mean

    @property
    def ground_level(self) -> float:
        """Height of the flat ground, also reported outside the grid: `base_mean`, unless
        `open_ground` lowered a part of `base`."""
        return self._base_mean if self._ground_level is None else self._ground_level

    @property
    def support_floor(self) -> float:
        """Machines stand at this height or higher: `ground_level` with diggable ground, else
        -inf (on the surface as it is, also after `enter_pits`)."""
        return -np.inf if self.diggable is None or self.pit_box is not None \
            else self.ground_level

    def enter_pits(self, tracks_press: bool = False) -> None:
        """Machines go down into the ground that can be dug (`open_ground`, before this): they stand
        on `carrying`. tracks_press: tracks press through loose soil (`terrain.pit_entry`)."""
        if self.diggable is None:
            raise ValueError("enter_pits: no ground can be dug")
        if tracks_press and self.firm is None:
            raise ValueError("enter_pits: there is no firm soil under the loose soil")
        self.tracks_press = bool(tracks_press)
        from coaria.terrain.pit_entry import warm_up
        warm_up()
        i, j = np.flatnonzero(self.diggable.any(1)), np.flatnonzero(self.diggable.any(0))
        self._pit_cells = (int(i[0]), int(i[-1]) + 1, int(j[0]), int(j[-1]) + 1)
        i0, i1, j0, j1 = self._pit_cells
        c = self.cell
        self.pit_box = (self.x0 + i0 * c, self.x0 + i1 * c, self.y0 + j0 * c, self.y0 + j1 * c)

    @property
    def carrying_height(self) -> np.ndarray:
        """`carrying` of wheels."""
        return self.carrying()

    def carrying(self, tracks: bool = False) -> np.ndarray:
        """The heights that machines stand on: `height`, after `enter_pits` with walls that are not
        upright (`terrain.pit_entry`). tracks: of what stands on tracks, which can press through
        loose soil (`enter_pits`). Follows `revision`."""
        if self.pit_box is None:
            return self.height
        tracks = tracks and self.tracks_press
        done = self._carrying.get(tracks)
        if done is None or done[0] != self.revision:
            from coaria.terrain.pit_entry import PRESS_MAX, carrying_surface
            h = self.height
            if tracks:
                h = np.clip(self.firm, h - PRESS_MAX, h)
            done = self._carrying[tracks] = (self.revision, carrying_surface(
                h, self.ground_level, self.cell, self._pit_cells))
        return done[1]

    def open_ground(self, x: tuple[float, float], y: tuple[float, float], depth: float,
                    firm: bool = True, wall: float = 1.5) -> None:
        """Make the ground diggable in the rectangle x[0]..x[1], y[0]..y[1] (m; the cells whose
        centre is inside), `depth` m deep. For flat ground, before the piles.

        firm: firm soil (`FirmSoil`), which stands upright up to `wall` m (plus the rise of one
        cell at that angle) and slopes at `FirmSoil.angle_deg` above that (assumed, not
        calibrated); else loose soil, which stands at its angle of repose. All firm areas of a
        terrain have the same `wall`. The rectangle must keep one cell inside the grid."""
        if firm and self.firm_soil is None:
            raise ValueError(f"material {self.material.name!r} has no firm soil (Material.firm)")
        if not (np.isfinite(depth) and depth > 0.0):
            raise ValueError(f"open_ground: depth must be above 0 m (got {depth!r})")
        if not (np.isfinite(wall) and wall >= 0.0):
            raise ValueError(f"open_ground: wall must be 0 m or more (got {wall!r})")
        (x0, x1), (y0, y1) = x, y
        if not (np.isfinite([x0, x1, y0, y1]).all() and x0 < x1 and y0 < y1):
            raise ValueError(f"open_ground: not a rectangle: x {x!r}, y {y!r}")
        c = self.cell - 1e-9
        if x0 < self.x0 + c or x1 > self.x0 + self.nx * self.cell - c \
                or y0 < self.y0 + c or y1 > self.y0 + self.ny * self.cell - c:
            raise ValueError(f"open_ground: x {x!r}, y {y!r} reaches the border of the terrain")
        inside = np.zeros((self.nx, self.ny), bool)
        inside[np.ix_((self.xs > x0) & (self.xs < x1), (self.ys > y0) & (self.ys < y1))] = True
        if not inside.any():
            raise ValueError(f"open_ground: x {x!r}, y {y!r} holds no cell")
        level = float(self.base[inside][0])
        if (self.base[inside] != level).any() or (self.height[inside] != level).any() \
                or abs(level - self.ground_level) > 1e-9:
            raise ValueError("open_ground: the ground there is not flat and bare")
        if firm and self._firm_ground and wall != self.ground_wall:
            raise ValueError(f"open_ground: wall {wall!r}, but the firm ground opened before has "
                             f"{self.ground_wall!r}: one value for all")
        self._ground_level = level
        self.diggable = inside if self.diggable is None else self.diggable | inside
        if firm:
            self._firm_ground, self.ground_wall = True, float(wall)
        self.base = np.where(inside, level - depth, self.base)
        if firm:
            _warm_up_firm()
        if firm or self.firm is not None:
            self.firm = np.where(inside, level if firm else level - depth,
                                 self.base if self.firm is None else self.firm)
        self.revision += 1

    @property
    def cell_area(self) -> float:
        return self.cell * self.cell

    def add_pile(self, center, radius: float, height: float, top_radius: float = 0.0,
                 length: float = 0.0, firm: bool = False) -> None:
        """Truncated cone (length=0) or ridge elongated along y. firm: of firm soil, which may
        stand steeper than loose soil (`FirmSoil`); loose ground that can be dug becomes firm
        under it. ValueError for a material without it."""
        if firm and self.firm_soil is None:
            raise ValueError(f"material {self.material.name!r} has no firm soil (Material.firm)")
        cx, cy = center
        X, Y = np.meshgrid(self.xs - cx, self.ys - cy, indexing="ij")
        dy = np.maximum(np.abs(Y) - length / 2, 0.0)
        r = np.hypot(X, dy)
        slope_len = max(radius - top_radius, 1e-6)
        h = height * np.clip((radius - r) / slope_len, 0.0, 1.0)
        # a pile stands on the ground, also where that can be dug; the pits beside it stay
        foot = self.base if self.diggable is None \
            else np.where(self.diggable & (h > 0.0), self.ground_level, self.base)
        self.height = np.maximum(self.height, foot + h)
        if firm:
            _warm_up_firm()
            self.firm = np.maximum(self.base if self.firm is None else self.firm, foot + h)
        self.revision += 1

    def ground_volume(self) -> float:
        """Soil on the grid as loose soil (m^3): firm soil counts `FirmSoil.swell` times."""
        v = float(np.sum(self.height - self.base)) * self.cell_area
        return v if self.firm is None else v + (self.firm_soil.swell - 1.0) * self.firm_volume()

    def firm_volume(self) -> float:
        """Space that the firm soil takes (m^3). What it loses is the soil dug in place;
        `StepReport.cut_volume` also counts loose soil that is pushed and cut again."""
        return 0.0 if self.firm is None \
            else float(np.sum(self.firm - self.base)) * self.cell_area

    def total_volume(self) -> float:
        return self.volumes()[1]

    def volumes(self) -> tuple[float, float]:
        """(ground_volume(), total_volume()) from one pass over the grid (same values as the
        two calls)."""
        g = self.ground_volume()
        return g, g + self.payload_volume + self.outside_volume + self.dynamic_volume

    @property
    def payload_mass(self) -> float:
        return self.payload_volume * self.material.density

    def height_at(self, x: float, y: float) -> float:
        i = int((x - self.x0) / self.cell)
        j = int((y - self.y0) / self.cell)
        if 0 <= i < self.nx and 0 <= j < self.ny:
            return float(self.height[i, j])
        return self.ground_level

    def heights_at(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Vectorised nearest-cell height; `ground_level` outside the grid."""
        return self._lookup(self.height, x, y)

    def _lookup(self, height: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        i = np.floor((np.asarray(x) - self.x0) / self.cell).astype(int)
        j = np.floor((np.asarray(y) - self.y0) / self.cell).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        out = np.full(np.shape(i), self.ground_level)
        out[ok] = height[i[ok], j[ok]]
        return out

    def support_heights_at(self, x: np.ndarray, y: np.ndarray,
                           way: tuple | None = None, tracks: bool = False) -> np.ndarray:
        """`heights_at` for what stands on the ground: at least `support_floor`, after
        `enter_pits` of `carrying` (which has `tracks`). way: the x and y part of the unit heading of the wheels or
        tracks, along which a wall of a pit then carries like a slope (`terrain.pit_entry`)."""
        if self.pit_box is not None:
            h = self._lookup(self.carrying(tracks), x, y)
            if way is None:
                return h
            from coaria.terrain.pit_entry import along_the_way
            return along_the_way(self, x, y, h, way, tracks)
        h = self.heights_at(x, y)
        return h if self.diggable is None else np.maximum(h, self.support_floor)

    def support_plane(self, center, fwd, half_len: float, half_w: float,
                      n_len: int = 9, n_w: int = 3) -> tuple[float, float, float]:
        """Plane under a wheel: returns (height at center, slope along fwd, max height).

        Least-squares line along fwd, raised so that no sampled column is above it."""
        f = np.asarray(fwd[:2], float)
        f /= max(np.linalg.norm(f), 1e-9)
        lat = np.array([-f[1], f[0]])
        s = np.linspace(-half_len, half_len, n_len)
        w = np.linspace(-half_w, half_w, n_w)
        S, W = np.meshgrid(s, w, indexing="ij")
        x = center[0] + S * f[0] + W * lat[0]
        y = center[1] + S * f[1] + W * lat[1]
        h = self.support_heights_at(x, y)
        hs = h.max(axis=1)
        slope, a = np.polyfit(s, hs, 1)
        a += float(np.max(hs - (a + slope * s)))
        return float(a), float(slope), float(h.max())

    def deposit(self, x: float, y: float, volume: float, radius: float = 0.25) -> None:
        """Public deposit (e.g. a particle merging back into the heightfield)."""
        self._deposit(x, y, volume, radius)
        self.revision += 1

    def _deposit(self, x: float, y: float, volume: float, radius: float = 0.25) -> None:
        if volume <= 0:
            return
        i0 = int(np.floor((x - radius - self.x0) / self.cell))
        i1 = int(np.floor((x + radius - self.x0) / self.cell)) + 1
        j0 = int(np.floor((y - radius - self.y0) / self.cell))
        j1 = int(np.floor((y + radius - self.y0) / self.cell)) + 1
        ii0, ii1 = max(i0, 0), min(i1, self.nx)
        jj0, jj1 = max(j0, 0), min(j1, self.ny)
        if ii1 <= ii0 or jj1 <= jj0:
            self.outside_volume += volume
            return
        n = (ii1 - ii0) * (jj1 - jj0)
        self.height[ii0:ii1, jj0:jj1] += volume / (n * self.cell_area)

    def deposit_cone(self, x: float, y: float, volume: float, radius: float = 0.5) -> None:
        """Deposit `volume` as a cone of base `radius` centred at (x, y) (cell weights
        1 - r / radius, normalised over the cells inside the grid, so the ledger is exact; all of
        it goes to `outside_volume` if no weighted cell is inside). Unlike `deposit` (a flat
        square), small volumes leave a rounded heap, not a flat slab below the repose slope."""
        if volume <= 0:
            return
        i0 = max(int(np.floor((x - radius - self.x0) / self.cell)), 0)
        i1 = min(int(np.floor((x + radius - self.x0) / self.cell)) + 1, self.nx)
        j0 = max(int(np.floor((y - radius - self.y0) / self.cell)), 0)
        j1 = min(int(np.floor((y + radius - self.y0) / self.cell)) + 1, self.ny)
        w = None
        if i1 > i0 and j1 > j0:
            X, Y = np.meshgrid(self.xs[i0:i1] - x, self.ys[j0:j1] - y, indexing="ij")
            w = np.maximum(1.0 - np.hypot(X, Y) / radius, 0.0)
        if w is None or w.sum() <= 0:
            self.outside_volume += volume
        else:
            self.height[i0:i1, j0:j1] += volume * w / (w.sum() * self.cell_area)
        self.revision += 1

    # ---------------- bucket interaction ----------------
    def front_level(self, geom: BucketGeometry, pose: BucketPose) -> float:
        """World height of the material just in front of the opening (median across the width).

        While the bucket is inside the pile this material closes the opening and holds the
        payload in, like the passive wedge in front of a real bucket."""
        R, o = pose.rotation, pose.origin
        e = np.asarray(geom.edge_xz)
        ys = np.linspace(-geom.width / 2 + 0.2, geom.width / 2 - 0.2, 5)
        pts = np.stack([np.full(5, e[0] + 0.25), ys, np.full(5, e[1])], 1) @ R.T + o
        return float(np.median(self.heights_at(pts[:, 0], pts[:, 1])))

    def bucket_capacity(self, geom: BucketGeometry, pose: BucketPose,
                        confined: bool = True) -> float:
        """Volume the bucket can hold in its current attitude.

        Free (lifted out): material below the lower opening point plus a repose-angle heap.
        Confined (opening covered by the pile): material below the pile surface in front of
        the opening, up to the full interior. The larger of the two applies."""
        R = pose.rotation
        prof = np.asarray(geom.profile_xz)
        # world-vertical coordinate of profile points (y-extent ignored: roll assumed small)
        zw = prof[:, 0] * R[2, 0] + prof[:, 1] * R[2, 2]
        # horizontal coordinate in the bucket's vertical plane: along the horizontal direction
        # perpendicular to the bucket y axis (well defined for any curl, also with the opening
        # facing straight up, where the horizontal part of the x axis vanishes)
        hd = np.array([R[1, 1], -R[0, 1]])
        hd /= max(np.linalg.norm(hd), 1e-9)
        hx = prof[:, 0] * (R[0, 0] * hd[0] + R[1, 0] * hd[1]) \
            + prof[:, 1] * (R[0, 2] * hd[0] + R[1, 2] * hd[1])
        pw = np.stack([hx, zw], axis=1)
        e, l = np.asarray(geom.edge_xz), np.asarray(geom.lip_xz)
        ez = e[0] * R[2, 0] + e[1] * R[2, 2]
        lz = l[0] * R[2, 0] + l[1] * R[2, 2]
        level = min(ez, lz)
        clipped = _clip_below(pw, level)
        if len(clipped) < 3:
            return 0.0
        struck = abs(polygon_area(clipped)) * geom.width
        # heap above the overflow level: triangular ridge at the angle of repose over the
        # free-surface length L (approximation of heaped capacity)
        top = clipped[clipped[:, 1] >= level - 1e-6]
        span = float(top[:, 0].max() - top[:, 0].min()) if len(top) >= 2 else 0.0
        heap = geom.width * span * span / 4 * np.tan(np.radians(self.material.repose_angle_deg))
        side = abs(float(R[2, 1])) if geom.side_pour else 0.0  # sin(roll): side-dump bucket
        if side > 0.0:
            # the lower side plate's top edge is the overflow level of the struck part; the
            # heap slides off over 0.1 rad of roll
            low = _clip_below(pw, level - 0.5 * geom.width * side)
            struck = abs(polygon_area(low)) * geom.width if len(low) >= 3 else 0.0
            heap *= max(0.0, 1.0 - side / 0.1)
        free = struck + geom.heap_factor * heap
        if not confined:
            return free
        front = self.front_level(geom, pose) - pose.origin[2]
        if front <= level:
            return free
        conf = _clip_below(pw, front)
        held = abs(polygon_area(conf)) * geom.width if len(conf) >= 3 else 0.0
        return max(free, held)

    def fill_polygon(self, geom: BucketGeometry, pose: BucketPose,
                     volume: float) -> np.ndarray:
        """Payload cross-section (bucket-frame x-z polygon) for rendering.

        Free surface perpendicular to gravity; above the overflow level a rounded repose heap
        (`rounded_heap_points`).
        Confined (more payload than the free bucket holds, held in by the pile in front, or
        a heap that would stand steeper than repose): a surface sloping down towards the
        opening at the angle of repose, as material leaning on the pile in front."""
        prof = np.asarray(geom.profile_xz)
        g = pose.rotation[2, :]  # world up in bucket frame
        u = np.array([g[0], g[2]])
        u /= max(np.linalg.norm(u), 1e-9)
        target = volume / geom.width
        if target <= 1e-6:
            return np.zeros((0, 2))
        c_over = min(np.dot(geom.edge_xz, u), np.dot(geom.lip_xz, u))
        tan = np.tan(np.radians(self.material.repose_angle_deg))

        def area(p: np.ndarray) -> float:
            return abs(polygon_area(p)) if len(p) >= 3 else 0.0

        def plane_fill(n: np.ndarray, top: float) -> np.ndarray:
            """Profile below the plane n.p = c (c up to ``top``) holding ``target``."""
            kf = _nb()
            if kf is not None:  # compiled bisection (area summed in a loop: display only)
                return kf.plane_fill(np.ascontiguousarray(prof, dtype=float),
                                     np.ascontiguousarray(n, dtype=float), float(top),
                                     float(target))
            lo, hi = float((prof @ n).min()), float(top)
            for _ in range(30):
                mid = 0.5 * (lo + hi)
                if area(clip_halfplane(prof, n, mid)) < target:
                    lo = mid
                else:
                    hi = mid
            return clip_halfplane(prof, n, hi)

        full = clip_halfplane(prof, u, c_over)
        a_full = area(full)
        if target <= a_full:
            return plane_fill(u, c_over)
        a_prof = abs(polygon_area(prof))

        def overfull() -> np.ndarray:
            """Profile plus a repose heap on the opening (payload above the struck volume)."""
            n = len(prof)
            m = 0.5 * (prof + np.roll(prof, -1, axis=0))
            mo = 0.5 * (np.asarray(geom.edge_xz) + np.asarray(geom.lip_xz))
            k = int(np.argmin(np.linalg.norm(m - mo, axis=1)))  # the open front edge
            d = prof[(k + 1) % n] - prof[k]
            out = np.array([d[1], -d[0]])
            if float(out @ (prof.mean(0) - m[k])) > 0:
                out = -out
            cr = abs(float(d[0] * u[1] - d[1] * u[0]))  # |d x u|
            if float(out @ u) <= 0 or cr < 1e-6:  # opening faces down: nothing heaps on it
                return prof.copy()
            span = float(np.linalg.norm(d))
            # heap on the opening, its height measured along u (span * cr / span = cr)
            pts = rounded_heap_points(prof[k], prof[(k + 1) % n], u,
                                      (target - a_prof) * span / cr, tan,
                                      span / 2 * tan * 1.5)
            return np.insert(prof, k + 1, pts, axis=0)

        def confined() -> np.ndarray:
            # Before 2026-12-08 a level surface over the whole interior: in the dig attitude
            # it ended in the opening plane, drawn as a flat face up to the open front.
            if target >= a_prof:
                return overfull()
            tv = np.array([u[1], -u[0]])
            mid_open = 0.5 * (np.asarray(geom.edge_xz) + np.asarray(geom.lip_xz))
            sg = 1.0 if float((mid_open - prof.mean(0)) @ tv) >= 0 else -1.0
            n = u + tan * sg * tv  # surface w = c - tan * sg * t: down towards the opening
            return plane_fill(n, float((prof @ n).max()))
        # heap: insert apex above the free-surface segment
        on = np.abs(full @ u - c_over) < 1e-6
        idx = np.flatnonzero(on)
        if len(idx) < 2:
            return confined()
        n = len(full)
        # the longest free-surface segment (a clip through a vertex can also leave a tiny one).
        # Edges on the line in a row count as one (since 2026-12-19: a vertex of the outline
        # cut by the line split it, the span halved for a frame and the heap stood twice as high)
        edge_on = on & np.roll(on, -1)  # edge k -> k + 1 on the line
        if not edge_on.any():
            return confined()
        if edge_on.all():  # degenerate: the whole outline on the line
            return confined()
        start = int(np.flatnonzero(~edge_on)[0]) + 1  # walk from just after an edge off the line
        runs, cur = [], None
        for j in range(n):
            k = (start + j) % n
            if edge_on[k]:
                cur = [k, k] if cur is None else [cur[0], k]
            elif cur is not None:
                runs.append(cur)
                cur = None
        if cur is not None:
            runs.append(cur)
        segs = [(float(np.linalg.norm(full[(r1 + 1) % n] - full[r0])), r0, r1) for r0, r1 in runs]
        span, k, k1 = max(segs)
        if k1 != k:  # drop the vertices inside the run: one segment full[k] -> full[k + 1]
            inner = [(k + 1 + j) % n for j in range((k1 - k) % n)]
            full = np.delete(full, inner, axis=0)
            k -= sum(1 for i in inner if i < k)
            n = len(full)
        if span < 0.05 * float(np.ptp(prof[:, 0]) + np.ptp(prof[:, 1])):
            return confined()
        a, b = full[k], full[(k + 1) % n]
        h = 2 * (target - a_full) / max(span, 1e-6)
        h_max = span / 2 * tan * 1.5
        # rounded heap (not a single apex: the drawn crest was a sharp ridge, 2026-12-09)
        heap = np.insert(full, k + 1, rounded_heap_points(a, b, u, target - a_full, tan, h_max),
                         axis=0)
        # The heap gives way to the confined / overfull shape. Above h_max it cannot show the
        # payload: the larger of the two (as before). A bucket narrower than its opening shows
        # less: across the width a heap stands under shoulder ramps from the side plates
        # (rendering.payload_heap, 1.5 tan), which hold a mean height of width / 4 x 1.5 tan;
        # until 2026-12-19 its heap stood as a spike for a few frames, then jumped to the other
        # shape at h_max. For such a bucket the heap blends into the other shape over
        # h_sw .. min((1 + HEAP_BLEND) h_sw, h_max) (`blend_fill`, smoothstep; both hold the
        # payload there): continuous in the pose and the volume, no hysteresis.
        h_sw = min(h_max, geom.width / 4 * tan * 1.5)
        h_end = min((1.0 + HEAP_BLEND) * h_sw, h_max)
        if h > h_sw and h_end > h_sw + 1e-3 * h_max:
            x = min((h - h_sw) / (h_end - h_sw), 1.0)
            return blend_fill(heap, confined(), u, x * x * (3.0 - 2.0 * x))
        if h > h_max:  # the heap cannot show the payload: draw the larger of the two
            alt = confined()
            if area(alt) > area(heap):
                return alt
        return heap

    def interact(self, geom: BucketGeometry, pose: BucketPose, dt: float,
                 spill_rate: float = 4.0) -> StepReport:
        """Cut terrain intersecting the bucket envelope, fill payload, push/spill excess.

        spill_rate: m^3/s maximum outflow when payload exceeds current-attitude capacity.
        """
        rep = StepReport()
        R, o = pose.rotation, pose.origin
        prof = np.asarray(geom.profile_xz)
        half_w = geom.width / 2
        kn = _nb()
        # footprint AABB of envelope in world
        if kn is not None:
            lo, hi = kn.corners(_profile_array(geom), float(half_w), np.asarray(o, float),
                                np.asarray(R, float))
        else:
            corners = []
            for px, pz in prof:
                for sy in (-half_w, half_w):
                    corners.append(o + R @ np.array([px, sy, pz]))
            corners = np.asarray(corners)
            lo, hi = corners.min(0), corners.max(0)
        i0 = max(int(np.floor((lo[0] - self.x0) / self.cell)), 0)
        i1 = min(int(np.ceil((hi[0] - self.x0) / self.cell)) + 1, self.nx)
        j0 = max(int(np.floor((lo[1] - self.y0) / self.cell)), 0)
        j1 = min(int(np.ceil((hi[1] - self.y0) / self.cell)) + 1, self.ny)

        speed = float(np.linalg.norm(pose.velocity))
        if geom.mode != "push" and speed >= 0.05:  # last direction at >= 0.05 m/s (any tick)
            self.sweep_dir = (R.T @ np.asarray(pose.velocity, float)) / speed
        if geom.mode == "push":
            v_now = np.asarray(pose.velocity, float)
            a = min(dt / BLADE_V_TAU, 1.0) if dt > 0 else 1.0
            prev = np.zeros(3) if self.blade_v is None else self.blade_v  # from rest
            self.blade_v = (1.0 - a) * prev + a * v_now
        driving = geom.mode == "drive" and self._driving_into_opening(geom, pose)
        capacity = 0.0 if geom.mode == "push" else self.bucket_capacity(geom, pose)
        if driving:
            capacity = max(capacity, geom.struck_capacity)
        ahead = self.resistance.observe(self, geom, pose)  # before the cut changes the heights
        # buried: the pile in front of the opening holds the payload in. Then nothing spills
        # forward even if the confined capacity fluctuates with the surface in front (spilling
        # there would only feed the cut again: a recirculation loop that piles material up).
        buried = driving or (geom.mode != "push" and capacity > self.bucket_capacity(
            geom, pose, confined=False) + 1e-9)
        rep.capacity = capacity
        self.last_capacity = capacity
        self.blocked = None  # cells occupied by a full bucket (no relaxation flux in/out)
        self.shove_blocked = None  # the same while the shell shoves (also for the whole grid)
        if i1 > i0 and j1 > j0:
            sub = self.height[i0:i1, j0:j1]
            if sub.max() > lo[2]:
                X, Y = np.meshgrid(self.xs[i0:i1], self.ys[j0:j1], indexing="ij")
                P = np.stack([X - o[0], Y - o[1], np.zeros_like(X) - o[2]], axis=-1)
                pb = P @ R  # bucket-frame coordinates of column base points (z=0 world)
                d = R[2, :]  # world z axis in bucket frame
                if kn is not None:  # the same per column, compiled (same bits)
                    t_hi, hit, footprint, new_h, removed, rsum, any_hit = kn.columns(
                        pb, _profile_array(geom), float(d[0]), float(d[2]), sub,
                        self.base[i0:i1, j0:j1], float(half_w))
                else:
                    inside_w = np.abs(pb[..., 1] + 0.0) <= half_w  # roll small
                    # clip vertical line p(t) = pb + t*d (t = world z) against convex polygon
                    t_lo = np.full(X.shape, -np.inf)
                    t_hi = np.full(X.shape, np.inf)
                    n = len(prof)
                    for k in range(n):
                        a, b = prof[k], prof[(k + 1) % n]
                        ex, ez = b[0] - a[0], b[1] - a[1]
                        # inward normal for CCW polygon: (-ez, ex)
                        nx_, nz_ = -ez, ex
                        s0 = (pb[..., 0] - a[0]) * nx_ + (pb[..., 2] - a[1]) * nz_
                        ds = d[0] * nx_ + d[2] * nz_
                        if abs(ds) < 1e-12:
                            bad = s0 < 0
                            t_lo[bad], t_hi[bad] = np.inf, -np.inf
                            continue
                        t = -s0 / ds
                        if ds > 0:
                            t_lo = np.maximum(t_lo, t)
                        else:
                            t_hi = np.minimum(t_hi, t)
                    hit = inside_w & (t_hi > t_lo) & (sub > t_lo)
                    footprint = inside_w & (t_hi > t_lo)
                    any_hit = hit.any()
                if any_hit:
                    if kn is None:
                        new_h = np.where(hit, np.maximum(t_lo, self.base[i0:i1, j0:j1]), sub)
                        removed = np.where(hit, sub - new_h, 0.0)
                        rsum = removed.sum()
                    depth = removed  # height; `removed`: loose soil from here on
                    if self.firm is not None and rsum > 0:
                        firm = self.firm[i0:i1, j0:j1]
                        cut = np.maximum(np.minimum(firm, sub) - new_h, 0.0)
                        self.firm[i0:i1, j0:j1] = np.where(cut > 0, new_h, firm)
                        removed = removed + (self.firm_soil.swell - 1.0) * cut
                        rsum = removed.sum()
                    dv = float(rsum) * self.cell_area
                    if dv > 0:
                        self.height[i0:i1, j0:j1] = new_h
                        rep.cut_volume = dv
                        rep.contact_depth = float(depth.max())
                        shell = 0.0
                        cut_all = removed
                        # full against the bucket's size, not a tilted attitude's small
                        # capacity (a few litres left after a dump are not "full")
                        cap0 = max(capacity, geom.struck_capacity)
                        full0 = (not self.cut_exclusive and cap0 > 1e-9
                                 and self.payload_volume >= cap0 * 0.98 - 1e-9)
                        if geom.mode != "push" and not full0:  # a bucket ("drive" backhoe,
                            # "attitude" loader) with room: only what the opening swept can
                            # enter it; what the floor, back or side plates swept is shoved
                            # aside (_opening_share). A full bucket takes nothing in: all its
                            # cut is pushed ahead as before (split, the shell's share followed
                            # the physical wheel loader's +-0.5 m/s sideways jitter while it
                            # stalled in the pile and spread 2 m3 a cycle to its sides)
                            share = self._opening_share(geom, pose, pb, d, new_h, new_h + depth,
                                                        t_hi, hit)  # (sub is already new_h)
                            if share is not None:
                                removed = removed * share
                                shell = max(dv - float(removed.sum()) * self.cell_area, 0.0)
                                dv -= shell
                                rep.displaced = shell
                        if self.cut_sink is not None and dv > 0:
                            self.last_cut = (i0, j0, removed, new_h)
                            dv -= min(max(self.cut_sink(dv, geom, pose), 0.0), dv)
                            self.last_cut = None
                            back = self.height[i0:i1, j0:j1] - new_h
                            if back.any():  # the sink put part of the cut back (CutFeeder
                                # carry): report the net cut (telemetry, cutting force)
                                net = cut_all - back
                                rep.cut_volume = float(net.sum()) * self.cell_area
                                rep.contact_depth = float(max((depth - back).max(), 0.0))
                        room = 0.0 if self.cut_exclusive else max(capacity - self.payload_volume,
                                                                  0.0)
                        take = min(dv, room)
                        self.payload_volume += take
                        rep.to_payload = take
                        rest = dv - take
                        if rest > 0 or shell > 0:
                            fmask = np.zeros(self.height.shape, bool)
                            fmask[i0:i1, j0:j1] = footprint
                            if rest > 0 and self._blade_off_axis(geom, pose.rotation,
                                                                 self.blade_v):
                                # blade pressed down / moving along its length: placed along
                                # the low-passed motion
                                self._shove(geom, BucketPose(pose.origin, pose.rotation,
                                                             self.blade_v), rest, fmask)
                            elif rest > 0:  # surplus of a full bucket, or the blade's cut
                                self._push_ahead(geom, pose, rest, fmask)
                            if shell > 0:  # pushed by the shell: ahead of the pushing face
                                self._shove(geom, pose, shell, fmask)
                            rep.pushed = rest + shell
                # a full bucket occupies its footprint: no relaxation flux into it (that flux
                # would be cut again and pushed out every tick). With room left, the pile may
                # still collapse into the opening and be taken in on the next cut.
                # The same while the shell shoves material aside, and after that while the
                # bucket stays slow (< 0.05 m/s, `shove_hold`): the berm it leaves would
                # otherwise slump back under the bucket and be cut and shoved again every tick.
                if rep.displaced > 0:
                    self.shove_hold = True
                elif rep.to_payload > 0 or speed >= 0.05:
                    self.shove_hold = False
                full = self.payload_volume >= capacity * 0.98 - 1e-9
                shoving = rep.displaced > 0 or (self.shove_hold and speed < 0.05)
                if (full or shoving) and footprint.any():
                    mask = np.zeros(self.height.shape, bool)
                    mask[i0:i1, j0:j1] = footprint
                    self.blocked = mask
                    if shoving and not full:  # also kept by the whole-grid relax. Not for
                        # a full bucket (shove_hold may still be set): the pile slumping onto
                        # it is what a curl then heaps in (blocked there, a wheel loader
                        # carried 13 % less to the truck)
                        self.shove_blocked = mask
        # spill when attitude no longer holds the payload
        excess = 0.0 if buried else self.payload_volume - capacity
        if excess > 1e-9:
            out = min(excess, spill_rate * dt)
            self.payload_volume -= out
            rep.spilled = out
            if self.spill_sink is not None:
                out -= min(max(self.spill_sink(out, geom, pose), 0.0), out)
            e = o + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
            half = R @ np.array([0.0, max(geom.width / 2 - 0.2, 0.0), 0.0])
            if geom.side_pour and abs(float(R[2, 1])) > 0.1:  # over the lower side plate
                prof = np.asarray(geom.profile_xz, float)
                y = -np.sign(float(R[2, 1])) * geom.width / 2
                cz = float(prof[:, 1].mean())
                a = o + R @ np.array([float(prof[:, 0].min()), y, cz])
                b = o + R @ np.array([geom.edge_xz[0], y, cz])
                self._deposit_heap(a, b, out)
            else:
                self._deposit_heap(e - half, e + half, out)
        if (buried and self.payload_volume >= capacity * 0.98 - 1e-9) or geom.mode == "push":
            # full bucket pushed into the pile: material in front cannot enter and has to be
            # shoved (passive earth pressure on the bucket front, see _reaction)
            e = o + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
            opening = float(np.hypot(geom.lip_xz[0] - geom.edge_xz[0],
                                     geom.lip_xz[1] - geom.edge_xz[1]))
            rep.surcharge_height = float(np.clip(self.front_level(geom, pose) - e[2], 0.0,
                                                 opening))
        rep.force = self._reaction(geom, pose, rep, dt, ahead)
        if rep.cut_volume or rep.spilled:
            self.revision += 1
        return rep

    def _opening_share(self, geom: BucketGeometry, pose: BucketPose, pb: np.ndarray,
                       d: np.ndarray, bottom: np.ndarray, top: np.ndarray, t_hi: np.ndarray,
                       hit: np.ndarray) -> np.ndarray | None:
        """Share (0..1, per cell of the window) of each cut column (`hit`, removed from `top`
        down to `bottom`, world z) that came in through the opening; the rest the outer shell
        (floor, back, top and side plates) pushed. None: no split (everything as before).

        - The part inside the envelope (`bottom` .. min(`top`, `t_hi`)): the material is at
          rest, so relative to the bucket it moves with -v (v: edge velocity). The point in the
          middle of that part came in through the face that the ray from it along +v leaves the
          envelope by (the convex profile faces and the two side plates, bucket frame).
        - The part above the envelope (`t_hi` .. `top`; T0 removes the whole column): it rests
          on the face that bounds the column from above. It falls in if that face is the
          opening (opening facing up), else it lies on the top plate or the back.
        Opening faces: those along the segment edge-lip (`_opening_faces`). At edge speeds
        below 0.05 m/s the last direction at least that fast is used (`sweep_dir`, bucket
        frame: a stalled drag is still a drag); before any (first ticks), no split. Rotation of
        the bucket (curl) is not taken into account: only the edge velocity is known.

        Before 2026-12-16 every cut went into the bucket while it had room ("drive" backhoe and
        "attitude" loader buckets alike): material that the back or the floor pushed (a backhoe
        bucket moving out to the pile back first, its floor pressing into the pile while
        penetrating; a loader bucket dragged backwards) was loaded as if it came in over the
        edge. The "push" blade carries nothing and is not split."""
        R = pose.rotation
        v = R.T @ np.asarray(pose.velocity, float)
        speed = float(np.linalg.norm(v))
        if speed >= 0.05:
            u = v / speed
        elif self.sweep_dir is not None:  # set by interact on every faster tick
            u = self.sweep_dir
        else:
            return None
        prof = np.asarray(geom.profile_xz)
        is_open = _opening_faces(geom)
        n = len(prof)
        d = np.asarray(d, float)
        b, tp, th, P = bottom[hit], top[hit], t_hi[hit], pb[hit]
        z_in_hi = np.minimum(tp, th)
        len_in = np.maximum(z_in_hi - b, 0.0)
        len_up = np.maximum(tp - np.maximum(th, b), 0.0)
        p = P + (0.5 * (b + z_in_hi))[:, None] * d[None, :]  # middle of the inside part
        s_best = np.full(len(p), np.inf)
        via = np.zeros(len(p), bool)  # the ray leaves through an opening face
        t_top = np.full(len(p), np.inf)
        top_open = np.zeros(len(p), bool)  # the face above the column is an opening face
        for k in range(n):
            a, c = prof[k], prof[(k + 1) % n]
            nx_, nz_ = -(c[1] - a[1]), c[0] - a[0]  # inward normal (CCW)
            un = u[0] * nx_ + u[2] * nz_
            if un < -1e-12:  # the ray leaves through this face
                s = -((p[:, 0] - a[0]) * nx_ + (p[:, 2] - a[1]) * nz_) / un
                better = s < s_best
                s_best = np.where(better, s, s_best)
                via = np.where(better, is_open[k], via)
            ds = d[0] * nx_ + d[2] * nz_
            if ds < -1e-12:  # bounds the vertical line from above (as t_hi in interact)
                t = -((P[:, 0] - a[0]) * nx_ + (P[:, 2] - a[1]) * nz_) / ds
                better = t < t_top
                t_top = np.where(better, t, t_top)
                top_open = np.where(better, is_open[k], top_open)
        if abs(u[1]) > 1e-12:  # side plates y = +-width / 2
            s = (np.sign(u[1]) * geom.width / 2 - p[:, 1]) / u[1]
            via = np.where(s < s_best, False, via)
            s_best = np.minimum(s, s_best)
        via |= np.isinf(s_best)  # no exit found (degenerate): as before
        tot = len_in + len_up
        frac = np.where(tot > 0, (len_in * via + len_up * top_open) / np.maximum(tot, 1e-12),
                        1.0)
        out = np.zeros(hit.shape)
        out[hit] = frac
        return out

    @staticmethod
    def _driving_into_opening(geom: BucketGeometry, pose: BucketPose) -> bool:
        """Edge moving into the opening: velocity within 60 deg of the outward opening normal."""
        v = pose.velocity
        speed = float(np.linalg.norm(v))
        if speed < 0.05:
            return False
        e, l = np.asarray(geom.edge_xz), np.asarray(geom.lip_xz)
        n = np.array([l[1] - e[1], -(l[0] - e[0])])  # perpendicular to the opening
        c = np.asarray(geom.profile_xz).mean(0)
        if np.dot(n, 0.5 * (e + l) - c) < 0:
            n = -n  # point out of the bucket
        nw = pose.rotation @ np.array([n[0], 0.0, n[1]])
        return float(np.dot(nw, v)) > 0.5 * speed * float(np.linalg.norm(nw))

    def _push_ahead(self, geom: BucketGeometry, pose: BucketPose, volume: float,
                    footprint: np.ndarray | None = None, reach: float = 3.0) -> None:
        """Displace surplus a full bucket cannot take as material at rest against its front.

        The new surface is max(h, L - tan(repose) * dist), where dist is the distance from the
        cutting-edge segment (across the bucket width) and L is solved exactly so the added
        volume equals `volume` (water filling on c = h + tan * dist). Material therefore goes
        to the lowest reachable places in front of and beside the bucket and never stands
        steeper than repose, instead of being stacked on the pile face ahead. Cells occupied by
        the bucket (footprint, full-grid mask) and cells behind the edge get nothing."""
        R, o = pose.rotation, pose.origin
        e = o + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
        f = np.array([R[0, 0], R[1, 0]])
        vh = pose.velocity[:2]
        if geom.mode != "attitude" and np.linalg.norm(vh) > 0.05:
            f = vh  # material is shoved along the motion, not along the tool axis
        f = f / max(np.linalg.norm(f), 1e-9)
        lat = np.array([-f[1], f[0]])
        r = reach + geom.width / 2
        i0 = max(int(np.floor((e[0] - r - self.x0) / self.cell)), 0)
        i1 = min(int(np.ceil((e[0] + r - self.x0) / self.cell)) + 1, self.nx)
        j0 = max(int(np.floor((e[1] - r - self.y0) / self.cell)), 0)
        j1 = min(int(np.ceil((e[1] + r - self.y0) / self.cell)) + 1, self.ny)
        if i1 <= i0 or j1 <= j0:
            self.outside_volume += volume
            return
        X, Y = np.meshgrid(self.xs[i0:i1] - e[0], self.ys[j0:j1] - e[1], indexing="ij")
        s_ = X * f[0] + Y * f[1]
        w_ = np.maximum(np.abs(X * lat[0] + Y * lat[1]) - geom.width / 2, 0.0)
        dist = np.hypot(np.maximum(s_, 0.0), geom.side_spill_cost * w_)
        if geom.mode == "push":
            # material escapes around the blade ends: the berm is a crescent, highest at the
            # blade centre (not a prism with its crest parallel to the blade)
            u = np.minimum(np.abs(X * lat[0] + Y * lat[1]) / (geom.width / 2), 1.0)
            dist = dist + 0.25 * geom.width * u * u
        ok = (dist < reach) & (s_ > -0.3) & ((s_ > 0.0) | (w_ > 0.0))
        if footprint is not None:
            ok &= ~footprint[i0:i1, j0:j1]
        if not ok.any():
            self._deposit(e[0], e[1], volume, radius=geom.width / 2)
            return
        self._fill_repose(i0, i1, j0, j1, dist, ok, volume,
                          footprint if e[2] < self.ground_level - LANDING_DEPTH else None)

    @staticmethod
    def _blade_off_axis(geom: BucketGeometry, rotation, velocity) -> bool:
        """A "push" blade moving at >= 0.05 m/s mostly down (horizontal part < 0.3 of the
        speed, falling; a blade lifted out at the end of a pass keeps `_push_ahead`) or more
        than 60 deg off its face normal (along its length): its cut goes around it / ahead of
        its end (`_shove`), not into the crescent in front of the edge (`_push_ahead`, which
        assumes the edge across the motion; 2026-12-16). `velocity` is the low-passed one
        (`blade_v`): with the raw edge velocity the physical cad_dozer's contact jitter sent
        116 ticks, half of what it pushed (3.9 m3), sideways."""
        if geom.mode != "push" or velocity is None:
            return False
        v = np.asarray(velocity, float)
        sp = float(np.linalg.norm(v))
        if sp < 0.05:
            return False
        vh = v[:2]
        nh = float(np.linalg.norm(vh))
        if nh < 0.3 * sp:
            return bool(v[2] < 0.0)
        n = np.asarray(rotation)[:2, 0]  # the blade's face normal (x axis), horizontal
        nn = float(np.linalg.norm(n))
        return nn > 1e-9 and abs(float(vh @ n)) < 0.5 * nh * nn

    def _shove(self, geom: BucketGeometry, pose: BucketPose, volume: float,
               footprint: np.ndarray, reach: float = 3.0) -> None:
        """Material the outer shell of a bucket pushed (StepReport.displaced), or that a blade
        cut moving down / along its length (`_blade_off_axis`), at rest against the face that
        pushed it, at the angle of repose (water filling as `_push_ahead`):
        ahead of the bucket along its horizontal motion (below 0.05 m/s the last faster one,
        `sweep_dir`), measured from the bucket's leading extent; all around it when it moves
        mostly vertically (horizontal part < 0.3 of the speed: pressed down). Not in front of
        the cutting edge as `_push_ahead` puts a full bucket's surplus: a loader dragged
        backwards would leave it in its own track and take it in on the next pass."""
        R, o = pose.rotation, pose.origin
        hw = geom.width / 2
        pts = np.array([o + R @ np.array([px, sy, pz]) for px, pz in geom.profile_xz
                        for sy in (-hw, hw)])
        bottom, pts = float(pts[:, 2].min()), pts[:, :2]
        c = pts.mean(0)
        v = np.asarray(pose.velocity, float)
        if float(np.linalg.norm(v)) < 0.05 and self.sweep_dir is not None:
            v = R @ self.sweep_dir
        vh = v[:2]
        nh = float(np.linalg.norm(vh))
        ext = float(np.max(np.linalg.norm(pts - c, axis=1)))
        r = reach + ext
        i0 = max(int(np.floor((c[0] - r - self.x0) / self.cell)), 0)
        i1 = min(int(np.ceil((c[0] + r - self.x0) / self.cell)) + 1, self.nx)
        j0 = max(int(np.floor((c[1] - r - self.y0) / self.cell)), 0)
        j1 = min(int(np.ceil((c[1] + r - self.y0) / self.cell)) + 1, self.ny)
        if i1 <= i0 or j1 <= j0:
            self.outside_volume += volume
            return
        X, Y = np.meshgrid(self.xs[i0:i1] - c[0], self.ys[j0:j1] - c[1], indexing="ij")
        if nh > 1e-9 and nh >= 0.3 * float(np.linalg.norm(v)):
            f = vh / nh
            lat = np.array([-f[1], f[0]])
            front = float(np.max((pts - c) @ f))
            half = float(np.max(np.abs((pts - c) @ lat)))
            s_ = X * f[0] + Y * f[1] - front
            w_ = np.maximum(np.abs(X * lat[0] + Y * lat[1]) - half, 0.0)
            dist = np.hypot(np.maximum(s_, 0.0), w_)
            ok = (dist < reach) & (s_ > -0.3) & ((s_ > 0.0) | (w_ > 0.0))
        else:  # pressed down: around the bucket
            dist = np.hypot(X, Y)
            ok = dist < r
        ok &= ~footprint[i0:i1, j0:j1]
        if not ok.any():
            self._deposit(c[0], c[1], volume, radius=hw)
            return
        self._fill_repose(i0, i1, j0, j1, dist, ok, volume,
                          footprint if bottom < self.ground_level - LANDING_DEPTH else None)

    def _fill_repose(self, i0: int, i1: int, j0: int, j1: int, dist: np.ndarray,
                     ok: np.ndarray, volume: float, tool: np.ndarray | None = None) -> None:
        """Add ``volume`` to the window as max(h, L - tan(repose) * dist) over the cells
        ``ok``, with L solved exactly (water filling on c = h + tan * dist).

        Soil does not pass through the ground into a pit: it goes only into the pit it lands in
        (the cells nearest to where it comes from) and onto the ground; from there it runs over
        the edge of another pit (`relax`). `tool`: the cells (full-grid mask) of a tool that
        moves the soil below the ground: it stays in the pit the tool is in, or goes up around it."""
        tan = np.tan(np.radians(self.material.repose_angle_deg))
        h = self.height[i0:i1, j0:j1]
        if self.diggable is not None:
            pit = h < self.ground_level - LANDING_DEPTH
            if pit.any():
                at = ok & (dist <= dist[ok].min() + self.cell) if tool is None \
                    else tool[i0:i1, j0:j1]
                to = ok & (~pit | _connected(pit, at & pit))
                ok = to if to.any() else ok
        c = np.sort((h + tan * dist)[ok])
        # smallest L with sum(max(L - c, 0)) * area = volume (c sorted ascending)
        need = volume / self.cell_area
        csum = np.cumsum(c)
        k = np.arange(1, len(c) + 1)
        # with the first k cells filled, L_k = (need + csum_k) / k is valid if L_k <= c[k]
        Lk = (need + csum) / k
        nxt = np.append(c[1:], np.inf)
        L = float(Lk[np.argmax(Lk <= nxt)])
        add = np.where(ok, np.maximum(L - (h + tan * dist), 0.0), 0.0)
        tot = add.sum()
        if tot > 0:
            self.height[i0:i1, j0:j1] += add * (need / tot)  # exact ledger despite rounding

    def _deposit_heap(self, a, b, volume: float, reach: float = 3.0) -> None:
        """Material falling from the segment a-b (world x-y, e.g. the cutting edge across the
        bucket width while dumping) lands as a heap at the angle of repose: new surface
        max(h, L - tan(repose) * dist), dist = distance from the segment, L solved for the
        exact volume (as `_push_ahead`). Repeated small spills build a ridge / cone.

        Before 2026-12-08 the spill was spread evenly over a square under the edge: a flat
        slab whose top stayed flat (relaxation only slopes its rim), drawn as a flat
        rectangle on the ground at the dump."""
        if volume <= 0:
            return
        a, b = np.asarray(a, float)[:2], np.asarray(b, float)[:2]
        lo, hi = np.minimum(a, b) - reach, np.maximum(a, b) + reach
        i0 = max(int(np.floor((lo[0] - self.x0) / self.cell)), 0)
        i1 = min(int(np.ceil((hi[0] - self.x0) / self.cell)) + 1, self.nx)
        j0 = max(int(np.floor((lo[1] - self.y0) / self.cell)), 0)
        j1 = min(int(np.ceil((hi[1] - self.y0) / self.cell)) + 1, self.ny)
        if i1 <= i0 or j1 <= j0:
            self.outside_volume += volume
            return
        X, Y = np.meshgrid(self.xs[i0:i1], self.ys[j0:j1], indexing="ij")
        d = b - a
        s = np.clip(((X - a[0]) * d[0] + (Y - a[1]) * d[1]) / max(float(d @ d), 1e-12), 0, 1)
        dist = np.hypot(X - (a[0] + s * d[0]), Y - (a[1] + s * d[1]))
        ok = dist < reach
        if not ok.any():
            self.outside_volume += volume
            return
        self._fill_repose(i0, i1, j0, j1, dist, ok, volume)

    def _reaction(self, geom: BucketGeometry, pose: BucketPose, rep: StepReport,
                  dt: float, ahead=None) -> np.ndarray:
        """Force on the tool: the resistance of `self.resistance` + the payload weight.

        ahead: what the model observed before the cut. Gravity of the payload (-V * rho * g,
        along -z) is included in the returned force only; this function returns no torque or
        point of application. The Genesis wheel loader (genesis_wl._terrain_tick) applies it at
        the mean of the profile_xz outline points (not the area centroid) and the remaining
        cutting force at the edge."""
        # cuts arrive in bursts (one grid column at a time): low-pass the depth (tau 0.1 s) so
        # the force follows the mean cutting rate, not the grid
        a = min(dt / 0.1, 1.0)
        self.depth_filtered += a * (min(rep.contact_depth, 1.5) - self.depth_filtered)
        self.surcharge_filtered += a * (rep.surcharge_height - self.surcharge_filtered)
        if self.resistance_state is None:
            self.resistance_state = self.resistance.new_state()
        parts = self.last_resistance = self.resistance.force(
            self, geom, pose, rep, ahead, self.resistance_state, dt)
        f_w = np.zeros(3)
        f_w[2] -= self.payload_volume * self.material.density * 9.81
        rep.force_cut, rep.force_passive, rep.force_weight = parts.cut, parts.passive, f_w
        return parts.cut + parts.passive + f_w

    # ---------------- relaxation ----------------
    def relax_local(self, center, half: float = 3.0, max_iter: int = 12,
                    tol: float = 0.005) -> float:
        """Relax a window around `center` until no slope exceeds repose by more than `tol` m per
        cell (or max_iter). Used every tick near the bucket so piles never grow into columns."""
        i0 = max(int((center[0] - half - self.x0) / self.cell), 0)
        i1 = min(int((center[0] + half - self.x0) / self.cell) + 1, self.nx)
        j0 = max(int((center[1] - half - self.y0) / self.cell), 0)
        j1 = min(int((center[1] + half - self.y0) / self.cell) + 1, self.ny)
        if i1 - i0 < 2 or j1 - j0 < 2:
            return 0.0
        block = None if self.blocked is None else self.blocked[i0:i1, j0:j1]
        return self.relax(iterations=max_iter, rate=0.4, window=(i0, i1, j0, j1), tol=tol,
                          blocked=block)

    def relax(self, iterations: int = 2, rate: float = 0.25, window=None,
              tol: float | None = None, blocked: np.ndarray | None = None) -> float:
        """Angle-of-repose relaxation on 4-neighbours. Mass conserving. Returns moved volume.
        References: docs/references.md [8] (thermal erosion).

        `self.relaxation`: "axis" compares the height difference along each grid axis with the
        repose slope, so a slope diagonal to the grid can stay steeper than the repose angle (up
        to a factor of sqrt(2) in its tangent); "isotropic" compares the whole gradient
        (`_iso_excess`).

        window=(i0, i1, j0, j1) restricts it to a sub-grid (flux only inside the window, so
        the ledger stays exact). tol: stop early when the largest excess is below tol.
        blocked: cells (same shape as the window) that exchange no material, e.g. the columns
        occupied by a full bucket: material cannot flow into space the bucket occupies.

        The whole-grid call (no window / tol / blocked) only computes the parts of the grid
        where material can move (`_active_windows`); the heights are the same as relaxing every
        cell (only the summation order of the returned volume differs, ~1e-16 relative).

        Firm soil (`firm`) does not flow: only the loose soil on it does. The whole-grid call also
        lets exposed firm faces steeper than `FirmSoil.angle_deg` break off: a share `rate` of
        the excess per iteration becomes loose soil in its cell. The walls of a pit in firm
        ground (`open_ground`) stand upright up to `ground_wall`."""
        tan = np.tan(np.radians(self.material.repose_angle_deg))
        max_dh = tan * self.cell
        iso = self.relaxation == "isotropic"
        # whole grid: the cells a bucket occupies while its shell shoves (`shove_blocked`, set
        # by interact) exchange no material either (since 2026-12-16; the berm it shoved out
        # slumped back under a stalled bucket and was cut again, every relax). A full bucket's
        # `blocked` is relax_local's only, as before: the pile slumping onto it is what a curl
        # heaps in (a wheel loader filled 8-19 % less with it kept here too)
        grid_blocked = None
        if window is None and blocked is None:
            grid_blocked = self.shove_blocked
            if self.other_blocked is not None:  # the other tools of a shared terrain
                grid_blocked = self.other_blocked if grid_blocked is None \
                    else grid_blocked | self.other_blocked
        floor, broken = self.base, 0.0  # floor: what the flowing soil lies on
        if self.firm is not None:
            if window is None:
                broken = self._break_firm(iterations, rate,
                                          grid_blocked if blocked is None else blocked)
            floor = self.firm
        if window is not None:
            i0, i1, j0, j1 = window
            wins = [(i0, i1, j0, j1)]
        elif tol is None and blocked is None and iterations > 0 \
                and self.height.size >= RELAX_ACTIVE_MIN_CELLS:
            wins = self._active_windows(max_dh, 2 * iterations, iso, floor)
        else:
            wins = [None]
        moved = 0.0
        for w in wins:
            bl = blocked
            if w is None:
                h, base = self.height, floor
                if grid_blocked is not None:
                    bl = grid_blocked
            else:
                i0, i1, j0, j1 = w
                h, base = self.height[i0:i1, j0:j1], floor[i0:i1, j0:j1]
                if grid_blocked is not None:
                    bl = grid_blocked[i0:i1, j0:j1]
            if iso and self.firm is not None:
                moved += _firm_relax_block(h, base, iterations, rate, max_dh, tol, bl)
            elif iso:
                moved += _iso_relax_block(h, base, iterations, rate, max_dh, tol, bl)
            else:
                moved += _relax_block(h, base, iterations, rate, max_dh, tol, bl,
                                      self._scratch)
        if moved > 0 or broken > 0:
            self.revision += 1
        return moved * self.cell_area

    def _break_firm(self, iterations: int, rate: float, blocked: np.ndarray | None) -> float:
        """Too steep exposed firm faces break off (`_firm_failure`): firm soil becomes loose soil
        in its cell. Its firm volume / cell_area."""
        s = self.firm_soil
        max_dh = np.tan(np.radians(max(s.angle_deg, self.material.repose_angle_deg))) * self.cell
        total = 0.0
        for _ in range(iterations):
            base = self.base
            if self.diggable is not None:  # the ground under a pile has its own rule, below
                base = np.where(self.diggable, np.minimum(self.firm, self.ground_level), base)
            some = False
            for ground in (False, True)[:1 if self.diggable is None else 2]:
                drop = _ground_failure(self.height, self.firm, self.base, self.diggable,
                                       self.ground_level, self.ground_wall, max_dh, rate,
                                       blocked) if ground \
                    else _firm_failure(self.height, self.firm, base, rate, max_dh, blocked)
                if drop is None:
                    continue
                some = True
                self.firm -= drop
                self.height += (s.swell - 1.0) * drop
                total += float(drop.sum())
            if not some:
                break
        return total

    def _scratch(self, key: str, shape: tuple[int, ...], dtype) -> np.ndarray:
        """Reused C-contiguous work buffer of `shape` (contents undefined), one per key. Avoids
        allocating (and page-faulting) grid-sized temporaries on every call."""
        n = int(np.prod(shape))
        buf = self._buffers.get(key)
        if buf is None or buf.size < n or buf.dtype != dtype:  # grows to the largest request
            buf = self._buffers[key] = np.empty(n, dtype)
        return buf[:n].reshape(shape)  # C-contiguous view

    def _active_windows(self, max_dh: float, steps: int,
                        iso: bool = False, floor: np.ndarray | None = None
                        ) -> list[tuple[int, int, int, int]]:
        """Disjoint windows outside which a whole-grid relax of `steps` axis sweeps (2 per
        iteration) changes nothing.

        A neighbour pair exchanges material in a sweep only if its slope exceeds the repose
        slope, or its lower-index cell is below `base` (the clamp then refills it) or NaN. A
        pair whose two cells are unchanged keeps its initial state, so in sweep t the
        exchanging pairs lie within t cells of the initially active cells A0, and nothing
        outside A0 dilated by steps - 1 cells is touched. Each window is a run of active rows by a run of active
        columns, dilated by `steps` cells; windows are split where the dilated runs do not
        overlap (two windows are then >= 2 * steps + 1 cells apart, so their regions cannot
        meet within `steps` sweeps and relaxing them one after another is the same as relaxing
        the whole grid).

        iso: a pair also reads the neighbours of its cells across the axis, which are 1 cell
        away too. Its slope across counts here as the largest difference there, not the mean:
        a mean over fewer cells (at the edge of a window, next to a blocked cell) is never
        larger, so a pair outside A0 cannot start to move because of the cut.

        floor: what the flowing soil lies on (`base`, or `firm`)."""
        h, base = self.height, self.base if floor is None else floor
        nx, ny = h.shape
        # cells below base, or NaN in height / base (a NaN cell spreads NaN into the cell above
        # it through the clamp, as in the whole-grid computation)
        act = self._scratch("act", (nx, ny), bool)
        lim = max_dh * max_dh * (1.0 - 1e-12)  # iso: rounding of the mean slope across
        kernel = _nb() if iso else None
        if kernel is not None:
            kernel.iso_active(h, base, lim, self._scratch("c0", (nx, ny), float),
                              self._scratch("c1", (nx, ny), float), act)
        else:
            np.greater_equal(h, base, out=act)
            np.logical_not(act, out=act)
        for axis in (0, 1) if kernel is None else ():
            shp = (nx - 1, ny) if axis == 0 else (nx, ny - 1)
            d = self._scratch(f"d{axis}", shp, float)
            if axis == 0:
                np.subtract(h[1:], h[:-1], out=d)  # == np.diff(h, axis=0)
            else:
                np.subtract(h[:, 1:], h[:, :-1], out=d)
            np.abs(d, out=d)
            if iso:
                continue
            # d > max_dh <=> |dh| - max_dh > 0 in IEEE arithmetic (gradual underflow)
            a = np.greater(d, max_dh, out=self._scratch(f"a{axis}", shp, bool))
            if axis == 0:
                act[:-1] |= a
                act[1:] |= a
            else:
                act[:, :-1] |= a
                act[:, 1:] |= a
        if iso and kernel is None:
            d0, d1 = self._scratch("d0", (nx - 1, ny), float), \
                self._scratch("d1", (nx, ny - 1), float)
            c0, c1 = np.zeros((nx, ny)), np.zeros((nx, ny))  # per cell; fmax: NaN is in act
            np.fmax(c0[:-1], d0, out=c0[:-1])
            np.fmax(c0[1:], d0, out=c0[1:])
            np.fmax(c1[:, :-1], d1, out=c1[:, :-1])
            np.fmax(c1[:, 1:], d1, out=c1[:, 1:])
            a = d0 * d0 + np.fmax(c1[:-1], c1[1:]) ** 2 > lim
            act[:-1] |= a
            act[1:] |= a
            a = d1 * d1 + np.fmax(c0[:, :-1], c0[:, 1:]) ** 2 > lim
            act[:, :-1] |= a
            act[:, 1:] |= a
        rows = np.flatnonzero(act.any(axis=1))
        if len(rows) == 0:
            return []
        out = []
        for r0, r1 in _runs(rows, steps, self.nx):
            cols = np.flatnonzero(act[r0:r1].any(axis=0))
            out += [(r0, r1, c0, c1) for c0, c1 in _runs(cols, steps, self.ny)]
        return out
