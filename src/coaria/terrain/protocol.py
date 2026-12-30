"""Extension points of the terrain package (docs/extending/terrain_algorithms.md, materials.md).

- `TerrainModel`: the members of `HeightfieldTerrain` that the backends, the render worker and
  the display code actually use today. A new terrain algorithm that replaces the T0 heightfield
  has to provide them with the same meaning (units: m, m^3, world frame, z up). It documents
  the existing interface; it is not a new abstraction layer, and no backend selects a terrain
  through it yet.
- `ledger_errors`: invariant checks for tests (single volume ledger, no negative volume, finite
  heights).
- `validate_material` / `register_material`: checks for a new `Material` and an in-process way to
  add it to `MATERIALS`. A material registered at run time is NOT visible to other processes
  (the async render worker is a separate interpreter and looks the name up again); permanent
  materials belong in `heightfield.MATERIALS`.

The digging force has its own extension point: `resistance.DiggingResistance`.

Pure Python + NumPy. No simulator imports.
"""
from __future__ import annotations

from collections.abc import Callable
from math import isfinite
from typing import Any, Protocol, runtime_checkable

import numpy as np

from coaria.terrain.heightfield import (
    GRAIN_SHAPES,
    MATERIALS,
    MIN_GRAIN_DIAMETER,
    BucketGeometry,
    BucketPose,
    FirmSoil,
    GrainSpec,
    Material,
    StepReport,
)
from coaria.terrain.resistance import PHI_MAX_DEG, SoilStrength

# callable(volume m^3, tool geometry, tool pose) -> volume taken by a particle layer (m^3)
Sink = Callable[[float, BucketGeometry, BucketPose], float]


@runtime_checkable
class TerrainModel(Protocol):
    """What the backends use of the terrain (as of HeightfieldTerrain, T0).

    Grid: `height[i, j]` at x = x0 + (i + 0.5) * cell, y = y0 + (j + 0.5) * cell; `base` is
    the non-erodible ground (height >= base). Ledger (bulk volume, m^3):

        total_volume = ground_volume + payload_volume + dynamic_volume + outside_volume

    `revision` increases whenever `height` changes; display / collision / sensor consumers
    redraw or resend only on a new revision. `blocked`, `depth_filtered`, `surcharge_filtered`
    and `payload_volume` are per-tool state that the fleet backend swaps in and out when several
    tools share one terrain (backends.parts.tool._ToolSlot); so are HeightfieldTerrain.sweep_dir,
    shove_hold, shove_blocked, blade_v, resistance_state and last_resistance (not part of this
    protocol).
    """

    cell: float
    nx: int
    ny: int
    x0: float
    y0: float
    xs: np.ndarray
    ys: np.ndarray
    base: np.ndarray
    height: np.ndarray
    ground_level: float  # of the flat ground, also outside the grid
    material: Material
    payload_volume: float
    dynamic_volume: float
    outside_volume: float
    revision: int
    blocked: np.ndarray | None
    depth_filtered: float
    surcharge_filtered: float
    cut_sink: Sink | None
    spill_sink: Sink | None

    # accounting
    def ground_volume(self) -> float: ...
    def total_volume(self) -> float: ...

    # queries (wheel / track support, rock landing, LiDAR-like sampling)
    def height_at(self, x: float, y: float) -> float: ...
    def heights_at(self, x: np.ndarray, y: np.ndarray) -> np.ndarray: ...
    def support_heights_at(self, x: np.ndarray, y: np.ndarray) -> np.ndarray: ...
    def support_plane(self, center: Any, fwd: Any, half_len: float, half_w: float,
                      n_len: int = 9, n_w: int = 3) -> tuple[float, float, float]: ...

    # scenario setup and material entering from outside (rocks merging back, vessel pours)
    def add_pile(self, center: Any, radius: float, height: float, top_radius: float = 0.0,
                 length: float = 0.0) -> None: ...
    def deposit(self, x: float, y: float, volume: float, radius: float = 0.25) -> None: ...

    # tool interaction (one call per physics tick per tool)
    def interact(self, geom: BucketGeometry, pose: BucketPose, dt: float,
                 spill_rate: float = 4.0) -> StepReport: ...
    def bucket_capacity(self, geom: BucketGeometry, pose: BucketPose,
                        confined: bool = True) -> float: ...
    def fill_polygon(self, geom: BucketGeometry, pose: BucketPose,
                     volume: float) -> np.ndarray: ...

    # angle-of-repose relaxation (local every tick near the tool, global at terrain_hz)
    def relax(self, iterations: int = 2, rate: float = 0.25, window: Any = None,
              tol: float | None = None, blocked: np.ndarray | None = None) -> float: ...
    def relax_local(self, center: Any, half: float = 3.0, max_iter: int = 12,
                    tol: float = 0.005) -> float: ...


def ledger_errors(terrain: TerrainModel, initial_volume: float, rel: float = 1e-9,
                  extra_volume: float = 0.0) -> list[str]:
    """Invariant violations of a terrain ledger (empty list: all hold).

    `extra_volume`: material that left the terrain ledger into another one the caller tracks
    (e.g. a truck bed `VesselLoad.volume`), so `total + extra` must equal `initial_volume`.
    Checks: conservation within `rel`, no negative bulk volume (height >= base; base <= firm <=
    height with firm soil), finite heights,
    non-negative payload / outside volume. dynamic_volume may be checked by the particle layer
    that owns it (it must equal the volume of its active particles)."""
    out = []
    t = terrain
    if not np.all(np.isfinite(t.height)):
        out.append("non-finite height")
    neg = float(np.min(t.height - t.base)) if t.height.size else 0.0
    if neg < -1e-12:
        out.append(f"negative volume: height below base by {-neg:.3e} m")
    firm = getattr(t, "firm", None)  # top of the firm soil, optional
    if firm is not None and firm.size:
        if float(np.min(firm - t.base)) < -1e-12:
            out.append("firm soil below base")
        if (over := float(np.max(firm - t.height))) > 1e-12:
            out.append(f"firm soil above the surface by {over:.3e} m")
    if t.payload_volume < -1e-12:
        out.append(f"negative payload_volume {t.payload_volume:.3e}")
    if t.outside_volume < -1e-12:
        out.append(f"negative outside_volume {t.outside_volume:.3e}")
    if t.dynamic_volume < -1e-9:
        out.append(f"negative dynamic_volume {t.dynamic_volume:.3e}")
    total = t.total_volume() + extra_volume
    scale = max(abs(initial_volume), 1e-12)
    if abs(total - initial_volume) > rel * scale:
        out.append(f"volume not conserved: {total:.9g} vs {initial_volume:.9g} m^3 "
                   f"(rel {abs(total - initial_volume) / scale:.2e} > {rel:.0e})")
    return out


def validate_material(m: Material) -> None:
    """Raise ValueError for parameters the T0 code cannot use (ranges, not calibration)."""
    if not m.name or not isinstance(m.name, str):
        raise ValueError("material name must be a non-empty string")
    nums = {"density": m.density, "repose_angle_deg": m.repose_angle_deg,
            "cut_resistance": m.cut_resistance, "fill_resistance": m.fill_resistance,
            "porosity": m.porosity}
    for k, v in nums.items():
        if not isinstance(v, (int, float)) or not isfinite(v):
            raise ValueError(f"{m.name}: {k} must be a finite number")
    if m.density <= 0:
        raise ValueError(f"{m.name}: density must be > 0 kg/m^3")
    # relaxation uses tan(repose); 90 deg would never relax, 0 deg would flatten everything
    if not 0.0 < m.repose_angle_deg < 80.0:
        raise ValueError(f"{m.name}: repose_angle_deg must be in (0, 80)")
    if m.cut_resistance < 0 or m.fill_resistance < 0:
        raise ValueError(f"{m.name}: resistances must be >= 0")
    if not 0.0 <= m.porosity < 1.0:
        raise ValueError(f"{m.name}: porosity must be in [0, 1)")
    if len(m.color) != 3 or not all(0.0 <= c <= 1.0 for c in m.color):
        raise ValueError(f"{m.name}: color must be 3 values in [0, 1]")
    if m.display_stone_diameter is not None:
        d0, d1 = m.display_stone_diameter
        if not 0.0 < d0 <= d1:
            raise ValueError(f"{m.name}: display_stone_diameter must be (min, max) with 0 < min <= max")
    if m.grain is not None:
        validate_grain(m.name, m.grain)
    if m.strength is not None:
        validate_strength(m.name, m.strength)
    if m.firm is not None and not isinstance(m.firm, FirmSoil):
        raise TypeError(f"{m.name}: firm must be a FirmSoil")


def validate_grain(name: str, g: GrainSpec) -> None:
    """Raise ValueError for a rigid-grain spec the pool cannot use."""
    if not isinstance(g, GrainSpec):
        raise TypeError(f"{name}: grain must be a GrainSpec")
    try:
        d0, d1 = (float(v) for v in g.diameter)
    except (TypeError, ValueError):
        raise ValueError(f"{name}: grain diameter must be (min, max)") from None
    if not (isfinite(d0) and isfinite(d1) and 0.0 < d0 <= d1):
        raise ValueError(f"{name}: grain diameter must be (min, max) with 0 < min <= max")
    if d0 < MIN_GRAIN_DIAMETER:
        raise ValueError(f"{name}: grain diameter below {MIN_GRAIN_DIAMETER} m risks tunnelling "
                         "through the 5 cm bucket plates")
    if not (isinstance(g.porosity, (int, float)) and 0.0 <= g.porosity < 1.0):
        raise ValueError(f"{name}: grain porosity must be in [0, 1)")
    if not (isinstance(g.friction, (int, float)) and isfinite(g.friction) and g.friction > 0):
        raise ValueError(f"{name}: grain friction must be > 0")
    if g.shape not in GRAIN_SHAPES:
        raise ValueError(f"{name}: grain shape must be one of {GRAIN_SHAPES}")
    if g.rho is not None and not (isinstance(g.rho, (int, float)) and isfinite(g.rho)
                                  and g.rho > 0):
        raise ValueError(f"{name}: grain rho must be > 0 kg/m^3 or None")
    f = g.legacy_shape_factor
    if f is not None and not (isinstance(f, (int, float)) and 0.0 < f <= 1.0):
        raise ValueError(f"{name}: grain legacy_shape_factor must be in (0, 1] or None")
    for key in ("cohesion", "viscous_damping"):
        v = getattr(g, key)
        if not (isinstance(v, (int, float)) and isfinite(v) and v >= 0):
            raise ValueError(f"{name}: grain {key} must be >= 0")
    r = g.cohesion_range
    if not (isinstance(r, (int, float)) and isfinite(r) and 0 < r <= g.diameter[0]):
        raise ValueError(f"{name}: grain cohesion_range must be in (0, min diameter] m")


def validate_strength(name: str, s: SoilStrength) -> None:
    """Raise ValueError for a shear strength the wedge resistance and the bed flow cannot use."""
    if not isinstance(s, SoilStrength):
        raise TypeError(f"{name}: strength must be a SoilStrength")
    for key in ("friction_deg", "tool_friction_deg", "cohesion", "adhesion", "edge_factor"):
        v = getattr(s, key)
        if not (isinstance(v, (int, float)) and isfinite(v) and v >= 0):
            raise ValueError(f"{name}: strength {key} must be a finite number >= 0")
    if s.friction_deg > PHI_MAX_DEG:
        raise ValueError(f"{name}: strength friction_deg must be <= {PHI_MAX_DEG:g}")
    if s.tool_friction_deg > s.friction_deg:
        raise ValueError(f"{name}: strength tool_friction_deg must be <= friction_deg")
    if s.adhesion > s.cohesion:
        raise ValueError(f"{name}: strength adhesion must be <= cohesion")


def register_material(m: Material, *, replace: bool = False) -> Material:
    """Validate `m` and add it to `MATERIALS` under `m.name` (this process only).

    Backends look materials up by name (`MATERIALS[cfg.material]`), so a registered material
    can be used by in-process runs (headless, render_mode="sync"). The async render worker
    (separate interpreter) does not see it. Existing names are refused unless `replace`."""
    validate_material(m)
    if m.name in MATERIALS and not replace:
        raise ValueError(f"material {m.name!r} already registered")
    MATERIALS[m.name] = m
    return m


__all__ = ["Sink", "TerrainModel", "ledger_errors", "register_material", "validate_grain",
           "validate_material", "validate_strength"]
