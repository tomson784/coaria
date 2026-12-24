"""Per-machine choice of what is simulated as particles (EXPERIMENTAL).

A `GranularProfile` says, for each machine of a simulation (single machine or several in one
scene), how its tool material and its bed are handled. The heightfield (T0) stays the ground
everywhere; particles are a local, opt-in layer:

- tool (bucket of a wheel loader / excavator, dozer blade):
    "t0":     T0 only (default);
    "region": the whole particle region becomes particles while the tool works in it and goes
              back to T0 at once (the first experimental version);
    "cut":    hybrid. T0 keeps the in-situ material; only what the tool cuts becomes particles,
              placed in the tool (`spawn` "bucket") or where it was cut (`spawn` "cut");
              particles that reach the T0 surface go back into it one by one; the tool's
              particles become the T0 payload when it leaves the particle domain.
              Dozer blade (carries nothing, 2026-12-09): the material in front of the blade
              (above its cutting edge, in the band it pushes) becomes particles in place, the
              particles it pushes stay particles, and those it leaves behind go back to T0
              (`coaria.terrain.granular_lifecycle.BladeFeeder`; `spawn` is not used).
- bed (dump truck):
    "t0":     the load stays the heightfield vessel load (`VesselLoad`), also during the dump
              (default; particles that fall into a bed become part of its load);
    "unload": the load becomes particles while the bed is tipped (dump only).

Lookup for a machine: its instance name, then its kind, then "default", then T0.

File format (JSON, or YAML when PyYAML is installed):

    solver: mpm            # t0 | mpm | pbd (pbd: wheel loader only, not soil)
    psize: 0.05            # m; on the 0.1 m terrain grid: 0.1 / m, or 0.2, 0.3 (coarse)
    grid_density: 10       # MPM cells per m; omitted: 10 (psize <= 0.1), coarse 0.5 / psize
                           # (2.5 at 0.2); coarse: psize * grid_density <= 1
    budget: 32768          # particles preallocated (0: the backend's default; coarse psize:
                           # `particle_budget_for(psize)` keeps the volume of 32768 x 0.05^3)
    machines:
      wheel_loader: {tool: cut, spawn: bucket}
      excavator:    {tool: cut}
      dozer:        {tool: t0}
      dump_truck:   {bed: t0}

Helpers for coarse particles (psize 0.2 / 0.3 m): `grid_density_for`, `particle_budget_for`,
`hold_tol`, `check_grid_density`. For psize <= the 0.1 m cell they give the values used so far
(10, 32768, psize, no check).

Pure Python (no simulator, no third-party import at module load).
"""
from __future__ import annotations

import json
import math
import warnings
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from coaria.core.naming import KIND_LEGACY, warn_renamed

SOLVERS = ("t0", "mpm", "pbd")
TOOL_MODES = ("t0", "region", "cut")
BED_MODES = ("t0", "unload")
SPAWNS = ("bucket", "cut")
# kinds as the backends name them. "carrier" is the old name of "dump_truck" (contract 0.4.0):
# still accepted, with a DeprecationWarning (`KIND_LEGACY`).
KINDS = ("wheel_loader", "excavator", "dozer", "dump_truck")
KIND_ALIASES = {"carrier": "dump_truck", "truck": "dump_truck", "backhoe": "excavator",
                "loader": "wheel_loader"}
TOOL_MODES_OF = {"wheel_loader": ("t0", "region", "cut"), "excavator": ("t0", "region", "cut"),
                 "dozer": ("t0", "region", "cut"), "dump_truck": ("t0",)}


@dataclass(frozen=True, slots=True)
class MachineGranular:
    """How one machine's material is simulated."""
    tool: str = "t0"
    spawn: str = "bucket"
    bed: str = "t0"

    def validate(self, kind: str | None = None, where: str = "") -> None:
        at = f" ({where})" if where else ""
        if self.tool not in TOOL_MODES:
            raise ValueError(f"tool must be one of {TOOL_MODES}, got {self.tool!r}{at}")
        if self.spawn not in SPAWNS:
            raise ValueError(f"spawn must be one of {SPAWNS}, got {self.spawn!r}{at}")
        if self.bed not in BED_MODES:
            raise ValueError(f"bed must be one of {BED_MODES}, got {self.bed!r}{at}")
        if kind is not None:
            k = canonical_kind(kind)
            if self.tool not in TOOL_MODES_OF[k]:
                raise ValueError(f"tool {self.tool!r} is not available for a {k} (available: "
                                 f"{TOOL_MODES_OF[k]}){at}")
            if self.bed != "t0" and k != "dump_truck":
                raise ValueError(f"bed {self.bed!r} applies to dump trucks only, not a {k}{at}")

    @property
    def particles(self) -> bool:
        return self.tool != "t0" or self.bed != "t0"


T0 = MachineGranular()


TERRAIN_CELL = 0.1  # m, the T0 heightfield cell of the backends (wheel loader, site, fleet)
FINE_GRID_DENSITY = 10.0  # MPM cells per m used for psize <= cell (the value used so far)
FINE_BUDGET = 32768  # particles preallocated for psize <= cell (the value used so far)


def is_coarse(psize: float, cell: float = TERRAIN_CELL) -> bool:
    """psize larger than the terrain cell (0.2 / 0.3 m on the 0.1 m grid). Only coarse sizes
    get the auto rules below; psize <= cell keeps the values used so far."""
    return psize > cell * (1 + 1e-9)


def grid_density_for(psize: float, cell: float = TERRAIN_CELL) -> float:
    """Default MPM grid density (cells per m) for a particle size: `FINE_GRID_DENSITY` (10) for
    psize <= cell (unchanged); coarse: 0.5 / psize, an MPM cell two particles wide (2.5 at 0.2,
    1.67 at 0.3). Rounded to 1e-9."""
    if not psize > 0:
        raise ValueError("psize must be > 0")
    return round(0.5 / psize, 9) if is_coarse(psize, cell) else FINE_GRID_DENSITY


def particle_budget_for(psize: float, ref_count: int = FINE_BUDGET, ref_psize: float = 0.05,
                        cell: float = TERRAIN_CELL) -> int:
    """Default particle budget: `ref_count` for psize <= cell (unchanged); coarse: the same bulk
    volume as `ref_count` particles of `ref_psize`, ceil(ref_count (ref_psize / psize)^3)
    (512 at 0.2, 152 at 0.3)."""
    if not (psize > 0 and ref_psize > 0) or ref_count < 0:
        raise ValueError("psize, ref_psize must be > 0 and ref_count >= 0")
    if not is_coarse(psize, cell):
        return int(ref_count)
    return math.ceil(ref_count * (ref_psize / psize) ** 3 - 1e-9)


def hold_tol(psize: float, cell: float = TERRAIN_CELL) -> float:
    """Tolerance (m) for the backends' hold / in-bucket tests: psize for psize <= cell
    (unchanged); coarse: min(psize, 0.05), so a coarse particle is not counted as held 0.2-0.3 m
    outside the bucket."""
    if not psize > 0:
        raise ValueError("psize must be > 0")
    return min(float(psize), 0.05) if is_coarse(psize, cell) else float(psize)


def check_grid_density(psize: float, grid_density: float, cell: float = TERRAIN_CELL) -> None:
    """Coarse psize only: psize * grid_density <= 1 (an MPM cell not smaller than a particle).
    psize <= cell is not checked (unchanged)."""
    if is_coarse(psize, cell) and psize * grid_density > 1.0 + 1e-9:
        raise ValueError(f"psize {psize} x grid_density {grid_density} = "
                         f"{psize * grid_density:.3g} > 1: the MPM cell (1 / grid_density = "
                         f"{1.0 / grid_density:.3g} m) must not be smaller than a particle; "
                         f"lower the grid density (default 0.5 / psize = "
                         f"{grid_density_for(psize, cell):.4g})")


def canonical_kind(kind: str) -> str:
    if kind in KIND_LEGACY:
        warn_renamed(kind, KIND_LEGACY[kind], "machine kind")
    k = KIND_ALIASES.get(kind, kind)
    if k not in KINDS:
        raise ValueError(f"unknown machine kind {kind!r} (known: {KINDS + tuple(KIND_ALIASES)})")
    return k


@dataclass(frozen=True)
class GranularProfile:
    """Solver settings and the per-machine choices (see the module doc). grid_density None:
    `grid_density_for(psize)`, resolved at construction (the field then holds the number)."""
    solver: str = "t0"
    psize: float = 0.05
    grid_density: float | None = None
    budget: int = 0
    machines: dict[str, MachineGranular] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.solver not in SOLVERS:
            raise ValueError(f"solver must be one of {SOLVERS}, got {self.solver!r}")
        if not self.psize > 0:
            raise ValueError("psize must be > 0")
        if self.grid_density is None:
            object.__setattr__(self, "grid_density", grid_density_for(self.psize))
        if not self.grid_density > 0:
            raise ValueError("grid_density must be > 0")
        check_grid_density(self.psize, self.grid_density)
        if self.budget < 0:
            raise ValueError("budget must be >= 0")
        for key, m in self.machines.items():
            if key in KIND_LEGACY:
                if KIND_LEGACY[key] in self.machines:
                    raise ValueError(f"machines: both '{KIND_LEGACY[key]}' and '{key}' given")
                warn_renamed(f"machines.{key}", f"machines.{KIND_LEGACY[key]}", "granular profile")
            kind = KIND_ALIASES.get(key, key)
            m.validate(kind if kind in KINDS else None, where=f"machines.{key}")
        if self.solver == "t0" and any(m.particles for m in self.machines.values()):
            raise ValueError("solver 't0' with a machine that uses particles: set solver: mpm")

    def for_machine(self, name: str, kind: str) -> MachineGranular:
        """The entry of `name`, else of its kind (or an alias of it), else "default", else T0;
        validated for `kind`."""
        k = canonical_kind(kind)
        m = self.machines.get(name)
        if m is None:
            m = self.machines.get(k)
        if m is None:
            m = next((v for a, v in self.machines.items() if KIND_ALIASES.get(a) == k), None)
        if m is None:
            m = self.machines.get("default", T0)
        m.validate(k, where=name)
        return m

    @staticmethod
    def from_dict(d: dict[str, Any]) -> GranularProfile:
        known = {"solver", "psize", "grid_density", "budget", "machines"}
        extra = set(d) - known
        if extra:
            raise ValueError(f"unknown granular profile keys {sorted(extra)} (known: "
                             f"{sorted(known)})")
        machines = {}
        for key, v in (d.get("machines") or {}).items():
            v = v or {}
            bad = set(v) - {"tool", "spawn", "bed"}
            if bad:
                raise ValueError(f"machines.{key}: unknown keys {sorted(bad)}")
            machines[str(key)] = MachineGranular(**{k: str(x) for k, x in v.items()})
        gd = d.get("grid_density")
        return GranularProfile(solver=str(d.get("solver", "t0")),
                               psize=float(d.get("psize", 0.05)),
                               grid_density=None if gd is None else float(gd),
                               budget=int(d.get("budget", 0)), machines=machines)

    def to_dict(self) -> dict[str, Any]:
        return {"solver": self.solver, "psize": self.psize, "grid_density": self.grid_density,
                "budget": self.budget,
                "machines": {k: {"tool": m.tool, "spawn": m.spawn, "bed": m.bed}
                             for k, m in self.machines.items()}}


def mpm_substeps(dt: float, grid_density: float, requested: int) -> int:
    """Substeps per control step so that the MPM substep dt stays within the stability bound
    Genesis 1.5.0 warns about (`suggested_dt = 2e-2 * dx`, dx = 1 / grid_density;
    `MPMSolver` source). Never fewer than `requested`."""
    if dt <= 0 or grid_density <= 0 or requested < 1:
        raise ValueError("dt, grid_density must be > 0 and requested >= 1")
    need = math.ceil(dt / (2e-2 / grid_density) - 1e-9)
    return max(int(requested), int(need))


class SubstepsRaisedWarning(UserWarning):
    """The requested MPM substeps were below the grid's stability bound and were raised."""


_RAISED_WARNED: set[tuple] = set()


def resolve_mpm_substeps(dt: float, grid_density: float, requested: int,
                         where: str = "") -> int:
    """`mpm_substeps`, but not silently (user decision 2-c, 2026-12-09): when the requested
    value is below the stability bound of the grid, the raise is kept and a
    `SubstepsRaisedWarning` names both values, once per process for each distinct
    (where, requested, used, grid density, dt). Callers record both values in their report
    (`mpm_substeps_requested` / `mpm_substeps_used`)."""
    used = mpm_substeps(dt, grid_density, requested)
    if used != int(requested):
        key = (where, int(requested), used, float(grid_density), float(dt))
        if key not in _RAISED_WARNED:
            _RAISED_WARNED.add(key)
            warnings.warn(
                f"{where + ': ' if where else ''}MPM substeps raised from the requested "
                f"{int(requested)} to {used} (stability bound of grid density "
                f"{grid_density:g} at dt {dt:g} s: substep dt <= {2e-2 / grid_density:g} s); "
                "report.json records mpm_substeps_requested / mpm_substeps_used",
                SubstepsRaisedWarning, stacklevel=2)
    return used


def load_profile(path: str | Path) -> GranularProfile:
    """Read a profile file: .json, or .yaml / .yml (needs PyYAML)."""
    p = Path(path)
    text = p.read_text(encoding="utf-8")
    if p.suffix.lower() in (".yaml", ".yml"):
        try:
            import yaml
        except ImportError as e:  # optional dependency (pip install pyyaml)
            raise ImportError("reading a YAML granular profile needs PyYAML; use JSON or "
                              "install pyyaml") from e
        data = yaml.safe_load(text) or {}
    else:
        data = json.loads(text)
    if not isinstance(data, dict):
        raise TypeError(f"{p}: a granular profile must be a mapping")
    return GranularProfile.from_dict(data)


__all__ = ["BED_MODES", "FINE_BUDGET", "FINE_GRID_DENSITY", "KINDS", "SOLVERS", "SPAWNS", "T0",
           "TERRAIN_CELL", "TOOL_MODES", "GranularProfile", "MachineGranular",
           "SubstepsRaisedWarning", "canonical_kind", "check_grid_density", "grid_density_for",
           "hold_tol", "is_coarse", "load_profile", "mpm_substeps", "particle_budget_for",
           "resolve_mpm_substeps"]
