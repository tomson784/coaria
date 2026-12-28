"""Genesis particle "entity versions" for the wheel-loader backend (EXPERIMENTAL).

- `GenesisParticlePatch`: one Genesis particle entity (MPM.Sand or PBD.Liquid) with a
  particle budget preallocated at build time (`gs.morphs.Nowhere`) inside a fixed local domain.
  It is activated from the T0 columns of the patch region and released back into T0
  (`coaria.terrain.granular`), so the scene is never rebuilt at run time and the T0 ledger stays
  exact: active particles count psize^3 each in `terrain.dynamic_volume`.

What each version represents (not calibrated against any real material):
  mpm: Drucker-Prager sand (local soil around the dig); needs the GPU backend and CPIC.
  pbd: position-based liquid (mud / slurry look and behaviour); NOT soil.

Genesis 1.5.0 behaviour this module relies on (checked in its source, docs/genesis_vs_original.md):
- `set_particles_pos` / `set_particles_vel` / `set_particles_active` are on the common
  ParticleSolver, so MPM and PBD share them; a `Nowhere` entity starts inactive.
- `get_mass()` counts parked particles too: the ledger counts the particles this module
  activated, never the solver mass.
- PBD.Liquid uses `rho` as the mass of one particle (pbd_entity.py: mass=material.rho), so
  rho * psize^3 is passed to get the bulk density.
- Per-link coupling (`coup_links`) exists only for the IPC coupler: with the default coupler
  every link of the URDF couples with the particles (wheels included).
- Under CPIC each MPM particle keeps, per rigid geom, the normal of the side it last saw
  (`MPMState.particles_cpic.rigid_normal`), updated only while it stays on that side, and
  `set_particles_pos` does not reset it (only F, C, Jp). A reused slot therefore carries the
  normal of its former particle: placed far away on the "wrong" side of a geom, the particle
  collides with that geom from any distance (g2p, influence 1) and pushes its link at a long
  lever arm. Every activation here zeroes the normals of the slots it fills
  (`reset_cpic_normals`), as for a never-used slot (the fleet proxy drift with two particle
  tools, found 2026-12-09).
- The ray tracer (`genesis/vis/raytracer.py`, `update_scene`) draws only the meshes a
  solver poses (`StaticMeshBatch`) and the dynamic meshes (`DynamicMesh`: skinned or
  reconstructed surfaces). It has no path for the `Points` shape an entity drawn with
  `vis_mode="particle"` takes in the scene as it looks (`particle_solver.py`: a set
  `surface.vis_mode` pins the particles), and fails on it (`'Points' object has no attribute
  'verts'`). With `vis_mode` unset, an amorphous entity (MPM.Sand, a `Nowhere` morph) is drawn
  as the surface reconstructed from its particles each frame, which the ray tracer draws. So
  under the ray tracer the particles are drawn as that surface (`vis_for_renderer`).

Genesis is imported lazily (inside the methods), so importing this module needs no simulator.
"""
from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from coaria.terrain.granular import (
    PARTICLE_KINDS,
    GranularPatchSpec,
    Release,
    columns_to_particles,
    particles_to_columns,
    settle_mask,
    surface_proxy,
)

GPU_ONLY = ("mpm",)
GRANULAR_VIS = ("particle", "levelset")
# How the ray tracer draws the particles: the surface reconstructed from them (levelset: the
# union of their spheres, marching cubes on the host; splashsurf leaks memory from one
# reconstruction to the next, genesis-world#2173 in Genesis 1.5.0 particle.py).
RAYTRACE_GRANULAR_VIS = "levelset"


def vis_for_renderer(vis: str, renderer: str) -> str:
    """The drawing of the particles a renderer can show: `vis` itself for the rasterizer;
    under the ray tracer, which has no path for particles drawn as spheres in Genesis 1.5.0
    (module docstring), `RAYTRACE_GRANULAR_VIS` (the reconstructed surface) whatever was asked."""
    if vis not in GRANULAR_VIS:
        raise ValueError(f"granular_vis must be one of {GRANULAR_VIS}, got {vis!r}")
    return RAYTRACE_GRANULAR_VIS if renderer == "raytracer" else vis


def srgb_to_linear(rgb) -> tuple[float, ...]:
    """sRGB colour (0..1) -> linear. LuisaRender reads a `ColorTexture` as linear, while the
    COARIA colours are sRGB (`RayTraceMirror` decodes its palette with encoding "srgb")."""
    c = np.clip(np.asarray(rgb, np.float64), 0.0, 1.0)
    lin = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    return tuple(float(v) for v in lin)


def particle_surface(color, opts: GranularOptions):
    """Genesis surface of the particle entity. Rasterizer: `Default` in the colour (spheres with
    vis "particle", the reconstructed surface with "levelset"). Ray tracer: no `vis_mode` (the
    reconstructed surface, module docstring), `Plastic` with the roughness and the linearized
    colour of the terrain `RayTraceMirror` draws, so the particles match the T0 ground."""
    import genesis as gs

    from coaria.backends.raytrace_mirror import ROUGHNESS
    col = tuple(float(c) for c in color)
    if opts.renderer == "raytracer":
        return gs.surfaces.Plastic(color=srgb_to_linear(col), roughness=ROUGHNESS)
    if opts.vis == "particle":
        return gs.surfaces.Default(color=col, vis_mode="particle")
    return gs.surfaces.Default(color=col)


def granular_vis_note(requested: str, used: str) -> str | None:
    """Message when the drawing of the particles differs from the one asked (None otherwise)."""
    if requested == used:
        return None
    return (f"granular_vis {requested!r} -> {used!r}: the Genesis 1.5.0 ray tracer draws no "
            f"particles as spheres, it draws the surface reconstructed from them "
            f"")


@dataclass(frozen=True)
class GranularOptions:
    kind: str = "t0"
    grid_density: float = 10.0  # MPM grid cells per m
    vis: str = "particle"  # "particle" (spheres) | "levelset" (reconstructed surface)
    vis_requested: str = ""  # the vis asked for when the renderer changed it ("" = vis)
    renderer: str = "rasterizer"  # the scene's renderer ("raytracer": surface for LuisaRender)
    cpic: bool = True  # MPM: required for the hollow bucket to hold material (probe)
    margin: float = 1.5  # m, particle domain beyond the region in x / y (bucket body room)
    # rigid-rigid collision of the whole scene (RigidOptions.enable_collision). The site
    # machines' particle mode turns it off: their tool proxies are driven kinematically and
    # must not collide with the ground plane; particle coupling still works.
    # The wheel loader keeps it on (wheels on the ground).
    rigid_collision: bool = True


MIN_TOOL_PARTICLES = 3  # particles across the bucket width a particle tool needs at least


def resolve_grid_density(psize: float, grid_density: float | None) -> float:
    """MPM grid density for a backend: 0 / None = auto (`grid_density_for(psize)`: 10 for psize
    <= the 0.1 m cell, as so far; coarse 0.5 / psize, 2.5 at 0.2); an explicit value is kept.
    Coarse psize only: psize * grid_density must be <= 1 (`check_grid_density`)."""
    from coaria.terrain.granular_profile import check_grid_density, grid_density_for
    gd = grid_density_for(psize) if not grid_density else float(grid_density)
    if not gd > 0:
        raise ValueError(f"granular grid_density must be > 0 (0 = auto), got {grid_density}")
    check_grid_density(psize, gd)
    return gd


def resolve_budget(psize: float, budget: int, ref_count: int = 32768) -> int:
    """Particle budget for a backend: 0 = auto (`particle_budget_for`: `ref_count` for psize <=
    the 0.1 m cell, as so far; coarse: the same bulk volume as `ref_count` particles of 0.05 m);
    an explicit budget is kept."""
    from coaria.terrain.granular_profile import particle_budget_for
    if budget < 0:
        raise ValueError(f"particle budget must be >= 0 (0 = auto), got {budget}")
    return int(budget) if budget else particle_budget_for(psize, ref_count)


def check_tool_width(machine: str, width: float, psize: float, key: str = "") -> None:
    """A tool whose material becomes particles must be at least `MIN_TOOL_PARTICLES` particles
    wide, or the bucket cannot hold a particle lattice (cad_backhoe: 0.36 m at psize 0.2).
    Raises (no silent fallback to T0). key: the machine's entry in the granular profile."""
    if width < MIN_TOOL_PARTICLES * psize - 1e-9:
        raise ValueError(
            f"{machine}: bucket width {width:.2f} m is narrower than {MIN_TOOL_PARTICLES} "
            f"particles of psize {psize} m ({MIN_TOOL_PARTICLES * psize:.2f} m), it cannot hold "
            f"particles; set this machine's tool to t0 in the granular profile "
            f"(machines: {{{key or machine}: {{tool: t0}}}}, or --granular t0) or use a smaller "
            f"psize")


def particle_domain(spec: GranularPatchSpec, opts: GranularOptions) -> tuple[tuple, tuple]:
    """Solver bounds (lower, upper). MPM shrinks its grid by a safety padding of about 3 cells,
    so the bounds are widened by that much. Genesis 1.5.0 confines the particles to
    bounds +- 3 / grid_density (`ParticleSolver.boundary_lower/upper`), so the usable box is
    region (+ margin) +- 0.02 m at any grid density; only the grid beyond it grows (1.22 m
    below z_lo at grid density 2.5, cells there are empty)."""
    x0, y0, x1, y1 = spec.region
    pad = 3.0 / opts.grid_density + 0.02 if opts.kind == "mpm" else 0.05
    m = opts.margin
    return ((x0 - m - pad, y0 - m - pad, spec.z_lo - pad),
            (x1 + m + pad, y1 + m + pad, spec.z_hi + pad))


def solver_scene_kwargs(spec: GranularPatchSpec, opts: GranularOptions) -> dict:
    """Keyword arguments for gs.Scene that configure the particle solver of the patch (and
    `rigid_options=RigidOptions(enable_collision=False)` when `opts.rigid_collision` is False;
    a caller that sets its own rigid options keeps rigid_collision=True)."""
    import genesis as gs
    if opts.kind not in PARTICLE_KINDS:
        return {}
    lo, hi = particle_domain(spec, opts)
    recon = "levelset" if opts.vis == "levelset" else "splashsurf"
    out: dict = {}
    if not opts.rigid_collision:
        out["rigid_options"] = gs.options.RigidOptions(enable_collision=False)
    if opts.kind == "mpm":
        out["mpm_options"] = gs.options.MPMOptions(
            lower_bound=lo, upper_bound=hi, grid_density=opts.grid_density,
            particle_size=spec.psize, enable_CPIC=opts.cpic,
            vis=gs.options.ParticleVisOptions(recon_backend=recon))
        return out
    out["pbd_options"] = gs.options.PBDOptions(
        lower_bound=lo, upper_bound=hi, particle_size=spec.psize,
        vis=gs.options.PBDVisOptions(recon_backend=recon))
    return out


def drawing_options(spec: GranularPatchSpec, opts: GranularOptions) -> dict:
    """Keyword arguments for a `gs.Scene` that only draws the particles of `spec` and is never
    stepped: a coarse grid without couplings, whose particles have the same bounds."""
    import genesis as gs
    kw = solver_scene_kwargs(spec, opts)
    kw.pop("rigid_options", None)
    if opts.kind == "mpm":
        o, coarse = kw["mpm_options"], 1.0  # grid cells per m
        # Genesis keeps the particles 3 grid cells within the solver bounds
        pad = 3.0 / coarse - 3.0 / opts.grid_density
        kw["mpm_options"] = gs.options.MPMOptions(
            lower_bound=tuple(np.asarray(o.lower_bound) - pad),
            upper_bound=tuple(np.asarray(o.upper_bound) + pad), grid_density=coarse,
            particle_size=spec.psize, enable_CPIC=False, vis=o.vis)
    return kw


def in_domain(pos: np.ndarray, spec: GranularPatchSpec, opts: GranularOptions) -> np.ndarray:
    """Rows of (N, 3) world positions strictly inside the solver bounds (NumPy). Coarse MPM
    particles (psize > the 0.1 m cell): inside the usable box, the bounds shrunk by the
    3 / grid_density padding Genesis confines the particles to (`particle_domain`; 1.2 m at
    grid density 2.5). psize <= cell: the padded bounds as before (the gap there is 0.32 m)."""
    from coaria.terrain.granular_profile import is_coarse
    lo, hi = particle_domain(spec, opts)
    if opts.kind == "mpm" and is_coarse(spec.psize):
        pad = 3.0 / opts.grid_density
        lo, hi = tuple(v + pad for v in lo), tuple(v - pad for v in hi)
    p = np.asarray(pos, np.float64).reshape(-1, 3)
    return np.isfinite(p).all(axis=1) & (p > np.asarray(lo)).all(axis=1) \
        & (p < np.asarray(hi)).all(axis=1)


def reset_cpic_normals(entity, idx) -> bool:
    """Zero the CPIC rigid normals (Genesis 1.5.0 `MPMState.particles_cpic.rigid_normal`, layout
    (particles, geoms, envs, 3)) of the particles `idx` (indices local to `entity`, a
    torch / NumPy integer array) in every env, so the next substep takes their normals from where
    they are now, like slots that were never used. Returns False (nothing to reset) when the
    solver keeps no normals (CPIC off or no rigid solver)."""
    import genesis as gs
    import torch
    from genesis.utils.misc import qd_from_torch, qd_to_torch
    solver = entity.solver
    cpic = getattr(getattr(solver, "mpm_state", None), "particles_cpic", None)
    rn = getattr(cpic, "rigid_normal", None)
    cfg = getattr(solver, "mpm_config", None)  # is_cpic: CPIC on and a rigid solver active
    if rn is None or not getattr(cfg, "is_cpic", False):
        return False
    gidx = torch.as_tensor(np.asarray(idx) if not torch.is_tensor(idx) else idx,
                           dtype=torch.long, device=gs.device) + int(entity.particle_start)
    zerocopy = bool(gs.use_zerocopy)
    # zero-copy: a handle on the memory; otherwise a copy, None if neither fresh nor refreshable
    arr = qd_to_torch(rn, copy=not zerocopy)
    if arr is None:
        raise RuntimeError("CPIC normals could not be read (stale array, see qd_to_torch)")
    if arr.shape[0] != solver.n_particles:  # layout guard; real layout only exercised on GPU
        raise RuntimeError(f"unexpected CPIC normal layout {tuple(arr.shape)}")
    arr[gidx] = 0.0
    if not zerocopy:
        qd_from_torch(rn, arr)  # Genesis's own writer, native layout
    # a write through a view or a host copy launches no tracked kernel: record it (cf. _write_data)
    solver.changelog.add(rn)
    return True


class GenesisParticlePatch:
    """Particle patch on one Genesis ParticleEntity (MPM / PBD). Create before
    `scene.build()` (adds the entity), call `post_build()` after it."""

    def __init__(self, scene, spec: GranularPatchSpec, opts: GranularOptions, material) -> None:
        import genesis as gs
        if spec.kind not in PARTICLE_KINDS or spec.kind != opts.kind:
            raise ValueError(f"particle patch kind mismatch: {spec.kind} / {opts.kind}")
        self.spec = spec
        self.opts = opts
        self.scene = scene
        d = float(material.density)
        if spec.kind == "mpm":
            mat = gs.materials.MPM.Sand(rho=d, friction_angle=float(material.repose_angle_deg),
                                        sampler="regular")
        else:
            # Genesis 1.5.0: PBD.Liquid particle mass = rho (pbd_entity.py), pass rho * V_particle
            mat = gs.materials.PBD.Liquid(rho=d * spec.psize ** 3, sampler="regular")
        surf = particle_surface(material.color, opts)
        self.entity = scene.add_entity(gs.morphs.Nowhere(n_particles=spec.budget),
                                       material=mat, surface=surf)
        self.state = "idle"
        self.surface_revision = 0
        self.n_active = 0
        self._surface: np.ndarray | None = None
        self._pos: np.ndarray | None = None  # last read active positions (CPU copy)
        self.in_bucket_volume = 0.0
        self.nonfinite = 0
        # the overlay heightfield is computed only when a consumer reads it (the async renderer;
        # future LiDAR / depth). The sync renderer draws the particles themselves.
        self.want_overlay = True
        self.stats = {"activations": 0, "releases": 0, "activate_ms": [], "release_ms": [],
                      "read_ms": 0.0, "reads": 0, "to_payload_m3": 0.0, "to_ground_m3": 0.0,
                      "to_outside_m3": 0.0, "n_outside": 0, "converted_m3": 0.0,
                      "converted_last_m3": 0.0,
                      "remainder_m3": 0.0, "active_mismatch": 0, "to_held_m3": 0.0}

    # -------------------------------------------------------------- tensors
    def _t(self, a, dtype=None):
        import genesis as gs
        import torch
        return torch.as_tensor(np.asarray(a), dtype=dtype or gs.tc_float, device=gs.device)

    def _idx(self, n: int):
        import genesis as gs
        import torch
        return torch.arange(n, dtype=torch.long, device=gs.device)

    def _idx_of(self, idx: np.ndarray):
        import genesis as gs
        import torch
        return torch.as_tensor(np.asarray(idx), dtype=torch.long, device=gs.device)

    def _set_active(self, n: int) -> None:
        """First n particles active, the rest parked (inactive)."""
        mask = np.zeros(self.spec.budget, bool)
        mask[:n] = True
        self._set_mask(mask)

    def _set_mask(self, mask: np.ndarray) -> None:
        """Exactly the particles of `mask` (budget,) active; one upload of the flag array."""
        self.active_mask = np.asarray(mask, bool).copy()
        self.n_active = int(self.active_mask.sum())
        self._upload_flags(self.active_mask)

    def _upload_flags(self, mask: np.ndarray) -> None:
        import genesis as gs
        import torch
        flags = torch.full((self.spec.budget,), gs.INACTIVE, dtype=gs.tc_int, device=gs.device)
        flags[torch.as_tensor(mask, device=gs.device)] = gs.ACTIVE
        self.entity.set_particles_active(flags)

    def _active_idx(self) -> np.ndarray:
        """Solver indices of the active particles, ascending (the first n_active when the patch
        was filled by `activate` / `activate_from`)."""
        m = getattr(self, "active_mask", None)
        return np.arange(self.n_active) if m is None else np.flatnonzero(m)

    def _reset_slots(self, idx) -> None:
        """Per-slot solver state the position setter keeps (MPM CPIC normals) -> as never used.
        Called for every slot that is (re)activated, before the next step."""
        opts = getattr(self, "opts", None)
        if self.spec.kind == "mpm" and opts is not None and opts.cpic:
            reset_cpic_normals(self.entity, idx)

    def post_build(self) -> None:
        self.reset()

    def warmup_positions(self, k: int = 64) -> np.ndarray:
        """A small lattice block in the region (for kernel compilation during build)."""
        x0, y0, _, _ = self.spec.region
        p = self.spec.psize
        g = np.arange(k)
        return np.column_stack([x0 + 0.3 + (g % 4) * p, y0 + 0.3 + ((g // 4) % 4) * p,
                                self.spec.z_lo + 0.3 + (g // 16) * p])

    def warmup_begin(self) -> None:
        pos = self.warmup_positions()
        k = len(pos)
        idx = self._idx(k)
        self.entity.set_particles_pos(self._t(pos), idx)
        self.entity.set_particles_vel(self._t(np.zeros((k, 3))), idx)
        self._reset_slots(idx)
        self._set_active(k)

    def reset(self) -> None:
        """All particles parked; nothing held (the terrain is rebuilt by the backend)."""
        self._set_active(0)
        self.state = "idle"
        self.n_active = 0
        self._pos = None
        self._surface = None
        self.in_bucket_volume = 0.0
        self.nonfinite = 0
        self.surface_revision += 1

    # -------------------------------------------------------------- protocol
    def held_volume(self) -> float:
        return self.n_active * self.spec.psize ** 3

    def active_count(self) -> int:
        return self.n_active

    def surface_heights(self) -> np.ndarray | None:
        return self._surface if self.state == "active" else None

    # -------------------------------------------------------------- lifecycle
    def activate(self, terrain) -> float:
        """T0 columns of the region -> active particles at rest. Returns the wall time (ms)."""
        if self.state != "idle":
            raise RuntimeError("patch already active")
        t0 = time.perf_counter()
        conv = columns_to_particles(terrain, self.spec)  # raises before any change if over budget
        self.activate_from(terrain, conv.pos, None, conv.volume, _t0=t0)
        self.stats["remainder_m3"] = conv.remainder
        return self.stats["activate_ms"][-1]

    def activate_from(self, terrain, pos: np.ndarray, vel: np.ndarray | None = None,
                      volume: float | None = None, _t0: float | None = None) -> float:
        """Activate particles at world positions `pos` (N, 3) with initial velocities `vel`
        (N, 3; None = at rest). The caller has already taken exactly `volume`
        (default N psize^3) out of another ledger (T0 columns, a `VesselLoad`); it goes into
        `terrain.dynamic_volume` here. Raises ValueError, nothing changed, when N exceeds the
        budget or `volume` is not N psize^3. Returns the wall time (ms)."""
        if self.state != "idle":
            raise RuntimeError("patch already active")
        t0 = time.perf_counter() if _t0 is None else _t0
        pos = np.asarray(pos, np.float64).reshape(-1, 3)
        n = len(pos)
        vp = self.spec.psize ** 3
        vol = n * vp if volume is None else float(volume)
        if n > self.spec.budget:
            raise ValueError(f"{n} particles exceed the budget {self.spec.budget}")
        if abs(vol - n * vp) > 1e-9 * max(1.0, n * vp):
            raise ValueError(f"volume {vol} != {n} particles * psize^3")
        if not np.isfinite(pos).all():
            raise ValueError("non-finite particle positions")
        v = np.zeros((n, 3)) if vel is None else np.asarray(vel, np.float64).reshape(n, 3)
        if n:
            idx = self._idx(n)
            self.entity.set_particles_pos(self._t(pos), idx)
            self.entity.set_particles_vel(self._t(v), idx)
            self._reset_slots(idx)
        self._set_active(n)
        terrain.dynamic_volume += vol
        self.n_active = n
        self.state = "active"
        self._pos = pos.copy()
        self._surface = (surface_proxy(pos, terrain, self.spec) if self.want_overlay
                         else None)
        self.surface_revision += 1
        ms = (time.perf_counter() - t0) * 1e3
        s = self.stats
        s["activations"] += 1
        s["activate_ms"].append(round(ms, 2))
        s["converted_m3"] += vol  # cumulative over all activations
        s["converted_last_m3"] = vol
        return ms

    def read_positions(self) -> np.ndarray:
        """One GPU->CPU copy of the active particle positions (not zero-copy)."""
        t0 = time.perf_counter()
        p = self.entity.get_particles_pos()
        p = (p.detach().cpu().numpy() if hasattr(p, "detach") else np.asarray(p)).reshape(-1, 3)
        self.stats["read_ms"] += (time.perf_counter() - t0) * 1e3
        self.stats["reads"] += 1
        return p[self._active_idx()].astype(np.float64)

    def update(self, terrain, in_bucket: Callable[[np.ndarray], np.ndarray]) -> None:
        """Display / ground-truth refresh (terrain rate): positions, in-bucket volume, overlay."""
        if self.state != "active":
            return
        pos = self.read_positions()
        fin = np.isfinite(pos).all(axis=1)
        self.nonfinite = int((~fin).sum())
        inb = np.zeros(len(pos), bool)
        inb[fin] = in_bucket(pos[fin])
        self.in_bucket_volume = float(inb.sum()) * self.spec.psize ** 3
        self._pos = pos
        if self.want_overlay:
            self._surface = surface_proxy(pos[fin & ~inb], terrain, self.spec)
            self.surface_revision += 1

    def release(self, terrain, in_bucket: Callable[[np.ndarray], np.ndarray],
                held_sink: Callable[[np.ndarray], float] | None = None) -> Release:
        """Active particles -> T0 (payload / cell below / outside) and park them all.
        held_sink: where the held particles go instead of the T0 payload (e.g. a dump-truck
        bed: `particles_to_vessel`); it receives their world positions and returns the volume
        it took (must be count * psize^3), reported in `Release.to_payload`."""
        if self.state != "active":
            return Release()
        t0 = time.perf_counter()
        pos = self.read_positions()
        act = self.entity.get_particles_active()
        act = (act.detach().cpu().numpy() if hasattr(act, "detach") else np.asarray(act))
        n_flag = int(np.asarray(act).ravel()[:self.spec.budget].astype(bool).sum())
        if n_flag != self.n_active:  # solver changed activity on its own: report, keep our count
            self.stats["active_mismatch"] += 1
        fin = np.isfinite(pos).all(axis=1)
        inb = np.zeros(len(pos), bool)
        inb[fin] = in_bucket(pos[fin])
        if held_sink is None:
            rel = particles_to_columns(terrain, pos, self.spec.psize, in_bucket=inb)
        else:
            taken = float(held_sink(pos[inb])) if inb.any() else 0.0
            rel = particles_to_columns(terrain, pos[~inb], self.spec.psize)
            rel.to_payload, rel.n_payload = taken, int(inb.sum())
            self.stats["to_held_m3"] += taken
        terrain.dynamic_volume -= rel.volume
        if abs(terrain.dynamic_volume) < 1e-12:
            terrain.dynamic_volume = 0.0
        self._set_active(0)
        self.n_active = 0
        self.state = "idle"
        self._surface = None
        self.in_bucket_volume = 0.0
        self.surface_revision += 1
        s = self.stats
        s["releases"] += 1
        s["release_ms"].append(round((time.perf_counter() - t0) * 1e3, 2))
        if held_sink is None:
            s["to_payload_m3"] += rel.to_payload
        s["to_ground_m3"] += rel.to_ground
        s["to_outside_m3"] += rel.to_outside
        s["n_outside"] += rel.n_outside
        return rel

    def carry(self, select: Callable[[np.ndarray], np.ndarray], T_a: np.ndarray,
              T_b: np.ndarray) -> int:
        """Move the active particles that `select` (world positions -> mask) picks rigidly from
        the tool pose T_a to T_b (4x4 world; positions only, velocities kept), for a kinematic
        tool pose jump (the rigid grain pool's `carry_grains`). The ledger does not
        change (same particles). Returns how many moved."""
        if self.state != "active" or not self.n_active:
            return 0
        pos = self.read_positions()
        fin = np.isfinite(pos).all(axis=1)
        m = np.zeros(len(pos), bool)
        m[fin] = select(pos[fin])
        if not m.any():
            return 0
        Ta, Tb = np.asarray(T_a, float), np.asarray(T_b, float)
        new = ((pos[m] - Ta[:3, 3]) @ Ta[:3, :3]) @ Tb[:3, :3].T + Tb[:3, 3]
        self.entity.set_particles_pos(self._t(new), self._idx_of(self._active_idx()[m]))
        self.stats["carried"] = self.stats.get("carried", 0) + int(m.sum())
        return int(m.sum())

    # -------------------------------------------------------------- hybrid "cut" scheme
    def spawn(self, terrain, pos: np.ndarray, vel: np.ndarray | None = None) -> int:
        """Activate particles at world positions `pos` (N, 3) with velocities `vel` (N, 3 or
        3; None = at rest) in free slots, the active ones untouched (hybrid "cut" scheme). The
        caller has taken exactly N psize^3 out of T0 (the cut); it goes into
        `terrain.dynamic_volume` here. Raises ValueError, nothing changed, when fewer than N
        slots are free or a position is not finite. Returns N."""
        pos = np.asarray(pos, np.float64).reshape(-1, 3)
        n = len(pos)
        if n == 0:
            return 0
        if not np.isfinite(pos).all():
            raise ValueError("non-finite particle positions")
        mask = getattr(self, "active_mask", None)
        if mask is None:
            mask = np.zeros(self.spec.budget, bool)
            mask[:self.n_active] = True
        free = np.flatnonzero(~mask)
        if n > len(free):
            raise ValueError(f"{n} particles but only {len(free)} free slots "
                             f"(budget {self.spec.budget})")
        idx = free[:n]
        v = np.zeros((n, 3)) if vel is None else np.broadcast_to(
            np.asarray(vel, np.float64), (n, 3))
        ti = self._idx_of(idx)
        self.entity.set_particles_pos(self._t(pos), ti)
        self.entity.set_particles_vel(self._t(np.ascontiguousarray(v)), ti)
        self._reset_slots(ti)  # a freed slot keeps its former particle's CPIC normals
        mask = mask.copy()
        mask[idx] = True
        self._set_mask(mask)
        terrain.dynamic_volume += n * self.spec.psize ** 3
        self.state = "active"
        s = self.stats
        s["spawned"] = s.get("spawned", 0) + n
        s["converted_m3"] += n * self.spec.psize ** 3
        return n

    def free_slots(self) -> int:
        return self.spec.budget - self.n_active

    def merge(self, terrain, in_bucket: Callable[[np.ndarray], np.ndarray],
              tol: float = 0.0) -> Release:
        """Hand the particles that reached the T0 surface (or got lost) back to T0, one by
        one (`settle_mask`); held particles stay. Returns what went where."""
        if self.state != "active" or self.n_active == 0:
            return Release()
        t0 = time.perf_counter()
        pos = self.read_positions()
        idx = self._active_idx()
        fin = np.isfinite(pos).all(axis=1)
        held = np.zeros(len(pos), bool)
        held[fin] = in_bucket(pos[fin])
        m = settle_mask(pos, terrain, self.spec.psize, held, tol)
        if not m.any():
            return Release()
        rel = particles_to_columns(terrain, pos[m], self.spec.psize)
        terrain.dynamic_volume -= rel.volume
        if abs(terrain.dynamic_volume) < 1e-12:
            terrain.dynamic_volume = 0.0
        mask = self.active_mask.copy()
        mask[idx[m]] = False
        self._set_mask(mask)
        if self.n_active == 0:
            self.state = "idle"
            self._surface = None
            self.in_bucket_volume = 0.0
        self.surface_revision += 1
        s = self.stats
        s["merges"] = s.get("merges", 0) + 1
        s["merged"] = s.get("merged", 0) + rel.count
        s["to_ground_m3"] += rel.to_ground
        s["to_outside_m3"] += rel.to_outside
        s["n_outside"] += rel.n_outside
        s["merge_ms"] = s.get("merge_ms", 0.0) + (time.perf_counter() - t0) * 1e3
        return rel

    def release_held(self, terrain, in_bucket: Callable[[np.ndarray], np.ndarray]) -> Release:
        """Held particles -> T0 `payload_volume` (the tool leaves the particle domain); the
        others stay active and keep settling (`merge`)."""
        if self.state != "active" or self.n_active == 0:
            return Release()
        pos = self.read_positions()
        idx = self._active_idx()
        fin = np.isfinite(pos).all(axis=1)
        held = np.zeros(len(pos), bool)
        held[fin] = in_bucket(pos[fin])
        if not held.any():
            return Release()
        rel = particles_to_columns(terrain, pos[held], self.spec.psize,
                                   in_bucket=np.ones(int(held.sum()), bool))
        terrain.dynamic_volume -= rel.volume
        if abs(terrain.dynamic_volume) < 1e-12:
            terrain.dynamic_volume = 0.0
        mask = self.active_mask.copy()
        mask[idx[held]] = False
        self._set_mask(mask)
        if self.n_active == 0:
            self.state = "idle"
            self._surface = None
        self.in_bucket_volume = 0.0
        self.surface_revision += 1
        s = self.stats
        s["releases"] += 1
        s["to_payload_m3"] += rel.to_payload
        return rel

    def release_selected(self, terrain, select: Callable[[np.ndarray], np.ndarray],
                         in_bucket: Callable[[np.ndarray], np.ndarray]) -> Release:
        """Release only the particles `select` picks (world positions -> bool; non-finite ones
        are always released, to `outside_volume`): those of them `in_bucket` holds -> T0
        `payload_volume`, the others -> the cell under them. The rest stay active. Used when
        several tools share the patch and one of them leaves its region (fleet "region"
        scheme). Returns what went where."""
        if self.state != "active" or self.n_active == 0:
            return Release()
        t0 = time.perf_counter()
        pos = self.read_positions()
        idx = self._active_idx()
        fin = np.isfinite(pos).all(axis=1)
        sel = ~fin
        sel[fin] = select(pos[fin])
        if not sel.any():
            return Release()
        inb = np.zeros(len(pos), bool)
        inb[sel & fin] = in_bucket(pos[sel & fin])
        rel = particles_to_columns(terrain, pos[sel], self.spec.psize, in_bucket=inb[sel])
        terrain.dynamic_volume -= rel.volume
        if abs(terrain.dynamic_volume) < 1e-12:
            terrain.dynamic_volume = 0.0
        mask = self.active_mask.copy()
        mask[idx[sel]] = False
        self._set_mask(mask)
        if self.n_active == 0:
            self.state = "idle"
            self._surface = None
            self.in_bucket_volume = 0.0
        self.surface_revision += 1
        s = self.stats
        s["releases"] += 1
        s["release_ms"].append(round((time.perf_counter() - t0) * 1e3, 2))
        s["to_payload_m3"] += rel.to_payload
        s["to_ground_m3"] += rel.to_ground
        s["to_outside_m3"] += rel.to_outside
        s["n_outside"] += rel.n_outside
        return rel

    def capture(self, terrain, mask_fn: Callable[[np.ndarray], np.ndarray],
                sink: Callable[[np.ndarray], float], pos: np.ndarray | None = None) -> int:
        """Particles selected by `mask_fn` (world positions -> bool) leave the solver into
        `sink` (e.g. a dump-truck bed: `particles_to_vessel`), which returns the volume it took
        (must be count * psize^3). pos: the active positions if already read (`_pos` after
        `update`), else one read. Returns the number captured."""
        if self.state != "active" or self.n_active == 0:
            return 0
        pos = self.read_positions() if pos is None else pos
        idx = self._active_idx()
        if len(pos) != len(idx):
            raise ValueError("pos does not match the active particles")
        fin = np.isfinite(pos).all(axis=1)
        m = np.zeros(len(pos), bool)
        m[fin] = mask_fn(pos[fin])
        n = int(m.sum())
        if n == 0:
            return 0
        vp = self.spec.psize ** 3
        vol = float(sink(pos[m]))
        if abs(vol - n * vp) > 1e-9 * max(1.0, n * vp):
            raise ValueError(f"sink took {vol} m^3 for {n} particles")
        terrain.dynamic_volume -= n * vp
        if abs(terrain.dynamic_volume) < 1e-12:
            terrain.dynamic_volume = 0.0
        mask = self.active_mask.copy()
        mask[idx[m]] = False
        self._set_mask(mask)
        if self._pos is not None and len(self._pos) == len(m):
            self._pos = self._pos[~m]
        if self.n_active == 0:
            self.state = "idle"
            self._surface = None
        self.surface_revision += 1
        s = self.stats
        s["captured"] = s.get("captured", 0) + n
        s["to_held_m3"] += n * vp
        return n

    def check(self, terrain) -> list[str]:
        """Patch invariant: the terrain's dynamic volume is the active particles' volume (the
        rock pool is not used together with a patch)."""
        d = terrain.dynamic_volume - self.held_volume()
        if abs(d) > 1e-9 * max(1.0, self.held_volume()):
            return [f"dynamic_volume {terrain.dynamic_volume:.9g} != held {self.held_volume():.9g}"]
        return []

    def summary(self) -> dict:
        s = dict(self.stats)
        s["kind"] = self.spec.kind
        s["budget"] = self.spec.budget
        s["psize"] = self.spec.psize
        s["region"] = list(self.spec.region)
        s["vis"] = self.opts.vis  # the drawing used (vis_for_renderer)
        s["vis_requested"] = self.opts.vis_requested or self.opts.vis
        s["read_ms_mean"] = s["read_ms"] / max(s["reads"], 1)
        return s


__all__ = ["GPU_ONLY", "GRANULAR_VIS", "MIN_TOOL_PARTICLES", "RAYTRACE_GRANULAR_VIS",
           "GenesisParticlePatch", "GranularOptions", "check_tool_width", "drawing_options",
           "granular_vis_note", "in_domain", "particle_domain", "particle_surface",
           "reset_cpic_normals", "resolve_budget", "resolve_grid_density", "solver_scene_kwargs",
           "srgb_to_linear", "vis_for_renderer"]
