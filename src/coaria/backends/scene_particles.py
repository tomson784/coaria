"""Particles (Genesis MPM; PBD for the wheel loader) of a scene with several named machines
(`machine_scene.MachineScene`), EXPERIMENTAL: a local patch of the material becomes particles that
the tool of a machine moves, and goes back to the terrain or into the tool afterwards.

`SceneParticles` lives in the scene of `scene_physics.ScenePhysics`, which then runs on the GPU:
the particle patch (`genesis_granular.GenesisParticlePatch`), a proxy per plate body of the tool
(`genesis_tool_proxy`) and when material changes sides (`ParticleTool.scheme`):

- "region": the columns of a region become particles, at the reset or when the cutting edge enters
  it; when the edge leaves, what the tool holds goes into it and the rest to the ground;
- "cut": the ground stays a heightfield, what the tool cuts (a blade: what lies in front of it)
  becomes particles, and settled particles become ground again;
- "unload": the load of a truck bed becomes particles while the bed is tipped.

The particles do not push a machine back, except a dynamic wheel loader, whose body touches them
itself instead of a proxy. `ParticlePicture` draws them in another scene. No Genesis import at
module level."""
from __future__ import annotations

import subprocess
from collections.abc import Callable, Mapping
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from coaria.backends.genesis_granular import (
    GenesisParticlePatch,
    GranularOptions,
    check_tool_width,
    drawing_options,
    in_domain,
    particle_domain,
    particle_surface,
    solver_scene_kwargs,
)
from coaria.backends.genesis_tool_proxy import ToolProxy, plate_trimeshes
from coaria.backends.parts.loader_kinematics import POOL_JUMP_SPEED, _calm_pose
from coaria.backends.parts.pool_scene import clear_drives, drive_proxy, proxy_plates
from coaria.robots.registry import DOZER, DUMP_TRUCK, WHEEL_LOADER
from coaria.terrain.granular import GranularPatchSpec, OverlayTerrainView, bucket_hold_mask
from coaria.terrain.granular_lifecycle import (
    ACTIVATE,
    RELEASE,
    BladeFeeder,
    CutFeeder,
    PatchLifecycle,
    PatchTrigger,
    blade_hold_behind,
    classify_none,
    particles_to_vessel,
    to_frame,
    to_world,
    vessel_hold_mask,
    vessel_to_particles,
)
from coaria.terrain.granular_profile import check_grid_density, hold_tol, is_coarse, mpm_substeps
from coaria.terrain.protocol import ledger_errors
from coaria.terrain.tool_plates import (
    ToolPlates,
    bed_plates,
    extrapolate_pose,
    orthonormalize,
    proxy_twist,
    tailgate_plate,
    tailgate_T,
)

UPDATE_HZ = 20  # settled particles, held volumes, ledger
CEILING_GAP = 0.3  # m below the particle domain's top: a tool above it gives its particles back
TIP_ON, TIP_OFF = 0.05, 0.02  # rad: a bed tipped further unloads, one below it is down again
MIN_UNLOAD = 0.05  # m3 of load worth unloading as particles
BED_HEIGHT = 2.5  # m above the bed floor that still counts as in the bed
WARMUP_STEPS = 20
SCHEMES = ("region", "cut", "unload")
STARTS = ("edge", "reset", "both")


@dataclass(frozen=True)
class ParticleTool:
    """How the material of one machine becomes particles (module docstring). `start` of a region:
    "edge" (the cutting edge enters it), "reset" (once, at the reset) or "both". `spawn` of a cut
    with a bucket: "bucket" (on a lattice in it) or "cut" (where it was cut)."""
    scheme: str
    start: str = "edge"
    spawn: str = "bucket"
    cooldown_s: float = 0.0  # after a release, before the next start
    payload_tol: float = 1e-9  # m3 of material in the tool with which particles still start

    def __post_init__(self) -> None:
        if self.scheme not in SCHEMES:
            raise ValueError(f"scheme must be one of {SCHEMES}, got {self.scheme!r}")
        if self.start not in STARTS:
            raise ValueError(f"start must be one of {STARTS}, got {self.start!r}")


@dataclass(frozen=True)
class ParticleConfig:
    """`tools`: by machine name. `spec`: region, domain height, particle size and budget. `opts`:
    solver and look. `ground_friction`: of the ground against the particles."""
    tools: Mapping[str, ParticleTool]
    spec: GranularPatchSpec
    opts: GranularOptions
    substeps: int = 5
    ground_friction: float = 0.8
    show_proxy: bool = False  # draw the plates that the particles touch
    overlay: bool = False  # the heightfield over the particles, for a LiDAR or another process


@dataclass
class _Tool:
    """One entry of `ParticleConfig.tools` with its machine."""
    member: object
    spec: ParticleTool
    life: PatchLifecycle
    proxies: dict[str, ToolProxy] = field(default_factory=dict)  # by part
    feeder: CutFeeder | BladeFeeder | None = None
    T_prev: dict[str, np.ndarray] = field(default_factory=dict)
    failed: bool = False  # this tipping of the bed could not become particles

    @property
    def part(self) -> str:
        """The body that holds the particles."""
        return {DOZER: "blade", DUMP_TRUCK: "bed"}.get(self.member.kind, "bucket")

    def targets(self) -> dict[str, np.ndarray]:
        """World poses of the plate bodies now."""
        m = self.member
        if m.kind != DUMP_TRUCK:
            return {self.part: m.unit.tool_T()}
        T = m.bed.T
        return {"bed": T, "tailgate": tailgate_T(T, m.unit.spec.extra["vessel_box"])}


class SceneParticles:
    """The patch, the proxies and the rules between them and the terrain. `members`:
    `machine_scene.SceneMachine`s. `log`: counts and events since the scene was made. `truth`: the
    state of the particles as of the last change or update, for evaluation only."""

    def __init__(self, cfg, pc: ParticleConfig, members, material) -> None:
        if cfg.device != "gpu":
            raise ValueError("particles need device='gpu'")
        by_name = {m.name: m for m in members}
        unknown = sorted(set(pc.tools) - set(by_name))
        if unknown:
            raise ValueError(f"particles: no machine {unknown} in the scene")
        if len(pc.tools) != 1:
            raise ValueError("particles: exactly one machine of a scene can have them")
        self.cfg, self.pc, self.material = cfg, pc, material
        self.dt, self.every = 1.0 / cfg.physics_hz, cfg.physics_hz // UPDATE_HZ
        self.substeps = pc.substeps
        self.tools = tuple(self._make_tool(by_name[n], t) for n, t in pc.tools.items())
        self._check_config()
        # beds of the other machines, which particles can fall into
        self._catch = tuple(m for m in members if m.bed is not None and m.name not in pc.tools)
        self._lidars = any(m.entry.lidars for m in members)
        self.overlay = pc.overlay or self._lidars
        self.scene = self.terrain = None
        self.patch: GenesisParticlePatch | None = None  # from the build of the scene on
        self._tick = 0
        self.log: dict = {"ledger_checks": 0, "ledger_errors": 0, "ledger_first_errors": [],
                          "ledger_rel_err_max": 0.0, "nonfinite_max": 0, "held_max_m3": 0.0,
                          "t0_suppressed_ticks": 0, "activation_skipped": [], "events": [],
                          "gpu_mem_mb": None}
        self.truth: dict = {}

    def take_look(self, pc: ParticleConfig) -> None:
        """Before the build: `pc` differs only in what is drawn and in `overlay`."""
        self.pc, self.overlay = pc, pc.overlay or self._lidars

    def _check_config(self) -> None:
        """ValueError for particles that the solver or a tool cannot work with."""
        cfg, pc, ps = self.cfg, self.pc, self.pc.spec.psize
        for t in self.tools:
            m, region = t.member, t.spec.scheme == "region"
            if region and self.couples(m) and cfg.resistance != "simple":
                raise ValueError(f"resistance={cfg.resistance!r} cannot be combined with a particle "
                                 f"region of {m.name!r}: the particles already resist its bucket")
            if t.part == "bucket" or t.part == "blade" and not region:
                check_tool_width(m.name, m.unit.tool_geometry.width, ps, m.kind)
        if pc.spec.kind == "mpm":
            gd = pc.opts.grid_density
            check_grid_density(ps, gd)
            need = mpm_substeps(self.dt, gd, pc.substeps)
            if is_coarse(ps, cfg.cell) and pc.substeps < need:
                raise ValueError(f"particles: {pc.substeps} substeps are not stable at grid density "
                                 f"{gd:g}, at least {need} are needed")

    def _make_tool(self, m, t: ParticleTool) -> _Tool:
        if (t.scheme == "unload") != (m.kind == DUMP_TRUCK):
            raise ValueError(f"particles: scheme {t.scheme!r} is not for {m.name!r} ({m.kind})")
        sp = self.pc.spec
        ceiling = sp.z_hi - CEILING_GAP
        if t.scheme == "unload":
            trig = PatchTrigger(sp.region, None, t.cooldown_s, "event")
        else:
            trig = PatchTrigger(sp.region, ceiling, t.cooldown_s,
                                "at_reset" if t.start == "reset" else "edge_in_region")
        return _Tool(m, t, PatchLifecycle(trig))

    # ------------------------------------------------------------------ Genesis scene
    def scene_options(self) -> dict:
        """Keyword arguments of `gs.Scene` for the particle solver."""
        return solver_scene_kwargs(self.pc.spec, self.pc.opts)

    def ground_material(self, gs):
        return gs.materials.Rigid(coup_friction=self.pc.ground_friction)

    def couples(self, member) -> bool:
        """Whether the body of a dynamic `member` touches the particles itself."""
        return member.kind == WHEEL_LOADER and member.dynamic and any(
            t.member is member for t in self.tools)

    def add_entities(self, scene) -> None:
        """Proxies and particles, before scene.build()."""
        self.scene = scene
        for t in self.tools:
            if not self.couples(t.member):
                for part, plates in self._plates(t).items():
                    t.proxies[part] = ToolProxy(
                        scene, plates, self._proxy_name(t, part),
                        Path(self.cfg.out_dir) / t.member.name / "proxy", body="meshset")
        self.patch = GenesisParticlePatch(scene, self.pc.spec, self.pc.opts, self.material)
        # its surface costs time: only for those who read it
        self.patch.want_overlay = self.overlay
        for t in self.tools:
            if t.spec.scheme == "cut":
                t.feeder = self._feeder(t)

    def _proxy_name(self, t: _Tool, part: str) -> str:
        return f"{t.member.name}_{part}_proxy"

    @staticmethod
    def _plates(t: _Tool) -> dict[str, ToolPlates]:
        m = t.member
        if m.kind != DUMP_TRUCK:
            return {t.part: proxy_plates(m.kind, m.unit.tool_geometry)}
        box = m.unit.spec.extra["vessel_box"]
        return {"bed": bed_plates(box, tailgate=False),
                "tailgate": ToolPlates((tailgate_plate(box),))}

    def _feeder(self, t: _Tool):
        sp, opts, geom = self.pc.spec, self.pc.opts, t.member.unit.tool_geometry

        def domain(p):
            return in_domain(p, sp, opts) & (p[:, 2] < sp.z_hi)
        if t.member.kind == DOZER:
            return BladeFeeder(self.patch, geom, sp.region, domain,
                               hold_behind=blade_hold_behind(geom))
        fd = CutFeeder(self.patch, geom, t.spec.spawn, domain)
        if self._jumps(t):  # gives the particles no velocity
            fd.calm = _calm_pose
        return fd

    @staticmethod
    def _jumps(t: _Tool) -> bool:
        """Whether the pose of the tool can jump: a kinematic wheel loader follows the terrain."""
        return t.member.kind == WHEEL_LOADER and not t.member.dynamic

    def post_build(self) -> None:
        """After scene.build(), before the machines are placed: a few particles compile the kernels
        now, then the scene is reset."""
        for t in self.tools:
            for px in t.proxies.values():
                px.post_build()
        self.patch.post_build()
        poses = [(px, T) for t in self.tools for p, T in t.targets().items()
                 if (px := t.proxies.get(p)) is not None]
        self.patch.warmup_begin()
        for _ in range(WARMUP_STEPS):
            for px, T in poses:
                px.drive(T, T, self.dt)
            self.scene.step()
        self.scene.reset()
        self.patch.reset()
        for px, _ in poses:
            clear_drives(px)
        self.log["gpu_mem_mb"] = _gpu_memory()

    # ------------------------------------------------------------------ episode
    def check(self, terrain) -> None:
        """ValueError when the region does not fit on `terrain` or into the budget."""
        sp = self.pc.spec
        sp.validate(terrain)
        if any(t.spec.start != "edge" for t in self.tools):
            need = sp.required(terrain)
            if need > sp.budget:
                raise ValueError(f"granular region holds {need} particles, budget {sp.budget}: "
                                 "shrink the region or raise particle_budget")
            if need == 0:
                raise ValueError("granular region holds no material")

    def restart(self, terrain, volumes: Callable[[], tuple[float, float]]) -> None:
        """New episode on `terrain`, after the scene and the machines are reset. `volumes`: as in
        `after_step`."""
        self.terrain, self._tick = terrain, 0
        self.patch.reset()
        for t in self.tools:
            t.life.reset()
            t.failed = False
            if t.feeder is not None:
                t.feeder.reset(terrain)
            t.T_prev = t.targets()
            if t.spec.start != "edge":
                self._event("activate", self.patch.activate(terrain))
        self.note_truth()
        self.truth.update(proxy_err_m=0.0, ledger_rel_err=0.0)
        extra, fed = volumes()
        self._v0 = terrain.total_volume() + extra - fed

    def release_all(self, volumes: Callable[[], tuple[float, float]]) -> None:
        """Every particle back to the terrain or into the tool now."""
        for t in self.tools:
            if t.feeder is not None:
                t.feeder.reset(self.terrain)
            if self.active:
                with self._payload(t.member):
                    self._release(t, t.targets())
                t.life.reset()
                self._check_ledger(volumes)

    # ------------------------------------------------------------------ one tick
    @property
    def active(self) -> bool:
        return self.patch is not None and self.patch.state == "active"

    def source(self, member) -> None:
        """What is cut from now on is cut by `member`; None: by nobody."""
        fd = next((t.feeder for t in self.tools if t.member is member), None)
        on = isinstance(fd, CutFeeder) and fd.armed
        self.terrain.cut_sink, self.terrain.cut_exclusive = (fd.sink, True) if on else (None, False)

    def tool_off(self, name: str) -> bool:
        """Whether the tool of machine `name` leaves the terrain alone: where the material is
        particles, the columns that are left are not dug as well."""
        for t in self.tools:
            if t.member.name == name and t.spec.scheme == "region" and self.active \
                    and t.member.kind != WHEEL_LOADER and t.life.trigger.inside(t.member.unit.edge):
                self.log["t0_suppressed_ticks"] += 1
                return True
        return False

    def pours(self, member) -> bool:
        """Whether the load of a tipped bed runs out as a heightfield: not while it is particles."""
        return not (self.active and any(t.member is member for t in self.tools))

    def before_step(self) -> None:
        """Material that changes sides, then the proxies for the coming step."""
        for t in self.tools:
            T = t.targets()
            with self._payload(t.member):
                self._life(t, T)
            # the feeder hooks the terrain itself, which the other tools still have to dig in
            self.source(None)
            self._drive(t, T)
            t.T_prev = T

    def _drive(self, t: _Tool, T: dict) -> None:
        for part, px in t.proxies.items():
            if t.member.dynamic:
                # the body moves in the step: from its pose now with the twist of the last tick, so
                # that the proxy ends it near the tool
                now = T[part].copy()
                now[:3, :3] = orthonormalize(now[:3, :3])  # of a float32 quaternion
                px.drive(now, extrapolate_pose(t.T_prev[part], now), self.dt)
            else:  # after a jump of the pose the particles it holds are where the tool is
                drive_proxy(px, t.T_prev[part], T[part], self.dt, jump_speed=POOL_JUMP_SPEED,
                            carry=self.carry if self._jumps(t) else None)

    def carry(self, T_a: np.ndarray, T_b: np.ndarray) -> int:
        """The bucket jumps from `T_a` to `T_b`: the particles in it move along; how many."""
        return self.patch.carry(self._hold(self.tools[0], {"bucket": T_a}), T_a, T_b)

    def after_step(self, volumes: Callable[[], tuple[float, float]]) -> None:
        """At `UPDATE_HZ` settled particles become ground; the end of the tick. `volumes()`: bulk
        volume [m3] beside the terrain (tools and beds), and that fed into the scene."""
        if self._tick % self.every == 0:
            for t in self.tools:
                T = t.targets()
                with self._payload(t.member):
                    self._refresh(t, T)
                if self.active:
                    self._check_proxies(t, T)
            self._check_ledger(volumes)
            self.note_truth()
        self._tick += 1

    @contextmanager
    def _payload(self, member):
        """The terrain holds the material in the tool of `member`, as in its own step."""
        member.slot.swap_in(self.terrain)
        try:
            yield
        finally:
            member.slot.swap_out(self.terrain)

    def _life(self, t: _Tool, T: dict) -> None:
        """Start or end the particles of a tool whose bodies are at `T`; the terrain holds its
        payload."""
        terrain, fd = self.terrain, t.feeder
        if t.spec.scheme == "unload":
            tip, event = t.member.bed.tip, None
            if tip < TIP_OFF:  # a failed attempt only blocks its own dump
                t.failed = False
            if not self.active and tip > TIP_ON:
                event = ACTIVATE
            elif self.active and tip < TIP_OFF:
                event = RELEASE
            act = t.life.tick(self.dt, T["bed"][:3, 3], self.active, event=event, gate=lambda:
                              not t.failed and t.member.bed.load.volume > MIN_UNLOAD)
            if act == ACTIVATE:
                self._unload(t, T)
        elif t.spec.scheme == "cut":
            act = t.life.tick(self.dt, self._edge(t), fd.armed,
                              gate=lambda: terrain.payload_volume < t.spec.payload_tol)
            if act == ACTIVATE:
                fd.arm(terrain)
                self.log["events"].append(("arm", self._now()))
            elif act == RELEASE:
                rel = fd.disarm(terrain, self._hold(t, T))
                self.log["events"].append(("disarm", self._now(),
                                           {"held_m3": round(rel.to_payload, 4)}))
            return
        else:
            act = t.life.tick(self.dt, self._edge(t), self.active,
                              gate=lambda: self._can_start(t))
            if act == ACTIVATE:
                self._event("activate", self.patch.activate(terrain))
                self.note_truth()
        if act == RELEASE:
            self._release(t, T)

    def _edge(self, t: _Tool) -> np.ndarray:
        """World position of the cutting edge now."""
        return t.member.unit.edge

    def _can_start(self, t: _Tool) -> bool:
        """More material than the budget is an error of `patch.activate`, not silently left out."""
        return (self.terrain.payload_volume < t.spec.payload_tol
                and self.pc.spec.required(self.terrain) > 0)

    def _unload(self, t: _Tool, T: dict) -> None:
        """The load of a bed that starts to tip becomes particles that move with it."""
        bed, sp, Va = t.member.bed, self.pc.spec, t.T_prev["bed"]
        (x0, x1), (y0, y1), fz = t.member.unit.spec.extra["vessel_box"]
        corners = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1)
                            for z in (fz, fz + bed.load.max_height() + 0.1)])
        why = None
        if not in_domain(to_world(corners, Va), sp, self.pc.opts).all():
            why = "bed outside the particle domain"
        else:
            try:  # nothing has left the bed when it does not fit
                conv = vessel_to_particles(bed.load, sp.psize, sp.budget)
            except ValueError as e:
                why = str(e)
        if why is not None:
            t.failed = True
            self.log["activation_skipped"].append((self._now(), why))
            return
        pos = to_world(conv.pos, Va)
        v, w = proxy_twist(Va, T["bed"], self.dt)
        vel = v + np.cross(Va[:3, :3] @ w, pos - Va[:3, 3])
        self._event("activate", self.patch.activate_from(self.terrain, pos, vel, conv.volume))
        self.note_truth()

    def _release(self, t: _Tool, T: dict) -> None:
        """What the tool or bed holds goes into it, the rest to the ground."""
        sink = None
        if t.spec.scheme == "unload":
            def sink(p: np.ndarray) -> float:
                return particles_to_vessel(t.member.bed.load, to_frame(p, T["bed"]),
                                           self.pc.spec.psize)
        rel = self.patch.release(self.terrain, self._hold(t, T), held_sink=sink)
        self.log["events"].append(
            ("release", self._now(), round(self.patch.stats["release_ms"][-1], 1),
             {"held_m3": round(rel.to_payload, 4), "ground_m3": round(rel.to_ground, 4),
              "outside_m3": round(rel.to_outside, 4)}))
        self.note_truth()

    def _refresh(self, t: _Tool, T: dict) -> None:
        """Settled particles become ground, then what the tool holds is counted."""
        pt, fd, terrain = self.patch, t.feeder, self.terrain
        if isinstance(fd, BladeFeeder) and fd.convert(terrain, T["blade"]):
            self.log["converted_ticks"] = self.log.get("converted_ticks", 0) + 1
        self._catch_in_beds(t, T)
        if fd is not None:
            pt.merge(terrain, self._hold(t, T))
        if self.active:
            pt.update(terrain, self._hold(t, T))
            self.log["nonfinite_max"] = max(self.log["nonfinite_max"], pt.nonfinite)
            self.log["held_max_m3"] = max(self.log["held_max_m3"], pt.in_bucket_volume)
        if fd is not None:
            fd.held_volume, fd.pending = pt.in_bucket_volume, 0.0

    def _catch_in_beds(self, t: _Tool, T: dict) -> None:
        """Particles in the bed of another machine, and not in the tool, join its load."""
        sp = self.pc.spec
        for m in self._catch:
            if not self.active:
                return
            box, B, held = m.unit.spec.extra["vessel_box"], m.bed.T, self._hold(t, T)

            def lies(p, box=box, B=B, held=held):
                return vessel_hold_mask(p, B, box, height=BED_HEIGHT,
                                        tol=hold_tol(sp.psize)) & ~held(p)

            def sink(p, m=m, B=B):
                return particles_to_vessel(m.bed.load, to_frame(p, B), sp.psize)
            n = self.patch.capture(self.terrain, lies, sink)
            if n:
                got = self.log.setdefault("captured_m3", {})
                got[m.name] = got.get(m.name, 0.0) + n * sp.psize ** 3

    def _hold(self, t: _Tool, T: dict) -> Callable[[np.ndarray], np.ndarray]:
        """Which particles (world positions) the tool or bed at `T` holds."""
        m, tol = t.member, hold_tol(self.pc.spec.psize)
        if m.kind == DUMP_TRUCK:
            box = m.unit.spec.extra["vessel_box"]
            return lambda p: vessel_hold_mask(p, T["bed"], box, height=BED_HEIGHT, tol=tol)
        if m.kind == DOZER:  # what it pushes, only for a cut
            return classify_none if t.feeder is None else t.feeder.hold_fn(self.terrain, T["blade"])
        R, o = T["bucket"][:3, :3], T["bucket"][:3, 3]
        geom, repose = m.unit.tool_geometry, float(self.material.repose_angle_deg)
        return lambda p: bucket_hold_mask((p - o) @ R, geom, tol, repose, R[2, :])

    # ------------------------------------------------------------------ measurements
    def _now(self) -> float:
        return round(self._tick * self.dt, 2)

    def _event(self, name: str, ms: float) -> None:
        self.log["events"].append((name, self._now(), round(ms, 1), self.patch.n_active))

    def _check_proxies(self, t: _Tool, T: dict) -> None:
        if not t.proxies:
            return
        self.truth["proxy_err_m"] = max(px.check()[0] for px in t.proxies.values())
        if t.member.dynamic:  # against the simulated tool after the step
            e = max(float(np.linalg.norm(px.pose()[:3, 3] - T[p][:3, 3]))
                    for p, px in t.proxies.items())
            self.log["proxy_tool_err_max_m"] = max(self.log.get("proxy_tool_err_max_m", 0.0), e)

    def _check_ledger(self, volumes: Callable[[], tuple[float, float]]) -> None:
        """The volume of the whole scene against that of the start plus what was fed."""
        extra, fed = volumes()
        ref = self._v0 + fed
        errs = self.patch.check(self.terrain) + ledger_errors(self.terrain, ref, extra_volume=extra)
        rel = abs(self.terrain.total_volume() + extra - ref) / max(ref, 1e-12)
        lg = self.log
        lg["ledger_checks"] += 1
        lg["ledger_rel_err_max"] = max(lg["ledger_rel_err_max"], rel)
        self.truth["ledger_rel_err"] = rel
        if errs:
            lg["ledger_errors"] += 1
            if len(lg["ledger_first_errors"]) < 5:
                lg["ledger_first_errors"].append((self._now(), errs))

    def note_truth(self) -> None:
        """`truth` as it is now."""
        pt = self.patch
        self.truth.update(patch_state=pt.state, particles_active=pt.n_active,
                          particle_volume=pt.held_volume(),
                          particle_held_volume=pt.in_bucket_volume,
                          particles_lost=pt.nonfinite + pt.stats["n_outside"])

    # ------------------------------------------------------------------ results
    def display_terrain(self):
        """The terrain as a LiDAR sees it, with the surface of the particles."""
        if self.patch is None or not self.overlay:
            return self.terrain
        return OverlayTerrainView(self.terrain, self.patch)

    def shown_proxies(self) -> list[tuple]:
        """(key, function that makes its mesh, pose) of the plate bodies, with `show_proxy`."""
        if not self.pc.show_proxy:
            return []
        import trimesh
        return [(f"proxy_{t.member.name}_{part}",
                 lambda px=px: trimesh.util.concatenate(plate_trimeshes(px.plates)), t.T_prev[part])
                for t in self.tools for part, px in t.proxies.items()]

    def errors(self) -> list[str]:
        """Violations of the particles' part of the ledger now."""
        return [] if self.patch is None else self.patch.check(self.terrain)

    def summary(self) -> dict:
        """Settings and counts, for a report."""
        sp, (lo, hi) = self.pc.spec, particle_domain(self.pc.spec, self.pc.opts)
        out = {"kind": sp.kind, "psize": sp.psize, "grid_density": self.pc.opts.grid_density,
               "substeps": self.substeps, "budget": sp.budget, "region": list(sp.region),
               "z": [sp.z_lo, sp.z_hi], "domain": [list(map(float, lo)), list(map(float, hi))],
               "trigger": self.tools[0].life.trigger.mode, **self.log}
        if self.patch is not None:
            out["patch"] = self.patch.summary()
            out["proxies"] = [px.summary() for t in self.tools for px in t.proxies.values()]
        for t in self.tools:
            if isinstance(t.feeder, BladeFeeder):
                out["blade"] = t.feeder.summary()
        return out


class ParticlePicture:
    """Draws the particles of a `SceneParticles` in another Genesis scene, which is never stepped:
    an entity of as many particles, that takes over where they are and which are active."""

    def __init__(self, scene, particles: SceneParticles) -> None:
        import genesis as gs
        self.particles = particles
        pc = particles.pc
        mat = (gs.materials.MPM.Sand if pc.spec.kind == "mpm" else gs.materials.PBD.Liquid)(
            rho=float(particles.material.density), sampler="regular")
        self.entity = scene.add_entity(gs.morphs.Nowhere(n_particles=pc.spec.budget), material=mat,
                                       surface=particle_surface(particles.material.color, pc.opts))

    @staticmethod
    def scene_options(particles: SceneParticles) -> dict:
        """Keyword arguments of the `gs.Scene` that draws."""
        return drawing_options(particles.pc.spec, particles.pc.opts)

    def pose(self) -> None:
        """The particles as they are now."""
        import genesis as gs
        from genesis.utils.misc import qd_to_torch
        patch = self.particles.patch
        if patch is None:  # before the first build
            return
        a, b = patch.entity.solver, self.entity.solver
        if not gs.use_zerocopy:
            self.entity.set_particles_pos(patch.entity.get_particles_pos())
            self.entity.set_particles_active(patch.entity.get_particles_active())
            return
        # on the GPU from one array to the other: the setters also reset the solver's own state,
        # which costs 4 ms for 65,536 particles and is of no use for a picture
        for src, dst in ((a._particles_pos, b._particles_pos),
                         (a._particles_is_active, b._particles_is_active)):
            qd_to_torch(dst, copy=False)[...] = qd_to_torch(src, copy=False)
            b.changelog.add(dst)


def _gpu_memory() -> float | str:
    """Memory in use on the GPU [MB], by every process."""
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used",
                              "--format=csv,noheader,nounits"], capture_output=True, text=True,
                             timeout=10, check=False).stdout
        return float(out.strip().splitlines()[0])
    except (OSError, ValueError, IndexError, subprocess.SubprocessError) as e:
        return f"unavailable: {e}"


__all__ = ["ParticleConfig", "ParticlePicture", "ParticleTool", "SceneParticles"]
