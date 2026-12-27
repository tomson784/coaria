"""`FleetSimulator` with a Genesis scene of its own (`OwnSceneFleet`), for what `machine_scene` does
not offer: the EXPERIMENTAL particles, the ray tracer and Nyx. One Genesis scene holds the machines,
the ground, the grains or the particles, and what is drawn. `FleetSimulator(cfg)` picks this class
(`genesis_fleet.needs_own_scene`).

The trucks (`parts.truck_body.DumpTruck`) are rigid bodies with a fixed bed; excavator and loader
are kinematic or dynamic as `FleetConfig.motion` says. Kinematic tools move after the scene step,
dynamic ones get their commands and reactions before it.

Particles (`FleetConfig.granular`, "cut" or "region" by tool): one patch for both tools, on the GPU.
The hollow bucket of the dynamic loader touches them itself, the other tools by a proxy."""
from __future__ import annotations

import time
import warnings
from contextlib import nullcontext

import numpy as np

from coaria.backends import gl_context
from coaria.backends.genesis_fleet import (
    EXC_PILE,
    EXCAVATOR_GROUPS,
    LOADER_PILE,
    LOADER_START,
    POOL_OWNERS,
    FleetSimulator,
    add_pool_shelf,
    add_quarry_collision,
    default_granular_region,
    default_region_patch,
)
from coaria.backends.genesis_site import SiteConfig
from coaria.backends.parts.loader_kinematics import (
    POOL_JUMP_SPEED,
    KinematicLoader,
    KinematicLoaderConfig,
    _calm_pose,
    carry_grains,
)
from coaria.backends.parts.pool_scene import (
    add_proxy_grain_pool,
    add_tool_proxy,
    attach_pool,
    check_proxies,
    drive_proxies,
    warm_up_pool,
)
from coaria.backends.parts.scene_draw import (
    bed_load_mesh,
    draw_mesh,
    payload_mesh,
    payload_same,
    place_mesh,
    pose_entities,
    terrain_tile_meshes,
)
from coaria.backends.parts.tool import _ToolSlot, tool_pose
from coaria.backends.parts.truck_bed import grain_into_bed, settle_bed, spill_into_beds
from coaria.backends.parts.truck_body import (
    CAD_TRUCK_WHEELS,
    DumpTruck,
    cad_truck_wheel_q,
)
from coaria.backends.parts.util import (
    _disable_marker_xray,
    _write_atomic,
)
from coaria.backends.render_setup import (
    CameraFrames,
    CameraPipeline,
    camera_kwargs,
    make_mirror,
    render_res,
    scene_kwargs,
    vis_options,
)
from coaria.backends.site_unit import make_site_unit
from coaria.rendering.shading import fractal_noise
from coaria.robots.dump_truck import (
    TRUCKS,
    truck_urdf,
)
from coaria.robots.site_machines import site_machine
from coaria.robots.wheel_loader import MODELS
from coaria.robots.wheel_suspension import SUFFIX as SUSP_SUFFIX
from coaria.robots.wheel_suspension import add_wheel_suspension
from coaria.terrain.heightfield import BucketGeometry, BucketPose, HeightfieldTerrain


def truck_spill_sink(trucks: list, material, stats: dict, grains=None):
    """Terrain spill hook of the fleet: a spill over a truck bed goes into that bed's load
    (`spill_into_beds`), what misses a near one is counted in `stats["side_spill"]`.
    `grains`: optional spill hook of a rigid grain pool, for spills away from every truck."""
    def count(vol: float) -> None:
        stats["side_spill"] = stats.get("side_spill", 0.0) + vol

    def sink(out: float, geom: BucketGeometry, pose: BucketPose) -> float:
        return spill_into_beds(trucks, out, geom, pose, count, grains)
    return sink


def _new_pool_log() -> dict:
    """Per-episode grain pool log of the fleet: largest proxy tracking error and the first
    large ones, grains per truck bed, tool pose jumps and the grains carried over them,
    largest |dynamic_volume - active grain volume|."""
    return {"proxy_err_max_m": 0.0, "proxy_jumps": [], "to_bed": {}, "tool_jumps": 0,
            "carried": 0, "dynamic_err_max_m3": 0.0}


# "region" patches: largest T0 payload (m^3) of the tool that still lets its patch activate
# (`OwnSceneFleet._region_life`)
REGION_PAYLOAD_TOL = 1e-6


class OwnSceneFleet(FleetSimulator):
    """The four machines, their terrain and their pictures in one Genesis scene."""

    # held here, not read from a `MachineScene`
    terrain = scene = pool = exc_slot = pool_log = proxies = None
    frames = frame_stamps = cams = pipe = stats = t = t_ns = None

    def _make_machines(self) -> None:
        c = self.cfg
        self._built = False
        self._dbg: dict = {}
        self._dbg_T: dict = {}  # key -> transform each debug mesh was drawn with (marker_inplace)
        self._dbg_sig: dict = {}  # key -> (signature, T) of a debug mesh kept and only re-posed
        self.mirror = None  # RayTraceMirror (ray-traced preset), set after build
        self.frames, self.frame_stamps, self.cams = {}, {}, {}
        self._cam_frames = CameraFrames(self.frames, self.frame_stamps, c.render_mode)
        self.stats = {}
        spec = TRUCKS[c.truck]
        self.trucks = [DumpTruck(n, spec, r, self.material, relaxation=c.relaxation)
                       for n, r in self.routes.items()]
        self.drivers = [tr.driver for tr in self.trucks]
        grp = EXCAVATOR_GROUPS[c.excavator]
        exc_cfg = SiteConfig(machine=c.excavator, material=c.material,
                             terrain_origin=c.terrain_origin, terrain_size=c.terrain_size,
                             cell=c.cell, piles=(grp["pile"],), init_joints=dict(grp["init"]),
                             physics_hz=c.physics_hz, out_dir=str(self.out / "exc"),
                             motion=c.motion, resistance=c.resistance, relaxation=c.relaxation,
                             physical_params=c.physical_params.get("excavator"))
        exc_spec = site_machine(c.excavator)
        self.exc = make_site_unit(exc_cfg, exc_spec, exc_spec.kinematics(), self.material,
                                  {"machine": 0.0, "terrain": 0.0})
        self.exc_slot = _ToolSlot()
        lcfg = KinematicLoaderConfig(model=c.loader, start=LOADER_START)
        if self.physical:
            from coaria.backends.fleet_physical import PhysicalLoader
            self.loader = PhysicalLoader(lcfg, self.material, self.out / "loader",
                                         c.physical_params.get("loader"))
        else:
            self.loader = KinematicLoader(lcfg, self.material, self.out / "loader")
        self._init_granular()
        self._init_pool()
        self.pool = None
        self.pool_log = _new_pool_log()
        self._tool_prev: dict = {}

    def _restart(self) -> None:
        c = self.cfg
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               self.material, resistance=c.resistance, relaxation=c.relaxation)
        self.stats.clear()  # side_spill / rim_overflow of a previous episode
        for p in (EXC_PILE, LOADER_PILE):
            t.add_pile(p.center, p.radius, p.height, p.top_radius, p.length)
        t.spill_sink = truck_spill_sink(self.trucks, self.material, self.stats)
        self.terrain = t
        self.exc.reset(t)
        self.exc_slot = _ToolSlot()
        self.loader.reset()
        # the loader's payload and per-tool terrain state (sweep_dir, shove_hold, masks) of the
        # previous episode must not reach the new terrain
        self.loader.slot = _ToolSlot()
        if self.physical and self._built:  # the simulated excavator back at its start
            self.exc.restart()
        for tr in self.trucks:
            tr.reset()
        self.t_ns = 0
        self.t = 0.0
        self._tick = 0
        self._drawn_rev = -1
        self._cam_frames.discard()  # an image of the previous episode not read back (deferred)
        if self.particles:
            self._gspec.validate(t)
            if self.patch is not None:
                self._granular_reset()
        elif self.pool is not None:  # after the machines' reset (proxy poses)
            self._pool_attach()

    def total_volume(self) -> float:
        return (self.terrain.total_volume() + self.exc_slot.payload_volume
                + self.loader.slot.payload_volume + sum(tr.load.volume for tr in self.trucks))

    def step(self) -> None:
        """One control period: dispatch, policies, machines, terrain, then (if cameras) render."""
        c = self.cfg
        ticks = c.physics_hz // c.control_hz
        t0 = time.perf_counter()
        self.director.dispatch(self.t)
        exc_cmd, action = self.director.work(self.exc.state(), self.loader.observe(self.stamp()))
        self.exc.send(exc_cmd)
        self.loader.action = action
        for k in range(ticks):
            # gt.total_volume of the excavator is read after the last tick of the step, or after
            # every tick by an on_tick hook
            record_total = k == ticks - 1 or self.on_tick is not None
            t1 = time.perf_counter()
            for tr in self.trucks:
                tr.tick(self.dt, self.t)
            if self.physical:  # commands / terrain / reactions before the step
                self._tools_tick(record_total=False)
            if self.proxies and self.physical and self.particles:
                # at the simulated tool pose with the twist of the last tick (the
                # next pose is the step's), as the physical site machines
                from coaria.terrain.tool_plates import extrapolate_pose, orthonormalize
                T_now = self._proxy_targets()
                for name, px in self.proxies.items():
                    T = T_now[name].copy()
                    T[:3, :3] = orthonormalize(T[:3, :3])
                    px.drive(T, extrapolate_pose(self._T_prev[name], T), self.dt)
                self._T_prev = T_now
            elif self.proxies:  # tool proxies: pose of the last tick -> the current one
                self._drive_proxies()
            if self.pool is not None:
                tg = time.perf_counter()
                self.pool.apply_cohesion(self.dt)
                self.timing["grains"] += time.perf_counter() - tg
            self.scene.step()
            for tr in self.trucks:
                tr.sync()
            self.timing["trucks"] += time.perf_counter() - t1
            exc = self.exc
            if self.physical:  # read the simulated excavator and loader back
                exc.sync()
                if record_total:  # both tool slots are out: without the bucket loads
                    exc.gt.total_volume = self.terrain.total_volume()
                self.loader.sync()
            else:
                self._tools_tick(record_total)
            exc.t += self.dt
            if "loader" in self._gtools:
                self.loader.slot.swap_in(self.terrain)
                self._tool_life("loader", self.loader.edge)
                self.loader.slot.swap_out(self.terrain)
            if self.particles and self._tick % 5 == 0:  # terrain rate (20 Hz)
                tg = time.perf_counter()
                self._granular_refresh()
                self.timing["granular"] = self.timing.get("granular", 0.0) \
                    + time.perf_counter() - tg
            if self.pool is not None and self._tick % 5 == 0:  # terrain rate (20 Hz)
                tg = time.perf_counter()
                self._pool_update(5 * self.dt)
                self.timing["grains"] += time.perf_counter() - tg
            tc = time.perf_counter()
            self.clash.update(self.t + self.dt)
            self.timing["clash"] = self.timing.get("clash", 0.0) + time.perf_counter() - tc
            if self.on_tick is not None:
                self.on_tick(self)
            if self._tick % 5 == 0:
                for tr in self.trucks:
                    self._settle_load(tr)
            self._tick += 1
            self.t_ns += int(1e9) // c.physics_hz
            self.t = self.t_ns / 1e9
        self.timing["machines"] += time.perf_counter() - t0
        if c.cameras:
            self._render()

    def _tools_tick(self, record_total: bool) -> None:
        """Excavator and loader: command -> motion or actuator targets, and each tool on the
        shared terrain with its slot swapped in (the loader swaps its own). Kinematic: after the
        scene step, at the new poses. Dynamic: before it, at the poses of the last step; the
        reactions are applied and the support plates / boxes moved. record_total: refresh the
        excavator's gt.total_volume (a whole-grid sum) while its payload is on the terrain."""
        t, exc = self.terrain, self.exc
        self.exc_slot.swap_in(t)
        t.other_blocked = self.loader.slot.shove_blocked
        self._hook("excavator")
        exc.tick(self.dt, self.t_ns, t)
        t0 = time.perf_counter()
        # the whole grid at 20 Hz, here: it keeps out the cells the excavator's tool occupies
        # (its slot is in) and those the loader's bucket occupies while its shell shoves
        if self._tick % max(1, self.cfg.physics_hz // 20) == 0:
            t.relax(iterations=2)
        if self.physical:
            exc.support(t)
        exc.timing["terrain"] += time.perf_counter() - t0  # the unit added its own part
        if record_total:
            exc.gt.total_volume = t.total_volume()
        if self.particles:  # its cut / region patch
            self._tool_life("excavator", exc.edge)
        t.other_blocked = None
        self.exc_slot.swap_out(t)
        self._hook("loader")
        self.loader.tick(self.dt, self.t_ns, t)
        if self.physical:
            self.loader.support(t)
        self._hook(None)

    def _settle_load(self, tr) -> None:
        """Relax a truck's bed load; what falls over its walls goes onto the terrain."""
        v = settle_bed(tr, self.terrain, iterations=2, rate=0.3)
        if v > 0:
            for key in ("rim_overflow", f"rim_overflow_{tr.name}"):
                self.stats[key] = self.stats.get(key, 0.0) + v

    def _init_granular(self) -> None:
        """Validate the particle options (no Genesis import). Tools with tool "cut" get a
        `CutFeeder`; all share one particle patch whose domain is the box around their
        regions."""
        c = self.cfg
        self.particles = False
        self.patch = None
        self.proxies: dict = {}
        self.feeders: dict = {}
        self._lives: dict = {}
        self._gtools: dict = {}
        self._rspecs: dict = {}  # "region" tools: the GranularPatchSpec of their patch
        self._region_active: dict = {}
        self._gspec = None
        self.granular_log: dict = {"ledger_checks": 0, "ledger_errors": 0,
                                   "ledger_rel_err_max": 0.0, "ledger_first_errors": [],
                                   "held_max_m3": {}, "captured_m3": {}, "events": [],
                                   "proxy_err_max_m": 0.0, "proxy_jumps": [], "gpu_mem_mb": None,
                                   "region_activations": {}, "region_skipped": {},
                                   "region_blocked_payload_ticks": {},
                                   "region_converted_m3": {}}
        prof = c.granular
        if prof is None:
            return
        from coaria.terrain.granular_profile import GranularProfile
        if not isinstance(prof, GranularProfile):
            raise TypeError("FleetConfig.granular must be a GranularProfile or None")
        tools = {"excavator": prof.for_machine("excavator", "excavator"),
                 "loader": prof.for_machine("loader", "wheel_loader")}
        for tr in self.trucks:
            if prof.for_machine(tr.name, "dump_truck").bed != "t0":
                raise ValueError(f"fleet: bed {prof.for_machine(tr.name, 'dump_truck').bed!r} is "
                                 f"not offered ({tr.name}); the beds stay heightfield loads")
        self._gtools = {n: m for n, m in tools.items() if m.tool in ("cut", "region")}
        if not self._gtools:
            return
        if c.resistance != "simple" and self.physical \
                and any(m.tool == "region" for m in self._gtools.values()):
            raise ValueError(f"FleetConfig.resistance={c.resistance!r} with motion='dynamic' cannot "
                             "be combined with a tool 'region': the particles of the patch already "
                             "resist it")
        if prof.solver != "mpm":
            raise ValueError(f"fleet particles: solver must be 'mpm', got {prof.solver!r}")
        if c.device != "gpu":
            raise ValueError("fleet particles need device='gpu' (MPM on the CPU backend is far "
                             "below real time, docs/granular_entities.md §4)")
        from coaria.backends.genesis_granular import granular_vis_note, vis_for_renderer
        # the ray tracer draws the surface reconstructed from the particles
        note = granular_vis_note(c.granular_vis, vis_for_renderer(c.granular_vis,
                                                                  self.quality.renderer))
        if note:
            warnings.warn(note, stacklevel=3)
        if c.granular_vis not in ("particle", "levelset"):
            raise ValueError("granular_vis must be 'particle' or 'levelset'")
        if c.granular_substeps < 1:
            raise ValueError("granular_substeps must be >= 1")
        from coaria.backends.genesis_granular import (
            check_tool_width,
            resolve_budget,
            resolve_grid_density,
        )
        from coaria.terrain.granular_profile import resolve_mpm_substeps
        for name in self._gtools:  # a bucket narrower than 3 particles cannot hold them
            model = c.excavator if name == "excavator" else c.loader
            check_tool_width(model, self._tool_width(name), prof.psize, name)
        # the profile resolves an omitted grid density (0.5 / psize); checked here again
        gd = resolve_grid_density(prof.psize, prof.grid_density)
        # raised to the MPM stability bound of the profile's grid (e.g. 10 at grid_density 20)
        self._substeps = resolve_mpm_substeps(self.dt, gd, c.granular_substeps, "genesis_fleet")
        from coaria.terrain.granular import GranularPatchSpec
        from coaria.terrain.granular_lifecycle import PatchLifecycle, PatchTrigger
        z0, z1 = c.granular_z
        # budget 0: 32768 particles of 0.05 m scaled to the same volume at psize
        budget = resolve_budget(prof.psize, prof.budget)
        # "region" patches: each sized to an equal share of the budget (the activation also
        # checks the free slots, the cut tools use the same patch)
        n_reg = sum(m.tool == "region" for m in self._gtools.values())
        regs = {}
        for n, m in self._gtools.items():
            r = c.granular_regions.get(n)
            if r is None:
                r = (default_region_patch(c, n, budget // max(n_reg, 1), prof.psize)
                     if m.tool == "region" else default_granular_region(c, n))
            regs[n] = tuple(float(v) for v in r)
        box = (min(r[0] for r in regs.values()), min(r[1] for r in regs.values()),
               max(r[2] for r in regs.values()), max(r[3] for r in regs.values()))
        self._gspec = GranularPatchSpec("mpm", box, float(z0), float(z1), prof.psize, budget)
        self._gspec.validate()
        self._gprof = prof
        self._gregions = regs
        self._rspecs = {n: GranularPatchSpec("mpm", regs[n], float(z0), float(z1), prof.psize,
                                             budget)
                        for n, m in self._gtools.items() if m.tool == "region"}
        self._region_active = {n: False for n in self._rspecs}
        # cut: arm the cut while the edge is in the machine's region and below the ceiling;
        # region: the patch while the edge is in it, 2 s before the next one (as genesis_wl)
        self._lives = {n: PatchLifecycle(PatchTrigger(
            r, float(z1) - 0.3, 2.0 if n in self._rspecs else 0.0, "edge_in_region"))
            for n, r in regs.items()}
        self.particles = True

    def _granular_opts(self):
        from coaria.backends.genesis_granular import GranularOptions
        c = self.cfg
        # the box IS the particle domain (margin 0); the trucks keep their rigid collision
        from coaria.backends.genesis_granular import vis_for_renderer
        return GranularOptions(kind="mpm", grid_density=self._gprof.grid_density,
                               vis=vis_for_renderer(c.granular_vis, self.quality.renderer),
                               vis_requested=c.granular_vis, renderer=self.quality.renderer,
                               margin=0.0, rigid_collision=True)

    def _tool_geom(self, name: str):
        return (self.exc if name == "excavator" else self.loader).tool_geometry

    def _tool_width(self, name: str) -> float:
        """Bucket width of a fleet tool from the config's models (the same specs as
        `_tool_geom`; usable before the machines exist)."""
        c = self.cfg
        if name == "excavator":
            return float(site_machine(c.excavator).tool.geometry.width)
        return float(MODELS[c.loader].bucket.width)

    def _proxy_targets(self) -> dict:
        """World pose of every tool that has a proxy (particle tools, or both tools with the
        grain pool)."""
        return {name: self._tool_T(name) for name in ("excavator", "loader")
                if name in self.proxies}

    def _drive_proxies(self) -> None:
        """Every proxy from its tool's pose of the last tick to the current one over the coming
        step; with the grain pool a pose jump carries the grains in the bucket."""
        T_now = self._proxy_targets()
        drive_proxies(self.proxies, self._T_prev, T_now, self.dt, jump_speed=POOL_JUMP_SPEED,
                      carry=None if self.pool is None else self._carry_grains)
        self._T_prev = T_now

    def _gtool_targets(self) -> dict:
        """World pose of every particle tool (with or without a proxy: the physical loader
        couples itself)."""
        return {name: self._tool_T(name) for name in ("excavator", "loader")
                if name in self._gtools}

    def _tool_T(self, name: str) -> np.ndarray:
        """World pose of a tool's link (the excavator's bucket, the loader's bucket)."""
        return (self.exc if name == "excavator" else self.loader).tool_T()

    def _add_granular_entities(self) -> None:
        from coaria.backends.genesis_granular import GenesisParticlePatch, in_domain
        from coaria.backends.genesis_tool_proxy import ToolProxy
        from coaria.terrain import tool_plates as TP
        from coaria.terrain.granular_lifecycle import CutFeeder
        sp, go = self._gspec, self._granular_opts()
        self.patch = GenesisParticlePatch(self.scene, sp, go, self.material)
        self.patch.want_overlay = False  # the sync cameras draw the particles themselves
        pdir = self.out / "proxy"
        for name, m in self._gtools.items():
            geom = self._tool_geom(name)
            # the physical loader's own hollow bucket couples with the particles (as
            # genesis_wl's physical dig): no proxy
            if not (self.physical and name == "loader"):
                self.proxies[name] = ToolProxy(self.scene, TP.bucket_plates(geom),
                                               f"{name}_proxy", pdir, visible=False,
                                               body="meshset")
            if m.tool == "cut":
                self.feeders[name] = CutFeeder(
                    self.patch, geom, m.spawn,
                    lambda p: in_domain(p, sp, go) & (p[:, 2] < sp.z_hi))
        if "excavator" in self._rspecs:  # T0 bucket off inside its active patch (as the site)
            life, exc = self._lives["excavator"], self.exc
            exc.tool_off = lambda: (self._region_active["excavator"]
                                    and life.trigger.inside(exc.edge))

    def _granular_post_build(self) -> None:
        """Proxies / patch after scene.build(); the particle kernels compile now (the trucks
        are not placed yet: the warm-up ends with a scene reset)."""
        import subprocess
        for px in self.proxies.values():
            px.post_build()
        self.patch.post_build()
        T = self._proxy_targets()
        self.patch.warmup_begin()
        for _ in range(20):
            for name, px in self.proxies.items():
                px.drive(T[name], T[name], self.dt)
            self.scene.step()
        self.scene.reset()
        self.patch.reset()
        for px in self.proxies.values():
            px.stats.update(drives=0, drive_ms=0.0)
            px._cmd_next = None
        self._granular_reset()
        try:
            out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used",
                                  "--format=csv,noheader,nounits"], capture_output=True,
                                 text=True, timeout=10, check=False).stdout
            self.granular_log["gpu_mem_mb"] = float(out.strip().splitlines()[0])
        except (OSError, ValueError, IndexError, subprocess.SubprocessError) as e:
            self.granular_log["gpu_mem_mb"] = f"unavailable: {e}"

    def _granular_reset(self) -> None:
        self.patch.reset()
        for fd in self.feeders.values():
            fd.reset(self.terrain)
        for n in self._region_active:
            self._region_active[n] = False
        for life in self._lives.values():
            life.reset()
        self._T_prev = self._proxy_targets()

    def _hook(self, name: str | None) -> None:
        """Point the shared terrain's cut sink at this tool's feeder (armed) or at nobody; with
        the grain pool, at the pool with this tool as the owner of what it spawns."""
        t = self.terrain
        if self.pool is not None:
            t.cut_sink = self._pool_cut if name else None
            if name:
                self.pool.set_owner(POOL_OWNERS[name])
            return
        fd = self.feeders.get(name) if name else None
        if fd is not None and fd.armed:
            t.cut_sink, t.cut_exclusive, fd._terrain = fd.sink, True, t
        else:
            t.cut_sink, t.cut_exclusive = None, False

    def _hold_fn(self, name: str, T: np.ndarray):
        from coaria.terrain.granular import bucket_hold_mask
        from coaria.terrain.granular_profile import hold_tol
        R, o = T[:3, :3], T[:3, 3]
        geom, tol = self._tool_geom(name), hold_tol(self._gspec.psize)
        rep = float(self.material.repose_angle_deg)
        return lambda p: bucket_hold_mask((p - o) @ R, geom, tol, rep, R[2, :])

    def _tool_life(self, name: str, edge: np.ndarray) -> None:
        """Arm / disarm one tool's cut, or activate / release its region patch (its tool slot
        is swapped in: the disarm / release puts the held particles into this tool's T0
        payload)."""
        if name in self._rspecs:
            self._region_life(name, edge)
            return
        fd = self.feeders.get(name)
        if fd is None:
            return
        t = self.terrain
        act = self._lives[name].tick(self.dt, edge, fd.armed,
                                     gate=lambda: t.payload_volume < 1e-9)
        if act == "activate":
            fd.arm(t)
            self.granular_log["events"].append((round(self.t, 2), name, "arm"))
        elif act == "release":
            T = self._tool_T(name)
            rel = fd.disarm(t, self._hold_fn(name, T))
            self.granular_log["events"].append((round(self.t, 2), name, "disarm",
                                                round(rel.to_payload, 4)))
        t.cut_sink, t.cut_exclusive = None, False

    def _region_life(self, name: str, edge: np.ndarray) -> None:
        """"region" scheme: when the edge enters the patch (no T0 payload, material in the patch,
        enough free slots) the T0 columns of the patch become particles at rest; when it leaves
        (or nears the ceiling) the particles this bucket holds become its T0 payload and the
        other particles inside the patch go to the cell under them (`release_selected`)."""
        t, life = self.terrain, self._lives[name]
        lg = self.granular_log

        def gate() -> bool:
            # the T0 dump leaves a residue that decays geometrically (3e-8 m^3 after a
            # backhoe dump, first run 2026-12-09): with the 1e-9 of the cut gate every later
            # cycle silently stayed T0. 1e-6 m^3 (1 cm^3) still keeps T0 payload and particles
            # apart in practice; ticks blocked by a payload are counted.
            if t.payload_volume >= REGION_PAYLOAD_TOL:
                lg["region_blocked_payload_ticks"][name] = \
                    lg["region_blocked_payload_ticks"].get(name, 0) + 1
                return False
            need = self._rspecs[name].required(t)
            if need > self.patch.free_slots():
                lg["region_skipped"][name] = lg["region_skipped"].get(name, 0) + 1
                return False
            return need > 0
        act = life.tick(self.dt, edge, self._region_active[name], gate=gate)
        if act == "activate":
            self._region_activate(name)
        elif act == "release":
            self._region_release(name)

    def _region_activate(self, name: str) -> None:
        from coaria.backends.genesis_granular import in_domain
        from coaria.terrain.granular import columns_to_particles, particles_to_columns
        t, pt, sp = self.terrain, self.patch, self._rspecs[name]
        t0 = time.perf_counter()
        conv = columns_to_particles(t, sp)  # gate: fits the free slots (raises otherwise)
        ok = in_domain(conv.pos, self._gspec, self._granular_opts()) \
            & (conv.pos[:, 2] < self._gspec.z_hi)
        if not ok.all():  # outside the solver box: straight back to their columns
            particles_to_columns(t, conv.pos[~ok], sp.psize)
        n = pt.spawn(t, conv.pos[ok], None) if ok.any() else 0
        self._region_active[name] = True
        lg = self.granular_log
        lg["region_activations"][name] = lg["region_activations"].get(name, 0) + 1
        lg["region_converted_m3"][name] = lg["region_converted_m3"].get(name, 0.0) \
            + n * sp.psize ** 3
        lg["events"].append((round(self.t, 2), name, "activate", n,
                             round((time.perf_counter() - t0) * 1e3, 1)))

    def _region_release(self, name: str) -> None:
        T = self._gtool_targets()
        hold = self._hold_fn(name, T[name])
        others = [self._hold_fn(n, T[n]) for n in self._gtools if n != name]
        x0, y0, x1, y1 = self._gregions[name]

        def select(p: np.ndarray) -> np.ndarray:
            m = (p[:, 0] >= x0) & (p[:, 0] <= x1) & (p[:, 1] >= y0) & (p[:, 1] <= y1)
            for h in others:
                m &= ~h(p)
            return m | hold(p)
        rel = self.patch.release_selected(self.terrain, select, hold)
        self._region_active[name] = False
        self.granular_log["events"].append(
            (round(self.t, 2), name, "release", round(rel.to_payload, 4),
             round(rel.to_ground, 4), round(rel.to_outside, 4)))

    def _granular_refresh(self) -> None:
        """Terrain rate: particles in a truck bed join its load, particles that reached the T0
        surface go back into it, then the in-tool volumes; ledger check."""
        from coaria.terrain.granular_lifecycle import (
            particles_to_vessel,
            to_frame,
            vessel_hold_mask,
        )
        from coaria.terrain.granular_profile import hold_tol
        pt, t, ps = self.patch, self.terrain, self._gspec.psize
        tol = hold_tol(ps)
        T = self._gtool_targets()
        holds = {n: self._hold_fn(n, T[n]) for n in self._gtools}
        # the particles of an active "region" patch stay particles while it is active (they
        # rest on the solver floor, T0 there is only the remainder): not merged
        boxes = [self._gregions[n] for n, a in self._region_active.items() if a]

        def held(p: np.ndarray) -> np.ndarray:
            m = np.zeros(len(p), bool)
            for h in holds.values():
                m |= h(p)
            for x0, y0, x1, y1 in boxes:
                m |= (p[:, 0] >= x0) & (p[:, 0] <= x1) & (p[:, 1] >= y0) & (p[:, 1] <= y1)
            return m
        lg = self.granular_log
        if pt.state == "active":
            pos = pt.read_positions()
            for tr in self.trucks:
                box = (tr.load.box_x, tr.load.box_y, tr.load.floor)
                Ttr = tr.T

                def in_bed(p, Ttr=Ttr, box=box):
                    return vessel_hold_mask(p, Ttr, box, height=2.5, tol=tol) & ~held(p)

                def sink(q, tr=tr, Ttr=Ttr):
                    return particles_to_vessel(tr.load, to_frame(q, Ttr), ps)
                idx_before = pt.n_active
                n = pt.capture(t, in_bed, sink, pos=pos)
                if n:
                    keep = np.ones(idx_before, bool)
                    fin = np.isfinite(pos).all(axis=1)
                    m = np.zeros(idx_before, bool)
                    m[fin] = in_bed(pos[fin])
                    keep &= ~m
                    pos = pos[keep]
                    lg["captured_m3"][tr.name] = lg["captured_m3"].get(tr.name, 0.0) + n * ps ** 3
            pt.merge(t, held)
        if pt.state == "active":
            pt.update(t, held)
            pos = pt._pos if pt._pos is not None else np.empty((0, 3))
            for n_ in self._gtools:
                v = float(holds[n_](pos).sum()) * ps ** 3 if len(pos) else 0.0
                if n_ in self.feeders:
                    self.feeders[n_].held_volume = v
                lg["held_max_m3"][n_] = max(lg["held_max_m3"].get(n_, 0.0), v)
            check_proxies(self.proxies, lg, self.t)
        else:
            for fd in self.feeders.values():
                fd.held_volume = 0.0
        for fd in self.feeders.values():
            fd.pending = 0.0
        self._ledger_check()

    def _ledger_check(self) -> None:
        lg = self.granular_log
        errs = self.patch.check(self.terrain)
        tot = self.total_volume()
        rel = abs(tot - self.v0) / max(self.v0, 1e-12)
        lg["ledger_checks"] += 1
        lg["ledger_rel_err_max"] = max(lg["ledger_rel_err_max"], rel)
        if rel > 1e-9:
            errs = errs + [f"total {tot:.9g} != initial {self.v0:.9g}"]
        if errs:
            lg["ledger_errors"] += 1
            if len(lg["ledger_first_errors"]) < 5:
                lg["ledger_first_errors"].append((round(self.t, 2), errs))

    def granular_summary(self) -> dict | None:
        """Particle statistics for the run report (None without particles)."""
        if not self.particles:
            return None
        from coaria.backends.genesis_granular import particle_domain
        lo, hi = particle_domain(self._gspec, self._granular_opts())
        schemes = {n: m.tool for n, m in self._gtools.items()}
        # the scheme of the run for the demo tables (scripts/video_coverage.py): "region" when
        # a tool uses a region patch, else "cut"; per tool in "schemes"
        out = {"kind": "mpm", "psize": self._gspec.psize,
               "scheme": "region" if "region" in schemes.values() else "cut",
               "schemes": schemes, "profile": self._gprof.to_dict(), "tools": sorted(self._gtools),
               "regions": {k: list(v) for k, v in self._gregions.items()},
               "domain": [list(map(float, lo)), list(map(float, hi))],
               "substeps": self._substeps, "mpm_substeps_requested": self.cfg.granular_substeps,
               "mpm_substeps_used": self._substeps, **self.granular_log}
        if self.patch is not None:
            out["patch"] = self.patch.summary()
            out["proxies"] = [px.summary() for px in self.proxies.values()]
        return out

    def _add_pool_entities(self) -> None:
        from coaria.terrain import tool_plates as TP
        for name in POOL_OWNERS:
            if name == "loader" and self.physical:  # the grains hit its hollow bucket itself
                continue
            self.proxies[name] = add_tool_proxy(
                self.scene, TP.bucket_plates(self._tool_geom(name)), f"{name}_proxy",
                self.out / "proxy")
        self.pool = add_proxy_grain_pool(self, self.n_grains, generic_opening=True)
        add_pool_shelf(self.scene)

    def _pool_post_build(self) -> None:
        """After scene.build(), before the trucks are placed (the warm-up resets the scene)."""
        warm_up_pool(self.scene, self.proxies.values(), self.pool, x=3.0, y=-12.0)
        self._pool_attach()

    def _pool_attach(self) -> None:
        """Pool state and hooks for the current terrain (reset / after the build)."""
        if not hasattr(self.pool, "links"):  # reset() before the build: attached after it
            return
        t = self.terrain
        attach_pool(self.pool, t,
                    cut_sink=t.cut_sink,  # unchanged: `_hook` sets it around each tool's step
                    spill_sink=truck_spill_sink(self.trucks, self.material, self.stats,
                                                grains=self._pool_spill),
                    vessel_sink=self._grain_to_bed, payload_sink=self._grain_to_payload)
        self.pool_log = _new_pool_log()
        self._tool_prev = {}
        self._T_prev = self._proxy_targets()

    def _pool_cut(self, dv: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Terrain cut sink with the pool: GrainPool.cut_sink without a pose-jump velocity."""
        return self.pool.cut_sink(dv, geom, _calm_pose(pose))

    def _pool_spill(self, out: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Grain hook of truck_spill_sink: GrainPool.spill_sink without a pose-jump velocity."""
        return self.pool.spill_sink(out, geom, _calm_pose(pose))

    def _carry_grains(self, name: str, T_a: np.ndarray, T_b: np.ndarray) -> np.ndarray:
        """A tool pose jump (faster than POOL_JUMP_SPEED): move the grains that are inside
        this tool's bucket at T_a rigidly to T_b (positions only, velocities kept) and return
        T_b. `drive_proxy` itself puts the proxy at T_b this tick (no velocity spike). Every
        active grain in the bucket is carried, whichever tool spawned it: the proxy is re-posed
        through whatever it holds."""
        lg = self.pool_log
        lg["tool_jumps"] += 1
        lg["carried"] += carry_grains(self.scene.sim.rigid_solver, self.pool,
                                     self._tool_geom(name), T_a, T_b)
        return T_b

    def _tool_slot(self, owner: int) -> _ToolSlot:
        return self.exc_slot if owner == POOL_OWNERS["excavator"] else self.loader.slot

    def _grain_to_payload(self, owner: int, vol: float) -> None:
        """GrainPool.payload_sink: grains that settled in a bucket join that tool's payload."""
        self._tool_slot(owner).payload_volume += vol

    def _grain_to_bed(self, p: np.ndarray, vol: float) -> bool:
        """GrainPool.vessel_sink: a grain that came to rest / landed over a truck bed joins that
        truck's load."""
        tr = grain_into_bed(self.trucks, p, vol)
        if tr is None:
            return False
        tb = self.pool_log["to_bed"]
        tb[tr.name] = tb.get(tr.name, 0) + 1
        return True

    def _pool_update(self, dt: float) -> None:
        """Terrain rate: merge grains (payload of their owner / truck bed / terrain), proxy
        tracking error, dynamic-volume ledger of the pool."""
        tools = {}
        for name, o in POOL_OWNERS.items():
            T = self._tool_T(name)
            geom = self._tool_geom(name)
            # cutting-edge velocity, as genesis_wl and the terrain hooks give the pool
            pose, self._tool_prev[name] = tool_pose(geom, T[:3, 3], T[:3, :3],
                                                    self._tool_prev.get(name), dt)
            tools[o] = (geom, pose)
        self.pool.update_tools(tools, dt)
        lg = self.pool_log
        check_proxies(self.proxies, lg, self.t)
        lg["dynamic_err_max_m3"] = max(lg["dynamic_err_max_m3"],
                                       abs(self.terrain.dynamic_volume - self.pool.active_volume))

    def pool_summary(self) -> dict | None:
        """Grain pool statistics for the run report (None without a pool)."""
        if self.pool is None:
            return None
        p = self.pool
        names = {o: n for n, o in POOL_OWNERS.items()}
        return {"n": p.n, "grain_cohesion": self.cfg.grain_cohesion, "stats": dict(p.stats),
                "by_tool": {names[o]: dict(v) for o, v in p.owner_stats.items()},
                "active_end": int(p.active.sum()), "cohesion_wall_s": p.cohesion_wall_s,
                **{k: v for k, v in self.pool_log.items()},
                "proxies": [px.summary() for px in self.proxies.values()]}

    def _build(self) -> None:
        import genesis as gs
        c = self.cfg
        if not getattr(gs, "_initialized", False):
            gs.init(backend=gs.gpu if self.particles else gs.cpu, logging_level="warning",
                    seed=c.seed)
        _disable_marker_xray()
        extra = {}
        if self.particles:
            from coaria.backends.genesis_granular import solver_scene_kwargs
            extra = solver_scene_kwargs(self._gspec, self._granular_opts())
        # grains: room for their contacts (genesis_wl's bound); T0 only: Genesis' default
        pairs = {"max_collision_pairs": max(300, 12 * self.n_grains)} if self.n_grains else {}
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(
                dt=self.dt, substeps=self._substeps if self.particles else 2),
            **extra,
            # trucks: wheels hang from suspension hubs, never collide with their own chassis
            rigid_options=gs.options.RigidOptions(enable_self_collision=False, **pairs),
            vis_options=vis_options(self.quality),
            **scene_kwargs(self.quality, nyx=True),
            show_viewer=False)
        from coaria.backends import scene_assets as A
        ctr = (c.terrain_origin[0] + c.terrain_size[0] / 2,
               c.terrain_origin[1] + c.terrain_size[1] / 2)
        if c.scenery:
            add_quarry_collision(self.scene, ctr, c.seed, field=c.scenery_field)
        else:
            self.scene.add_entity(gs.morphs.Plane())
        # kinematic excavator and loader: drawn, not simulated, no collision. Physical: the
        # excavator is drawn the same way, posed from its simulated crawler; the
        # loader is genesis_wl's physical machine, drawn itself
        exc_urdf = self.exc.spec.urdf_path(self.out / "urdf")
        self.exc_robot = self.scene.add_entity(gs.morphs.URDF(file=str(exc_urdf), fixed=True),
                                               material=gs.materials.Kinematic())
        if self.physical:
            pp = self.exc.cfg.physical_params
            if pp is None and c.scenery:
                # the quarry ground is a collision heightfield: sphere-pair rollers (a cylinder
                # shakes on it)
                from dataclasses import replace

                from coaria.backends.site_physical import crawler_params
                pp = replace(crawler_params(self.exc.spec.name), roller_shape="sphere_pair")
            self.exc.add_entities(self.scene, gs, self.out / "exc", pp, self.particles)
            lp = "loader" in self._gtools  # its bucket couples with the particles
            self.loader.add_entities(self.scene, gs, hollow_bucket=bool(self.n_grains) or lp,
                                     particles=self.particles, couple=lp)
            self.wl_robot = None
        else:
            self.wl_robot = self.scene.add_entity(gs.morphs.URDF(file=str(self.loader.urdf),
                                                                 fixed=True),
                                                  material=gs.materials.Kinematic())
        truck_urdf_path = self.out / "urdf" / "dump_truck.urdf"
        _write_atomic(truck_urdf_path, truck_urdf(self.trucks[0].spec,
                                                  suspension=self.trucks[0].suspension))
        # with particles the trucks do not couple with them: what falls into a bed joins its
        # heightfield load (`_granular_refresh`), the bed geometry is not a particle wall
        tmat = ({"needs_coup": False} if self.particles else {})
        truck_ents = [self.scene.add_entity(gs.morphs.URDF(file=str(truck_urdf_path),
                                                           visualization=False,
                                                           links_to_keep=["payload"]),
                                            material=gs.materials.Rigid(friction=1.0, **tmat))
                      for _ in self.trucks]
        if self.physical:  # the physical excavator's work-link colliders meet the trucks and
            # the loader (contact bit, site_physical.set_tool_masks; docs/contacts.md)
            from coaria.backends.site_physical import add_tool_affinity
            for ent in truck_ents:
                add_tool_affinity(ent)
            add_tool_affinity(self.loader.entity)
        if self.particles:
            self._add_granular_entities()
        elif self.n_grains:
            self._add_pool_entities()
        # CAD truck bodies (about 1e5 faces): kinematic URDF entities posed every frame; a debug
        # mesh re-drawn on every move leaks renderer memory (2026-12-06: OOM in the 4-camera run)
        self._truck_ents = {}
        if self.trucks[0].spec.name == "cad_truck":
            # display copy with a prismatic joint above each wheel: the wheels follow the
            # suspension travel and the rotation of the simulated (box and cylinder) truck
            from coaria.robots.cad_models import cad_model, urdf_text
            text = urdf_text(cad_model("cad_truck"))
            cad_urdf = self.out / "urdf" / "cad_truck_susp.urdf"
            _write_atomic(cad_urdf, add_wheel_suspension(
                text, [f"{w}_joint" for w in CAD_TRUCK_WHEELS]))
            self._truck_ents = {tr.name: self.scene.add_entity(
                gs.morphs.URDF(file=str(cad_urdf), fixed=True),
                material=gs.materials.Kinematic()) for tr in self.trucks}
        self._truck_mesh = {tr.name: A.truck_mesh(tr.spec)
                            for tr in self.trucks if tr.name not in self._truck_ents}
        static = self._static_meshes(ctr)
        nyx = self.quality.renderer == "nyx"
        if nyx:
            from coaria.backends.nyx_mirror import NyxMirror, add_nyx_camera
            # static meshes, truck bodies, every terrain cell, room for the four loads
            self.mirror = NyxMirror(
                sum(len(m.faces) for m in [*(m for _, m in static), *self._truck_mesh.values()]
                    if m is not None) + 2 * self.terrain.nx * self.terrain.ny + 50_000,
                self.out / "nyx")
            self.cams = {n: add_nyx_camera(
                self.scene, self.quality, render_res(self.quality, c.camera_res),
                self._ego[n].vfov_deg if n in self._ego else 55, far=600.0) for n in c.cameras}
        else:
            self.cams = {n: self.scene.add_camera(res=render_res(self.quality, c.camera_res),
                                                  pos=(0, -15, 5),
                                                  lookat=(0, 0, 1),
                                                  fov=self._ego[n].vfov_deg if n in self._ego else 55,
                                                  far=600,
                                                  **camera_kwargs(self.quality))
                         for n in c.cameras}
        with self.mirror.building() if nyx else nullcontext():
            self.scene.build()
        if self.particles:  # before the trucks are placed: the warm-up resets the scene
            self._granular_post_build()
        elif self.pool is not None:
            self._pool_post_build()
        for tr, ent in zip(self.trucks, truck_ents, strict=True):
            tr.attach(ent)
        if self.physical:  # after the pool warm-up's scene reset, as the trucks
            self.exc.post_build()
            self.loader.post_build()
            if self.pool is not None or self.particles:  # the proxy starts at the simulated
                self._T_prev = self._proxy_targets()     # excavator's tool
        self._dofs = {}
        for key, ent in (("exc", self.exc_robot), ("wl", self.wl_robot)):
            if ent is None:
                continue
            self._dofs[key] = ([j.name for j in ent.joints if j.n_dofs],
                               [j.dofs_idx_local[0] for j in ent.joints if j.n_dofs])
        rng = np.random.default_rng(c.seed + 3)
        if not nyx:
            self.mirror = make_mirror(self.scene, self.quality)
        for key, m in static:
            self._replace(key, m)
        self._noise = rng.normal(0, 1, self.terrain.height.shape)
        self._fnoise = (fractal_noise(self.terrain.height.shape, np.random.default_rng(c.seed + 11))
                        if self.quality.terrain_detail else None)
        self._h0 = self.terrain.height.copy()
        self.pipe = CameraPipeline(self.quality, c.cameras, c.seed, res=c.camera_res)
        if c.cameras:
            from coaria.rendering.payload_heap import warm_up as warm_up_payload_heap
            warm_up_payload_heap()  # payload heap kernels: at setup, not at the first draw
        self._tiles = A.TerrainTiles(self.terrain.height.shape)
        self._truck_drawn = {}
        self._built = True

    def _replace(self, key: str, mesh, T=None) -> None:
        self._dbg_sig.pop(key, None)
        draw_mesh(self.scene, self.mirror, self._dbg, self._dbg_T, key, mesh, T)

    def _place(self, key: str, same, build, T: np.ndarray) -> None:
        """Draw the debug mesh `key` at `T` or only move it (`scene_draw.place_mesh`)."""
        place_mesh(self.scene, self.mirror, self._dbg, self._dbg_T, self._dbg_sig, key, same,
                   build, T, self._replace)

    def _pose_cad_truck(self, tr, ent, T: np.ndarray) -> None:
        """CAD truck display from the simulated truck: chassis pose, wheel angles and the
        suspension travel (display q = simulated q - design compression; the CAD geometry is the
        design ride height)."""
        if not hasattr(self, "_cad_truck_dofs"):
            names = {j.name: j.dofs_idx_local[0] for j in ent.joints if j.n_dofs}
            self._cad_truck_dofs = (
                [names[f"{w}_joint"] for w in CAD_TRUCK_WHEELS],
                [names[f"{w}_joint{SUSP_SUFFIX}"] for w in CAD_TRUCK_WHEELS])
        spin_idx, susp_idx = self._cad_truck_dofs
        q, idx = cad_truck_wheel_q(tr, spin_idx, susp_idx)
        return ent, q, idx, T

    def _pose_robot(self, key: str, ent, q: dict, T: np.ndarray):
        names, idx = self._dofs[key]
        return ent, [q.get(n, 0.0) for n in names], idx, T

    def _render(self) -> None:
        if not self._built:
            self._build()
        t0 = time.perf_counter()
        t = self.terrain
        poses = [self._pose_robot("exc", self.exc_robot, self.exc.display_q(),
                                  self.exc.base_T())]
        if self.wl_robot is not None:  # (physical: the simulated loader is drawn itself)
            poses.append(self._pose_robot("wl", self.wl_robot, self.loader.display_q(),
                                          self.loader.base_T()))
        if t.revision != self._drawn_rev:
            for key, mesh in terrain_tile_meshes(  # only changed tiles are re-uploaded
                    t, self._tiles, self.material.color, noise=self._noise, noise_amp=0.05,
                    pile_height=2.0, shade=(0.8, 0.25), detail=self.quality.terrain_detail,
                    h0=self._h0, fnoise=self._fnoise):
                self._replace(key, mesh)
            self._drawn_rev = t.revision
        # bucket contents (the material inside the bucket; drawn in the bucket frame)
        for key, slot, geom, T in (
                ("pay_exc", self.exc_slot, self.exc.tool_geometry, self.exc.tool_T()),
                ("pay_wl", self.loader.slot, self.loader.tool_geometry, self.loader.tool_T())):
            if slot.payload_volume > 0.005:
                # heap (rough top, repose across the width), not an extruded prism; its shape
                # depends on the volume and on the world up in the bucket frame alone, so it is
                # rebuilt when one of them changed (PAYLOAD_REBUILD), else only moved
                v, up = slot.payload_volume, T[2, :3].copy()

                def build(T=T, geom=geom, v=v, up=up):
                    return payload_mesh(t, geom, BucketPose(T[:3, 3], T[:3, :3]), v,
                                        self.material.color, side_gap=0.08,
                                        shrink=0.95), (v, up)
                self._place(key, lambda s, v=v, up=up: payload_same(s, v, up), build, T)
            else:
                self._replace(key, None)
        for tr in self.trucks:
            T = tr.T
            # a truck that has left stays at the end of its route (still in view)
            moved = self._truck_drawn.get(tr.name) is None or \
                not np.allclose(self._truck_drawn[tr.name][0], T)
            if tr.name in self._truck_ents:  # every frame: wheels turn and move on their springs
                poses.append(self._pose_cad_truck(tr, self._truck_ents[tr.name], T))
            elif moved:
                self._place(tr.name, lambda s: True,
                            lambda tr=tr: (self._truck_mesh[tr.name], None), T)
            h = tr.load.hf
            if moved or self._truck_drawn[tr.name][1] != h.revision:
                if (h.height - h.base).max() > 0.01:
                    def build(tr=tr, rev=h.revision):
                        return bed_load_mesh(tr.load, self.material.color, shade=(0.82, 0.25),
                                             full_depth=1.2), rev
                    # the same load moved with its truck: only re-posed
                    self._place(tr.name + "_load", lambda s, r=h.revision: s == r, build, T)
                self._truck_drawn[tr.name] = (T.copy(), h.revision)
        pose_entities(poses)
        if self.pool is not None:
            if self.quality.renderer != "nyx":
                self.pool.show_active()
            elif self.cfg.hide_parked_grains:
                self.mirror.hide(e for e, on in zip(self.pool.entities, self.pool.active,
                                                    strict=True) if not on)
        t1 = time.perf_counter()
        cf = self._cam_frames
        # one current GL context for all the cameras of the tick (gl_context)
        with gl_context.holding(self.cams.values()):
            cf.begin(self.pipe)  # deferred: the images of the previous camera tick
            nyx = self.quality.renderer == "nyx"
            if nyx:  # draws all its cameras at the first read: all are posed before it
                for name, cam in self.cams.items():
                    self._set_camera_pose(name, cam)
            for k, (name, cam) in enumerate(self.cams.items()):
                if not nyx:
                    self._set_camera_pose(name, cam)
                # the scene is never stepped: force the renderer to re-read the entity poses.
                # acquisition time: the state just drawn
                cf.render(self.pipe, name, cam, self.t_ns, force_render=k == 0)
            cf.end(self.pipe)
        self.timing["vis"] += t1 - t0
        self.timing["render"] += time.perf_counter() - t1

    def _set_camera_pose(self, name: str, cam) -> None:
        pos, look, *up = self.camera_pose(name)
        cam.set_pose(pos=np.asarray(pos, float), lookat=np.asarray(look, float),
                     up=tuple(up[0]) if up else (0.0, 0.0, 1.0))

    def flush_render(self) -> int:
        """Read back the images still pending (render_mode "deferred": the last camera tick of a
        run) into `frames`; the number read (0 in sync mode)."""
        if not self._built:
            return 0
        t = time.perf_counter()
        with gl_context.holding(self.cams.values()):
            n = self._cam_frames.flush(self.pipe)
        self.timing["render"] += time.perf_counter() - t
        return n


__all__ = ["OwnSceneFleet", "truck_spill_sink"]
