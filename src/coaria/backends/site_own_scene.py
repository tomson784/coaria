"""`SiteSimulator` with a Genesis scene of its own (`OwnSceneSite`), for what `machine_scene` does
not offer: the EXPERIMENTAL particle mode, the GPU backend, the ray tracer and Nyx. The scene holds
the machine, the ground, the grains or the particles, and what is drawn. `SiteSimulator(cfg)` picks
this class (`genesis_site.needs_own_scene`).

Particle mode (`SiteConfig.granular="mpm"`; excavator, dozer, dump truck): the scene is built on the
GPU with gravity and stepped every tick; a local patch of the T0 material (backhoe small pile, dozer
windrow, truck load at the dump) becomes Genesis MPM particles, pushed by free-joint tool proxies
(`genesis_tool_proxy`) driven from the tool poses. The particle reaction is not fed back to the
machine."""
from __future__ import annotations

import time
import warnings
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path

import numpy as np

from coaria.backends.camera_ticks import CameraTicks
from coaria.backends.genesis_site import (
    SITE_GRANULAR_SCENES,
    SiteSimulator,
    granular_scenes,
    particle_budget,
)
from coaria.backends.parts.conveyor import Conveyor, ConveyorFlow
from coaria.backends.parts.grain_sources import blade_grains, pour_grains
from coaria.backends.parts.loader_kinematics import POOL_JUMP_SPEED, _calm_pose, carry_grains
from coaria.backends.parts.pool_scene import (
    add_proxy_grain_pool,
    add_tool_proxy,
    attach_pool,
    check_proxies,
    drive_proxies,
    proxy_plates,
    warm_up_pool,
)
from coaria.backends.parts.scene_draw import (
    bed_load_mesh,
    draw_mesh,
    payload_mesh,
    terrain_tile_meshes,
)
from coaria.backends.parts.tool import tool_pose
from coaria.backends.parts.truck_bed import pour_tipped
from coaria.backends.parts.util import _disable_marker_xray, _R_to_quat
from coaria.backends.render_setup import (
    CameraPipeline,
    camera_kwargs,
    make_mirror,
    render_res,
    scene_kwargs,
    vis_options,
)
from coaria.backends.site_unit import make_site_unit
from coaria.rendering.shading import fractal_noise
from coaria.terrain.heightfield import BucketPose, HeightfieldTerrain
from coaria.terrain.vessel import VesselLoad

TRUCK_TIP_ON = 0.05  # rad: the truck load becomes particles when the bed starts tipping
TRUCK_TIP_OFF = 0.02  # rad: ... and goes back to T0 when it is down again


class OwnSceneSite(SiteSimulator):
    """One machine (`unit`, a SiteUnit), its terrain and its pictures in one Genesis scene."""

    # held here, not read from a `MachineScene`
    terrain = vessel = conveyor = pool = scene = robot = None
    pool_log = proxies = cams = None  # made by `_make`
    _tick = 0

    def _make(self) -> None:
        c = self.cfg
        self.proxies, self.cams = {}, {}
        self._dbg: dict = {}
        self._dbg_T: dict = {}  # key -> transform each debug mesh was drawn with (marker_inplace)
        self.mirror = None  # RayTraceMirror (ray-traced preset), set after build
        self.pool_log = self._new_pool_log()
        self.conveyor = Conveyor(c.conveyor, self.material) if c.conveyor is not None else None
        self.unit = make_site_unit(c, self.spec, self.kin, self.material, self.timing)
        self.cameras = CameraTicks(self, c.render_mode, c.cameras, self._every, self.timing,
                                   c.depth_cameras)

    @property
    def show_viewer(self) -> bool:
        return self.cfg.show_viewer

    # ------------------------------------------------------------------ episode
    def _new_episode(self) -> None:
        c = self.cfg
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               self.material, resistance=c.resistance, relaxation=c.relaxation)
        for p in c.piles:
            t.add_pile(p.center, p.radius, p.height, p.top_radius, p.length)
        self.terrain = t
        self._drawn_rev = -1  # redraw (changed tiles) after a reset
        self.unit.reset(t)
        self.vessel = None
        if self.spec.kind == "dump_truck":
            self.vessel = VesselLoad(self.spec.extra["vessel_box"], self.material,
                                     relaxation=c.relaxation)
        self.unit.vessel = self.vessel
        if self.conveyor is not None:
            self.conveyor.reset()
        self._tick = 0
        self.cameras.reset()
        if self.particles and self._built:
            self._granular_reset()
        if self.pool is not None:  # hooks on the new terrain (after the build)
            self._pool_attach()
        if self.physical and self._built:
            self.unit.restart()
            if self.particles:  # the proxies start at the simulated tool
                self._T_prev = self._proxy_targets()

    def _advance(self, ticks: int) -> None:
        for k in range(ticks):
            # gt.total_volume is only observable after the last tick of the step
            self._tick_once(record_total=k == ticks - 1)

    def _display_terrain(self):
        """The terrain, with the particle overlay when a patch exists (its surface is computed when
        LiDARs are configured)."""
        if self.patch is None:
            return self.terrain
        from coaria.terrain.granular import OverlayTerrainView
        return OverlayTerrainView(self.terrain, self.patch)

    @staticmethod
    def _new_pool_log() -> dict:
        return {"proxy_err_max_m": 0.0, "proxy_jumps": [], "tool_jumps": 0, "carried": 0,
                "dynamic_err_max_m3": 0.0, "ledger_checks": 0, "ledger_errors": 0,
                "ledger_first_errors": [], "ledger_rel_err_max": 0.0}

    def _tick_once(self, record_total: bool = True) -> None:
        """One physics tick. record_total=False skips refreshing gt.total_volume (a whole-grid
        sum) on ticks after which nobody reads it; the value seen after the step is the same."""
        if self.physical:
            self._tick_dynamic(record_total)
            return
        dt, t = self.dt, self.terrain
        self.unit.tick(dt, self._tick * (1_000_000_000 // self.cfg.physics_hz), t)
        self.conveyor_on = bool(self.cmd.conveyor_on)
        t1 = time.perf_counter()
        if self.vessel is not None:
            self._dump_truck_tick(dt)
        if self._tick % max(1, self.cfg.physics_hz // 20) == 0:
            t.relax(iterations=2)
        t2 = time.perf_counter()
        if self.particles:
            self._granular_tick(dt)
        self.timing["granular"] += time.perf_counter() - t2
        if self.pool is not None:  # times itself ("physics", "grains")
            self._pool_tick(dt)
        if record_total:
            self.gt.total_volume = self.total_volume()
        self._tick += 1
        self.t += dt
        self.timing["terrain"] += t2 - t1  # the unit added its own part

    def _tick_dynamic(self, record_total: bool = True) -> None:
        """One physics tick of a dynamic machine: the unit's tick, bed load, relaxing, support,
        one scene step, the state is read back."""
        marks = self.crawler_pre()
        if self.particles:  # lifecycle and proxies at the simulated tool / bed pose
            tg = time.perf_counter()
            self._granular_physical_pre(self.dt)
            self.timing["granular"] += time.perf_counter() - tg
        if self.pool is not None:  # steps the scene (times "physics", "grains")
            self._pool_tick(self.dt)
        else:
            tp = time.perf_counter()
            self.scene.step()
            self.timing["physics"] += time.perf_counter() - tp
        self.crawler_post(record_total, marks)

    def crawler_pre(self) -> tuple[float, float]:
        """The part of a dynamic tick before the scene step: the unit's tick, conveyor and bed
        load, relaxing, support (which puts the bed load of now on the bed). Returns the start and
        the end of all but the first (`crawler_post` adds them to `timing`; the unit adds its own
        part)."""
        dt, t = self.dt, self.terrain
        self.unit.tick(dt, self._tick * (1_000_000_000 // self.cfg.physics_hz), t)
        t1 = time.perf_counter()
        if self.vessel is not None:  # a dynamic crawler ignores the conveyor command
            self.conveyor_on = bool(self.cmd.conveyor_on)
            self._dump_truck_tick(dt)
        if self._tick % max(1, self.cfg.physics_hz // 20) == 0:
            t.relax(iterations=2)
        self.unit.support(t)
        return t1, time.perf_counter()

    def crawler_post(self, record_total: bool, marks: tuple[float, float]) -> None:
        """The part of a dynamic tick after the scene step: read the simulated state back."""
        t1, t2 = marks
        self.unit.sync()
        if self.particles:  # 20 Hz refresh at the pose after the step
            tg = time.perf_counter()
            self._granular_post(self._proxy_targets())
            self.timing["granular"] += time.perf_counter() - tg
        if record_total:
            self.gt.total_volume = self.total_volume()
        self._tick += 1
        self.t += self.dt
        self.timing["terrain"] += t2 - t1

    def _dump_truck_tick(self, dt: float) -> None:
        cv, g = self.conveyor, self.gt
        if cv is not None:
            cv.on = self.conveyor_on
            cv.tick(dt, self._beds, self.terrain)
            g.fed_volume, g.spilled_feed = cv.fed, cv.spilled
        # tipping: pour over the rear edge once the vessel is steep enough
        V = self.vessel_T()
        tip = -self.q[self.spec.joints["vessel"]]
        # particle mode: while the load is particles, they pour out by themselves
        if not self._patch_active():
            pour_tipped(self.vessel, V, self.spec.extra.get("vessel_lip", (-0.9, 0.0, 0.3)), tip,
                        dt, self.terrain,  # part of the pour leaves the lip as rigid grains
                        None if self.pool is None
                        else lambda out, lip: self._pour_grains(out, V[:3, :3], lip))
        self.vessel.hf.relax(iterations=2, rate=0.3)
        g.vessel_volume = self.vessel.volume

    # ------------------------------------------------------------------ display
    def _build(self) -> None:
        import genesis as gs
        c = self.cfg
        if not getattr(gs, "_initialized", False):
            gs.init(backend=gs.gpu if c.device == "gpu" else gs.cpu, logging_level="warning",
                    seed=c.seed)
        _disable_marker_xray()
        self.gs = gs
        pool = self.n_grains > 0
        phys = self.physical
        from coaria.backends.site_physical import ELLIPTIC_FRICTION
        cone = ({"friction_cone": gs.friction_cone.elliptic}
                if phys and c.resistance != "simple" and c.machine in ELLIPTIC_FRICTION else {})
        if self.particles:
            # particle mode only: gravity, stepped every tick, no
            # rigid-rigid collision (the proxies must not hit the ground plane)
            sim_opts = gs.options.SimOptions(dt=self.dt, substeps=self._substeps)
            extra = self._granular_solver_kwargs()
            if phys:  # rigid collision on (machine on the plane, MeshSet proxies)
                extra["rigid_options"] = gs.options.RigidOptions(enable_self_collision=False,
                                                                 **cone)
        elif pool:
            # grain pool: gravity, stepped every tick, rigid
            # collision between the grains, the ground plane and the tool proxies (the fleet's
            # substeps and contact bound)
            sim_opts = gs.options.SimOptions(dt=self.dt, substeps=2)
            extra = {"rigid_options": gs.options.RigidOptions(
                enable_self_collision=False, max_collision_pairs=max(300, 12 * self.n_grains),
                **cone)}
        elif phys:  # the truck on its wheels (the fleet's options)
            sim_opts = gs.options.SimOptions(dt=self.dt, substeps=2)
            extra = {"rigid_options": gs.options.RigidOptions(enable_self_collision=False, **cone)}
        else:
            sim_opts = gs.options.SimOptions(dt=self.dt, gravity=(0.0, 0.0, 0.0))
            extra = {}
        self.scene = gs.Scene(
            sim_options=sim_opts,
            vis_options=vis_options(self.quality),
            **scene_kwargs(self.quality, nyx=True),
            **extra,
            viewer_options=gs.options.ViewerOptions(camera_pos=(-8, -14, 9),
                                                    camera_lookat=(4, 0, 1),
                                                    realtime_factor=c.viewer_realtime_factor),
            show_viewer=c.show_viewer)
        if self.particles:  # the ground the particles rest on (couples with them)
            self.scene.add_entity(gs.morphs.Plane(visualization=not c.scenery),
                                  material=gs.materials.Rigid(coup_friction=0.8))
        elif pool or phys:  # grains / wheels rest on it (z = 0 = terrain base); the T0 heaps do
            # not collide (physical: the wheel support boxes follow them)
            self.scene.add_entity(gs.morphs.Plane(visualization=not c.scenery))
        elif not c.scenery:  # the quarry floor replaces the plane in the picture
            self.scene.add_entity(gs.morphs.Plane(collision=False))
        urdf = self.unit.display_urdf(Path(c.out_dir) / "urdf")
        # particle mode: the display URDF does not fall between the poses (it is never driven)
        umat = ({"material": gs.materials.Rigid(gravity_compensation=1.0)}
                if self.particles or pool else {})
        if phys:  # drawn only (Kinematic: no display joint is dynamic), posed from the body
            self.robot = self.scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True),
                                               material=gs.materials.Kinematic())
            self.unit.add_entities(self.scene, gs, Path(c.out_dir), c.physical_params,
                                   self.particles)
        else:
            self.robot = self.scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True,
                                                              collision=False), **umat)
        if self.particles:
            self._add_granular_entities()
        elif pool:
            self._add_pool_entities()
        static = self._static_meshes()
        nyx = self.quality.renderer == "nyx"
        if nyx:
            from coaria.backends.nyx_mirror import NyxMirror, add_nyx_camera
            # static meshes, every terrain cell, room for the loads and the conveyor flow
            self.mirror = NyxMirror(sum(len(m.faces) for _, m in static if m is not None)
                                    + 2 * self.terrain.nx * self.terrain.ny + 50_000,
                                    Path(c.out_dir) / "nyx")
            self.cams = {n: add_nyx_camera(self.scene, self.quality,
                                           render_res(self.quality, c.camera_res),
                                           self.camera_fov(n), far=600.0) for n in c.cameras}
        else:
            self.cams = {n: self.scene.add_camera(res=render_res(self.quality, c.camera_res),
                                                  pos=(0, -15, 5), lookat=(0, 0, 1),
                                                  fov=self.camera_fov(n), far=600,
                                                  **camera_kwargs(self.quality))
                         for n in c.cameras}
        self.pipe = CameraPipeline(self.quality, c.cameras, c.seed, depth=c.depth_cameras,
                                   far=600.0, res=c.camera_res)
        with self.mirror.building() if nyx else nullcontext():
            self.scene.build()
        self._dof_names = [j.name for j in self.robot.joints if j.n_dofs]
        self._dof_idx = [j.dofs_idx_local[0] for j in self.robot.joints if j.n_dofs]
        self._base_idx = [self.robot.base_link.idx]
        if self.particles:
            self._granular_post_build()
        elif pool:
            self._pool_post_build()  # warm-up and scene reset: before the truck is placed
        if phys:
            self.unit.post_build()
        from coaria.backends import scene_assets as A
        rng = np.random.default_rng(c.seed + 3)
        if not nyx:
            self.mirror = make_mirror(self.scene, self.quality)
        for key, m in static:
            self._replace(key, m)
        nx, ny = self.terrain.nx, self.terrain.ny
        self._noise = rng.normal(0, 1, (nx, ny))
        self._fnoise = (fractal_noise((nx, ny), np.random.default_rng(c.seed + 11))
                        if self.quality.terrain_detail else None)
        self._h0 = self.terrain.height.copy()
        if self.conveyor is not None:
            self._flow = ConveyorFlow(self.conveyor, rng, c.seed + 50)
        self._drawn_rev = -1
        self._tiles = A.TerrainTiles(self.terrain.height.shape)
        if self.spec.tool is not None and (c.cameras or c.show_viewer):
            from coaria.rendering.payload_heap import warm_up as warm_up_payload_heap
            warm_up_payload_heap()  # payload heap kernels: at setup, not at the first draw
        self._built, self._built_resistance = True, c.resistance
        if self.particles:
            self._granular_reset()  # e.g. the small pile becomes particles
            self.v0 = self.total_volume()
        # warm-up: the first render compiles shaders and uploads every mesh (about 0.5 s);
        # do it at build time so it does not stall the first control step (not timed)
        self._first_picture()

    def _static_meshes(self) -> list[tuple]:
        """(key, mesh) of the background and the conveyor with its pile."""
        from coaria.backends import scene_assets as A
        c, out = self.cfg, []
        if c.scenery:
            ctr = (c.terrain_origin[0] + c.terrain_size[0] / 2,
                   c.terrain_origin[1] + c.terrain_size[1] / 2)
            piles = [((ctr[0] - 22.0, ctr[1] + 20.0), 8.0, 4.5, (0.55, 0.53, 0.50)),
                     ((ctr[0] + 24.0, ctr[1] + 22.0), 7.0, 4.0, (0.66, 0.55, 0.42))]
            for i, m in enumerate(A.field_scenery(c.scenery_field, ctr, c.seed, piles)):
                out.append((f"scenery_{i}", m))
        if self.conveyor is not None:
            out += self.conveyor.static_meshes()
        return out

    def _replace(self, key: str, mesh, T=None) -> None:
        draw_mesh(self.scene, self.mirror, self._dbg, self._dbg_T, key, mesh, T)

    def pose_scene(self) -> None:
        """The machine's pose, the terrain / payload meshes and the grain visibility into the
        Genesis scene (the "vis" part of a camera tick)."""
        q = self.unit.display_q()
        T = self.base_T()
        vals = np.array([q.get(n, 0.0) for n in self._dof_names])
        self.robot.set_dofs_position(vals, self._dof_idx)
        if self.physical:  # Kinematic display entity posed from the simulated body
            self.robot.set_pos(T[:3, 3])
            self.robot.set_quat(_R_to_quat(T[:3, :3]))
        else:
            solver = self.scene.sim.rigid_solver
            solver.set_base_links_pos(T[:3, 3][None], self._base_idx)
            solver.set_base_links_quat(_R_to_quat(T[:3, :3])[None], self._base_idx)
        self._draw()
        if self.pool is not None:
            if self.quality.renderer != "nyx":
                self.pool.show_active()
            elif self.cfg.hide_parked_grains:
                self.mirror.hide(e for e, on in zip(self.pool.entities, self.pool.active,
                                                    strict=True) if not on)

    def _draw(self) -> None:
        t = self.terrain
        if t.revision != self._drawn_rev:
            peak = max(p.height for p in self.cfg.piles) if self.cfg.piles else 1.0
            for key, mesh in terrain_tile_meshes(  # only changed tiles are re-uploaded
                    t, self._tiles, self.material.color, noise=self._noise, noise_amp=0.05,
                    pile_height=peak, shade=(0.8, 0.25), detail=self.quality.terrain_detail,
                    h0=self._h0, fnoise=self._fnoise):
                self._replace(key, mesh)
            self._drawn_rev = t.revision
        s = self.spec
        if s.tool is not None:
            pose = self._update_tool(track_velocity=False)  # drawing: no velocity state
            if t.payload_volume > 0.005:
                Tm = np.eye(4)
                Tm[:3, :3], Tm[:3, 3] = pose.rotation, pose.origin
                # heap (rough top, repose across the width), not an extruded prism
                self._replace("payload", payload_mesh(
                    t, s.tool.geometry, pose, t.payload_volume, self.material.color,
                    side_gap=0.05, shrink=0.95), Tm)
            else:
                self._replace("payload", None)
        if self.vessel is not None:
            V = self.vessel_T()
            if self.vessel.volume > 0.005:
                self._replace("vessel_load", bed_load_mesh(
                    self.vessel, self.material.color, shade=(0.85, 0.15), full_depth=1.5), V)
            else:
                self._replace("vessel_load", None)
            self._replace("flow", None if self.conveyor is None
                          else self._flow.mesh(self.t, self._beds, t))

    def pose_camera(self, name: str, cam) -> None:
        pos, look, *up = self._camera_pose(name)
        # explicit up (world up, or the ego camera's own up): without it Genesis reuses the
        # previous camera y axis
        cam.set_pose(pos=pos, lookat=look, up=tuple(up[0]) if up else (0.0, 0.0, 1.0))

    # ------------------------------------------------------------------ particle mode
    def _init_granular(self) -> None:
        super()._init_granular()
        self._gspec = None
        self._feeder = None  # CutFeeder / BladeFeeder ("cut" scheme)
        if not self.particles:
            return
        c, scenes = self.cfg, granular_scenes(self.cfg.machine)
        if scenes is None:
            raise ValueError(f"granular={c.granular} is available for {tuple(SITE_GRANULAR_SCENES)}"
                             f" only, not {c.machine!r}")
        if c.device != "gpu":
            raise ValueError(f"granular={c.granular} needs device='gpu' (MPM on the CPU backend is "
                             "far below real time, docs/granular_entities.md §4)")
        from coaria.backends.genesis_granular import granular_vis_note, vis_for_renderer
        # the ray tracer draws the surface reconstructed from the particles
        note = granular_vis_note(c.granular_vis, vis_for_renderer(c.granular_vis,
                                                                  self.quality.renderer))
        if note:
            warnings.warn(note, stacklevel=3)
        if self.material.display_stone_diameter is not None:  # the genesis_wl rule
            raise ValueError(f"granular={c.granular} cannot be combined with a rocky material "
                             f"({c.material!r}, rock pool); use soil or "
                             "crushed_stone")
        if c.granular_region is None:
            raise ValueError("granular_region is not set: build the config with "
                             "site_scenarios.build_scenario(..., granular=...)")
        if c.granular_substeps < 1:
            raise ValueError("granular_substeps must be >= 1")
        from coaria.backends.genesis_granular import (
            check_tool_width,
            resolve_budget,
            resolve_grid_density,
        )
        from coaria.terrain.granular_profile import resolve_mpm_substeps
        ps = float(c.granular_psize)
        if self.spec.kind == "excavator":  # the bucket holds the particles (region and cut)
            check_tool_width(c.machine, self.spec.tool.geometry.width, ps, "excavator")
        elif self.spec.kind == "dozer" and c.granular_scheme == "cut":  # the band it pushes
            check_tool_width(c.machine, self.spec.tool.geometry.width, ps, "dozer")
        # 0 = auto, resolved into the config (the report shows the values used)
        self.cfg = c = replace(c, granular_grid_density=resolve_grid_density(
            ps, c.granular_grid_density), particle_budget=resolve_budget(
            ps, c.particle_budget, particle_budget(c.machine)))
        # MPM: raised to the stability bound of the grid (SPH/PBD keep the requested value)
        self._substeps = (resolve_mpm_substeps(self.dt, c.granular_grid_density,
                                               c.granular_substeps, "genesis_site")
                          if c.granular == "mpm" else c.granular_substeps)
        from coaria.terrain.granular import GranularPatchSpec
        from coaria.terrain.granular_lifecycle import PatchLifecycle, PatchTrigger
        budget = c.particle_budget
        z0, z1 = c.granular_z
        self._gspec = GranularPatchSpec(c.granular, tuple(c.granular_region), float(z0),
                                        float(z1), ps, int(budget))
        self._gspec.validate()
        kind = self.spec.kind
        # backhoe / dozer: the region becomes particles at reset; released when the tool point
        # leaves the region after having entered it (or rises near the domain ceiling).
        # truck: event-driven (tip start / bed down again), no ceiling.
        if kind == "dump_truck":
            trig = PatchTrigger(self._gspec.region, None, 0.0, "event")
        elif c.granular_scheme == "cut":  # arm the cut while the edge is in the region
            trig = PatchTrigger(self._gspec.region, float(z1) - 0.3, 0.0, "edge_in_region")
        else:
            trig = PatchTrigger(self._gspec.region, float(z1) - 0.3, 2.0, "at_reset")
        self._life = PatchLifecycle(trig)
        self._truck_failed = False

    def _validate_granular(self) -> None:
        """Checks against the terrain (after the first reset)."""
        sp = self._gspec
        sp.validate(self.terrain)
        if self._life.trigger.mode == "at_reset":
            need = sp.required(self.terrain)
            if need > sp.budget:
                raise ValueError(f"granular region holds {need} particles, budget {sp.budget}: "
                                 "shrink the region or raise particle_budget")
            if need == 0:
                raise ValueError("granular region holds no material")

    def _granular_opts(self):
        from coaria.backends.genesis_granular import GranularOptions
        c = self.cfg
        # the region IS the particle domain here (margin 0); no rigid-rigid collision for the
        # kinematic machines (their proxies would hit the plane), kept for the physical ones
        from coaria.backends.genesis_granular import vis_for_renderer
        return GranularOptions(kind=c.granular, grid_density=c.granular_grid_density,
                               vis=vis_for_renderer(c.granular_vis, self.quality.renderer),
                               vis_requested=c.granular_vis, renderer=self.quality.renderer,
                               margin=0.0, rigid_collision=self.physical)

    def _granular_solver_kwargs(self) -> dict:
        from coaria.backends.genesis_granular import solver_scene_kwargs
        return solver_scene_kwargs(self._gspec, self._granular_opts())

    def _proxy_plates(self) -> dict:
        """name -> (ToolPlates, link) of the tool proxies of this machine (tool link frames)."""
        from coaria.terrain import tool_plates as TP
        s = self.spec
        if s.kind != "dump_truck":
            name = "blade_proxy" if s.kind == "dozer" else "bucket_proxy"
            return {name: (proxy_plates(s.kind, s.tool.geometry), s.tool.link)}
        box = s.extra["vessel_box"]
        bed = TP.bed_plates(box, tailgate=False)
        gate = TP.ToolPlates((self._gate_plate(box),))
        return {"bed_proxy": (bed, s.extra["vessel_link"]), "tailgate_proxy": (gate, None)}

    @staticmethod
    def _gate_plate(box, height: float = 1.0, t: float = 0.05):
        """Tailgate in its own frame: origin on the hinge (top edge), plate hanging down."""
        from coaria.terrain.tool_plates import BoxPlate
        (y0, y1) = box[1]
        return BoxPlate("tailgate", np.array([0.0, (y0 + y1) / 2, -height / 2]),
                        np.array([t, y1 - y0 + 2 * t, height]))

    def _gate_T(self, V: np.ndarray, height: float = 1.0, t: float = 0.05) -> np.ndarray:
        """Top-hinged tailgate hanging plumb: closed on a level bed, swings open (outwards,
        never into the bed) as the bed tips. V: bed pose."""
        x0, fz = self.spec.extra["vessel_box"][0][0], self.spec.extra["vessel_box"][2]
        d = V[:3, :3].T @ np.array([0.0, 0.0, -1.0])  # world down in the bed frame
        phi = float(np.clip(np.arctan2(-d[0], -d[2]), 0.0, 1.4))
        H = np.eye(4)
        c, sn = np.cos(phi), np.sin(phi)
        H[:3, :3] = np.array([[c, 0, sn], [0, 1, 0], [-sn, 0, c]])
        H[:3, 3] = (x0 - t / 2, 0.0, fz + height)
        return V @ H

    def _proxy_targets(self) -> dict:
        out = {}
        for name, (_, link) in self._proxy_def.items():
            if link is not None:
                out[name] = self.link_T(link)
        if "tailgate_proxy" in self._proxy_def:
            out["tailgate_proxy"] = self._gate_T(out["bed_proxy"])
        return out

    def _add_granular_entities(self) -> None:
        from coaria.backends.genesis_granular import GenesisParticlePatch
        from coaria.backends.genesis_tool_proxy import ToolProxy
        c = self.cfg
        self._proxy_def = self._proxy_plates()
        pdir = Path(c.out_dir) / "proxy" / c.machine
        # physical: MeshSet proxies (no rigid contact with the plane / machine in
        # a scene with rigid collision, genesis_fleet's way); kinematic: the MJCF body as before
        body = {"body": "meshset"} if self.physical else {}
        for name, (plates, _) in self._proxy_def.items():
            self.proxies[name] = ToolProxy(self.scene, plates, name, pdir,
                                           visible=c.granular_show_proxy, **body)
        self.patch = GenesisParticlePatch(self.scene, self._gspec, self._granular_opts(),
                                          self.material)
        # the sync cameras draw the particles themselves; the LiDAR needs their surface
        self.patch.want_overlay = bool(self.cfg.lidars)
        if c.granular_scheme == "cut":
            from coaria.backends.genesis_granular import in_domain
            from coaria.terrain.granular_lifecycle import BladeFeeder, CutFeeder, blade_hold_behind
            sp, go = self._gspec, self._granular_opts()

            def dom(p):
                return in_domain(p, sp, go) & (p[:, 2] < sp.z_hi)
            if self.spec.kind == "dozer":
                g = self.spec.tool.geometry
                self._feeder = BladeFeeder(self.patch, g, sp.region, dom,
                                           hold_behind=blade_hold_behind(g))
            else:
                self._feeder = CutFeeder(self.patch, self.spec.tool.geometry, c.granular_spawn,
                                         dom)

    def _granular_post_build(self) -> None:
        """Proxies / patch after scene.build(); compile the particle kernels (and their
        coupling) now, not in the first control step."""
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
        for px in self.proxies.values():  # warm-up drives are not part of the run statistics
            px.stats.update(drives=0, drive_ms=0.0)
            px._cmd_next = None
        try:
            out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used",
                                  "--format=csv,noheader,nounits"], capture_output=True,
                                 text=True, timeout=10, check=False).stdout
            self.granular_log["gpu_mem_mb"] = float(out.strip().splitlines()[0])
        except (OSError, ValueError, IndexError, subprocess.SubprocessError) as e:
            self.granular_log["gpu_mem_mb"] = f"unavailable: {e}"

    def _granular_reset(self) -> None:
        pt = self.patch
        pt.reset()
        self._life.reset()
        if self._feeder is not None:
            self._feeder.reset(self.terrain)
        self._truck_failed = False
        self._T_prev = self._proxy_targets()
        if self._life.trigger.mode == "at_reset":
            ms = pt.activate(self.terrain)
            self.granular_log["events"].append(("activate", round(self.t, 2), round(ms, 1),
                                                pt.n_active))
        self._granular_gt()

    def _patch_active(self) -> bool:
        return self.patch is not None and self.patch.state == "active"

    def _t0_tool_suppressed(self) -> bool:
        """T0 tool interaction is off while the tool point is inside an active patch region
        (the backhoe drive would otherwise put the remaining columns into the T0 payload).
        `t0_tool_off` is checked first."""
        if self.t0_tool_off is not None and self.t0_tool_off():
            return True
        if not self._patch_active() or self.spec.kind == "dump_truck" or self._feeder is not None:
            return False  # "cut" scheme: T0 cuts, the cut feeds the particles
        if self._life.trigger.inside(self.gt.tool_edge):
            self.granular_log["t0_suppressed_ticks"] += 1
            return True
        return False

    def _hold_fn(self, T: dict):
        """Classifier of the held particles (world positions) at the proxy targets T."""
        from coaria.terrain.granular_profile import hold_tol
        s = self.spec
        if s.kind == "excavator":
            from coaria.terrain.granular import bucket_hold_mask
            B = T["bucket_proxy"]
            R, o = B[:3, :3], B[:3, 3]
            geom, tol = s.tool.geometry, hold_tol(self._gspec.psize)
            rep = float(self.material.repose_angle_deg)
            return lambda p: bucket_hold_mask((p - o) @ R, geom, tol, rep, R[2, :])
        if s.kind == "dump_truck":
            from coaria.terrain.granular_lifecycle import vessel_hold_mask
            V, box, tol = T["bed_proxy"], s.extra["vessel_box"], hold_tol(self._gspec.psize)
            return lambda p: vessel_hold_mask(p, V, box, height=2.5, tol=tol)
        if s.kind == "dozer" and self._feeder is not None:  # "cut": the particles it pushes
            return self._feeder.hold_fn(self.terrain, T["blade_proxy"])
        from coaria.terrain.granular_lifecycle import classify_none
        return classify_none

    def _granular_tick(self, dt: float) -> None:
        """Lifecycle, proxy drive (pose k -> k+1), one scene step, terrain-rate refresh."""
        T_now = self._proxy_targets()
        self._granular_pre(dt, T_now)
        for name, px in self.proxies.items():
            px.drive(self._T_prev[name], T_now[name], dt)
        tp = time.perf_counter()
        self.scene.step()
        self.timing["physics"] += time.perf_counter() - tp
        self._T_prev = T_now
        self._granular_post(T_now)

    # with a dynamic machine the scene keeps rigid-body collision (the machine stands on the ground
    # plane); the particles touch the tool proxies only, driven from the simulated tool pose
    def _granular_physical_pre(self, dt: float) -> None:
        """Physical machine, before the scene step: lifecycle at the simulated
        tool pose of the last step (T_k), and every proxy put at T_k with the twist of the last
        tick (T_k-1 -> T_k), so after the step it is near the tool pose the step gives
        (`tool_plates.extrapolate_pose`; the grain pool instead drives T_k-1 -> T_k, one tick
        behind). The 20 Hz refresh runs after the step at the new pose (`_granular_post`)."""
        from coaria.terrain.tool_plates import extrapolate_pose, orthonormalize
        T_now = self._proxy_targets()
        self._granular_pre(dt, T_now)
        for name, px in self.proxies.items():
            T = T_now[name].copy()
            T[:3, :3] = orthonormalize(T[:3, :3])  # float32 quaternion of the simulated body
            px.drive(T, extrapolate_pose(self._T_prev[name], T), dt)
        self._T_prev = T_now

    def _granular_pre(self, dt: float, T_now: dict) -> None:
        """Patch / feeder lifecycle at the proxy targets T_now (before the scene step)."""
        pt, life, t = self.patch, self._life, self.terrain
        event, point = None, self.gt.tool_edge
        if self.spec.kind == "dump_truck":
            tip = -self.q[self.spec.joints["vessel"]]
            point = T_now["bed_proxy"][:3, 3]
            if tip < TRUCK_TIP_OFF:  # bed down: a failed attempt only blocks its own dump
                self._truck_failed = False
            if pt.state == "idle" and tip > TRUCK_TIP_ON:
                event = "activate"
            elif pt.state == "active" and tip < TRUCK_TIP_OFF:
                event = "release"
        fd = self._feeder
        if fd is not None:  # hybrid "cut": arm / disarm the T0 cut sink
            act = life.tick(dt, point, fd.armed, gate=lambda: t.payload_volume < 1e-9)
            if act == "activate":
                fd.arm(t)
                self.granular_log["events"].append(("arm", round(self.t, 2)))
            elif act == "release":
                rel = fd.disarm(t, self._hold_fn(T_now))
                self.granular_log["events"].append(
                    ("disarm", round(self.t, 2), {"held_m3": round(rel.to_payload, 4)}))
        else:
            act = life.tick(dt, point, pt.state == "active", gate=self._activation_gate,
                            event=event)
            if act == "release":
                self._release(T_now)
            elif act == "activate":
                self._truck_activate(T_now)

    def _granular_post(self, T_now: dict) -> None:
        """After the scene step, at the terrain rate (20 Hz): feeder conversion / merge, refresh,
        proxy tracking, ledger. T_now: the proxy targets the step ends at (kinematic: the
        pose the proxies were driven to; physical: the simulated pose after the step)."""
        pt, t, fd = self.patch, self.terrain, self._feeder
        if self._tick % max(1, self.cfg.physics_hz // 20) == 0:  # terrain rate (20 Hz)
            if fd is not None:  # settled particles -> T0 before the refresh
                if self.spec.kind == "dozer":  # the band in front of the blade -> particles
                    n = fd.convert(t, T_now["blade_proxy"])
                    if n:
                        self.granular_log["converted_ticks"] = \
                            self.granular_log.get("converted_ticks", 0) + 1
                pt.merge(t, self._hold_fn(T_now))
            if pt.state == "active":
                pt.update(t, self._hold_fn(T_now))
                lg = self.granular_log
                lg["nonfinite_max"] = max(lg["nonfinite_max"], pt.nonfinite)
                lg["held_max_m3"] = max(lg["held_max_m3"], pt.in_bucket_volume)
                self.gt.proxy_err_m = max(px.check()[0] for px in self.proxies.values())
                if self.physical:  # proxy vs. the simulated tool after the step
                    e = max(float(np.linalg.norm(px.pose()[:3, 3] - T_now[n_][:3, 3]))
                            for n_, px in self.proxies.items())
                    lg["proxy_tool_err_max_m"] = max(lg.get("proxy_tool_err_max_m", 0.0), e)
            if fd is not None:  # 0 once every particle went back to T0
                fd.held_volume, fd.pending = pt.in_bucket_volume, 0.0
            self._ledger_check()
            self._granular_gt()

    def _activation_gate(self) -> bool:
        """Truck: something to dump and no failed attempt in this dump."""
        if self.spec.kind != "dump_truck":
            return True
        return not self._truck_failed and self.vessel.volume > 0.05

    def _truck_activate(self, T: dict) -> None:
        """Tip start: the vessel load becomes particles with the bed velocity (rigid motion of
        the bed, from the previous to the current pose)."""
        from coaria.backends.genesis_granular import in_domain
        from coaria.terrain.granular_lifecycle import to_world, vessel_to_particles
        from coaria.terrain.tool_plates import proxy_twist
        pt, ves = self.patch, self.vessel
        Va, Vb = self._T_prev["bed_proxy"], T["bed_proxy"]
        (x0, x1), (y0, y1), fz = self.spec.extra["vessel_box"]
        corners = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1)
                            for z in (fz, fz + ves.max_height() + 0.1)])
        if not in_domain(to_world(corners, Va), self._gspec, self._granular_opts()).all():
            self._truck_failed = True
            self.granular_log["activation_skipped"].append(
                (round(self.t, 2), "bed outside the particle domain"))
            return
        try:  # raises before touching the vessel when the load exceeds the budget
            conv = vessel_to_particles(ves, self._gspec.psize, self._gspec.budget)
        except ValueError as e:
            self._truck_failed = True
            self.granular_log["activation_skipped"].append((round(self.t, 2), str(e)))
            return
        pos = to_world(conv.pos, Va)
        v, w_body = proxy_twist(Va, Vb, self.dt)
        vel = v + np.cross(Va[:3, :3] @ w_body, pos - Va[:3, 3])
        ms = pt.activate_from(self.terrain, pos, vel, conv.volume)
        self.granular_log["events"].append(("activate", round(self.t, 2), round(ms, 1),
                                            pt.n_active))
        self._granular_gt()

    def _release(self, T: dict | None = None) -> None:
        from coaria.terrain.granular_lifecycle import particles_to_vessel, to_frame
        pt = self.patch
        T = self._proxy_targets() if T is None else T
        sink = None
        if self.spec.kind == "dump_truck":
            V, ps = T["bed_proxy"], self._gspec.psize

            def sink(p: np.ndarray) -> float:
                return particles_to_vessel(self.vessel, to_frame(p, V), ps)
        rel = pt.release(self.terrain, self._hold_fn(T), held_sink=sink)
        self.granular_log["events"].append(
            ("release", round(self.t, 2), round(pt.stats["release_ms"][-1], 1),
             {"held_m3": round(rel.to_payload, 4), "ground_m3": round(rel.to_ground, 4),
              "outside_m3": round(rel.to_outside, 4)}))
        self._granular_gt()

    def release_patch(self) -> None:
        """Hand the active particles back to T0 now (end of a run, before the final ledger)."""
        if self._feeder is not None:
            self._feeder.reset(self.terrain)
        if self._patch_active():
            self._release()
            self._life.reset()
            self._ledger_check()

    def _ledger_check(self) -> None:
        from coaria.terrain.protocol import ledger_errors
        t, lg = self.terrain, self.granular_log
        ref = self.v0 + self.gt.fed_volume
        ves = self.vessel.volume if self.vessel is not None else 0.0
        errs = self.patch.check(t) + ledger_errors(t, ref, extra_volume=ves)
        rel = abs(t.total_volume() + ves - ref) / max(ref, 1e-12)
        lg["ledger_checks"] += 1
        lg["ledger_rel_err_max"] = max(lg["ledger_rel_err_max"], rel)
        self.gt.ledger_rel_err = rel
        if errs:
            lg["ledger_errors"] += 1
            if len(lg["ledger_first_errors"]) < 5:
                lg["ledger_first_errors"].append((round(self.t, 2), errs))

    def _granular_gt(self) -> None:
        g, pt = self.gt, self.patch
        g.patch_state = pt.state
        g.particles_active = pt.n_active
        g.particle_volume = pt.held_volume()
        g.particle_held_volume = pt.in_bucket_volume
        g.particles_lost = pt.nonfinite + pt.stats["n_outside"]

    def granular_check(self) -> list[str]:
        """Patch ledger invariant (privileged, measurement): [] when it holds."""
        return [] if self.patch is None else self.patch.check(self.terrain)

    def granular_summary(self) -> dict | None:
        """Particle-mode statistics for report.json (None in T0 mode)."""
        if not self.particles:
            return None
        from coaria.backends.genesis_granular import particle_domain
        c, sp = self.cfg, self._gspec
        lo, hi = particle_domain(sp, self._granular_opts())
        out = {"kind": c.granular, "scene": c.granular_scene, "scheme": c.granular_scheme,
               "spawn": c.granular_spawn, "psize": sp.psize,
               "grid_density": c.granular_grid_density, "substeps": self._substeps,
               "mpm_substeps_requested": c.granular_substeps,
               "mpm_substeps_used": self._substeps,
               "budget": sp.budget, "region": list(sp.region), "z": [sp.z_lo, sp.z_hi],
               "domain": [list(map(float, lo)), list(map(float, hi))],
               "trigger": self._life.trigger.mode, **self.granular_log}
        if self.patch is not None:
            out["patch"] = self.patch.summary()
            out["proxies"] = [px.summary() for px in self.proxies.values()]
        if self._feeder is not None and hasattr(self._feeder, "summary"):
            out["spawn"] = self._feeder.spawn  # "front" for the blade
            out["blade"] = self._feeder.summary()
        return out

    # ------------------------------------------------------------------ grain pool
    # Rigid grain pool (T1). Only used
    # when n_grains > 0; the T0 path and the particle mode do not call any of this.
    # Where the grains come from (all taken from a ledger flow, never added):
    #   excavator: its cut (GrainPool.cut_sink, generic opening, as the fleet backhoe) and its
    #              spill / dump (GrainPool.spill_sink); settled in the bucket -> payload;
    #   dozer:     what the blade cuts while pushing (`_blade_sink`; the push-mode blade
    #              carries nothing): grains start in front of the moldboard and tumble ahead;
    #   dump truck: the pour over the rear lip while the bed tips (`_pour_grains`).
    # A grain that lands on a T0 heap or comes to rest goes back into the heightfield where it
    # is (GrainPool.update_tools). The T0 heaps are not colliders (as genesis_wl / fleet).
    def _add_pool_entities(self) -> None:
        c = self.cfg
        # tool proxies (MeshSet, invisible): the backhoe bucket and the dozer blade, the plates
        # of the particle mode. The truck has none: its grains start outside the bed.
        self._proxy_def = ({} if self.spec.kind == "dump_truck" else self._proxy_plates())
        pdir = Path(c.out_dir) / "proxy" / c.machine
        for name, (plates, _) in self._proxy_def.items():
            self.proxies[name] = add_tool_proxy(self.scene, plates, name, pdir)
        # generic opening: a backhoe bucket opens along other axes
        self.pool = add_proxy_grain_pool(self, self.n_grains, generic_opening=True)

    def _pool_post_build(self) -> None:
        """After scene.build(): warm-up with a scene reset, then attach."""
        warm_up_pool(self.scene, self.proxies.values(), self.pool, x=-60.0, y=-60.0)
        self._pool_attach()

    def _pool_attach(self) -> None:
        """Pool state and terrain hooks for the current terrain (reset / after the build)."""
        pool = self.pool
        if pool is None or not hasattr(pool, "links"):  # before the build: attached after it
            return
        self._calm, self._jump_speed = _calm_pose, POOL_JUMP_SPEED
        kind = self.spec.kind
        attach_pool(pool, self.terrain,
                    cut_sink=(self._pool_cut if kind == "excavator"
                              else self._blade_sink if kind == "dozer" else None),
                    spill_sink=self._pool_spill if kind == "excavator" else None,
                    vessel_sink=None,
                    payload_sink=None)  # settled grains -> terrain.payload_volume (the bucket)
        self.pool_log = self._new_pool_log()
        self._tool_prev = None
        self._lip_prev = None
        self._T_prev = self._proxy_targets()

    def _pool_cut(self, dv: float, geom, pose: BucketPose) -> float:
        return self.pool.cut_sink(dv, geom, self._calm(pose))

    def _pool_spill(self, out: float, geom, pose: BucketPose) -> float:
        return self.pool.spill_sink(out, geom, self._calm(pose))

    def _blade_sink(self, dv: float, geom, pose: BucketPose) -> float:
        """Dozer cut sink (`grain_sources.blade_grains`)."""
        return blade_grains(self.pool, dv, geom, self._calm(pose))

    def _pour_grains(self, out: float, Rv: np.ndarray, lip: np.ndarray) -> float:
        """Truck tipping (`grain_sources.pour_grains`)."""
        v_lip = np.zeros(3) if self._lip_prev is None else (lip - self._lip_prev) / self.dt
        self._lip_prev = lip.copy()
        if float(np.linalg.norm(v_lip)) > self._jump_speed:
            v_lip = np.zeros(3)
        return pour_grains(self.pool, out, Rv, lip, v_lip, self.spec.extra["vessel_box"][1])

    def _carry_grains(self, name: str, T_a: np.ndarray, T_b: np.ndarray) -> None:
        """A tool pose jump (faster than POOL_JUMP_SPEED, e.g. the base plane fit stepping onto
        a heap): move the grains inside the tool envelope at T_a rigidly to T_b (the fleet rule,
        `FleetSimulator._carry_grains`). `drive_proxy` itself puts the proxy at T_b."""
        lg = self.pool_log
        lg["tool_jumps"] += 1
        lg["carried"] += carry_grains(self.scene.sim.rigid_solver, self.pool,
                                      self.spec.tool.geometry, T_a, T_b)

    def _pool_tick(self, dt: float) -> None:
        """Every physics tick: proxies (last pose -> this one), cohesion, one scene step; at the
        terrain rate (20 Hz) the grain merge, proxy tracking and ledger checks."""
        tg = time.perf_counter()
        T_now = self._proxy_targets()
        drive_proxies(self.proxies, self._T_prev, T_now, dt, jump_speed=self._jump_speed,
                      carry=self._carry_grains)
        self._T_prev = T_now
        self.pool.apply_cohesion(dt)
        tp = time.perf_counter()
        self.scene.step()
        t3 = time.perf_counter()
        every = max(1, self.cfg.physics_hz // 20)
        if self._tick % every == 0:
            self._pool_update(every * dt)
        self.timing["physics"] += t3 - tp
        self.timing["grains"] += (tp - tg) + (time.perf_counter() - t3)

    def _pool_update(self, dt: float) -> None:
        """Terrain rate: merge grains (bucket payload / terrain), proxy tracking error, ledger
        (conservation incl. the vessel, dynamic_volume == active grain volume)."""
        from coaria.terrain.protocol import ledger_errors
        tools = {}
        s = self.spec
        if s.kind == "excavator":  # the dozer blade and the truck hold no grains
            T = self.link_T(s.tool.link)
            g = s.tool.geometry
            pose, self._tool_prev = tool_pose(g, T[:3, 3], T[:3, :3], self._tool_prev, dt)
            tools[0] = (g, pose)
        self.pool.update_tools(tools, dt)
        lg = self.pool_log
        check_proxies(self.proxies, lg, self.t)
        t = self.terrain
        dyn = abs(t.dynamic_volume - self.pool.active_volume)
        lg["dynamic_err_max_m3"] = max(lg["dynamic_err_max_m3"], dyn)
        ref = self.v0 + self.gt.fed_volume
        ves = self.vessel.volume if self.vessel is not None else 0.0
        errs = ledger_errors(t, ref, extra_volume=ves)
        if dyn > 1e-9:
            errs.append(f"dynamic_volume {t.dynamic_volume:.9g} != active grains "
                        f"{self.pool.active_volume:.9g} m^3")
        lg["ledger_checks"] += 1
        lg["ledger_rel_err_max"] = max(lg["ledger_rel_err_max"],
                                       abs(t.total_volume() + ves - ref) / max(ref, 1e-12))
        if errs:
            lg["ledger_errors"] += 1
            if len(lg["ledger_first_errors"]) < 5:
                lg["ledger_first_errors"].append((round(self.t, 2), errs))


__all__ = ["OwnSceneSite"]
