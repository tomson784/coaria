"""`SiteSimulator` with a Genesis scene of its own (`OwnSceneSite`), for what `machine_scene` does
not offer: the ray tracer and Nyx. The scene holds the machine, the ground, the grains and what is
drawn. `SiteSimulator(cfg)` picks this class (`genesis_site.needs_own_scene`)."""
from __future__ import annotations

import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np

from coaria.backends.camera_ticks import CameraTicks
from coaria.backends.genesis_site import SiteSimulator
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
        if self.pool is not None:  # hooks on the new terrain (after the build)
            self._pool_attach()
        if self.physical and self._built:
            self.unit.restart()

    def _advance(self, ticks: int) -> None:
        for k in range(ticks):
            # gt.total_volume is only observable after the last tick of the step
            self._tick_once(record_total=k == ticks - 1)

    def _display_terrain(self):
        return self.terrain

    def _t0_tool_suppressed(self) -> bool:
        return self.t0_tool_off is not None and bool(self.t0_tool_off())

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
        if pool:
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
        if pool or phys:  # grains / wheels rest on it (z = 0 = terrain base); the T0 heaps do
            # not collide (physical: the wheel support boxes follow them)
            self.scene.add_entity(gs.morphs.Plane(visualization=not c.scenery))
        elif not c.scenery:  # the quarry floor replaces the plane in the picture
            self.scene.add_entity(gs.morphs.Plane(collision=False))
        urdf = self.unit.display_urdf(Path(c.out_dir) / "urdf")
        # in a scene with gravity the display URDF does not fall between the poses
        umat = ({"material": gs.materials.Rigid(gravity_compensation=1.0)}
                if pool else {})
        if phys:  # drawn only (Kinematic: no display joint is dynamic), posed from the body
            self.robot = self.scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True),
                                               material=gs.materials.Kinematic())
            self.unit.add_entities(self.scene, gs, Path(c.out_dir), c.physical_params)
        else:
            self.robot = self.scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True,
                                                              collision=False), **umat)
        if pool:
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
        if pool:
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

    # ------------------------------------------------------------------ grain pool
    # Rigid grain pool (T1). Only used
    # when n_grains > 0; the T0 path does not call any of this.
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
        sp = self.spec
        self._proxy_def = {} if sp.kind == "dump_truck" else {
            "blade_proxy" if sp.kind == "dozer" else "bucket_proxy":
            (proxy_plates(sp.kind, sp.tool.geometry), sp.tool.link)}
        pdir = Path(c.out_dir) / "proxy" / c.machine
        for name, (plates, _) in self._proxy_def.items():
            self.proxies[name] = add_tool_proxy(self.scene, plates, name, pdir)
        # generic opening: a backhoe bucket opens along other axes
        self.pool = add_proxy_grain_pool(self, self.n_grains, generic_opening=True)

    def _proxy_targets(self) -> dict:
        return {name: self.link_T(link) for name, (_, link) in self._proxy_def.items()}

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
        `OwnSceneFleet._carry_grains`). `drive_proxy` itself puts the proxy at T_b."""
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
