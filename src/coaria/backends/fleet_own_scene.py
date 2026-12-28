"""`FleetSimulator` with a Genesis scene of its own (`OwnSceneFleet`), for what `machine_scene` does
not offer: the ray tracer and Nyx. One Genesis scene holds the machines, the ground, the grains, and
what is drawn; particles are refused. `FleetSimulator(cfg)` picks this class
(`genesis_fleet.needs_own_scene`).

The trucks (`parts.truck_body.DumpTruck`) are rigid bodies with a fixed bed; excavator and loader
are kinematic or dynamic as `FleetConfig.motion` says. Kinematic tools move after the scene step,
dynamic ones get their commands and reactions before it."""
from __future__ import annotations

import time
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
        self.proxies = {}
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
        if self.pool is not None:  # after the machines' reset (proxy poses)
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
            if self.proxies:  # tool proxies: pose of the last tick -> the current one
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

    def _tool_geom(self, name: str):
        return (self.exc if name == "excavator" else self.loader).tool_geometry

    def _proxy_targets(self) -> dict:
        """World pose of every tool that has a proxy."""
        return {name: self._tool_T(name) for name in ("excavator", "loader")
                if name in self.proxies}

    def _drive_proxies(self) -> None:
        """Every proxy from its tool's pose of the last tick to the current one over the coming
        step; a pose jump carries the grains in the bucket."""
        T_now = self._proxy_targets()
        drive_proxies(self.proxies, self._T_prev, T_now, self.dt, jump_speed=POOL_JUMP_SPEED,
                      carry=self._carry_grains)
        self._T_prev = T_now

    def _tool_T(self, name: str) -> np.ndarray:
        """World pose of a tool's link (the excavator's bucket, the loader's bucket)."""
        return (self.exc if name == "excavator" else self.loader).tool_T()

    def _hook(self, name: str | None) -> None:
        """Point the shared terrain's cut sink at the grain pool, with this tool as the owner of what
        it spawns, or at nobody."""
        if self.pool is None:
            return
        self.terrain.cut_sink = self._pool_cut if name else None
        if name:
            self.pool.set_owner(POOL_OWNERS[name])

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
            gs.init(backend=gs.cpu, logging_level="warning", seed=c.seed)
        _disable_marker_xray()
        # grains: room for their contacts (genesis_wl's bound); T0 only: Genesis' default
        pairs = {"max_collision_pairs": max(300, 12 * self.n_grains)} if self.n_grains else {}
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=self.dt, substeps=2),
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
            self.exc.add_entities(self.scene, gs, self.out / "exc", pp)
            self.loader.add_entities(self.scene, gs, hollow_bucket=bool(self.n_grains))
            self.wl_robot = None
        else:
            self.wl_robot = self.scene.add_entity(gs.morphs.URDF(file=str(self.loader.urdf),
                                                                 fixed=True),
                                                  material=gs.materials.Kinematic())
        truck_urdf_path = self.out / "urdf" / "dump_truck.urdf"
        _write_atomic(truck_urdf_path, truck_urdf(self.trucks[0].spec,
                                                  suspension=self.trucks[0].suspension))
        truck_ents = [self.scene.add_entity(gs.morphs.URDF(file=str(truck_urdf_path),
                                                           visualization=False,
                                                           links_to_keep=["payload"]),
                                            material=gs.materials.Rigid(friction=1.0))
                      for _ in self.trucks]
        if self.physical:  # the physical excavator's work-link colliders meet the trucks and
            # the loader (contact bit, site_physical.set_tool_masks; docs/contacts.md)
            from coaria.backends.site_physical import add_tool_affinity
            for ent in truck_ents:
                add_tool_affinity(ent)
            add_tool_affinity(self.loader.entity)
        if self.n_grains:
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
        if self.pool is not None:
            self._pool_post_build()
        for tr, ent in zip(self.trucks, truck_ents, strict=True):
            tr.attach(ent)
        if self.physical:  # after the pool warm-up's scene reset, as the trucks
            self.exc.post_build()
            self.loader.post_build()
            if self.pool is not None:  # the proxy starts at the simulated excavator's tool
                self._T_prev = self._proxy_targets()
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
