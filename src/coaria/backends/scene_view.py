"""Pictures of a scene with several named machines (`machine_scene.MachineScene`): the Genesis
scene that draws the machines, the terrain and the material in the tools and truck beds, its cameras and its
interactive viewer.

Drawing only: the Genesis scene is never stepped, every machine is posed from its unit. Built at
the first picture, or earlier by the host (a viewer opens before the bodies are built); without
cameras and viewer the scene host makes no `SceneView` and imports no Genesis.

Cameras: "overview" and "top" stand still and show the start of the scene, "follow_<name>" rides
behind a machine, "ego_<name>" is fixed to its body (`robots.camera_mounts`); further fixed ones
come from the configuration."""
from __future__ import annotations

from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from coaria.backends.camera_ticks import CAMERA_MODES, CameraTicks
from coaria.backends.parts.conveyor import ConveyorFlow
from coaria.backends.parts.genesis_start import start_genesis
from coaria.backends.parts.scene_draw import (
    bed_load_mesh,
    draw_mesh,
    payload_mesh,
    payload_same,
    place_mesh,
    pose_entities,
    terrain_tile_meshes,
)
from coaria.backends.parts.util import _disable_marker_xray
from coaria.backends.render_setup import (
    CameraPipeline,
    camera_kwargs,
    make_mirror,
    quality_of,
    refuse_with_nyx,
    render_res,
    scene_kwargs,
    vis_options,
)
from coaria.backends.scene_particles import ParticlePicture
from coaria.rendering.ego_camera import ego_pose
from coaria.rendering.shading import fractal_noise
from coaria.robots.camera_mounts import ego_mount
from coaria.robots.registry import WHEEL_LOADER
from coaria.terrain.dig_area import dig_rectangle
from coaria.terrain.heightfield import BucketPose

SCENE_CAMERAS = ("overview", "top")
FOV_DEG = 55.0  # vertical field of view of every camera but the ego cameras


def check_view(cfg, members) -> None:
    """ValueError for camera and drawing options that a scene does not offer. No Genesis."""
    names = camera_names(cfg, members)
    own = sorted(set(cfg.camera_fixed) & set(camera_names(cfg, members, fixed=False)))
    if own:
        raise ValueError(f"camera_fixed: {own} are names of the scene's own cameras")
    unknown = sorted(set(cfg.cameras) - set(names))
    if unknown:
        raise ValueError(f"unknown cameras {unknown} (choose from {', '.join(names)})")
    if len(set(cfg.cameras)) != len(cfg.cameras):
        raise ValueError("a camera is named twice")
    if cfg.camera_hz < 1 or cfg.physics_hz % cfg.camera_hz:
        raise ValueError(f"camera_hz must divide physics_hz ({cfg.physics_hz})")
    if cfg.render_mode not in CAMERA_MODES:
        raise ValueError(f"render_mode must be one of {CAMERA_MODES}")
    if cfg.show_viewer and cfg.render_mode != "sync":
        raise ValueError(f"render_mode {cfg.render_mode!r} needs offscreen cameras "
                         "(no show_viewer)")
    q = quality_of(cfg)
    refuse_with_nyx(q, {"particles": cfg.particles is not None,
                        "render_mode='split'": cfg.render_mode == "split",
                        "show_viewer": cfg.show_viewer})
    if q.renderer == "raytracer" and cfg.render_mode == "split":
        raise ValueError("render_mode 'split' needs the rasterizer (not the ray tracer)")
    if cfg.depth_cameras:
        from coaria.rendering.depth_image import depth_refusal, validate_depth_cameras
        validate_depth_cameras(cfg.depth_cameras, cfg.cameras)
        reason = depth_refusal(q)
        if reason is not None:
            raise ValueError(f"depth_cameras: {reason}")
    for m in members:
        if f"ego_{m.name}" in cfg.cameras:
            ego_mount(m.model)


def camera_names(cfg, members, fixed: bool = True) -> list[str]:
    return [*SCENE_CAMERAS, *(f"follow_{m.name}" for m in members),
            *(f"ego_{m.name}" for m in members), *(cfg.camera_fixed if fixed else ())]


class SceneView:
    """Draws `members` (`machine_scene.SceneMachine`) on a terrain. The images are in `ticks`
    (`camera_ticks.CameraTicks`), whose `Picture` this is. `grains`:
    `scene_grains.SceneGrains`; `conveyor`: `parts.conveyor.Conveyor`;
    `particles`: `scene_particles.SceneParticles`."""

    keep_loads = True  # a drawn tool content is kept while it changed little (`payload_same`)

    def __init__(self, cfg, members, material, timing: dict[str, float], grains=None,
                 conveyor=None, particles=None) -> None:
        self.check(cfg, members)
        self.grains, self.conveyor, self.particles = grains, conveyor, particles
        self._beds = tuple(m.bed for m in members if m.bed is not None)
        self.cfg, self.members, self.material, self.timing = cfg, members, material, timing
        self.quality = quality_of(cfg)
        self.show_viewer = cfg.show_viewer
        self.every = max(1, cfg.physics_hz // cfg.camera_hz)  # ticks between two pictures
        self._mounts = {f"ego_{m.name}": (m, ego_mount(m.model)) for m in members
                        if f"ego_{m.name}" in cfg.cameras}
        self._follow = {f"follow_{m.name}": m for m in members}
        self.ticks = CameraTicks(self, cfg.render_mode, cfg.cameras, self.every, timing,
                                 cfg.depth_cameras)
        self.scene = None
        # RayTraceMirror or NyxMirror: the ray tracer and Nyx draw the meshes from it
        self.mirror = None
        self.cams: dict = {}
        self._drawn: dict = {}
        self._drawn_T: dict = {}
        self._drawn_sig: dict = {}
        self._overview = self._overview_poses()

    def check(self, cfg, members) -> None:
        check_view(cfg, members)

    # ------------------------------------------------------------------ episode
    def reset(self, terrain) -> None:
        """New episode on `terrain`: no image of the old one is left."""
        self.ticks.reset()
        self.terrain = terrain
        self._t = 0.0
        self._drawn_rev = -1
        self._h0 = terrain.height.copy()

    def render(self, stamp_ns: int) -> None:
        """Draw the current state; `stamp_ns` is its acquisition time."""
        self.build()
        self._t = 1e-9 * stamp_ns
        self.ticks.render(stamp_ns)

    def after_tick(self, tick: int, stamp_ns: int, due: bool) -> None:
        """End of a tick. `due`: the cameras show this state."""
        if self.ticks.mode == "split":
            self.build()
            self._t = 1e-9 * stamp_ns
            self.ticks.split_step(tick, due, stamp_ns)
        elif due:
            self.render(stamp_ns)
        self.pace()

    def pace(self) -> None:
        """End of a tick with a viewer that paces (`viewer_realtime_factor`): waits until the tick
        has lasted its time; the window stays responsive."""
        if self.show_viewer and self.cfg.viewer_realtime_factor is not None \
                and self.scene is not None:
            self.scene.visualizer.viewer.update_on_sim_step(advanced=True)

    def flush(self, take=None) -> int:
        """Read the images still on their way; the number read (`CameraTicks.flush`)."""
        return self.ticks.flush(take) if self.scene is not None else 0

    # ------------------------------------------------------------------ cameras
    def _overview_poses(self) -> dict:
        """Poses of the cameras that stand still: around the start poses, the piles and the
        ground that can be dug."""
        c = self.cfg
        dug = [] if c.dig_area is None else list(zip(*dig_rectangle(c.dig_area), strict=True))
        pts = np.array([m.entry.pose[:2] for m in self.members] + [p.center for p in c.piles] + dug
                       or [np.add(c.terrain_origin, np.multiply(c.terrain_size, 0.5))], float)
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        mid = np.array([*(0.5 * (lo + hi)), 0.5])
        r = 6.0 + 0.5 * float(np.linalg.norm(hi - lo))
        z = np.array([0.0, 0.0, 1.0])
        return {"overview": (mid + r * np.array([-0.75, -1.15, 0.8]), mid, z),
                "top": (mid + np.array([0.0, 0.0, 2.2 * r]), mid, np.array([0.0, 1.0, 0.0]))}

    def camera_fov(self, name: str) -> float:
        return float(self._mounts[name][1].vfov_deg) if name in self._mounts else FOV_DEG

    def camera_pose(self, name: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(position, look-at, up) in the world."""
        if name in self.cfg.camera_fixed:
            pos, look = self.cfg.camera_fixed[name]
            return np.asarray(pos, float), np.asarray(look, float), np.array([0.0, 0.0, 1.0])
        if name in self._mounts:
            m, mount = self._mounts[name]
            u = m.unit
            return ego_pose(u.base_T() if mount.parent == "base" else u.link_T(mount.parent),
                            mount)
        if name in self._follow:
            u = self._follow[name].unit
            fwd = np.array([np.cos(u.yaw), np.sin(u.yaw), 0.0])
            left = np.array([-fwd[1], fwd[0], 0.0])
            base = u.base_T()[:3, 3]
            up = np.array([0.0, 0.0, 1.0])
            return base - 11.0 * fwd - 6.0 * left + 6.0 * up, base + 2.0 * fwd + 0.8 * up, up
        return self._overview[name]

    def pose_camera(self, name: str, cam) -> None:
        pos, look, up = self.camera_pose(name)
        cam.set_pose(pos=pos, lookat=look, up=tuple(up))

    def ego_calibration(self, member) -> dict:
        """Entry of `core.sensors.SensorSetup.cameras` for the camera on `member`."""
        from coaria.backends.scene_sensors import mount_frame
        from coaria.rendering.ego_camera import optical_T, pinhole_K
        from coaria.rendering.quality import pinhole_refusal
        reason = pinhole_refusal(self.quality)
        if reason is not None:
            raise ValueError(f"camera ego_{member.name}: {reason}")
        name = f"ego_{member.name}"
        mount, res = self._mounts[name][1], tuple(self.cfg.camera_res)
        parent, T = mount_frame(member, mount.parent)
        return {"parent": parent, "T": T @ optical_T(mount), "res": res,
                "K": pinhole_K(self.camera_fov(name), res)}

    # ------------------------------------------------------------------ Genesis scene
    def build(self) -> None:
        if self.scene is not None:
            return
        import genesis as gs

        c = self.cfg
        start_genesis(c.device, c.seed)
        _disable_marker_xray()
        pos, look = self.viewer_pose()
        scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=1.0 / c.physics_hz, gravity=(0.0, 0.0, 0.0)),
            vis_options=vis_options(self.quality), **scene_kwargs(self.quality, nyx=True),
            **({} if self.particles is None else ParticlePicture.scene_options(self.particles)),
            viewer_options=gs.options.ViewerOptions(camera_pos=tuple(pos),
                                                    camera_lookat=tuple(look),
                                                    realtime_factor=c.viewer_realtime_factor),
            show_viewer=c.show_viewer)
        if not c.scenery and self.terrain.diggable is None:  # else a floor of `_static_meshes`
            scene.add_entity(gs.morphs.Plane(collision=False))
        self._robots = [(m, self._add_machine(scene, m)) for m in self.members]
        self._drawn_grains = None
        if self.grains is not None:  # the same grains again, only posed
            from coaria.backends.parts.grain_pool import GrainPool
            g = self.grains
            self._drawn_grains = GrainPool(SimpleNamespace(
                cfg=g.cfg, material=g.material, scene=scene, _tick=0), g.n)
        self._drawn_particles = (None if self.particles is None
                                 else ParticlePicture(scene, self.particles,
                                                      self.quality.renderer))
        self._add_cameras(scene)
        with self._building():
            scene.build()
        self.scene = scene
        if self._drawn_grains is not None:
            self._drawn_grains.post_build()
        self._dofs = [([j.name for j in ent.joints if j.n_dofs],
                       [j.dofs_idx_local[0] for j in ent.joints if j.n_dofs])
                      for _, ent in self._robots]
        self._setup_display()

    def _add_machine(self, scene, m):
        """The drawn entity of a machine, which `_pose_machines` poses."""
        import genesis as gs
        urdf = m.unit.urdf if m.kind == WHEEL_LOADER \
            else m.unit.display_urdf(Path(self.cfg.out_dir) / m.name / "urdf")
        return scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True),
                                material=gs.materials.Kinematic())

    def _add_cameras(self, scene) -> None:
        """`cams` and their image pipeline, before the scene is built; for Nyx also `mirror`."""
        c, res = self.cfg, render_res(self.quality, self.cfg.camera_res)
        if self.quality.renderer == "nyx":
            from coaria.backends.nyx_mirror import NyxMirror, add_nyx_camera
            # the static meshes, every terrain cell, room for the loads and the conveyor flow
            self.mirror = NyxMirror(sum(len(m.faces) for _, m in self._static_meshes()
                                        if m is not None)
                                    + 2 * self.terrain.nx * self.terrain.ny + 50_000,
                                    Path(c.out_dir) / "nyx")
            self.cams = {n: add_nyx_camera(scene, self.quality, res, self.camera_fov(n), far=600.0)
                         for n in c.cameras}
        else:
            self.cams = {n: scene.add_camera(res=res, pos=(0, -15, 5), lookat=(0, 0, 1),
                                             fov=self.camera_fov(n), far=600,
                                             **camera_kwargs(self.quality)) for n in c.cameras}
        self.pipe = CameraPipeline(self.quality, c.cameras, c.seed, depth=c.depth_cameras,
                                   far=600.0, res=c.camera_res)

    def _building(self):
        """Context for scene.build(): Nyx needs the place of its mirror in the built scene."""
        return self.mirror.building() if self.mirror is not None else nullcontext()

    def _setup_display(self) -> None:
        """What stands still, and the look of what changes; the scene is built."""
        from coaria.backends import scene_assets as A
        c = self.cfg
        if self.mirror is None:
            self.mirror = make_mirror(self.scene, self.quality)
        for key, mesh in self._static_meshes():
            self._replace(key, mesh)
        shape = self.terrain.height.shape
        rng = np.random.default_rng(c.seed + 3)
        self._noise = rng.normal(0, 1, shape)
        self._flow = (ConveyorFlow(self.conveyor, rng, c.seed + 50)
                      if self.conveyor is not None else None)
        self._fnoise = (fractal_noise(shape, np.random.default_rng(c.seed + 11))
                        if self.quality.terrain_detail else None)
        self._tiles = A.TerrainTiles(shape)
        self._floor = None
        if c.scenery and self.terrain.diggable is not None:
            self._floor = A.floor_colors(c.scenery_field, self._centre(), c.seed, self.terrain.xs,
                                         self.terrain.ys)
        from coaria.rendering.payload_heap import warm_up as warm_up_payload_heap
        warm_up_payload_heap()  # its kernels: here, not at the first load

    def viewer_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """Where the interactive viewer starts: (position, look-at)."""
        return self._overview["overview"][:2]

    def background_piles_y(self, hy: float) -> tuple[float, float]:
        """y from the centre of the terrain area to the two background stockpiles; `hy`: half its
        extent."""
        return max(hy + 9.0, 20.0), max(hy + 8.0, 22.0)

    def _centre(self) -> tuple[float, float]:
        """Centre of the terrain area."""
        c = self.cfg
        return (c.terrain_origin[0] + 0.5 * c.terrain_size[0],
                c.terrain_origin[1] + 0.5 * c.terrain_size[1])

    def _static_meshes(self) -> list[tuple]:
        """(key, mesh) of the background around the terrain area, and of the conveyor."""
        from coaria.backends import scene_assets as A
        c = self.cfg
        belt = self.conveyor.static_meshes() if self.conveyor is not None else []
        hole = A.floor_hole(self.terrain)
        if not c.scenery:
            return belt if hole is None else [("floor", A.checker_floor(hole)), *belt]
        ctr = self._centre()
        # background stockpiles beside the area
        dy1, dy2 = self.background_piles_y(0.5 * c.terrain_size[1])
        piles = [((ctr[0] - 22.0, ctr[1] + dy1), 8.0, 4.5, (0.55, 0.53, 0.50)),
                 ((ctr[0] + 24.0, ctr[1] + dy2), 7.0, 4.0, (0.66, 0.55, 0.42))]
        return [(f"scenery_{i}", m) for i, m in enumerate(
            A.field_scenery(c.scenery_field, ctr, c.seed, piles, hole=hole))] + belt

    def _replace(self, key: str, mesh, T=None) -> None:
        self._drawn_sig.pop(key, None)
        draw_mesh(self.scene, self.mirror, self._drawn, self._drawn_T, key, mesh, T)

    def pose_scene(self) -> None:
        """Machines, changed terrain tiles, tool contents, bed loads and the flow of the conveyor
        into the Genesis scene."""
        self.pose_bodies()
        self._draw_material()

    def pose_bodies(self) -> None:
        """Machines, grains and particles to where they are now."""
        self._pose_machines()
        self._pose_grains()
        if self._drawn_particles is not None:
            self._drawn_particles.pose()
            for key, mesh, T in self.particles.shown_proxies():
                place_mesh(self.scene, self.mirror, self._drawn, self._drawn_T, self._drawn_sig, key,
                           lambda _: True, lambda mesh=mesh: (mesh(), None), T, self._replace)

    def _pose_machines(self) -> None:
        pose_entities([(ent, [q.get(n, 0.0) for n in names], idx, m.unit.base_T())
                       for (m, ent), (names, idx) in zip(self._robots, self._dofs, strict=True)
                       for q in (m.unit.display_q(),)])

    def _pose_grains(self) -> None:
        if self._drawn_grains is not None:
            pool, active = self._drawn_grains, self.grains.pool.active
            pool.active = active.copy()
            if self.quality.renderer != "nyx":
                hidden = pool.show_active()
            elif hidden := pool.visibility is not None:
                self.mirror.hide(e for e, on in zip(pool.entities, active, strict=True) if not on)
            idx = np.flatnonzero(active) if hidden else np.arange(pool.n)
            if len(idx):  # hidden ones need no pose
                pos, quat = self.grains.poses()
                solver, links = self.scene.sim.rigid_solver, pool.links[idx]
                solver.set_base_links_pos(pos[idx], links)
                solver.set_base_links_quat(quat[idx], links)

    def _draw_material(self) -> None:
        t = self.terrain
        if t.revision != self._drawn_rev:
            for key, mesh in terrain_tile_meshes(
                    t, self._tiles, self.material.color, noise=self._noise, noise_amp=0.05,
                    pile_height=max((p.height for p in self.cfg.piles), default=1.0),
                    shade=(0.8, 0.25), detail=self.quality.terrain_detail, h0=self._h0,
                    fnoise=self._fnoise, floor=self._floor):
                self._replace(key, mesh)
            self._drawn_rev = t.revision
        for m in self.members:
            if m.bed is not None:
                self._pose_bed(f"load_{m.name}", m.bed)
                continue
            key, v, geom = f"load_{m.name}", m.payload_volume, m.unit.tool_geometry
            if geom is None or v <= 0.005:
                self._replace(key, None)
                continue
            T = m.unit.tool_T()
            up = T[2, :3].copy()

            def build(T=T, geom=geom, v=v, up=up):
                return payload_mesh(t, geom, BucketPose(T[:3, 3], T[:3, :3]), v,
                                    self.material.color, side_gap=0.05, shrink=0.95), (v, up)
            place_mesh(self.scene, self.mirror, self._drawn, self._drawn_T, self._drawn_sig, key,
                       lambda s, v=v, up=up: self.keep_loads and payload_same(s, v, up), build, T,
                       self._replace)
        if self._flow is not None:
            self._replace("flow", self._flow.mesh(self._t, self._beds, t))

    def _pose_bed(self, key: str, bed) -> None:
        """The load of a truck bed: a new mesh only when its surface changed."""
        load = bed.load
        if load.volume <= 0.005:
            self._replace(key, None)
            return
        sig = (load, load.hf.revision)  # a new episode has a new load
        place_mesh(self.scene, self.mirror, self._drawn, self._drawn_T, self._drawn_sig, key,
                   lambda s: s == sig,
                   lambda: (bed_load_mesh(load, self.material.color, shade=(0.85, 0.15),
                                          full_depth=1.5), sig), bed.T, self._replace)
