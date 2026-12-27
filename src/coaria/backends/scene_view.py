"""Pictures of a scene with several named machines (`machine_scene.MachineScene`): the Genesis
scene that draws the machines, the terrain and the material in the tools and truck beds, its cameras and its
interactive viewer.

Drawing only: the Genesis scene is never stepped, every machine is posed from its unit. Built at
the first picture; without cameras and viewer the scene host makes no `SceneView` and imports no
Genesis.

Cameras: "overview" and "top" stand still and show the start of the scene, "follow_<name>" rides
behind a machine, "ego_<name>" is fixed to its body (`robots.camera_mounts`); further fixed ones
come from the configuration."""
from __future__ import annotations

import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from coaria.backends import gl_context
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
    RENDER_MODES,
    CameraFrames,
    CameraPipeline,
    camera_kwargs,
    quality_of,
    render_res,
    scene_kwargs,
    vis_options,
)
from coaria.rendering.ego_camera import ego_pose
from coaria.rendering.shading import fractal_noise
from coaria.robots.camera_mounts import ego_mount
from coaria.robots.registry import WHEEL_LOADER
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
    if cfg.render_mode not in RENDER_MODES:
        raise ValueError(f"render_mode must be one of {RENDER_MODES}")
    if cfg.show_viewer and cfg.render_mode != "sync":
        raise ValueError(f"render_mode {cfg.render_mode!r} needs offscreen cameras "
                         "(no show_viewer)")
    q = quality_of(cfg)
    if q.renderer != "rasterizer":
        raise ValueError(f"a scene of several machines is drawn by the rasterizer only, not by "
                         f"{q.renderer!r}")
    for m in members:
        if f"ego_{m.name}" in cfg.cameras:
            ego_mount(m.model)


def camera_names(cfg, members, fixed: bool = True) -> list[str]:
    return [*SCENE_CAMERAS, *(f"follow_{m.name}" for m in members),
            *(f"ego_{m.name}" for m in members), *(cfg.camera_fixed if fixed else ())]


class SceneView:
    """Draws `members` (`machine_scene.SceneMachine`) on a terrain. `frames` / `stamps`: the
    latest image of every camera and its acquisition time [ns]."""

    def __init__(self, cfg, members, material, timing: dict[str, float], grains=None) -> None:
        check_view(cfg, members)
        self.grains = grains  # `scene_grains.SceneGrains`
        self.cfg, self.members, self.material, self.timing = cfg, members, material, timing
        self.quality = quality_of(cfg)
        self.every = cfg.physics_hz // cfg.camera_hz  # ticks between two pictures
        self._mounts = {f"ego_{m.name}": (m, ego_mount(m.model)) for m in members
                        if f"ego_{m.name}" in cfg.cameras}
        self._follow = {f"follow_{m.name}": m for m in members}
        self.frames: dict[str, np.ndarray] = {}
        self.stamps: dict[str, int] = {}
        self._cam_frames = CameraFrames(self.frames, self.stamps, cfg.render_mode)
        self.scene = None
        self.cams: dict = {}
        self._drawn: dict = {}
        self._drawn_T: dict = {}
        self._drawn_sig: dict = {}
        self._overview = self._overview_poses()

    # ------------------------------------------------------------------ episode
    def reset(self, terrain) -> None:
        """New episode on `terrain`: no image of the old one is left."""
        self._cam_frames.discard()
        self.frames.clear()
        self.stamps.clear()
        self._drawn_rev = -1
        self._h0 = terrain.height.copy()

    def render(self, terrain, stamp_ns: int) -> None:
        """Draw the current state; `stamp_ns` is its acquisition time."""
        if self.scene is None:
            self._build(terrain)
        t0 = time.perf_counter()
        self._pose_scene(terrain)
        t1 = time.perf_counter()
        cf = self._cam_frames
        with gl_context.holding(self.cams.values()):
            cf.begin(self.pipe)  # deferred: the images of the previous camera tick
            for k, (name, cam) in enumerate(self.cams.items()):
                pos, look, up = self.camera_pose(name)
                cam.set_pose(pos=pos, lookat=look, up=tuple(up))
                # the scene is never stepped: force the renderer to re-read the poses
                cf.render(self.pipe, name, cam, stamp_ns, force_render=k == 0)
            cf.end(self.pipe)
        if self.cfg.show_viewer:
            self.scene.visualizer.update()
        self.timing["vis"] += t1 - t0
        self.timing["render"] += time.perf_counter() - t1

    def flush(self) -> int:
        """Read the images still pending (render_mode "deferred"); the number read."""
        if self.scene is None:
            return 0
        t = time.perf_counter()
        with gl_context.holding(self.cams.values()):
            n = self._cam_frames.flush(self.pipe)
        self.timing["render"] += time.perf_counter() - t
        return n

    # ------------------------------------------------------------------ cameras
    def _overview_poses(self) -> dict:
        """Poses of the cameras that stand still: around the start poses and the piles."""
        c = self.cfg
        pts = np.array([m.entry.pose[:2] for m in self.members] + [p.center for p in c.piles]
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
    def _build(self, terrain) -> None:
        import genesis as gs

        from coaria.backends import scene_assets as A
        c = self.cfg
        if not getattr(gs, "_initialized", False):
            gs.init(backend=gs.cpu, logging_level="warning", seed=c.seed)
        _disable_marker_xray()
        pos, look, _ = self._overview["overview"]
        scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=1.0 / c.physics_hz, gravity=(0.0, 0.0, 0.0)),
            vis_options=vis_options(self.quality), **scene_kwargs(self.quality),
            viewer_options=gs.options.ViewerOptions(camera_pos=tuple(pos),
                                                    camera_lookat=tuple(look),
                                                    realtime_factor=None),
            show_viewer=c.show_viewer)
        if not c.scenery:  # else the floor of the scenery
            scene.add_entity(gs.morphs.Plane(collision=False))
        self._robots = []
        for m in self.members:
            urdf = m.unit.urdf if m.kind == WHEEL_LOADER \
                else m.unit.display_urdf(Path(c.out_dir) / m.name / "urdf")
            ent = scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True),
                                   material=gs.materials.Kinematic())
            self._robots.append((m, ent))
        self._drawn_grains = None
        if self.grains is not None:  # the same grains again, only posed
            from coaria.backends.parts.grain_pool import GrainPool
            g = self.grains
            self._drawn_grains = GrainPool(SimpleNamespace(
                cfg=g.cfg, material=g.material, scene=scene, _tick=0), g.n)
        self.cams = {n: scene.add_camera(res=render_res(self.quality, c.camera_res),
                                         pos=(0, -15, 5), lookat=(0, 0, 1),
                                         fov=self.camera_fov(n), far=600,
                                         **camera_kwargs(self.quality)) for n in c.cameras}
        self.pipe = CameraPipeline(self.quality, c.cameras, c.seed, res=c.camera_res)
        scene.build()
        self.scene = scene
        if self._drawn_grains is not None:
            self._drawn_grains.post_build()
        self._dofs = [([j.name for j in ent.joints if j.n_dofs],
                       [j.dofs_idx_local[0] for j in ent.joints if j.n_dofs])
                      for _, ent in self._robots]
        for key, mesh in self._static_meshes(terrain):
            self._replace(key, mesh)
        shape = terrain.height.shape
        self._noise = np.random.default_rng(c.seed + 3).normal(0, 1, shape)
        self._fnoise = (fractal_noise(shape, np.random.default_rng(c.seed + 11))
                        if self.quality.terrain_detail else None)
        self._tiles = A.TerrainTiles(shape)
        self._peak = max((p.height for p in c.piles), default=1.0)
        from coaria.rendering.payload_heap import warm_up as warm_up_payload_heap
        warm_up_payload_heap()  # its kernels: here, not at the first load

    def _static_meshes(self, terrain) -> list[tuple]:
        """(key, mesh) of the background around the terrain area."""
        from coaria.backends import scene_assets as A
        c = self.cfg
        if not c.scenery:
            return []
        hx, hy = 0.5 * c.terrain_size[0], 0.5 * c.terrain_size[1]
        ctr = (c.terrain_origin[0] + hx, c.terrain_origin[1] + hy)
        # background stockpiles beside the area
        piles = [((ctr[0] - 22.0, ctr[1] + hy + 9.0), 8.0, 4.5, (0.55, 0.53, 0.50)),
                 ((ctr[0] + 24.0, ctr[1] + hy + 8.0), 7.0, 4.0, (0.66, 0.55, 0.42))]
        return [(f"scenery_{i}", m) for i, m in enumerate(
            A.field_scenery(c.scenery_field, ctr, c.seed, piles))]

    def _replace(self, key: str, mesh, T=None) -> None:
        self._drawn_sig.pop(key, None)
        draw_mesh(self.scene, None, self._drawn, self._drawn_T, key, mesh, T)

    def _pose_scene(self, terrain) -> None:
        """Machines, changed terrain tiles, tool contents and bed loads into the Genesis
        scene."""
        t = terrain
        pose_entities([(ent, [q.get(n, 0.0) for n in names], idx, m.unit.base_T())
                       for (m, ent), (names, idx) in zip(self._robots, self._dofs, strict=True)
                       for q in (m.unit.display_q(),)])
        if self._drawn_grains is not None:
            pos, quat, active = self.grains.poses()
            solver, links = self.scene.sim.rigid_solver, self._drawn_grains.links
            solver.set_base_links_pos(pos, links)
            solver.set_base_links_quat(quat, links)
            self._drawn_grains.active = active
            self._drawn_grains.show_active()
        if t.revision != self._drawn_rev:
            for key, mesh in terrain_tile_meshes(
                    t, self._tiles, self.material.color, noise=self._noise, noise_amp=0.05,
                    pile_height=self._peak, shade=(0.8, 0.25), detail=self.quality.terrain_detail,
                    h0=self._h0, fnoise=self._fnoise):
                self._replace(key, mesh)
            self._drawn_rev = t.revision
        for m in self.members:
            if m.bed is not None:
                self._pose_bed(f"load_{m.name}", m.bed)
                continue
            key, v, geom = f"load_{m.name}", m.slot.payload_volume, m.unit.tool_geometry
            if geom is None or v <= 0.005:
                self._replace(key, None)
                continue
            T = m.unit.tool_T()
            up = T[2, :3].copy()

            def build(T=T, geom=geom, v=v, up=up):
                return payload_mesh(t, geom, BucketPose(T[:3, 3], T[:3, :3]), v,
                                    self.material.color, side_gap=0.05, shrink=0.95), (v, up)
            place_mesh(self.scene, None, self._drawn, self._drawn_T, self._drawn_sig, key,
                       lambda s, v=v, up=up: payload_same(s, v, up), build, T, self._replace)

    def _pose_bed(self, key: str, bed) -> None:
        """The load of a truck bed: a new mesh only when its surface changed."""
        load = bed.load
        if load.volume <= 0.005:
            self._replace(key, None)
            return
        sig = (load, load.hf.revision)  # a new episode has a new load
        place_mesh(self.scene, None, self._drawn, self._drawn_T, self._drawn_sig, key,
                   lambda s: s == sig,
                   lambda: (bed_load_mesh(load, self.material.color, shade=(0.85, 0.15),
                                          full_depth=1.5), sig), bed.T, self._replace)
