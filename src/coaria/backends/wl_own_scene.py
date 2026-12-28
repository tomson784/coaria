"""`GenesisWheelLoaderBackend` with one Genesis scene of its own (`OwnSceneLoader`), for what
`machine_scene` does not offer: the ray tracer and Nyx. The scene holds the machine, the ground, the
grains and what is drawn. `GenesisWheelLoaderBackend(cfg)` picks
this class (`genesis_wl.needs_own_scene`); made directly it takes every configuration without
particles."""
from __future__ import annotations

import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, _n_contacts
from coaria.backends.parts.grain_pool import GrainPool
from coaria.backends.parts.pool_scene import add_proxy_grain_pool, add_tool_proxy
from coaria.backends.parts.util import _disable_marker_xray, _R_to_quat
from coaria.backends.wl_scene import truck_boxes
from coaria.backends.wl_visuals import WLVisuals
from coaria.terrain.heightfield import HeightfieldTerrain


class OwnSceneLoader(GenesisWheelLoaderBackend):
    """The wheel loader, its terrain, the parked truck and the pictures in one Genesis scene."""

    @property
    def _drawn_apart(self) -> bool:
        """`_advance` does not step the scene: its poses are read again per picture."""
        return self.kinematic and self.proxy is None

    def _draw(self, force: bool = False) -> None:
        if self.cfg.show_viewer:
            self._pose_display()
        super()._draw(force)

    # ------------------------------------------------------------------ build
    def _build_scene(self) -> None:
        import genesis as gs

        from coaria.backends.render_setup import quality_of, scene_kwargs, vis_options
        c = self.cfg
        if not getattr(gs, "_initialized", False):
            gs.init(backend=gs.cpu if c.device == "cpu" else gs.gpu, logging_level="warning",
                    seed=c.seed)
        _disable_marker_xray()
        n_rocks = c.grain_pool
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=1.0 / c.physics_hz, substeps=self._substeps),
            rigid_options=gs.options.RigidOptions(
                enable_self_collision=False, max_collision_pairs=max(300, 12 * n_rocks),
                multiplier_collision_broad_phase=8),
            vis_options=vis_options(quality_of(c)),
            **scene_kwargs(quality_of(c), nyx=True),
            viewer_options=gs.options.ViewerOptions(camera_pos=(-6, -16, 8),
                                                    camera_lookat=(7, 0, 1),
                                                    realtime_factor=c.viewer_realtime_factor),
            show_viewer=c.show_viewer)
        self.scene.add_entity(gs.morphs.Plane(visualization=not c.scenery))
        urdf = self._urdf_scene
        if self.kinematic:  # drawn only; the same free-base layout as the physical
            self.robot = self.scene.add_entity(  # one, so the render worker takes its qpos
                gs.morphs.URDF(file=str(urdf), pos=(0, 0, self.spec.spawn_height)),
                material=gs.materials.Kinematic())
        else:
            self.robot = self.scene.add_entity(
                gs.morphs.URDF(file=str(urdf), pos=(0, 0, self.spec.spawn_height)))
        self.patches = []
        if c.wheel_support:
            for k in range(4):
                self.patches.append(self.scene.add_entity(
                    gs.morphs.Box(pos=(-120.0 - 3 * k, 30.0, -2.0), size=(2.0, 0.8, 1.0),
                                  fixed=True, visualization=False)))
        if not self.kinematic:
            self.unit.attach(self.scene, self.robot, urdf, self.patches)
        if n_rocks and self.kinematic:
            # the grains hit a MeshSet proxy of the bucket plates (genesis_fleet's way)
            from coaria.terrain import tool_plates as TP
            self.proxy = add_tool_proxy(self.scene, TP.bucket_plates(self.spec.bucket),
                                        "bucket_proxy", Path(c.out_dir) / "proxy")
            self.grains = add_proxy_grain_pool(self, n_rocks, generic_opening=False)
        elif n_rocks:
            self.grains = GrainPool(self, n_rocks)
        for pos, size, yaw in truck_boxes(self):
            self.scene.add_entity(gs.morphs.Box(pos=pos, size=size, euler=(0.0, 0.0, yaw),
                                                fixed=True, visualization=False))
        if (c.cameras and not self._async) or c.show_viewer:
            self.vis = WLVisuals(self.scene, c, self.spec, self.material, self.truck_T)
            if not self._async:
                self.vis.add_cameras()
        with self.vis.building() if self.vis is not None else nullcontext():
            self.scene.build()
        if self.kinematic:
            self._kinematic_post_build()
        else:
            self._physical_post_build()
        self.patch_links = np.array([e.base_link.idx for e in self.patches], dtype=int)
        if self.grains is not None:
            self.grains.post_build()
        self._warmup()
        if self.vis is not None:
            self.vis.setup()

    def _kinematic_post_build(self) -> None:
        """Display dofs of the Kinematic entity (URDF joints of the KinematicLoader)."""
        names = set(self.unit.q)
        dofs = [(j.name, j.dofs_idx_local[0]) for j in self.robot.joints
                if j.n_dofs and j.name in names]
        self._display_dofs = ([n for n, _ in dofs], [i for _, i in dofs])
        if self.proxy is not None:
            self.proxy.post_build()

    def _pose_display(self) -> None:
        """The drawn machine of the kinematic motion (a Kinematic entity) to its pose; only the
        active grains are drawn."""
        if self.grains is not None:
            self.grains.show_active()
        if not self.kinematic:
            return
        k = self.unit
        T = k.base_T()
        q = k.display_q()
        names, idx = self._display_dofs
        r = self.robot
        r.set_pos(T[:3, 3])
        r.set_quat(_R_to_quat(T[:3, :3]))
        r.set_dofs_position(np.array([q.get(n, 0.0) for n in names]), idx)

    # ------------------------------------------------------------------ episode and tick
    def _new_episode(self) -> HeightfieldTerrain:
        c = self.cfg
        self.scene.reset()
        self._epoch += 1
        self._tick = 0
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               self.material, resistance=c.resistance, relaxation=c.relaxation)
        t.add_pile(c.pile_center, c.pile_radius, c.pile_height, c.pile_top_radius, c.pile_length)
        return t

    def _advance(self, dt: float) -> None:
        tm, terrain_every = self.timing, self.cfg.physics_hz // self.cfg.terrain_hz
        pose = self._tool_part(dt)
        t1 = time.perf_counter()
        self._update_support()
        t2 = time.perf_counter()
        if self.grains is not None:
            if self._tick % terrain_every == 0:
                self.grains.update(self.spec.bucket, pose, dt * terrain_every)
            self.grains.apply_cohesion(dt)
        tm["support"] += t2 - t1
        if self.proxy is not None:
            self._drive_proxy(dt)
        tm["grains"] += time.perf_counter() - t2
        t3 = time.perf_counter()
        if not self.kinematic or self.proxy is not None:  # kinematic, T0 only: nothing
            self.scene.step()                               # to simulate in Genesis
        t4 = time.perf_counter()
        self._tick += 1
        tm["physics"] += t4 - t3

    def _contact_count(self) -> int:
        return _n_contacts(self.scene)

    def _display_terrain(self):
        return self.terrain


__all__ = ["OwnSceneLoader"]
