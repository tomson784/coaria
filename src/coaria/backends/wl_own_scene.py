"""`GenesisWheelLoaderBackend` with one Genesis scene of its own (`OwnSceneLoader`), for what
`machine_scene` does not offer: the EXPERIMENTAL particle patch, the GPU backend, the ray tracer and
Nyx. The scene holds the machine, the ground, the grains or the particles, and what is drawn.
`GenesisWheelLoaderBackend(cfg)` picks this class (`genesis_wl.needs_own_scene`); made directly it
takes every configuration."""
from __future__ import annotations

import time
import warnings
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, _n_contacts
from coaria.backends.parts.grain_pool import GrainPool
from coaria.backends.parts.loader_kinematics import _calm_pose
from coaria.backends.parts.pool_scene import add_proxy_grain_pool, add_tool_proxy
from coaria.backends.parts.util import _disable_marker_xray, _R_to_quat
from coaria.backends.wl_scene import truck_boxes
from coaria.backends.wl_visuals import WLVisuals
from coaria.terrain.heightfield import BucketPose, HeightfieldTerrain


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

    def _init_particles(self) -> None:
        """Validate the options of the particle patch and resolve its automatic values."""
        from coaria.terrain.granular import GranularPatchSpec
        c = self.cfg
        self._feeder = None  # CutFeeder ("cut" scheme, built with the patch)
        if c.granular == "mpm" and c.device != "gpu":
            raise ValueError(f"granular={c.granular} needs device='gpu' (CPU measured far below "
                             "real time, docs/granular_entities.md §4)")
        if c.granular == "pbd" and c.device != "gpu":
            warnings.warn("granular=pbd on the CPU backend is unmeasured", stacklevel=4)
        if self.rocky:
            raise ValueError("a particle patch cannot be combined with a rocky material "
                             "(rock pool)")
        from coaria.backends.genesis_granular import (
            check_tool_width,
            resolve_budget,
            resolve_grid_density,
        )
        from coaria.terrain.granular_profile import (
            grid_density_for,
            is_coarse,
            resolve_mpm_substeps,
        )
        ps = c.granular_psize
        check_tool_width(c.model, self.spec.bucket.width, ps, "wheel_loader")
        # auto values resolved into the config (0 = auto): budget, grid density (MPM: checked
        # psize * grid_density <= 1; PBD has no grid)
        gd = (resolve_grid_density(ps, c.granular_grid_density) if c.granular == "mpm"
              else (c.granular_grid_density or grid_density_for(ps)))
        self.cfg = c = replace(c, particle_budget=resolve_budget(ps, c.particle_budget),
                               granular_grid_density=gd)
        if c.granular == "mpm" and is_coarse(ps, c.cell):
            # coarse psize only: the substep dt within the MPM stability bound of the grid
            # (psize <= cell keeps c.substeps as before, 2 by default; measured RTF unchanged)
            self._substeps = resolve_mpm_substeps(1.0 / c.physics_hz, gd, c.substeps,
                                                  "genesis_wl")
        spec = GranularPatchSpec(c.granular, tuple(c.granular_region), 0.0, c.granular_z_hi,
                                 c.granular_psize, c.particle_budget)
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               self.material, resistance=c.resistance, relaxation=c.relaxation)
        t.add_pile(c.pile_center, c.pile_radius, c.pile_height, c.pile_top_radius, c.pile_length)
        spec.validate(t)
        need = spec.required(t) if c.granular_scheme == "region" else 0
        if need > spec.budget:
            raise ValueError(f"granular region holds {need} particles, budget {spec.budget}: "
                             "shrink --granular-region or raise --particle-budget")
        self._patch_spec = spec
        from coaria.terrain.granular_lifecycle import PatchLifecycle, PatchTrigger
        # activate when the cutting edge enters the region; release when it leaves it or nears
        # the domain ceiling; 2 s before the next activation
        self._patch_life = PatchLifecycle(PatchTrigger(spec.region, ceiling_z=spec.z_hi - 0.3,
                                                       cooldown_s=2.0))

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
        extra = {}
        if self.particles:
            from .genesis_granular import GranularOptions, solver_scene_kwargs, vis_for_renderer
            # the ray tracer draws the surface reconstructed from the particles
            self._gopts = GranularOptions(kind=c.granular, grid_density=c.granular_grid_density,
                                          vis=vis_for_renderer(c.granular_vis,
                                                               quality_of(c).renderer),
                                          vis_requested=c.granular_vis,
                                          renderer=quality_of(c).renderer)
            extra.update(solver_scene_kwargs(self._patch_spec, self._gopts))
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=1.0 / c.physics_hz, substeps=self._substeps),
            rigid_options=gs.options.RigidOptions(
                enable_self_collision=False, max_collision_pairs=max(300, 12 * n_rocks),
                multiplier_collision_broad_phase=8),
            vis_options=vis_options(quality_of(c)),
            **scene_kwargs(quality_of(c), nyx=True),
            **extra,
            viewer_options=gs.options.ViewerOptions(camera_pos=(-6, -16, 8),
                                                    camera_lookat=(7, 0, 1),
                                                    realtime_factor=c.viewer_realtime_factor),
            show_viewer=c.show_viewer)
        # coupling with the particle solver: the ground plane and the machine couple
        # (every URDF link: per-link coupling exists only for the IPC coupler); the kinematic
        # wheel-support boxes and the truck colliders do not
        rigid = (lambda **kw: {"material": gs.materials.Rigid(**kw)}) if self.particles \
            else (lambda **kw: {})
        self.scene.add_entity(gs.morphs.Plane(visualization=not c.scenery),
                              **rigid(coup_friction=0.8))
        urdf = self._urdf_scene
        if self.kinematic:  # drawn only; the same free-base layout as the physical
            self.robot = self.scene.add_entity(  # one, so the render worker takes its qpos
                gs.morphs.URDF(file=str(urdf), pos=(0, 0, self.spec.spawn_height)),
                material=gs.materials.Kinematic())
        else:
            self.robot = self.scene.add_entity(
                gs.morphs.URDF(file=str(urdf), pos=(0, 0, self.spec.spawn_height)),
                **rigid(coup_friction=0.5))
        self.patches = []
        if c.wheel_support:
            for k in range(4):
                self.patches.append(self.scene.add_entity(
                    gs.morphs.Box(pos=(-120.0 - 3 * k, 30.0, -2.0), size=(2.0, 0.8, 1.0),
                                  fixed=True, visualization=False), **rigid(needs_coup=False)))
        if not self.kinematic:
            self.unit.attach(self.scene, self.robot, urdf, self.patches)
        if (n_rocks or self.particles) and self.kinematic:
            # the grains / particles hit a MeshSet proxy of the bucket plates (genesis_fleet's
            # way; particles too)
            from coaria.terrain import tool_plates as TP
            self.proxy = add_tool_proxy(self.scene, TP.bucket_plates(self.spec.bucket),
                                        "bucket_proxy", Path(c.out_dir) / "proxy")
            if n_rocks:
                self.grains = add_proxy_grain_pool(self, n_rocks, generic_opening=False)
        elif n_rocks:
            self.grains = GrainPool(self, n_rocks)
        for pos, size, yaw in truck_boxes(self):
            self.scene.add_entity(gs.morphs.Box(pos=pos, size=size, euler=(0.0, 0.0, yaw),
                                                fixed=True, visualization=False),
                                  **rigid(needs_coup=False))
        if self.particles:
            from .genesis_granular import GenesisParticlePatch
            self.patch = GenesisParticlePatch(self.scene, self._patch_spec, self._gopts,
                                              self.material)
            # overlay heightfield only for a consumer that reads it (async renderer, LiDAR)
            self.patch.want_overlay = bool(self._async or c.lidars)
            if c.granular_scheme == "cut":
                from coaria.terrain.granular_lifecycle import CutFeeder

                from .genesis_granular import in_domain
                sp, go = self._patch_spec, self._gopts
                self._feeder = CutFeeder(
                    self.patch, self.spec.bucket, c.granular_spawn,
                    lambda p: in_domain(p, sp, go) & (p[:, 2] < sp.z_hi))
                if self.kinematic:  # a kinematic pose jump gives no particle velocity
                    self._feeder.calm = _calm_pose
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
        if self.patch is not None:
            self.patch.post_build()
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

    # ------------------------------------------------------------------ particle patch
    def _reset_particles(self, t: HeightfieldTerrain) -> None:
        c = self.cfg
        self.patch.reset()
        self._patch_life.reset()
        self.gt.activation_ms = 0.0
        if self._feeder is not None:
            self._feeder.reset(t)
        if c.granular_scene == "small_pile" and c.granular_scheme == "region":
            self.gt.activation_ms = self.patch.activate(t)  # whole small pile -> particles

    def _particle_truth(self, g) -> None:
        pt = self.patch
        g.patch_state = pt.state
        g.particle_volume = pt.held_volume()
        g.particles_active = pt.n_active
        g.particles_in_bucket_volume = pt.in_bucket_volume
        g.particles_lost = pt.nonfinite + pt.stats["n_outside"]

    def _carry_held(self, T_a: np.ndarray, T_b: np.ndarray) -> None:
        super()._carry_held(T_a, T_b)
        if self.patch is not None:  # the particles the bucket holds
            lg, pa = self.proxy_log, BucketPose(T_a[:3, 3].copy(), T_a[:3, :3].copy())
            lg["carried_particles"] = lg.get("carried_particles", 0) + self.patch.carry(
                self._in_bucket_fn(pa), T_a, T_b)

    def _display_terrain(self):
        """T0 with the particle overlay."""
        if self.patch is None:
            return self.terrain
        from coaria.terrain.granular import OverlayTerrainView
        return OverlayTerrainView(self.terrain, self.patch)

    def _in_bucket_fn(self, pose: BucketPose):
        """Particle classifier for the in-bucket ground truth and the release split: inside the
        profile (widened by psize) or heaped above the mouth (coaria.terrain.granular)."""
        from coaria.terrain.granular import bucket_hold_mask
        from coaria.terrain.granular_profile import hold_tol
        geom = self.spec.bucket
        tol = hold_tol(self.cfg.granular_psize)
        repose = float(self.material.repose_angle_deg)
        up_b = pose.rotation[2, :]  # world up in the bucket frame

        def inside(p: np.ndarray) -> np.ndarray:
            return bucket_hold_mask((p - pose.origin) @ pose.rotation, geom, tol, repose, up_b)
        return inside

    def _granular_tick(self, pose: BucketPose, dt: float, refresh: bool) -> None:
        """Patch lifecycle: activate when the cutting edge enters the region with no T0 payload;
        release before the bucket can take particles out of the solver domain (edge leaves the
        region after having entered it, or nears the domain ceiling). Display / ground-truth
        refresh at the terrain rate."""
        if self.cfg.granular_scheme == "cut":
            self._granular_cut_tick(pose, dt, refresh)
            return
        pt, t = self.patch, self.terrain
        act = self._patch_life.tick(
            dt, self.gt.edge_pos, pt.state == "active",
            gate=lambda: t.payload_volume < 1e-9 and pt.spec.required(t) > 0)
        if act == "release":
            pt.release(t, self._in_bucket_fn(pose))
        elif act == "activate":
            self.gt.activation_ms = pt.activate(t)
        if refresh:
            pt.update(t, self._in_bucket_fn(pose))

    def _granular_cut_tick(self, pose: BucketPose, dt: float, refresh: bool) -> None:
        """Hybrid "cut" scheme (`CutFeeder`): arm the T0 cut sink while the edge is in the
        region (gate: no T0 payload); when it leaves the region or nears the ceiling, the held
        particles become the T0 payload. At the terrain rate, particles that reached the T0
        surface go back into it, then the display / ground-truth refresh."""
        fd, t = self._feeder, self.terrain
        act = self._patch_life.tick(dt, self.gt.edge_pos, fd.armed,
                                    gate=lambda: t.payload_volume < 1e-9)
        if act == "activate":
            fd.arm(t)
        elif act == "release":
            fd.disarm(t, self._in_bucket_fn(pose))
        if refresh:
            fd.refresh(t, self._in_bucket_fn(pose))


__all__ = ["OwnSceneLoader"]
