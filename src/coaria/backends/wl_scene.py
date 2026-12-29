"""The scenes behind `genesis_wl.GenesisWheelLoaderBackend`: a `MachineScene` of one wheel loader
(`LoaderScene`) that the backend commands, resets and draws at its own times. The backend also runs
the bucket and the start and end of the particles on the terrain (`GenesisWheelLoaderBackend._tool_part`) and has the parked truck.

Its parts refer back to the backend weakly, so that the scenes go with it."""
from __future__ import annotations

import time
import weakref

import numpy as np

from coaria.backends.genesis_site import Pile
from coaria.backends.machine_scene import (
    MachineEntry,
    MachineScene,
    MachineSceneConfig,
    SceneMachine,
)
from coaria.backends.parts.grain_pool import GrainPool
from coaria.backends.parts.pool_scene import add_proxy_grain_pool, add_tool_proxy, proxy_plates
from coaria.backends.parts.tool import _ToolSlot
from coaria.backends.render_setup import quality_of
from coaria.backends.scene_grains import SceneGrains
from coaria.backends.scene_particles import SceneParticles
from coaria.backends.scene_physics import ScenePhysics
from coaria.backends.scene_view import SceneView
from coaria.backends.wl_visuals import WLVisuals, machine_qpos
from coaria.core.scene import MachineLink
from coaria.robots.registry import WHEEL_LOADER
from coaria.terrain.heightfield import BucketPose

NAME = "machine"


def scene_config(be) -> MachineSceneConfig:
    """The scene of `be.cfg`. The cameras of render mode "async" are in another process."""
    c = be.cfg
    here = not be._async
    stepped = not be.kinematic or c.grain_pool or be.particles  # else there is nothing to pace
    return MachineSceneConfig(
        machines=(MachineEntry(NAME, c.model, motion=c.motion),),
        piles=(Pile(tuple(c.pile_center), c.pile_radius, c.pile_height, c.pile_top_radius,
                    c.pile_length),),
        material=c.material, terrain_origin=tuple(c.terrain_origin),
        terrain_size=tuple(c.terrain_size), cell=c.cell, resistance=c.resistance,
        relaxation=c.relaxation, physics_hz=c.physics_hz, out_dir=c.out_dir, contacts=False,
        grain_pool=c.grain_pool, grain_cohesion=c.grain_cohesion,
        cameras=tuple(c.cameras) if here else (), camera_res=tuple(c.camera_res),
        camera_hz=c.camera_hz, render_mode=c.render_mode if here else "sync", scenery=c.scenery,
        show_viewer=c.show_viewer,
        viewer_realtime_factor=c.viewer_realtime_factor if stepped else None, seed=c.seed,
        device=c.device, particles=be.particle_config)


class LoaderMember(SceneMachine):
    """The machine of the backend, whatever `be.unit` is."""

    driven_by_host = True

    def __init__(self, be, entry: MachineEntry, clock) -> None:
        self._be = weakref.ref(be)
        self.entry, self.kind, self.motion = entry, WHEEL_LOADER, entry.motion
        self.dynamic = not be.kinematic
        self.unit, self.slot, self.bed = be.unit, _ToolSlot(), None
        MachineLink.__init__(self, entry.name, entry.model, be.joint_schema, clock)

    def reset(self, terrain) -> None:
        """The backend resets its machine itself."""

    def add_body(self, scene, gs, cfg, hollow_bucket: bool, couple: bool | None = None) -> None:
        be = self._be()
        urdf = be._urdf_scene

        def rigid(**kw) -> dict:  # what the particles touch, in a scene that has them
            return {} if couple is None else {"material": gs.materials.Rigid(**kw)}
        body = scene.add_entity(gs.morphs.URDF(
            file=str(urdf), pos=(0, 0, be.spec.spawn_height), visualization=False),
            **rigid(coup_friction=0.5))
        boxes = [scene.add_entity(gs.morphs.Box(pos=(-120.0 - 3 * k, 30.0, -2.0),
                                                size=(2.0, 0.8, 1.0), fixed=True,
                                                visualization=False), **rigid(needs_coup=False))
                 for k in range(4 if be.cfg.wheel_support else 0)]
        self.unit.attach(scene, body, urdf, boxes)

    def bind_body(self) -> None:
        self._be()._physical_post_build()

    def restart_body(self) -> None:
        """The reset of the scene is enough."""

    def read_body(self) -> None:
        """The unit reads the simulation at every call."""

    def support(self, terrain) -> None:
        be = self._be()
        t0 = time.perf_counter()
        be._update_support()
        be.timing["support"] += time.perf_counter() - t0


class LoaderGrains(SceneGrains):
    """The grains of the backend: its hooks, its bucket proxy, and back into the terrain before the
    step instead of after it."""

    def __init__(self, be, cfg, n: int, members, material) -> None:
        self._be = weakref.ref(be)
        super().__init__(cfg, n, members, material)

    @property
    def cfg(self):
        """The configuration of the backend as it is now, not the copy of the scene."""
        return self._be().cfg

    @cfg.setter
    def cfg(self, _copy) -> None:
        pass

    def add_entities(self, scene) -> None:
        be, self.scene = self._be(), scene
        if be.kinematic:
            self.proxies[NAME] = add_tool_proxy(
                scene, proxy_plates(WHEEL_LOADER, be.spec.bucket), "bucket_proxy")
            self.pool = add_proxy_grain_pool(self, self.n, generic_opening=False)
        else:
            self.pool = GrainPool(self, self.n)

    def post_build(self) -> None:
        """The backend warms them up together with the wheel support."""
        for px in self.proxies.values():
            px.post_build()
        self.pool.post_build()

    def restart(self, terrain) -> None:
        """The backend attaches the pool to the terrain."""
        self.terrain, self._tick = terrain, 0

    def before_step(self) -> None:
        be = self._be()
        every = be.cfg.physics_hz // be.cfg.terrain_hz
        if self._tick % every == 0:
            self.pool.update(be.spec.bucket, be._pose, self.dt * every)
        self.pool.apply_cohesion(self.dt)
        if self.proxies:
            be._drive_proxy(self.dt)

    def after_step(self) -> None:
        self._tick += 1


class LoaderParticles(SceneParticles):
    """The particles of the backend, which calls `start` at its reset and `tick` before the bucket
    works on the terrain. The step itself only moves the bucket proxy."""

    def __init__(self, be, *args) -> None:
        self._be = weakref.ref(be)
        super().__init__(*args)

    def _proxy_name(self, t, part: str) -> str:
        return f"{part}_proxy"

    def _edge(self, t) -> np.ndarray:
        return self._be().gt.edge_pos

    def _event(self, name: str, ms: float) -> None:
        super()._event(name, ms)
        self._be().gt.activation_ms = ms

    def post_build(self) -> None:
        """The backend warms them up together with the wheel support."""
        for t in self.tools:
            for px in t.proxies.values():
                px.post_build()
        self.patch.post_build()

    def restart(self, terrain, volumes) -> None:
        """The machine is not at its start yet: the backend calls `start` when it is."""

    def start(self, terrain, volumes) -> None:
        super().restart(terrain, volumes)

    def tick(self, pose: BucketPose, refresh: bool) -> None:
        """Start or end, and with `refresh` the settled particles, for a bucket at `pose`."""
        (t,) = self.tools
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = pose.rotation, pose.origin
        self._life(t, {"bucket": T})
        if refresh:
            self._refresh([{"bucket": T}])

    def before_step(self) -> None:
        if self.tools[0].proxies:
            self._be()._drive_proxy(self.dt)

    def after_step(self, volumes) -> None:
        self._tick += 1


class LoaderScene(MachineScene):
    """`be`: the backend. Between two ticks the terrain holds the payload, as a terrain with a single
    tool does."""

    def __init__(self, be) -> None:
        self._be = weakref.ref(be)
        super().__init__(scene_config(be))
        self.timing = be.timing

    def _make_member(self, entry: MachineEntry) -> LoaderMember:
        return LoaderMember(self._be(), entry, self.clock)

    def _make_grains(self) -> LoaderGrains:
        return LoaderGrains(self._be(), self.cfg, self.n_grains, self._members, self.material)

    def _make_particles(self) -> LoaderParticles:
        return LoaderParticles(self._be(), self.cfg, self.cfg.particles, self._members,
                               self.material)

    def _make_physics(self) -> ScenePhysics:
        be = self._be()
        return ScenePhysics(self.cfg, self._dynamic, self._grains, particles=self._particles,
                            substeps=be.cfg.substeps, fixed_boxes=truck_boxes(be))

    def _make_view(self) -> LoaderView:
        return LoaderView(self._be(), self.cfg, self._members, self.material, self.timing,
                          self._grains, None, self._particles)

    def _check_rate(self, hz: int) -> None:
        """The backend has checked its configuration."""

    def _check(self) -> None:
        """The start is up to the configuration of the backend."""

    def new_episode(self) -> None:
        """With the configuration of now, which can have changed since the last one."""
        self.cfg = scene_config(self._be())
        self.clock.restart()
        self._new_episode()

    def _terrain_part(self) -> None:
        be = self._be()
        be._pose = be._tool_part(self.dt)

    def show(self) -> None:
        """End of a tick with a viewer: its machine and grains move with every tick, the material
        when the backend draws."""
        if self.cfg.show_viewer:
            self._view.pose_bodies()
            self._view.pace()

    # ------------------------------------------------------------------ what the backend shows
    @property
    def body_scene(self):
        """The Genesis scene that is stepped; None without a simulated machine, grains and
        particles."""
        return self._physics.scene if self._physics is not None else None

    @property
    def view(self) -> LoaderView | None:
        return self._view

    @property
    def pool(self) -> GrainPool | None:
        return self._grains.pool if self._grains is not None else None

    @property
    def particles(self) -> LoaderParticles | None:
        return self._particles

    @property
    def proxy(self):
        """The bucket plates that the grains or particles of a kinematic machine touch."""
        if self._particles is not None:
            return self._particles.tools[0].proxies.get("bucket")
        return self._grains.proxies.get(NAME) if self._grains is not None else None


class LoaderView(SceneView):
    """The drawn scene of the backend. What is drawn besides the machine and the grains, and the
    images, are those of `wl_visuals.WLVisuals` (`vis`)."""

    def __init__(self, be, *args) -> None:
        self._be = weakref.ref(be)
        super().__init__(*args)
        self.quality = quality_of(be.cfg)
        self.vis: WLVisuals | None = None

    def check(self, cfg, members) -> None:
        """The backend has checked its configuration."""

    def _add_machine(self, scene, m):
        """With a free base, as the simulated one: it takes that one's qpos."""
        import genesis as gs
        be = self._be()
        return scene.add_entity(gs.morphs.URDF(file=str(be._urdf_scene),
                                               pos=(0, 0, be.spec.spawn_height)),
                                material=gs.materials.Kinematic())

    def _pose_machines(self) -> None:
        self.robot.set_qpos(machine_qpos(self.robot, self._be()._machine_state()))

    def _add_cameras(self, scene) -> None:
        be = self._be()
        self.vis = WLVisuals(scene, be.cfg, be.spec, be.material, be.truck_T)
        if self.cfg.cameras:
            self.vis.add_cameras()
            self.mirror = self.vis.mirror  # NyxMirror

    def _building(self):
        return self.vis.building()

    def _setup_display(self) -> None:
        self.vis.setup()

    def viewer_pose(self) -> tuple:
        return (-6, -16, 8), (7, 0, 1)

    @property
    def robot(self):
        """The drawn machine."""
        return self._robots[0][1]

    @property
    def grain_visibility(self):
        """`grain_pool.EntityVisibility` of the drawn grains."""
        return self._drawn_grains.visibility


def truck_boxes(be) -> list[tuple]:
    """(centre, size, yaw [deg]) of the colliders of the parked truck in the world."""
    c = be.cfg
    if c.truck is None:
        return []
    boxes = list(c.truck.collision_boxes())
    if c.truck_walls:
        from coaria.robots.clearance import truck_wall_boxes
        boxes += truck_wall_boxes(c.truck)
    yaw = np.degrees(c.truck_pose[2])
    return [(tuple((be.truck_T @ np.array([*ctr, 1.0]))[:3]), size, yaw) for ctr, size in boxes]


__all__ = ["LoaderScene", "LoaderView", "scene_config", "truck_boxes"]
