"""The scene behind `genesis_fleet.FleetSimulator`: a `MachineScene` of an excavator, a wheel loader
and two dump trucks (`FleetScene`) that the simulator commands, resets and draws at its own times,
its ground (`FleetPhysics`), its grains (`FleetGrains`) and its picture (`FleetView`). `FleetTruck`
is a truck of it as the scripts and the telemetry read it.

Its parts refer back to the simulator weakly, so that the scenes go with it."""
from __future__ import annotations

import weakref
from dataclasses import replace

import numpy as np

from coaria.backends.genesis_fleet import (
    EXC_PILE,
    EXCAVATOR_GROUPS,
    LOADER_PILE,
    LOADER_START,
    add_pool_shelf,
    add_quarry_collision,
)
from coaria.backends.machine_scene import (
    RELAX_HZ,
    MachineEntry,
    MachineScene,
    MachineSceneConfig,
    SceneMachine,
)
from coaria.backends.parts.truck_bed import grain_into_bed, spill_into_beds
from coaria.backends.render_setup import quality_of
from coaria.backends.scene_grains import SceneGrains
from coaria.backends.scene_physics import ScenePhysics
from coaria.backends.scene_view import SceneView
from coaria.policies.truck_route import RouteDriver

GRAIN_WARMUP_XY = (3.0, -12.0)  # on the floor of the quarry, between the two groups


def scene_config(sim) -> MachineSceneConfig:
    """The scene of `sim.cfg`. The excavator and the loader come first: a machine owns its grains
    under its place (`genesis_fleet.POOL_OWNERS`)."""
    c = sim.cfg
    params = c.physical_params.get("excavator")
    if params is None and sim.physical and c.scenery:
        # the quarry ground is a collision heightfield: sphere-pair rollers (a cylinder shakes on
        # it)
        from coaria.backends.site_physical import crawler_params
        params = replace(crawler_params(c.excavator), roller_shape="sphere_pair")
    park = EXCAVATOR_GROUPS[c.excavator]
    return MachineSceneConfig(
        machines=(MachineEntry("excavator", c.excavator, motion=c.motion,
                               joints=dict(park["init"]), params=params),
                  MachineEntry("loader", c.loader, LOADER_START, c.motion,
                               params=c.physical_params.get("loader")),
                  *(MachineEntry(n, c.truck, r.start(), "dynamic")
                    for n, r in sim.routes.items())),
        piles=(EXC_PILE, LOADER_PILE), material=c.material,
        terrain_origin=tuple(c.terrain_origin), terrain_size=tuple(c.terrain_size), cell=c.cell,
        resistance=c.resistance, relaxation=c.relaxation, physics_hz=c.physics_hz,
        out_dir=c.out_dir, contacts=False, particles=sim.particle_config,
        device=c.device if sim.particles else "cpu", grain_pool=sim.n_grains,
        grain_cohesion=c.grain_cohesion, grain_spawn_rate=c.grain_spawn_rate,
        grain_cut_fraction=c.grain_cut_fraction, grain_settle_time=c.grain_settle_time,
        grain_bucket_max=c.grain_bucket_max, hide_parked_grains=c.hide_parked_grains,
        cameras=tuple(c.cameras), camera_res=tuple(c.camera_res), camera_hz=c.control_hz,
        render_mode=c.render_mode, renderer=c.renderer, render_quality=c.render_quality,
        render_randomize=c.render_randomize, render_overrides=c.render_overrides,
        scenery=c.scenery, scenery_field=c.scenery_field, seed=c.seed)


class FleetScene(MachineScene):
    """`sim`: the `FleetSimulator`."""

    def __init__(self, sim) -> None:
        self._sim = weakref.ref(sim)
        self.side_spill = 0.0  # m3 of the tools' spills that went past a near bed
        super().__init__(scene_config(sim))
        for m in self._members:
            m.driven_by_host = True
        for bed in self._beds:
            bed.settle_every = self.cfg.physics_hz // RELAX_HZ  # as the slopes of the terrain

    # ------------------------------------------------------------------ parts
    def _make_grains(self) -> FleetGrains:
        return FleetGrains(self.cfg, self.n_grains, self._members, self.material)

    def _make_physics(self) -> FleetPhysics:
        return FleetPhysics(self.cfg, self._dynamic, self._grains, particles=self._particles)

    def _make_view(self) -> FleetView:
        return FleetView(self._sim(), self.cfg, self._members, self.material, self.timing,
                         self._grains, None, self._particles)

    def _check_rate(self, hz: int) -> None:
        """The stamps of `FleetSimulator` are whole ns, rounded down."""
        if hz % RELAX_HZ:
            raise ValueError(f"physics_hz must be a multiple of {RELAX_HZ}")

    def _check(self) -> None:
        """The layout is up to `genesis_fleet`: the trucks start outside the terrain."""

    # ------------------------------------------------------------------ episode
    def build(self) -> None:
        super().build()
        if self._view is not None:
            self._view.build()

    def new_episode(self) -> None:
        """With the configuration of now, which can have changed since the last one."""
        self.cfg = scene_config(self._sim())
        if self._grains is not None:
            self._grains.cfg = self._sim().cfg
        self.side_spill = 0.0
        self.clock.restart()
        self._new_episode()

    def _spill(self, out: float, geom, pose) -> float:
        def missed(volume: float) -> None:
            self.side_spill += volume
        return spill_into_beds(self._beds, out, geom, pose, missed,
                               None if self._grains is None else self._grains.spill)

    def spill_stats(self) -> dict[str, float]:
        """`FleetSimulator.stats`: only what is not 0."""
        rim = {m.name: m.bed.overflow for m in self._members if m.bed is not None}
        out = {"side_spill": self.side_spill, "rim_overflow": sum(rim.values()),
               **{f"rim_overflow_{n}": v for n, v in rim.items()}}
        return {k: v for k, v in out.items() if v > 0.0}

    def draw(self, stamp_ns: int) -> None:
        if self._view is not None:
            self._view.render(stamp_ns)

    # ------------------------------------------------------------------ what the simulator shows
    @property
    def body_scene(self):
        return self._physics.scene if self._physics is not None else None

    @property
    def cams(self) -> dict:
        return self._view.cams if self._view is not None else {}

    @property
    def pipe(self):
        return getattr(self._view, "pipe", None)

    @property
    def pool(self):
        return self._grains.pool if self._grains is not None else None

    @property
    def particles(self):
        """The `scene_particles.SceneParticles`, None without them."""
        return self._particles

    @property
    def proxies(self) -> dict:
        if self._particles is not None:
            return {t.member.name: px for t in self._particles.tools for px in t.proxies.values()}
        return self._grains.proxies if self._grains is not None else {}

    @property
    def grain_log(self) -> dict:
        return getattr(self._grains, "log", None) or {}  # from the build on


class FleetPhysics(ScenePhysics):
    """The bodies on the floor and between the walls of the quarry, or on a plane without
    scenery."""

    def _add_ground(self, gs, cfg) -> None:
        if not cfg.scenery:
            super()._add_ground(gs, cfg)
            return
        ctr = tuple(o + s / 2 for o, s in zip(cfg.terrain_origin, cfg.terrain_size, strict=True))
        add_quarry_collision(self.scene, ctr, cfg.seed, field=cfg.scenery_field)
        if self.particles is None:
            add_pool_shelf(self.scene)


class FleetGrains(SceneGrains):
    """`log["to_bed"]`: grains that ended in a truck bed, by truck."""

    def __init__(self, *args) -> None:
        super().__init__(*args)
        self._warmup_xy = GRAIN_WARMUP_XY

    def restart(self, terrain) -> None:
        super().restart(terrain)
        self.log["to_bed"] = {}

    def _to_bed(self, p: np.ndarray, vol: float) -> bool:
        bed = grain_into_bed(self.beds, p, vol)
        if bed is None:
            return False
        name = next(m.name for m in self.members if m.bed is bed)
        self.log["to_bed"][name] = self.log["to_bed"].get(name, 0) + 1
        return True


class FleetView(SceneView):
    """The picture of a `FleetSimulator`: its cameras and its background."""

    def __init__(self, sim, *args) -> None:
        self._sim = weakref.ref(sim)
        super().__init__(*args)
        self.quality = quality_of(sim.cfg)

    def check(self, cfg, members) -> None:
        """`FleetSimulator` has checked its configuration."""

    def camera_fov(self, name: str) -> float:
        ego = self._sim()._ego
        return float(ego[name].vfov_deg) if name in ego else super().camera_fov("")

    def camera_pose(self, name: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        pos, look, *up = self._sim().camera_pose(name)
        return pos, look, up[0] if up else np.array([0.0, 0.0, 1.0])

    def _static_meshes(self) -> list[tuple]:
        c = self.cfg
        return self._sim()._static_meshes(
            tuple(o + s / 2 for o, s in zip(c.terrain_origin, c.terrain_size, strict=True)))


class FleetTruck:
    """A dump truck of the scene (`member`) with the `RouteDriver` that drives it."""

    def __init__(self, member: SceneMachine, driver: RouteDriver) -> None:
        self.name, self.spec, self.driver = member.name, member.bed.spec, driver
        self.unit, self.bed = member.unit, member.bed

    @property
    def T(self) -> np.ndarray:
        """Pose of the chassis in the world."""
        return self.unit.base_T()

    @property
    def load(self):
        """The `VesselLoad` in the bed, in the frame of the bed (`bed.T`)."""
        return self.bed.load

    # -- what the driver does
    @property
    def phase(self) -> str:
        return self.driver.phase

    @property
    def parked(self) -> bool:
        return self.driver.parked

    @property
    def v_cmd(self) -> float:
        return self.driver.v_cmd

    @property
    def log(self) -> list[tuple[float, str]]:
        return self.driver.log

    # -- the simulated body, once it is built
    @property
    def _body(self):
        return self.unit.phys.truck

    @property
    def entity(self):
        return self._body.entity if self.unit.phys is not None else None

    @property
    def wheel_links(self) -> list[int]:
        return self._body.wheel_links

    @property
    def wheel_dofs(self) -> list[int]:
        return self._body.wheel_dofs

    @property
    def susp_dofs(self) -> list[int]:
        return self._body.susp_dofs

    @property
    def _payload_mass(self) -> float | None:
        return self._body._payload_mass


__all__ = ["FleetScene", "FleetTruck", "FleetView", "scene_config"]
