"""One scene with any number of named machines on one terrain and one clock (`MachineScene`).

Every machine takes joint-level commands under its name, whatever its kind: the inputs are its work
joints (URDF names) and its wheel / track drives (`site_joint.site_joint_schema`,
`parts.loader_kinematics.loader_joint_schema`), and the feedback holds what joint and wheel
encoders report. The rules of a command (clock, epoch, exclusive expiry, increasing sequence) and
the fallback on expiry are those of the single-machine backends (`core.command_slot`).

    scene = MachineScene(MachineSceneConfig(
        machines=(MachineEntry("loader_1", "cad_wl", (0.0, 0.0, 0.0)),
                  MachineEntry("digger_1", "cad_backhoe", (0.0, 8.0, 0.0))),
        piles=(Pile((8.0, 0.0), 2.0, 1.1),)))
    scene.connect()
    obs = scene.reset(seed=0)                    # {name: Observation}
    scene.machines["loader_1"].send_command(cmd)
    obs = scene.step(5)

Every machine has its own motion model (`MachineEntry.motion`). "dynamic": a simulated body with
limited drive forces, which gets the reaction of the soil and collides with the other dynamic
machines (`scene_physics`). "kinematic": the machine follows its commands within its speed limits,
on the terrain, and has no collision body: others pass through it. `machine_contacts` reports where
machines came close.

What any tool spills over the bed of a dump truck joins its load (`parts.truck_bed`). The load
rides and tips with the bed, falls over a board it is heaped above, and pours over the rear edge
of a tipped bed. A dynamic truck carries its mass. Tools pass through the load.

`grain_pool` rigid grains, shared by all machines, tumble out of what the tools cut and spill and
the beds pour, and go back into the terrain, a payload or a bed (`scene_grains`). 0: none.

`ground_truth` and `total_volume` are for evaluation only and never part of an observation.

Every machine can have sensors of its own (`MachineEntry.lidars`, `.sensor_suite`;
`scene_sensors`) and a camera on its body ("ego_<name>" of `cameras`). An observation holds, in
`sensors`, the point clouds and the suite frames released since the previous observation, and the
latest image of the machine's camera, with its depth image right after it. With a suite its `state`
stays empty: what the machine measures comes from its sensors and its feedback.

A belt conveyor (`conveyor`) feeds the truck bed under its head while `MachineScene.conveyor.on` is
set.

Pictures are optional (`cameras`, `show_viewer`; `scene_view`). Without them, without grains and
without a dynamic machine Genesis is not imported."""
from __future__ import annotations

import math
import re
import time
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from functools import partial
from pathlib import Path
from types import MappingProxyType

import numpy as np

from coaria.backends.parts.conveyor import Conveyor, ConveyorConfig
from coaria.backends.parts.grain_pool import resolve_pool_size
from coaria.backends.parts.loader_kinematics import (
    KinematicLoader,
    KinematicLoaderConfig,
    loader_joint_schema,
)
from coaria.backends.parts.scene_start import check_scenery, check_start, support_points
from coaria.backends.parts.tool import _ToolSlot
from coaria.backends.parts.truck_bed import HingedBed, spill_into_beds
from coaria.backends.site_config import Pile, SiteConfig, start_joints
from coaria.backends.site_joint import drive_layout, joint_feedback, site_joint_schema
from coaria.backends.site_physical import is_physical_site_machine
from coaria.backends.site_unit import make_site_unit
from coaria.core.contracts import ClockDomain, Observation, RobotState, SensorFrame, Stamp
from coaria.core.naming import (
    check_ground_grip,
    check_resistance,
    normalize_motion,
    render_fields,
    resolve_resistance,
)
from coaria.core.scene import MachineLink, SimClock, check_ticks
from coaria.core.sensors import SensorSetup
from coaria.robots.registry import (
    DUMP_TRUCK,
    EXCAVATOR,
    WHEEL_LOADER,
    default_motion,
    list_machines,
    machine_kind,
)
from coaria.robots.site_commands import SiteJointCommand, SiteState
from coaria.robots.site_machines import site_machine
from coaria.terrain.dig_area import (
    PitWatch,
    check_dig_area,
    check_pit_entry,
    dig_area_report,
    open_dig_area,
)
from coaria.terrain.firm import firm_soil_report, scene_firm_soil
from coaria.terrain.grip import grip_report, scene_grip
from coaria.terrain.heightfield import MATERIALS, FirmSoil, HeightfieldTerrain

RELAX_HZ = 20  # whole-grid slope relaxation
CONTACT_HZ = 10  # `machine_contacts`
CONTACT_NEAR = 0.15  # m: spacing of its surface samples, and the distance it reports below
_NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*")


@dataclass(frozen=True)
class MachineEntry:
    """One machine of a scene. `name`: its address (letters, digits and _, unique). `pose`:
    x [m], y [m], yaw [rad] of the base link at the start: between the tracks or wheels of a site
    machine, the rear axle of a wheel loader."""
    name: str
    model: str
    pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
    motion: str | None = None  # "dynamic" | "kinematic"; None: `registry.default_motion`
    joints: Mapping[str, float] | None = None  # role -> start value; None: the model's own
    lidars: tuple[str, ...] = ()  # mount names (`robots.lidar_mounts`), e.g. ("roof",)
    sensor_suite: str = ""  # "<id>/<version>" or a path (`machine_io.find_suite`); "": none
    # of the simulated body: `site_physical` CrawlerParams / PhysicalTruckParams, `fleet_physical`
    # PhysicalLoaderParams; None: the model's
    params: object = None
    # response to the commands (coaria.core.joint_response): "none" = at once, a model name or an
    # ActuatorConfig; None: that of the machine package, else "none". Read when the machine is made
    actuators: object = None


@render_fields()
@dataclass(frozen=True)
class MachineSceneConfig:
    machines: tuple[MachineEntry, ...] = ()
    piles: tuple[Pile, ...] = ()
    material: str = "crushed_stone"
    terrain_origin: tuple[float, float] = (-10.0, -15.0)
    terrain_size: tuple[float, float] = (40.0, 30.0)
    cell: float = 0.2  # m
    # digging resistance model of the terrain (coaria.terrain.resistance): "simple" | "wedge" (its
    # force is only logged for a kinematic machine; dynamic: cad_wl, cad_backhoe, cad_backhoe20
    # and cad_dozer only, it acts on the machine)
    # "auto": "wedge" where it acts on the machine, else "simple" (naming.resolve_resistance)
    resistance: str = "auto"
    # how the slopes of the terrain and of truck loads slump: "axis" | "isotropic"
    # (HeightfieldTerrain.relax)
    relaxation: str = "isotropic"
    # soil of the piles that set none, before they are dug: "loose" | "firm" (`coaria.terrain.firm`; material "soil",
    # no particles). firm_soil: a FirmSoil, or some of its values by name; None: of the material
    pile_soil: str = "loose"
    firm_soil: object = None
    # the part of the flat ground that can be dug (`coaria.terrain.dig_area`): x, y (its centre),
    # length along x, width along y, depth (m); None: no ground can be dug. Only
    # excavators and dump trucks, no grains (None = 0 then) or particles. ground_soil: "firm" (material "soil") | "loose"
    dig_area: tuple[float, float, float, float, float] | None = None
    ground_soil: str = "firm"
    # pit_entry: the machines go down into the `dig_area` (`coaria.terrain.pit_entry`), which may then
    # have any machine; False: they stay at the height of the ground. dig_ramp: it starts as a pit of
    # its full depth, with a ramp of 1 m in dig_ramp m at each end along x; None: not dug yet
    pit_entry: bool = False
    dig_ramp: float | None = None
    # with `pit_entry` and firm ground: "surface": loose soil carries tracks | "firm": tracks press through
    # it, at most 0.3 m, and stand on the firm soil
    track_support: str = "surface"
    # friction of the wheels and tracks of the dynamic machines: "fixed" (one value per machine) |
    # "soil" (from the soil under each of them, `coaria.terrain.grip`; not for every material)
    ground_grip: str = "fixed"
    conveyor: ConveyorConfig | None = None  # `parts.conveyor`
    physics_hz: int = 100
    out_dir: str = "outputs"
    contacts: bool = True  # `machine_contacts`
    grain_pool: int | None = 0  # rigid grains; None: 60 for a material with a GrainSpec, else 0
    grain_cohesion: float = 1.0  # scale of the cohesion and damping of the material (0: dry)
    grain_spawn_rate: float = 60.0  # grains/s of one machine
    grain_cut_fraction: float = 0.5  # at most this share of a cut, spill or pour becomes grains
    grain_settle_time: float = 0.8  # s
    grain_bucket_max: int = 12  # rigid grains in one bucket
    hide_parked_grains: bool = True  # draw only the active grains
    # pictures (`scene_view`): without cameras and viewer nothing is drawn, no Genesis
    cameras: tuple[str, ...] = ()  # overview | top | follow_<name> | ego_<name> | camera_fixed
    camera_fixed: Mapping[str, tuple] = field(default_factory=dict)  # name -> (pos, look-at)
    depth_cameras: tuple[str, ...] = ()  # those of `cameras` with a depth image (`depths`)
    camera_res: tuple[int, int] = (640, 360)
    camera_hz: int = 20
    render_mode: str = "sync"  # sync | deferred | split (`camera_ticks`)
    renderer: str = "rasterizer"
    render_quality: str = "fast"
    render_randomize: bool | None = None
    render_overrides: str = ""
    scenery: bool = True
    scenery_field: str = "pit"
    show_viewer: bool = False
    viewer_realtime_factor: float | None = None  # pacing by the viewer; None: none
    # EXPERIMENTAL `scene_particles.ParticleConfig` (device "gpu", grain_pool 0); None: no particles
    particles: object = None
    device: str = "cpu"  # that Genesis calculates on: "cpu" | "gpu"
    seed: int = 0  # of the pictures (camera model, ground texture, scenery)
    all_images: bool = False  # an observation holds every new image of the ego camera, not the last
    # LiDARs of all machines (`lidar_producer`)
    lidar_hz: int = 10
    lidar_pattern: str = "generic16"
    lidar_fields: str = "xyzi"  # xyzi | xyzirt
    lidar_objects: str = "off"  # seen besides the terrain: off | scene (other machines, loads,
    # grains) | all (also the own machine)
    lidar_wait: bool = True  # scan in the step, none lost; False: worker threads, a busy one skips


class SceneMachine(MachineLink):
    """One machine of a `MachineScene`, a `core.interfaces.MachinePort`."""

    # the host of the scene gives the unit its commands itself (`unit.send`), not `send_command`
    driven_by_host = False

    def __init__(self, entry: MachineEntry, cfg: MachineSceneConfig, material, clock: SimClock,
                 timing: dict[str, float]) -> None:
        kind = machine_kind(entry.model)
        if kind is None:
            raise ValueError(f"machine {entry.name!r}: unknown model {entry.model!r} (choose "
                             f"from {', '.join(list_machines(packages=True))}, or a machine "
                             "package on $COARIA_MACHINE_PATH)")
        self.entry = entry
        self.kind = kind
        self._timing = timing
        self.slot: _ToolSlot
        self.bed: HingedBed | None = None  # of a dump truck
        self.layout = None  # drives of a machine that is not a wheel loader (`drive_layout`)
        self.motion = normalize_motion(entry.motion or default_motion(entry.model),
                                       "MachineEntry.motion")
        self.dynamic = self.motion == "dynamic"
        out = Path(cfg.out_dir) / entry.name
        if kind == WHEEL_LOADER:
            check_resistance(cfg.resistance, self.motion, f"machine {entry.name!r}: resistance",
                             entry.model)
            from coaria.robots.packaged import package_wl_config
            if entry.joints:
                raise ValueError(f"machine {entry.name!r}: a wheel loader starts with its joints "
                                 "at 0")
            rates = {k: v for k, v in package_wl_config(entry.model).items()
                     if k in KinematicLoaderConfig.__dataclass_fields__}
            lc = KinematicLoaderConfig(model=entry.model, start=tuple(entry.pose),
                                       actuators=entry.actuators, **rates)
            if self.dynamic:
                from coaria.backends.fleet_physical import PhysicalLoader
                self.unit = PhysicalLoader(lc, material, out, entry.params)
            else:
                self.unit = KinematicLoader(lc, material, out)
            spec = self.unit.spec
            schema = loader_joint_schema(spec, lc)
            self.work_joints = (spec.steer_joint, spec.boom_joint, spec.bucket_joint)
            self.drives = tuple(spec.wheel_joints)
        else:
            spec = site_machine(entry.model)
            if self.dynamic and not is_physical_site_machine(entry.model):
                raise ValueError(f"machine {entry.name!r}: {entry.model} has no dynamic motion "
                                 "model")
            if spec.tool is not None:
                check_resistance(cfg.resistance, self.motion, f"machine {entry.name!r}: resistance",
                                 entry.model)
            joints = start_joints(entry.model) if entry.joints is None else dict(entry.joints)
            unknown = sorted(set(joints) - set(spec.joints))
            if unknown:
                raise ValueError(f"machine {entry.name!r}: {entry.model} has no joints {unknown} "
                                 f"(roles: {', '.join(spec.joints)})")
            kin = spec.kinematics()
            sc = SiteConfig(machine=entry.model, material=cfg.material, start=tuple(entry.pose),
                            init_joints=joints, physics_hz=cfg.physics_hz, out_dir=str(out),
                            motion=self.motion, resistance=cfg.resistance,
                            actuators=entry.actuators, pit_entry=cfg.pit_entry)
            self.unit = make_site_unit(sc, spec, kin, material, timing)
            if spec.kind == DUMP_TRUCK:
                self.bed = HingedBed(self.unit, material, cfg.relaxation)
            schema = site_joint_schema(entry.model)
            self.layout = drive_layout(entry.model)
            self.work_joints = tuple(spec.joints.values())
            self.drives = self.layout.names
        super().__init__(entry.name, entry.model, schema, clock)

    def check_joints(self) -> None:
        """ValueError for start joints outside their limits, or for joints that take torques in
        the kinematic motion model."""
        if self.kind == WHEEL_LOADER:
            return
        u = self.unit
        for role, v in u.cfg.init_joints.items():
            lo, hi = u.kin.limits(u.spec.joints[role])
            if not lo <= v <= hi:  # also NaN
                raise ValueError(f"machine {self.name!r}: joints[{role!r}] = {v:g} is outside "
                                 f"{lo:g} to {hi:g}")
        u.check_joint_modes()

    # ------------------------------------------------------------------ episode
    def reset(self, terrain: HeightfieldTerrain) -> None:
        self.commands.reset()
        self.slot = _ToolSlot()
        if self.bed is not None:
            self.bed.clear()
            if self.dynamic and self.unit.phys is not None:
                self.unit.phys.payload_changed()
        self.unit.reset(terrain)
        if self.kind == WHEEL_LOADER:
            self.unit.slot = self.slot
            if not self.dynamic:
                self.unit.place(terrain)
        self._dq = dict.fromkeys(self.work_joints, 0.0)

    def apply_command(self) -> None:
        """The inputs of this tick to the unit."""
        if self.driven_by_host:
            return
        inputs, ok = self.take_inputs()
        self.unit.send(SiteJointCommand(inputs, hold=not ok))

    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Motion of one tick (a dynamic machine: its actuator targets) and the tool on the shared
        terrain, with this tool's state."""
        u = self.unit
        q0 = {j: u.q[j] for j in self.work_joints}
        if self.kind == WHEEL_LOADER:  # swaps its slot in for the tool step alone
            t0 = time.perf_counter()
            u.tick(dt, t_ns, terrain)
            self._timing["machine"] += time.perf_counter() - t0
        else:
            self.slot.swap_in(terrain)
            u.tick(dt, t_ns, terrain)
            self.slot.swap_out(terrain)
            if not self.dynamic:
                u.t += dt
        self._dq = {j: (u.q[j] - q0[j]) / dt for j in self.work_joints}

    def support(self, terrain: HeightfieldTerrain) -> None:
        """A dynamic machine after the relaxation: its wheel boxes or track plates."""
        t0 = time.perf_counter()
        self.unit.support(terrain)
        self._timing["terrain"] += time.perf_counter() - t0

    def machine_info(self):
        """What a `coaria.joint_io` converter may know about this machine (`MachineInfo`)."""
        if self.kind == WHEEL_LOADER:
            from coaria.joint_io import MachineInfo
            return MachineInfo(self.model, self.schema, self.work_joints, self.drives,
                               float(self.unit.spec.wheel_radius))
        from coaria.backends.site_joint import machine_info_of
        return machine_info_of(self.model)

    # ------------------------------------------------------------------ simulated body
    def add_body(self, scene, gs, cfg, hollow_bucket: bool, couple: bool | None = None) -> None:
        """The body of a dynamic machine into a Genesis scene that is not built yet. `couple`: whether
        the particles touch it, None in a scene without particles."""
        from coaria.backends.site_physical import add_tool_affinity
        u = self.unit
        if self.kind == WHEEL_LOADER:
            u.add_entities(scene, gs, hollow_bucket=hollow_bucket,
                           particles=couple is not None, couple=bool(couple))
            add_tool_affinity(u.entity)
        else:
            u.add_entities(scene, gs, Path(cfg.out_dir) / self.name, self.entry.params,
                           couple is not None)
            add_tool_affinity(u.phys.entity)

    def bind_body(self) -> None:
        """After the scene is built."""
        self.unit.post_build()

    def restart_body(self) -> None:
        """At the start pose at rest, after a reset of the scene."""
        self.unit.supports_parked()
        self.unit.restart()

    def read_body(self) -> None:
        """The state of the body after a step."""
        self.unit.sync()
        if self.kind != WHEEL_LOADER:
            self.unit.t += self.unit.dt

    def state(self) -> SiteState:
        """Ideal pose of the base, travel speed and joint angles by role, as the built-in motions take
        them (simulator only: no sensor gives them)."""
        u = self.unit
        if self.kind != WHEEL_LOADER:
            return u.state()
        s, T = u.spec, u.base_T()
        roles = {"steer": s.steer_joint, "boom": s.boom_joint, "bucket": s.bucket_joint}
        return SiteState(self.clock.stamp().ns / 1e9, float(u.x), float(u.y), float(u.yaw),
                         float(u.v), {r: float(u.q[j]) for r, j in roles.items()},
                         z=float(T[2, 3]), pitch=math.asin(min(max(float(T[2, 0]), -1.0), 1.0)))

    @property
    def payload_volume(self) -> float:
        """Bulk volume [m3] in the tool, or in the bed of a dump truck. For evaluation only."""
        return self.slot.payload_volume if self.bed is None else self.bed.load.volume

    # ------------------------------------------------------------------ measurements
    def joint_velocity(self) -> dict[str, float]:
        """Velocities [rad/s] of the work joints: measured on a simulated body, else over the
        last tick."""
        return {**self._dq, **self.unit.joint_velocity()}

    def observe(self, sensors: tuple[SensorFrame, ...] = ()) -> Observation:
        u = self.unit
        if self.kind == WHEEL_LOADER:
            speeds, robot = u.drive_velocity(), u.observe(self.clock.stamp()).state
        else:
            speeds = u.drive_velocity(self.layout)
            robot = RobotState(vehicle_velocity=float(u.v))
        if self.entry.sensor_suite:
            robot = RobotState()
        values = joint_feedback(self.schema, self.work_joints, u.q, self.joint_velocity(),
                                self.drives, speeds)
        return Observation(self.clock.stamp(), robot, sensors, machine=self.feedback(values))


class MachineScene:
    """Any number of machines (`machines`, by name) on one T0 terrain with one clock. A
    `core.interfaces.SceneBackend`."""

    def __init__(self, cfg: MachineSceneConfig) -> None:
        self.cfg = cfg
        if cfg.device not in ("cpu", "gpu"):
            raise ValueError("device must be 'cpu' or 'gpu'")
        self._check_rate(cfg.physics_hz)
        self.tick_ns = 1_000_000_000 // cfg.physics_hz
        if cfg.material not in MATERIALS:
            raise ValueError(f"unknown material {cfg.material!r} (choose from "
                             f"{', '.join(MATERIALS)})")
        _check_names([e.name for e in cfg.machines])
        if cfg.resistance == "auto":
            self.cfg = cfg = replace(cfg, resistance=_auto_resistance(
                cfg.machines, cfg.particles))
        for e in cfg.machines:
            if len(e.pose) != 3 or not all(math.isfinite(v) for v in e.pose):
                raise ValueError(f"machine {e.name!r}: pose must be finite x, y, yaw")
        self.material = MATERIALS[cfg.material]
        self._check_dig_area()
        self._firm_soil()
        self.dt = 1.0 / cfg.physics_hz
        self.clock = SimClock(self.tick_ns)
        self.timing = {"machine": 0.0, "terrain": 0.0, "contacts": 0.0}
        self._members = tuple(self._make_member(e) for e in cfg.machines)
        self._check_joints()
        self.machines: Mapping[str, SceneMachine] = MappingProxyType(
            {m.name: m for m in self._members})
        self._dynamic = tuple(m for m in self._members if m.dynamic)
        self._beds = tuple(m.bed for m in self._members if m.bed is not None)
        pool = 0 if cfg.grain_pool is None and cfg.dig_area is not None else cfg.grain_pool
        self.n_grains = resolve_pool_size(pool, self.material, False)
        self.conveyor = (Conveyor(cfg.conveyor, self.material) if cfg.conveyor is not None
                         else None)
        self._grains = None
        if self.n_grains:
            self._grains = self._make_grains()
            self.timing["grains"] = 0.0
        check_ground_grip(cfg.ground_grip, motion="dynamic" if self._dynamic else "kinematic")
        scene_grip(self.material, cfg.ground_grip)  # ValueError if it has no values
        self._pour = tuple(self._grains.pour(m) if self._grains else None
                           for m in self._members if m.bed is not None)
        self._particles = None
        if cfg.particles is not None:
            self._particles = self._make_particles()
            self.timing["granular"] = 0.0
            for m in self._members:
                m.unit.tool_off = partial(self._particles.tool_off, m.name)
        self._stepped = bool(self._dynamic or self.n_grains or self._particles is not None)
        self._physics = None  # `scene_physics.ScenePhysics`, built by `connect`
        if self._stepped:
            self.timing["physics"] = 0.0
        self._monitor = _clash_monitor(self._members) if cfg.contacts else None
        self._view = None
        if cfg.cameras or cfg.show_viewer:
            self.timing.update(vis=0.0, render=0.0)
            self._view = self._make_view()
        self._images: dict[str, list[SensorFrame]] = {}  # by machine, with `all_images`
        self._image_ns: dict[str, int] = {}
        self._sensors = None
        if any(e.lidars or e.sensor_suite for e in cfg.machines):
            from coaria.backends.scene_sensors import SceneSensors
            self._sensors = SceneSensors(cfg, self._members, self._grains)
            self.timing["sensors"] = 0.0
        self._connected = False
        self._new_episode()
        self._check()

    def _make_member(self, entry: MachineEntry) -> SceneMachine:
        return SceneMachine(entry, self.cfg, self.material, self.clock, self.timing)

    def _make_grains(self):
        from coaria.backends.scene_grains import SceneGrains
        return SceneGrains(self.cfg, self.n_grains, self._members, self.material)

    def _make_particles(self):
        from coaria.backends.scene_particles import SceneParticles
        if self.n_grains:
            raise ValueError("rigid grains and particles cannot be in one scene")
        if self.material.display_stone_diameter is not None:
            raise ValueError(f"particles cannot be of a rocky material ({self.cfg.material!r})")
        return SceneParticles(self.cfg, self.cfg.particles, self._members, self.material)

    def _make_physics(self):
        from coaria.backends.scene_physics import ScenePhysics
        return ScenePhysics(self.cfg, self._dynamic, self._grains, particles=self._particles)

    def _make_view(self):
        from coaria.backends.scene_view import SceneView
        return SceneView(self.cfg, self._members, self.material, self.timing, self._grains,
                         self.conveyor, self._particles)

    def _firm_soil(self) -> FirmSoil | None:
        """Values of the firm soil, None if all soil is loose. ValueError if they do not fit."""
        c = self.cfg
        return scene_firm_soil(self.material, c.pile_soil, [p.soil for p in c.piles], c.firm_soil,
                               c.particles is not None,
                               None if c.dig_area is None else c.ground_soil)

    def _check_dig_area(self) -> None:
        """ValueError for a `dig_area` that does not fit its values or the scene."""
        c = self.cfg
        area = check_dig_area(c.dig_area, c.ground_soil)
        check_pit_entry(area, c.pit_entry, c.dig_ramp, c.track_support, c.ground_soil)
        if area is None:
            return
        if c.particles is not None or c.grain_pool:
            raise ValueError(f"dig_area cannot be combined with "
                             f"{'grains' if c.particles is None else 'particles'} "
                             "(set them to 0 or off)")
        if c.pit_entry:
            return
        kinds = [machine_kind(e.model) for e in c.machines]
        for e, kind in zip(c.machines, kinds, strict=True):
            if kind not in (EXCAVATOR, DUMP_TRUCK, None):  # None: `SceneMachine` says so
                raise ValueError(f"machine {e.name!r}: dig_area is only for scenes with "
                                 f"excavators and dump trucks, not {e.model!r} "
                                 "(others need pit_entry)")
        if EXCAVATOR not in kinds and None not in kinds:
            raise ValueError("dig_area needs an excavator in the scene (or pit_entry)")

    def dig_area_report(self) -> dict | None:
        """The ground that can be dug since the reset (`terrain.dig_area.dig_area_report`). For
        evaluation only."""
        return dig_area_report(self.terrain, self.cfg.dig_area, self.cfg.ground_soil, self._pits)

    def firm_soil_report(self) -> dict | None:
        """The firm soil since the reset (`terrain.firm.firm_soil_report`). For evaluation only."""
        return firm_soil_report(self.terrain, self.firm_start)

    def grip_report(self) -> dict | None:
        """The grip of wheels and tracks since the reset (`terrain.grip.grip_report`). For
        evaluation only."""
        g = getattr(self._physics, "grip", None)
        return grip_report(scene_grip(self.material, self.cfg.ground_grip),
                           {} if g is None else g.report())

    def _check_rate(self, hz: int) -> None:
        if 1_000_000_000 % hz or hz % RELAX_HZ:
            raise ValueError(f"physics_hz must divide 1e9 and be a multiple of {RELAX_HZ}")

    def _check_joints(self) -> None:
        for m in self._members:
            m.check_joints()

    def _check(self) -> None:
        """ValueError for a start that does not work out, or a background without room."""
        c = self.cfg
        if self._view is not None and c.scenery:
            check_scenery(c.scenery_field, c.terrain_origin, c.terrain_size, c.seed)
        check_start(self._members, self.terrain, c.piles)
        if self._particles is not None:
            self._particles.check(self.terrain)

    # ------------------------------------------------------------------ backend
    def build(self) -> None:
        """The simulated bodies and grains where the machines stand now, once; nothing without
        them."""
        if self.cfg.show_viewer:  # Genesis opens a viewer only while no other scene is built
            self._view.build()
        if self._stepped and self._physics is None:
            self._physics = self._make_physics()
            if self._grains is not None:
                self._grains.restart(self.terrain)
            if self._particles is not None:
                self._particles.restart(self.terrain, self._volumes)

    def connect(self) -> None:
        if self._physics is None:
            self._new_episode()  # the bodies are built where the machines start
            self.build()
        if self._sensors is not None:
            self._sensors.connect()
        self._connected = True
        self._restart()

    def disconnect(self) -> None:
        for m in self._members:
            m.commands.clear()
        if self._sensors is not None:
            self._sensors.close()
        self._connected = False

    def stamp(self) -> Stamp:
        return self.clock.stamp()

    def reset(self, *, seed: int = 0) -> dict[str, Observation]:
        """New episode: terrain, piles and machines at their start. Nothing in the scene is
        random, `seed` has no effect."""
        self._require()
        self._restart()
        return self.observe()

    def _restart(self) -> None:
        self.clock.restart()
        self._new_episode()
        if self._view is not None:
            self._view.render(0)
            self._keep_images()

    def step(self, ticks: int = 1) -> dict[str, Observation]:
        self._require()
        check_ticks(ticks)
        for _ in range(ticks):
            self._tick()
        return self.observe()

    def observe(self) -> dict[str, Observation]:
        """The observation of every machine by name. The image of its own camera ("ego_<name>")
        is in its `sensors` as "camera_ego" (with a depth image: a second frame under this name,
        encoding 32FC1), before the suite frames and the clouds
        ("lidar_<mount>"), which are handed out once."""
        own = self._sensors.by_name if self._sensors is not None else {}
        return {m.name: m.observe(self._ego_frames(m.name)
                                  + (own[m.name].take() if m.name in own else ()))
                for m in self._members}

    def _ego_frames(self, name: str) -> tuple[SensorFrame, ...]:
        if self.cfg.all_images:
            return tuple(self._images.pop(name, ()))
        return self._ego_images(name) if f"ego_{name}" in self.frames else ()

    def _ego_images(self, name: str, copy: bool = False) -> tuple[SensorFrame, ...]:
        """The latest image of the ego camera, with its depth image if it has one."""
        cam = f"ego_{name}"
        img, depth = self.frames[cam], self.depths.get(cam)
        st = Stamp(self.frame_stamps[cam], ClockDomain.SIM, self.clock.epoch)
        rgb = SensorFrame("camera_ego", st, "camera_ego_optical", "rgb8", img.shape, "uint8",
                          "cpu", img.copy() if copy else img)
        if depth is None:
            return (rgb,)
        from coaria.rendering.depth_image import depth_sensor_frame
        return rgb, depth_sensor_frame("ego", st, depth)

    def _keep_images(self) -> None:
        """`all_images`: the images that are new since the last call, for the observations."""
        if self.cfg.all_images:
            for m in self._members:
                ns = self.frame_stamps.get(f"ego_{m.name}")
                if ns != self._image_ns.get(m.name):
                    self._image_ns[m.name] = ns
                    self._images.setdefault(m.name, []).extend(self._ego_images(m.name, True))

    # ------------------------------------------------------------------ sensors
    def sensor_setups(self) -> dict[str, SensorSetup]:
        """Mounts, calibration and rates of the sensors of every machine by name. ValueError if a
        pinhole camera does not describe the images (`rendering.quality.pinhole_refusal`)."""
        own = self._sensors.by_name if self._sensors is not None else {}
        c, out = self.cfg, {}
        for m in self._members:
            cams = {}
            if f"ego_{m.name}" in c.cameras:
                cams["ego"] = self._view.ego_calibration(m)
            s = (own[m.name].setup(cams, c.camera_hz, c.lidar_hz) if m.name in own
                 else SensorSetup(cameras=cams, camera_hz=c.camera_hz))
            out[m.name] = (replace(s, depth_cameras=("ego",)) if f"ego_{m.name}" in c.depth_cameras
                           else s)
        return out

    def sensor_stats(self) -> dict[str, dict]:
        """Counters of the LiDARs and suites by machine."""
        return {n: s.stats() for n, s in self._sensors.by_name.items()} if self._sensors else {}

    # ------------------------------------------------------------------ pictures
    @property
    def frames(self) -> Mapping[str, np.ndarray]:
        """The latest image of every camera (h, w, 3), rgb8."""
        return self._view.ticks.frames if self._view is not None else {}

    @property
    def frame_stamps(self) -> Mapping[str, int]:
        """The acquisition time [ns] of each of `frames`."""
        return self._view.ticks.stamps if self._view is not None else {}

    @property
    def depths(self) -> Mapping[str, np.ndarray]:
        """The depth image [m] that belongs to the image in `frames`, of each of `depth_cameras`."""
        return self._view.ticks.depths if self._view is not None else {}

    def flush_render(self) -> int:
        """Read the images still on their way (end of a run in another render mode than "sync")
        into `frames`; the number read."""
        n = (self._view.flush(self._keep_images if self.cfg.all_images else None)
             if self._view is not None else 0)
        self._keep_images()
        return n

    def _require(self) -> None:
        if not self._connected:
            raise RuntimeError("scene is disconnected")

    # ------------------------------------------------------------------ evaluation only
    def total_volume(self) -> float:
        """Bulk volume [m3] of the terrain, of every tool, of every truck bed and of the active
        grains. The conveyor adds to it (`conveyor.fed`)."""
        return self.terrain.total_volume() + sum(m.payload_volume for m in self._members)

    def _volumes(self) -> tuple[float, float]:
        """Bulk volume [m3] in the tools and beds, and that the conveyor has fed."""
        return sum(m.payload_volume for m in self._members), self._fed()

    def _fed(self) -> float:
        return self.conveyor.fed if self.conveyor is not None else 0.0

    def ground_truth(self) -> dict[str, dict]:
        """By machine: base pose (x, y, yaw) and bulk volume in the tool or truck bed
        [m3]."""
        return {m.name: {"pose": (float(m.unit.x), float(m.unit.y), float(m.unit.yaw)),
                         "payload_volume": float(m.payload_volume)}
                for m in self._members}

    def grain_summary(self) -> dict | None:
        """What the rigid grains did since the reset; None without grains."""
        return self._grains.summary() if self._grains is not None else None

    def particle_summary(self) -> dict | None:
        """Settings and counts of the particles since the scene was made; None without them."""
        return self._particles.summary() if self._particles is not None else None

    def machine_contacts(self) -> dict:
        """Pairs of machines whose collision geometry came closer than `CONTACT_NEAR` since the
        reset, "a/b" -> how often, the smallest distance between their surface samples, the
        first and last time and the two links; checked at `CONTACT_HZ`. It does not act on the
        machines. {} when off."""
        if self._monitor is None:
            return {}
        out = {}
        for (a, b), st in self._monitor.machine_stats.items():
            if st.near_ticks:
                d = st.as_dict()
                out[f"{a}/{b}"] = {k: d[k] for k in ("episodes", "min_gap_m", "first_s", "last_s")}
                out[f"{a}/{b}"]["links"] = st.worst["links"]
        return out

    # ------------------------------------------------------------------ one episode
    def _new_episode(self) -> None:
        c = self.cfg
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               self.material, resistance=c.resistance,
                               relaxation=c.relaxation, firm_soil=self._firm_soil())
        self._pits = None
        if c.dig_area is not None:
            open_dig_area(t, c.dig_area, c.ground_soil, c.pit_entry, c.dig_ramp,
                          c.track_support)
            self._pits = PitWatch()
        for p in c.piles:
            t.add_pile(p.center, p.radius, p.height, p.top_radius, p.length,
                       firm=(p.soil or c.pile_soil) == "firm")
        self.firm_start = t.firm_volume()  # m3
        if self._beds or self.n_grains:
            self._hook_spill(t)
        self.terrain = t
        if self.conveyor is not None:
            self.conveyor.reset()
        for m in self._members:
            m.reset(t)
        if self._physics is not None:
            self._restart_bodies()
            if self._grains is not None:
                self._grains.restart(t)
        if self._monitor is not None:
            self._monitor.reset()
        if self._view is not None:
            self._view.reset(t)
        if self._physics is not None and self._particles is not None:  # its columns leave the terrain
            self._particles.restart(t, self._volumes)
        self._images.clear()
        self._image_ns.clear()
        if self._sensors is not None:
            self._sensors.reset(self.clock.epoch)

    def _hook_spill(self, t: HeightfieldTerrain) -> None:
        # a function, not the method: a deep copy of the terrain does not copy the scene
        t.spill_sink = lambda out, geom, pose: self._spill(out, geom, pose)

    def _restart_bodies(self) -> None:
        self._physics.restart()

    def _tool_cells(self, but: SceneMachine | None = None) -> np.ndarray | None:
        """Cells that the tools occupy, without that of `but`: no material flows into them."""
        masks = [m.slot.shove_blocked for m in self._members
                 if m is not but and m.slot.shove_blocked is not None]
        return np.logical_or.reduce(masks) if masks else None

    def _spill(self, out: float, geom, pose) -> float:
        """The part of a tool's spill that falls into truck beds or as grains."""
        return spill_into_beds(self._beds, out, geom, pose, lambda missed: None,
                               None if self._grains is None else self._grains.spill)

    def advance(self) -> None:
        """The physics of one tick: every command, every machine with its tool in the order of the
        configuration, the conveyor, the loads of the truck beds, one relaxation of the slopes, the
        step of the simulated bodies and grains, the clock. `step` adds the contact report, the
        pictures and the sensors."""
        for m in self._members:
            m.apply_command()
        self._terrain_part()
        self._bodies_part()
        self.clock.tick += 1

    def _terrain_part(self) -> None:
        """The machines with their tools, the conveyor, the bed loads and the slopes of one tick."""
        t, now = self.terrain, self.clock.stamp()
        for m in self._members:
            t.other_blocked = self._tool_cells(m)
            if self._grains is not None:
                self._grains.source(m)
            if self._particles is not None:
                self._particles.source(m)
            m.tick(self.dt, now.ns, t)
        t.other_blocked = None
        if self._physics is not None:
            self._physics.apply_reactions()
        if self._grains is not None:
            self._grains.source(None)
        if self._particles is not None:
            self._particles.source(None)
            for m in self._members:
                if m.bed is not None:
                    m.bed.pours = self._particles.pours(m)
        if self._beds or self.conveyor is not None:
            t0 = time.perf_counter()
            if self.conveyor is not None:
                self.conveyor.tick(self.dt, self._beds, t)
            for bed, grains in zip(self._beds, self._pour, strict=True):
                bed.tick(self.dt, t, grains)
            self.timing["terrain"] += time.perf_counter() - t0
        if self.clock.tick % (self.cfg.physics_hz // RELAX_HZ) == 0:
            t0 = time.perf_counter()
            t.other_blocked = self._tool_cells()  # the slots are out
            t.relax(iterations=2)
            t.other_blocked = None
            if self._pits is not None:
                self._pits.update(t, ((m.name, support_points(m)) for m in self._members),
                                  1.0 / RELAX_HZ)
            self.timing["terrain"] += time.perf_counter() - t0

    def _bodies_part(self) -> None:
        """The simulated bodies and the grains over one tick."""
        if self._physics is not None:
            for m in self._dynamic:
                m.support(self.terrain)
            t0 = time.perf_counter()
            if self._physics.grip is not None:
                self._physics.grip.update(self.terrain)
                self.timing["terrain"] += time.perf_counter() - t0
                t0 = time.perf_counter()
            if self._grains is not None:
                self._grains.before_step()
            if self._particles is not None:
                self._particles.before_step()
            t1 = time.perf_counter()
            self._physics.step()
            t2 = time.perf_counter()
            self.timing["physics"] += t2 - t1
            if self._grains is not None:
                self._grains.after_step()
                self.timing["grains"] += t1 - t0 + time.perf_counter() - t2
            if self._particles is not None:
                self._particles.after_step(self._volumes)
                self.timing["granular"] += t1 - t0 + time.perf_counter() - t2

    def _tick(self) -> None:
        self.advance()
        t = self.terrain
        if self._monitor is not None \
                and self.clock.tick % (self.cfg.physics_hz // CONTACT_HZ) == 0:
            t0 = time.perf_counter()
            self._monitor.update(self.clock.tick * self.dt)
            self.timing["contacts"] += time.perf_counter() - t0
        if self._view is not None:
            self._view.after_tick(self.clock.tick, self.clock.tick * self.tick_ns,
                                  self.clock.tick % self._view.every == 0)
            self._keep_images()
        if self._sensors is not None:
            t0 = time.perf_counter()
            self._sensors.after_tick(self.clock.tick, self.clock.stamp(), (lambda: t)
                                     if self._particles is None
                                     else self._particles.display_terrain)
            self.timing["sensors"] += time.perf_counter() - t0


def machine_entries(machines, motion: str | None = None, actuators: object = None
                    ) -> tuple[MachineEntry, ...]:
    """Entries of the `machines` of a configuration file with layout free (`coaria.sim_config`;
    yaw in degrees there). `motion`: for the machines that set none. `actuators`: for every
    machine, instead of its own."""
    return tuple(MachineEntry(m["name"], m["model"],
                              (m["pose"]["x"], m["pose"]["y"],
                               math.radians(m["pose"].get("yaw_deg", 0.0))),
                              m.get("motion", motion), lidars=tuple(m.get("lidars", ())),
                              sensor_suite=m.get("sensor_suite", ""),
                              actuators=m.get("actuators") if actuators is None else actuators)
                 for m in machines)


def pile_entries(piles) -> tuple[Pile, ...]:
    """The `piles` of such a file."""
    return tuple(Pile((p["x"], p["y"]), p["radius"], p["height"], p.get("top_radius", 0.0),
                      p.get("length", 0.0), p.get("soil")) for p in piles)


def _auto_resistance(machines: tuple[MachineEntry, ...], particles=None) -> str:
    """The resistance that "auto" stands for: the machines share one terrain and so one model."""
    tools = []
    for e in machines:
        kind = machine_kind(e.model)
        if kind == WHEEL_LOADER or kind and site_machine(e.model).tool is not None:
            motion = normalize_motion(e.motion or default_motion(e.model), "MachineEntry.motion")
            if motion == "dynamic":
                tools.append(e.model)
    region = particles is not None and any(t.scheme == "region" for t in particles.tools.values())
    return resolve_resistance("auto", "dynamic", tools, particles=region)


def _check_names(names: list[str]) -> None:
    for n in names:
        if not isinstance(n, str) or not _NAME.fullmatch(n):
            raise ValueError(f"machine name {n!r}: use letters, digits and _, a letter first")
    twice = sorted({n for n in names if names.count(n) > 1})
    if twice:
        raise ValueError(f"machine names used more than once: {', '.join(twice)}")


def _clash_monitor(members):
    """`ClashMonitor` over every pair of machines, None with fewer than two."""
    if len(members) < 2:
        return None
    from coaria.robots.clearance import ClashMonitor, body_clash_boxes
    mon, boxes = ClashMonitor(near=CONTACT_NEAR), {}
    for m in members:
        if m.model not in boxes:
            u = m.unit
            urdf = u.urdf if m.kind == WHEEL_LOADER else u.spec.urdf_text()
            boxes[m.model] = body_clash_boxes(urdf, spacing=CONTACT_NEAR)
        mon.add_body(m.name, boxes[m.model], m.unit.link_T)
    return mon


__all__ = ["MachineEntry", "MachineScene", "MachineSceneConfig", "SceneMachine",
           "machine_entries", "pile_entries"]
