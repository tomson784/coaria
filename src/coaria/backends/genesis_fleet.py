"""Several machines working on one shared T0 terrain (`FleetSimulator`).

Demo of a coordinated loading operation (demo data, not site data):
- an excavator (`cad_backhoe` by default) digs a pile and loads dump truck A parked beside it,
- a wheel loader (`cad_wl`) loads dump truck B from another pile (V pattern),
- both trucks (`cad_truck`) drive in, wait while being loaded and drive away when their loader
  reports the last pass.

The simulator is a thin layer: this module holds the configuration, the layout and the cameras. The
machines, their soil, the grains and the pictures are a `machine_scene.MachineScene` of four
machines (`fleet_scene.FleetScene`). What the machines do comes from outside the scene, from a
`policies.fleet_demo.FleetDirector`: the scripts of the excavator and the loader, a
`policies.truck_route.RouteDriver` for each truck, and the dispatch signals between them.

Machines:
- excavator and wheel loader: dynamic or kinematic (`FleetConfig.motion`), as in any
  `MachineScene`. The loader takes the contract `Action`, so the same `TruckLoadingPolicy` drives
  it here and in `genesis_wl`;
- dump trucks: always simulated bodies (chassis, six wheels on spring-damper suspension
  `coaria.robots.dump_truck.Suspension`, bed), driven by wheel speeds. With scenery the ground is
  the floor of the quarry and its walls (a static heightfield of the field that the scenery shows),
  so no truck drives through a wall.

Rigid grains (T1; default for every material with a `GrainSpec`, `FleetConfig.grain_pool=0`: none):
`scene_grains`. A grain belongs to the tool that cut or spilled it (`POOL_OWNERS`).

Particles (EXPERIMENTAL; `FleetConfig.granular`): `scene_particles`, one patch for the excavator and
the wheel loader.

The ray tracer and Nyx, which draw no particles, need one Genesis scene for everything:
`fleet_own_scene.OwnSceneFleet`, which `FleetSimulator(cfg)` picks (`needs_own_scene`)."""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from coaria.backends.genesis_site import Pile
from coaria.backends.parts.grain_pool import GrainPool, resolve_pool_size  # noqa: F401 - re-export
from coaria.backends.parts.loader_kinematics import (  # noqa: F401 - re-exports
    POOL_JUMP_SPEED,
    KinematicLoader,
    KinematicLoaderConfig,
    _calm_pose,
    carry_grains,
)
from coaria.backends.parts.tool import _ToolSlot  # noqa: F401 - re-export
from coaria.backends.parts.truck_body import (  # noqa: F401 - re-exports
    CAD_TRUCK_WHEELS,
    DumpTruck,
    cad_truck_wheel_q,
)
from coaria.backends.parts.util import (  # noqa: F401 - re-exports
    _disable_marker_xray,
    _np,
    _quat_to_R,
    _R_to_quat,
    _rot_y,
    _rot_z,
    _write_atomic,
)
from coaria.backends.render_setup import RENDER_MODES, quality_of, refuse_with_nyx
from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.naming import (
    GRAIN_POOL_FIELDS,
    LEGACY_MOTION,
    check_resistance,
    normalize_motion,
    renamed_fields,
    render_fields,
    resolve_resistance,
    warn_renamed,
)
from coaria.policies.fleet_demo import FleetDirector
from coaria.policies.site_scripts import ExcavatorDigPolicy, ExcavatorScenario
from coaria.policies.truck_loading import LoaderGeometry, LoadingParams, TruckLoadingPolicy
from coaria.policies.truck_route import RouteDriver, TruckRoute, wheel_command
from coaria.rendering.ego_camera import ego_pose
from coaria.robots.camera_mounts import ego_mount
from coaria.robots.clearance import TruckSite
from coaria.robots.dump_truck import TRUCKS
from coaria.robots.site_machines import site_machine
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

QUARRY_COLLISION_HALF = 75.0  # m, half size of the collision heightfield around the pit centre


def add_quarry_collision(scene, center, seed: int = 0,
                         half: float = QUARRY_COLLISION_HALF, field: str = "pit"):
    """Static collision heightfield of the pit floor and walls: the same field as the scenery
    mesh (`scene_assets.field_heights`: open pit or former river), cropped to `half` m around the
    pit centre. Not drawn (the scenery mesh is)."""
    import genesis as gs

    from coaria.backends.scene_assets import field_heights
    xs, ys, Z = field_heights(field, center, seed)
    ix = np.flatnonzero(np.abs(xs - center[0]) <= half)
    iy = np.flatnonzero(np.abs(ys - center[1]) <= half)
    vs = 0.01
    hf = np.round(Z[ix[0]:ix[-1] + 1, iy[0]:iy[-1] + 1] / vs)
    return scene.add_entity(gs.morphs.Terrain(
        height_field=hf, horizontal_scale=float(xs[1] - xs[0]), vertical_scale=vs,
        pos=(float(xs[ix[0]]), float(ys[iy[0]]), 0.0), visualization=False))


# ---------------------------------------------------------------------------- fleet
@render_fields()  # renderer + render_quality, old presets photo / raytrace
@renamed_fields(**GRAIN_POOL_FIELDS,  # old rock_* names
                dynamics=("motion", LEGACY_MOTION))  # old dynamics="physical" (S4)
@dataclass
class FleetConfig:
    material: str = "crushed_stone"
    terrain_origin: tuple[float, float] = (-12.0, -44.0)
    terrain_size: tuple[float, float] = (36.0, 54.0)
    # T0 grid (m). 0.2 since 2026-12-11 (was 0.1): RTF of the 4-camera CAD run 0.74 -> 0.85
    # (fewer terrain cells to dig / relax / draw); the dig and the drawn terrain are coarser.
    cell: float = 0.2
    physics_hz: int = 100
    control_hz: int = 20
    excavator_cycles: int = 6
    loader_passes: int = 2
    cameras: tuple[str, ...] = ()
    camera_res: tuple[int, int] = (640, 360)
    camera_fixed: dict = field(default_factory=dict)
    scenery: bool = True
    scenery_field: str = "pit"  # background field: "pit" (open-pit mine type) | "river" (former river)
    shadow: bool = True
    # coaria.rendering.quality: rasterizer | raytracer; fast | balanced | camera
    renderer: str = "rasterizer"
    render_quality: str = "fast"
    render_randomize: bool = False
    render_overrides: str = ""  # e.g. "supersample=1,sky_haze=0" (rendering.quality)
    # "sync": read each camera image in the tick. "deferred": read it back at the next camera
    # tick (render_setup.CameraFrames, deferred_readback): one render late, acquisition stamp
    render_mode: str = "sync"
    seed: int = 0
    out_dir: str = "outputs"
    # machine models: excavator ("cad_backhoe", the EXCAVATOR_GROUPS entry); wheel-loader
    # model; dump truck; plant beside the floor (None or "cad": the assets/models belt conveyor
    # with hopper)
    excavator: str = "cad_backhoe"
    loader: str = "cad_wl"
    truck: str = "cad_truck"
    plant: str | None = None
    # EXPERIMENTAL particles: a `coaria.terrain.granular_profile.GranularProfile` with entries for
    # the machines "excavator" / "loader" (tool "t0" | "cut" | "region") and "truck_a" / "truck_b"
    # (bed "t0": particles that fall into a bed join its heightfield load). None = T0 only
    # (default). Particles need device "gpu"; the whole scene (trucks included) then runs on the
    # GPU backend. tool "region": a local patch of the pile becomes particles when the tool's edge
    # enters it and goes back to T0 when the edge leaves it (as the single wheel loader's
    # "region"). granular_regions: machine -> (x0, y0, x1, y1), where its cut becomes particles
    # ("cut", default `default_granular_region`) or the patch ("region", default
    # `default_region_patch`, sized to the budget); the particle domain is the box around all.
    granular: object = None
    granular_regions: dict = field(default_factory=dict)
    granular_z: tuple[float, float] = (0.0, 5.0)
    granular_substeps: int = 5
    granular_vis: str = "particle"
    device: str = "cpu"
    # rigid grain pool (T1), the genesis_wl semantics: None = 60 when the material
    # has a GrainSpec and no tool uses particles, else 0; 0 = T0 only (opt-out, `--grains 0`);
    # N = N grains (ValueError without a GrainSpec or together with particles). One pool shared
    # by both tools. Resolved in FleetSimulator (sim.n_grains).
    grain_pool: int | None = None
    grain_cohesion: float = 1.0  # scale of GrainSpec cohesion / viscous damping (0 = dry)
    hide_parked_grains: bool = True  # draw only the active grains (EntityVisibility)
    grain_spawn_rate: float = 60.0  # grains/s per cutting tool (genesis_wl values)
    grain_cut_fraction: float = 0.5
    grain_settle_time: float = 0.8
    grain_bucket_max: int = 12  # rigid grains in one bucket
    # "kinematic" (excavator and loader posed from their commands)
    # | "dynamic" (default: the excavator is `site_physical.PhysicalSiteCrawler` (cad_backhoe), the
    # loader `fleet_physical.PhysicalLoader` (genesis_wl's physical wheel loader); the trucks
    # are rigid bodies in both). Particles work with "dynamic" too. physical_params: {"excavator":
    # site_physical.CrawlerParams, "loader": fleet_physical.PhysicalLoaderParams} (None: defaults)
    motion: str = "dynamic"  # motion model; was `dynamics`
    physical_params: dict = field(default_factory=dict)
    # digging resistance model of the terrain (coaria.terrain.resistance): "simple" | "wedge"
    # (kinematic motion model: its force is only logged; dynamic: it acts on the excavator and the
    # loader; not with particles of a tool "region")
    # "auto": "wedge" where it acts on the machine, else "simple" (naming.resolve_resistance)
    resistance: str = "auto"
    # how the slopes of the terrain and of truck loads slump: "axis" | "isotropic"
    # (HeightfieldTerrain.relax)
    relaxation: str = "isotropic"
    # "demo" (default): the loading demo (dig cycles, passes, trucks drive in and out); "idle":
    # every machine stands still (coaria.policies.idle: excavator and loader travel 0, joints
    # held; both trucks start parked at their loading spots and stay; `finished()` stays False)
    policy: str = "demo"


# layout (world frame): excavator group around the origin, loader group 24 m to the right (-y)
EXC_PILE = Pile((6.3, 0.0), 3.4, 1.9, 0.9)
LOADER_Y = -24.0
LOADER_PILE = Pile((13.0, LOADER_Y), 4.5, 2.2, 0.8, 3.0)  # as the truck-loading demo
LOADER_START = (0.0, LOADER_Y, 0.0)
TRUCK_B_PARK = (3.0, LOADER_Y - 10.0, 0.0)  # as truck_scenario.TRUCK_POSE
# excavator group per excavator model: pile, truck A bed centre, dump radius / height and
# azimuths along the bed, start joints, scenario size (cad_backhoe: mini excavator class)
EXCAVATOR_GROUPS = {
    # truck A heads -x (yaw pi, 2026-12-16): with the cab towards +x (yaw 0) its cab (top 3.45 m)
    # and front guard (2.67 m) stood in the swing sweep next to the pile, at about 3.6 m from the
    # swing axis, where this machine cannot lift its bucket above them (bucket pin at most about
    # 3.0 m high at that reach); turned round, the swing passes over the tailgate / side board
    # (rim 1.87 m) and the cab is on the far side (docs/contacts.md). It backs
    # in from -x ("reverse_in", as trucks are loaded on site) and leaves forward to -x: a forward
    # approach from +x would drive through the edge of EXC_PILE (up to 0.9 m of T0 heap under
    # its inner wheels). "clearance": the planner keeps the work links clear of truck A of the
    # site plan (ExcavatorScenario.truck); groups without it keep the earlier cycle.
    # "follow_a": the follow_a camera offsets in the truck frame for this heading (the same
    # world view of the parked truck as the default offsets give at yaw 0).
    "cad_backhoe": {"pile": Pile((3.6, 0.0), 2.0, 1.1, 0.5), "park": (0.3, 3.55, math.pi),
                    "reverse_in": True, "clearance": True,
                    "follow_a": ((12.0, -7.0, 5.5), (-3.0, 2.0, 1.0)),
                    "sc": {"pile_center": (3.6, 0.0), "pile_radius": 2.0, "pile_height": 1.1,
                           "pile_top_radius": 0.5, "dump_r": 3.4, "dump_z": 2.9,
                           "dump_azimuths": (1.40, 1.62, 1.50, 1.30, 1.56, 1.45),
                           "depth0": 0.25, "depth_step": 0.2, "dig_r0": 3.9, "dig_r1": 2.2,
                           "dig_speed": 0.5, "size": 0.55,
                           "bucket_angles": (-0.2, 1.0, 1.6, -0.6, 1.4), "home_rz": (2.6, 1.4)},
                    "init": {"boom": 0.4, "arm": -0.6, "bucket": 1.2},
                    # the small machine is hidden behind truck A from the FLEET_CAMERAS viewpoint
                    "cameras": {"excavator": ((9.0, -8.0, 6.0), (1.2, 2.0, 1.2))}},
}
FLEET_CAMERAS = {
    "overview": ((-16.0, -15.0, 27.0), (5.0, -14.0, 0.0)),
    "excavator": ((-6.5, 14.5, 7.5), (2.5, 3.0, 1.5)),
    "loader": ((-4.0, LOADER_Y - 21.0, 7.0), (5.0, LOADER_Y - 6.0, 1.5)),
    # whole site: high oblique and nearly top-down (README / site overview)
    "aerial": ((-38.0, -58.0, 48.0), (6.0, -11.0, 0.0)),
    "top": ((6.0, -24.0, 78.0), (6.0, -10.0, 0.0)),
}
# cameras that follow a truck: name -> (truck index, offset of the camera / of the look-at
# point in the truck frame)
FOLLOW_CAMERAS = {
    "follow_a": (0, (-12.0, 7.0, 5.5), (3.0, -2.0, 1.0)),
    "follow_b": (1, (-12.0, -7.0, 5.5), (3.0, 3.0, 1.0)),
}
# body-fixed forward-facing cameras (coaria.robots.camera_mounts, one per machine; frames
# `camera_ego_<machine>`): name -> machine
EGO_CAMERAS = ("ego_excavator", "ego_loader", "ego_truck_a", "ego_truck_b")
# rigid grain pool: owner id of each tool (GrainPool.owner)
POOL_OWNERS = {"excavator": 0, "loader": 1}
# parked grains rest on a fixed shelf outside the quarry collision field (the field is cropped
# to QUARRY_COLLISION_HALF around the pit centre; GrainPool parks at x -130..-117, y -8..-6.6)
POOL_SHELF = ((-123.3, -7.0, -0.5), (16.0, 4.0, 1.0))


# m3 of heightfield material in a tool with which its particle region still starts
REGION_PAYLOAD_TOL = 1e-6


def needs_own_scene(cfg: FleetConfig) -> bool:
    """Whether `cfg` needs `fleet_own_scene.OwnSceneFleet`: the ray tracer and Nyx. They draw no
    particles."""
    return quality_of(cfg).renderer in ("raytracer", "nyx")


def add_pool_shelf(scene) -> None:
    """The fixed shelf under the parked grains (`POOL_SHELF`)."""
    import genesis as gs
    ctr, size = POOL_SHELF
    scene.add_entity(gs.morphs.Box(pos=ctr, size=size, fixed=True, visualization=False))


class FleetSimulator:
    """The four machines of the demo in a `MachineScene` (`fleet_scene.FleetScene`), under the
    commands of a `policies.fleet_demo.FleetDirector`."""

    mirror = None  # what a renderer other than the rasterizer draws from: `OwnSceneFleet`

    def __new__(cls, cfg: FleetConfig | None = None):
        if cls is FleetSimulator and cfg is not None and needs_own_scene(cfg):
            from coaria.backends.fleet_own_scene import OwnSceneFleet
            return object.__new__(OwnSceneFleet)
        return object.__new__(cls)

    def __init__(self, cfg: FleetConfig) -> None:
        if cfg.loader not in MODELS:
            raise ValueError(f"unknown wheel loader model {cfg.loader!r} (choose from "
                             f"{sorted(MODELS)}, or a wheel-loader machine package on "
                             "$COARIA_MACHINE_PATH)")
        if cfg.truck not in TRUCKS:
            raise ValueError(f"unknown truck {cfg.truck!r} (choose from {sorted(TRUCKS)}, or a "
                             "dump-truck machine package on $COARIA_MACHINE_PATH)")
        if cfg.policy not in ("demo", "idle"):
            raise ValueError(f"policy must be 'demo' or 'idle', got {cfg.policy!r}")
        if cfg.render_mode not in RENDER_MODES:
            raise ValueError(f"render_mode must be one of {RENDER_MODES}")
        self.quality = quality_of(cfg)
        refuse_with_nyx(self.quality, {"granular": cfg.granular is not None})
        self.cfg = cfg
        self.material = MATERIALS[cfg.material]
        self.dt = 1.0 / cfg.physics_hz
        self.out = Path(cfg.out_dir)
        # grains: pool cohesion + terrain-rate update (inside "machines")
        self.timing = {"machines": 0.0, "trucks": 0.0, "terrain": 0.0, "vis": 0.0,
                       "render": 0.0, "grains": 0.0}
        # optional callback after every physics tick, `on_tick(sim)` (e.g. FleetTelemetry.on_tick;
        # read-only: it must not change the state)
        self.on_tick = None
        self._init_motion()
        self._ego = self._ego_mounts()
        bad = set(cfg.cameras) - set(self.camera_names())
        if bad:
            raise ValueError(f"unknown cameras {sorted(bad)}: {self.camera_names()}")
        idle = cfg.policy == "idle"
        grp = EXCAVATOR_GROUPS[cfg.excavator]
        # approach distances keep the start on the pit floor (wall toe 44 m / 36 m from the pit
        # centre along the two lanes); idle: approach 0, the trucks start at their loading spots
        # and park at once
        self.routes = {
            "truck_a": TruckRoute(grp["park"][:2], grp["park"][2], approach=0.0 if idle else 26.0,
                                  reverse_in=grp.get("reverse_in", False)),
            "truck_b": TruckRoute(TRUCK_B_PARK[:2], TRUCK_B_PARK[2],
                                  approach=0.0 if idle else 22.0)}
        self._init_granular()
        self._make_machines()
        self.director = self._make_director()
        self._init_clash_monitor()
        self.reset()
        self._build()

    # ------------------------------------------------------------------ machines and policies
    def _make_machines(self) -> None:
        """`exc`, `loader`, `trucks` and the `drivers` of the trucks."""
        from coaria.backends.fleet_scene import FleetScene, FleetTruck
        self._init_pool()
        self._world = w = FleetScene(self)
        self.exc, self.loader = w.machines["excavator"].unit, w.machines["loader"].unit
        self.drivers = [RouteDriver(r) for r in self.routes.values()]
        self.trucks = [FleetTruck(w.machines[n], d)
                       for n, d in zip(self.routes, self.drivers, strict=True)]

    def _make_director(self) -> FleetDirector:
        c, grp = self.cfg, EXCAVATOR_GROUPS[self.cfg.excavator]
        period = int(1e9) // c.control_hz
        if c.policy == "idle":  # parked trucks are never sent off ("idle" phases)
            from coaria.policies.idle import IdleSitePolicy, IdleWheelLoaderPolicy
            return FleetDirector(IdleSitePolicy(), IdleWheelLoaderPolicy(period), self.drivers)
        spec = TRUCKS[c.truck]
        # the planner of the excavator knows truck A of the site plan (park pose + spec, like the
        # dump point) and keeps the work links clear of it (docs/contacts.md)
        sc = ExcavatorScenario(**grp["sc"], truck=(TruckSite(spec, tuple(grp["park"]))
                                                   if grp.get("clearance") else None))
        excavator = ExcavatorDigPolicy(site_machine(c.excavator), sc, cycles=c.excavator_cycles)
        ls = self.loader.spec
        geom = LoaderGeometry.from_spec(ls, self.loader.urdf, 1.45, -0.9)
        n = c.loader_passes
        targets = tuple(float(x) for x in np.linspace(0.9, -0.9, n)) if n > 1 else (0.0,)
        edge_x0 = ls.edge_x0  # edge x at the start pose (calibrated per model)
        lp = LoadingParams(
            dig_boom=ls.dig_boom, truck=spec, truck_pose=TRUCK_B_PARK, bed_x_targets=targets,
            dig_end_x=LOADER_PILE.center[0] - LOADER_PILE.radius + 3.0 - edge_x0,
            dig_line_ys=(LOADER_Y, LOADER_Y + 1.2, LOADER_Y - 1.2), start_pose=LOADER_START,
            # kinematic: no slip; physical: genesis_wl's physical value (run_truck_loading.py)
            **({} if self.physical else {"yaw_rate_scale": 1.0}))
        return FleetDirector(excavator, TruckLoadingPolicy(period, geom, lp), self.drivers)

    @property
    def exc_policy(self):
        return self.director.excavator

    @exc_policy.setter
    def exc_policy(self, policy) -> None:
        self.director.excavator = policy

    @property
    def loader_policy(self):
        return self.director.loader

    @loader_policy.setter
    def loader_policy(self, policy) -> None:
        self.director.loader = policy

    @property
    def events(self) -> list[tuple[float, str]]:
        return self.director.events

    def _init_clash_monitor(self) -> None:
        """Report-only clash monitor (both dynamics, docs/contacts.md): the excavator's work
        links (bucket / arm / boom of its CAD collision geometry) and the loader's bucket / boom
        against every truck's part boxes (its collision boxes: frame, hollow bed, cab),
        per physics tick (`machine_contacts`); and their bodies (every other link with
        collision geometry) against the trucks, the two machines against each other and the
        trucks against each other (`machine_contacts` "bodies")."""
        from coaria.robots.clearance import (
            ClashMonitor,
            body_clash_boxes,
            link_clash_boxes,
            work_links,
        )
        self.clash = ClashMonitor()
        ex = self.exc.spec
        ework = work_links(ex.name, ("bucket_link", "arm_link", "boom_link"))
        self.clash.add_machine("excavator", link_clash_boxes(ex.urdf_text(), ework, spacing=0.04),
                               self.exc.link_T)
        self.clash.add_body("excavator", body_clash_boxes(ex.urdf_text(), ework), self.exc.link_T)
        ls = self.loader.spec
        lurdf = ls.urdf_path(self.out / "urdf")
        lwork = (ls.bucket_link, self.loader.kin.joints[ls.boom_joint].child)
        self.clash.add_machine("loader", link_clash_boxes(lurdf, lwork, spacing=0.04),
                               self.loader.link_T)
        self.clash.add_body("loader", body_clash_boxes(lurdf, lwork), self.loader.link_T)
        for tr in self.trucks:
            self.clash.add_truck(tr.name, tr.spec, lambda tr=tr: tr.T)

    def machine_contacts(self) -> dict:
        """Clash monitor summary (report.json `machine_contacts`); physical: plus "physics",
        the contacts the physics engine reported on the excavator's work-link colliders (they
        meet only trucks and other machines, so any contact force there is one)."""
        out = self.clash.summary()
        if self.physical:
            out["physics"] = self.exc.work_contact_summary()
        return out

    def _init_motion(self) -> None:
        """Validate `motion` (no Genesis import): dynamic needs the CAD excavator with a
        physical crawler and no particles."""
        from coaria.backends.site_physical import PHYSICAL_CRAWLERS
        c = self.cfg
        motion = normalize_motion(c.motion, "FleetConfig.motion")
        if motion != c.motion:
            self.cfg = c = replace(c, motion=motion)
        self.physical = motion == "dynamic"
        c = self._resolve_resistance()
        self._check_resistance(motion)
        self._made_resistance = c.resistance
        if not self.physical:
            return
        if c.excavator not in PHYSICAL_CRAWLERS:
            raise ValueError(f"fleet --motion dynamic needs a dynamic excavator "
                             f"({', '.join(PHYSICAL_CRAWLERS)}), not {c.excavator!r} (use the "
                             "CAD models, docs/dynamics_scope.md)")

    def _resolve_resistance(self) -> FleetConfig:
        """`cfg` with the resistance that "auto" stands for."""
        c = self.cfg
        if c.resistance == "auto":
            region = c.granular is not None and any(
                c.granular.for_machine(*m).tool == "region"
                for m in (("excavator", "excavator"), ("loader", "wheel_loader")))
            self.cfg = c = replace(c, resistance=resolve_resistance(
                c.resistance, "dynamic" if self.physical else "kinematic",
                (c.excavator, c.loader), particles=region))
        return c

    def _check_resistance(self, motion: str) -> None:
        for m in (self.cfg.excavator, self.cfg.loader):
            check_resistance(self.cfg.resistance, motion, "FleetConfig.resistance", m)

    def _init_pool(self) -> None:
        """Resolve the pool size (no Genesis import): the genesis_wl rule, and no pool while a
        tool uses particles (whatever the material)."""
        c = self.cfg
        self.n_grains = resolve_pool_size(c.grain_pool, self.material, self.particles,
                                          rocky_with_particles_ok=False)
        if c.grain_cohesion < 0:
            raise ValueError("grain_cohesion must be >= 0")

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        # the configuration can have changed since the motion model was taken from it
        c = self._resolve_resistance()
        self._check_resistance("dynamic" if self.physical else "kinematic")
        if self.physical and c.resistance != self._made_resistance:
            raise ValueError(f"FleetConfig.resistance: the machines were made for "
                             f"{self._made_resistance!r}; {c.resistance!r} needs a new simulator")
        self.director.reset()
        self._restart()
        self.clash.reset()
        self.v0 = self.total_volume()

    def _restart(self) -> None:
        self._world.new_episode()

    def _build(self) -> None:
        """The trucks are rigid bodies: the scene is needed even without cameras."""
        self._world.build()

    def total_volume(self) -> float:
        return self._world.total_volume()

    def stamp(self) -> Stamp:
        return Stamp(self.t_ns, ClockDomain.SIM, 0)

    # ------------------------------------------------------------------ stepping
    def step(self) -> None:
        """One control period: dispatch, policies, machines, terrain, then (if cameras) render."""
        c, d = self.cfg, self.director
        t0 = time.perf_counter()
        d.dispatch(self.t)
        exc_cmd, self.loader.action = d.work(self.exc.state(), self.loader.observe(self.stamp()))
        self.exc.send(exc_cmd)
        drives = d.drive([tr.unit.state() for tr in self.trucks], 1.0 / c.control_hz, self.t)
        for tr, (v, w) in zip(self.trucks, drives, strict=True):
            tr.unit.send(wheel_command(tr.spec, v, w))
        ticks = c.physics_hz // c.control_hz
        for k in range(ticks):
            self._world.advance()
            # a whole-grid sum: after the last tick of the step, or after every tick for `on_tick`
            if k == ticks - 1 or self.on_tick is not None:
                self.exc.gt.total_volume = self.terrain.total_volume()
            tc = time.perf_counter()
            self.clash.update(self.t)
            self.timing["clash"] = self.timing.get("clash", 0.0) + time.perf_counter() - tc
            if self.on_tick is not None:
                self.on_tick(self)
        self.timing["machines"] += time.perf_counter() - t0
        self._take_timing()
        if c.cameras:
            self._render()

    def finished(self) -> bool:
        return self.director.finished()

    @property
    def t(self) -> float:
        return self.t_ns / 1e9

    @property
    def t_ns(self) -> int:
        return self._world.clock.stamp().ns

    @property
    def terrain(self) -> HeightfieldTerrain:
        return self._world.terrain

    @property
    def exc_cfg(self):
        """The `SiteConfig` of the excavator."""
        return self.exc.cfg

    @property
    def exc_slot(self):
        """The state of the excavator's bucket on the terrain (`parts.tool._ToolSlot`)."""
        return self._world.machines["excavator"].slot

    @property
    def stats(self) -> dict:
        """Volumes [m3] that missed a truck: `side_spill`, `rim_overflow` (also by truck)."""
        return self._world.spill_stats()

    def dynamic_summary(self) -> dict | None:
        """Actuator / reaction statistics of the dynamic excavator and loader (None when
        kinematic); report key `dynamic_summary` (was `physical`)."""
        if not self.physical:
            return None
        return {"excavator": self.exc.summary(), "loader": self.loader.summary()}

    def physical_summary(self) -> dict | None:
        """Deprecated alias of `dynamic_summary`."""
        warn_renamed("physical_summary", "dynamic_summary", "FleetSimulator")
        return self.dynamic_summary()

    # ------------------------------------------------------------------ grains and particles
    def _init_granular(self) -> None:
        """Validate the particle options (no Genesis import). `particles`: whether a tool uses them,
        `particle_config`: those of the scene."""
        prof = self.cfg.granular
        self.particles, self.particle_config = False, None
        if prof is None:
            return
        from coaria.terrain.granular_profile import GranularProfile
        if not isinstance(prof, GranularProfile):
            raise TypeError("FleetConfig.granular must be a GranularProfile or None")
        for name in self.routes:
            bed = prof.for_machine(name, "dump_truck").bed
            if bed != "t0":
                raise ValueError(f"fleet: bed {bed!r} is not offered ({name}); the beds stay "
                                 "heightfield loads")
        tools = {n: m for n, m in (("excavator", prof.for_machine("excavator", "excavator")),
                                   ("loader", prof.for_machine("loader", "wheel_loader")))
                 if m.tool in ("cut", "region")}
        if tools:
            self.particle_config = self._resolve_particles(prof, tools)
            self.particles = True

    def _resolve_particles(self, prof, tools: dict):
        """The particles of the scene: one patch for the `tools` (name -> entry of `prof`), whose
        domain is the box around their regions."""
        c = self.cfg
        if c.resistance != "simple" and self.physical \
                and any(m.tool == "region" for m in tools.values()):
            raise ValueError(f"FleetConfig.resistance={c.resistance!r} with motion='dynamic' cannot "
                             "be combined with a tool 'region': the particles of the patch already "
                             "resist it")
        if prof.solver != "mpm":
            raise ValueError(f"fleet particles: solver must be 'mpm', got {prof.solver!r}")
        if c.device != "gpu":
            raise ValueError("fleet particles need device='gpu' (MPM on the CPU backend is far "
                             "below real time, docs/granular_entities.md §4)")
        if self.quality.renderer != "rasterizer":
            raise ValueError("fleet particles are not offered with the renderer "
                             f"{self.quality.renderer!r}: use the rasterizer")
        if c.granular_vis not in ("particle", "levelset"):
            raise ValueError("granular_vis must be 'particle' or 'levelset'")
        if c.granular_substeps < 1:
            raise ValueError("granular_substeps must be >= 1")
        from coaria.backends.genesis_granular import (
            GranularOptions,
            check_tool_width,
            resolve_budget,
            resolve_grid_density,
        )
        from coaria.backends.scene_particles import ParticleConfig, ParticleTool
        from coaria.terrain.granular import GranularPatchSpec
        from coaria.terrain.granular_profile import resolve_mpm_substeps
        ps = prof.psize
        model = {"excavator": c.excavator, "loader": c.loader}
        width = {"excavator": site_machine(c.excavator).tool.geometry.width,
                 "loader": MODELS[c.loader].bucket.width}
        for n in tools:  # a bucket narrower than 3 particles cannot hold them
            check_tool_width(model[n], float(width[n]), ps, n)
        gd = resolve_grid_density(ps, prof.grid_density)
        budget = resolve_budget(ps, prof.budget)
        # every region gets an equal share of the budget; the cut tools use the same patch
        share = budget // max(sum(m.tool == "region" for m in tools.values()), 1)
        entries = {}
        for n, m in tools.items():
            region = c.granular_regions.get(n) or (
                default_region_patch(c, n, share, ps) if m.tool == "region"
                else default_granular_region(c, n))
            region = tuple(float(v) for v in region)
            if m.tool == "region":  # else the particles at its edge count as loose ones
                region = GranularPatchSpec("mpm", region, psize=ps).outline(_fleet_terrain(c))
            # the T0 dump of a bucket leaves a rest that dies away geometrically (3e-8 m3 after that
            # of a backhoe), which must not keep the next region from starting
            entries[n] = (ParticleTool("region", cooldown_s=2.0, payload_tol=REGION_PAYLOAD_TOL,
                                       region=region) if m.tool == "region"
                          else ParticleTool("cut", spawn=m.spawn, region=region))
        regions = [e.region for e in entries.values()]
        box = (*(min(r[i] for r in regions) for i in (0, 1)),
               *(max(r[i] for r in regions) for i in (2, 3)))
        z0, z1 = c.granular_z
        spec = GranularPatchSpec("mpm", box, float(z0), float(z1), ps, budget)
        spec.validate()
        return ParticleConfig(
            entries, spec,
            GranularOptions(kind="mpm", grid_density=gd, vis=c.granular_vis, margin=0.0),
            substeps=resolve_mpm_substeps(self.dt, gd, c.granular_substeps, "genesis_fleet"),
            ground_friction=0.1,  # what Genesis gives the ground of the quarry
            shared=True)

    @property
    def dynamic_layer(self) -> str:
        """"rigid_pool", "t0" or "mpm" (a tool cuts into particles)."""
        return "mpm" if self.particles else ("rigid_pool" if self.n_grains else "t0")

    @property
    def patch(self):
        """The particles (`genesis_granular.GenesisParticlePatch`); None without them and before
        the build."""
        return self._world.particles.patch if self.particles else None

    @property
    def granular_log(self) -> dict:
        """What the particles did so far (`scene_particles.SceneParticles.log`)."""
        return self._world.particles.log if self.particles else {}

    @property
    def pool(self):
        return self._world.pool

    @property
    def pool_log(self) -> dict:
        return self._world.grain_log

    @property
    def proxies(self) -> dict:
        return self._world.proxies

    def pool_summary(self) -> dict | None:
        """Grain pool statistics for the run report (None without a pool)."""
        if self.pool is None:
            return None
        p = self.pool
        names = {o: n for n, o in POOL_OWNERS.items()}
        return {"n": p.n, "grain_cohesion": self.cfg.grain_cohesion, "stats": dict(p.stats),
                "by_tool": {names[o]: dict(v) for o, v in p.owner_stats.items()},
                "active_end": int(p.active.sum()), "cohesion_wall_s": p.cohesion_wall_s,
                **self.pool_log, "proxies": [px.summary() for px in self.proxies.values()]}

    def granular_summary(self) -> dict | None:
        """Particle statistics for the run report (None without particles)."""
        if not self.particles:
            return None
        s = self._world.particle_summary()
        # "scheme" of the run: "region" when a tool uses one, else "cut"
        return {**s, "scheme": "region" if "region" in s["schemes"].values() else "cut",
                "tools": sorted(s["schemes"]), "profile": self.cfg.granular.to_dict(),
                "mpm_substeps_requested": self.cfg.granular_substeps,
                "mpm_substeps_used": s["substeps"]}

    # ------------------------------------------------------------------ pictures
    @property
    def scene(self):
        """The Genesis scene that is stepped."""
        return self._world.body_scene

    @property
    def frames(self) -> dict:
        return self._world.frames

    @property
    def frame_stamps(self) -> dict[str, int]:
        """Acquisition (render) sim time [ns] per frame."""
        return self._world.frame_stamps

    @property
    def cams(self) -> dict:
        return self._world.cams

    @property
    def pipe(self):
        return self._world.pipe

    def _take_timing(self) -> None:
        """The timers of the scene, under the names of `timing`."""
        for k, name in (("physics", "trucks"), ("terrain", "terrain"), ("grains", "grains"),
                        ("vis", "vis"), ("render", "render")):
            self.timing[name] = self._world.timing.get(k, 0.0)
        if self.particles:
            self.timing["granular"] = self._world.timing.get("granular", 0.0)

    def _render(self) -> None:
        self._world.draw(self.t_ns)
        self._take_timing()

    def flush_render(self) -> int:
        """Read back the images still pending (render_mode "deferred": the last camera tick of a
        run) into `frames`; the number read (0 in sync mode)."""
        n = self._world.flush_render()
        self._take_timing()
        return n

    def _static_meshes(self, ctr) -> list[tuple]:
        """(key, mesh) of the background around `ctr`."""
        from coaria.backends import scene_assets as A
        c = self.cfg
        if not c.scenery:
            return []
        # background stockpiles clear of the truck lanes (y = 5.3 and -34)
        piles = [((ctr[0] - 26.0, ctr[1] + 40.0), 8.0, 4.5, (0.55, 0.53, 0.50)),
                 ((ctr[0] + 30.0, ctr[1] + 42.0), 7.0, 4.0, (0.66, 0.55, 0.42))]
        return [(f"scenery_{i}", m) for i, m in enumerate(A.field_scenery(
            c.scenery_field, ctr, c.seed, piles, plant=c.plant or False))]

    def _fixed_cameras(self) -> dict:
        return {**FLEET_CAMERAS, **EXCAVATOR_GROUPS[self.cfg.excavator].get("cameras", {}),
                **self.cfg.camera_fixed}

    def camera_names(self) -> list[str]:
        return sorted(self._fixed_cameras()) + sorted(FOLLOW_CAMERAS) + list(EGO_CAMERAS)

    def _ego_mounts(self) -> dict:
        """Mounts of the requested ego cameras (ValueError for a model without a mount)."""
        c = self.cfg
        model = {"ego_excavator": c.excavator, "ego_loader": c.loader,
                 "ego_truck_a": c.truck, "ego_truck_b": c.truck}
        return {n: ego_mount(model[n]) for n in c.cameras
                if n in EGO_CAMERAS and n not in c.camera_fixed}

    def ego_parent_T(self, name: str) -> np.ndarray:
        """World pose of the parent frame of ego camera `name`."""
        m = self._ego[name]
        if name == "ego_excavator":
            return self.exc.base_T() if m.parent == "base" else self.exc.link_T(m.parent)
        if name == "ego_loader":
            return self.loader.base_T() if m.parent == "base" else self.loader.link_T(m.parent)
        return self.trucks[0 if name == "ego_truck_a" else 1].T

    def camera_pose(self, name: str) -> tuple[np.ndarray, ...]:
        """(pos, look-at) of a camera; ego cameras add their own up (body-fixed)."""
        fixed = self._fixed_cameras()
        if name in fixed:
            return np.asarray(fixed[name][0], float), np.asarray(fixed[name][1], float)
        if name in self._ego:
            return ego_pose(self.ego_parent_T(name), self._ego[name])
        if name in FOLLOW_CAMERAS:
            i, cam, look = FOLLOW_CAMERAS[name]
            if name == "follow_a" and "follow_a" in EXCAVATOR_GROUPS[self.cfg.excavator]:
                cam, look = EXCAVATOR_GROUPS[self.cfg.excavator]["follow_a"]
            T = self.trucks[i].T
            return (T[:3, :3] @ np.asarray(cam) + T[:3, 3],
                    T[:3, :3] @ np.asarray(look) + T[:3, 3])
        raise KeyError(f"unknown camera {name!r}: {self.camera_names()}")


def default_granular_region(cfg: FleetConfig, machine: str) -> tuple[float, float, float, float]:
    """Where a machine's cut becomes particles in the fleet layout (world m, provisional).
    excavator: its pile and the bed of truck A (dig, swing and dump stay in the particle
    domain; what falls into the bed joins the truck load). loader: the dig face of its pile
    only (the bucket's particles become the T0 payload when it backs out, the haul and the
    dump into truck B stay T0)."""
    if machine == "excavator":
        g = EXCAVATOR_GROUPS[cfg.excavator]
        p, park = g["pile"], g["park"]
        sp = TRUCKS[cfg.truck]
        return (-2.0, round(p.center[1] - p.radius - 0.5, 1), round(p.center[0] + p.radius
                                                                     + 0.5, 1),
                round(park[1] + sp.bed_y[1] + 1.2, 1))
    if machine == "loader":
        toe = LOADER_PILE.center[0] - LOADER_PILE.radius
        return (toe - 3.5, LOADER_Y - 3.0, toe + 3.0, LOADER_Y + 3.0)
    raise ValueError(f"no particle region for {machine!r} (excavator, loader)")


def _fleet_terrain(cfg: FleetConfig) -> HeightfieldTerrain:
    """The terrain of `FleetSimulator.reset` (both piles), for sizing (no Genesis)."""
    t = HeightfieldTerrain(cfg.terrain_size[0], cfg.terrain_size[1], cfg.cell, cfg.terrain_origin,
                           MATERIALS[cfg.material], relaxation=cfg.relaxation)
    for p in (EXC_PILE, LOADER_PILE):
        t.add_pile(p.center, p.radius, p.height, p.top_radius, p.length)
    return t


def default_region_patch(cfg: FleetConfig, machine: str, budget: int, psize: float,
                         terrain: HeightfieldTerrain | None = None
                         ) -> tuple[float, float, float, float]:
    """The local patch of the pile a tool works in, for the "region" scheme (world m,
    provisional), cut back in 0.1 m steps until the material in it fits `budget` particles of
    `psize` (as the single wheel loader's "face" scene; at least 0.3 m deep).
    excavator: the drag of its dig cycle (bucket-pin radius dig_r1 - 2 size .. dig_r0 + 1.3 along
    +x, the dig azimuths plus the bucket half width + 0.3 m across), cut back from the far end.
    loader: the dig face of its pile on its approach lines (pile toe - 0.3 m .. toe + 3.3 m,
    the dig lines plus the bucket half width + 0.3 m across), cut back from the pile side."""
    from coaria.terrain.granular import GranularPatchSpec
    t = _fleet_terrain(cfg) if terrain is None else terrain
    if machine == "excavator":
        sc = ExcavatorScenario(**EXCAVATOR_GROUPS[cfg.excavator]["sc"])
        w = float(site_machine(cfg.excavator).tool.geometry.width)
        hy = sc.dig_r0 * float(np.sin(max(abs(a) for a in sc.dig_azimuths))) + w / 2 + 0.3
        # the edge trails the bucket pin by up to about 1 m (cad_backhoe, size 0.55) at the end
        # of the drag: the patch reaches 2 m x size behind dig_r1, so it is left only by the
        # swing (a first run with dig_r1 - 0.4 m released it mid-drag, 2026-12-09)
        x0, y0, y1, x1 = sc.dig_r1 - 2.0 * sc.size, -hy, hy, sc.dig_r0 + 1.3
    elif machine == "loader":
        toe = LOADER_PILE.center[0] - LOADER_PILE.radius
        w = float(MODELS[cfg.loader].bucket.width)
        hy = 1.2 + w / 2 + 0.3  # dig lines LOADER_Y, LOADER_Y +- 1.2 (FleetSimulator)
        x0, y0, y1, x1 = toe - 0.3, LOADER_Y - hy, LOADER_Y + hy, toe + 3.3
    else:
        raise ValueError(f"no particle region for {machine!r} (excavator, loader)")
    while x1 - x0 > 0.3:
        reg = tuple(round(v, 3) for v in (x0, y0, x1, y1))
        n = GranularPatchSpec("mpm", reg, psize=psize, budget=max(int(budget), 1)).required(t)
        if n == 0:
            break
        if n <= budget:
            return reg
        x1 -= 0.1
    raise ValueError(f"fleet: no {machine} region patch with material fits {budget} particles "
                     f"of {psize} m")


def fleet_config(**kw) -> FleetConfig:
    return replace(FleetConfig(), **kw)


__all__ = [
    "DumpTruck",
    "FleetConfig",
    "FleetSimulator",
    "KinematicLoader",
    "TruckRoute",
    "default_granular_region",
    "default_region_patch",
    "fleet_config",
]
