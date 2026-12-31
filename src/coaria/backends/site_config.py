"""Configuration of one excavator, dozer or dump truck on the T0 terrain (`SiteConfig`, `Pile`), what
each of these machines offers (particle scenes, rigid grains) and its start joints. Used by
`genesis_site`, by the demo scenes and by the scenes of any number of machines."""
from __future__ import annotations

from dataclasses import dataclass, field

from coaria.backends.camera_ticks import CAMERA_MODES
from coaria.backends.parts.conveyor import ConveyorConfig
from coaria.core.naming import GRAIN_POOL_FIELDS, LEGACY_MOTION, renamed_fields, render_fields
from coaria.robots.registry import default_motion
from coaria.robots.site_machines import CAD_SITE_MACHINES

# SiteConfig.render_mode
RENDER_MODES_SITE = CAMERA_MODES

# particle mode: machines, their scene names and defaults.
# MPM only for the site machines (user decision 2026-12-08: no PBD, never SPH / FEM).
SITE_GRANULAR_KINDS = ("t0", "mpm")
SITE_GRANULAR_SCENES = {"cad_backhoe": ("small_pile",), "cad_dozer": ("small_windrow",),
                        "cad_truck": ("dump",)}
SITE_PARTICLE_BUDGET = {"cad_backhoe": 24576, "cad_dozer": 24576, "cad_truck": 40960}
# rigid grain pool: the machines it is offered for.
SITE_POOL_MACHINES = ("cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck")
# machine packages: the particle scene of their kind (the scenario scales it)
PACKAGE_GRANULAR_SCENES = {"excavator": ("small_pile",), "dozer": ("small_windrow",),
                           "dump_truck": ("dump",)}
PACKAGE_PARTICLE_BUDGET = {"excavator": 24576, "dozer": 24576, "dump_truck": 40960}


def granular_scenes(machine: str) -> tuple[str, ...] | None:
    """Particle scenes of a machine (`SITE_GRANULAR_SCENES`; a machine package: its kind's
    scene unless its manifest says [granular] particles = false), None without one."""
    if machine in SITE_GRANULAR_SCENES:
        return SITE_GRANULAR_SCENES[machine]
    from coaria.machines.package import find
    pkg = find(machine)
    return PACKAGE_GRANULAR_SCENES.get(pkg.kind) if pkg is not None and pkg.granular else None


def particle_budget(machine: str) -> int:
    if machine in SITE_PARTICLE_BUDGET:
        return SITE_PARTICLE_BUDGET[machine]
    from coaria.machines.package import kind_of
    return PACKAGE_PARTICLE_BUDGET[kind_of(machine)]


def is_pool_machine(machine: str) -> bool:
    """The rigid grain pool is offered (`SITE_POOL_MACHINES`, every machine package except
    kind custom, whose tool has no grain hand-over yet)."""
    if machine in SITE_POOL_MACHINES:
        return True
    from coaria.machines.package import SITE_KINDS, find_kind
    return find_kind(machine, tuple(k for k in SITE_KINDS if k != "custom")) is not None

# start joints (role -> value) of the site machines, and of a machine package by its kind
START_JOINTS = {"cad_backhoe": {"boom": 0.4, "arm": -0.6, "bucket": 1.2},
                "cad_backhoe20": {"boom": 0.4, "arm": -0.45, "bucket": 1.2},
                "cad_dozer": {"lift": -0.3}}
PACKAGE_START_JOINTS = {"excavator": START_JOINTS["cad_backhoe"],
                        "dozer": START_JOINTS["cad_dozer"]}


def start_joints(machine: str) -> dict[str, float]:
    """Start joints (role -> value) of a site machine; a machine package: those of its kind with
    its [demo] init_joints. Joints without an entry start at 0."""
    from coaria.machines.package import find
    pkg = find(machine) if machine not in CAD_SITE_MACHINES else None
    if pkg is None:
        return dict(START_JOINTS.get(machine, {}))
    return {**PACKAGE_START_JOINTS.get(pkg.kind, {}), **pkg.demo.get("init_joints", {})}


@dataclass
class Pile:
    center: tuple[float, float]
    radius: float
    height: float
    top_radius: float = 0.0
    length: float = 0.0  # ridge length along y (0 = cone)
    soil: str | None = None  # "loose" | "firm"; None: `pile_soil` of the configuration


@render_fields()  # renderer + render_quality, old presets photo / raytrace
@renamed_fields(**GRAIN_POOL_FIELDS,  # old rock_* names
                dynamics=("motion", LEGACY_MOTION))  # old dynamics="physical" (S4)
@dataclass
class SiteConfig:
    machine: str = "cad_backhoe"
    material: str = "crushed_stone"
    terrain_origin: tuple[float, float] = (-6.0, -9.0)
    terrain_size: tuple[float, float] = (18.0, 18.0)
    cell: float = 0.1
    piles: tuple[Pile, ...] = ()
    start: tuple[float, float, float] = (0.0, 0.0, 0.0)  # x, y, yaw
    init_joints: dict = field(default_factory=dict)  # role -> value
    conveyor: ConveyorConfig | None = None
    physics_hz: int = 100  # a multiple of 20, the rate of the terrain and the particles
    cameras: tuple[str, ...] = ()
    # opt-in depth image of these cameras (subset of `cameras`; rasterizer, no
    # supersampling): `depths[name]` next to `frames[name]`, same acquisition stamp
    depth_cameras: tuple[str, ...] = ()
    camera_res: tuple[int, int] = (640, 360)
    camera_hz: int = 20  # rendering rate (<= control rate; frames are held in between)
    camera_fixed: dict = field(default_factory=dict)  # name -> (pos, lookat)
    # "ego" (body-fixed forward-facing camera) mount override: CameraMount or its dict form;
    # None = the machine's default in coaria.robots.camera_mounts
    ego_mount: object = None
    scenery: bool = True
    scenery_field: str = "pit"  # background field: "pit" (open-pit mine type) | "river" (former river)
    shadow: bool = True  # Genesis shadow pass (offscreen: per camera render)
    # coaria.rendering.quality: rasterizer | raytracer; fast | balanced | camera
    renderer: str = "rasterizer"
    render_quality: str = "fast"
    render_randomize: bool = False
    render_overrides: str = ""
    show_viewer: bool = False
    # pacing of the interactive viewer: 1.0 = every tick is held to real time
    # (scripts/run_site.py; not for a kinematic machine without grains or particles, whose scene
    # is not stepped); None = no pacing (the ROS bridge paces the physics itself, docs/ros2.md §19)
    viewer_realtime_factor: float | None = 1.0
    # "sync": read each camera image in the step. "deferred": read it back at the next camera
    # tick (render_setup.CameraFrames, deferred_readback): one render late, acquisition stamp.
    # "split" (split_render; the bridge's async picks it in realtime,
    # deferred in lockstep): vis at the camera step, draw at the
    # next step, read back at the step before the next camera tick (rasterizer only,
    # offscreen); acquisition stamp
    render_mode: str = "sync"
    seed: int = 0
    out_dir: str = "outputs"
    # EXPERIMENTAL particle mode; opt-in,
    # T0 stays the default. granular: "t0" | "mpm". granular_scene: "" (machine default when
    # granular != t0) | "small_pile" (cad_backhoe) | "small_windrow" (cad_dozer) | "dump"
    # (cad_truck). The scenario (`site_scenarios.build_scenario`) fills granular_region
    # ((x0, y0, x1, y1) world m: the particle domain, for the backhoe / dozer also the T0
    # columns turned into particles at reset) and granular_z (domain z range).
    granular: str = "t0"
    granular_scene: str = ""
    granular_region: tuple[float, float, float, float] | None = None
    granular_z: tuple[float, float] = (0.0, 3.2)
    # particle_budget 0: SITE_PARTICLE_BUDGET of the machine (at psize 0.05), scaled to the same
    # volume at granular_psize (`particle_budget_for`). granular_grid_density 0: 0.5 / psize
    # (10 at 0.05, 2.5 at 0.2); psize * grid_density <= 1. Both resolved into the config at init.
    # A bucket narrower than 3 particles (cad_backhoe at psize >= 0.2) is an error.
    particle_budget: int = 0
    granular_psize: float = 0.05
    granular_grid_density: float = 0.0
    granular_substeps: int = 5
    granular_vis: str = "particle"  # "particle" (spheres) | "levelset"
    granular_show_proxy: bool = False  # draw the tool proxy plates (debug)
    # cad_backhoe / cad_dozer: "region" = the small pile / windrow becomes particles at reset
    # (first version); "cut" = hybrid, the ground stays T0. Backhoe: only what the bucket cuts
    # becomes particles (coaria.terrain.granular_lifecycle.CutFeeder; spawn "bucket" | "cut").
    # Dozer (2026-12-09): the material in the band in front of the blade becomes particles in
    # place, those the blade leaves behind go back to T0 (BladeFeeder; spawn not used).
    granular_scheme: str = "region"
    granular_spawn: str = "bucket"
    device: str = "cpu"  # Genesis backend; granular="mpm" needs "gpu"
    # rigid grain pool (T1): the
    # genesis_wl semantics for the CAD site machines (SITE_POOL_MACHINES): None = 60 when the
    # material has a GrainSpec and the particle mode is off, else 0; 0 = T0 only; N = N grains
    # (ValueError without a GrainSpec, with particles or for another machine). The library
    # default is 0: SiteSimulator is also embedded headless (the ext_topics adapter,
    # geometry probes) where it must not build a Genesis scene; `run_site.py --grains` defaults
    # to None (auto). Resolved in SiteSimulator (sim.n_grains).
    grain_pool: int | None = 0
    grain_cohesion: float = 1.0  # scale of GrainSpec cohesion / viscous damping (0 = dry)
    hide_parked_grains: bool = True  # draw only the active grains (EntityVisibility)
    grain_spawn_rate: float = 60.0  # grains/s (genesis_wl / fleet values)
    grain_cut_fraction: float = 0.5  # at most this share of a cut / spill / pour becomes grains
    grain_settle_time: float = 0.8
    grain_bucket_max: int = 12  # rigid grains in the backhoe bucket
    # "dynamic" (Genesis rigid body, `site_physical`) | "kinematic" (the pose follows the
    # commands); None: `robots.registry.default_motion` of the machine. physical_params: site_physical.PhysicalTruckParams
    # (truck) / CrawlerParams (backhoe, dozer) or None (defaults)
    motion: str | None = None  # motion model, never None once made; was `dynamics`
    physical_params: object = None
    # digging resistance model of the terrain (coaria.terrain.resistance): "simple" | "wedge"
    # (kinematic motion model: its force is only logged; dynamic: cad_backhoe,
    # cad_backhoe20 and cad_dozer only, it acts on the machine)
    # "auto": "wedge" where it acts on the machine, else "simple" (naming.resolve_resistance)
    resistance: str = "auto"
    # how the slopes of the terrain and of truck loads slump: "axis" | "isotropic"
    # (HeightfieldTerrain.relax)
    relaxation: str = "isotropic"
    # soil of the piles before they are dug: "loose" | "firm" (`coaria.terrain.firm`; material "soil",
    # no particles). firm_soil: a FirmSoil, or some of its values by name; None: of the material
    pile_soil: str = "loose"
    firm_soil: object = None
    # friction of the wheels and tracks of the dynamic machines: "fixed" (one value per machine) |
    # "soil" (from the soil under each of them, `coaria.terrain.grip`; not for every material)
    ground_grip: str = "fixed"
    # the part of the flat ground that can be dug (`coaria.terrain.dig_area`): x, y (its centre),
    # length along x, width along y, depth (m); None: no ground can be dug. Excavators only, not
    # with grains (None = 0 then) or particles. ground_soil: "firm" (material "soil") | "loose"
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
    # LiDAR: mount names of coaria.robots.lidar_mounts (e.g. ("roof",)),
    # scan rate (divides physics_hz), pattern preset (coaria.rendering.lidar_model.PRESETS) and
    # lidar_wait (True = lockstep: scanned inline on the physics thread, none lost; False =
    # realtime: skip a LiDAR tick while the scan worker is busy). Scanned by `SiteJointBackend` on the
    # T0 heights (pure NumPy: no Genesis scene needed for a kinematic machine).
    lidars: tuple[str, ...] = ()
    lidar_hz: int = 10
    lidar_pattern: str = "generic16"
    lidar_wait: bool = False
    lidar_fields: str = "xyzi"  # "xyzirt": + ring, time (provisional)
    # bodies seen besides the terrain (opt-in): "off" (default) | "scene"
    # (the active rigid grains as spheres) | "all" (scene + the machine's own links as the
    # visual triangle meshes the renderer draws, posed with the display linkage, cylinders and
    # rods included; and the vessel load of cad_truck)
    lidar_objects: str = "off"
    # response to the commands (coaria.core.joint_response): "none" = at once, a model name or an
    # ActuatorConfig; None: that of the machine package, else "none". Read when the machine is made
    actuators: object = None

    def __post_init__(self) -> None:
        if self.motion is None:
            self.motion = default_motion(self.machine)
