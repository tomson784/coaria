"""Kinematic site-machine simulator (excavator / dozer / dump truck) on the T0 terrain,
rendered with Genesis (docs/algorithms.md §6).

What is simulated:
- Crawler base: commanded travel speed / yaw rate (rate- and acceleration-limited), placed on
  the heightfield by a plane fit under both tracks (no slip, sinkage or traction limit).
- Joints: rate commands, integrated and clamped to the URDF limits (hydraulic-like speed limits
  from the machine spec). No actuator force model.
- Tool vs. material: the T0 heightfield (`HeightfieldTerrain.interact`) cuts, fills, pushes and
  spills with the tool envelope from the mesh; the reaction force is computed and logged but
  NOT fed back to the machine (no dynamics).
- Dump truck: the vessel load is a small heightfield in the vessel frame (repose
  relaxation, exact ledger); a belt conveyor feeds a ballistic stream into it; tipping the
  vessel pours the load onto the terrain.
- Display: Genesis URDF entity (fixed base, no collision, posed kinematically; physics is not
  stepped), terrain / payload / conveyor / stream as debug meshes.
- EXPERIMENTAL particle mode (`SiteConfig.granular="mpm"`, cad_backhoe / cad_dozer / cad_truck
  only): the scene is built on the GPU
  with gravity and `RigidOptions(enable_collision=False)` and stepped every tick; a local patch
  of the T0 material (backhoe small pile, dozer windrow, truck load at the dump) becomes
  Genesis MPM particles, pushed by free-joint tool proxies (`genesis_tool_proxy`) driven from the
  kinematic tool poses. The display URDF stays fixed and collision-free; the particle reaction
  is not fed back to the machine. T0 stays the default and is unchanged.
- Dynamic variant (`SiteConfig.motion="dynamic"`, cad_truck only): the truck is
  a Genesis rigid body (`site_physical.PhysicalSiteTruck`) stepped every tick; the base pose,
  speed and bed angle are read from it, the display URDF is a Kinematic entity. The kinematic
  path above is not touched by it. cad_backhoe and cad_dozer as roller crawlers with
  torque-limited work joints (`site_physical.PhysicalSiteCrawler`); the T0 tool reaction is
  applied to the tool link as a resisting force only.

The command interface here (`MachineCommand`, `MachineState`) is provisional and NOT the agreed
Action/Observation contract (docs/interface_contract.md covers the wheel loader only).
"""
from __future__ import annotations

import time
import warnings
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from coaria.backends import gl_context, marker_inplace
from coaria.backends.genesis_wl import _disable_marker_xray, _R_to_quat
from coaria.backends.render_setup import (
    RENDER_MODES,
    CameraFrames,
    CameraPipeline,
    camera_kwargs,
    make_mirror,
    quality_of,
    render_res,
    scene_kwargs,
    vis_options,
)
from coaria.backends.wl_visuals import payload_heap
from coaria.core.naming import (
    GRAIN_POOL_FIELDS,
    LEGACY_MOTION,
    normalize_motion,
    renamed_fields,
    render_fields,
    warn_renamed,
)
from coaria.rendering.ego_camera import ego_pose
from coaria.rendering.shading import fractal_noise, terrain_tile_colors
from coaria.robots.camera_mounts import EGO_CAMERA, ego_mount
from coaria.robots.kinematics import axis_angle
from coaria.robots.site_machines import SiteMachineSpec, site_machine
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketPose,
    HeightfieldTerrain,
    StepReport,
)
from coaria.terrain.vessel import VesselLoad

# SiteConfig.render_mode: the CameraFrames modes + "split" (split_render)
RENDER_MODES_SITE = (*RENDER_MODES, "split")

GRAVITY = 9.81

# particle mode: machines, their scene names and defaults.
# MPM only for the site machines (user decision 2026-12-08: no PBD, never SPH / FEM).
SITE_GRANULAR_KINDS = ("t0", "mpm")
SITE_GRANULAR_SCENES = {"cad_backhoe": ("small_pile",), "cad_dozer": ("small_windrow",),
                        "cad_truck": ("dump",)}
SITE_PARTICLE_BUDGET = {"cad_backhoe": 24576, "cad_dozer": 24576, "cad_truck": 40960}
TRUCK_TIP_ON = 0.05  # rad: the truck load becomes particles when the bed starts tipping
TRUCK_TIP_OFF = 0.02  # rad: ... and goes back to T0 when it is down again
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


# ---------------------------------------------------------------------------- config / IO
@dataclass
class Pile:
    center: tuple[float, float]
    radius: float
    height: float
    top_radius: float = 0.0
    length: float = 0.0  # ridge length along y (0 = cone)


@dataclass
class ConveyorConfig:
    tail: tuple[float, float, float] = (0.0, -15.0, 0.9)
    head: tuple[float, float, float] = (0.0, -1.2, 5.2)
    belt_speed: float = 2.0  # m/s
    flow: float = 0.25  # m^3/s bulk volume while running (provisional)
    width: float = 0.9
    model: str = "simple"  # display: "simple" belt, or "cad" (assets/models conveyor + hopper;
    # tail / head then come from `cad_conveyor_config`)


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
    physics_hz: int = 100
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
    # pacing of the interactive viewer (Genesis ViewerOptions.realtime_factor): 1.0 = Genesis
    # holds scene.step() to real time (scripts/run_site.py); None = no pacing inside the step
    # (the ROS bridge paces the physics itself, docs/ros2.md §19)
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
    # default is 0: SiteSimulator is also embedded headless (the fleet's excavator, the ext_topics
    # adapter, geometry probes) where it must not build a Genesis scene; `run_site.py --grains`
    # defaults to None (auto). Resolved in SiteSimulator (sim.n_grains).
    grain_pool: int | None = 0
    grain_cohesion: float = 1.0  # scale of GrainSpec cohesion / viscous damping (0 = dry)
    hide_parked_grains: bool = True  # draw only the active grains (EntityVisibility)
    grain_spawn_rate: float = 60.0  # grains/s (genesis_wl / fleet values)
    grain_cut_fraction: float = 0.5  # at most this share of a cut / spill / pour becomes grains
    grain_settle_time: float = 0.8
    grain_bucket_max: int = 12  # rigid grains in the backhoe bucket
    # "kinematic" (default) | "dynamic" (Genesis rigid body; cad_truck,
    # cad_backhoe, cad_dozer, `site_physical`). physical_params: site_physical.PhysicalTruckParams
    # (truck) / CrawlerParams (backhoe, dozer) or None (defaults)
    motion: str = "kinematic"  # motion model; was `dynamics`
    physical_params: object = None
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


@dataclass
class MachineCommand:
    """Provisional site-machine command (not the agreed contract)."""
    v: float = 0.0  # m/s, forward positive
    yaw_rate: float = 0.0  # rad/s, left positive
    joint_rates: dict = field(default_factory=dict)  # role -> rad/s
    conveyor_on: bool = False


@dataclass
class JointCommand:
    """Joint-level site command (provisional): angular velocity (rad/s) per
    joint name of `coaria.backends.site_joint.site_joint_schema` (the work joints by their URDF
    names, the wheels / track drives). Missing names are 0. A custom machine: the
    value of each work joint is read by its drive mode (position rad / m, velocity rad/s,
    torque N m; `rates` keeps its name). The physical machine takes the wheel
    / track speeds as they are (no yaw-rate feedback); the kinematic machine turns them into
    travel speed and yaw rate (skid steering, `site_joint.drive_layout`) under its own limits
    and ramps."""
    rates: dict = field(default_factory=dict)  # joint name -> rad/s
    conveyor_on: bool = False  # not a joint (the site conveyor scenes); off by default
    # no valid command (expired / none yet). Position and torque joints of a custom
    # machine hold where they are (velocity joints: their rate 0 in `rates` is the hold)
    hold: bool = False


@dataclass
class MachineState:
    """Machine-level state for the site scripts: time, base pose, travel speed, joint angles.
    All IDEAL simulator values (privileged, sim-only): the pose is the exact base
    pose, not a GNSS fix (no noise, latency or antenna offset), and the speed and joint angles
    are exact. No terrain / payload ground truth."""
    t: float
    x: float
    y: float
    yaw: float
    v: float
    joints: dict
    conveyor_on: bool = False


@dataclass
class SiteGroundTruth:
    payload_volume: float = 0.0
    vessel_volume: float = 0.0
    fed_volume: float = 0.0
    spilled_feed: float = 0.0
    total_volume: float = 0.0
    tool_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))
    tool_edge: np.ndarray = field(default_factory=lambda: np.zeros(3))
    last: StepReport = field(default_factory=StepReport)
    base_z: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    # particle mode (privileged ground truth); volumes are T0 bulk m3 (count * psize^3)
    patch_state: str = "none"  # "none" (t0) | "idle" | "active"
    particles_active: int = 0
    particle_volume: float = 0.0
    particle_held_volume: float = 0.0  # in the bucket / bed (classifier), 0 for the blade
    particles_lost: int = 0  # non-finite + released outside the grid
    proxy_err_m: float = 0.0  # last measured proxy tracking error (max over proxies)
    ledger_rel_err: float = 0.0


# ---------------------------------------------------------------------------- helpers
def _rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


# ---------------------------------------------------------------------------- simulator
class SiteSimulator:
    """Kinematic machine + T0 terrain (+ conveyor / vessel load), rendered with Genesis."""

    def __init__(self, cfg: SiteConfig) -> None:
        self.cfg = cfg
        self.quality = quality_of(cfg)
        self.spec: SiteMachineSpec = site_machine(cfg.machine)
        self.kin = self.spec.kinematics()
        self.material = MATERIALS[cfg.material]
        self.dt = 1.0 / cfg.physics_hz
        # grains: pool cohesion + terrain-rate update (the pool's scene.step is in "physics")
        self.timing = {"machine": 0.0, "terrain": 0.0, "vis": 0.0, "render": 0.0,
                       "granular": 0.0, "physics": 0.0, "grains": 0.0}
        self._built = False
        self._dbg: dict = {}
        self._dbg_T: dict = {}  # key -> transform each debug mesh was drawn with (marker_inplace)
        self.mirror = None  # RayTraceMirror (ray-traced preset), set after build
        self.frames: dict = {}
        # acquisition (render) sim time [ns] of each frame in `frames` (as genesis_fleet)
        self.frame_stamps: dict[str, int] = {}
        # deferred / split images dropped by resets (not read back), or read back but
        # overwritten before they could be taken (split `_split_finish` without `take`)
        self.render_discarded = 0
        # depth images of cfg.depth_cameras, set together with `frames`
        self.depths: dict[str, np.ndarray] = {}
        if cfg.depth_cameras:
            from coaria.rendering.depth_image import depth_refusal, validate_depth_cameras
            validate_depth_cameras(cfg.depth_cameras, cfg.cameras)
            reason = depth_refusal(self.quality)
            if reason is not None:
                raise ValueError(f"depth_cameras: {reason}")
        if cfg.render_mode not in RENDER_MODES_SITE:
            raise ValueError(f"render_mode must be one of {RENDER_MODES_SITE}")
        if cfg.render_mode in ("deferred", "split") and cfg.show_viewer:
            raise ValueError(f"render_mode {cfg.render_mode!r} needs offscreen cameras "
                             "(no show_viewer)")
        if cfg.render_mode == "split" and self.quality.renderer == "raytracer":
            raise ValueError("render_mode 'split' needs the rasterizer (not the ray tracer)")
        # "split" hands the drawn images over as "deferred" does (CameraFrames), one step later
        self._cam_frames = CameraFrames(
            self.frames, self.frame_stamps,
            "deferred" if cfg.render_mode == "split" else cfg.render_mode, self.depths)
        self._split_vis: int | None = None  # split: stamp [ns] of the frame synced, not drawn
        self._split_drawn = 0  # split: tick of the last draw
        if EGO_CAMERA in cfg.cameras and EGO_CAMERA not in cfg.camera_fixed:
            self.ego = ego_mount(cfg.machine, cfg.ego_mount)  # raises for machines without one
            links = {j.parent for j in self.kin.joints.values()} | set(self.kin.parent_joint)
            if self.ego.parent != "base" and self.ego.parent not in links:
                raise ValueError(f"ego mount parent {self.ego.parent!r} is not a link of "
                                 f"{cfg.machine}")
        else:
            self.ego = None
        if cfg.lidars:  # mount names, rate, preset (no Genesis import)
            from coaria.backends.lidar_producer import validate_lidar_config
            mounts = validate_lidar_config(cfg.machine, cfg.lidars, cfg.physics_hz,
                                           cfg.lidar_hz, cfg.lidar_pattern,
                                           cfg.lidar_fields, cfg.lidar_objects)
            links = {j.parent for j in self.kin.joints.values()} | set(self.kin.parent_joint)
            for n, m in mounts.items():
                if m.parent != "base" and m.parent not in links:
                    raise ValueError(f"LiDAR mount {n!r}: parent {m.parent!r} is not a link of "
                                     f"{cfg.machine}")
        self._init_physical()
        self._init_granular()
        self._init_pool()
        self.reset()
        if self.particles:
            self._validate_granular()

    # ------------------------------------------------------------------ state
    def reset(self) -> MachineState:
        c = self.cfg
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               self.material)
        for p in c.piles:
            t.add_pile(p.center, p.radius, p.height, p.top_radius, p.length)
        self.terrain = t
        self._drawn_rev = -1  # redraw (changed tiles) after a reset
        self.t = 0.0
        self.x, self.y, self.yaw = c.start
        self.v = 0.0
        self.w = 0.0
        self.q = {j.name: 0.0 for j in self.kin.joints.values() if j.type != "fixed"}
        for role, val in c.init_joints.items():
            self.q[self.spec.joints[role]] = float(val)
        self.cmd = MachineCommand()
        self.gt = SiteGroundTruth()
        self.vessel = None
        if self.spec.kind == "dump_truck":
            self.vessel = VesselLoad(self.spec.extra["vessel_box"], self.material)
        self.conveyor_on = False
        self._tick = 0
        self._last_render_tick = -(10 ** 9)
        # an image of the previous episode not read back (deferred), or not drawn yet (split)
        self.render_discarded += self._cam_frames.discard()
        if self._split_vis is not None:
            self.render_discarded += len(self.cfg.cameras)
            self._split_vis = None
        self._split_drawn = 0
        # the previous episode's images must not show up after the reset;
        # cleared in place: CameraFrames holds these dicts
        self.frames.clear()
        self.frame_stamps.clear()
        self.depths.clear()
        self._place_base()
        self._update_tool()
        if self.particles and self._built:
            self._granular_reset()
        if self.pool is not None:  # hooks on the new terrain (after the build)
            self._pool_attach()
        if self.physical:
            self._v_ref = self._w_ref = 0.0
            if self._built:
                self._phys.reset()
                self._phys_sync()
                if self.particles:  # the proxies start at the simulated tool
                    self._T_prev = self._proxy_targets()
        self.v0 = self.total_volume()
        return self.state()

    @property
    def needs_scene(self) -> bool:
        """Whether this configuration needs the Genesis scene (cameras, viewer, particles, grain
        pool or physical dynamics); a kinematic machine without them never builds one."""
        c = self.cfg
        return bool(c.cameras or c.show_viewer or self.particles or self.n_grains
                    or self.physical)

    def ensure_built(self) -> bool:
        """Build the Genesis scene now when the configuration needs one (`needs_scene`), so
        that the first `step` does not compile kernels / shaders (e.g. at a backend's
        `connect()`). Returns whether the scene is built. No Genesis import otherwise."""
        if self.needs_scene and not self._built:
            self._build()
        return self._built

    def render_now(self) -> None:
        """Render the cameras at the current tick (acquisition: now, e.g. the frame of a reset)
        and restart the camera-rate grid from this tick. Builds the scene if needed; nothing to
        do without cameras or viewer."""
        if not (self.cfg.cameras or self.cfg.show_viewer):
            return
        self._render()
        self._last_render_tick = self._tick

    def total_volume(self) -> float:
        """Terrain + tool payload + vessel load; the conveyor feed is counted as inflow."""
        v = self.terrain.total_volume()
        if self.vessel is not None:
            v += self.vessel.volume
        return v

    def state(self) -> MachineState:
        roles = {r: self.q[j] for r, j in self.spec.joints.items()}
        return MachineState(self.t, self.x, self.y, self.yaw, self.v, roles, self.conveyor_on)

    def base_T(self) -> np.ndarray:
        if self.physical and self._T_phys is not None:  # the simulated chassis
            return self._T_phys.copy()
        T = np.eye(4)
        T[:3, :3] = _rot_z(self.yaw) @ _rot_y(-self.gt.pitch) @ _rot_x(self.gt.roll)
        T[:3, 3] = (self.x, self.y, self.gt.base_z)
        return T

    def link_T(self, link: str) -> np.ndarray:
        return self.kin.link_transform(link, self.q, self.base_T())

    def frame_T(self, frame: str) -> np.ndarray:
        """World pose of a mount parent frame: "base" (`base_T`) or a URDF link (`link_T`)."""
        return self.base_T() if frame == "base" else self.link_T(frame)

    def lidar_objects(self):
        """LiDAR objects by `cfg.lidar_objects`, snapshot now (physics
        thread, at the LiDAR tick; rendering input only, never an observation): "scene" = the
        active rigid grains (spheres), "all" = + the visual meshes of this machine's URDF
        links and the vessel load. The meshes are posed from `q` with
        the display linkage (`_linkage`, as `_pose_scene` draws
        them; the physical cad_truck from its suspension URDF with the simulated wheel spin and
        suspension travel). None for "off"."""
        from coaria.rendering.lidar_objects import LidarObjects, concat, vessel_field
        mode = self.cfg.lidar_objects
        if mode == "off":
            return None
        parts = []
        if mode == "all":
            B = self.base_T()
            lm = getattr(self, "_lidar_meshes", None)
            truck = self.physical and not self._crawler  # drawn from the _susp URDF
            if lm is None:
                from coaria.rendering.lidar_mesh import LinkMeshes
                text = self.spec.urdf_text()
                if truck:  # as add_entities: a suspension hub above each wheel
                    from coaria.backends.site_physical import truck_wheel_joints
                    from coaria.robots.wheel_suspension import add_wheel_suspension
                    text = add_wheel_suspension(text, truck_wheel_joints(self.cfg.machine))
                lm = self._lidar_meshes = LinkMeshes(text)
            q = dict(self.q)
            q.update(self._linkage(q))
            if truck and self._phys is not None:  # wheel spin + suspension, as _pose_scene
                from coaria.backends.site_physical import truck_wheel_joints
                from coaria.robots.wheel_suspension import SUFFIX

                from .genesis_fleet import cad_truck_wheel_q
                wj = truck_wheel_joints(self.cfg.machine)
                wq, wn = cad_truck_wheel_q(self._phys.truck, wj, [f"{w}{SUFFIX}" for w in wj])
                q.update(zip(wn, (float(v) for v in wq), strict=True))
            parts.append(LidarObjects(meshes=(lm.world(q, B),)))
            if self.vessel is not None:
                parts.append(vessel_field(self.vessel, self.vessel_T()))
        pool = self.pool
        if pool is not None and getattr(pool, "links", None) is not None:
            from coaria.backends.genesis_wl import pool_spheres
            parts.append(pool_spheres(pool))
        return concat(*parts)

    def _display_terrain(self):
        """Terrain as display / sensor consumers see it (as genesis_wl): T0, with the particle
        overlay when a patch exists (its surface is computed when LiDARs are configured)."""
        if self.patch is None:
            return self.terrain
        from coaria.terrain.granular import OverlayTerrainView
        return OverlayTerrainView(self.terrain, self.patch)

    # ------------------------------------------------------------------ stepping
    def send(self, cmd: MachineCommand | JointCommand) -> None:
        if isinstance(cmd, JointCommand):
            from coaria.backends.site_joint import drive_layout
            drive_layout(self.cfg.machine)  # raises for machines without joint commands
            self.check_joint_modes()
        self.cmd = cmd

    def joint_modes(self) -> dict:
        """Drive mode by role: a custom machine's [joints.<role>] mode, "velocity"
        for every other machine."""
        drive = self.spec.extra.get("drive", {}) if self.spec.kind == "custom" else {}
        return {r: drive.get(r, {}).get("mode", "velocity") for r in self.spec.joints}

    def check_joint_modes(self) -> None:
        """ValueError when the kinematic model would get torque-mode joints (it has
        no forces; position and velocity joints are fine)."""
        if self.physical:
            return
        tq = [self.spec.joints[r] for r, m in self.joint_modes().items() if m == "torque"]
        if tq:
            raise ValueError(f"{self.cfg.machine}: joints {tq} take torque commands, which the "
                             "kinematic model cannot apply (it moves joints by rates, no "
                             "forces): use the dynamic model (--motion dynamic; bridge: "
                             "--site-motion dynamic), or set their mode to position / "
                             "velocity")

    def _travel_and_rates(self) -> tuple[float, float, dict]:
        """Travel speed / yaw-rate demand and work-joint rates by role of the current command
        (a JointCommand: the wheel / track speeds as skid steering, `site_joint.drive_layout`)."""
        c = self.cmd
        if not isinstance(c, JointCommand):
            return c.v, c.yaw_rate, c.joint_rates
        from coaria.backends.site_joint import drive_layout, drive_travel
        v, w = drive_travel(drive_layout(self.cfg.machine), c.rates, self.q)
        rates = {role: float(c.rates.get(j, 0.0)) for role, j in self.spec.joints.items()}
        if self.spec.kind == "custom":  # position targets -> rates, hold -> 0
            modes = self.joint_modes()
            for role, val in rates.items():
                if modes[role] == "position":
                    q = self.q[self.spec.joints[role]]
                    rates[role] = 0.0 if c.hold else (val - q) / self.dt
        return v, w, rates

    def step(self, ticks: int) -> MachineState:
        if (self.particles or self.n_grains or self.physical) and not self._built:
            self._build()  # particle mode / grain pool / physical: the scene is stepped every tick
        for k in range(ticks):
            # gt.total_volume is only observable after the last tick of the step
            self._tick_once(record_total=k == ticks - 1)
        every = max(1, self.cfg.physics_hz // self.cfg.camera_hz)
        due = self._tick - self._last_render_tick >= every
        if self.cfg.render_mode == "split" and self.cfg.cameras:
            self._render_split_step(due)
            if due:
                self._last_render_tick = self._tick
        elif self.cfg.show_viewer or (self.cfg.cameras and due):
            self._render()
            self._last_render_tick = self._tick
        return self.state()

    def _tick_once(self, record_total: bool = True) -> None:
        """One physics tick. record_total=False skips refreshing gt.total_volume (a whole-grid
        sum) on ticks after which nobody reads it; the value seen after the step is the same."""
        if self.physical:
            if self._crawler:
                self._tick_crawler(record_total)
            else:
                self._tick_physical(record_total)
            return
        t0 = time.perf_counter()
        dt, s, c = self.dt, self.spec, self.cmd
        v_c, w_c, joint_rates = self._travel_and_rates()
        # travel: speed / yaw-rate limits and a 0.8 m/s^2, 0.6 rad/s^2 ramp
        v_t = float(np.clip(v_c, -s.max_speed, s.max_speed))
        w_t = float(np.clip(w_c, -s.max_yaw_rate, s.max_yaw_rate))
        self.v += float(np.clip(v_t - self.v, -0.8 * dt, 0.8 * dt))
        self.w += float(np.clip(w_t - self.w, -0.6 * dt, 0.6 * dt))
        self.yaw += self.w * dt
        self.x += self.v * np.cos(self.yaw) * dt
        self.y += self.v * np.sin(self.yaw) * dt
        for role, rate in joint_rates.items():
            name = s.joints[role]
            lim = s.joint_speed[role]
            lo, hi = self.kin.limits(name)
            self.q[name] = float(np.clip(self.q[name] + np.clip(rate, -lim, lim) * dt, lo, hi))
        self.conveyor_on = bool(c.conveyor_on)
        self._place_base()
        pose = self._update_tool()
        t1 = time.perf_counter()
        t = self.terrain
        if pose is None or self._t0_tool_suppressed():
            # particle mode: inside an active patch region the particles are the material; no
            # T0 tool this tick, so no cells it occupies for the whole-grid relax below
            t.blocked, t.shove_blocked, t.shove_hold = None, None, False
            t.blade_v = None  # restarts the low-pass when the tool is back
            if pose is not None:
                self.gt.last = StepReport()
        else:
            rep = t.interact(s.tool.geometry, pose, dt)
            if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
                t.relax_local(self.gt.tool_edge, half=3.0)
            self.gt.last = rep
            self.gt.payload_volume = t.payload_volume
        if self.vessel is not None:
            self._dump_truck_tick(dt)
        if self._tick % max(1, self.cfg.physics_hz // 20) == 0:
            t.relax(iterations=2)
        t2 = time.perf_counter()
        if self.particles:
            self._granular_tick(dt)
        self.timing["granular"] += time.perf_counter() - t2
        if self.pool is not None:  # times itself ("physics", "grains")
            self._pool_tick(dt)
        if record_total:
            self.gt.total_volume = self.total_volume()
        self._tick += 1
        self.t += dt
        self.timing["machine"] += t1 - t0
        self.timing["terrain"] += t2 - t1

    # ------------------------------------------------------------------ physical
    def _init_physical(self) -> None:
        """Validate `motion` (no Genesis import). Dynamic: cad_truck, cad_backhoe,
        cad_dozer, cad_backhoe20 (PHYSICAL_SITE_MACHINES)."""
        from coaria.backends.site_physical import (
            PHYSICAL_SITE_MACHINES,
            is_physical_crawler,
            is_physical_site_machine,
        )
        c = self.cfg
        motion = normalize_motion(c.motion, "SiteConfig.motion")
        if motion != c.motion:
            self.cfg = c = replace(c, motion=motion)
        self.physical = motion == "dynamic"
        self._crawler = self.physical and is_physical_crawler(c.machine)
        self._phys = None
        self._T_phys = None
        if not self.physical:
            return
        if not is_physical_site_machine(c.machine):
            raise ValueError(f"--motion dynamic is not implemented for {c.machine!r} yet "
                             f"(available: {', '.join(PHYSICAL_SITE_MACHINES)}); the other site "
                             "machines stay kinematic for now (docs/dynamics_scope.md)")
        # particle mode: the scene keeps rigid-body collision (the machine stands
        # on the ground plane); the particles touch the MeshSet tool proxies only, driven from
        # the simulated tool pose (`_granular_physical_pre` / `_granular_post`)

    def _tick_physical(self, record_total: bool = True) -> None:
        """One physics tick of the physical machine: commands -> terrain / dump truck (pose of the
        last step) -> one scene step -> read the simulated state."""
        t0 = time.perf_counter()
        dt, s, c = self.dt, self.spec, self.cmd
        ph = self._phys
        lim = s.joint_speed["vessel"]
        if isinstance(c, JointCommand):  # the wheel speeds as they are
            from coaria.backends.site_joint import drive_layout
            lay = drive_layout(self.cfg.machine)
            omega = np.array([float(c.rates.get(n, 0.0)) for n in lay.names])
            rate = float(np.clip(c.rates.get(s.joints["vessel"], 0.0), -lim, lim))
            ph.command_wheels(omega, rate, dt)
        else:
            # the same command limits and ramps as the kinematic machine, as wheel / bed targets
            v_t = float(np.clip(c.v, -s.max_speed, s.max_speed))
            w_t = float(np.clip(c.yaw_rate, -s.max_yaw_rate, s.max_yaw_rate))
            self._v_ref += float(np.clip(v_t - self._v_ref, -0.8 * dt, 0.8 * dt))
            self._w_ref += float(np.clip(w_t - self._w_ref, -0.6 * dt, 0.6 * dt))
            rate = float(np.clip(c.joint_rates.get("vessel", 0.0), -lim, lim))
            ph.command(self._v_ref, self._w_ref, rate, dt)
        self.conveyor_on = bool(c.conveyor_on)
        pose = self._update_tool()
        t1 = time.perf_counter()
        t = self.terrain
        if pose is not None:  # (no tool on cad_truck) the reaction resists, never pushes
            from coaria.backends.site_physical import GRAVITY, dissipative_reaction
            rep = t.interact(s.tool.geometry, pose, dt)
            f = dissipative_reaction(rep.force, pose.velocity, ph.mass, dt,
                                     ph.p.reaction_clamp_w * ph.mass * GRAVITY)
            ph.reaction_max = max(ph.reaction_max, float(np.linalg.norm(f)))
            self.gt.last = rep
            self.gt.payload_volume = t.payload_volume
        if self.vessel is not None:
            self._dump_truck_tick(dt)
            ph.update_payload(self.vessel, self.material.density)
        if self._tick % max(1, self.cfg.physics_hz // 20) == 0:
            t.relax(iterations=2)
        ph.update_support(t)
        t2 = time.perf_counter()
        if self.particles:  # lifecycle and proxies at the simulated bed pose
            self._granular_physical_pre(dt)
            self.timing["granular"] += time.perf_counter() - t2
        if self.pool is not None:  # steps the scene (times "physics", "grains")
            self._pool_tick(dt)
        else:
            tp = time.perf_counter()
            self.scene.step()
            self.timing["physics"] += time.perf_counter() - tp
        self._phys_sync()
        if self.particles:  # 20 Hz refresh at the pose after the step
            tg = time.perf_counter()
            self._granular_post(self._proxy_targets())
            self.timing["granular"] += time.perf_counter() - tg
        if record_total:
            self.gt.total_volume = self.total_volume()
        self._tick += 1
        self.t += dt
        self.timing["machine"] += t1 - t0
        self.timing["terrain"] += t2 - t1

    def _tick_crawler(self, record_total: bool = True) -> None:
        """One physics tick of a physical crawler (cad_backhoe, cad_dozer): the
        tool pose of the last step meets the T0 terrain (as the kinematic path), its reaction is
        applied to the tool link as a resisting force, the rollers / joint PD targets are set
        (holding-torque feed-forward incl. that reaction), the plates follow the terrain, one
        scene step, the state is read back. The fleet steps its shared scene
        itself between `crawler_pre` and `crawler_post`."""
        marks = self.crawler_pre()
        if self.particles:  # lifecycle and proxies at the simulated tool pose
            tg = time.perf_counter()
            self._granular_physical_pre(self.dt)
            self.timing["granular"] += time.perf_counter() - tg
        if self.pool is not None:  # steps the scene (times "physics", "grains")
            self._pool_tick(self.dt)
        else:
            tp = time.perf_counter()
            self.scene.step()
            self.timing["physics"] += time.perf_counter() - tp
        self.crawler_post(record_total, marks)

    def crawler_pre(self) -> tuple[float, float, float]:
        """The part of a crawler tick before the scene step (commands, terrain interaction at the
        tool pose of the last step, tool reaction, support plates); returns the timing marks."""
        t0 = time.perf_counter()
        dt, s, c = self.dt, self.spec, self.cmd
        ph = self._phys
        joint = isinstance(c, JointCommand)
        custom = joint and s.kind == "custom"
        if custom:  # per-joint drive modes, the locomotion type's drives
            values = np.array([float(c.rates.get(s.joints[r], 0.0)) for r in ph.roles])
            req = {}
        elif joint:  # track drive speeds as they are, no yaw-rate feedback
            req = {r: c.rates.get(s.joints[r], 0.0) for r in ph.roles}
            tracks = (float(c.rates.get("track_left", 0.0)),
                      float(c.rates.get("track_right", 0.0)))
        else:
            v_t = float(np.clip(c.v, -s.max_speed, s.max_speed))
            w_t = float(np.clip(c.yaw_rate, -s.max_yaw_rate, s.max_yaw_rate))
            self._v_ref += float(np.clip(v_t - self._v_ref, -0.8 * dt, 0.8 * dt))
            self._w_ref += float(np.clip(w_t - self._w_ref, -0.6 * dt, 0.6 * dt))
            req = c.joint_rates
        rates = np.array([float(np.clip(req.get(r, 0.0), -s.joint_speed[r],
                                        s.joint_speed[r])) for r in ph.roles])
        pose = self._update_tool()
        t1 = time.perf_counter()
        t = self.terrain
        if self._t0_tool_suppressed():
            # particle mode: inside an active patch region the particles are the
            # material (as the kinematic tick); no T0 reaction there, and no cells the T0 tool
            # occupies for the whole-grid relax
            rep = StepReport()
            t.blocked, t.shove_blocked, t.shove_hold = None, None, False
            t.blade_v = None  # restarts the low-pass when the tool is back
        else:
            rep = t.interact(s.tool.geometry, pose, dt)
            if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
                t.relax_local(self.gt.tool_edge, half=3.0)
            self.gt.payload_volume = t.payload_volume
        self.gt.last = rep
        ph.reaction(rep, pose, self.gt.tool_edge, dt)
        if custom:
            from coaria.backends.site_joint import drive_layout
            ph.command_drive(drive_layout(self.cfg.machine), c.rates, values, c.hold, self.w,
                             dt)
        elif joint:
            ph.command_tracks(*tracks, rates, dt)
        else:
            ph.command(self._v_ref, self._w_ref, self.w, rates, dt)
        if self._tick % max(1, self.cfg.physics_hz // 20) == 0:
            t.relax(iterations=2)
        ph.update_support(t, self.base_T())
        t2 = time.perf_counter()
        return t0, t1, t2

    def crawler_post(self, record_total: bool, marks: tuple[float, float, float]) -> None:
        """The part of a crawler tick after the scene step: read the simulated state back."""
        t0, t1, t2 = marks
        dt = self.dt
        self._phys_sync()
        if self.particles:  # 20 Hz refresh at the pose after the step
            tg = time.perf_counter()
            self._granular_post(self._proxy_targets())
            self.timing["granular"] += time.perf_counter() - tg
        if record_total:
            self.gt.total_volume = self.total_volume()
        self._tick += 1
        self.t += dt
        self.timing["machine"] += t1 - t0
        self.timing["terrain"] += t2 - t1

    def _phys_sync(self) -> None:
        """Machine state from the simulated machine (base pose, speed, bed / joint angles)."""
        st = self._phys.read(self.t) if self._crawler else self._phys.read()
        T = st["T"]
        self._T_phys = T
        self.x, self.y = float(T[0, 3]), float(T[1, 3])
        self.yaw, pitch, roll = self._phys.euler(T)
        self.v, self.w = st["v"], st["w"]
        if self._crawler:
            self.q.update(st["q"])
        else:
            self.q[self.spec.joints["vessel"]] = st["q_bed"]
        self.gt.base_z, self.gt.pitch, self.gt.roll = float(T[2, 3]), pitch, roll

    def dynamic_summary(self) -> dict | None:
        """Actuator / reaction statistics of the dynamic machine (None when kinematic); report
        key `dynamic_summary` (was `physical`)."""
        return self._phys.summary() if self._phys is not None else None

    def physical_summary(self) -> dict | None:
        """Deprecated alias of `dynamic_summary`."""
        warn_renamed("physical_summary", "dynamic_summary", "SiteSimulator")
        return self.dynamic_summary()

    def work_contact_summary(self) -> dict | None:
        """Physics contacts on the physical crawler's work-link colliders (None otherwise;
        docs/contacts.md)."""
        f = getattr(self._phys, "work_contact_summary", None)
        return f() if f is not None else None

    def _place_base(self) -> None:
        """Plane fit of the heightfield under both tracks, raised to the highest sample."""
        s = self.spec
        fwd = np.array([np.cos(self.yaw), np.sin(self.yaw)])
        left = np.array([-fwd[1], fwd[0]])
        sa = np.linspace(-s.track_length / 2, s.track_length / 2, 7)
        la = np.array([-s.track_gauge / 2, s.track_gauge / 2])
        S, L = np.meshgrid(sa, la, indexing="ij")
        X = self.x + S * fwd[0] + L * left[0]
        Y = self.y + S * fwd[1] + L * left[1]
        h = self.terrain.heights_at(X, Y)
        A = np.column_stack([np.ones(S.size), S.ravel(), L.ravel()])
        coef, *_ = np.linalg.lstsq(A, h.ravel(), rcond=None)
        resid = h.ravel() - A @ coef
        self.gt.base_z = float(coef[0] + max(resid.max(), 0.0))
        self.gt.pitch = float(np.arctan(np.clip(coef[1], -0.6, 0.6)))
        self.gt.roll = float(np.arctan(np.clip(coef[2], -0.6, 0.6)))

    def _update_tool(self, track_velocity: bool = True) -> BucketPose | None:
        """Tool pose now. The edge velocity is the change since the last tracked call over one
        tick; track_velocity=False (drawing) returns velocity 0 and leaves that state alone.
        Before 2026-12-15 drawing also tracked: on the physical crawlers, whose tick reads the
        pose of the last step, the tick after each drawn frame then saw velocity 0, so a bucket
        driven into the pile was not `driving` and spilled to its attitude capacity
        (cad_backhoe20)."""
        s = self.spec
        if s.tool is None:
            return None
        T = self.link_T(s.tool.link)
        R, o = T[:3, :3], T[:3, 3]
        g = s.tool.geometry
        edge = o + R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])
        if not track_velocity:
            self.gt.tool_pos, self.gt.tool_edge = o, edge
            return BucketPose(o, R, np.zeros(3))
        prev = getattr(self, "_prev_edge", None)
        vel = np.zeros(3) if prev is None else (edge - prev) / self.dt
        self._prev_edge = edge
        self.gt.tool_pos = o
        self.gt.tool_edge = edge
        return BucketPose(o, R, vel)

    # ------------------------------------------------------------------ dump truck / conveyor
    def vessel_T(self) -> np.ndarray:
        return self.link_T(self.spec.extra["vessel_link"])

    def _dump_truck_tick(self, dt: float) -> None:
        cv = self.cfg.conveyor
        V = self.vessel_T()
        Rv, ov = V[:3, :3], V[:3, 3]
        if cv is not None and self.conveyor_on:
            vol = cv.flow * dt
            p = self.landing_point(V)
            pv = Rv.T @ (p - ov)
            self.gt.fed_volume += vol
            if self.vessel.inside(pv) and pv[2] > self.vessel.floor - 0.5:
                self.vessel.add(pv, vol)
            else:  # misses the vessel: lands on the terrain
                self.terrain.deposit(float(p[0]), float(p[1]), vol, radius=0.4)
                self.gt.spilled_feed += vol
        # tipping: pour over the rear edge once the vessel is steep enough
        tip = -self.q[self.spec.joints["vessel"]]
        # particle mode: while the load is particles, they pour out by themselves
        if tip > 0.35 and self.vessel.volume > 1e-6 and not self._patch_active():
            out = self.vessel.remove(1.8 * (tip - 0.35) * dt)
            lip = ov + Rv @ np.asarray(self.spec.extra.get("vessel_lip", (-0.9, 0.0, 0.3)))
            if self.pool is not None:  # part of the pour leaves the lip as rigid grains
                out -= min(max(self._pour_grains(out, Rv, lip), 0.0), out)
            self.terrain.deposit(float(lip[0]), float(lip[1]), out, radius=0.5)
            self.terrain.relax_local(lip, half=3.0, max_iter=6)
        self.vessel.hf.relax(iterations=2, rate=0.3)
        self.gt.vessel_volume = self.vessel.volume

    def landing_point(self, V: np.ndarray | None = None, n: int = 0) -> np.ndarray:
        """Where the stream from the conveyor head lands (ballistic, no drag)."""
        cv = self.cfg.conveyor
        head, tail = np.asarray(cv.head, float), np.asarray(cv.tail, float)
        u = (head - tail) / np.linalg.norm(head - tail)
        p0 = head + 0.25 * u
        v0 = cv.belt_speed * u
        V = self.vessel_T() if V is None else V
        Rv, ov = V[:3, :3], V[:3, 3]
        z_land = float(self.terrain.height_at(p0[0], p0[1]))
        for _ in range(3):
            dz = p0[2] - z_land
            tf = (v0[2] + np.sqrt(max(v0[2] ** 2 + 2 * GRAVITY * dz, 0.0))) / GRAVITY
            p = p0 + v0 * tf + np.array([0, 0, -0.5 * GRAVITY * tf * tf])
            pv = Rv.T @ (p - ov)
            if self.vessel is not None and self.vessel.inside(pv):
                z_land = float((ov + Rv @ np.array([pv[0], pv[1], self.vessel.surface(pv)]))[2])
            else:
                z_land = float(self.terrain.height_at(p[0], p[1]))
        return p

    def stream_points(self, n: int, phase: float) -> np.ndarray:
        """Points along the falling stream (for display)."""
        cv = self.cfg.conveyor
        head, tail = np.asarray(cv.head, float), np.asarray(cv.tail, float)
        u = (head - tail) / np.linalg.norm(head - tail)
        p0 = head + 0.25 * u
        v0 = cv.belt_speed * u
        land = self.landing_point()
        # flight time to the landing height
        dz = p0[2] - land[2]
        tf = (v0[2] + np.sqrt(max(v0[2] ** 2 + 2 * GRAVITY * dz, 0.0))) / GRAVITY
        tau = ((np.arange(n) / n + phase) % 1.0) * tf
        return p0 + v0 * tau[:, None] + np.outer(-0.5 * GRAVITY * tau * tau, [0, 0, 1.0])

    # ------------------------------------------------------------------ display
    def _build(self) -> None:
        import genesis as gs
        c = self.cfg
        if not getattr(gs, "_initialized", False):
            gs.init(backend=gs.gpu if c.device == "gpu" else gs.cpu, logging_level="warning",
                    seed=c.seed)
        _disable_marker_xray()
        self.gs = gs
        pool = self.n_grains > 0
        phys = self.physical
        if self.particles:
            # particle mode only: gravity, stepped every tick, no
            # rigid-rigid collision (the proxies must not hit the ground plane)
            sim_opts = gs.options.SimOptions(dt=self.dt, substeps=self._substeps)
            extra = self._granular_solver_kwargs()
            if phys:  # rigid collision on (machine on the plane, MeshSet proxies)
                extra["rigid_options"] = gs.options.RigidOptions(enable_self_collision=False)
        elif pool:
            # grain pool: gravity, stepped every tick, rigid
            # collision between the grains, the ground plane and the tool proxies (the fleet's
            # substeps and contact bound)
            sim_opts = gs.options.SimOptions(dt=self.dt, substeps=2)
            extra = {"rigid_options": gs.options.RigidOptions(
                enable_self_collision=False, max_collision_pairs=max(300, 12 * self.n_grains))}
        elif phys:  # the truck on its wheels (the fleet's options)
            sim_opts = gs.options.SimOptions(dt=self.dt, substeps=2)
            extra = {"rigid_options": gs.options.RigidOptions(enable_self_collision=False)}
        else:
            sim_opts = gs.options.SimOptions(dt=self.dt, gravity=(0.0, 0.0, 0.0))
            extra = {}
        self.scene = gs.Scene(
            sim_options=sim_opts,
            vis_options=vis_options(self.quality),
            **scene_kwargs(self.quality),
            **extra,
            viewer_options=gs.options.ViewerOptions(camera_pos=(-8, -14, 9),
                                                    camera_lookat=(4, 0, 1),
                                                    realtime_factor=c.viewer_realtime_factor),
            show_viewer=c.show_viewer)
        if self.particles:  # the ground the particles rest on (couples with them)
            self.scene.add_entity(gs.morphs.Plane(visualization=not c.scenery),
                                  material=gs.materials.Rigid(coup_friction=0.8))
        elif pool or phys:  # grains / wheels rest on it (z = 0 = terrain base); the T0 heaps do
            # not collide (physical: the wheel support boxes follow them)
            self.scene.add_entity(gs.morphs.Plane(visualization=not c.scenery))
        elif not c.scenery:  # the quarry floor replaces the plane in the picture
            self.scene.add_entity(gs.morphs.Plane(collision=False))
        urdf = self.spec.urdf_path(Path(c.out_dir) / "urdf")
        # particle mode: the display URDF does not fall between the poses (it is never driven)
        umat = ({"material": gs.materials.Rigid(gravity_compensation=1.0)}
                if self.particles or pool else {})
        if phys and self._crawler:  # drawn only (Kinematic), posed from the crawler
            from coaria.backends.site_physical import PhysicalSiteCrawler
            self.robot = self.scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True),
                                               material=gs.materials.Kinematic())
            self._phys = PhysicalSiteCrawler(self, c.physical_params)
            self._phys.add_entities(self.scene, gs, Path(c.out_dir), particles=self.particles)
        elif phys:  # drawn only (Kinematic: no display joint is dynamic), posed from the truck
            from coaria.backends.genesis_wl import _write_atomic
            from coaria.backends.site_physical import PhysicalSiteTruck, truck_wheel_joints
            from coaria.robots.wheel_suspension import add_wheel_suspension
            urdf = Path(c.out_dir) / "urdf" / f"{c.machine}_susp.urdf"
            _write_atomic(urdf, add_wheel_suspension(self.spec.urdf_text(),
                                                     truck_wheel_joints(c.machine)))
            self.robot = self.scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True),
                                               material=gs.materials.Kinematic())
            self._phys = PhysicalSiteTruck(self, c.physical_params)
            self._phys.add_entities(self.scene, gs, Path(c.out_dir), particles=self.particles)
        else:
            self.robot = self.scene.add_entity(gs.morphs.URDF(file=str(urdf), fixed=True,
                                                              collision=False), **umat)
        if self.particles:
            self._add_granular_entities()
        elif pool:
            self._add_pool_entities()
        self.cams = {n: self.scene.add_camera(res=render_res(self.quality, c.camera_res),
                                              pos=(0, -15, 5), lookat=(0, 0, 1),
                                              fov=self.camera_fov(n), far=600,
                                              **camera_kwargs(self.quality))
                     for n in c.cameras}
        self.pipe = CameraPipeline(self.quality, c.cameras, c.seed, depth=c.depth_cameras,
                                   far=600.0, res=c.camera_res)
        self.scene.build()
        self._dof_names = [j.name for j in self.robot.joints if j.n_dofs]
        self._dof_idx = [j.dofs_idx_local[0] for j in self.robot.joints if j.n_dofs]
        self._base_idx = [self.robot.base_link.idx]
        if self.particles:
            self._granular_post_build()
        elif pool:
            self._pool_post_build()  # warm-up and scene reset: before the truck is placed
        if phys:
            self._phys.post_build()
            self._phys_sync()
            self._update_tool()
        from coaria.backends import scene_assets as A
        self.A = A
        rng = np.random.default_rng(c.seed + 3)
        self.mirror = make_mirror(self.scene, self.quality)
        if c.scenery:
            ctr = (c.terrain_origin[0] + c.terrain_size[0] / 2,
                   c.terrain_origin[1] + c.terrain_size[1] / 2)
            piles = [((ctr[0] - 22.0, ctr[1] + 20.0), 8.0, 4.5, (0.55, 0.53, 0.50)),
                     ((ctr[0] + 24.0, ctr[1] + 22.0), 7.0, 4.0, (0.66, 0.55, 0.42))]
            for i, m in enumerate(A.field_scenery(c.scenery_field, ctr, c.seed, piles)):
                self._replace(f"scenery_{i}", m)
        if c.conveyor is not None and c.conveyor.model == "cad":
            self._replace("conveyor", A.cad_model_mesh(
                "cad_conveyor", A.cad_conveyor_pose(c.conveyor.head, c.conveyor.tail)))
        elif c.conveyor is not None:
            self._replace("conveyor", A.conveyor_mesh(c.conveyor.tail, c.conveyor.head,
                                                      c.conveyor.width))
        if c.conveyor is not None:
            tail = np.asarray(c.conveyor.tail)
            self._replace("conveyor_pile", A.stockpile((tail[0] - 3.5, tail[1] - 2.5), 4.0, 2.4,
                                                       self.material.color, 9))
        nx, ny = self.terrain.nx, self.terrain.ny
        self._noise = rng.normal(0, 1, (nx, ny))
        self._fnoise = (fractal_noise((nx, ny), np.random.default_rng(c.seed + 11))
                        if self.quality.terrain_detail else None)
        self._h0 = self.terrain.height.copy()
        self.instancer = A.RockInstancer(seed=c.seed + 50)
        m = 600
        self._rk = {"r": rng.uniform(0.05, 0.09, m), "shape": rng.integers(0, 6, m),
                    "yaw": rng.uniform(0, 2 * np.pi, m), "jit": rng.normal(0, 1, (m, 3)),
                    "rgb": np.clip(np.asarray(self.material.color)[None]
                                   * rng.uniform(0.7, 1.15, (m, 1)), 0, 1)}
        self._drawn_rev = -1
        self._tiles = A.TerrainTiles(self.terrain.height.shape)
        if self.spec.tool is not None and (c.cameras or c.show_viewer):
            from coaria.rendering.payload_heap import warm_up as warm_up_payload_heap
            warm_up_payload_heap()  # payload heap kernels: at setup, not at the first draw
        self._built = True
        if self.particles:
            self._granular_reset()  # e.g. the small pile becomes particles
            self.v0 = self.total_volume()
        # warm-up: the first render compiles shaders and uploads every mesh (about 0.5 s);
        # do it at build time so it does not stall the first control step (not timed)
        saved, saved_rb = dict(self.timing), self._cam_frames.readback_s
        self._render()
        self.timing.update(saved)
        self._cam_frames.readback_s = saved_rb

    def _replace(self, key: str, mesh, T=None) -> None:
        if self.mirror is not None:  # ray tracer: LuisaRender shapes instead of debug meshes
            self.mirror.set(key, mesh, T)
            return
        # the drawn mesh is rewritten in place when it can be (marker_inplace): no new
        # renderer node, so no rebuild of the renderer's primitive table
        marker_inplace.replace(self.scene, self._dbg, self._dbg_T, key, mesh, T)

    def _linkage(self, q: dict) -> dict:
        """Display joints of the assets/models linkage: URDF mimic joints + solved hydraulic
        cylinders following the driven link."""
        from coaria.robots.cad_models import LinkageSolver, cad_model, mimic_q
        out = {}
        spec = self.spec
        if not hasattr(self, "_cad_solver"):
            m = cad_model(spec.cad)
            self._cad_text = spec.urdf_text()
            self._cad_solver = LinkageSolver(m, self.kin) if m.linkages else None
        out.update(mimic_q(self.kin, self._cad_text, q))
        if self._cad_solver is not None:
            out.update(self._cad_solver({**q, **out}))
        return out

    def _render(self) -> None:
        if not self._built:
            self._build()
        if self.cfg.render_mode == "split":  # at once (build, reset frame): all three parts
            self._render_split_now()
            return
        t0 = time.perf_counter()
        self._pose_scene()
        t1 = time.perf_counter()
        cf = self._cam_frames
        # one current GL context for all the cameras of the tick (gl_context)
        with gl_context.holding(self.cams.values()):
            cf.begin(self.pipe)  # deferred: the images of the previous camera tick
            # acquisition: the state just drawn
            stamp = self._tick * (10**9 // self.cfg.physics_hz)
            for k, (name, cam) in enumerate(self.cams.items()):
                self._set_camera_pose(name, cam)
                # The machine is posed without scene.step(), so the simulation step counter
                # does not advance; the ray tracer (LuisaRender) only re-reads link poses when
                # it does, unless forced. Force the first camera of the frame (as genesis_fleet).
                cf.render(self.pipe, name, cam, stamp, force_render=k == 0)
            cf.end(self.pipe)
        if self.cfg.show_viewer:
            self.scene.visualizer.update()
        self.timing["vis"] += t1 - t0
        self.timing["render"] += time.perf_counter() - t1

    def _set_camera_pose(self, name: str, cam) -> None:
        pos, look, *up = self._camera_pose(name)
        # explicit up (world up, or the ego camera's own up): without it Genesis reuses the
        # previous camera y axis
        cam.set_pose(pos=pos, lookat=look, up=tuple(up[0]) if up else (0.0, 0.0, 1.0))

    # --- render_mode "split" (split_render): vis / draw / read back on separate steps ------
    def _render_split_step(self, due: bool) -> None:
        """End of a step in split mode: read back the drawn images when due (the step before
        the next camera tick, `_split_readback_delay`; always before drawing again; with depth
        cameras the depth half one step earlier, `_render_prefetch_depth`), draw what was
        synced at the previous step, then (camera tick) sync this step's state."""
        if not self._built:
            self._build()
        cf = self._cam_frames
        delay = self._split_readback_delay()
        if cf.has_pending() and (self._tick - self._split_drawn >= delay
                                 or self._split_vis is not None):
            self._render_readback()
        elif cf.has_pending() and self.cfg.depth_cameras \
                and delay >= 2 and self._tick - self._split_drawn == delay - 1:
            self._render_prefetch_depth()
        if self._split_vis is not None:
            self._render_draw(self._split_vis)
            self._split_drawn = self._tick
        if due:
            self._render_vis()

    def _render_prefetch_depth(self) -> int:
        """Split with depth cameras, the step before the read back: read the depth images now
        and the colour at the read back, so the two reads of a camera do not land on one step
        (20 Hz at 100 Hz: depth k + 3, colour k + 4; not when the read back is the step after
        the draw). Timer "render", of it `CameraFrames.readback_s`."""
        t0 = time.perf_counter()
        with gl_context.holding(self.cams.values()):
            n = self._cam_frames.prefetch_depth(self.pipe)
        self.timing["render"] += time.perf_counter() - t0
        return n

    def _split_readback_delay(self) -> int:
        """Steps from the draw to the read back: the step before the next camera tick (20 Hz at
        100 Hz: vis k, draw k + 1, read back k + 4), at least the step after the draw. Read at
        the step right after the draw, the read waited longer for the GPU (WSL2 D3D12;
        docs/ros2.md §16.7.3)."""
        every = max(1, self.cfg.physics_hz // self.cfg.camera_hz)
        return max(1, every - 2)

    def _render_split_now(self) -> None:
        """Split mode, at once (scene build, `render_now`): finish the frames in flight, then
        vis, draw and read back the current state. The images finished here are overwritten
        by the frame of now before anyone can take them: counted in `render_discarded` (none
        at the scene build or after a reset, which drops them first)."""
        before = self.render_discarded
        n = self._split_finish()
        self.render_discarded = before + n
        self._render_vis()
        self._render_draw(self._split_vis)
        self._render_readback()

    def _split_finish(self, take=None) -> int:
        """Read back every pending image, then draw the synced frame (if any) and read it back
        (a camera is never drawn again before its previous image was read); the number read.
        When both happen (camera period of one tick: drawn at the last step and synced at it)
        the first images would be overwritten in `frames` by the second: `take()` is called in
        between to hand them over; without `take` they are counted in `render_discarded`."""
        n = self._render_readback()
        if self._split_vis is None:
            return n
        if n:
            if take is not None:
                take()
            else:
                self.render_discarded += n
        self._render_draw(self._split_vis)
        return n + self._render_readback()

    def _render_vis(self) -> None:
        """Split, camera tick: the scene's state (poses, terrain) into the renderer's nodes,
        with the camera poses; the acquisition stamp is this tick (timer "vis")."""
        from coaria.backends import split_render
        t0 = time.perf_counter()
        self._pose_scene()
        for name, cam in self.cams.items():
            self._set_camera_pose(name, cam)
        split_render.sync(self.scene)
        self._split_vis = self._tick * (10**9 // self.cfg.physics_hz)
        self.timing["vis"] += time.perf_counter() - t0

    def _render_draw(self, stamp: int) -> None:
        """Split, the step after vis: draw every camera from the nodes synced at vis (timer
        "render"); colour reads are deferred, reads that cannot be are done now."""
        from coaria.backends import split_render
        t0 = time.perf_counter()
        cf = self._cam_frames
        with gl_context.holding(self.cams.values()), split_render.frozen():
            for name, cam in self.cams.items():
                cf.render(self.pipe, name, cam, stamp)
        self._split_vis = None
        self.timing["render"] += time.perf_counter() - t0

    def _render_readback(self) -> int:
        """Split, the step after the draw: read back the drawn images (timer "render", of it
        `CameraFrames.readback_s`); the number read."""
        if not self._cam_frames.has_pending():
            return 0
        t0 = time.perf_counter()
        with gl_context.holding(self.cams.values()):
            n = self._cam_frames.flush(self.pipe)
        self.timing["render"] += time.perf_counter() - t0
        return n

    def _pose_scene(self) -> None:
        """The machine's pose, the terrain / payload meshes and the grain visibility into the
        Genesis scene (the "vis" part of a camera tick)."""
        q = dict(self.q)
        q.update(self._linkage(q))
        T = self.base_T()
        if self._crawler:  # Kinematic display entity posed from the physical crawler
            vals = np.array([q.get(n, 0.0) for n in self._dof_names])
            self.robot.set_dofs_position(vals, self._dof_idx)
            self.robot.set_pos(T[:3, 3])
            self.robot.set_quat(_R_to_quat(T[:3, :3]))
        elif self.physical:  # Kinematic display entity: wheels and suspension from the truck
            from .genesis_fleet import cad_truck_wheel_q
            if not hasattr(self, "_disp_wheels"):
                from coaria.backends.site_physical import truck_wheel_joints
                from coaria.robots.wheel_suspension import SUFFIX
                nm = dict(zip(self._dof_names, self._dof_idx, strict=True))
                wj = truck_wheel_joints(self.cfg.machine)
                self._disp_wheels = ([nm[w] for w in wj], [nm[f"{w}{SUFFIX}"] for w in wj])
            wq, widx = cad_truck_wheel_q(self._phys.truck, *self._disp_wheels)
            q.update({n: v for n, i in zip(self._dof_names, self._dof_idx, strict=True)
                      for j, v in zip(widx, wq, strict=True) if i == j})
            vals = np.array([q.get(n, 0.0) for n in self._dof_names])
            self.robot.set_dofs_position(vals, self._dof_idx)
            self.robot.set_pos(T[:3, 3])
            self.robot.set_quat(_R_to_quat(T[:3, :3]))
        else:
            vals = np.array([q.get(n, 0.0) for n in self._dof_names])
            self.robot.set_dofs_position(vals, self._dof_idx)
            solver = self.scene.sim.rigid_solver
            solver.set_base_links_pos(T[:3, 3][None], self._base_idx)
            solver.set_base_links_quat(_R_to_quat(T[:3, :3])[None], self._base_idx)
        self._draw()
        if self.pool is not None:
            self.pool.show_active()

    def timing_snapshot(self) -> dict[str, float]:
        """`timing` (cumulative wall time [s] per part) plus "readback": the part of "render"
        spent reading back deferred camera images (`CameraFrames.readback_s`; 0 in sync mode).
        Measurement only (bridge_status, scripts/bench_ros2_genesis_rtf.py)."""
        return {**self.timing, "readback": self._cam_frames.readback_s}

    def flush_render(self, take=None) -> int:
        """Read back the images still pending (render_mode "deferred": the last camera tick of a
        run; "split": also draw the frame synced but not drawn yet, after reading the drawn
        one; `take`, see `_split_finish`) into `frames`; the number read (0 in sync mode)."""
        if not self._built:
            return 0
        if self.cfg.render_mode == "split":
            return self._split_finish(take)
        t = time.perf_counter()
        with gl_context.holding(self.cams.values()):
            n = self._cam_frames.flush(self.pipe)
        self.timing["render"] += time.perf_counter() - t
        return n

    def _draw(self) -> None:
        A, t = self.A, self.terrain
        if t.revision != self._drawn_rev:
            peak = max(p.height for p in self.cfg.piles) if self.cfg.piles else 1.0
            dirty = self._tiles.dirty(t.height)  # only changed tiles are coloured / re-uploaded
            cols = terrain_tile_colors(t.height, t.base, t.cell, self.material.color,
                                       [sl for _, sl in dirty],
                                       noise=self._noise, noise_amp=0.05, pile_height=peak,
                                       shade=(0.8, 0.25), detail=self.quality.terrain_detail,
                                       h0=self._h0, fnoise=self._fnoise)
            for (key, sl), col in zip(dirty, cols, strict=True):
                X, Y, Z, m = A.terrain_tile_arrays(t, sl)
                self._replace(key, A.grid_mesh(X, Y, Z, col, mask=m))
            self._drawn_rev = t.revision
        s = self.spec
        if s.tool is not None:
            pose = self._update_tool(track_velocity=False)  # drawing: no velocity state
            g = s.tool.geometry
            if t.payload_volume > 0.005:
                Tm = np.eye(4)
                Tm[:3, :3], Tm[:3, 3] = pose.rotation, pose.origin
                # heap (rough top, repose across the width), not an extruded prism
                surf = payload_heap(t, g, pose, t.payload_volume, g.width / 2 - 0.05,
                                    shrink=0.95)
                self._replace("payload", A.heap_mesh(surf, self.material.color), Tm)
            else:
                self._replace("payload", None)
        if self.vessel is not None:
            V = self.vessel_T()
            h = self.vessel.hf
            if self.vessel.volume > 0.005:
                dh = h.height - h.base
                col = np.asarray(self.material.color)[None, None] * (
                    0.85 + 0.15 * np.clip(dh / 1.5, 0, 1)[..., None])
                self._replace("vessel_load", A.vessel_load_mesh(self.vessel, col), V)
            else:
                self._replace("vessel_load", None)
            self._draw_conveyor_flow()

    def _draw_conveyor_flow(self) -> None:
        cv = self.cfg.conveyor
        if cv is None or not self.conveyor_on:
            self._replace("flow", None)
            return
        head, tail = np.asarray(cv.head, float), np.asarray(cv.tail, float)
        L = float(np.linalg.norm(head - tail))
        u = (head - tail) / L
        side = np.cross([0.0, 0.0, 1.0], u)
        side /= np.linalg.norm(side)
        rk = self._rk
        nb = 260
        s_ = (np.arange(nb) * (L / nb) + cv.belt_speed * self.t) % L
        belt = tail + np.outer(s_, u) + np.outer(rk["jit"][:nb, 0] * 0.18, side) \
            + np.array([0, 0, 0.08])
        ns = 160
        st = self.stream_points(ns, phase=(self.t * 3.1) % 1.0)
        st = st + rk["jit"][nb:nb + ns] * np.array([0.12, 0.12, 0.05])
        pos = np.vstack([belt, st])
        k = len(pos)
        self._replace("flow", self.instancer.build(pos, rk["r"][:k], rk["shape"][:k],
                                                   rk["yaw"][:k], rk["rgb"][:k]))

    def camera_fov(self, name: str) -> float:
        """Vertical field of view [deg] (ego: from its mount; others 55)."""
        return self.ego.vfov_deg if name == EGO_CAMERA and self.ego is not None else 55.0

    def ego_parent_T(self) -> np.ndarray:
        """World pose of the ego camera's parent frame (base or a link; NumPy kinematics)."""
        return self.base_T() if self.ego.parent == "base" else self.link_T(self.ego.parent)

    def _camera_pose(self, name: str):
        if name in self.cfg.camera_fixed:
            p, look = self.cfg.camera_fixed[name]
            return np.asarray(p, float), np.asarray(look, float)
        if name == EGO_CAMERA:  # body-fixed: (pos, look-at, up), never tracks the tool
            return ego_pose(self.ego_parent_T(), self.ego)
        base = np.array([self.x, self.y, self.gt.base_z])
        fwd = np.array([np.cos(self.yaw), np.sin(self.yaw), 0.0])
        left = np.array([-fwd[1], fwd[0], 0.0])
        if self.spec.tool is not None:
            focus = 0.5 * (base + self.gt.tool_pos) + np.array([0, 0, 0.8])
            tool = self.gt.tool_edge
        else:
            focus = self.vessel_T()[:3, 3] + np.array([0, 0, 1.0])
            tool = focus
        if name == "chase":
            return base - 11.0 * fwd - 6.0 * left + np.array([0, 0, 6.0]), focus
        if name == "closeup":
            return tool + 4.5 * fwd - 6.5 * left + np.array([0, 0, 3.0]), tool
        if name == "cab":
            return base + 0.3 * fwd + np.array([0, 0, 3.4]), tool + 0.5 * fwd
        if name == "orbit":
            a = 0.05 * self.t
            return focus + np.array([14 * np.cos(a), 14 * np.sin(a), 8.0]), focus
        raise KeyError(f"camera '{name}' needs a fixed pose in SiteConfig.camera_fixed")

    # ------------------------------------------------------------------ particle mode
    # EXPERIMENTAL. Only used when
    # cfg.granular != "t0"; the T0 path above does not call any of this.
    def _init_granular(self) -> None:
        """Validate the particle-mode options (before any build; no Genesis import)."""
        c = self.cfg
        self.particles = c.granular != "t0"
        self.patch = None  # GenesisParticlePatch (built in _build)
        self.proxies: dict = {}  # name -> ToolProxy
        self._gspec = None
        self.granular_log: dict = {"ledger_checks": 0, "ledger_errors": 0,
                                   "ledger_first_errors": [], "ledger_rel_err_max": 0.0,
                                   "nonfinite_max": 0, "held_max_m3": 0.0,
                                   "t0_suppressed_ticks": 0, "activation_skipped": [],
                                   "events": [], "gpu_mem_mb": None}
        if c.granular not in SITE_GRANULAR_KINDS:
            if c.granular == "pbd":
                raise ValueError("granular='pbd' is not offered for the site machines: MPM only "
                                 "(decision 2026-12-08; PBD.Liquid holds nothing: bucket 0, bed "
                                 "spills 34 %, docs/granular_entities.md). The wheel loader keeps "
                                 "its PBD version (scripts/run_dig.py).")
            raise ValueError(f"granular must be one of {SITE_GRANULAR_KINDS} for the site "
                             f"machines, got {c.granular!r} (SPH / FEM are not provided)")
        if c.granular_vis not in ("particle", "levelset"):
            raise ValueError("granular_vis must be 'particle' or 'levelset'")
        if c.granular_scheme not in ("region", "cut"):
            raise ValueError("granular_scheme must be 'region' or 'cut'")
        if c.granular_scheme == "cut" and self.spec.kind not in ("excavator", "dozer"):
            raise ValueError(f"granular_scheme 'cut' is available for the excavator (cad_backhoe) "
                             f"and the dozer (cad_dozer) only, not {c.machine!r}")
        self._feeder = None  # CutFeeder / BladeFeeder ("cut" scheme)
        # tool T0 interaction switched off from outside (genesis_fleet: an excavator whose
        # region patch is active, as `_t0_tool_suppressed` does for the site's own patch)
        self.t0_tool_off = None
        if c.device not in ("cpu", "gpu"):
            raise ValueError("device must be 'cpu' or 'gpu'")
        scenes = granular_scenes(c.machine)
        if c.granular_scene and (scenes is None or c.granular_scene not in scenes):
            raise ValueError(f"granular_scene {c.granular_scene!r} is not available for "
                             f"{c.machine} (available: {scenes or 'none'})")
        if not self.particles:
            return
        if scenes is None:
            raise ValueError(f"granular={c.granular} is available for {tuple(SITE_GRANULAR_SCENES)}"
                             f" only, not {c.machine!r}")
        if c.device != "gpu":
            raise ValueError(f"granular={c.granular} needs device='gpu' (MPM on the CPU backend is "
                             "far below real time, docs/granular_entities.md §4)")
        from coaria.backends.genesis_granular import granular_vis_note, vis_for_renderer
        # the ray tracer draws the surface reconstructed from the particles
        note = granular_vis_note(c.granular_vis, vis_for_renderer(c.granular_vis,
                                                                  self.quality.renderer))
        if note:
            warnings.warn(note, stacklevel=3)
        if self.material.display_stone_diameter is not None:  # the genesis_wl rule
            raise ValueError(f"granular={c.granular} cannot be combined with a rocky material "
                             f"({c.material!r}, rock pool); use soil or "
                             "crushed_stone")
        if c.granular_region is None:
            raise ValueError("granular_region is not set: build the config with "
                             "site_scenarios.build_scenario(..., granular=...)")
        if c.granular_substeps < 1:
            raise ValueError("granular_substeps must be >= 1")
        from coaria.backends.genesis_granular import (
            check_tool_width,
            resolve_budget,
            resolve_grid_density,
        )
        from coaria.terrain.granular_profile import resolve_mpm_substeps
        ps = float(c.granular_psize)
        if self.spec.kind == "excavator":  # the bucket holds the particles (region and cut)
            check_tool_width(c.machine, self.spec.tool.geometry.width, ps, "excavator")
        elif self.spec.kind == "dozer" and c.granular_scheme == "cut":  # the band it pushes
            check_tool_width(c.machine, self.spec.tool.geometry.width, ps, "dozer")
        # 0 = auto, resolved into the config (the report shows the values used)
        self.cfg = c = replace(c, granular_grid_density=resolve_grid_density(
            ps, c.granular_grid_density), particle_budget=resolve_budget(
            ps, c.particle_budget, particle_budget(c.machine)))
        # MPM: raised to the stability bound of the grid (SPH/PBD keep the requested value)
        self._substeps = (resolve_mpm_substeps(self.dt, c.granular_grid_density,
                                               c.granular_substeps, "genesis_site")
                          if c.granular == "mpm" else c.granular_substeps)
        from coaria.terrain.granular import GranularPatchSpec
        from coaria.terrain.granular_lifecycle import PatchLifecycle, PatchTrigger
        budget = c.particle_budget
        z0, z1 = c.granular_z
        self._gspec = GranularPatchSpec(c.granular, tuple(c.granular_region), float(z0),
                                        float(z1), ps, int(budget))
        self._gspec.validate()
        kind = self.spec.kind
        # backhoe / dozer: the region becomes particles at reset; released when the tool point
        # leaves the region after having entered it (or rises near the domain ceiling).
        # truck: event-driven (tip start / bed down again), no ceiling.
        if kind == "dump_truck":
            trig = PatchTrigger(self._gspec.region, None, 0.0, "event")
        elif c.granular_scheme == "cut":  # arm the cut while the edge is in the region
            trig = PatchTrigger(self._gspec.region, float(z1) - 0.3, 0.0, "edge_in_region")
        else:
            trig = PatchTrigger(self._gspec.region, float(z1) - 0.3, 2.0, "at_reset")
        self._life = PatchLifecycle(trig)
        self._truck_failed = False

    def _validate_granular(self) -> None:
        """Checks against the terrain (after the first reset)."""
        sp = self._gspec
        sp.validate(self.terrain)
        if self._life.trigger.mode == "at_reset":
            need = sp.required(self.terrain)
            if need > sp.budget:
                raise ValueError(f"granular region holds {need} particles, budget {sp.budget}: "
                                 "shrink the region or raise particle_budget")
            if need == 0:
                raise ValueError("granular region holds no material")

    def _granular_opts(self):
        from coaria.backends.genesis_granular import GranularOptions
        c = self.cfg
        # the region IS the particle domain here (margin 0); no rigid-rigid collision for the
        # kinematic machines (their proxies would hit the plane), kept for the physical ones
        from coaria.backends.genesis_granular import vis_for_renderer
        return GranularOptions(kind=c.granular, grid_density=c.granular_grid_density,
                               vis=vis_for_renderer(c.granular_vis, self.quality.renderer),
                               vis_requested=c.granular_vis, renderer=self.quality.renderer,
                               margin=0.0, rigid_collision=self.physical)

    def _granular_solver_kwargs(self) -> dict:
        from coaria.backends.genesis_granular import solver_scene_kwargs
        return solver_scene_kwargs(self._gspec, self._granular_opts())

    def _proxy_plates(self) -> dict:
        """name -> (ToolPlates, link) of the tool proxies of this machine (tool link frames)."""
        from coaria.terrain import tool_plates as TP
        s = self.spec
        if s.kind == "excavator":
            return {"bucket_proxy": (TP.bucket_plates(s.tool.geometry), s.tool.link)}
        if s.kind == "dozer":
            g = s.tool.geometry
            if g.blade_face_xz:
                # moldboard plates on the drawn face, end plates within it (2026-12-19: the
                # 2 chords bowed back by 6 cm lay up to 0.13 m in front of the drawn face and
                # the 30 cm end plates up to 0.47 m)
                return {"blade_proxy": (TP.blade_face_plates(g.blade_face_xz, g.width, 0.05),
                                        s.tool.link)}
            # no mesh face (trimesh missing): 2 chords bowed back by 6 cm, 30 cm end plates
            return {"blade_proxy": (TP.blade_plates(g.edge_xz, g.lip_xz, g.width, 0.05,
                                                    n_chord=2, sagitta=0.06, end_depth=0.3),
                                    s.tool.link)}
        box = s.extra["vessel_box"]
        bed = TP.bed_plates(box, tailgate=False)
        gate = TP.ToolPlates((self._gate_plate(box),))
        return {"bed_proxy": (bed, s.extra["vessel_link"]), "tailgate_proxy": (gate, None)}

    @staticmethod
    def _gate_plate(box, height: float = 1.0, t: float = 0.05):
        """Tailgate in its own frame: origin on the hinge (top edge), plate hanging down."""
        from coaria.terrain.tool_plates import BoxPlate
        (y0, y1) = box[1]
        return BoxPlate("tailgate", np.array([0.0, (y0 + y1) / 2, -height / 2]),
                        np.array([t, y1 - y0 + 2 * t, height]))

    def _gate_T(self, V: np.ndarray, height: float = 1.0, t: float = 0.05) -> np.ndarray:
        """Top-hinged tailgate hanging plumb: closed on a level bed, swings open (outwards,
        never into the bed) as the bed tips. V: bed pose."""
        x0, fz = self.spec.extra["vessel_box"][0][0], self.spec.extra["vessel_box"][2]
        d = V[:3, :3].T @ np.array([0.0, 0.0, -1.0])  # world down in the bed frame
        phi = float(np.clip(np.arctan2(-d[0], -d[2]), 0.0, 1.4))
        H = np.eye(4)
        c, sn = np.cos(phi), np.sin(phi)
        H[:3, :3] = np.array([[c, 0, sn], [0, 1, 0], [-sn, 0, c]])
        H[:3, 3] = (x0 - t / 2, 0.0, fz + height)
        return V @ H

    def _proxy_targets(self) -> dict:
        out = {}
        for name, (_, link) in self._proxy_def.items():
            if link is not None:
                out[name] = self.link_T(link)
        if "tailgate_proxy" in self._proxy_def:
            out["tailgate_proxy"] = self._gate_T(out["bed_proxy"])
        return out

    def _add_granular_entities(self) -> None:
        from coaria.backends.genesis_granular import GenesisParticlePatch
        from coaria.backends.genesis_tool_proxy import ToolProxy
        c = self.cfg
        self._proxy_def = self._proxy_plates()
        pdir = Path(c.out_dir) / "proxy" / c.machine
        # physical: MeshSet proxies (no rigid contact with the plane / machine in
        # a scene with rigid collision, genesis_fleet's way); kinematic: the MJCF body as before
        body = {"body": "meshset"} if self.physical else {}
        for name, (plates, _) in self._proxy_def.items():
            self.proxies[name] = ToolProxy(self.scene, plates, name, pdir,
                                           visible=c.granular_show_proxy, **body)
        self.patch = GenesisParticlePatch(self.scene, self._gspec, self._granular_opts(),
                                          self.material)
        # the sync cameras draw the particles themselves; the LiDAR needs their surface
        self.patch.want_overlay = bool(self.cfg.lidars)
        if c.granular_scheme == "cut":
            from coaria.backends.genesis_granular import in_domain
            from coaria.terrain.granular_lifecycle import BladeFeeder, CutFeeder, blade_hold_behind
            sp, go = self._gspec, self._granular_opts()

            def dom(p):
                return in_domain(p, sp, go) & (p[:, 2] < sp.z_hi)
            if self.spec.kind == "dozer":
                g = self.spec.tool.geometry
                self._feeder = BladeFeeder(self.patch, g, sp.region, dom,
                                           hold_behind=blade_hold_behind(g))
            else:
                self._feeder = CutFeeder(self.patch, self.spec.tool.geometry, c.granular_spawn,
                                         dom)

    def _granular_post_build(self) -> None:
        """Proxies / patch after scene.build(); compile the particle kernels (and their
        coupling) now, not in the first control step."""
        import subprocess
        for px in self.proxies.values():
            px.post_build()
        self.patch.post_build()
        T = self._proxy_targets()
        self.patch.warmup_begin()
        for _ in range(20):
            for name, px in self.proxies.items():
                px.drive(T[name], T[name], self.dt)
            self.scene.step()
        self.scene.reset()
        self.patch.reset()
        for px in self.proxies.values():  # warm-up drives are not part of the run statistics
            px.stats.update(drives=0, drive_ms=0.0)
            px._cmd_next = None
        try:
            out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used",
                                  "--format=csv,noheader,nounits"], capture_output=True,
                                 text=True, timeout=10, check=False).stdout
            self.granular_log["gpu_mem_mb"] = float(out.strip().splitlines()[0])
        except (OSError, ValueError, IndexError, subprocess.SubprocessError) as e:
            self.granular_log["gpu_mem_mb"] = f"unavailable: {e}"

    def _granular_reset(self) -> None:
        pt = self.patch
        pt.reset()
        self._life.reset()
        if self._feeder is not None:
            self._feeder.reset(self.terrain)
        self._truck_failed = False
        self._T_prev = self._proxy_targets()
        if self._life.trigger.mode == "at_reset":
            ms = pt.activate(self.terrain)
            self.granular_log["events"].append(("activate", round(self.t, 2), round(ms, 1),
                                                pt.n_active))
        self._granular_gt()

    def _patch_active(self) -> bool:
        return self.patch is not None and self.patch.state == "active"

    def _t0_tool_suppressed(self) -> bool:
        """T0 tool interaction is off while the tool point is inside an active patch region
        (the backhoe drive would otherwise put the remaining columns into the T0 payload).
        `t0_tool_off` (set by genesis_fleet for a shared terrain) is checked first."""
        if self.t0_tool_off is not None and self.t0_tool_off():
            return True
        if not self._patch_active() or self.spec.kind == "dump_truck" or self._feeder is not None:
            return False  # "cut" scheme: T0 cuts, the cut feeds the particles
        if self._life.trigger.inside(self.gt.tool_edge):
            self.granular_log["t0_suppressed_ticks"] += 1
            return True
        return False

    def _hold_fn(self, T: dict):
        """Classifier of the held particles (world positions) at the proxy targets T."""
        from coaria.terrain.granular_profile import hold_tol
        s = self.spec
        if s.kind == "excavator":
            from coaria.terrain.granular import bucket_hold_mask
            B = T["bucket_proxy"]
            R, o = B[:3, :3], B[:3, 3]
            geom, tol = s.tool.geometry, hold_tol(self._gspec.psize)
            rep = float(self.material.repose_angle_deg)
            return lambda p: bucket_hold_mask((p - o) @ R, geom, tol, rep, R[2, :])
        if s.kind == "dump_truck":
            from coaria.terrain.granular_lifecycle import vessel_hold_mask
            V, box, tol = T["bed_proxy"], s.extra["vessel_box"], hold_tol(self._gspec.psize)
            return lambda p: vessel_hold_mask(p, V, box, height=2.5, tol=tol)
        if s.kind == "dozer" and self._feeder is not None:  # "cut": the particles it pushes
            return self._feeder.hold_fn(self.terrain, T["blade_proxy"])
        from coaria.terrain.granular_lifecycle import classify_none
        return classify_none

    def _granular_tick(self, dt: float) -> None:
        """Lifecycle, proxy drive (pose k -> k+1), one scene step, terrain-rate refresh."""
        T_now = self._proxy_targets()
        self._granular_pre(dt, T_now)
        for name, px in self.proxies.items():
            px.drive(self._T_prev[name], T_now[name], dt)
        tp = time.perf_counter()
        self.scene.step()
        self.timing["physics"] += time.perf_counter() - tp
        self._T_prev = T_now
        self._granular_post(T_now)

    def _granular_physical_pre(self, dt: float) -> None:
        """Physical machine, before the scene step: lifecycle at the simulated
        tool pose of the last step (T_k), and every proxy put at T_k with the twist of the last
        tick (T_k-1 -> T_k), so after the step it is near the tool pose the step gives
        (`tool_plates.extrapolate_pose`; the grain pool instead drives T_k-1 -> T_k, one tick
        behind). The 20 Hz refresh runs after the step at the new pose (`_granular_post`)."""
        from coaria.terrain.tool_plates import extrapolate_pose, orthonormalize
        T_now = self._proxy_targets()
        self._granular_pre(dt, T_now)
        for name, px in self.proxies.items():
            T = T_now[name].copy()
            T[:3, :3] = orthonormalize(T[:3, :3])  # float32 quaternion of the simulated body
            px.drive(T, extrapolate_pose(self._T_prev[name], T), dt)
        self._T_prev = T_now

    def _granular_pre(self, dt: float, T_now: dict) -> None:
        """Patch / feeder lifecycle at the proxy targets T_now (before the scene step)."""
        pt, life, t = self.patch, self._life, self.terrain
        event, point = None, self.gt.tool_edge
        if self.spec.kind == "dump_truck":
            tip = -self.q[self.spec.joints["vessel"]]
            point = T_now["bed_proxy"][:3, 3]
            if tip < TRUCK_TIP_OFF:  # bed down: a failed attempt only blocks its own dump
                self._truck_failed = False
            if pt.state == "idle" and tip > TRUCK_TIP_ON:
                event = "activate"
            elif pt.state == "active" and tip < TRUCK_TIP_OFF:
                event = "release"
        fd = self._feeder
        if fd is not None:  # hybrid "cut": arm / disarm the T0 cut sink
            act = life.tick(dt, point, fd.armed, gate=lambda: t.payload_volume < 1e-9)
            if act == "activate":
                fd.arm(t)
                self.granular_log["events"].append(("arm", round(self.t, 2)))
            elif act == "release":
                rel = fd.disarm(t, self._hold_fn(T_now))
                self.granular_log["events"].append(
                    ("disarm", round(self.t, 2), {"held_m3": round(rel.to_payload, 4)}))
        else:
            act = life.tick(dt, point, pt.state == "active", gate=self._activation_gate,
                            event=event)
            if act == "release":
                self._release(T_now)
            elif act == "activate":
                self._truck_activate(T_now)

    def _granular_post(self, T_now: dict) -> None:
        """After the scene step, at the terrain rate (20 Hz): feeder conversion / merge, refresh,
        proxy tracking, ledger. T_now: the proxy targets the step ends at (kinematic: the
        pose the proxies were driven to; physical: the simulated pose after the step)."""
        pt, t, fd = self.patch, self.terrain, self._feeder
        if self._tick % max(1, self.cfg.physics_hz // 20) == 0:  # terrain rate (20 Hz)
            if fd is not None:  # settled particles -> T0 before the refresh
                if self.spec.kind == "dozer":  # the band in front of the blade -> particles
                    n = fd.convert(t, T_now["blade_proxy"])
                    if n:
                        self.granular_log["converted_ticks"] = \
                            self.granular_log.get("converted_ticks", 0) + 1
                pt.merge(t, self._hold_fn(T_now))
            if pt.state == "active":
                pt.update(t, self._hold_fn(T_now))
                lg = self.granular_log
                lg["nonfinite_max"] = max(lg["nonfinite_max"], pt.nonfinite)
                lg["held_max_m3"] = max(lg["held_max_m3"], pt.in_bucket_volume)
                self.gt.proxy_err_m = max(px.check()[0] for px in self.proxies.values())
                if self.physical:  # proxy vs. the simulated tool after the step
                    e = max(float(np.linalg.norm(px.pose()[:3, 3] - T_now[n_][:3, 3]))
                            for n_, px in self.proxies.items())
                    lg["proxy_tool_err_max_m"] = max(lg.get("proxy_tool_err_max_m", 0.0), e)
            if fd is not None:  # 0 once every particle went back to T0
                fd.held_volume, fd.pending = pt.in_bucket_volume, 0.0
            self._ledger_check()
            self._granular_gt()

    def _activation_gate(self) -> bool:
        """Truck: something to dump and no failed attempt in this dump."""
        if self.spec.kind != "dump_truck":
            return True
        return not self._truck_failed and self.vessel.volume > 0.05

    def _truck_activate(self, T: dict) -> None:
        """Tip start: the vessel load becomes particles with the bed velocity (rigid motion of
        the bed, from the previous to the current pose)."""
        from coaria.backends.genesis_granular import in_domain
        from coaria.terrain.granular_lifecycle import to_world, vessel_to_particles
        from coaria.terrain.tool_plates import proxy_twist
        pt, ves = self.patch, self.vessel
        Va, Vb = self._T_prev["bed_proxy"], T["bed_proxy"]
        (x0, x1), (y0, y1), fz = self.spec.extra["vessel_box"]
        corners = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1)
                            for z in (fz, fz + ves.max_height() + 0.1)])
        if not in_domain(to_world(corners, Va), self._gspec, self._granular_opts()).all():
            self._truck_failed = True
            self.granular_log["activation_skipped"].append(
                (round(self.t, 2), "bed outside the particle domain"))
            return
        try:  # raises before touching the vessel when the load exceeds the budget
            conv = vessel_to_particles(ves, self._gspec.psize, self._gspec.budget)
        except ValueError as e:
            self._truck_failed = True
            self.granular_log["activation_skipped"].append((round(self.t, 2), str(e)))
            return
        pos = to_world(conv.pos, Va)
        v, w_body = proxy_twist(Va, Vb, self.dt)
        vel = v + np.cross(Va[:3, :3] @ w_body, pos - Va[:3, 3])
        ms = pt.activate_from(self.terrain, pos, vel, conv.volume)
        self.granular_log["events"].append(("activate", round(self.t, 2), round(ms, 1),
                                            pt.n_active))
        self._granular_gt()

    def _release(self, T: dict | None = None) -> None:
        from coaria.terrain.granular_lifecycle import particles_to_vessel, to_frame
        pt = self.patch
        T = self._proxy_targets() if T is None else T
        sink = None
        if self.spec.kind == "dump_truck":
            V, ps = T["bed_proxy"], self._gspec.psize

            def sink(p: np.ndarray) -> float:
                return particles_to_vessel(self.vessel, to_frame(p, V), ps)
        rel = pt.release(self.terrain, self._hold_fn(T), held_sink=sink)
        self.granular_log["events"].append(
            ("release", round(self.t, 2), round(pt.stats["release_ms"][-1], 1),
             {"held_m3": round(rel.to_payload, 4), "ground_m3": round(rel.to_ground, 4),
              "outside_m3": round(rel.to_outside, 4)}))
        self._granular_gt()

    def release_patch(self) -> None:
        """Hand the active particles back to T0 now (end of a run, before the final ledger)."""
        if self._feeder is not None:
            self._feeder.reset(self.terrain)
        if self._patch_active():
            self._release()
            self._life.reset()
            self._ledger_check()

    def _ledger_check(self) -> None:
        from coaria.terrain.protocol import ledger_errors
        t, lg = self.terrain, self.granular_log
        ref = self.v0 + self.gt.fed_volume
        ves = self.vessel.volume if self.vessel is not None else 0.0
        errs = self.patch.check(t) + ledger_errors(t, ref, extra_volume=ves)
        rel = abs(t.total_volume() + ves - ref) / max(ref, 1e-12)
        lg["ledger_checks"] += 1
        lg["ledger_rel_err_max"] = max(lg["ledger_rel_err_max"], rel)
        self.gt.ledger_rel_err = rel
        if errs:
            lg["ledger_errors"] += 1
            if len(lg["ledger_first_errors"]) < 5:
                lg["ledger_first_errors"].append((round(self.t, 2), errs))

    def _granular_gt(self) -> None:
        g, pt = self.gt, self.patch
        g.patch_state = pt.state
        g.particles_active = pt.n_active
        g.particle_volume = pt.held_volume()
        g.particle_held_volume = pt.in_bucket_volume
        g.particles_lost = pt.nonfinite + pt.stats["n_outside"]

    def granular_check(self) -> list[str]:
        """Patch ledger invariant (privileged, measurement): [] when it holds."""
        return [] if self.patch is None else self.patch.check(self.terrain)

    def granular_summary(self) -> dict | None:
        """Particle-mode statistics for report.json (None in T0 mode)."""
        if not self.particles:
            return None
        from coaria.backends.genesis_granular import particle_domain
        c, sp = self.cfg, self._gspec
        lo, hi = particle_domain(sp, self._granular_opts())
        out = {"kind": c.granular, "scene": c.granular_scene, "scheme": c.granular_scheme,
               "spawn": c.granular_spawn, "psize": sp.psize,
               "grid_density": c.granular_grid_density, "substeps": self._substeps,
               "mpm_substeps_requested": c.granular_substeps,
               "mpm_substeps_used": self._substeps,
               "budget": sp.budget, "region": list(sp.region), "z": [sp.z_lo, sp.z_hi],
               "domain": [list(map(float, lo)), list(map(float, hi))],
               "trigger": self._life.trigger.mode, **self.granular_log}
        if self.patch is not None:
            out["patch"] = self.patch.summary()
            out["proxies"] = [px.summary() for px in self.proxies.values()]
        if self._feeder is not None and hasattr(self._feeder, "summary"):
            out["spawn"] = self._feeder.spawn  # "front" for the blade
            out["blade"] = self._feeder.summary()
        return out

    # ------------------------------------------------------------------ grain pool
    # Rigid grain pool (T1). Only used
    # when n_grains > 0; the T0 path and the particle mode do not call any of this.
    # Where the grains come from (all taken from a ledger flow, never added):
    #   excavator: its cut (GrainPool.cut_sink, generic opening, as the fleet backhoe) and its
    #              spill / dump (GrainPool.spill_sink); settled in the bucket -> payload;
    #   dozer:     what the blade cuts while pushing (`_blade_sink`; the push-mode blade
    #              carries nothing): grains start in front of the moldboard and tumble ahead;
    #   dump truck: the pour over the rear lip while the bed tips (`_pour_grains`).
    # A grain that lands on a T0 heap or comes to rest goes back into the heightfield where it
    # is (GrainPool.update_tools). The T0 heaps are not colliders (as genesis_wl / fleet).
    def _init_pool(self) -> None:
        """Resolve the pool size (no Genesis import): the genesis_wl / fleet rule, for the
        machines of SITE_POOL_MACHINES; no pool together with particles."""
        from coaria.backends.genesis_wl import resolve_pool_size
        c = self.cfg
        self.pool = None
        n = c.grain_pool
        if not is_pool_machine(c.machine):
            if n:  # an explicit N for a machine the pool was not run with
                raise ValueError(f"the rigid grain pool is offered for {SITE_POOL_MACHINES} "
                                 f"only, not {c.machine!r} (set grain_pool=0)")
            n = 0
        self.n_grains = resolve_pool_size(n, self.material, self.particles,
                                          rocky_with_particles_ok=False)
        if c.grain_cohesion < 0:
            raise ValueError("grain_cohesion must be >= 0")
        self.pool_log = self._new_pool_log()

    @staticmethod
    def _new_pool_log() -> dict:
        return {"proxy_err_max_m": 0.0, "proxy_jumps": [], "tool_jumps": 0, "carried": 0,
                "dynamic_err_max_m3": 0.0, "ledger_checks": 0, "ledger_errors": 0,
                "ledger_first_errors": [], "ledger_rel_err_max": 0.0}

    @property
    def dynamic_layer(self) -> str:
        """"rigid_pool", "t0" or the particle kind (report.json, scripts/video_coverage.py)."""
        if self.particles:
            return self.cfg.granular
        return "rigid_pool" if self.n_grains else "t0"

    def _add_pool_entities(self) -> None:
        from coaria.backends.genesis_tool_proxy import PROXY_MASK, ToolProxy
        from coaria.backends.genesis_wl import GrainPool
        c = self.cfg
        # tool proxies (MeshSet, invisible): the backhoe bucket and the dozer blade, the plates
        # of the particle mode. The truck has none: its grains start outside the bed.
        self._proxy_def = ({} if self.spec.kind == "dump_truck" else self._proxy_plates())
        pdir = Path(c.out_dir) / "proxy" / c.machine
        for name, (plates, _) in self._proxy_def.items():
            self.proxies[name] = ToolProxy(self.scene, plates, name, pdir, visible=False,
                                           body="meshset")
        # grains: Genesis default masks plus the proxy bit (they hit the proxies and the plane)
        self.pool = GrainPool(self, self.n_grains, conaffinity=0xFFFF | PROXY_MASK)
        self.pool.generic_opening = True  # a backhoe bucket opens along other axes

    def _pool_post_build(self) -> None:
        """After scene.build(): compile the grain contact kernels now (a first contact
        otherwise stalls a step, genesis_wl._warmup), then reset and attach."""
        for px in self.proxies.values():
            px.post_build()
        pool = self.pool
        pool.post_build()
        k = min(8, pool.n)
        idx = np.arange(k)
        pos = np.column_stack([np.full(k, -60.0) + 0.05 * idx, np.full(k, -60.0),
                               0.3 + 0.25 * idx])
        pool._set(idx, pos, np.zeros((k, 3)))
        for _ in range(40):
            self.scene.step()
        self.scene.reset()
        for px in self.proxies.values():
            px.stats.update(drives=0, drive_ms=0.0)
            px._cmd_next = None
        self._pool_attach()

    def _pool_attach(self) -> None:
        """Pool state and terrain hooks for the current terrain (reset / after the build)."""
        pool = self.pool
        if pool is None or not hasattr(pool, "links"):  # before the build: attached after it
            return
        from coaria.backends.genesis_fleet import POOL_JUMP_SPEED, _calm_pose
        self._calm, self._jump_speed = _calm_pose, POOL_JUMP_SPEED
        pool.reset()
        t = self.terrain
        kind = self.spec.kind
        t.cut_sink = (self._pool_cut if kind == "excavator"
                      else self._blade_sink if kind == "dozer" else None)
        t.spill_sink = self._pool_spill if kind == "excavator" else None
        pool.vessel_sink = None
        pool.payload_sink = None  # settled grains -> terrain.payload_volume (the bucket)
        self.pool_log = self._new_pool_log()
        self._tool_prev = None
        self._lip_prev = None
        self._T_prev = self._proxy_targets()

    def _pool_cut(self, dv: float, geom, pose: BucketPose) -> float:
        return self.pool.cut_sink(dv, geom, self._calm(pose))

    def _pool_spill(self, out: float, geom, pose: BucketPose) -> float:
        return self.pool.spill_sink(out, geom, self._calm(pose))

    def _pool_rate(self, cap: int) -> int:
        """Grains due this tick at cfg.grain_spawn_rate (the pool's remainder), at most cap."""
        p = self.pool
        p._rate_acc += self.cfg.grain_spawn_rate / self.cfg.physics_hz
        n = int(p._rate_acc)
        p._rate_acc -= n
        return min(n, cap)

    def _blade_sink(self, dv: float, geom, pose: BucketPose) -> float:
        """Dozer cut sink: part of what the blade cuts (<= grain_cut_fraction) becomes grains in
        front of the moldboard, on its upper part (30-90 % of edge -> top), 0.1 m + radius ahead
        of the face (blade +x, the front of `blade_plates`), lifted above the T0 surface there,
        with the blade's velocity plus 0.6 m/s forward. The rest is pushed ahead by the T0
        terrain as before (no double counting)."""
        n = self._pool_rate(2)
        if n <= 0:
            return 0.0
        pose = self._calm(pose)
        rng = np.random.default_rng(self._tick + 13)
        e, lip = np.asarray(geom.edge_xz, float), np.asarray(geom.lip_xz, float)
        R, o = pose.rotation, pose.origin
        t = self.terrain
        pool = self.pool
        fwd = R @ np.array([1.0, 0.0, 0.0])
        fwd_h = np.array([fwd[0], fwd[1], 0.0]) / max(float(np.hypot(fwd[0], fwd[1])), 1e-9)

        def positions(idx):
            m = len(idx)
            r = pool.radius[idx]
            a = rng.uniform(0.3, 0.9, m)
            pxz = e + a[:, None] * (lip - e)
            pb = np.column_stack([pxz[:, 0] + 0.1 + r,
                                  rng.uniform(-1, 1, m) * (geom.width / 2 - 0.3), pxz[:, 1]])
            pw = pb @ R.T + o
            h = t.heights_at(pw[:, 0], pw[:, 1])
            pw[:, 2] = np.maximum(pw[:, 2], h + r + 0.02)
            return pw, pose.velocity[None] + 0.6 * fwd_h[None]
        return pool._spawn(dv * self.cfg.grain_cut_fraction, n, positions)

    def _pour_grains(self, out: float, Rv: np.ndarray, lip: np.ndarray) -> float:
        """Truck tipping: part of the pour (<= grain_cut_fraction) leaves the rear lip as grains,
        0.15 m + radius behind it, across the bed width, above the T0 surface, with the lip's
        velocity plus 0.8 m/s backwards (bed -x, horizontal)."""
        v_lip = np.zeros(3) if self._lip_prev is None else (lip - self._lip_prev) / self.dt
        self._lip_prev = lip.copy()
        if float(np.linalg.norm(v_lip)) > self._jump_speed:
            v_lip = np.zeros(3)
        n = self._pool_rate(4)
        if n <= 0 or out <= 0:
            return 0.0
        rng = np.random.default_rng(self._tick + 17)
        (_, _), (y0, y1), _ = self.spec.extra["vessel_box"]
        back = Rv @ np.array([-1.0, 0.0, 0.0])
        back_h = np.array([back[0], back[1], 0.0]) / max(float(np.hypot(back[0], back[1])),
                                                         1e-9)
        side = Rv @ np.array([0.0, 1.0, 0.0])
        t, pool = self.terrain, self.pool

        def positions(idx):
            m = len(idx)
            r = pool.radius[idx]
            y = rng.uniform(y0 + 0.25, y1 - 0.25, m)
            pw = lip[None] + (0.15 + r)[:, None] * back_h[None] + y[:, None] * side[None]
            h = t.heights_at(pw[:, 0], pw[:, 1])
            pw[:, 2] = np.maximum(pw[:, 2], h + r + 0.02)
            return pw, v_lip[None] + 0.8 * back_h[None]
        return pool._spawn(out * self.cfg.grain_cut_fraction, n, positions)

    def _carry_grains(self, name: str, T_a: np.ndarray, T_b: np.ndarray) -> np.ndarray:
        """A tool pose jump (faster than POOL_JUMP_SPEED, e.g. the base plane fit stepping onto
        a heap): move the grains inside the tool envelope at T_a rigidly to T_b and drive the
        proxy from T_b (the fleet rule, `FleetSimulator._carry_grains`)."""
        from coaria.backends.genesis_wl import _inside_profile, _np
        pool, lg = self.pool, self.pool_log
        lg["tool_jumps"] += 1
        idx = np.flatnonzero(pool.active)
        if len(idx):
            solver = self.scene.sim.rigid_solver
            pos = _np(solver.get_links_pos(pool.links[idx]))
            pb = (pos - T_a[:3, 3]) @ T_a[:3, :3]
            m = _inside_profile(pb, self.spec.tool.geometry, margin=-0.05)
            if m.any():
                solver.set_base_links_pos(pb[m] @ T_b[:3, :3].T + T_b[:3, 3],
                                          pool.links[idx[m]])
                lg["carried"] += int(m.sum())
        return T_b

    def _pool_tick(self, dt: float) -> None:
        """Every physics tick: proxies (last pose -> this one), cohesion, one scene step; at the
        terrain rate (20 Hz) the grain merge, proxy tracking and ledger checks."""
        tg = time.perf_counter()
        T_now = self._proxy_targets()
        for name, px in self.proxies.items():
            T_a = self._T_prev[name]
            if np.linalg.norm(T_now[name][:3, 3] - T_a[:3, 3]) > self._jump_speed * dt:
                T_a = self._carry_grains(name, T_a, T_now[name])
            px.drive(T_a, T_now[name], dt)
        self._T_prev = T_now
        self.pool.apply_cohesion(dt)
        tp = time.perf_counter()
        self.scene.step()
        t3 = time.perf_counter()
        every = max(1, self.cfg.physics_hz // 20)
        if self._tick % every == 0:
            self._pool_update(every * dt)
        self.timing["physics"] += t3 - tp
        self.timing["grains"] += (tp - tg) + (time.perf_counter() - t3)

    def _pool_update(self, dt: float) -> None:
        """Terrain rate: merge grains (bucket payload / terrain), proxy tracking error, ledger
        (conservation incl. the vessel, dynamic_volume == active grain volume)."""
        from coaria.terrain.protocol import ledger_errors
        tools = {}
        s = self.spec
        if s.kind == "excavator":  # the dozer blade and the truck hold no grains
            T = self.link_T(s.tool.link)
            R, org = T[:3, :3], T[:3, 3]
            g = s.tool.geometry
            edge = org + R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])
            vel = np.zeros(3) if self._tool_prev is None else (edge - self._tool_prev) / dt
            self._tool_prev = edge
            tools[0] = (g, BucketPose(org, R, vel))
        self.pool.update_tools(tools, dt)
        lg = self.pool_log
        for name, px in self.proxies.items():
            e_p, e_a = px.check()
            lg["proxy_err_max_m"] = max(lg["proxy_err_max_m"], e_p)
            if e_p > 0.05 and len(lg["proxy_jumps"]) < 20:
                lg["proxy_jumps"].append((round(self.t, 2), name, round(e_p, 4), round(e_a, 2)))
        t = self.terrain
        dyn = abs(t.dynamic_volume - self.pool.active_volume)
        lg["dynamic_err_max_m3"] = max(lg["dynamic_err_max_m3"], dyn)
        ref = self.v0 + self.gt.fed_volume
        ves = self.vessel.volume if self.vessel is not None else 0.0
        errs = ledger_errors(t, ref, extra_volume=ves)
        if dyn > 1e-9:
            errs.append(f"dynamic_volume {t.dynamic_volume:.9g} != active grains "
                        f"{self.pool.active_volume:.9g} m^3")
        lg["ledger_checks"] += 1
        lg["ledger_rel_err_max"] = max(lg["ledger_rel_err_max"],
                                       abs(t.total_volume() + ves - ref) / max(ref, 1e-12))
        if errs:
            lg["ledger_errors"] += 1
            if len(lg["ledger_first_errors"]) < 5:
                lg["ledger_first_errors"].append((round(self.t, 2), errs))

    def pool_summary(self) -> dict | None:
        """Grain pool statistics for report.json (None without a pool)."""
        if self.pool is None:
            return None
        p = self.pool
        src = {"excavator": "cut + spill (bucket)", "dozer": "blade cut (push)",
               "dump_truck": "bed pour (tipping)"}[self.spec.kind]
        return {"n": p.n, "source": src, "grain_cohesion": self.cfg.grain_cohesion,
                "stats": dict(p.stats), "active_end": int(p.active.sum()),
                "active_end_m3": p.active_volume, "cohesion_wall_s": p.cohesion_wall_s,
                **self.pool_log, "proxies": [px.summary() for px in self.proxies.values()]}

    def ground_truth(self) -> SiteGroundTruth:
        return self.gt


def granular_profile_kwargs(machine: str, profile, name: str | None = None) -> dict:
    """Keyword arguments for `site_scenarios.build_scenario` from the entry of this machine in
    a `GranularProfile` (pure; name defaults to the machine name). excavator: tool region -> the
    small pile at reset, cut -> hybrid; dozer: tool region -> the windrow, cut -> hybrid (the
    band in front of the blade); dump truck: bed unload -> the dump as particles. Everything
    else -> {"granular": "t0"}."""
    from coaria.terrain.granular_profile import GranularProfile
    if not isinstance(profile, GranularProfile):
        raise TypeError("profile must be a GranularProfile")
    kind = site_machine(machine).kind
    m = profile.for_machine(name or machine, kind)
    on = m.bed == "unload" if kind == "dump_truck" else m.tool != "t0"
    if not on:
        return {"granular": "t0"}
    if profile.solver != "mpm":
        raise ValueError(f"the site machines offer MPM only, profile solver is "
                         f"{profile.solver!r}")
    kw = {"granular": "mpm", "granular_psize": profile.psize,
          "granular_grid_density": profile.grid_density}
    if profile.budget:
        kw["particle_budget"] = profile.budget
    if kind == "excavator":
        kw.update(granular_scheme=m.tool, granular_spawn=m.spawn)
    elif kind == "dozer":
        kw.update(granular_scheme=m.tool)
    return kw


def axis_rotation(axis, angle) -> np.ndarray:  # re-export for policies / tests
    return axis_angle(np.asarray(axis, float), angle)
