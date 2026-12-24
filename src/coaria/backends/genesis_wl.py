"""Genesis wheel-loader backend with T0 heightfield terrain (scoop / carry / dump).

Coupling (see docs/algorithms.md §1-§3):
- Genesis: rigid vehicle on a fixed collision plane (no per-frame scene rebuild).
- TerrainCore (NumPy heightfield) owns the bulk material. Each physics tick the bucket pose is
  read from Genesis, the terrain cuts intersecting material into the payload ledger and returns
  a provisional resistance + payload-weight wrench applied to the bucket link.
- Wheel support on the pile: one fixed box per wheel is moved every tick so that its top face is
  the heightfield support plane under that wheel (kinematic local collider). Genesis resolves
  the wheel contact and friction. The pile is not otherwise a collider.
- Rigid grain pool (T1, the default dynamic layer for every material with a `GrainSpec`;
  `grain_pool=0` = T0 only): a bounded pool of rigid convex grains (rocks, crushed-stone
  grains, soil clods). Grains are spawned from cut / spilled volume, collide with the hollow
  bucket, wheels, patches and each other, and merge back into the heightfield, the payload or a
  truck bed. Volume is ledgered in `terrain.dynamic_volume`, so nothing is double counted.
  Display stones on the terrain / payload surface (`display_stone_diameter`) are separate (coarse only).
- Optional dump truck (`truck`): fixed box colliders for chassis and cab; the bed load is a
  `VesselLoad` (small heightfield in the truck frame). Material spilled from the bucket edge
  while the edge is over the bed goes into the bed, the rest falls onto the terrain.
- Display: heightfield / payload / scenery as Genesis debug meshes (no scene rebuild),
  `coaria.backends.wl_visuals`. render_mode "sync" draws and renders inside the physics step;
  "async" renders in a worker process from state snapshots (`coaria.backends.wl_render_worker`),
  so the physics loop does not wait for the cameras. "deferred" draws inside the physics step
  as "sync" but reads the images back at the next camera tick, after the physics in between
  (`coaria.backends.deferred_readback`): frames arrive one render late with their acquisition
  stamp, as with "async".
- Motion model: `motion` "dynamic" (default, everything above) or "kinematic": the
  machine pose (base and joints) is set directly from the same `Action` by the fleet's
  `KinematicLoader` (no tyre slip; no stalling; nothing pushes back). The URDF is a
  Genesis Kinematic entity (drawn, no physics, no collision); terrain cutting, the T0 ledger,
  the payload, the truck bed and the rigid grain pool work as in the dynamic variant, the
  grains hit a MeshSet proxy of the bucket plates (`genesis_tool_proxy.ToolProxy`, as the
  fleet). The terrain reaction is computed (`gt.last.force`) but not applied. The particle
  patch (`granular`) touches the same proxy; a pose jump carries the held
  particles with the bucket (`GenesisParticlePatch.carry`) and the cut spawns them with the
  calm velocity (`genesis_fleet._calm_pose`).
- Control: `control_mode` "action" (default) takes the 4-value `Action` (stiff velocity / position
  targets). "machine" takes machine-level `MachineCommand`s: every physics tick
  the drive model (`coaria.machines.wheel_loader`) turns the inputs into wheel torques (tractive
  force, brake and rolling resistance) and joint rate demands with effort limits.
  "joint" takes joint-level `MachineCommand`s of `joint_schema` (one angular velocity
  per driven joint: articulation, boom, bucket and each wheel; `<model>_joints/0.1`): the
  wheels are velocity-controlled with the action mode's torque range, the work joints follow
  the integrated rates with the drive model's effort limits (as "machine"). No drive model.
- LiDAR (`lidars` / `lidar_hz` / `lidar_pattern` / `lidar_wait`):
  `coaria.backends.lidar_producer.LidarProducer` scans the display terrain
  (`_display_terrain()`, copied at the LiDAR tick) from the mount on the base link
  (`base_pose()`, as the ego camera; dynamic and kinematic): inline on the physics thread in
  lockstep (`lidar_wait`), on a worker thread in realtime. Hand-over by
  `enable_lidar_drain` / `drain_lidar` / `flush_lidar` / `lidar_extrinsics` (parent
  "rear_body", as the camera extrinsics). By default only the terrain is seen; `lidar_objects`
  (opt-in) "scene" adds the truck (its display mesh, `lidar_truck_mesh`,
  + bed load) and the active rigid grains, "all" also the machine's own links (the visual
  meshes of the URDF, posed from the Genesis dofs or the kinematic joint
  values), snapshot at the LiDAR tick. The mesh kernel is numba (sim extra), or NumPy with one
  warning (slow scans). The clouds are not put
  into `observe().sensors`.

Genesis is imported lazily so that `import coaria` never requires it.
"""
from __future__ import annotations

import os
import time
from collections import deque
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from coaria.core.contracts import (
    Action,
    Capabilities,
    ClockDomain,
    Observation,
    RobotState,
    SensorFrame,
    Stamp,
)
from coaria.core.machine import (
    WHEEL_LOADER_SCHEMA,
    CommandState,
    MachineCommand,
    MachineFeedback,
    MachineSchema,
    joint_rate_schema,
    validate_command,
)
from coaria.core.naming import (
    GRAIN_POOL_FIELDS,
    LEGACY_MOTION,
    MOTION_MODELS,
    module_aliases,
    normalize_motion,
    renamed_fields,
    render_fields,
    warn_renamed,
)
from coaria.machines.wheel_loader import (
    ARTICULATION_LIMIT_RAD,
    WheelLoaderDrive,
    WheelLoaderDriveParams,
)
from coaria.robots.camera_mounts import EGO_CAMERA, ego_mount
from coaria.robots.dump_truck import DumpTruckSpec, pose_matrix
from coaria.robots.wheel_loader import MODELS, WheelLoaderSpec
from coaria.robots.wheel_suspension import SUFFIX as SUSP_SUFFIX
from coaria.robots.wheel_suspension import spring as susp_spring
from coaria.terrain.grain_cohesion import cohesion_wrench, equivalent_radius
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketGeometry,
    BucketPose,
    HeightfieldTerrain,
    StepReport,
)
from coaria.terrain.vessel import RIM_SPILL_RADIUS, VesselLoad

from .wl_visuals import CAMERA_PRESETS, WLVisuals, camera_fov, camera_poses

__all__ = ["CAMERA_PRESETS", "GenesisWLConfig", "GenesisWheelLoaderBackend", "GroundTruth"]

CONTROL_MODES = ("action", "machine", "joint")  # "joint": joint-level commands
MOTIONS = MOTION_MODELS  # ("kinematic", "dynamic")
WHEEL_HOLD_KV = 1e6  # N m s/rad, machine mode: brake hold at standstill (implicit in Genesis)
WHEEL_HOLD_OMEGA = 0.2  # rad/s below which a wheel the brake can stop is held
# action mode: stiff position PD of articulation, boom, bucket; wheel velocity gain
ACTION_ARM_KP = (2e6, 2e7, 5e6)
ACTION_ARM_KV = (2e5, 2e6, 5e5)
ACTION_WHEEL_KV = 4e4
ACTION_ARM_FORCE = 1e7  # N m, both directions (no actuator limit in practice)


@render_fields()  # renderer + render_quality, old presets photo / raytrace
@renamed_fields(**GRAIN_POOL_FIELDS,  # old rock_* names
                dynamics=("motion", LEGACY_MOTION))  # old dynamics="physical" (S4)
@dataclass
class GenesisWLConfig:
    model: str = "cad_wl"
    material: str = "soil"
    physics_hz: int = 100
    substeps: int = 2
    terrain_hz: int = 20
    device: str = "cpu"  # "cpu" or "gpu" (single env: cpu measured faster, see docs/rtf_matrix.md §4.7)
    # terrain: pile in front of the machine (provisional scenario, not site data)
    terrain_origin: tuple[float, float] = (-4.0, -10.0)
    terrain_size: tuple[float, float] = (24.0, 20.0)
    cell: float = 0.1
    pile_center: tuple[float, float] = (13.0, 0.0)
    pile_radius: float = 4.5
    pile_height: float = 2.2
    pile_top_radius: float = 0.8
    pile_length: float = 3.0
    wheel_support: bool = True
    # rigid grain pool (T1): None = 60 when the material has a GrainSpec
    # and no particle patch is configured, else 0; 0 = T0 only (opt-out); N = N grains.
    # Resolved to an int in GenesisWheelLoaderBackend.__init__ (cfg.grain_pool afterwards).
    grain_pool: int | None = None
    # draw only the active rocks in camera images (parked rocks still cost the rasterizer
    # ~5 ms/frame off screen; docs/realtime_performance.md section 11.3). Display only.
    hide_parked_grains: bool = True
    # measurement only: read the rigid-solver contact count after every physics step
    # (max per control step in ground_truth().contacts); adds a small readback
    log_contacts: bool = False
    # scale of the material's grain cohesion and viscous damping (GrainSpec.cohesion /
    # viscous_damping, terrain/grain_cohesion.py): 1 = as defined, 0 = dry grains (A/B runs)
    grain_cohesion: float = 1.0
    grain_spawn_rate: float = 60.0  # grains/s max from cutting
    grain_cut_fraction: float = 0.5  # max fraction of cut volume converted to rocks
    # rigid rocks inside the bucket: a rock that has stayed inside the bucket profile for
    # grain_settle_time [s] merges into the payload (drawn by the display rocks from then on);
    # cut_sink spawns no new rock while grain_bucket_max rigid rocks are inside the bucket.
    # Without these ~45 rigid rocks stayed in the bucket until the pool ran short
    # (cad_wl, coarse_rock; 2026-12-07)
    grain_settle_time: float = 0.8
    grain_bucket_max: int = 12
    # rendering
    cameras: tuple[str, ...] = ()  # subset of CAMERA_PRESETS
    # opt-in depth image of these cameras (subset of `cameras`; rasterizer, no
    # supersampling), handed over by drain_frames() right after the colour frame (same stamp)
    depth_cameras: tuple[str, ...] = ()
    camera_res: tuple[int, int] = (640, 360)
    camera_hz: int = 20
    # "sync": render inside the physics step. "async": render in a worker process; frames
    # arrive one render later and carry their acquisition stamp (wl_render_worker).
    # "deferred": draw inside the physics step, read the images back at the next camera tick
    # (deferred_readback); frames arrive one render later with their acquisition stamp
    render_mode: str = "sync"
    # async only: True = wait for the previous frame at each camera tick (lockstep / recording,
    # no frame lost); False = skip the camera tick while the worker is busy (realtime)
    render_wait: bool = True
    scenery: bool = True
    scenery_field: str = "pit"  # background field: "pit" (open-pit mine type) | "river" (former river)
    plant: str = "field"  # plant beside the floor: "field" (the field's own) | "cad" (assets/models)
    shadow: bool = True  # Genesis shadow pass (offscreen: per camera render)
    # rendering method and look (coaria.rendering.quality): renderer "rasterizer" |
    # "raytracer"; render_quality "fast" | "balanced" | "camera" (the raytracer: "camera" only;
    # old "photo" / "raytrace" are deprecated aliases). render_randomize: sample the camera image
    # post-processing per camera (seeded, domain variety)
    renderer: str = "rasterizer"
    render_quality: str = "fast"
    render_randomize: bool = False
    render_overrides: str = ""  # e.g. "supersample=1,sky_haze=0" (rendering.quality)
    show_viewer: bool = False
    # pacing of the interactive viewer (Genesis ViewerOptions.realtime_factor): 1.0 = Genesis
    # holds scene.step() to real time (scripts/run_dig.py); None = no pacing inside the step
    # (the ROS bridge paces the physics itself, docs/ros2.md §19)
    viewer_realtime_factor: float | None = 1.0
    camera_fixed: dict = field(default_factory=dict)  # name -> (pos, lookat), fixed views
    # "ego" camera mount override (CameraMount or its dict form; None = the model's default
    # in coaria.robots.camera_mounts, parent "base" = rear frame)
    ego_mount: object = None
    # optional dump truck to load (scenario; pose x, y, yaw in the world)
    truck: DumpTruckSpec | None = None
    truck_pose: tuple[float, float, float] = (3.0, -8.5, 0.0)
    # bed walls (tailgate, front guard, side boards) as static colliders besides the chassis
    # and cab boxes (docs/contacts.md): the physical loader's
    # bucket meets them, the grains stay inside the bed. False: the earlier chassis + cab only
    truck_walls: bool = True
    # actuator limits (provisional, NOT machine data)
    max_speed: float = 3.0  # m/s
    tractive_force: float = 200e3  # N total at the wheels (wheel torque = F/4 * r), provisional
    boom_rate: float = 0.35  # rad/s
    bucket_rate: float = 0.8  # rad/s
    steer_rate: float = 0.5  # rad/s
    max_terrain_force: float = 250e3  # N clamp
    # "action": 4-value Action targets (above limits). "machine": MachineCommand through the
    # drive model; drive_params None = provisional defaults with the URDF mass
    control_mode: str = "action"
    drive_params: WheelLoaderDriveParams | None = None
    # "dynamic" = Genesis rigid-body machine (wheels on the ground, joint PD, terrain
    # wrench on the bucket); "kinematic" = pose set directly from the same Action
    # (genesis_fleet.KinematicLoader), terrain reaction computed but not fed back. Kinematic:
    # control_mode "action" only, no particle patch, no wheel support boxes (no wheel contact).
    motion: str = "dynamic"  # was dynamics="physical"
    out_dir: str = "outputs"
    seed: int = 0
    # EXPERIMENTAL entity versions (docs/granular_entities.md). Opt-in; T0 stays the
    # default. granular: material of a local patch simulated by a Genesis particle solver
    # ("t0" = none, "mpm" = MPM.Sand, "pbd" = PBD.Liquid; mpm needs device "gpu").
    # granular_scene: "" = the standard pile, "small_pile" = a pile that fits the particle
    # budget (also usable with t0 for baselines), "face" = the standard pile with the
    # patch at its dig face (seam with T0 unmeasured). granular_region: (x0, y0, x1, y1) or None
    # (from the scene). The particle budget is preallocated at build; a region holding more
    # material than the budget is an error at start-up (no silent truncation).
    # particle_budget 0: 32768 particles of 0.05 m scaled to the same volume at granular_psize
    # (512 at 0.2); granular_grid_density 0: 0.5 / psize (10 at 0.05, 2.5 at 0.2). psize: on the
    # 0.1 m cell, 0.1 / m or a multiple of 0.1 (0.2, 0.3 coarse; the bucket must be >= 3 wide).
    # With granular "mpm" and a coarse psize (> cell) the substeps are raised to the MPM
    # stability bound of the grid (`mpm_substeps`; 2 at 100 Hz, grid density 2.5); psize <= cell
    # keeps `substeps` as given.
    granular: str = "t0"
    granular_scene: str = ""
    granular_region: tuple[float, float, float, float] | None = None
    particle_budget: int = 0
    granular_psize: float = 0.05
    granular_grid_density: float = 0.0
    granular_vis: str = "particle"  # sync cameras: "particle" (spheres) | "levelset"
    granular_z_hi: float = 2.6  # particle domain ceiling (m); the patch is released below it
    # granular_scheme (hybrid): "region" = the whole region becomes particles
    # when the edge enters it and goes back to T0 at once when it leaves; "cut" = T0 keeps the
    # in-situ material, only what the bucket cuts becomes particles (spawned where it was cut),
    # particles that reach the T0 surface go back into the column under them one by one, and the
    # bucket's particles become the T0 payload when the edge leaves the region.
    granular_scheme: str = "region"
    # "cut" scheme: where the cut material appears as particles. "bucket" = on a lattice inside
    # the bucket, filled from the back wall (bucket_fill_lattice; the cut location is used only
    # when that lattice is full); "cut" = where it was cut (the slab in the T0 columns).
    granular_spawn: str = "bucket"
    # LiDAR: mount names of coaria.robots.lidar_mounts (e.g. ("roof",)),
    # scan rate (divides physics_hz), pattern preset (coaria.rendering.lidar_model.PRESETS);
    # lidar_wait True = lockstep (scanned inline on the physics thread: none lost, the cloud is
    # handed over in its own tick), False = realtime (skip a LiDAR tick while the scan worker
    # is busy, counted in lidar_skipped)
    lidars: tuple[str, ...] = ()
    lidar_hz: int = 10
    lidar_pattern: str = "generic16"
    lidar_wait: bool = False
    # point fields (provisional): "xyzi" (default, (M, 4)) | "xyzirt"
    # ((M, 6) + ring, time; encoding "xyzirt_f32")
    lidar_fields: str = "xyzi"
    # bodies the LiDAR sees besides the terrain (opt-in): "off" (default:
    # terrain only) | "scene" (the truck's display mesh and its bed load; the active rigid
    # grains as spheres) | "all" (scene + the machine's own links as the visual triangle meshes
    # the renderer draws, cylinders and rods included)
    lidar_objects: str = "off"


GRANULAR_KINDS = ("t0", "mpm", "pbd")
GRANULAR_SCENES = ("", "small_pile", "face")
GRANULAR_SCHEMES = ("region", "cut")
# small pile scene (wl edge-relative, provisional scenario): ridge that fits the default budget
SMALL_PILE = {"ahead": 2.6, "radius": 1.5, "height": 0.8, "top_radius": 0.3, "length": 0.6}


def apply_granular_profile(cfg: GenesisWLConfig, profile, name: str = "wheel_loader"
                           ) -> GenesisWLConfig:
    """cfg with the wheel loader's entry of a `GranularProfile` applied (pure function).

    tool t0 -> granular "t0"; region / cut -> granular = profile.solver with that scheme (and
    spawn); psize / grid_density / budget from the profile. The scene's dump truck (if any)
    keeps its heightfield bed: its entry must be bed "t0" (this backend does not dump)."""
    from coaria.terrain.granular_profile import GranularProfile
    if not isinstance(profile, GranularProfile):
        raise TypeError("profile must be a GranularProfile")
    m = profile.for_machine(name, "wheel_loader")
    if cfg.truck is not None and profile.for_machine("dump_truck", "dump_truck").bed != "t0":
        raise ValueError("the wheel-loader scene's truck has a heightfield bed only (bed: t0)")
    if m.tool == "t0":
        return replace(cfg, granular="t0")
    kw = {"granular": profile.solver, "granular_scheme": m.tool, "granular_spawn": m.spawn,
          "granular_psize": profile.psize, "granular_grid_density": profile.grid_density}
    if profile.budget:
        kw["particle_budget"] = profile.budget
    return replace(cfg, **kw)


def granular_scene_config(cfg: GenesisWLConfig, spec: WheelLoaderSpec) -> GenesisWLConfig:
    """cfg with the pile / region of its granular scene filled in (pure function, no Genesis).

    small_pile: the pile becomes a small ridge `SMALL_PILE["ahead"]` m ahead of the cutting edge at
    the dig pose; region = pile footprint + 0.3 m. face: region on the approach line at the
    standard pile toe, as deep as the budget allows (shrunk in 0.1 m steps)."""
    from coaria.backends.genesis_granular import resolve_budget
    from coaria.terrain.granular import GranularPatchSpec
    scene = cfg.granular_scene or ("small_pile" if cfg.granular != "t0" else "")
    if scene not in GRANULAR_SCENES:
        raise ValueError(f"granular_scene must be one of {GRANULAR_SCENES}")
    c = replace(cfg, granular_scene=scene)
    if scene == "small_pile":
        sp = SMALL_PILE
        cx = spec.edge_x0 + sp["ahead"]
        c = replace(c, pile_center=(cx, 0.0), pile_radius=sp["radius"], pile_height=sp["height"],
                    pile_top_radius=sp["top_radius"], pile_length=sp["length"])
        if c.granular_region is None:
            m = 0.3
            hy = sp["radius"] + sp["length"] / 2 + m
            c = replace(c, granular_region=(cx - sp["radius"] - m, -hy, cx + sp["radius"] + m, hy))
    elif scene == "face" and c.granular_region is None and c.granular != "t0":
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin)
        t.add_pile(c.pile_center, c.pile_radius, c.pile_height, c.pile_top_radius, c.pile_length)
        toe = c.pile_center[0] - c.pile_radius
        hy = spec.bucket.width / 2 + 0.6
        depth = 4.0
        budget = resolve_budget(c.granular_psize, c.particle_budget)
        while depth > 0.3 and c.granular_scheme == "region":  # "cut": budget = live particles
            reg = (toe - 0.3, -hy, toe + depth, hy)
            if GranularPatchSpec("mpm", reg, psize=c.granular_psize,
                                 budget=budget).required(t) <= budget:
                break
            depth -= 0.1
        c = replace(c, granular_region=(toe - 0.3, -hy, toe + depth, hy))
    return c


@dataclass
class GroundTruth:
    """Privileged simulator state; never put into the policy Observation."""
    payload_mass: float = 0.0
    payload_volume: float = 0.0
    rocks_in_bucket_volume: float = 0.0
    dynamic_volume: float = 0.0
    ground_volume: float = 0.0
    total_volume: float = 0.0
    capacity: float = 0.0
    last: StepReport = field(default_factory=StepReport)
    base_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))
    base_yaw: float = 0.0
    edge_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))
    wheel_support_h: np.ndarray = field(default_factory=lambda: np.zeros(4))
    active_rocks: int = 0
    contacts: int = -1  # max rigid contacts over the last step() call (-1: not logged)
    terrain_revision: int = 0
    truck_volume: float = 0.0  # m3 bulk in the truck bed
    truck_mass: float = 0.0
    truck_side_spill: float = 0.0  # m3 dumped next to the truck (missed the bed), cumulative
    # m3 that fell over the bed walls (border cells above wall top + repose slope), cumulative;
    # put on the terrain outside the wall, so it is in total_volume via the terrain
    truck_rim_overflow: float = 0.0

    # experimental particle patch; volumes are T0 bulk m3 (count * psize^3)
    patch_state: str = "none"  # "none" (t0) | "idle" | "active"
    particle_volume: float = 0.0  # held by active particles (== dynamic_volume, no rocks)
    particles_active: int = 0
    particles_in_bucket_volume: float = 0.0  # at the last terrain-rate read
    particles_lost: int = 0  # non-finite now + handed to outside_volume so far
    activation_ms: float = 0.0  # last activation wall time


def _quat_to_R(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)  # Genesis quaternion order: wxyz
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _R_to_quat(R: np.ndarray) -> np.ndarray:
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    return np.asarray(q)


def _np(t) -> np.ndarray:
    return t.detach().cpu().numpy() if hasattr(t, "detach") else np.asarray(t)


def lidar_truck_mesh(spec, T: np.ndarray):
    """The parked truck as the LiDAR sees it: the triangles the renderer draws (`scene_assets.truck_mesh`): the cad_truck URDF
    visual meshes per link ("truck:<link>", bed down, the hoist cylinder by the display
    linkage, as `cad_models.merged_mesh`). Static: built once, at world pose `T`."""
    from coaria.rendering.lidar_mesh import LinkMeshes
    from coaria.rendering.lidar_objects import LidarObjects
    from coaria.robots.cad_models import LinkageSolver, cad_model, display_q, urdf_text
    from coaria.robots.dump_truck import TRUCKS
    from coaria.robots.kinematics import URDFKinematics
    if spec.name not in TRUCKS:
        raise ValueError(f"no LiDAR mesh for truck {spec.name!r} (cad_truck or a dump-truck "
                         "machine package)")
    m = cad_model(spec.name)
    text = urdf_text(m)
    kin = URDFKinematics(text)
    q = display_q(m, kin, text, {}, LinkageSolver(m, kin) if m.linkages else None)
    g = LinkMeshes(text, prefix="truck:").world(q, T)
    return LidarObjects(meshes=(g,))


def pool_spheres(pool):
    """LiDAR objects of a GrainPool: its active grains as spheres of the
    volume-equivalent radius at their link positions (one read of the active positions)."""
    from coaria.rendering.lidar_objects import LidarObjects, spheres
    idx = np.flatnonzero(pool.active)
    if len(idx) == 0:
        return LidarObjects()
    pos = _np(pool.be.scene.sim.rigid_solver.get_links_pos(pool.links[idx]))
    return spheres(pos.reshape(-1, 3), np.asarray(pool.r_eq)[idx], names=("rock",) * len(idx))


def grain_settle_mask(in_bucket: np.ndarray, rel_v: np.ndarray, age: np.ndarray,
                     t_in: np.ndarray, n_free: int, settle_time: float) -> np.ndarray:
    """Which rigid rocks merge into the bucket payload (GrainPool.update).

    A rock that has stayed inside the bucket for ``settle_time`` merges whatever its motion
    (rocks in a moving, crowding bucket keep tumbling against each other and rarely calm
    down). The earlier rule stays as an extra path: calm relative to the bucket and old
    (> 4 s) or the pool nearly empty (< 10 free).
    """
    calm = (rel_v < 0.5) & ((age > 4.0) | (n_free < 10)) & (age > 1.0)
    return in_bucket & (calm | (t_in >= settle_time))


def _inside_profile(pb: np.ndarray, geom: BucketGeometry, margin: float = 0.0) -> np.ndarray:
    """Points (N,3) in bucket frame inside the extruded profile."""
    prof = np.asarray(geom.profile_xz)
    ok = np.abs(pb[:, 1]) <= geom.width / 2 - margin
    for k in range(len(prof)):
        a, b = prof[k], prof[(k + 1) % len(prof)]
        nx_, nz_ = -(b[1] - a[1]), b[0] - a[0]
        ok &= (pb[:, 0] - a[0]) * nx_ + (pb[:, 2] - a[1]) * nz_ >= -margin * np.hypot(nx_, nz_)
    return ok


def _disable_marker_xray() -> None:
    """Display workaround (verified on genesis-world 1.5.0): debug cameras draw debug meshes that
    are hidden behind real geometry as translucent "x-ray" ghosts, which made the terrain appear
    on top of the vehicle. Terrain/payload/scenery are debug meshes here, so the ghost pass is
    disabled. Rendering only; physics unaffected."""
    try:
        from genesis.ext.pyrender import renderer as _r
        _r.Renderer._marker_xray_pass = lambda *a, **k: None
    except (ImportError, AttributeError):  # other Genesis versions: keep default behaviour
        pass


class EntityVisibility:
    """Show / hide rigid entities in the rasterizer camera images (display only, physics unchanged).

    Genesis 1.5.0 has no public API for this. It relies on internals checked against 1.5.0:
    the visual geoms of the rigid solver are drawn as one StaticMeshBatch with one pyrender node
    per visual geom, in visual-geom order. With the rasterizer set up by `render_setup`
    (`prim_cull` installed) a hidden geom keeps its place in the renderer's table with a draw
    count of zero; otherwise pyrender skips a mesh whose `is_visible` is False once the scene's
    mesh list is rebuilt (`_meshes_updated`). If the internals are not found, `apply` returns
    False and everything stays drawn.
    """

    def __init__(self, scene, entities) -> None:
        self.scene = scene
        self.vgeoms = [[g.idx for g in e.vgeoms] for e in entities]
        self.shown: np.ndarray | None = None  # last applied mask, None = all drawn (Genesis default)
        self.disabled = False

    def _nodes(self):
        solver = self.scene.sim.rigid_solver
        n = len(solver.vgeoms)
        for shape, sn in self.scene.visualizer.context._shapes_nodes.items():
            if (type(shape).__name__ == "StaticMeshBatch" and solver in shape.invalidated_by
                    and len(sn.nodes) == n and any(x is not None for x in sn.nodes)):
                return sn.nodes
        return None

    def apply(self, mask) -> bool:
        mask = np.asarray(mask, bool)
        if self.disabled:
            return False
        if self.shown is not None and np.array_equal(mask, self.shown):
            return True
        try:
            nodes = self._nodes()
            if nodes is None:  # nodes are made at the first render
                return False
            ctx = self.scene.visualizer.context
            from coaria.backends import prim_cull
            if prim_cull.installed():
                # draw count zero for the hidden rocks: no rebuild of the renderer's table
                prim_cull.set_hidden(ctx.jit, [
                    prim for i, show in enumerate(mask) if not show for g in self.vgeoms[i]
                    if nodes[g] is not None for prim in nodes[g].mesh.primitives])
            else:
                for i, show in enumerate(mask):
                    if self.shown is None or show != self.shown[i]:
                        for g in self.vgeoms[i]:
                            if nodes[g] is not None:
                                nodes[g].mesh.is_visible = bool(show)
                ctx._scene._meshes_updated = True  # rebuild the drawn mesh list
                ctx._scene.bump_revision()
        except (AttributeError, IndexError, TypeError):  # other Genesis versions
            self.disabled = True
            return False
        self.shown = mask.copy()
        return True


def _write_atomic(path: Path, text: str) -> None:
    """Write `text` to `path` unless it already holds it; via a temporary file and rename, so
    concurrent readers see either the old or the new file, never a partial one."""
    if path.exists() and path.read_text(encoding="utf-8") == text:
        return
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def opening_inward(geom: BucketGeometry) -> tuple[np.ndarray, float]:
    """Unit normal (x, z) of a bucket opening (edge -> lip chord) pointing into the bucket (to
    the mean of the profile vertices), and the bucket depth along it (farthest vertex)."""
    p = np.asarray(geom.profile_xz, float)
    e, lip = np.asarray(geom.edge_xz, float), np.asarray(geom.lip_xz, float)
    d = lip - e
    n = np.array([d[1], -d[0]]) / max(float(np.hypot(*d)), 1e-9)
    mid = (e + lip) / 2
    if np.dot(p.mean(0) - mid, n) < 0:
        n = -n
    return n, float(np.max((p - mid) @ n))


GRAIN_SHAPES_IN_POOL = 6  # distinct meshes per pool (grain i uses shape i % 6)
DEFAULT_GRAIN_POOL = 60  # pool size when GenesisWLConfig.grain_pool is None


def grain_pool_draws(grain, n: int, seed: int) -> tuple[np.ndarray, np.ndarray]:
    """Radii and colour shades of a pool of `n` grains (GrainPool), without a scene.

    The draws are those of the earlier coarse-rock pool: rng(seed + 11), radius first,
    then the shade, so coarse_rock keeps the same rocks bit for bit."""
    rng = np.random.default_rng(seed + 11)
    d0, d1 = grain.diameter
    radius = rng.uniform(d0 / 2, d1 / 2, n)
    shade = rng.uniform(0.75, 1.1, n)
    return radius, shade


def grain_unit_solids(shape: str, n_shapes: int = GRAIN_SHAPES_IN_POOL) -> np.ndarray:
    """Solid (hull) volume of each pool mesh at unit radius (needs trimesh, not Genesis)."""
    from coaria.backends.scene_assets import grain_mesh
    return np.array([float(grain_mesh(shape, 100 + k).volume) for k in range(n_shapes)])


def resolve_grain_pool(cfg: GenesisWLConfig, material) -> int:
    """Pool size of the rigid grain layer: None = DEFAULT_GRAIN_POOL when the material
    has a GrainSpec and no particle patch is configured, else 0; 0 = T0 only; N = N grains."""
    return resolve_pool_size(cfg.grain_pool, material, cfg.granular != "t0")


_WS_NB: dict = {}
_WS_S_DEFAULT = np.linspace(-0.9, 0.9, 9)
_WS_S_DEFAULT.flags.writeable = False


def wheel_support_kernel_name() -> str:
    """"numba" or "numpy": the kernel `wheel_support_poses` uses for a `HeightfieldTerrain`.

    numba (njit, cache=True; numba==0.68.1 in the `sim` extra, imported lazily, only here) when
    it can be imported, else NumPy. `COARIA_WHEEL_SUPPORT_KERNEL=numpy` forces NumPy. Other
    terrains (another `heights_at`) always take the NumPy path."""
    if os.environ.get("COARIA_WHEEL_SUPPORT_KERNEL", "").lower() == "numpy":
        return "numpy"
    return "numba" if _wheel_support_nb() is not None else "numpy"


def _wheel_support_nb():
    if "k" in _WS_NB:
        return _WS_NB["k"]
    try:
        from numba import njit
    except ImportError:  # optional: NumPy path
        _WS_NB["k"] = None
        return None

    # error_model="numpy": a zero division gives inf / nan as in NumPy (one sample along s ->
    # slope nan), not ZeroDivisionError; the maxima below propagate NaN like ndarray.max
    from coaria.numba_cache import cache_ok
    cache = cache_ok(wheel_support_kernel_name, __name__)  # False: no writable cache dir

    @njit(cache=cache, nogil=True, error_model="numpy")
    def kernel(height, x0, y0, cell, base_mean, pos, quat, s_, lat,
               active, a_out, center, q_out):  # pragma: no cover - compiled
        n = pos.shape[0]
        m = s_.shape[0]
        nl = lat.shape[0]
        nx, ny = height.shape
        smean = s_.sum() / m
        sm = np.empty(m)
        smm = 0.0
        for k in range(m):
            sm[k] = s_[k] - smean
            smm += sm[k] * sm[k]
        hs = np.empty(m)
        for w in range(n):
            # axle (link z) x / y in the quaternion's dtype, as NumPy (2 t == t + t exactly)
            qw, qx, qy, qz = quat[w, 0], quat[w, 1], quat[w, 2], quat[w, 3]
            t0 = qx * qz + qy * qw
            t1 = qy * qz - qx * qw
            f0 = float(t1 + t1)
            f1 = -float(t0 + t0)
            nrm = max(np.sqrt(f0 * f0 + f1 * f1 + 0.0), 1e-9)
            f0 /= nrm
            f1 /= nrm
            l0, l1 = -f1, f0
            p0, p1 = float(pos[w, 0]), float(pos[w, 1])
            hmax = -np.inf
            for k in range(m):
                bx = p0 + s_[k] * f0
                by = p1 + s_[k] * f1
                hk = -np.inf
                for j in range(nl):
                    # range check on the floats before int(): NaN / inf / huge -> outside the
                    # grid (base), no undefined float->int conversion (NumPy: INT_MIN -> base)
                    fi = np.floor((bx + lat[j] * l0 - x0) / cell)
                    fj = np.floor((by + lat[j] * l1 - y0) / cell)
                    if 0.0 <= fi < nx and 0.0 <= fj < ny:
                        h = height[int(fi), int(fj)]
                    else:
                        h = base_mean
                    if h > hk or h != h:  # noqa: PLR0124 - NaN-propagating max (sticks once NaN)
                        hk = h
                hs[k] = hk
                if hk > hmax or hk != hk:  # noqa: PLR0124
                    hmax = hk
            hm = hs.sum() / m
            num = 0.0
            for k in range(m):
                num += (hs[k] - hm) * sm[k]
            slope = num / smm
            r = -np.inf
            for k in range(m):
                d = hs[k] - (hm + slope * sm[k])
                if d > r or d != d:  # noqa: PLR0124
                    r = d
            a = hm + r
            a_out[w] = a
            act = hmax > base_mean + 0.03
            active[w] = act
            if not act:
                continue  # centre: the parking spot (set by the caller); q stays (1, 0, 0, 0)
            th = np.arctan(min(max(slope, -0.9), 0.9))
            yaw = np.arctan2(f1, f0)
            cy, sy, ct, st = np.cos(yaw), np.sin(yaw), np.cos(th), np.sin(th)
            center[w, 0] = p0 - 0.5 * (-cy * st)
            center[w, 1] = p1 - 0.5 * (-sy * st)
            center[w, 2] = a - 0.5 * ct
            hy, ht = yaw / 2, -th / 2
            q_out[w, 0] = np.cos(hy) * np.cos(ht)
            q_out[w, 1] = -np.sin(hy) * np.sin(ht)
            q_out[w, 2] = np.cos(hy) * np.sin(ht)
            q_out[w, 3] = np.sin(hy) * np.cos(ht)

    _WS_NB["k"] = kernel
    return kernel


def warm_up_wheel_support(dtype=np.float32) -> None:
    """Compile / load the wheel-support kernel for wheel poses of `dtype` (the solver's) now, so
    the first physics tick does not pay for it (a no-op with the NumPy path)."""
    if wheel_support_kernel_name() == "numba":
        t = HeightfieldTerrain(1.0, 1.0, 0.5)
        wheel_support_poses(t, np.zeros((1, 3), dtype), np.array([[1.0, 0, 0, 0]], dtype))


def wheel_support_poses(t: HeightfieldTerrain, pos: np.ndarray, quat: np.ndarray,
                        s_: np.ndarray | None = None, lat=(-0.25, 0.0, 0.25),
                        park=lambda k: (-120.0 - 3 * k, 30.0, -2.0), kernel: str | None = None):
    """Wheel support boxes: for wheels at `pos` with link quaternions `quat` (wxyz,
    wheel axle = link z axis), the heightfield line under each wheel (samples `s_` along the
    travel direction, `lat` across), raised to its highest column. Returns (active, top height,
    box centre, box quaternion) of boxes 1 m thick whose top face is that line; inactive wheels
    (ground within 3 cm of the base) get their parking spot `park(k)`.

    `kernel`: "numba" / "numpy" / None (`wheel_support_kernel_name()`). The numba kernel is used
    only for a `HeightfieldTerrain` whose `heights_at` is not overridden; same `active` and
    sampled heights, the floats agree to rounding (tests/test_numba_wheel_support.py)."""
    n = len(pos)
    if s_ is None:
        s_ = _WS_S_DEFAULT
    kern = wheel_support_kernel_name() if kernel is None else kernel
    if kern == "numba" and type(t).heights_at is HeightfieldTerrain.heights_at:
        nb = _wheel_support_nb()
        if nb is None:
            raise RuntimeError("numba kernel requested but numba cannot be imported")
        if len(s_) == 0 or len(lat) == 0:  # as the NumPy path (max of an empty sample set)
            raise ValueError("wheel_support_poses: s_ and lat must not be empty")
        active = np.empty(n, dtype=np.bool_)
        a = np.empty(n)
        center = np.empty((n, 3))
        q = np.zeros((n, 4))
        q[:, 0] = 1.0
        nb(t.height, t.x0, t.y0, t.cell, t.base_mean, np.ascontiguousarray(pos),
           np.ascontiguousarray(quat), np.asarray(s_, dtype=np.float64),
           np.asarray(lat, dtype=np.float64), active, a, center, q)
        for k in np.flatnonzero(~active):
            center[k] = park(int(k))
        return active, a, center, q
    # wheel axle = link z axis; forward = axle x up
    w, x, y, z = quat.T
    axle = np.stack([2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)], 1)
    fwd = np.stack([axle[:, 1], -axle[:, 0], np.zeros(n)], 1)
    fwd /= np.maximum(np.linalg.norm(fwd, axis=1, keepdims=True), 1e-9)
    lat_ = np.stack([-fwd[:, 1], fwd[:, 0]], 1)
    X = pos[:, None, None, 0] + s_[None, :, None] * fwd[:, None, None, 0] \
        + np.array(lat)[None, None, :] * lat_[:, None, None, 0]
    Y = pos[:, None, None, 1] + s_[None, :, None] * fwd[:, None, None, 1] \
        + np.array(lat)[None, None, :] * lat_[:, None, None, 1]
    hs = t.heights_at(X, Y).max(axis=2)  # (n, len(s_))
    # least-squares line along s, raised to cover the highest column
    sm = s_ - s_.mean()
    slope = (hs - hs.mean(1, keepdims=True)) @ sm / (sm @ sm)
    a = hs.mean(1) + np.max(hs - (hs.mean(1, keepdims=True) + slope[:, None] * sm), axis=1)
    active = hs.max(1) > t.base_mean + 0.03
    th = np.arctan(np.clip(slope, -0.9, 0.9))
    yaw = np.arctan2(fwd[:, 1], fwd[:, 0])
    cy, sy, ct, st = np.cos(yaw), np.sin(yaw), np.cos(th), np.sin(th)
    # R = Rz(yaw) @ Ry(-th): columns ex=(cy ct, sy ct, st), ez=(-cy st, -sy st, ct)
    ez = np.stack([-cy * st, -sy * st, ct], 1)
    top = np.column_stack([pos[:, 0], pos[:, 1], a])
    center = top - 0.5 * ez
    parked = np.array([park(k) for k in range(n)])
    center = np.where(active[:, None], center, parked)
    # quaternion of Rz(yaw) Ry(-th): q = qz(yaw) * qy(-th)
    hy, ht = yaw / 2, -th / 2
    q = np.stack([np.cos(hy) * np.cos(ht), -np.sin(hy) * np.sin(ht),
                  np.cos(hy) * np.sin(ht), np.sin(hy) * np.cos(ht)], 1)
    q = np.where(active[:, None], q, np.array([1.0, 0, 0, 0]))
    return active, a, center, q


def model_config(cfg: GenesisWLConfig) -> GenesisWLConfig:
    """cfg with a wheel-loader machine package's values ([travel] max_speed,
    [joint_speed], [dynamic] tractive_force / max_terrain_force) in the fields still at their
    defaults; an explicitly set value wins. Built-in models: cfg unchanged."""
    from coaria.machines.package import find_kind
    if find_kind(cfg.model, ("wheel_loader",)) is None:
        return cfg
    from coaria.robots.packaged import package_wl_config
    defaults = GenesisWLConfig()
    kw = {k: v for k, v in package_wl_config(cfg.model).items()
          if getattr(cfg, k) == getattr(defaults, k)}
    return replace(cfg, **kw) if kw else cfg


def joint_schema(spec: WheelLoaderSpec, cfg: GenesisWLConfig) -> MachineSchema:
    """Joint-level command schema of a wheel-loader model (provisional):
    `<model>_joints/0.1`, inputs in the order articulation, boom, bucket (URDF joint names,
    COARIA signs: left / raise / curl positive) then the wheels (`spec.wheel_joints`, forward
    roll positive). Limits: the config's steer / boom / bucket rates and max_speed /
    wheel_radius for the wheels (provisional simulation values, not machine data)."""
    w = cfg.max_speed / spec.wheel_radius
    return joint_rate_schema(
        f"{spec.name}_joints",
        ((spec.steer_joint, cfg.steer_rate), (spec.boom_joint, cfg.boom_rate),
         (spec.bucket_joint, cfg.bucket_rate)),
        tuple((n, w) for n in spec.wheel_joints))


@dataclass
class LoaderDofs:
    """Dof / link indices of a physical wheel-loader URDF entity (`bind_loader`)."""
    wheel_dofs: list
    steer_dof: int
    boom_dof: int
    bucket_dof: int
    arm_dofs: list
    bucket_link_idx: int  # global solver index
    wheel_links: list  # global solver indices
    arm_lo: np.ndarray
    arm_hi: np.ndarray
    susp_dofs: list


def bind_loader(r, spec: WheelLoaderSpec, urdf: Path) -> LoaderDofs:
    """Indices of the driven dofs of the physical wheel loader `r` and its suspension springs
    (coaria.robots.wheel_suspension; damping is in the URDF). Shared by the backend and the
    fleet's physical loader."""
    idx = lambda n: r.get_joint(n).dofs_idx_local[0]
    wheel_dofs = [idx(n) for n in spec.wheel_joints]
    steer, boom, bucket = idx(spec.steer_joint), idx(spec.boom_joint), idx(spec.bucket_joint)
    arm_dofs = [steer, boom, bucket]
    bucket_link_idx = r.get_link(spec.bucket_link).idx
    wheel_links = [r.get_joint(n).link.idx for n in spec.wheel_joints]
    lim = _np(r.get_dofs_limit(arm_dofs)[0]), _np(r.get_dofs_limit(arm_dofs)[1])
    susp_dofs = [j.dofs_idx_local[0] for j in r.joints if j.name.endswith(SUSP_SUFFIX)]
    if susp_dofs and spec.suspension is not None:
        k, _ = susp_spring(urdf.read_text(encoding="utf-8"), len(spec.wheel_joints),
                           spec.suspension)
        r.set_dofs_stiffness(np.full(len(susp_dofs), k), susp_dofs)
    return LoaderDofs(wheel_dofs, steer, boom, bucket, arm_dofs, bucket_link_idx, wheel_links,
                      lim[0], lim[1], susp_dofs)


def configure_action_actuators(r, d: LoaderDofs, wheel_torque: float,
                               arm_force=(ACTION_ARM_FORCE,) * 3) -> None:
    """Action mode: wheel velocity gain and torque range, articulation / boom / bucket force
    range `arm_force` (N m). The arm PD gains are set by the caller (ACTION_ARM_KP / KV)."""
    n = len(d.wheel_dofs)
    r.set_dofs_kv(np.full(n, ACTION_WHEEL_KV), d.wheel_dofs)
    r.set_dofs_force_range(np.full(n, -wheel_torque), np.full(n, wheel_torque), d.wheel_dofs)
    f = np.asarray(arm_force, float)
    r.set_dofs_force_range(-f, f, d.arm_dofs)


def apply_action_targets(r, a: Action | None, dt: float, lim, d: LoaderDofs,
                         targets: np.ndarray, wheel_target: float,
                         wheel_radius: float) -> tuple[float, np.ndarray]:
    """Action mode, one physics tick: articulation / boom / bucket position targets (`targets`,
    updated in place; rate- and joint-limited, at most 0.1 rad ahead of the boom / bucket) and
    the wheel-speed target ramp (1.5 m/s^2). `lim`: max_speed, steer_rate, boom_rate,
    bucket_rate (GenesisWLConfig or the fleet's loader config). No Action: stop the wheels,
    hold the implement (Mock timeout behaviour). Returns the new wheel
    target and the logged targets."""
    q = _np(r.get_dofs_position())
    if a is None:
        v_cmd, steer_cmd, boom_rate, bucket_rate = 0.0, targets[0], 0.0, 0.0
    else:
        v_cmd = float(np.clip(a.target_vehicle_velocity, -lim.max_speed, lim.max_speed))
        # COARIA angle limit; the URDF stop (arm_lo/arm_hi below) still applies if narrower
        steer_cmd = float(np.clip(a.target_articulation_angle,
                                  -ARTICULATION_LIMIT_RAD, ARTICULATION_LIMIT_RAD))
        boom_rate = float(np.clip(a.target_boom_velocity, -lim.boom_rate, lim.boom_rate))
        bucket_rate = float(np.clip(a.target_bucket_velocity, -lim.bucket_rate,
                                    lim.bucket_rate))
    tg = targets
    tg[0] += float(np.clip(steer_cmd - tg[0], -lim.steer_rate * dt, lim.steer_rate * dt))
    tg[1] += boom_rate * dt
    tg[2] += bucket_rate * dt
    tg[:] = np.clip(tg, d.arm_lo, d.arm_hi)
    # anti wind-up: target never runs more than 0.1 rad ahead of the joint
    actual = q[d.arm_dofs]
    tg[1:] = np.clip(tg[1:], actual[1:] - 0.1, actual[1:] + 0.1)
    r.control_dofs_position(tg.copy(), d.arm_dofs)
    # longitudinal: first-order ramp of wheel speed target (no slip / driveline model)
    acc = 1.5 * dt
    wheel_target += float(np.clip(v_cmd - wheel_target, -acc, acc))
    r.control_dofs_velocity(np.full(len(d.wheel_dofs), wheel_target / wheel_radius),
                            d.wheel_dofs)
    return wheel_target, np.array([wheel_target, tg[0], tg[1], tg[2]])


def resolve_pool_size(n: int | None, material, particles: bool,
                      rocky_with_particles_ok: bool = True) -> int:
    """`resolve_grain_pool` for any host (genesis_wl, genesis_fleet): `n` the configured pool size
    (None = auto), `particles` whether a particle layer is configured. genesis_wl rejects a
    coarse_rock material with particles elsewhere (`_init_granular`, `rocky_with_particles_ok`);
    the fleet passes False (no pool together with particles, whatever the material)."""
    if n is None:
        return DEFAULT_GRAIN_POOL if material.grain is not None and not particles else 0
    n = int(n)
    if n < 0:
        raise ValueError("grain_pool must be >= 0 (None = material default)")
    if n and material.grain is None:
        raise ValueError(f"material {material.name!r} has no GrainSpec: grain_pool must be 0 or "
                         "None (docs/extending/materials.md)")
    if n and particles and (material.display_stone_diameter is None or not rocky_with_particles_ok):
        raise ValueError("a rigid grain pool cannot be combined with a particle patch: "
                         "set grain_pool=0 or None")
    return n


def new_pool_stats() -> dict[str, int]:
    """GrainPool.stats counters: spawned grains and where they went (to_ground: deposited on the
    terrain, incl. the lost ones; to_vessel: truck bed; to_payload: settled in the bucket)."""
    return {"spawned": 0, "to_ground": 0, "to_payload": 0, "to_vessel": 0,
            "lost_fell": 0, "lost_age": 0}


def dynamic_layer(cfg: GenesisWLConfig) -> str:
    """Name of the dynamic layer of a resolved config: "rigid_pool", "t0" or the particle kind."""
    if cfg.granular != "t0":
        return cfg.granular
    return "rigid_pool" if cfg.grain_pool else "t0"


class GrainPool:
    """Bounded pool of rigid grains (T1): rocks, crushed-stone grains or soil
    clods after the material's `GrainSpec`. Parked grains wait far outside the site, out of view.
    References: docs/references.md [1] [2] [6] (AGX Terrain dynamic mass, OperaSim-PhysX grains;
    thresholds are COARIA's).

    Host (`backend`): `cfg` (out_dir, seed, physics_hz, grain_* parameters, hide_parked_grains,
    grain_cohesion), `material`, `scene`, `terrain` and `_tick` (GenesisWheelLoaderBackend,
    FleetSimulator, or the render worker's _RockShim for display only). `vessel_sink`: optional
    callable(world pos (3,), bulk volume) -> bool, offered before the terrain every grain that
    came to rest or landed outside the bucket (a truck bed takes the grains that came to rest
    in it).

    Several tools (genesis_fleet): every grain has an owner tool (`owner`: the
    pool's `current_owner` when it spawned; the host calls `set_owner` before each tool's
    terrain tick; always 0 in genesis_wl). The spawn-rate remainder (`_rate_acc`) and the
    in-bucket count (`in_bucket_count`) are those of the current owner (the others wait in
    `_saved`), `update_tools` tests each grain against its owner's bucket, and
    `payload_sink(owner, volume)` (None: the terrain's `payload_volume`, genesis_wl) takes the
    grains that settled in a bucket.
    `generic_opening`: place spawned grains along the inward normal of the bucket opening
    (`opening_inward`, any tool frame: a backhoe bucket opens along other axes) instead of the
    wheel-loader rule (-x / +x of the bucket frame, kept bit for bit for genesis_wl).
    `conaffinity`: contact mask of the grain geoms (None = Genesis default 0xFFFF; the fleet adds
    the bit of the MeshSet tool proxies, genesis_tool_proxy.PROXY_MASK)."""

    def __init__(self, backend: GenesisWheelLoaderBackend, n: int,
                 conaffinity: int | None = None) -> None:
        import genesis as gs

        from coaria.backends.scene_assets import grain_mesh
        self.be = backend
        mat = backend.material
        grain = mat.grain
        if grain is None:
            raise ValueError(f"material {mat.name!r} has no GrainSpec (no rigid pool)")
        self.grain = grain
        self.radius, shade = grain_pool_draws(grain, n, backend.cfg.seed)
        self.n = n
        out = Path(backend.cfg.out_dir) / "rocks"
        out.mkdir(parents=True, exist_ok=True)
        n_shapes = GRAIN_SHAPES_IN_POOL
        prefix = "rock" if grain.shape == "angular" else grain.shape
        files, unit = [], np.zeros(n_shapes)
        for k in range(n_shapes):
            p = out / f"{prefix}_{k}.obj"
            mesh = grain_mesh(grain.shape, 100 + k)
            unit[k] = float(mesh.volume)
            # parallel jobs share out_dir: write atomically and only when the content differs,
            # so no process reads a half-written mesh
            _write_atomic(p, mesh.export(file_type="obj"))
            files.append(p)
        self.park = np.stack([np.full(n, -130.0) + (np.arange(n) % 20) * 0.7,
                              -8.0 + (np.arange(n) // 20) * 0.7, self.radius + 0.02], 1)
        self.entities = []
        rho = grain.rigid_density(mat.density)
        mask = {} if conaffinity is None else {"conaffinity": int(conaffinity)}
        for i in range(n):
            col = tuple(float(c) for c in np.clip(np.asarray(mat.color) * shade[i], 0, 1))
            self.entities.append(backend.scene.add_entity(
                gs.morphs.Mesh(file=str(files[i % n_shapes]), scale=float(self.radius[i]),
                               pos=tuple(self.park[i]), convexify=True, **mask),
                material=gs.materials.Rigid(rho=rho, friction=grain.friction),
                surface=gs.surfaces.Rough(color=col)))
        # bulk volume represented by each grain (GrainSpec.bulk_volume; coarse_rock: the
        # legacy approximation 0.55 x sphere / (1 - porosity))
        self.vol = grain.bulk_volume(self.radius, unit[np.arange(n) % n_shapes])
        # rigid mass of each grain (hull volume x rho) for the stats: equals the ledger mass
        # rho_bulk x vol unless GrainSpec.rho overrides the density (coarse_rock)
        self.rigid_mass = rho * unit[np.arange(n) % n_shapes] * self.radius ** 3
        # cohesion / viscous damping between grains (GrainSpec, scaled by cfg.grain_cohesion)
        k = float(backend.cfg.grain_cohesion)
        if k < 0:
            raise ValueError("grain_cohesion must be >= 0")
        self.cohesion = k * grain.cohesion
        self.viscous_damping = k * grain.viscous_damping
        self.cohesive = self.cohesion > 0 or self.viscous_damping > 0
        self.r_eq = equivalent_radius(self.radius, unit[np.arange(n) % n_shapes])
        self.cohesion_wall_s = 0.0  # wall time of apply_cohesion (readback + forces) [s]
        self.active = np.zeros(n, bool)
        self.t_spawn = np.zeros(n)
        self.t_rest = np.zeros(n)
        self.t_in = np.zeros(n)  # time continuously inside the bucket profile [s]
        self.in_bucket_count = 0
        self._rate_acc = 0.0
        self.owner = np.zeros(n, int)  # tool that spawned the grain (current_owner)
        self.current_owner = 0
        self._saved: dict[int, tuple[float, int]] = {}  # other owners: (_rate_acc, count)
        self.vessel_sink = None
        self.payload_sink = None
        self.generic_opening = False
        self.stats = new_pool_stats()
        self.owner_stats: dict[int, dict[str, int]] = {}
        self.defer = False  # True while the backend prepares the next tick (see _set)
        self._pending: list[tuple] = []

    def post_build(self) -> None:
        self.links = np.array([e.base_link.idx for e in self.entities])
        self.visibility = EntityVisibility(self.be.scene, self.entities) \
            if self.be.cfg.hide_parked_grains else None
        self.dofs = np.concatenate([np.arange(e.dof_start, e.dof_start + 6)
                                    for e in self.entities])
        self.reset()

    def reset(self) -> None:
        """Back to the state right after the build: every grain parked, and all per-episode
        state cleared, so that a reset / reconnect reproduces the first run bit for bit. The
        spawn-rate accumulator was not cleared before: its remainder (0.2 grain after a dig
        on the pile with the removed generated loader) shifted the first spawn of the next episode (curl phase 4.80 ->
        4.82 s). The stats count one episode (run_dig / run_truck_loading run
        one). cohesion_wall_s is wall-time profiling (like the backend's timing) and is kept."""
        self.active[:] = False
        self.t_spawn[:] = 0.0
        self.t_rest[:] = 0.0
        self.t_in[:] = 0.0
        self.owner[:] = 0
        self.current_owner = 0
        self._saved = {}
        self.in_bucket_count = 0
        self.in_bucket_volume = 0.0
        self._rate_acc = 0.0
        self.stats = new_pool_stats()
        self.owner_stats = {}
        self.defer = False
        self._pending = []  # placements of a dropped prepared tick
        self._set(np.arange(self.n), self.park, np.zeros((self.n, 3)))

    # single-tool defaults (also for pools assembled without __init__ in the tests)
    current_owner = 0
    owner = None
    owner_stats = None
    payload_sink = None
    generic_opening = False

    def set_owner(self, owner: int) -> None:
        """Make `owner` the tool that spawns the next grains: its spawn-rate remainder and
        in-bucket count become `_rate_acc` / `in_bucket_count` (several tools: genesis_fleet)."""
        owner = int(owner)
        if owner == self.current_owner:
            return
        saved = self.__dict__.setdefault("_saved", {})
        saved[self.current_owner] = (self._rate_acc, self.in_bucket_count)
        self.current_owner = owner
        self._rate_acc, self.in_bucket_count = saved.pop(owner, (0.0, 0))

    def _set_count(self, owner: int, count: int) -> None:
        if owner == self.current_owner:
            self.in_bucket_count = count
        else:
            saved = self.__dict__.setdefault("_saved", {})
            saved[owner] = (saved.get(owner, (0.0, 0))[0], count)

    def _owner_count(self, owner: int, key: str, k: int) -> None:
        if self.owner_stats is not None:
            st = self.owner_stats.setdefault(owner, {"spawned": 0, "to_payload": 0})
            st[key] += k

    def show_active(self) -> None:
        """Before a camera render: draw only the active (flying / in-bucket) rocks."""
        if self.visibility is not None:
            self.visibility.apply(self.active)

    def _set(self, idx, pos, vel) -> None:
        """Place grains `idx` at `pos` with linear velocity `vel` (random orientation and spin,
        drawn from the current tick). While `defer` is set (`prepare_next_tick`), the values
        are drawn now but written to the solver only by `flush`: `step` calls it after the
        command part, so the solver sees the writes in the same order as without a prepared
        tick (writing them before the command changed the dig)."""
        if len(idx) == 0:
            return
        idx = np.asarray(idx)
        rng = np.random.default_rng(int(self.be._tick) + len(idx))
        q = rng.normal(size=(len(idx), 4))
        q /= np.linalg.norm(q, axis=1, keepdims=True)
        v = np.zeros((len(idx), 6))
        v[:, :3] = vel
        v[:, 3:] = rng.normal(0, 2.0, (len(idx), 3))
        dofs = np.concatenate([np.arange(i * 6, i * 6 + 6) for i in idx])
        w = (self.links[idx], np.array(pos, float), q, self.dofs[dofs], v.reshape(-1))
        if self.defer:
            self._pending.append(w)
        else:
            self._write(*w)

    def _write(self, links, pos, q, dofs, v) -> None:
        solver = self.be.scene.sim.rigid_solver
        solver.set_base_links_pos(pos, links)
        solver.set_base_links_quat(q, links)
        solver.set_dofs_velocity(v, dofs)

    def flush(self) -> None:
        """Write the grain placements deferred by `defer` (in their order)."""
        pending, self._pending = self._pending, []
        for w in pending:
            self._write(*w)

    def apply_cohesion(self, dt: float) -> None:
        """Bond forces between the active grains for the coming physics tick (cohesion and
        viscous damping, terrain/grain_cohesion.py), as external forces held over the tick."""
        idx = np.flatnonzero(self.active)
        if not self.cohesive or len(idx) < 2:
            return
        t0 = time.perf_counter()
        solver = self.be.scene.sim.rigid_solver
        links = self.links[idx]
        pos = _np(solver.get_links_pos(links))
        vel = _np(solver.get_links_vel(links))
        omega = _np(solver.get_links_ang(links)) if self.viscous_damping > 0 else None
        f, tau = cohesion_wrench(pos, vel, self.r_eq[idx], self.rigid_mass[idx], self.cohesion,
                                 self.grain.cohesion_range, self.viscous_damping, dt, omega)
        bonded = np.flatnonzero(np.abs(f).sum(1) + np.abs(tau).sum(1) > 0)
        if len(bonded):
            solver.apply_links_external_wrench(force=f[bonded], torque=tau[bonded],
                                               links_idx=links[bonded])
        self.cohesion_wall_s += time.perf_counter() - t0

    @property
    def active_volume(self) -> float:
        return float(self.vol[self.active].sum())

    def _spawn(self, max_volume: float, max_count: int, positions_fn,
               count_in: bool = False) -> float:
        """Activate free grains (at most `max_volume`, `max_count`); `count_in`: they spawn inside
        the bucket opening (cut_sink) and count towards the owner's in-bucket cap now."""
        free = np.flatnonzero(~self.active)
        if len(free) == 0 or max_count <= 0:
            return 0.0
        cum = np.cumsum(self.vol[free])
        k = int(min(np.searchsorted(cum, max_volume, side="right"), max_count, len(free)))
        if k == 0:
            return 0.0
        idx = free[:k]
        pos, vel = positions_fn(idx)
        self._set(idx, pos, vel)
        self.active[idx] = True
        if self.owner is not None:
            self.owner[idx] = self.current_owner
        self._owner_count(self.current_owner, "spawned", k)
        now = self.be._tick / self.be.cfg.physics_hz
        self.t_spawn[idx] = now
        self.t_rest[idx] = 0.0
        self.t_in[idx] = 0.0
        taken = float(self.vol[idx].sum())
        self.be.terrain.dynamic_volume += taken
        self.stats["spawned"] += k
        if count_in:
            self.in_bucket_count += k
        return taken

    def cut_sink(self, dv: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Rocks tumble in over the cutting edge (taken from the cut volume)."""
        self._rate_acc += self.be.cfg.grain_spawn_rate / self.be.cfg.physics_hz
        n = int(self._rate_acc)
        if n == 0:
            return 0.0
        self._rate_acc -= n
        # bound the rigid rocks riding in the bucket; the rest of the cut stays heightfield
        # payload (the caller takes only the returned volume)
        n = min(n, self.be.cfg.grain_bucket_max - self.in_bucket_count)
        if n <= 0:
            return 0.0
        rng = np.random.default_rng(self.be._tick)
        e = np.asarray(geom.edge_xz)
        lip = np.asarray(geom.lip_xz)
        if self.generic_opening:
            return self._spawn(dv * self.be.cfg.grain_cut_fraction, n,
                               self._cut_positions_generic(rng, geom, pose), count_in=True)

        def positions(idx):
            m = len(idx)
            a = rng.uniform(0.05, 0.35, m)  # along the opening from the edge
            pxz = e + a[:, None] * (lip - e) + np.array([-0.25, 0.0])
            pb = np.column_stack([pxz[:, 0], rng.uniform(-1, 1, m) * (geom.width / 2 - 0.25),
                                  pxz[:, 1] + self.radius[idx]])
            pw = pb @ pose.rotation.T + pose.origin
            vin = pose.rotation @ np.array([-0.8, 0.0, 0.0])
            return pw, pose.velocity[None] * 0.8 + vin[None]
        before = self.stats["spawned"]
        taken = self._spawn(dv * self.be.cfg.grain_cut_fraction, n, positions)
        # cut_sink runs every physics tick, update() only at terrain_hz: count the new rocks
        # (spawned inside the opening) now so the ticks in between cannot exceed the cap
        self.in_bucket_count += self.stats["spawned"] - before
        return taken

    def _cut_positions_generic(self, rng, geom: BucketGeometry, pose: BucketPose):
        """cut_sink placement for any tool frame: along the opening (5-35 % from the edge),
        moved inward along the opening's normal by min(0.25 m, 0.3 x bucket depth) + radius
        (then towards the profile's mean vertex while the grain is not inside the profile),
        inward velocity 0.8 m/s (the wheel-loader rule with the bucket's own inward axis)."""
        e = np.asarray(geom.edge_xz, float)
        lip = np.asarray(geom.lip_xz, float)
        n_in, depth = opening_inward(geom)
        off = min(0.25, 0.3 * depth)
        spread = max(geom.width / 2 - 0.25, 0.15 * geom.width)

        centre = np.asarray(geom.profile_xz, float).mean(0)

        def positions(idx):
            m = len(idx)
            r = self.radius[idx]
            a = rng.uniform(0.05, 0.35, m)
            pxz = e + a[:, None] * (lip - e) + (off + r)[:, None] * n_in
            # a narrow bucket corner (backhoe teeth wedge): halve the way to the profile's
            # mean vertex until the grain (radius) is inside the profile
            for _ in range(6):
                q = np.column_stack([pxz[:, 0], np.zeros(m), pxz[:, 1]])
                # (_inside_profile: a negative margin shrinks the x-z profile; y is 0 here)
                out = ~_inside_profile(q, geom, margin=-r)
                if not out.any():
                    break
                pxz[out] = 0.5 * (pxz[out] + centre)
            pb = np.column_stack([pxz[:, 0], rng.uniform(-1, 1, m) * spread, pxz[:, 1]])
            pw = pb @ pose.rotation.T + pose.origin
            vin = pose.rotation @ np.array([0.8 * n_in[0], 0.0, 0.8 * n_in[1]])
            return pw, pose.velocity[None] * 0.8 + vin[None]
        return positions

    def spill_sink(self, out: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Rocks pour out of the opening while dumping / spilling."""
        rng = np.random.default_rng(self.be._tick + 7)
        e = np.asarray(geom.edge_xz)
        lip = np.asarray(geom.lip_xz)
        up = pose.rotation[2, :]  # world up in bucket frame
        low, high = (e, lip) if np.dot(e, [up[0], up[2]]) < np.dot(lip, [up[0], up[2]]) else (lip, e)
        if self.generic_opening:  # 0.2 m outside the opening, outward 0.8 m/s
            n_in, _ = opening_inward(geom)
            spread = max(geom.width / 2 - 0.25, 0.15 * geom.width)

            def positions_g(idx):
                m = len(idx)
                a = rng.uniform(0.0, 0.4, m)
                pxz = low + a[:, None] * (high - low) - 0.2 * n_in
                pb = np.column_stack([pxz[:, 0], rng.uniform(-1, 1, m) * spread, pxz[:, 1]])
                pw = pb @ pose.rotation.T + pose.origin
                vout = pose.rotation @ np.array([-0.8 * n_in[0], 0.0, -0.8 * n_in[1]])
                return pw, pose.velocity[None] + vout[None]
            return self._spawn(out, 4, positions_g)

        def positions(idx):
            m = len(idx)
            a = rng.uniform(0.0, 0.4, m)
            pxz = low + a[:, None] * (high - low)
            pb = np.column_stack([pxz[:, 0] + 0.2, rng.uniform(-1, 1, m) * (geom.width / 2 - 0.25),
                                  pxz[:, 1]])
            pw = pb @ pose.rotation.T + pose.origin
            vout = pose.rotation @ np.array([0.8, 0.0, 0.0])
            return pw, pose.velocity[None] + vout[None]
        return self._spawn(out, 4, positions)

    def update(self, geom: BucketGeometry, pose: BucketPose, dt: float) -> None:
        """Merge rocks back into the heightfield (landed on the pile / at rest) or the payload
        (one tool, owner 0: genesis_wl)."""
        self.update_tools({0: (geom, pose)}, dt)

    def update_tools(self, tools: dict, dt: float) -> None:
        """`update` with several tools: `tools` owner -> (geometry, pose); each grain is tested
        against its owner's bucket (a grain whose owner is missing is outside any bucket)."""
        idx = np.flatnonzero(self.active)
        if len(idx) == 0:
            return
        solver = self.be.scene.sim.rigid_solver
        pos = _np(solver.get_links_pos(self.links[idx]))
        vel = _np(solver.get_links_vel(self.links[idx]))
        t = self.be.terrain
        now = self.be._tick / self.be.cfg.physics_hz
        r = self.radius[idx]
        h = t.heights_at(pos[:, 0], pos[:, 1])
        own = self.owner[idx] if self.owner is not None else np.zeros(len(idx), int)
        in_bucket = np.zeros(len(idx), bool)
        rel_v = None
        for o, (geom, pose) in tools.items():
            m = own == o
            if m.all():  # every grain has this owner (genesis_wl): the arrays as they are
                pb = (pos - pose.origin) @ pose.rotation
                in_bucket = _inside_profile(pb, geom, margin=-0.05)
                rel_v = np.linalg.norm(vel - pose.velocity[None], axis=1)
                break
            if m.any():
                if rel_v is None:
                    rel_v = np.linalg.norm(vel, axis=1)
                pb = (pos[m] - pose.origin) @ pose.rotation
                in_bucket[m] = _inside_profile(pb, geom, margin=-0.05)
                rel_v[m] = np.linalg.norm(vel[m] - pose.velocity[None], axis=1)
        speed = np.linalg.norm(vel, axis=1)
        if rel_v is None:
            rel_v = speed.copy()
        self.t_rest[idx] = np.where(speed < 0.2, self.t_rest[idx] + dt, 0.0)
        age = now - self.t_spawn[idx]
        landed = (pos[:, 2] - 0.3 * r < h) & (h > t.base_mean + 0.03) & ~in_bucket & (vel[:, 2] < 0.5)
        self.t_in[idx] = np.where(in_bucket, self.t_in[idx] + dt, 0.0)
        rest = (self.t_rest[idx] > 0.6) & ~in_bucket
        fell = pos[:, 2] < -1.0
        lost = fell | (age > 12.0)
        # rocks that stayed in the bucket become payload (grain_settle_mask)
        n_free = int((~self.active).sum())
        settle = grain_settle_mask(in_bucket, rel_v, age, self.t_in[idx], n_free,
                                  self.be.cfg.grain_settle_time)
        merge_ground = (landed | rest | lost) & ~settle
        to_vessel = np.zeros(len(idx), bool)
        # the truck bed only takes grains that came to rest / landed in it: a grain that fell
        # through or timed out (still airborne, jittering) goes to the terrain where it is
        bed_ok = (rest | landed) & ~fell
        for k in np.flatnonzero(merge_ground):
            v = float(self.vol[idx[k]])
            if self.vessel_sink is not None and bed_ok[k] and self.vessel_sink(pos[k], v):
                to_vessel[k] = True
                continue
            t.deposit(pos[k, 0], pos[k, 1], v, radius=0.25)
        if settle.any():
            if self.payload_sink is None:
                t.payload_volume += float(self.vol[idx[settle]].sum())
            for o in np.unique(own[settle]):
                m = settle & (own == o)
                if self.payload_sink is not None:
                    self.payload_sink(int(o), float(self.vol[idx[m]].sum()))
                self._owner_count(int(o), "to_payload", int(m.sum()))
        done = merge_ground | settle
        if done.any():
            gone = idx[done]
            t.dynamic_volume -= float(self.vol[gone].sum())
            self.active[gone] = False
            self._set(gone, self.park[gone], np.zeros((len(gone), 3)))
            st = self.stats
            st["to_ground"] += int((merge_ground & ~to_vessel).sum())
            st["to_vessel"] += int(to_vessel.sum())
            st["to_payload"] += int(settle.sum())
            # tunnelling / stuck grains (merged where they are, ledger exact): fell below the
            # ground, or still flying / jittering after 12 s
            st["lost_fell"] += int((fell & merge_ground).sum())
            st["lost_age"] += int((lost & ~fell & ~landed & ~rest & merge_ground).sum())
        self.in_bucket_volume = float(self.vol[idx[in_bucket & ~done]].sum())
        for o in set(tools) | {int(x) for x in np.unique(own)}:
            self._set_count(o, int((in_bucket & ~done & (own == o)).sum()))

    in_bucket_volume = 0.0


class GenesisWheelLoaderBackend:
    @property
    def rocks(self) -> GrainPool | None:
        """Deprecated alias of `grains`."""
        warn_renamed("rocks", "grains", "GenesisWheelLoaderBackend")
        return self.grains

    @rocks.setter
    def rocks(self, v: GrainPool | None) -> None:
        warn_renamed("rocks", "grains", "GenesisWheelLoaderBackend")
        self.grains = v

    def __init__(self, cfg: GenesisWLConfig | None = None) -> None:
        self.cfg = cfg or GenesisWLConfig()
        if 1_000_000_000 % self.cfg.physics_hz or self.cfg.physics_hz % self.cfg.terrain_hz:
            raise ValueError("physics_hz must divide 1e9 and be a multiple of terrain_hz")
        if self.cfg.physics_hz % self.cfg.camera_hz:
            raise ValueError("physics_hz must be a multiple of camera_hz")
        if self.cfg.render_mode not in ("sync", "async", "deferred"):
            raise ValueError("render_mode must be 'sync', 'async' or 'deferred'")
        if self.cfg.render_mode == "deferred" and self.cfg.show_viewer:
            raise ValueError("render_mode 'deferred' needs offscreen cameras (no show_viewer)")
        if self.cfg.depth_cameras:
            from coaria.backends.render_setup import quality_of
            from coaria.rendering.depth_image import depth_refusal, validate_depth_cameras
            validate_depth_cameras(self.cfg.depth_cameras, self.cfg.cameras)
            reason = depth_refusal(quality_of(self.cfg))
            if reason is not None:
                raise ValueError(f"depth_cameras: {reason}")
        if self.cfg.control_mode not in CONTROL_MODES:
            raise ValueError(f"control_mode must be one of {CONTROL_MODES}")
        self.cfg = model_config(self.cfg)  # a wheel-loader package's limits
        motion = normalize_motion(self.cfg.motion, "GenesisWLConfig.motion")
        if motion != self.cfg.motion:
            self.cfg = replace(self.cfg, motion=motion)
        self.kinematic = motion == "kinematic"
        if self.kinematic:
            if self.cfg.control_mode != "action":
                raise ValueError("motion='kinematic' takes the 4-value Action only "
                                 "(control_mode 'action'; machine-level commands need the "
                                 "dynamic variant, docs/dynamics_scope.md)")
            if self.cfg.granular == "pbd":
                raise ValueError("motion='kinematic' takes the MPM particle patch only "
                                 "(PBD with the bucket proxy is not checked; docs/dynamics_scope.md)")
            # no wheel contact: the support boxes would only collide with the grains
            self.cfg = replace(self.cfg, wheel_support=False)
        bad = set(self.cfg.cameras) - set(CAMERA_PRESETS) - set(self.cfg.camera_fixed)
        if bad:
            raise ValueError(f"unknown cameras {bad}; choose from {CAMERA_PRESETS}")
        if EGO_CAMERA in self.cfg.cameras and EGO_CAMERA not in self.cfg.camera_fixed:
            m = ego_mount(self.cfg.model, self.cfg.ego_mount)  # raises for models without one
            if m.parent != "base":
                raise ValueError("wheel-loader ego mount: parent must be 'base' (rear frame)")
        self._lidar = None  # LidarProducer
        if self.cfg.lidars:
            from coaria.backends.lidar_producer import LidarProducer
            c = self.cfg
            self._lidar = LidarProducer(c.model, c.lidars, physics_hz=c.physics_hz,
                                        lidar_hz=c.lidar_hz, pattern=c.lidar_pattern,
                                        wait=c.lidar_wait, fields=c.lidar_fields,
                                        objects=c.lidar_objects)
            if any(m.parent != "base" for m in self._lidar.mounts.values()):
                raise ValueError("wheel-loader LiDAR mount: parent must be 'base' (rear frame)")
        self._lidar_rear_off: np.ndarray | None = None  # static rear_body offset (URDF)
        self._lidar_links = None  # LinkMeshes of the machine (lidar_objects "all")
        self._lidar_truck = None  # static truck mesh (lidar_objects != "off")
        self._lidar_dofs: tuple[list[str], list[int]] = ([], [])
        if self.cfg.model not in MODELS:
            raise ValueError(f"unknown wheel loader model {self.cfg.model!r} (choose from "
                             f"{sorted(MODELS)}, or a wheel-loader machine package on "
                             "$COARIA_MACHINE_PATH)")
        self.spec: WheelLoaderSpec = MODELS[self.cfg.model]
        self.material = MATERIALS[self.cfg.material]
        # display stones (display_stone_diameter); the rigid pool follows cfg.grain_pool
        self.rocky = self.material.display_stone_diameter is not None
        self.cfg = replace(self.cfg, grain_pool=resolve_grain_pool(self.cfg, self.material))
        self._init_granular()
        self.tick_ns = 1_000_000_000 // self.cfg.physics_hz
        self.capabilities = Capabilities(
            f"genesis_{self.cfg.model}", simulation=True, can_step=True, can_reset=True,
            devices=(self.cfg.device,), sensors=tuple(f"camera_{c}" for c in self.cfg.cameras)
            + tuple(f"lidar_{n}" for n in self.cfg.lidars), state_source="ideal")
        self._built = False
        self._connected = False
        self._epoch = 0
        self._tick = 0
        self._prepared: BucketPose | None = None  # next tick's terrain part (prepare_next_tick)
        self._action: Action | None = None
        self._last_sequence = -1
        self.gt = GroundTruth()
        self.terrain: HeightfieldTerrain | None = None
        self.grains: GrainPool | None = None
        self.truck_load: VesselLoad | None = None
        self.truck_T = pose_matrix(*self.cfg.truck_pose)
        self.clash = None  # ClashMonitor of the loader vs the truck (cfg.truck set)
        self.vis: WLVisuals | None = None  # display meshes in the physics scene (sync / viewer)
        self._renderer = None  # AsyncRenderer (render_mode "async")
        # render_mode "deferred": (stamp, perf_counter at submit) of the images not yet read back
        self._deferred: tuple[Stamp, float] | None = None
        self._sent_terrain_rev = -1
        self._sent_truck_rev = -1
        self._frames: dict[str, tuple[np.ndarray, Stamp]] = {}
        # opt-in hand-over of EVERY accepted camera frame (enable_frame_drain):
        # (SensorFrame, perf_counter of the capture start), bounded, oldest dropped and counted
        self._drain: deque | None = None
        self.drain_dropped = 0
        # frames of the old episode a reset dropped: still being rendered (async; the lockstep
        # bridge calls flush_render() first, so it is 0 there) or not yet drained
        self.reset_dropped = 0
        self.drain_copy_s = 0.0  # sync render only: the copy that detaches drained frames
        self.timing = {"physics": 0.0, "terrain": 0.0, "support": 0.0, "grains": 0.0,
                       "vis": 0.0, "render": 0.0, "granular": 0.0}
        self.targets_log = np.zeros(3)
        # machine-level control
        self.control_mode = self.cfg.control_mode
        self.joint_schema = joint_schema(self.spec, self.cfg)
        self.schema = self.joint_schema if self.control_mode == "joint" else WHEEL_LOADER_SCHEMA
        self.drive = WheelLoaderDrive(self.cfg.drive_params)
        self._reset_machine()
        self._kin = None  # KinematicLoader (motion "kinematic")
        self.proxy = None  # bucket proxy for the grains (kinematic with a pool)
        if self.kinematic:
            from coaria.backends.genesis_fleet import KinematicLoader, KinematicLoaderConfig
            c = self.cfg
            self._kin = KinematicLoader(KinematicLoaderConfig(
                model=c.model, max_speed=c.max_speed, steer_rate=c.steer_rate,
                boom_rate=c.boom_rate, bucket_rate=c.bucket_rate), self.material,
                Path(c.out_dir))
            self.timing["machine"] = 0.0  # kinematic integration and axle placement
            self.proxy_log = {"tool_jumps": 0, "carried": 0}

    def _init_granular(self) -> None:
        """Validate the experimental entity-version options before any build."""
        import warnings

        from coaria.terrain.granular import GranularPatchSpec
        c = self.cfg
        if c.granular not in GRANULAR_KINDS:
            raise ValueError(f"granular must be one of {GRANULAR_KINDS}")
        if c.granular_vis not in ("particle", "levelset"):
            raise ValueError("granular_vis must be 'particle' or 'levelset'")
        if c.granular in ("mpm", "pbd"):
            from coaria.backends.genesis_granular import granular_vis_note, vis_for_renderer
            from coaria.backends.render_setup import quality_of
            note = granular_vis_note(c.granular_vis, vis_for_renderer(
                c.granular_vis, quality_of(c).renderer))
            if note:
                warnings.warn(note, stacklevel=3)
        if c.granular_scheme not in GRANULAR_SCHEMES:
            raise ValueError(f"granular_scheme must be one of {GRANULAR_SCHEMES}")
        if c.granular_spawn not in ("bucket", "cut"):
            raise ValueError("granular_spawn must be 'bucket' or 'cut'")
        self._feeder = None  # CutFeeder ("cut" scheme, built with the patch)
        self.cfg = c = granular_scene_config(c, self.spec)
        self.particles = c.granular != "t0"
        self.coupled = self.particles
        self.patch = None  # GenesisParticlePatch (built in _build)
        self._patch_spec = None
        self._substeps = c.substeps  # scene substeps (raised for MPM below)
        if not self.particles:
            return
        if c.granular == "mpm" and c.device != "gpu":
            raise ValueError(f"granular={c.granular} needs device='gpu' (CPU measured far below "
                             "real time, docs/granular_entities.md §4)")
        if c.granular == "pbd" and c.device != "gpu":
            warnings.warn("granular=pbd on the CPU backend is unmeasured", stacklevel=3)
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
                               self.material)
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
    @property
    def _async(self) -> bool:
        return self.cfg.render_mode == "async" and bool(self.cfg.cameras)

    def _start_renderer(self) -> None:
        from .wl_render_worker import AsyncRenderer
        c = self.cfg
        shape = (round(c.terrain_size[0] / c.cell), round(c.terrain_size[1] / c.cell))
        self._renderer = AsyncRenderer(c, shape)

    def _build(self) -> None:
        import genesis as gs

        from coaria.backends.render_setup import quality_of, scene_kwargs, vis_options
        c = self.cfg
        if self._async:
            self._start_renderer()  # the worker builds its scene while this one builds
        if not getattr(gs, "_initialized", False):
            gs.init(backend=gs.cpu if c.device == "cpu" else gs.gpu, logging_level="warning",
                    seed=c.seed)
        self.gs = gs
        _disable_marker_xray()
        n_rocks = c.grain_pool
        extra = {}
        if self.coupled:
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
            **scene_kwargs(quality_of(c)),
            **extra,
            viewer_options=gs.options.ViewerOptions(camera_pos=(-6, -16, 8),
                                                    camera_lookat=(7, 0, 1),
                                                    realtime_factor=c.viewer_realtime_factor),
            show_viewer=c.show_viewer)
        # coupling with the particle solver: the ground plane and the machine couple
        # (every URDF link: per-link coupling exists only for the IPC coupler); the kinematic
        # wheel-support boxes and the truck colliders do not
        rigid = (lambda **kw: {"material": gs.materials.Rigid(**kw)}) if self.coupled \
            else (lambda **kw: {})
        self.scene.add_entity(gs.morphs.Plane(visualization=not c.scenery),
                              **rigid(coup_friction=0.8))
        # rigid grains / particles must enter the bucket: thin plates instead of the closed hull
        self.hollow_bucket = bool(n_rocks) or self.particles
        urdf = self.spec.urdf_path(Path(c.out_dir) / "urdf", hollow_bucket=self.hollow_bucket)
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
        if (n_rocks or self.particles) and self.kinematic:
            # the grains / particles hit a MeshSet proxy of the bucket plates (genesis_fleet's
            # way; particles too)
            from coaria.backends.genesis_tool_proxy import PROXY_MASK, ToolProxy
            from coaria.terrain import tool_plates as TP
            self.proxy = ToolProxy(self.scene, TP.bucket_plates(self.spec.bucket),
                                   "bucket_proxy", Path(c.out_dir) / "proxy", visible=False,
                                   body="meshset")
            if n_rocks:
                self.grains = GrainPool(self, n_rocks, conaffinity=0xFFFF | PROXY_MASK)
        elif n_rocks:
            self.grains = GrainPool(self, n_rocks)
        if c.truck is not None:
            yaw = np.degrees(c.truck_pose[2])
            boxes = list(c.truck.collision_boxes())
            if c.truck_walls:
                from coaria.robots.clearance import truck_wall_boxes
                boxes += truck_wall_boxes(c.truck)
            for ctr, size in boxes:
                p = self.truck_T @ np.array([*ctr, 1.0])
                self.scene.add_entity(gs.morphs.Box(pos=tuple(p[:3]), size=size,
                                                    euler=(0.0, 0.0, yaw), fixed=True,
                                                    visualization=False),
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
                    from coaria.backends.genesis_fleet import _calm_pose
                    self._feeder.calm = _calm_pose
        if (c.cameras and not self._async) or c.show_viewer:
            self.vis = WLVisuals(self.scene, c, self.spec, self.material, self.truck_T)
            if not self._async:
                self.vis.add_cameras()
        self.scene.build()
        if self.kinematic:
            self._kinematic_post_build()
        else:
            self._physical_post_build(urdf)
        if self._lidar is not None and self._lidar.objects != "off":
            self._lidar_objects_setup(urdf)
        self.patch_links = np.array([e.base_link.idx for e in self.patches], dtype=int)
        if self.grains is not None:
            self.grains.post_build()
        if self.patch is not None:
            self.patch.post_build()
        self._warmup()
        self._init_clash()  # after the warm-up (its ticks are not counted)
        if self.proxy is not None:  # warm-up drives are not counted
            self.proxy.stats.update(drives=0, drive_ms=0.0)
            self.proxy._cmd_next = None
        if self._need_vis():
            self._setup_visuals()
        self._built = True

    def _kinematic_post_build(self) -> None:
        """Display dofs of the Kinematic entity (URDF joints of the KinematicLoader)."""
        names = set(self._kin.q)
        dofs = [(j.name, j.dofs_idx_local[0]) for j in self.robot.joints
                if j.n_dofs and j.name in names]
        self._display_dofs = ([n for n, _ in dofs], [i for _, i in dofs])
        if self.proxy is not None:
            self.proxy.post_build()

    def _physical_post_build(self, urdf: Path) -> None:
        r = self.robot
        d = self._dofs = bind_loader(r, self.spec, urdf)
        self.wheel_dofs = d.wheel_dofs
        self.steer_dof, self.boom_dof, self.bucket_dof = d.steer_dof, d.boom_dof, d.bucket_dof
        self.arm_dofs = d.arm_dofs
        self.bucket_link_idx = d.bucket_link_idx  # global solver index
        self.wheel_links = d.wheel_links
        self.arm_lo, self.arm_hi = d.arm_lo, d.arm_hi
        self.susp_dofs = d.susp_dofs
        if self.cfg.drive_params is None:  # provisional drive parameters with this model's mass
            self.drive = WheelLoaderDrive(replace(WheelLoaderDriveParams(),
                                                  mass=float(_np(r.get_mass()))))
        self._configure_actuators()

    def _warmup(self) -> None:
        """Trigger lazy kernel compilation of rock/patch contacts during build, not mid-run.

        (Otherwise the first rock contact stalls one control step for a long time.)"""
        solver = self.scene.sim.rigid_solver
        if self.patches:
            solver.set_base_links_pos(np.array([[3.0, 0.0, -0.45]] * len(self.patches))
                                      + np.arange(len(self.patches))[:, None] * [0, 5.0, 0],
                                      self.patch_links)
        if self.grains is not None:
            k = min(8, self.grains.n)
            idx = np.arange(k)
            pos = np.column_stack([np.full(k, 3.0) + 0.05 * idx, np.zeros(k), 0.3 + 0.25 * idx])
            self.grains._set(idx, pos, np.zeros((k, 3)))
        if self.patch is not None:  # particle kernels (and their coupling) compile here
            self.patch.warmup_begin()
        if self.patches and not self.kinematic:  # wheel-support kernel: compile / load now
            warm_up_wheel_support(_np(solver.get_links_quat(self.wheel_links)).dtype)
        for _ in range(40):
            self.scene.step()
        self.scene.reset()
        if self.grains is not None:
            self.grains.reset()
        if self.patch is not None:
            self.patch.reset()

    def _setup_visuals(self) -> None:
        self.vis.setup()

    def _configure_actuators(self) -> None:
        """Gains and force ranges of the driven dofs for the current control mode. Only the wheel,
        articulation, boom and bucket dofs are driven; suspension (`*_susp`, spring-damper) and
        URDF mimic joints (Genesis equality constraints) are left passive in both modes."""
        r = self.robot
        n = len(self.wheel_dofs)
        r.set_dofs_kp(np.array(ACTION_ARM_KP), self.arm_dofs)
        r.set_dofs_kv(np.array(ACTION_ARM_KV), self.arm_dofs)
        if self.control_mode in ("machine", "joint"):
            # hydraulic force limit at relief pressure (provisional, drive model parameters)
            e = self.drive.p.effort_limit
            eff = np.array([e["steering"], e["boom"], e["bucket"]], float)
            r.set_dofs_force_range(-eff, eff, self.arm_dofs)
            if self.control_mode == "joint":
                # wheel spin demands: velocity mode, the action mode's gain and torque range
                t = self.cfg.tractive_force / 4 * self.spec.wheel_radius
                r.set_dofs_kv(np.full(n, ACTION_WHEEL_KV), self.wheel_dofs)
                r.set_dofs_force_range(np.full(n, -t), np.full(n, t), self.wheel_dofs)
                return
            # stiff hold for the brake at standstill (velocity mode, see _apply_wheels)
            r.set_dofs_kv(np.full(n, WHEEL_HOLD_KV), self.wheel_dofs)
            return
        configure_action_actuators(r, self._dofs,
                                   self.cfg.tractive_force / 4 * self.spec.wheel_radius)

    # ------------------------------------------------------------------ contract
    def connect(self) -> None:
        if self._connected:
            raise RuntimeError("already connected")
        if not self._built:
            self._build()
        elif self._async and self._renderer is None:
            self._start_renderer()
        self._connected = True
        self.reset(seed=self.cfg.seed)

    def disconnect(self) -> None:
        self._action = None
        self._cmd = None
        self._connected = False
        self._taps = None  # recomputed at the next reset
        if self._deferred is not None and self.vis is not None:
            self.vis.render_discard()
            self._deferred = None
        if self._renderer is not None:
            self.render_summary = self._renderer.summary()
            self._renderer.close()
            self._renderer = None
        if self._lidar is not None:
            self._lidar.close()  # restarted by the next scan

    def _require(self) -> None:
        if not self._connected:
            raise RuntimeError("backend is disconnected")

    def _stamp(self) -> Stamp:
        return Stamp(self._tick * self.tick_ns, ClockDomain.SIM, self._epoch)

    def reset(self, *, seed: int = 0) -> Observation:
        self._require()
        c = self.cfg
        self.scene.reset()
        self._epoch += 1
        self._tick = 0
        self._prepared = None  # a prepared tick belongs to the old episode: dropped
        self._action = None
        self._last_sequence = -1
        self._reset_machine()
        if self.clash is not None:
            self.clash.reset()
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               self.material)
        t.add_pile(c.pile_center, c.pile_radius, c.pile_height, c.pile_top_radius, c.pile_length)
        if self.grains is not None:
            self.grains.reset()
            t.cut_sink = self.grains.cut_sink
            t.spill_sink = self.grains.spill_sink
            if self.kinematic:  # a kinematic pose jump gives no grain velocity (fleet's rule)
                t.cut_sink = self._calm_cut_sink
                t.spill_sink = self._calm_spill_sink
            self.grains.vessel_sink = None
        if c.truck is not None:
            self.truck_load = VesselLoad(c.truck.bed_box, self.material,
                                         wall_heights=c.truck.wall_heights)
            t.spill_sink = self._spill_sink
            if self.grains is not None:
                self.grains.vessel_sink = self._grain_to_bed
            self.gt.truck_side_spill = 0.0
            self.gt.truck_rim_overflow = 0.0
        self.terrain = t
        if self.kinematic:
            self._kin.reset()
            self._kin._place(t)  # axles on the ground of the new episode
            self._T_prev = self._bucket_T()
            self.proxy_log = {"tool_jumps": 0, "carried": 0}
            if self.proxy is not None:
                self.proxy.drive(self._T_prev, self._T_prev, 1.0 / c.physics_hz)
        self._targets = np.zeros(3)  # steer, boom, bucket position targets
        self._wheel_target = 0.0
        self._prev_edge = None
        if self.patch is not None:
            self.patch.reset()
            self._patch_life.reset()
            self.gt.activation_ms = 0.0
            if self._feeder is not None:
                self._feeder.reset(t)
            if c.granular_scene == "small_pile" and c.granular_scheme == "region":
                self.gt.activation_ms = self.patch.activate(t)  # whole small pile -> particles
        self.initial_volume = t.total_volume()
        if self.vis is not None:
            self.vis.invalidate()
        self._update_bucket_state()
        self._update_support()
        self._draw(force=True)
        self._frames = {}
        if self._lidar is not None:  # no scan at t = 0: the first at the first LiDAR tick
            self._lidar.reset(self._epoch)
        if self._drain is not None:
            self.reset_dropped += len(self._drain)
            self._drain.clear()  # frames of the previous epoch
        if self._renderer is not None:
            r = self._renderer
            r.wait_ready()
            old = r.wait()  # a frame of the previous episode still in flight: dropped (old
            if old is not None and self._drain is not None:  # epoch), counted
                self.reset_dropped += len(old[0])
            self._sent_terrain_rev = self._sent_truck_rev = -1
            r.submit(self._snapshot(force=True))
            self._accept(r.wait())  # the first observation carries images
        else:
            if self._deferred is not None:  # an image of the previous episode, never read:
                n = self.vis.render_discard()  # dropped (old epoch), counted as async
                if self._drain is not None:
                    self.reset_dropped += n
                self._deferred = None
            self._render_cameras()
            self.flush_render()  # the first observation carries images
        # machine I/O taps: the rear-axle offset is measured at the reset pose (never part-way
        # through a run, e.g. at the first eval_pose call)
        self._taps = None
        if self.control_mode == "machine":
            self._taps_setup()
        return self.observe()

    def set_control_mode(self, mode: str) -> None:
        """Switch between "action" (4-value Action) and "machine" (MachineCommand). Pending
        actions / commands are dropped; the implement holds its current pose."""
        if mode not in CONTROL_MODES:
            raise ValueError(f"control_mode must be one of {CONTROL_MODES}")
        if mode == self.control_mode:
            return
        if self.kinematic:
            raise ValueError("motion='kinematic' takes the 4-value Action only "
                             "(docs/dynamics_scope.md)")
        self.control_mode = mode
        self.schema = self.joint_schema if mode == "joint" else WHEEL_LOADER_SCHEMA
        self._action = None
        self._reset_machine()
        if self._built:
            q = _np(self.robot.get_dofs_position())
            self._targets = q[self.arm_dofs].astype(float).copy()
            self._wheel_target = 0.0
            self._configure_actuators()

    def _reset_machine(self) -> None:
        self._cmd: MachineCommand | None = None
        self._cmd_sequence = -1
        self._cmd_state = CommandState.NO_COMMAND
        self._applied = self.schema.fallback_inputs()
        self.drive.reset()
        self._m_targets: np.ndarray | None = None  # articulation, boom, bucket position targets
        self._m_latched = np.zeros(3, bool)
        self._wheel_speed = 0.0  # m/s from the mean wheel spin (transmission output)
        self._wheel_omega: np.ndarray | None = None  # wheel spin at the last tick (rad/s)

    def send_command(self, cmd: MachineCommand) -> None:
        """Machine-level command in control_mode "machine", joint-level command
        (`joint_schema`) in "joint". Same rules as the mock: schema, clock / epoch,
        exclusive expiry, strictly increasing sequence."""
        self._require()
        if self.control_mode == "action":
            raise RuntimeError("control_mode is 'action': use send_action or "
                               "set_control_mode('machine' | 'joint')")
        validate_command(cmd, self.schema, self._stamp(), self._cmd_sequence)
        self._cmd_sequence = cmd.sequence
        self._cmd = cmd

    def send_action(self, action: Action) -> None:
        self._require()
        if self.control_mode != "action":
            raise RuntimeError(f"control_mode is {self.control_mode!r}: use send_command or "
                               "set_control_mode('action')")
        if not action.valid_at(self._stamp()):
            raise ValueError("action expired, future-dated or from a different clock/epoch")
        if action.sequence <= self._last_sequence:
            raise ValueError("action sequence must increase")
        self._last_sequence = action.sequence
        self._action = action

    def observe(self) -> Observation:
        self._require()
        if self.kinematic:
            k, sp = self._kin, self.spec
            state = RobotState(k.v, k.q[sp.steer_joint], k.q[sp.boom_joint], k.q[sp.bucket_joint])
            q = None
        else:
            r = self.robot
            q = _np(r.get_dofs_position())
            R = _quat_to_R(_np(r.get_quat()))
            v = float(_np(r.get_vel()) @ R[:, 0])  # rear-body forward speed
            state = RobotState(v, float(q[self.steer_dof]), float(q[self.boom_dof]),
                               float(q[self.bucket_dof]))
        sensors = tuple(
            SensorFrame(f"camera_{name}", st, f"camera_{name}_optical", "rgb8", rgb.shape,
                        "uint8", "cpu", rgb)
            for name, (rgb, st) in self._frames.items())
        machine = (self._feedback(q) if self.control_mode == "machine" else
                   self._joint_feedback(q) if self.control_mode == "joint" else None)
        return Observation(self._stamp(), state, sensors, machine=machine)

    def _feedback(self, q: np.ndarray) -> MachineFeedback:
        """Quantities a real machine can report (no ground truth)."""
        out = self.drive.last
        S = self.schema
        named = {"engine_speed": self.drive.engine_rpm, "vehicle_speed": self._wheel_speed,
                 "articulation_angle": q[self.steer_dof], "boom_angle": q[self.boom_dof],
                 "bucket_angle": q[self.bucket_dof],
                 "pump_pressure": out.pump_pressure if out else self.drive.p.standby_bar,
                 "direction_state": out.direction if out else 0.0,
                 "parking_brake_state": out.parking_brake if out else 0.0}
        values = [0.0] * len(S.outputs)
        for k, v in named.items():
            values[S.output_index(k)] = float(v)
        return MachineFeedback(self._stamp(), S.id, tuple(values), self._cmd_state,
                               self._cmd_sequence, tuple(self._applied))

    # ------------------------------------------------------------------ step
    def step(self, ticks: int = 1) -> Observation:
        self._require()
        if type(ticks) is not int or ticks < 1:
            raise ValueError("ticks must be a positive integer")
        c = self.cfg
        dt = 1.0 / c.physics_hz
        terrain_every = c.physics_hz // c.terrain_hz
        cam_every = c.physics_hz // c.camera_hz
        tm = self.timing
        self._contacts_max = -1 if not c.log_contacts else 0
        for _ in range(ticks):
            if self.control_mode == "machine":
                self._apply_machine(dt)
            elif self.control_mode == "joint":
                self._apply_joint(dt)
            else:
                a = self._action
                if a is not None and not a.valid_at(self._stamp()):
                    a = self._action = None
                if self.kinematic:
                    self._apply_kinematic(a, dt)
                else:
                    self._apply_action(a, dt)
            pose = self._prepared  # terrain part done by prepare_next_tick, if any
            self._prepared = None
            if pose is None:
                pose = self._terrain_part(dt)
            elif self.grains is not None:
                self.grains.flush()  # its grain placements, after the command (GrainPool._set)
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
            if c.log_contacts:
                n = int(np.asarray(self.scene.sim.rigid_solver.collider.collider_state
                                   .n_contacts.to_numpy()).max())
                self._contacts_max = max(self._contacts_max, n)
            self._tick += 1
            tm["physics"] += t4 - t3
            tv = t4  # "vis" counts from here (LiDAR, proxy check, display meshes), as before
            if self.clash is not None:
                self.clash.update(self._tick / c.physics_hz)
                tv = time.perf_counter()
                tm["clash"] += tv - t4
            if self._lidar is not None:
                self._lidar_tick()
            if self.proxy is not None and self._tick % terrain_every == 0:
                self.proxy.check()  # tracking error of the bucket proxy (fleet's measure)
            render_due = bool(c.cameras) and self._tick % cam_every == 0
            sync_cams = self.vis is not None and bool(self.vis.cams)
            # display meshes are only needed when a frame is drawn (cameras at camera_hz); the
            # interactive viewer keeps the terrain_hz update
            if (render_due and sync_cams) or (self._tick % terrain_every == 0
                                              and (c.show_viewer or not sync_cams)):
                self._draw()
                tm["vis"] += time.perf_counter() - tv
            if render_due:
                t5 = time.perf_counter()
                if self._renderer is not None:
                    self._render_async()
                else:
                    self._render_cameras()
                tm["render"] += time.perf_counter() - t5
        if self._renderer is not None:
            t5 = time.perf_counter()
            self._accept(self._renderer.poll())
            tm["render"] += time.perf_counter() - t5
        self.gt.contacts = self._contacts_max
        return self.observe()

    def _terrain_part(self, dt: float) -> BucketPose:
        """Terrain interaction of the tick about to run (bucket pose, cut / fill, the external
        wrench on the bucket); reads the state left by the previous `scene.step` only."""
        t0 = time.perf_counter()
        every = self.cfg.physics_hz // self.cfg.terrain_hz
        pose = self._terrain_tick(dt, relax=(self._tick % every == 0))
        self.timing["terrain"] += time.perf_counter() - t0
        return pose

    def prepare_next_tick(self) -> bool:
        """Run the terrain interaction of the next tick now, so that a lockstep host can do it
        while it waits for the next command (ROS 2 bridge). The next `step`
        applies its command first and then uses the prepared part for its first tick instead of
        computing it; the wheel support boxes and the rocks still run in `step`, after the
        command, as before.
        Same results: the command part (`_apply_machine`: drive model, actuator targets and
        torques, from the joint state) and the terrain part (terrain, bucket wrench, from the
        bucket link pose) touch disjoint state. Checked bit for bit on a dig into the pile
        (tests/test_genesis_machine.py, and through the bridge against the direct path in
        tests/test_ros2_genesis.py). Moving the wheel support ahead of the command was checked
        and does NOT give the same results (2026-12-09), so it is not prepared.
        Between this call and the next `step`, `observe()` is unchanged (it reads the joint
        state), but `ground_truth()` and the terrain already show the next tick's terrain
        interaction. `reset()` drops a prepared tick. Idempotent. Returns True when the next
        tick is prepared; False (nothing done) outside the machine control mode and with the
        particle patch (granular, not checked).
        Rigid grain pool: the grains the terrain part spawns are drawn here but
        written to the solver in `step`, after the command (`GrainPool.defer` / `flush`).
        Writing them before the command did change the dig (curl 4.80 -> 4.82 s, 2026-12-09;
        the Genesis-internal reason was not identified); deferred, the dig is bit for bit
        the same (tests/test_genesis_wl.py, reconnect / reset / prepare test).
        """
        self._require()
        # "joint": not prepared, the same results were not checked there
        if self.control_mode != "machine" or self.patch is not None:
            return False
        if self._prepared is None:
            if self.grains is not None:
                self.grains.defer = True  # grain placements wait for the command (flush in step)
            try:
                self._prepared = self._terrain_part(1.0 / self.cfg.physics_hz)
            finally:
                if self.grains is not None:
                    self.grains.defer = False
        return True

    # ------------------------------------------------------------------ privileged
    def _taps_setup(self) -> dict:
        """Logical links of the machine I/O sensor suites -> model links (resolved through
        the joints, so any wheel loader model works): rear_body = parent link of the
        articulation joint, front_body / boom / bucket = child links of the articulation /
        boom / bucket joints.
        The rear_body logical origin is the ground point under the middle of the rear axle
        (rear wheel centres at the reset pose, minus the wheel radius), expressed in the base
        link frame; the other logical frames are the link frames (front_body: the hinge).
        Computed at each reset in machine mode (else at the first call) and cleared on
        disconnect / reset."""
        if self.kinematic:
            raise NotImplementedError("machine I/O taps and camera extrinsics read the "
                                      "simulated links: dynamic variant only "
                                      "(docs/dynamics_scope.md)")
        if getattr(self, "_taps", None) is not None:
            return self._taps
        r = self.robot
        front = r.get_joint(self.spec.steer_joint).link
        # the parent of the articulation joint (Genesis merges links fixed to it, e.g. the
        # generic rear_body_link into base_link, so spec.base_link may not exist as a link)
        rear = next(lk for lk in r.links if lk.idx == front.parent_idx)
        names = {"rear_body": rear.name,
                 "front_body": front.name,
                 "boom": r.get_joint(self.spec.boom_joint).link.name,
                 "bucket": r.get_joint(self.spec.bucket_joint).link.name}
        idx = [r.get_link(n).idx_local for n in names.values()]
        wl = [r.get_joint(n).link.idx_local for n in self.spec.wheel_joints[:2]]
        pos = _np(r.get_links_pos(idx[:1]))[0]
        R = _quat_to_R(_np(r.get_links_quat(idx[:1]))[0])
        wheel = _np(r.get_links_pos(wl)).mean(axis=0)
        off = R.T @ (wheel - pos)
        off[2] -= self.spec.wheel_radius
        self._taps = {"names": tuple(names), "idx": idx, "rear_offset": off}
        return self._taps

    def sensor_taps(self):
        """PRIVILEGED link and joint states for the machine I/O sensor models:
        SensorSampler and evaluation only, never algorithm inputs. One read of each link
        quantity (positions, quaternions wxyz -> xyzw, linear and angular velocities, world
        frame) per call."""
        from coaria.machine_io.sensors.models import LinkState, SensorTaps
        self._require()
        t = self._taps_setup()
        r = self.robot
        idx = t["idx"]
        pos, quat = _np(r.get_links_pos(idx)), _np(r.get_links_quat(idx))
        vel, ang = _np(r.get_links_vel(idx)), _np(r.get_links_ang(idx))
        links = {}
        for k, name in enumerate(t["names"]):
            p, v, w = pos[k].astype(float), vel[k].astype(float), ang[k].astype(float)
            if name == "rear_body":  # move the origin to the ground point under the rear axle
                d = _quat_to_R(quat[k]) @ t["rear_offset"]
                p, v = p + d, v + np.cross(w, d)
            qw, qx, qy, qz = (float(c) for c in quat[k])
            links[name] = LinkState(tuple(float(c) for c in p), (qx, qy, qz, qw),
                                    tuple(float(c) for c in v), tuple(float(c) for c in w))
        q = _np(r.get_dofs_position())
        dq = _np(r.get_dofs_velocity())
        dofs = {"articulation": self.steer_dof, "boom": self.boom_dof,
                "bucket": self.bucket_dof}
        return SensorTaps(self._stamp(), links, {j: float(q[d]) for j, d in dofs.items()},
                          {j: float(dq[d]) for j, d in dofs.items()}, float(self._wheel_speed))

    def eval_pose(self) -> dict[str, float]:
        """PRIVILEGED pose of the rear_body logical frame (ground under the rear axle),
        EVALUATION only: map position, yaw, forward speed, yaw rate."""
        lk = self.sensor_taps().links["rear_body"]
        x, y, z, w = lk.quat_xyzw
        yaw = float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
        v = float(np.cos(yaw) * lk.lin_vel[0] + np.sin(yaw) * lk.lin_vel[1])
        st = self._stamp()
        return {"stamp_ns": st.ns, "epoch": st.epoch, "x": lk.pos[0], "y": lk.pos[1],
                "z": lk.pos[2], "yaw": yaw, "v": v, "yaw_rate": lk.ang_vel[2]}

    def _apply_action(self, a: Action | None, dt: float) -> None:
        # wheel speed from the mean wheel spin, as in the machine / joint modes (the
        # `sensor_taps().wheel_surface_speed` source). Not part of `obs.state`.
        dq = _np(self.robot.get_dofs_velocity())
        self._wheel_speed = float(np.mean(dq[self.wheel_dofs])) * self.spec.wheel_radius
        self._wheel_target, self.targets_log = apply_action_targets(
            self.robot, a, dt, self.cfg, self._dofs, self._targets, self._wheel_target,
            self.spec.wheel_radius)

    def _apply_machine(self, dt: float) -> None:
        """One control tick of the machine-level path: command or fallback -> drive model ->
        wheel torques and implement rate targets with effort limits."""
        cmd = self._cmd
        if cmd is not None and cmd.valid_at(self._stamp()):
            self._applied, self._cmd_state = cmd.values, CommandState.ACTIVE
        else:
            if cmd is not None:  # expired: apply the schema fallback (simulation convention)
                self._cmd_state = CommandState.EXPIRED
                self._cmd = None
            self._applied = self.schema.fallback_inputs()
        r = self.robot
        q = _np(r.get_dofs_position())
        dq = _np(r.get_dofs_velocity())
        self._wheel_speed = float(np.mean(dq[self.wheel_dofs])) * self.spec.wheel_radius
        # joint loads for the pump pressure estimate: |control effort| / effort limit (last step)
        loads = {}
        f = r.get_dofs_control_force(self.arm_dofs)
        if f is not None:
            f = np.abs(_np(f))
            e = self.drive.p.effort_limit
            loads = {c: float(f[i]) / e[c] for i, c in enumerate(("steering", "boom", "bucket"))}
        out = self.drive.update(self._applied, dt, self._wheel_speed, loads)
        self._apply_wheels(out, dq[self.wheel_dofs])
        rates = np.array([out.articulation_rate, out.boom_rate, out.bucket_rate])
        tg = self._track_arm_rates(rates, q, dt)
        self.targets_log = np.array([self._wheel_speed, tg[0], tg[1], tg[2]])

    def _track_arm_rates(self, rates: np.ndarray, q: np.ndarray, dt: float) -> np.ndarray:
        """Articulation / boom / bucket rate demands (rad/s) -> position targets with the
        effort limit capping the force ("machine" and "joint" modes). Integrates the rates
        (cylinder with a check valve: holds where it is when the spool is closed). Returns the
        targets."""
        actual = q[self.arm_dofs].astype(float)
        if self._m_targets is None:
            self._m_targets = actual.copy()
        tg = self._m_targets
        idle = rates == 0.0
        tg[idle & ~self._m_latched] = actual[idle & ~self._m_latched]
        self._m_latched = idle
        tg += rates * dt
        tg[:] = np.clip(tg, self.arm_lo, self.arm_hi)
        # anti wind-up: the target leads the joint by at most the error that saturates the force
        lead = self._lead
        tg[:] = np.clip(tg, actual - lead, actual + lead)
        self.robot.control_dofs_position_velocity(tg.copy(), rates, self.arm_dofs)
        return tg

    def _apply_joint(self, dt: float) -> None:
        """One control tick of the joint-level path: command or fallback (all 0:
        wheels stopped, work joints held; simulation convention) ->
        wheel spin velocity targets and work-joint rate tracking."""
        cmd = self._cmd
        if cmd is not None and cmd.valid_at(self._stamp()):
            self._applied, self._cmd_state = cmd.values, CommandState.ACTIVE
        else:
            if cmd is not None:
                self._cmd_state = CommandState.EXPIRED
                self._cmd = None
            self._applied = self.schema.fallback_inputs()
        r = self.robot
        q = _np(r.get_dofs_position())
        dq = _np(r.get_dofs_velocity())
        v = np.asarray(self._applied, float)
        rates, omega = v[:3], v[3:]  # joint_schema order: articulation, boom, bucket, wheels
        self._wheel_speed = float(np.mean(dq[self.wheel_dofs])) * self.spec.wheel_radius
        r.control_dofs_velocity(omega.copy(), self.wheel_dofs)
        tg = self._track_arm_rates(rates, q, dt)
        self.targets_log = np.array([float(np.mean(omega)) * self.spec.wheel_radius,
                                     tg[0], tg[1], tg[2]])

    def _joint_feedback(self, q: np.ndarray) -> MachineFeedback:
        """Joint and wheel encoder values (`joint_schema` outputs; no ground truth)."""
        dq = _np(self.robot.get_dofs_velocity())
        S, sp = self.schema, self.spec
        values = [0.0] * len(S.outputs)
        arm = ((sp.steer_joint, self.steer_dof), (sp.boom_joint, self.boom_dof),
               (sp.bucket_joint, self.bucket_dof))
        for name, d in arm:
            values[S.output_index(f"{name}_position")] = float(q[d])
            values[S.output_index(f"{name}_velocity")] = float(dq[d])
        for name, d in zip(sp.wheel_joints, self.wheel_dofs, strict=True):
            values[S.output_index(f"{name}_velocity")] = float(dq[d])
        return MachineFeedback(self._stamp(), S.id, tuple(values), self._cmd_state,
                               self._cmd_sequence, tuple(self._applied))

    @property
    def _lead(self) -> np.ndarray:
        e = self.drive.p.effort_limit
        eff = np.array([e["steering"], e["boom"], e["bucket"]], float)
        return eff / np.array([2e6, 2e7, 5e6]) + 0.01

    def _apply_wheels(self, out, omega: np.ndarray) -> None:
        """Wheel torques: tractive force split evenly; service / parking brake and rolling
        resistance oppose the wheel spin. A spinning wheel gets an explicit torque (force mode,
        no added implicit damping); a wheel the brake can stop is held in velocity mode toward
        zero with its torque range [drive - resist, drive + resist] (Coulomb-like hold)."""
        r = self.robot
        n = len(self.wheel_dofs)
        rw = self.spec.wheel_radius
        t_drive = out.tractive_force / n * rw
        t_res = (out.brake_force + out.rolling_force) / n * rw
        r.set_dofs_force_range(np.full(n, t_drive - t_res), np.full(n, t_drive + t_res),
                               self.wheel_dofs)
        # hold also when the spin reversed since the last tick (an explicit brake torque
        # overshot zero, e.g. a lightly loaded wheel)
        prev = self._wheel_omega if self._wheel_omega is not None else omega
        reversed_ = np.sign(omega) * np.sign(prev) < 0
        hold = ((np.abs(omega) < WHEEL_HOLD_OMEGA) | reversed_) & (abs(t_drive) <= t_res)
        self._wheel_omega = omega.copy()
        idx = np.asarray(self.wheel_dofs)
        if hold.any():
            r.control_dofs_velocity(np.zeros(int(hold.sum())), idx[hold])
        if (~hold).any():
            torque = t_drive - t_res * np.sign(omega[~hold])
            r.control_dofs_force(torque, idx[~hold])

    def _bucket_pose(self) -> BucketPose:
        if self.kinematic:
            T = self._bucket_T()
            return BucketPose(T[:3, 3].copy(), T[:3, :3].copy())
        lk = self.robot.get_link(self.spec.bucket_link)
        return BucketPose(_np(lk.get_pos()), _quat_to_R(_np(lk.get_quat())))

    # ------------------------------------------------------------------ kinematic
    def _bucket_T(self) -> np.ndarray:
        """Kinematic variant: 4x4 world pose of the bucket link (URDF forward kinematics)."""
        return self._kin.link_T(self.spec.bucket_link)

    def _apply_kinematic(self, a: Action | None, dt: float) -> None:
        """Kinematic variant: the KinematicLoader integrates the Action over the tick (rates
        and limits as the action mode; no Action: stop, hold the implement) and puts the
        axles on the terrain."""
        t0 = time.perf_counter()
        k = self._kin
        k.action = a
        k.advance(dt, self._stamp().ns, self.terrain)
        sp = self.spec
        self.targets_log = np.array([k.v, k.q[sp.steer_joint], k.q[sp.boom_joint],
                                     k.q[sp.bucket_joint]])
        self.timing["machine"] += time.perf_counter() - t0

    def _drive_proxy(self, dt: float) -> None:
        """Bucket proxy from the last tick's pose to this one over the coming step; a pose jump
        (faster than POOL_JUMP_SPEED) carries the grains in the bucket instead (fleet)."""
        from coaria.backends.genesis_fleet import POOL_JUMP_SPEED, carry_grains
        T_now = self._bucket_T()
        T_a = self._T_prev
        if np.linalg.norm(T_now[:3, 3] - T_a[:3, 3]) > POOL_JUMP_SPEED * dt:
            self.proxy_log["tool_jumps"] += 1
            if self.grains is not None:
                self.proxy_log["carried"] += carry_grains(self.scene.sim.rigid_solver,
                                                       self.grains, self.spec.bucket, T_a, T_now)
            if self.patch is not None:  # particle patch: the held ones
                pa = BucketPose(T_a[:3, 3].copy(), T_a[:3, :3].copy())
                self.proxy_log["carried_particles"] = self.proxy_log.get(
                    "carried_particles", 0) + self.patch.carry(self._in_bucket_fn(pa), T_a,
                                                                T_now)
            T_a = T_now
        self.proxy.drive(T_a, T_now, dt)
        self._T_prev = T_now

    def _calm_cut_sink(self, dv: float, geom: BucketGeometry, pose: BucketPose) -> float:
        from coaria.backends.genesis_fleet import _calm_pose
        return self.grains.cut_sink(dv, geom, _calm_pose(pose))

    def _calm_spill_sink(self, out: float, geom: BucketGeometry, pose: BucketPose) -> float:
        from coaria.backends.genesis_fleet import _calm_pose
        return self.grains.spill_sink(out, geom, _calm_pose(pose))

    def _pose_display(self) -> None:
        """Kinematic variant: put the drawn URDF (Kinematic entity) at the machine pose."""
        k = self._kin
        T = k.base_T()
        q = k.display_q()
        names, idx = self._display_dofs
        r = self.robot
        r.set_pos(T[:3, 3])
        r.set_quat(_R_to_quat(T[:3, :3]))
        r.set_dofs_position(np.array([q.get(n, 0.0) for n in names]), idx)

    def _init_clash(self) -> None:
        """Report-only clash monitor of the loader's bucket / boom (CAD collision boxes) and of
        its body (every other link with collision geometry, the "bodies" section) against the
        truck's part boxes (docs/contacts.md); poses from the kinematic loader or the simulated
        links (a link Genesis merged into its fixed parent: that parent and the fixed offset)."""
        from coaria.robots.clearance import (
            ClashMonitor,
            body_clash_boxes,
            link_clash_boxes,
            merged_link_poses,
        )
        if self.cfg.truck is None:
            return
        s = self.spec
        urdf = s.urdf_path(Path(self.cfg.out_dir) / "urdf")
        from coaria.robots.kinematics import URDFKinematics
        kin = URDFKinematics(urdf)
        work = (s.bucket_link, kin.joints[s.boom_joint].child)
        lb = link_clash_boxes(urdf, work, spacing=0.04)
        body = body_clash_boxes(urdf, work)
        self.clash = ClashMonitor()
        self.timing.setdefault("clash", 0.0)
        if self.kinematic:
            link_T = self._kin.link_T
        else:
            def has(n: str) -> bool:
                try:
                    self.robot.get_link(n)
                except Exception:  # noqa: BLE001 - Genesis raises its own exception type
                    return False
                return True
            anchors = merged_link_poses(kin, dict.fromkeys((*lb.links, *body.links)), has)
            links = {n: (self.robot.get_link(a), off) for n, (a, off) in anchors.items()}

            def link_T(n: str) -> np.ndarray:
                lk, off = links[n]
                T = np.eye(4)
                T[:3, :3] = _quat_to_R(_np(lk.get_quat()).reshape(-1)[:4])
                T[:3, 3] = _np(lk.get_pos()).reshape(-1)[:3]
                return T @ off
        self.clash.add_machine("loader", lb, link_T)
        self.clash.add_body("loader", body, link_T)
        self.clash.add_truck("truck", self.cfg.truck, lambda: self.truck_T)

    def machine_contacts(self) -> dict | None:
        """Clash monitor summary (run report `machine_contacts`; None without a truck)."""
        return None if self.clash is None else self.clash.summary()

    def motion_summary(self) -> dict:
        """For the run report: the motion model and what it leaves out (key
        `motion`, formerly `dynamics`)."""
        if not self.kinematic:
            return {"motion": "dynamic", "terrain_reaction_fed_back": True}
        out = {"motion": "kinematic", "terrain_reaction_fed_back": False,
               "note": "machine pose set directly from the Action (genesis_fleet.KinematicLoader):"
                       " no tyre slip, no stalling; the T0 terrain reaction is "
                       "computed but not applied; grains / particles hit a bucket-plate proxy "
                       "only (not the wheels or the body)"}
        if self.proxy is not None:
            out["proxy"] = {**self.proxy.summary(), **self.proxy_log}
        return out

    def dynamics_summary(self) -> dict:
        """Deprecated alias of `motion_summary`."""
        warn_renamed("dynamics_summary", "motion_summary", "GenesisWheelLoaderBackend")
        return self.motion_summary()

    def _update_bucket_state(self) -> BucketPose:
        pose = self._bucket_pose()
        e = self.spec.bucket.edge_xz
        edge = pose.origin + pose.rotation @ np.array([e[0], 0.0, e[1]])
        dt = 1.0 / self.cfg.physics_hz
        pose.velocity = np.zeros(3) if self._prev_edge is None else (edge - self._prev_edge) / dt
        self._prev_edge = edge
        self.gt.edge_pos = edge
        return pose

    def _update_support(self) -> None:
        """Move each wheel's support box so its top face is the heightfield under the wheel.

        Batched: one read of the wheel poses and one write of the four box poses per tick."""
        if not self.patches:
            return
        solver = self.scene.sim.rigid_solver
        pos = _np(solver.get_links_pos(self.wheel_links))
        quat = _np(solver.get_links_quat(self.wheel_links))
        active, a, center, q = wheel_support_poses(self.terrain, pos, quat)
        self.gt.wheel_support_h = np.where(active, a, 0.0)
        if not active.any() and not getattr(self, "_patch_active", False):
            return
        self._patch_active = bool(active.any())
        solver.set_base_links_pos(center, self.patch_links)
        solver.set_base_links_quat(q, self.patch_links)

    def _terrain_tick(self, dt: float, relax: bool) -> BucketPose:
        t = self.terrain
        pose = self._update_bucket_state()
        if self.patch is not None:
            t_g = time.perf_counter()
            self._granular_tick(pose, dt, relax)
            self.timing["granular"] += time.perf_counter() - t_g
        rep = t.interact(self.spec.bucket, pose, dt)
        if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
            # keep slopes near the bucket at the angle of repose every tick
            t.relax_local(self.gt.edge_pos, half=3.0)
        if relax:
            t.relax(iterations=2)
            if self.truck_load is not None and self.truck_load.volume > 0:
                self._settle_truck_load()
        f = rep.force
        n = float(np.linalg.norm(f))
        if n > 0:
            # cutting force at the edge, payload weight at the profile centroid -> one wrench.
            # The clamp scales both parts by the same factor so the split stays consistent.
            scale = min(1.0, self.cfg.max_terrain_force / n)
            prof = np.asarray(self.spec.bucket.profile_xz)
            cxz = prof.mean(0)
            centroid = pose.origin + pose.rotation @ np.array([cxz[0], 0.0, cxz[1]])
            w = np.array([0.0, 0.0, -t.payload_volume * t.material.density * 9.81])
            f_cut = (f - w) * scale
            w = w * scale
            f = f * scale
            torque = np.cross(self.gt.edge_pos - pose.origin, f_cut) + \
                np.cross(centroid - pose.origin, w)
            if not self.kinematic:  # kinematic: computed, not fed back
                self.scene.sim.rigid_solver.apply_links_external_wrench(
                    force=f[None], torque=torque[None], links_idx=[self.bucket_link_idx])
        g = self.gt
        g.last = rep
        g.payload_volume = t.payload_volume
        g.payload_mass = t.payload_mass
        g.rocks_in_bucket_volume = self.grains.in_bucket_volume if self.grains else 0.0
        g.dynamic_volume = t.dynamic_volume
        g.active_rocks = int(self.grains.active.sum()) if self.grains else 0
        g.capacity = rep.capacity
        g.ground_volume, g.total_volume = t.volumes()  # one pass over the grid
        if self.truck_load is not None:
            g.truck_volume = self.truck_load.volume
            g.truck_mass = g.truck_volume * self.material.density
            g.total_volume += g.truck_volume
        g.terrain_revision = t.revision
        if self.patch is not None:
            pt = self.patch
            g.patch_state = pt.state
            g.particle_volume = pt.held_volume()
            g.particles_active = pt.n_active
            g.particles_in_bucket_volume = pt.in_bucket_volume
            g.particles_lost = pt.nonfinite + pt.stats["n_outside"]
        g.base_pos, Rb = self.base_pose()
        g.base_yaw = float(np.arctan2(Rb[1, 0], Rb[0, 0]))
        return pose

    def base_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """PRIVILEGED world position and rotation matrix of the base link (ground truth)."""
        if self.kinematic:
            T = self._kin.base_T()
            return T[:3, 3].copy(), T[:3, :3].copy()
        return _np(self.robot.get_pos()), _quat_to_R(_np(self.robot.get_quat()))

    def _settle_truck_load(self) -> None:
        """Relax the bed load; what stands above a wall top (+ repose slope) falls over the wall
        onto the terrain just outside it (ledger: bed -> terrain, exact)."""
        sp = self.cfg.truck
        pts, vols = self.truck_load.settle(
            iterations=3, rate=0.3, offset=sp.outer_half_width - sp.bed_y[1] + RIM_SPILL_RADIUS)
        if len(vols):
            T = self.truck_T
            w = pts @ T[:2, :2].T + T[:2, 3]
            for (x, y), v in zip(w, vols):
                self.terrain.deposit_cone(float(x), float(y), float(v), radius=RIM_SPILL_RADIUS)
            self.gt.truck_rim_overflow += float(vols.sum())

    # ------------------------------------------------------------------ particle patch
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

    def granular_check(self) -> list[str]:
        """Patch ledger invariant (privileged, measurement): [] when it holds."""
        return [] if self.patch is None else self.patch.check(self.terrain)

    def _display_terrain(self):
        """Terrain as display / sensor consumers see it: T0 with the particle overlay."""
        if self.patch is None:
            return self.terrain
        from coaria.terrain.granular import OverlayTerrainView
        return OverlayTerrainView(self.terrain, self.patch)

    def _spill_sink(self, out: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Terrain spill hook with a truck: the part of the spill whose fall line (straight down
        from the cutting edge, sampled across the bucket width) lies over the bed goes into the
        bed load; the rest falls onto the terrain (rigid rocks only away from the truck)."""
        R, o = pose.rotation, pose.origin
        e = o + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
        half = R @ np.array([0.0, geom.width / 2 - 0.15, 0.0])
        n = 16
        s_ = (np.arange(n) + 0.5) / n
        pts = (e - half)[None] + s_[:, None] * (2 * half)[None]
        Tinv = np.linalg.inv(self.truck_T)
        loc = pts @ Tinv[:3, :3].T + Tinv[:3, 3]
        vl = self.truck_load
        inside = np.array([vl.inside(q, margin=0.05) for q in loc]) & (loc[:, 2] > vl.floor)
        taken = 0.0
        if inside.any():
            taken = out * float(inside.mean())
            idx = np.flatnonzero(inside)
            vl.add_segment(loc[idx[0], :2], loc[idx[-1], :2], taken)
        # missed the bed but over / next to the truck: count as side spill (falls to the ground)
        sp = self.cfg.truck
        near = (np.abs(loc[:, 0]) < sp.bed_x[1] + 1.5) & (np.abs(loc[:, 1]) < sp.bed_y[1] + 1.0)
        miss = near & ~inside
        if miss.any():
            self.gt.truck_side_spill += out * float(miss.mean())
        if self.grains is not None and not near.any():
            if self.kinematic:
                taken += self._calm_spill_sink(out - taken, geom, pose)
            else:
                taken += self.grains.spill_sink(out - taken, geom, pose)
        return taken

    def _grain_to_bed(self, p: np.ndarray, vol: float) -> bool:
        """GrainPool.vessel_sink with a truck: a grain that came to rest / landed over the bed,
        above its floor, goes into the bed load instead of the terrain under the truck."""
        T = self.truck_T
        loc = T[:3, :3].T @ (np.asarray(p, float) - T[:3, 3])
        vl = self.truck_load
        if not (vl.inside(loc) and loc[2] > vl.floor - 0.05):
            return False
        vl.add(loc[:2], vol)
        return True

    # ------------------------------------------------------------------ visualisation
    def _need_vis(self) -> bool:
        return self.vis is not None

    def _draw(self, force: bool = False) -> None:
        if self.vis is not None:
            if self.kinematic:
                self._pose_display()
            self.vis.draw(self.terrain, self._bucket_pose(), self.truck_load,
                          self._tick / self.cfg.physics_hz, force)

    def _camera_poses(self) -> dict:
        if self.kinematic:
            p, R = self.base_pose()
            return camera_poses(self.cfg, p, R, self._bucket_pose().origin)
        r = self.robot
        return camera_poses(self.cfg, _np(r.get_pos()), _quat_to_R(_np(r.get_quat())),
                            self._bucket_pose().origin)

    def _render_cameras(self) -> None:
        if self.vis is None or not self.vis.cams:
            return
        stamp = self._stamp()
        t_cap = time.perf_counter()
        if self.grains is not None:
            self.grains.show_active()
        if self.cfg.render_mode == "deferred":
            self.flush_render()  # the images of the previous camera tick (GPU done by now)
            now = self.vis.render_submit(self._camera_poses())
            self._deferred = (stamp, t_cap)
            self._take_frames(now, stamp, t_cap)  # reads that cannot be deferred (depth)
            return
        self._take_frames(self.vis.render(self._camera_poses()), stamp, t_cap)

    def _take_frames(self, frames: dict, stamp: Stamp, t_cap: float) -> None:
        depths = self._take_depths(frames)
        for name, rgb in frames.items():
            self._frames[name] = (rgb, stamp)
            if self._drain is not None:
                # the renderer may reuse its output buffer (unverified): a drained frame is
                # detached by a copy, so the consumer owns it (counted in drain_copy_s)
                t = time.perf_counter()
                own = rgb.copy()
                self.drain_copy_s += time.perf_counter() - t
                self._push_drain(name, own, stamp, t_cap, depths.get(name))

    def _take_depths(self, frames: dict) -> dict:
        """The depth images read with `frames` in this process (sync / deferred):
        new arrays from `CameraPipeline` (`depth_from_render` copies the renderer's buffer)."""
        pipe = getattr(self.vis, "pipe", None)
        if pipe is None or not pipe.depth:
            return {}
        out = {}
        for name in frames:
            if name in pipe.depth:
                d = pipe.take_depth(name)
                if d is not None:
                    out[name] = d
        return out

    # ------------------------------------------------------------------ async rendering
    def _snapshot(self, force: bool = False) -> dict:
        """State the render worker needs for one frame (no Genesis objects)."""
        r = self.robot
        if self.kinematic:
            self._pose_display()  # the worker sets the same free-base qpos
        # particle patch: the worker has no particle solver, it draws the overlay heightfield
        t = self._display_terrain()
        if force or t.revision != self._sent_terrain_rev:
            self._renderer.height[...] = t.height  # worker is idle: it does not read it now
            self._sent_terrain_rev = t.revision
        rocks = None
        if self.grains is not None:
            solver = self.scene.sim.rigid_solver
            rocks = (_np(solver.get_links_pos(self.grains.links)),
                     _np(solver.get_links_quat(self.grains.links)), self.grains.active.copy())
        truck = None
        vl = self.truck_load
        if vl is not None and (force or vl.hf.revision != self._sent_truck_rev):
            truck = (vl.hf.revision, vl.hf.height.copy())
            self._sent_truck_rev = vl.hf.revision
        bp = self._bucket_pose()
        stamp = self._stamp()
        return {"stamp_ns": stamp.ns, "epoch": stamp.epoch, "now": self._tick / self.cfg.physics_hz,
                "qpos": _np(r.get_qpos()), "grains": rocks, "terrain_rev": t.revision,
                "payload_volume": t.payload_volume, "bucket": (bp.rotation, bp.origin),
                "truck": truck, "cams": self._camera_poses(), "force": force}

    def _render_async(self) -> None:
        r = self._renderer
        self._accept(r.poll())
        if r.busy:
            if not self.cfg.render_wait:
                r.stats["skipped"] += 1  # realtime: latest wins, this camera tick is dropped
                return
            self._accept(r.wait())  # lockstep: explicit wait, no frame lost
        r.submit(self._snapshot())

    # ------------------------------------------------------------------ LiDAR
    def _lidar_tick(self) -> None:
        """After a physics tick: start the scans due now (heights copied, base-link pose read
        once), hand over the finished ones."""
        lid = self._lidar
        if lid.due(self._tick):
            p, R = self.base_pose()
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = R, p
            lid.capture(self._stamp(), self._display_terrain(), {"base": T},
                        objects=None if lid.objects == "off" else self._lidar_objects)
        lid.poll()

    def _lidar_objects_setup(self, urdf: Path) -> None:
        """lidar_objects, once after the build: the static truck mesh
        and, for "all", the visual link meshes of the URDF the scene loaded with the
        Genesis dofs of their joints (dynamic; wheels turn with their dofs)."""
        c = self.cfg
        if c.truck is not None:
            self._lidar_truck = lidar_truck_mesh(c.truck, self.truck_T)
        if c.lidar_objects == "all":
            from coaria.rendering.lidar_mesh import LinkMeshes
            lb = self._lidar_links = LinkMeshes(urdf)
            moving = ("revolute", "prismatic", "continuous")
            if not self.kinematic:
                want = {n for n, j in lb.joints.items()
                        if j["type"] in moving and j["mimic"] is None}
                dofs = [(j.name, j.dofs_idx_local[0]) for j in self.robot.joints
                        if j.n_dofs == 1 and j.name in want]
                self._lidar_dofs = ([n for n, _ in dofs], [i for _, i in dofs])

    def _lidar_objects(self):
        """Snapshot of the bodies the LiDAR sees (physics thread, at the LiDAR tick): rendering
        input only, never an observation."""
        from coaria.rendering.lidar_objects import LidarObjects, concat, vessel_field
        parts = []
        if self._lidar_truck is not None:
            parts.append(self._lidar_truck)
            if self.truck_load is not None:
                parts.append(vessel_field(self.truck_load, self.truck_T))
        lb = self._lidar_links
        if lb is not None:
            if self.kinematic:
                parts.append(LidarObjects(meshes=(lb.world(self._kin.q, self._kin.base_T()),)))
            else:
                p, R = self.base_pose()
                T = np.eye(4)
                T[:3, :3], T[:3, 3] = R, p
                names, idx = self._lidar_dofs
                q = {}
                if idx:
                    q = dict(zip(names, (float(v) for v in
                                         _np(self.robot.get_dofs_position(idx))), strict=True))
                parts.append(LidarObjects(meshes=(lb.world(q, T),)))
        if self.grains is not None:
            parts.append(pool_spheres(self.grains))
        return concat(*parts)

    def _require_lidar(self):
        if self._lidar is None:
            raise ValueError("no LiDAR configured (GenesisWLConfig.lidars)")
        return self._lidar

    def enable_lidar_drain(self, maxlen: int = 16) -> None:
        """Keep every cloud from now on for `drain_lidar()`. Bounded: when full the oldest is
        dropped and counted in `lidar_drain_dropped`. Callable before `connect()`."""
        self._require_lidar().enable_drain(maxlen)

    def enable_lidar_debug(self, maxlen: int = 16) -> None:
        """Debug hit labels per point from the next scan on
        (`LidarProducer.enable_debug`): rendering / test ground truth, never an observation."""
        self._require_lidar().enable_debug(maxlen)

    def drain_lidar_debug(self) -> list:
        """`LidarDebug` records (labels, object names, sensor world pose) of the clouds handed
        over since the last call. Empty without LiDAR or before `enable_lidar_debug`."""
        return [] if self._lidar is None else self._lidar.drain_debug()

    def drain_lidar(self) -> list[tuple[SensorFrame, float]]:
        """Clouds finished since the last call, in acquisition order: (SensorFrame
        "lidar_<n>", xyzi float32 (M, 4) in the LiDAR frame, read-only; perf_counter of the
        capture). Empty without LiDAR or before `enable_lidar_drain`."""
        return [] if self._lidar is None else self._lidar.drain()

    def flush_lidar(self) -> int:
        """Wait for the scans in flight and hand them over in this epoch (before a reset or at
        the end of a run). Returns the clouds handed over (0 without LiDAR)."""
        return 0 if self._lidar is None else self._lidar.flush()

    def _rear_offset(self) -> np.ndarray:
        """Base-link origin -> rear_body logical origin (ground under the rear axle), in the
        base-link frame. Physical and connected: the value the machine I/O taps and the camera
        extrinsics use (measured at the reset pose). Otherwise (kinematic, or before
        `connect()`): the same quantity from the URDF at q = 0 (rear wheel joint origins,
        minus the wheel radius; with a wheel suspension it ignores the static compression)."""
        if not self.kinematic and self._connected:
            t = self._taps_setup()
            if t["idx"][0] != 0:
                raise ValueError("LiDAR extrinsics: the rear body is not the base link "
                                 "(the mount is not static in rear_body)")
            return np.asarray(t["rear_offset"], dtype=float)
        if self._lidar_rear_off is None:
            if self._kin is not None:
                kin = self._kin.kin
            else:
                from coaria.robots.kinematics import URDFKinematics
                kin = URDFKinematics(self.spec.urdf_path(Path(self.cfg.out_dir) / "urdf"))
            pos = [kin.link_transform(kin.joints[j].child, {})[:3, 3]
                   for j in self.spec.wheel_joints[:2]]
            off = np.mean(pos, axis=0)
            off[2] -= self.spec.wheel_radius
            self._lidar_rear_off = off
        return self._lidar_rear_off

    def lidar_extrinsics(self) -> dict[str, dict]:
        """Static LiDAR mounts {name: {"parent": "rear_body", "T": 4x4 LiDAR frame in the
        rear_body logical frame (ground under the rear axle)}}, as `camera_extrinsics`. The
        extrinsic a real machine calibrates, not ground truth. Callable before connect (then
        from the URDF, see `_rear_offset`)."""
        if self._lidar is None:
            return {}
        D = np.eye(4)
        D[:3, 3] = -self._rear_offset()
        return self._lidar.extrinsics(lambda p: "rear_body", lambda p: D)

    @property
    def lidar_skipped(self) -> int:
        return 0 if self._lidar is None else self._lidar.skipped

    @property
    def lidar_drain_dropped(self) -> int:
        return 0 if self._lidar is None else self._lidar.drain_dropped

    @property
    def lidar_reset_dropped(self) -> int:
        return 0 if self._lidar is None else self._lidar.reset_dropped

    def lidar_stats(self) -> dict:
        """Producer counters (submitted, skipped, delivered, dropped, physics-thread
        capture time); {} without LiDAR."""
        return {} if self._lidar is None else self._lidar.stats()

    def _accept(self, result) -> None:
        if result is None:
            return
        frames, stamp_ns, epoch = result
        if epoch != self._epoch:
            return
        stamp = Stamp(stamp_ns, ClockDomain.SIM, epoch)
        t_cap = self._renderer.last_submit_t if self._renderer is not None else 0.0
        depths = self._renderer.take_depths() if self._renderer is not None else {}
        for name, rgb in frames.items():
            self._frames[name] = (rgb, stamp)
            if self._drain is not None:
                # poll() handed over fresh copies, never written again: no further copy
                self._push_drain(name, rgb, stamp, t_cap, depths.get(name))

    # ------------------------------------------------------------------ frame hand-over
    def flush_render(self) -> int:
        """Wait for the frame still being rendered (async; deferred: read it back) and accept
        it in its epoch (into `observe()` and the drain). Async and deferred rendering return
        a frame one render late, so the
        frame of the last camera tick before a reset or the end of a run would otherwise never
        come back; the lockstep bridge calls this before a reset and at stop. Returns the
        number of frames accepted (0: nothing in flight, sync rendering)."""
        if self._deferred is not None:
            stamp, t_cap = self._deferred
            self._deferred = None
            frames = self.vis.render_collect()
            if stamp.epoch != self._epoch:
                self._take_depths(frames)  # dropped with their colour images
                return 0
            self._take_frames(frames, stamp, t_cap)
            return len(frames)
        r = self._renderer
        if r is None or not r.busy:
            return 0
        res = r.wait()
        if res is None or res[2] != self._epoch:
            return 0
        self._accept(res)
        return len(res[0])

    def camera_extrinsics(self) -> dict[str, dict]:
        """Static mounts of the body-fixed cameras: {cam: {"parent": "rear_body", "T": 4x4
        optical frame (`camera_<cam>_optical`) in the rear_body logical frame (machine I/O,
        ground under the rear axle)}}. The extrinsic a real machine calibrates, not ground
        truth. Only the ego camera on its mount; world-fixed / tracking presets have none."""
        from coaria.rendering.ego_camera import optical_T
        c = self.cfg
        self._require()
        if EGO_CAMERA not in c.cameras or EGO_CAMERA in c.camera_fixed:
            return {}
        m = ego_mount(c.model, c.ego_mount)
        t = self._taps_setup()
        if m.parent != "base" or t["idx"][0] != 0:
            return {}  # the mount's parent is not the rear body: not static in rear_body
        r = self.robot
        T_base = np.eye(4)
        T_base[:3, :3] = _quat_to_R(_np(r.get_quat()))
        T_base[:3, 3] = _np(r.get_pos())
        T_rb = np.eye(4)  # rear_body logical frame in the world (rear link + offset)
        T_rb[:3, :3] = _quat_to_R(_np(r.get_links_quat(t["idx"][:1]))[0])
        T_rb[:3, 3] = _np(r.get_links_pos(t["idx"][:1]))[0] + T_rb[:3, :3] @ t["rear_offset"]
        return {EGO_CAMERA: {"parent": "rear_body",
                             "T": np.linalg.inv(T_rb) @ T_base @ optical_T(m)}}

    def _push_drain(self, name: str, rgb: np.ndarray, stamp: Stamp, t_cap: float,
                    depth: np.ndarray | None = None) -> None:
        d = self._drain
        if len(d) >= d.maxlen:
            self.drain_dropped += 1  # deque(maxlen) drops the oldest on append
        d.append((SensorFrame(f"camera_{name}", stamp, f"camera_{name}_optical", "rgb8",
                              rgb.shape, "uint8", "cpu", rgb), t_cap))
        if depth is not None:  # right after its colour frame, same stamp
            from coaria.rendering.depth_image import depth_sensor_frame
            if len(d) >= d.maxlen:
                self.drain_dropped += 1
            d.append((depth_sensor_frame(name, stamp, depth), t_cap))

    def enable_frame_drain(self, maxlen: int = 64) -> None:
        """Keep every camera frame accepted from now on (also those of a multi-tick step,
        which `observe()` would overwrite) for `drain_frames()`. Bounded: when full the oldest
        is dropped and counted in `drain_dropped`. Callable before `connect()` (then the frame
        rendered by the reset is kept as well)."""
        if maxlen < 1:
            raise ValueError("maxlen must be >= 1")
        self._drain = deque(maxlen=maxlen)

    def drain_frames(self) -> list[tuple[SensorFrame, float]]:
        """Frames accepted since the last call, in acquisition order, with the
        `time.perf_counter()` of their capture start (async: snapshot submit; sync: render
        start). Ownership passes to the caller: the backend never writes these arrays again.
        Empty unless `enable_frame_drain` was called."""
        d = self._drain
        if not d:
            return []
        out = list(d)
        d.clear()
        return out

    def camera_intrinsics(self) -> dict[str, dict]:
        """Per configured camera: {"K": 3x3 pinhole intrinsics, "res": (w, h), "vfov_deg",
        "frame_id"}. Undistorted pinhole from the vertical field of view (ego: its mount;
        other presets: DEFAULT_FOV). Fail closed (`coaria.rendering.quality.pinhole_refusal`):
        raises ValueError with render_randomize (sensor model sampled per camera) or a render
        quality whose camera model distorts the geometry (quality "camera", either renderer: k1 / k2 /
        chromatic aberration, not describable as plumb_bob)."""
        from coaria.rendering.ego_camera import pinhole_K
        c = self.cfg
        from coaria.backends.render_setup import quality_of
        from coaria.rendering.quality import pinhole_refusal
        q = quality_of(c)
        reason = pinhole_refusal(q)
        if reason is not None:  # fail closed: never describe warped images as a pinhole
            hint = "" if q.randomize else ", or the render_overrides camera_model=mild|none"
            raise ValueError(f"camera_intrinsics: {reason}{hint}")
        out = {}
        for name in c.cameras:
            vfov = camera_fov(c, name)
            out[name] = {"K": pinhole_K(vfov, c.camera_res), "res": tuple(c.camera_res),
                         "vfov_deg": float(vfov), "frame_id": f"camera_{name}_optical"}
        return out

    def render_stats(self) -> dict | None:
        """Render worker statistics (async), also kept after disconnect."""
        if self._renderer is not None:
            return self._renderer.summary()
        return getattr(self, "render_summary", None)

    def ground_truth(self) -> GroundTruth:
        return replace(self.gt)


# old names (S4), resolved with a DeprecationWarning
__getattr__ = module_aliases(globals(), {"RockPool": "GrainPool",
                                         "resolve_rock_pool": "resolve_grain_pool",
                                         "DEFAULT_ROCK_POOL": "DEFAULT_GRAIN_POOL",
                                         "rock_settle_mask": "grain_settle_mask",
                                         "DYNAMICS": "MOTIONS"})  # S4
