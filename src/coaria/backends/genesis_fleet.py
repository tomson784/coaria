"""Several machines working on one shared T0 terrain, rendered in one Genesis scene: the
excavator and the wheel loader are kinematic, the dump trucks are Genesis rigid bodies.

Demo of a coordinated loading operation (demo data, not site data):
- an excavator (`cad_backhoe` by default) digs a pile and loads dump truck A parked beside it,
- a wheel loader (`cad_wl`) loads dump truck B from another pile (V pattern),
- both trucks (`cad_truck`) drive in, wait while being loaded and drive away when their loader
  reports the last pass.

Machines:
- excavator: `SiteSimulator` (kinematic) with the terrain replaced by the shared
  one; drawn as a Genesis Kinematic entity (no physics, no collision),
- wheel loader: `KinematicLoader` below (articulated-frame kinematics, same contract
  Observation / Action as the Genesis wheel-loader backend, so the same `TruckLoadingPolicy`
  drives it; the dynamic loader of `genesis_wl` is NOT used here); Kinematic entity as well,
- dump trucks: `DumpTruck`, rigid bodies in the Genesis rigid solver (chassis boxes and six rigid
  wheels, each on a prismatic spring-damper suspension, `coaria.robots.dump_truck.Suspension`)
  driven by wheel velocity along their route (skid steering by the left / right speed
  difference; the wheels move the truck through contact friction). They collide with the
  ground and the quarry walls (static heightfield of the same field as the scenery mesh), so a
  truck can no longer drive through a wall. The bed load is a `VesselLoad` moving with the
  truck; its mass is put on the truck's `payload` link (`DumpTruck.update_payload`).

Shared terrain, per-tool state: `HeightfieldTerrain` keeps one payload / filter state; each
tool's state is swapped in before its tick (`_ToolSlot`). The spill hook routes material that
falls over a truck bed into that truck's load (same rule as `genesis_wl._spill_sink`).

Rigid grain pool (T1; default for every material with a `GrainSpec`,
`FleetConfig.grain_pool=0` = T0 only): one `genesis_wl.GrainPool` shared by both tools. Each tool
gets a MeshSet proxy of its bucket plates (`genesis_tool_proxy.ToolProxy`, driven from the
kinematic tool pose every physics tick; the display URDFs stay collision-free); the
grains collide with the proxies, the quarry collision heightfield and the trucks. A grain
belongs to the tool that cut / spilled it (`GrainPool.owner`): settled in that bucket it joins
the tool's payload, at rest in a truck bed it joins that truck's load, elsewhere the terrain.
No pool while a tool uses particles (`granular` with tool "cut" or "region").
Coordination ("truck in place", "last pass done") is a dispatch signal between the machines,
not ground truth in the policy input.

Dynamic variant (`FleetConfig.motion="dynamic"`, CAD models): the excavator is
`site_physical.PhysicalSiteCrawler` (cad_backhoe roller crawler) and the loader
`fleet_physical.PhysicalLoader` (genesis_wl's physical wheel loader), both in this scene; their
commands, terrain interaction (pose of the last step) and resisting tool reactions are set before
the shared scene step and their state is read after it. The grains hit the loader's hollow
bucket itself (no loader proxy). The kinematic default is unchanged. With particles
the physical loader's hollow bucket (and body) couples with them too (no proxy, as
genesis_wl's physical dig); the excavator's MeshSet proxy is driven from the simulated tool
pose with the twist of the last tick (`tool_plates.extrapolate_pose`), the crawler itself does
not couple.
"""
from __future__ import annotations

import math
import time
import warnings
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from coaria.backends import gl_context, marker_inplace
from coaria.backends.genesis_site import Pile, SiteConfig, SiteSimulator, _rot_y, _rot_z
from coaria.backends.genesis_wl import (
    GrainPool,
    _disable_marker_xray,
    _np,
    _quat_to_R,
    _R_to_quat,
    _write_atomic,
    resolve_pool_size,
)
from coaria.backends.render_setup import (
    CameraFrames,
    CameraPipeline,
    camera_kwargs,
    make_mirror,
    quality_of,
    render_res,
    scene_kwargs,
    vis_options,
)
from coaria.backends.wl_visuals import payload_heap, payload_same
from coaria.core.contracts import Action, ClockDomain, Observation, RobotState, Stamp
from coaria.core.naming import (
    GRAIN_POOL_FIELDS,
    LEGACY_MOTION,
    normalize_motion,
    renamed_fields,
    render_fields,
    warn_renamed,
)
from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD
from coaria.policies.site_scripts import ExcavatorDigPolicy, ExcavatorScenario
from coaria.policies.truck_loading import LoaderGeometry, LoadingParams, TruckLoadingPolicy
from coaria.rendering.ego_camera import ego_pose
from coaria.rendering.shading import fractal_noise, terrain_tile_colors
from coaria.robots.camera_mounts import ego_mount
from coaria.robots.clearance import TruckSite
from coaria.robots.dump_truck import (
    DEFAULT_SUSPENSION,
    TRUCKS,
    DumpTruckSpec,
    Suspension,
    pose_matrix,
    suspension_params,
    truck_urdf,
)
from coaria.robots.kinematics import URDFKinematics
from coaria.robots.site_machines import site_machine
from coaria.robots.wheel_loader import MODELS
from coaria.robots.wheel_suspension import SUFFIX as SUSP_SUFFIX
from coaria.robots.wheel_suspension import add_wheel_suspension, wheel_mount
from coaria.terrain.heightfield import MATERIALS, BucketGeometry, BucketPose, HeightfieldTerrain
from coaria.terrain.vessel import RIM_SPILL_RADIUS, VesselLoad


# ---------------------------------------------------------------------------- shared terrain
class _ToolSlot:
    """Per-tool interaction state of a shared HeightfieldTerrain (payload, filters, blocking)."""

    def __init__(self) -> None:
        self.payload_volume = 0.0
        self.depth_filtered = 0.0
        self.surcharge_filtered = 0.0
        self.blocked = None
        self.sweep_dir = None  # HeightfieldTerrain.sweep_dir (the bucket's last motion)
        self.blade_v = None  # HeightfieldTerrain.blade_v (a blade's low-passed velocity)
        self.shove_hold = False  # HeightfieldTerrain.shove_hold
        self.shove_blocked = None  # HeightfieldTerrain.shove_blocked

    def swap_in(self, t: HeightfieldTerrain) -> None:
        t.payload_volume = self.payload_volume
        t.depth_filtered = self.depth_filtered
        t.surcharge_filtered = self.surcharge_filtered
        t.blocked = self.blocked
        t.sweep_dir = self.sweep_dir
        t.blade_v = self.blade_v
        t.shove_hold = self.shove_hold
        t.shove_blocked = self.shove_blocked

    def swap_out(self, t: HeightfieldTerrain) -> None:
        self.payload_volume = t.payload_volume
        self.depth_filtered = t.depth_filtered
        self.surcharge_filtered = t.surcharge_filtered
        self.blocked = t.blocked
        self.sweep_dir = getattr(t, "sweep_dir", None)
        self.blade_v = getattr(t, "blade_v", None)
        self.shove_hold = getattr(t, "shove_hold", False)
        self.shove_blocked = getattr(t, "shove_blocked", None)
        t.payload_volume = 0.0
        t.blocked = None
        t.sweep_dir = None
        t.blade_v = None
        t.shove_hold = False
        t.shove_blocked = None


def truck_spill_sink(trucks: list, material, stats: dict, grains=None):
    """Terrain spill hook: the part of a spill whose fall line (straight down from the cutting
    edge, sampled across the bucket width) lies over a truck bed goes into that bed's load.
    `grains`: optional spill hook of a rigid grain pool (`GrainPool.spill_sink`), offered the
    rest of the spill when no truck is near (the rule of `genesis_wl._spill_sink`)."""
    def sink(out: float, geom: BucketGeometry, pose: BucketPose) -> float:
        R, o = pose.rotation, pose.origin
        e = o + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
        half = R @ np.array([0.0, geom.width / 2 - 0.15, 0.0])
        s_ = (np.arange(16) + 0.5) / 16
        pts = (e - half)[None] + s_[:, None] * (2 * half)[None]
        taken = 0.0
        near_any = False
        for tr in trucks:
            Tinv = np.linalg.inv(tr.T)
            loc = pts @ Tinv[:3, :3].T + Tinv[:3, 3]
            vl = tr.load
            inside = np.array([vl.inside(q, margin=0.05) for q in loc]) & (loc[:, 2] > vl.floor)
            if inside.any():
                part = (out - taken) * float(inside.mean())
                idx = np.flatnonzero(inside)
                vl.add_segment(loc[idx[0], :2], loc[idx[-1], :2], part)
                taken += part
            sp = tr.spec
            near = (np.abs(loc[:, 0]) < sp.bed_x[1] + 1.5) & (np.abs(loc[:, 1]) < sp.bed_y[1] + 1.0)
            near_any |= bool(near.any())
            miss = near & ~inside
            if miss.any():
                stats["side_spill"] = stats.get("side_spill", 0.0) + out * float(miss.mean())
        if grains is not None and not near_any:
            taken += grains(out - taken, geom, pose)
        return taken
    return sink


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


# ---------------------------------------------------------------------------- dump truck
# CAD truck wheel links in the order of the simulated truck's wheels (spec.axles_x: front,
# first rear, second rear; left, right)
CAD_TRUCK_WHEELS = tuple(f"wheel_{a}_{s}" for a in ("front", "rear1", "rear2")
                         for s in ("left", "right"))


@dataclass
class TruckRoute:
    """Straight approach to the loading spot (bed centre `park`, heading `yaw`), then straight on
    to leave. `approach` / `leave`: distances (m) before / after the spot. reverse_in: the truck
    backs in to the spot (it starts `approach` m ahead of it, on the side it leaves to), then
    drives off forward."""
    park: tuple[float, float]
    yaw: float
    approach: float = 30.0
    leave: float = 20.0  # inside the quarry pit (the scenery wall is beyond)
    reverse_in: bool = False
    max_speed: float = 4.0  # m/s (about 14 km/h on site)
    accel: float = 1.0  # m/s^2
    decel: float = 0.8  # m/s^2


class DumpTruck:
    """Generic dump truck as a rigid body (chassis + six rigid wheels on independent
    spring-damper suspension, no steering linkage)
    driven along its route by wheel velocity; heading is held by a left / right wheel-speed
    difference (skid steering of the straight route).

    phases: "approach" -> "parked" (until `depart()`) -> "leave" -> "gone" (stopped at the end of
    the route, or blocked: less than 0.5 m progress in `blocked_time` s, e.g. against a wall)."""

    blocked_time = 3.0

    def __init__(self, name: str, spec: DumpTruckSpec, route: TruckRoute, material,
                 suspension: Suspension | None = DEFAULT_SUSPENSION) -> None:
        self.name, self.spec, self.route, self.material = name, spec, route, material
        self.suspension = suspension
        self.entity = None
        self.reset()

    def start_pose(self) -> np.ndarray:
        r = self.route
        a = -r.approach if r.reverse_in else r.approach
        return pose_matrix(r.park[0] - a * math.cos(r.yaw), r.park[1] - a * math.sin(r.yaw),
                           r.yaw)

    def reset(self) -> None:
        self.v_cmd = 0.0
        self.phase = "approach"
        self.load = VesselLoad(self.spec.bed_box, self.material,
                               wall_heights=self.spec.wall_heights)
        self.log: list[tuple[float, str]] = []
        self._stuck = 0.0
        self._stuck_ref = None  # (t, s) where the last 0.5 m of progress started
        self._T = self.start_pose()
        if self.entity is not None:
            self._place_at_start()

    # -- physics binding
    def attach(self, entity) -> None:
        self.entity = entity
        self.wheel_dofs = [entity.get_joint(f"wheel_{k}_{side}").dofs_idx_local[0]
                           for k in range(len(self.spec.axles_x)) for side in ("left", "right")]
        # wheel links (local indices, same order as wheel_dofs): for reading their contact forces
        self.wheel_links = [entity.get_link(f"wheel_{k}_{side}").idx_local
                            for k in range(len(self.spec.axles_x)) for side in ("left", "right")]
        n = len(self.wheel_dofs)
        entity.set_dofs_kv(np.full(n, 2.0e4), self.wheel_dofs)
        # traction / braking torque per wheel (provisional: about 0.35 g on the empty truck)
        entity.set_dofs_force_range(np.full(n, -1.6e4), np.full(n, 1.6e4), self.wheel_dofs)
        # suspension springs (rest at q = 0; damping comes from the URDF), if the URDF has them
        names = {j.name for j in entity.joints}
        self.susp_dofs = []
        if "susp_0_left" in names:
            sp = suspension_params(self.spec, self.suspension)
            self.susp_dofs = [entity.get_joint(f"susp_{k}_{side}").dofs_idx_local[0]
                              for k in range(len(self.spec.axles_x)) for side in ("left", "right")]
            entity.set_dofs_stiffness(np.array([sp[k]["k"] for k in range(len(sp))
                                                for _ in range(2)]), self.susp_dofs)
        self._payload_link = (entity.get_link("payload").idx_local
                              if "payload" in {lk.name for lk in entity.links} else None)
        self._payload_mass = None
        self._place_at_start()

    def _place_at_start(self) -> None:
        T = self.start_pose()
        if self.susp_dofs:  # start near the static compression (design ride height)
            sp = suspension_params(self.spec, self.suspension)
            self.entity.set_dofs_position(np.array([sp[k]["offset"] for k in range(len(sp))
                                                    for _ in range(2)]), self.susp_dofs)
        self.entity.set_pos(T[:3, 3] + np.array([0.0, 0.0, 0.02]))
        self.entity.set_quat(_R_to_quat(T[:3, :3]))
        self.entity.zero_all_dofs_velocity()
        self._T = T

    def update_payload(self, min_change: float = 50.0) -> None:
        """Bed load onto the `payload` link (when its mass changed by `min_change` kg or more):
        mass, centre of mass at the load centroid (`VesselLoad.centroid`, so an uneven load
        shifts the axle loads), box inertia of the bed footprint about it."""
        if self.entity is None or self._payload_link is None:
            return
        m = max(1.0, self.load.volume * self.material.density)
        if self._payload_mass is not None and abs(m - self._payload_mass) < min_change:
            return
        (x0, x1), (y0, y1), _ = self.spec.bed_box
        a, b, c = x1 - x0, y1 - y0, 0.6
        inertia = np.diag([m * (b * b + c * c), m * (a * a + c * c), m * (a * a + b * b)]) / 12
        # payload link frame: (suspension.payload_x, 0, floor_z + 0.35) in the truck frame
        px = self.suspension.payload_x if self.suspension else 0.0
        com = self.load.centroid() - np.array([px, 0.0, self.spec.floor_z + 0.35])
        self.entity.set_links_mass(np.array([m]), [self._payload_link])
        self.entity.set_links_COM(com[None], [self._payload_link])
        self.entity.set_links_inertia(inertia[None], [self._payload_link])
        self._payload_mass = m
        self.payload_com = com

    def sync(self) -> None:
        """Read the rigid-body pose (after a physics step)."""
        p = _np(self.entity.get_pos())
        self._T = np.eye(4)
        self._T[:3, :3] = _quat_to_R(_np(self.entity.get_quat()))
        self._T[:3, 3] = p

    @property
    def T(self) -> np.ndarray:
        return self._T

    @property
    def parked(self) -> bool:
        return self.phase == "parked"

    def depart(self, t: float) -> None:
        if self.phase == "parked":
            self._goto("leave", t)

    def _goto(self, phase: str, t: float) -> None:
        self.phase = phase
        self.log.append((round(t, 2), phase))

    def route_coords(self) -> tuple[float, float, float]:
        """(s along the route from the loading spot, lateral offset, heading error)."""
        r = self.route
        d = np.array([math.cos(r.yaw), math.sin(r.yaw)])
        rel = self._T[:2, 3] - np.asarray(r.park)
        yaw = math.atan2(self._T[1, 0], self._T[0, 0])
        dyaw = (yaw - r.yaw + math.pi) % (2 * math.pi) - math.pi
        return float(rel @ d), float(d[0] * rel[1] - d[1] * rel[0]), dyaw

    def tick(self, dt: float, t: float) -> None:
        """Wheel-velocity command for the next physics step."""
        r = self.route
        self.update_payload()
        s, lat, dyaw = self.route_coords()
        if self.phase == "approach" and r.reverse_in:
            v_t = -min(r.max_speed, math.sqrt(max(2 * r.decel * max(s, 0.0), 0.0)))
        elif self.phase == "approach":
            v_t = min(r.max_speed, math.sqrt(max(2 * r.decel * max(-s, 0.0), 0.0)))
        elif self.phase == "leave":
            v_t = r.max_speed
        else:
            v_t = 0.0
        if self.v_cmd < 0.0 or v_t < 0.0:  # backing in: accel / decel mirrored
            self.v_cmd += float(np.clip(v_t - self.v_cmd, -r.accel * dt, r.decel * dt * 1.5))
        else:
            self.v_cmd += float(np.clip(v_t - self.v_cmd, -r.decel * dt * 1.5, r.accel * dt))
        if self.phase == "approach" and (s <= 0.05 if r.reverse_in else s >= -0.05):
            self.v_cmd = 0.0
            self._goto("parked", t)
        elif self.phase == "leave":
            if s >= r.leave:
                self.v_cmd = 0.0
                self._goto("gone", t)
            else:  # against a wall or another obstacle: give up after a while
                # progress along the route over the last `blocked_time` s (robust to the
                # chassis jitter of a truck pushing against a wall, unlike the speed)
                if self.v_cmd > 1.0:
                    if self._stuck_ref is None or s - self._stuck_ref[1] > 0.5:
                        self._stuck_ref = (t, s)
                    self._stuck = t - self._stuck_ref[0]
                else:
                    self._stuck_ref, self._stuck = None, 0.0
                if self._stuck > self.blocked_time:
                    self.v_cmd = 0.0
                    self._goto("gone", t)
                    self.log.append((round(t, 2), "blocked"))
        # hold the route line: yaw-rate command -> wheel-speed difference (skid steering); the
        # lateral term changes sign when backing (lat' = v sin(dyaw))
        sgn = -1.0 if self.v_cmd < 0.0 else 1.0
        w = -1.2 * dyaw - 0.6 * sgn * lat / max(abs(self.v_cmd), 1.0)
        w = float(np.clip(w, -0.3, 0.3)) if abs(self.v_cmd) > 0.05 else 0.0
        self.drive(self.v_cmd, w)

    def drive(self, v: float, w: float) -> None:
        """Wheel-velocity command: travel speed v (m/s) and yaw rate w (rad/s) as a left / right
        wheel-speed difference (skid steering)."""
        dv = w * self.spec.track / 2
        vr = self.spec.wheel_radius
        left, right = (v - dv) / vr, (v + dv) / vr
        self.entity.control_dofs_velocity(np.array([left, right] * len(self.spec.axles_x)),
                                          self.wheel_dofs)


def cad_truck_wheel_q(tr: DumpTruck, spin_idx: list, susp_idx: list) -> tuple[list, list]:
    """Display values (q, dof indices) of the CAD truck wheels from the simulated truck: wheel
    angles and the suspension travel (display q = simulated q - design compression; the CAD
    geometry is the design ride height). Shared by the fleet and the physical site truck."""
    e = tr.entity
    q = list(_np(e.get_dofs_position(tr.wheel_dofs)))
    idx = list(spin_idx)
    if tr.susp_dofs:
        sp = suspension_params(tr.spec, tr.suspension)
        off = np.array([sp[k]["offset"] for k in range(len(sp)) for _ in range(2)])
        q += list(_np(e.get_dofs_position(tr.susp_dofs)) - off)
        idx += list(susp_idx)
    return q, idx


# ---------------------------------------------------------------------------- wheel loader
@dataclass
class KinematicLoaderConfig:
    model: str = "cad_wl"
    start: tuple[float, float, float] = (0.0, 0.0, 0.0)  # rear axle (base link) x, y, yaw
    max_speed: float = 3.0  # same actuator limits as GenesisWLConfig
    accel: float = 1.5
    steer_rate: float = 0.5
    boom_rate: float = 0.35
    bucket_rate: float = 0.8


class KinematicLoader:
    """Articulated wheel loader moved kinematically (no tyre slip, no traction limit, no
    stalling in the pile): rear axle speed / articulation rate -> rear-body yaw rate
    w = (v sin g - Lf dg/dt) / (Lr cos g + Lf) (the model of TruckLoadingPolicy's odometry).
    Contract Observation / Action as the Genesis wheel-loader backend (provisional)."""

    def __init__(self, cfg: KinematicLoaderConfig, material, out_dir: Path) -> None:
        self.cfg = cfg
        self.spec = MODELS[cfg.model]
        self.urdf = self.spec.urdf_path(out_dir / "urdf")
        self.kin = URDFKinematics(self.urdf)
        self.material = material
        k, s = self.kin, self.spec
        self.Lr = float(k.joints[s.steer_joint].origin[0, 3])
        self.Lf = float(wheel_mount(k, s.wheel_joints[2])[0, 3])
        self.lim = {j: k.limits(j) for j in (s.steer_joint, s.boom_joint, s.bucket_joint)}
        self.slot = _ToolSlot()
        self.reset()

    def reset(self) -> None:
        self.x, self.y, self.yaw = self.cfg.start
        self.v = 0.0
        self.q = {j.name: 0.0 for j in self.kin.joints.values() if j.type != "fixed"}
        self.v_t = 0.0
        self.base_z, self.pitch = self.spec.wheel_radius, 0.0
        self.action: Action | None = None
        self._prev_edge = None
        self.edge = np.zeros(3)
        self.last = None

    def display_q(self) -> dict:
        """Joint values for display: with the URDF mimic joints (linkage) of CAD models."""
        if self.spec.cad is None:
            return self.q
        from coaria.robots.cad_models import mimic_q
        if not hasattr(self, "_urdf_text"):
            self._urdf_text = Path(self.urdf).read_text()
        return {**self.q, **mimic_q(self.kin, self._urdf_text, self.q)}

    def observe(self, stamp: Stamp) -> Observation:
        s = self.spec
        return Observation(stamp, RobotState(self.v, self.q[s.steer_joint], self.q[s.boom_joint],
                                             self.q[s.bucket_joint]))

    def base_T(self) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3] = _rot_z(self.yaw) @ _rot_y(-self.pitch)
        T[:3, 3] = (self.x, self.y, self.base_z)
        return T

    def link_T(self, link: str) -> np.ndarray:
        return self.kin.link_transform(link, self.q, self.base_T())

    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """`advance` the machine, then the bucket's terrain interaction at the new pose."""
        self.advance(dt, t_ns, terrain)
        s = self.spec
        g = s.bucket
        T = self.link_T(s.bucket_link)
        R, o = T[:3, :3], T[:3, 3]
        edge = o + R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])
        vel = np.zeros(3) if self._prev_edge is None else (edge - self._prev_edge) / dt
        self._prev_edge = self.edge = edge
        self.slot.swap_in(terrain)
        rep = terrain.interact(g, BucketPose(o, R, vel), dt)
        if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
            terrain.relax_local(edge, half=3.0)
        self.slot.swap_out(terrain)
        self.last = rep

    def advance(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Integrate the Action valid at `t_ns` over dt (pose and joints) and place the axles on
        `terrain`; no tool interaction (genesis_wl's kinematic variant runs its own)."""
        c, s, a = self.cfg, self.spec, self.action
        if a is None or not (a.stamp.ns <= t_ns < a.valid_until_ns):
            v_cmd, g_cmd, br, kr = 0.0, self.q[s.steer_joint], 0.0, 0.0  # hold (Mock timeout)
        else:
            v_cmd = float(np.clip(a.target_vehicle_velocity, -c.max_speed, c.max_speed))
            # COARIA angle limit (as in genesis_wl action mode); the URDF stop below still applies
            g_cmd = float(np.clip(a.target_articulation_angle,
                                  -ARTICULATION_LIMIT_RAD, ARTICULATION_LIMIT_RAD))
            br = float(np.clip(a.target_boom_velocity, -c.boom_rate, c.boom_rate))
            kr = float(np.clip(a.target_bucket_velocity, -c.bucket_rate, c.bucket_rate))
        self.v += float(np.clip(v_cmd - self.v, -c.accel * dt, c.accel * dt))
        g0 = self.q[s.steer_joint]
        g1 = float(np.clip(g0 + np.clip(g_cmd - g0, -c.steer_rate * dt, c.steer_rate * dt),
                           *self.lim[s.steer_joint]))
        gd = (g1 - g0) / dt
        w = (self.v * math.sin(g1) - self.Lf * gd) / (self.Lr * math.cos(g1) + self.Lf)
        th_mid = self.yaw + 0.5 * w * dt
        self.x += self.v * math.cos(th_mid) * dt
        self.y += self.v * math.sin(th_mid) * dt
        self.yaw += w * dt
        self.q[s.steer_joint] = g1
        for j, rate in ((s.boom_joint, br), (s.bucket_joint, kr)):
            self.q[j] = float(np.clip(self.q[j] + rate * dt, *self.lim[j]))
        for j in s.wheel_joints:
            self.q[j] += self.v * dt / s.wheel_radius
        self._place(terrain)

    def _place(self, terrain: HeightfieldTerrain) -> None:
        """Rear and front axle on the highest ground under their tyres (pitch only)."""
        s = self.spec
        c, sn = math.cos(self.yaw), math.sin(self.yaw)
        gam = self.q[s.steer_joint]
        hitch = np.array([self.x + self.Lr * c, self.y + self.Lr * sn])
        front = hitch + self.Lf * np.array([math.cos(self.yaw + gam), math.sin(self.yaw + gam)])
        half = 1.0

        def axle_h(p, th):
            lat = np.array([-math.sin(th), math.cos(th)]) * half
            pts = np.array([p - lat, p + lat])
            return float(terrain.heights_at(pts[:, 0], pts[:, 1]).max())
        hr = axle_h(np.array([self.x, self.y]), self.yaw)
        hf = axle_h(front, self.yaw + gam)
        self.base_z = hr + s.wheel_radius
        self.pitch = math.atan2(hf - hr, self.Lr + self.Lf)


def _new_pool_log() -> dict:
    """Per-episode grain pool log of the fleet: largest proxy tracking error and the first
    large ones, grains per truck bed, tool pose jumps and the grains carried over them,
    largest |dynamic_volume - active grain volume|."""
    return {"proxy_err_max_m": 0.0, "proxy_jumps": [], "to_bed": {}, "tool_jumps": 0,
            "carried": 0, "dynamic_err_max_m3": 0.0}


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
    # EXPERIMENTAL particles (hybrid "cut" scheme):
    # a `coaria.terrain.granular_profile.GranularProfile` with entries for the machines
    # "excavator" / "loader" (tool "t0" | "cut" | "region") and "truck_a" / "truck_b" (bed
    # "t0": particles that fall into a bed join its heightfield load). None = T0 only (default).
    # Particles need device "gpu"; the whole scene (trucks included) then runs on the GPU
    # backend. tool "region" (2026-12-09): a local patch of the pile becomes particles when the
    # tool's edge enters it and goes back to T0 when the edge leaves it (as the single wheel
    # loader's "region"). granular_regions: machine -> (x0, y0, x1, y1), where its cut becomes
    # particles ("cut", default `default_granular_region`) or the patch ("region", default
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
    # "kinematic" (default: excavator and loader posed from their commands)
    # | "dynamic" (the excavator is `site_physical.PhysicalSiteCrawler` (cad_backhoe), the
    # loader `fleet_physical.PhysicalLoader` (genesis_wl's physical wheel loader); the trucks
    # are rigid bodies in both). Particles work with "dynamic" too. physical_params: {"excavator":
    # site_physical.CrawlerParams, "loader": fleet_physical.PhysicalLoaderParams} (None: defaults)
    motion: str = "kinematic"  # motion model; was `dynamics`
    physical_params: dict = field(default_factory=dict)
    # "demo" (default): the loading demo (dig cycles, passes, trucks drive in and out); "idle":
    # every machine stands still (coaria.policies.idle: excavator and loader travel 0, joints
    # held; both trucks start parked at their loading spots and stay; `finished()` stays False)
    policy: str = "demo"


# layout (world frame): excavator group around the origin, loader group 24 m to the right (-y)
EXC_PILE = Pile((6.3, 0.0), 3.4, 1.9, 0.9)
LOADER_Y = -24.0
LOADER_PILE = Pile((13.0, LOADER_Y), 4.5, 2.2, 0.8, 3.0)  # as the truck-loading demo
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
# "region" patches: largest T0 payload (m^3) of the tool that still lets its patch activate
# (FleetSimulator._region_life)
REGION_PAYLOAD_TOL = 1e-6
# rigid grain pool: owner id of each tool (GrainPool.owner)
POOL_OWNERS = {"excavator": 0, "loader": 1}
# parked grains rest on a fixed shelf outside the quarry collision field (the field is cropped
# to QUARRY_COLLISION_HALF around the pit centre; GrainPool parks at x -130..-117, y -8..-6.6)
POOL_SHELF = ((-123.3, -7.0, -0.5), (16.0, 4.0, 1.0))
# tool pose jumps: the kinematic loader's pitch follows the nearest-cell height under its front
# axle, so it steps by about 0.026 rad when it climbs the pile and the bucket moves 0.13 m in
# one tick (13 m/s; normal motion p99 1.9 m/s, 2026-12-09). A proxy driven at that speed threw
# the grains in its bucket out at 15-18 m/s. Above this speed [m/s] the proxy is re-posed and
# its grains are carried along instead (FleetSimulator._carry_grains). The edge velocity the
# terrain hands to the pool's spawn hooks has the same spike (10 m/s): grains spawned on such a
# tick start at the tool velocity 0 instead (`_calm_pose`; before, a loader grain started at
# -12 m/s, bounced off the proxy at 5 m/s and went through the floor, 2026-12-09).
POOL_JUMP_SPEED = 4.0


def carry_grains(solver, pool, geom: BucketGeometry, T_a: np.ndarray, T_b: np.ndarray) -> int:
    """Move the active grains of `pool` (links of the rigid `solver`) that are inside the bucket `geom` at pose T_a rigidly to
    T_b (positions only, velocities kept); returns how many. For a kinematic tool pose jump
    (FleetSimulator._carry_grains; genesis_wl's kinematic variant)."""
    from coaria.backends.genesis_wl import _inside_profile
    idx = np.flatnonzero(pool.active)
    if not len(idx):
        return 0
    pos = _np(solver.get_links_pos(pool.links[idx]))
    pb = (pos - T_a[:3, 3]) @ T_a[:3, :3]
    m = _inside_profile(pb, geom, margin=-0.05)
    if m.any():
        solver.set_base_links_pos(pb[m] @ T_b[:3, :3].T + T_b[:3, 3], pool.links[idx[m]])
    return int(m.sum())


def _calm_pose(pose: BucketPose) -> BucketPose:
    """`pose` with its velocity set to 0 when it is faster than POOL_JUMP_SPEED (a kinematic
    pose jump, not motion): the velocity the grain pool gives to the grains it spawns."""
    if float(np.linalg.norm(pose.velocity)) <= POOL_JUMP_SPEED:
        return pose
    return BucketPose(pose.origin, pose.rotation, np.zeros(3))


class FleetSimulator:
    def __init__(self, cfg: FleetConfig) -> None:
        if cfg.loader not in MODELS:
            raise ValueError(f"unknown wheel loader model {cfg.loader!r} (choose from "
                             f"{sorted(MODELS)}, or a wheel-loader machine package on "
                             "$COARIA_MACHINE_PATH)")
        if cfg.truck not in TRUCKS:
            raise ValueError(f"unknown truck {cfg.truck!r} (choose from {sorted(TRUCKS)}, or a "
                             "dump-truck machine package on $COARIA_MACHINE_PATH)")
        self.quality = quality_of(cfg)
        self.cfg = cfg
        self.material = MATERIALS[cfg.material]
        self.dt = 1.0 / cfg.physics_hz
        self.out = Path(cfg.out_dir)
        # grains: pool cohesion + terrain-rate update (inside "machines")
        self.timing = {"machines": 0.0, "trucks": 0.0, "terrain": 0.0, "vis": 0.0,
                       "render": 0.0, "grains": 0.0}
        self._built = False
        self._dbg: dict = {}
        self._dbg_T: dict = {}  # key -> transform each debug mesh was drawn with (marker_inplace)
        self._dbg_sig: dict = {}  # key -> (signature, T) of a debug mesh kept and only re-posed
        self.mirror = None  # RayTraceMirror (ray-traced preset), set after build
        self.frames: dict = {}
        self.frame_stamps: dict[str, int] = {}  # acquisition (render) sim time [ns] per frame
        self._cam_frames = CameraFrames(self.frames, self.frame_stamps, cfg.render_mode)
        self.stats: dict = {}
        # optional callback after every physics tick, `on_tick(sim)` (e.g. FleetTelemetry.on_tick;
        # read-only: it must not change the state)
        self.on_tick = None
        self._init_motion()
        # trucks
        spec = TRUCKS[cfg.truck]
        grp = EXCAVATOR_GROUPS[cfg.excavator]
        park_a = grp["park"]
        if cfg.policy not in ("demo", "idle"):
            raise ValueError(f"policy must be 'demo' or 'idle', got {cfg.policy!r}")
        idle = cfg.policy == "idle"
        self.trucks = [
            # approach distances keep the start on the pit floor (wall toe 44 m / 36 m from the
            # pit centre along the two lanes); idle: approach 0, the trucks start at their
            # loading spots and park on the first tick
            DumpTruck("truck_a", spec, TruckRoute(park_a[:2], park_a[2],
                                                  approach=0.0 if idle else 26.0,
                                                  reverse_in=grp.get("reverse_in", False)),
                      self.material),
            DumpTruck("truck_b", spec, TruckRoute(TRUCK_B_PARK[:2], TRUCK_B_PARK[2],
                                                  approach=0.0 if idle else 22.0),
                      self.material)]
        # excavator: SiteSimulator on the shared terrain. Its planner knows truck A of the site
        # plan (park pose + spec, like the dump point) and keeps the work links clear of it
        # (docs/contacts.md)
        sc = ExcavatorScenario(**grp["sc"], truck=(TruckSite(spec, tuple(park_a))
                                                   if grp.get("clearance") else None))
        self.exc_cfg = SiteConfig(machine=cfg.excavator, material=cfg.material,
                                  terrain_origin=cfg.terrain_origin,
                                  terrain_size=cfg.terrain_size, cell=cfg.cell,
                                  piles=(grp["pile"],), init_joints=dict(grp["init"]),
                                  physics_hz=cfg.physics_hz, out_dir=str(self.out / "exc"),
                                  motion=cfg.motion,
                                  physical_params=cfg.physical_params.get("excavator"))
        self.exc = SiteSimulator(self.exc_cfg)
        self.exc_policy = ExcavatorDigPolicy(site_machine(cfg.excavator), sc,
                                             cycles=cfg.excavator_cycles)
        self.exc_slot = _ToolSlot()
        # wheel loader
        lcfg = KinematicLoaderConfig(model=cfg.loader, start=(0.0, LOADER_Y, 0.0))
        if self.physical:  # genesis_wl's physical machine in this scene
            from coaria.backends.fleet_physical import PhysicalLoader
            self.loader = PhysicalLoader(lcfg, self.material, self.out / "loader",
                                         cfg.physical_params.get("loader"))
        else:
            self.loader = KinematicLoader(lcfg, self.material, self.out / "loader")
        geom = LoaderGeometry.from_spec(self.loader.spec, self.loader.urdf, 1.45, -0.9)
        n = cfg.loader_passes
        targets = tuple(float(x) for x in np.linspace(0.9, -0.9, n)) if n > 1 else (0.0,)
        edge_x0 = self.loader.spec.edge_x0  # edge x at the start pose (calibrated per model)
        lp = LoadingParams(
            dig_boom=self.loader.spec.dig_boom, truck=spec, truck_pose=TRUCK_B_PARK, bed_x_targets=targets,
            dig_end_x=LOADER_PILE.center[0] - LOADER_PILE.radius + 3.0 - edge_x0,
            dig_line_ys=(LOADER_Y, LOADER_Y + 1.2, LOADER_Y - 1.2),
            start_pose=(0.0, LOADER_Y, 0.0),
            # kinematic: no slip; physical: genesis_wl's physical value (run_truck_loading.py)
            **({} if self.physical else {"yaw_rate_scale": 1.0}))
        period = int(1e9) // cfg.control_hz
        self.loader_policy = TruckLoadingPolicy(period, geom, lp)
        if idle:  # the dispatch in step() never sends the parked trucks off ("idle" phases)
            from coaria.policies.idle import IdleSitePolicy, IdleWheelLoaderPolicy
            self.exc_policy = IdleSitePolicy()
            self.loader_policy = IdleWheelLoaderPolicy(period)
        self._ego = self._ego_mounts()
        bad = set(cfg.cameras) - set(self.camera_names())
        if bad:
            raise ValueError(f"unknown cameras {sorted(bad)}: {self.camera_names()}")
        self._init_granular()
        self._init_pool()
        self._init_clash_monitor()
        self.reset()
        self._build()  # the trucks are rigid bodies: the scene is needed even without cameras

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
        if not self.physical:
            return
        if c.excavator not in PHYSICAL_CRAWLERS:
            raise ValueError(f"fleet --motion dynamic needs a dynamic excavator "
                             f"({', '.join(PHYSICAL_CRAWLERS)}), not {c.excavator!r} (use the "
                             "CAD models, docs/dynamics_scope.md)")

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        c = self.cfg
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               self.material)
        self.stats.clear()  # side_spill / rim_overflow of a previous episode
        if hasattr(self, "clash"):
            self.clash.reset()
        for p in (EXC_PILE, LOADER_PILE):
            t.add_pile(p.center, p.radius, p.height, p.top_radius, p.length)
        t.spill_sink = truck_spill_sink(self.trucks, self.material, self.stats)
        self.terrain = t
        self.exc.reset()
        self.exc.terrain = t  # share (SiteSimulator.reset made its own)
        self.exc._drawn_rev = -1
        self.exc_slot = _ToolSlot()
        self.loader.reset()
        # the loader's payload and per-tool terrain state (sweep_dir, shove_hold, masks) of the
        # previous episode must not reach the new terrain
        self.loader.slot = _ToolSlot()
        if self.physical and self._built:  # the simulated excavator back at its start
            self.exc._phys.reset()
            self.exc._phys_sync()
            self.exc._update_tool()
        for tr in self.trucks:
            tr.reset()
        self.exc_policy.reset() if hasattr(self.exc_policy, "reset") else None
        self.loader_policy.reset()
        self.t_ns = 0
        self.t = 0.0
        self._tick = 0
        self._drawn_rev = -1
        self._cam_frames.discard()  # an image of the previous episode not read back (deferred)
        self.events: list[tuple[float, str]] = []
        if self.particles:
            self._gspec.validate(t)
            if self.patch is not None:
                self._granular_reset()
        elif self.pool is not None:  # after the machines' reset (proxy poses)
            self._pool_attach()
        self.v0 = self.total_volume()

    def total_volume(self) -> float:
        return (self.terrain.total_volume() + self.exc_slot.payload_volume
                + self.loader.slot.payload_volume + sum(tr.load.volume for tr in self.trucks))

    def stamp(self) -> Stamp:
        return Stamp(self.t_ns, ClockDomain.SIM, 0)

    # ------------------------------------------------------------------ stepping
    def step(self) -> None:
        """One control period: dispatch, policies, machines, terrain, then (if cameras) render."""
        c = self.cfg
        ticks = c.physics_hz // c.control_hz
        t0 = time.perf_counter()
        ta, tb = self.trucks
        # dispatch: loaders wait for their truck; trucks leave after the last load
        self.exc_policy.dump_ready = ta.parked
        self.loader_policy.truck_ready = tb.parked
        if ta.parked and self.exc_policy.phase in ("home", "done"):
            ta.depart(self.t)
            self.events.append((round(self.t, 2), "truck_a leaves"))
        if tb.parked and self.loader_policy.phase in ("park", "done"):
            tb.depart(self.t)
            self.events.append((round(self.t, 2), "truck_b leaves"))
        exc_cmd = self.exc_policy.act(self.exc.state())
        self.loader.action = self.loader_policy.act(self.loader.observe(self.stamp()))
        self.exc.send(exc_cmd)
        for k in range(ticks):
            t1 = time.perf_counter()
            for tr in self.trucks:
                tr.tick(self.dt, self.t)
            if self.physical:  # commands / terrain / reactions before the step
                marks = self._physical_pre()
            if self.proxies and self.physical and self.particles:
                # at the simulated tool pose with the twist of the last tick (the
                # next pose is the step's), as the physical site machines
                from coaria.terrain.tool_plates import extrapolate_pose, orthonormalize
                T_now = self._proxy_targets()
                for name, px in self.proxies.items():
                    T = T_now[name].copy()
                    T[:3, :3] = orthonormalize(T[:3, :3])
                    px.drive(T, extrapolate_pose(self._T_prev[name], T), self.dt)
                self._T_prev = T_now
            elif self.proxies:  # tool proxies: pose of the last tick -> the current one
                T_now = self._proxy_targets()
                for name, px in self.proxies.items():
                    T_a = self._T_prev[name]
                    if self.pool is not None and np.linalg.norm(
                            T_now[name][:3, 3] - T_a[:3, 3]) > POOL_JUMP_SPEED * self.dt:
                        T_a = self._carry_grains(name, T_a, T_now[name])
                    px.drive(T_a, T_now[name], self.dt)
                self._T_prev = T_now
            if self.pool is not None:
                tg = time.perf_counter()
                self.pool.apply_cohesion(self.dt)
                self.timing["grains"] += time.perf_counter() - tg
            self.scene.step()
            for tr in self.trucks:
                tr.sync()
            self.timing["trucks"] += time.perf_counter() - t1
            if self.physical:  # read the simulated excavator and loader back
                self.exc.crawler_post(k == ticks - 1 or self.on_tick is not None, marks)
                self.loader.post_step()
            else:
                self._kinematic_tick(k == ticks - 1 or self.on_tick is not None)
            if "loader" in self._gtools:
                self.loader.slot.swap_in(self.terrain)
                self._tool_life("loader", self.loader.edge)
                self.loader.slot.swap_out(self.terrain)
            if self.particles and self._tick % 5 == 0:  # terrain rate (20 Hz)
                tg = time.perf_counter()
                self._granular_refresh()
                self.timing["granular"] = self.timing.get("granular", 0.0) \
                    + time.perf_counter() - tg
            if self.pool is not None and self._tick % 5 == 0:  # terrain rate (20 Hz)
                tg = time.perf_counter()
                self._pool_update(5 * self.dt)
                self.timing["grains"] += time.perf_counter() - tg
            tc = time.perf_counter()
            self.clash.update(self.t + self.dt)
            self.timing["clash"] = self.timing.get("clash", 0.0) + time.perf_counter() - tc
            if self.on_tick is not None:
                self.on_tick(self)
            if self._tick % 5 == 0:
                for tr in self.trucks:
                    self._settle_load(tr)
            self._tick += 1
            self.t_ns += int(1e9) // c.physics_hz
            self.t = self.t_ns / 1e9
        self.timing["machines"] += time.perf_counter() - t0
        if c.cameras:
            self._render()

    def _kinematic_tick(self, record_total: bool) -> None:
        """Kinematic excavator and loader, after the scene step: move, then the tools' terrain
        interaction at the new poses."""
        # excavator (SiteSimulator relaxes the whole grid every 5 ticks itself; the cells the
        # loader's bucket occupies while its shell shoves are kept out of it, as the
        # excavator's own)
        self.exc_slot.swap_in(self.terrain)
        self.terrain.other_blocked = self.loader.slot.shove_blocked
        self._hook("excavator")
        # exc.gt.total_volume (a whole-grid sum) is refreshed on the last tick of the step,
        # or on every tick when an on_tick hook can read it in between
        self.exc._tick_once(record_total=record_total)
        self._tool_life("excavator", self.exc.gt.tool_edge)
        self.terrain.other_blocked = None
        self.exc_slot.swap_out(self.terrain)
        self._hook("loader")
        self.loader.tick(self.dt, self.t_ns, self.terrain)
        self._hook(None)

    def _physical_pre(self) -> tuple[float, float, float]:
        """Physical excavator and loader, before the scene step: each tool meets
        the shared terrain at its pose of the last step with its slot swapped in (the
        excavator's tick relaxes the whole grid every 5 ticks, as the kinematic one), the
        reactions are applied (resisting only), the joint / roller / wheel targets set and the
        support plates / boxes moved. Returns the excavator's timing marks."""
        self.exc_slot.swap_in(self.terrain)
        self.terrain.other_blocked = self.loader.slot.shove_blocked  # as `_kinematic_tick`
        self._hook("excavator")
        marks = self.exc.crawler_pre()
        if self.particles:  # its cut / region patch, slot in (as `_kinematic_tick`)
            self._tool_life("excavator", self.exc.gt.tool_edge)
        self.terrain.other_blocked = None
        self.exc_slot.swap_out(self.terrain)
        self._hook("loader")
        self.loader.pre_step(self.dt, self.t_ns, self.terrain)
        self._hook(None)
        return marks

    def dynamic_summary(self) -> dict | None:
        """Actuator / reaction statistics of the dynamic excavator and loader (None when
        kinematic); report key `dynamic_summary` (was `physical`)."""
        if not self.physical:
            return None
        return {"excavator": self.exc.dynamic_summary(), "loader": self.loader.summary()}

    def physical_summary(self) -> dict | None:
        """Deprecated alias of `dynamic_summary`."""
        warn_renamed("physical_summary", "dynamic_summary", "FleetSimulator")
        return self.dynamic_summary()

    def _settle_load(self, tr) -> None:
        """Relax a bed load; what stands above a wall top (+ repose slope) falls over the wall
        onto the terrain just outside it, at the truck's current pose (ledger exact)."""
        sp = tr.spec
        pts, vols = tr.load.settle(iterations=2, rate=0.3,
                                   offset=sp.outer_half_width - sp.bed_y[1] + RIM_SPILL_RADIUS)
        if len(vols):
            T = tr.T
            w = pts @ T[:2, :2].T + T[:2, 3]
            for (x, y), v in zip(w, vols):
                self.terrain.deposit_cone(float(x), float(y), float(v), radius=RIM_SPILL_RADIUS)
            v = float(vols.sum())
            self.stats["rim_overflow"] = self.stats.get("rim_overflow", 0.0) + v
            key = f"rim_overflow_{tr.name}"
            self.stats[key] = self.stats.get(key, 0.0) + v

    def finished(self) -> bool:
        return all(tr.phase == "gone" for tr in self.trucks)

    # ------------------------------------------------------------------ particles
    def _init_granular(self) -> None:
        """Validate the particle options (no Genesis import). Tools with tool "cut" get a
        `CutFeeder`; all share one particle patch whose domain is the box around their
        regions."""
        c = self.cfg
        self.particles = False
        self.patch = None
        self.proxies: dict = {}
        self.feeders: dict = {}
        self._lives: dict = {}
        self._gtools: dict = {}
        self._rspecs: dict = {}  # "region" tools: the GranularPatchSpec of their patch
        self._region_active: dict = {}
        self._gspec = None
        self.granular_log: dict = {"ledger_checks": 0, "ledger_errors": 0,
                                   "ledger_rel_err_max": 0.0, "ledger_first_errors": [],
                                   "held_max_m3": {}, "captured_m3": {}, "events": [],
                                   "proxy_err_max_m": 0.0, "proxy_jumps": [], "gpu_mem_mb": None,
                                   "region_activations": {}, "region_skipped": {},
                                   "region_blocked_payload_ticks": {},
                                   "region_converted_m3": {}}
        prof = c.granular
        if prof is None:
            return
        from coaria.terrain.granular_profile import GranularProfile
        if not isinstance(prof, GranularProfile):
            raise TypeError("FleetConfig.granular must be a GranularProfile or None")
        tools = {"excavator": prof.for_machine("excavator", "excavator"),
                 "loader": prof.for_machine("loader", "wheel_loader")}
        for tr in self.trucks:
            if prof.for_machine(tr.name, "dump_truck").bed != "t0":
                raise ValueError(f"fleet: bed {prof.for_machine(tr.name, 'dump_truck').bed!r} is "
                                 f"not offered ({tr.name}); the beds stay heightfield loads")
        self._gtools = {n: m for n, m in tools.items() if m.tool in ("cut", "region")}
        if not self._gtools:
            return
        if prof.solver != "mpm":
            raise ValueError(f"fleet particles: solver must be 'mpm', got {prof.solver!r}")
        if c.device != "gpu":
            raise ValueError("fleet particles need device='gpu' (MPM on the CPU backend is far "
                             "below real time, docs/granular_entities.md §4)")
        from coaria.backends.genesis_granular import granular_vis_note, vis_for_renderer
        # the ray tracer draws the surface reconstructed from the particles
        note = granular_vis_note(c.granular_vis, vis_for_renderer(c.granular_vis,
                                                                  self.quality.renderer))
        if note:
            warnings.warn(note, stacklevel=3)
        if c.granular_vis not in ("particle", "levelset"):
            raise ValueError("granular_vis must be 'particle' or 'levelset'")
        if c.granular_substeps < 1:
            raise ValueError("granular_substeps must be >= 1")
        from coaria.backends.genesis_granular import (
            check_tool_width,
            resolve_budget,
            resolve_grid_density,
        )
        from coaria.terrain.granular_profile import resolve_mpm_substeps
        for name in self._gtools:  # a bucket narrower than 3 particles cannot hold them
            model = c.excavator if name == "excavator" else c.loader
            check_tool_width(model, self._tool_width(name), prof.psize, name)
        # the profile resolves an omitted grid density (0.5 / psize); checked here again
        gd = resolve_grid_density(prof.psize, prof.grid_density)
        # raised to the MPM stability bound of the profile's grid (e.g. 10 at grid_density 20)
        self._substeps = resolve_mpm_substeps(self.dt, gd, c.granular_substeps, "genesis_fleet")
        from coaria.terrain.granular import GranularPatchSpec
        from coaria.terrain.granular_lifecycle import PatchLifecycle, PatchTrigger
        z0, z1 = c.granular_z
        # budget 0: 32768 particles of 0.05 m scaled to the same volume at psize
        budget = resolve_budget(prof.psize, prof.budget)
        # "region" patches: each sized to an equal share of the budget (the activation also
        # checks the free slots, the cut tools use the same patch)
        n_reg = sum(m.tool == "region" for m in self._gtools.values())
        regs = {}
        for n, m in self._gtools.items():
            r = c.granular_regions.get(n)
            if r is None:
                r = (default_region_patch(c, n, budget // max(n_reg, 1), prof.psize)
                     if m.tool == "region" else default_granular_region(c, n))
            regs[n] = tuple(float(v) for v in r)
        box = (min(r[0] for r in regs.values()), min(r[1] for r in regs.values()),
               max(r[2] for r in regs.values()), max(r[3] for r in regs.values()))
        self._gspec = GranularPatchSpec("mpm", box, float(z0), float(z1), prof.psize, budget)
        self._gspec.validate()
        self._gprof = prof
        self._gregions = regs
        self._rspecs = {n: GranularPatchSpec("mpm", regs[n], float(z0), float(z1), prof.psize,
                                             budget)
                        for n, m in self._gtools.items() if m.tool == "region"}
        self._region_active = {n: False for n in self._rspecs}
        # cut: arm the cut while the edge is in the machine's region and below the ceiling;
        # region: the patch while the edge is in it, 2 s before the next one (as genesis_wl)
        self._lives = {n: PatchLifecycle(PatchTrigger(
            r, float(z1) - 0.3, 2.0 if n in self._rspecs else 0.0, "edge_in_region"))
            for n, r in regs.items()}
        self.particles = True

    def _granular_opts(self):
        from coaria.backends.genesis_granular import GranularOptions
        c = self.cfg
        # the box IS the particle domain (margin 0); the trucks keep their rigid collision
        from coaria.backends.genesis_granular import vis_for_renderer
        return GranularOptions(kind="mpm", grid_density=self._gprof.grid_density,
                               vis=vis_for_renderer(c.granular_vis, self.quality.renderer),
                               vis_requested=c.granular_vis, renderer=self.quality.renderer,
                               margin=0.0, rigid_collision=True)

    def _tool_geom(self, name: str):
        return self.exc.spec.tool.geometry if name == "excavator" else self.loader.spec.bucket

    def _tool_width(self, name: str) -> float:
        """Bucket width of a fleet tool from the config's models (the same specs as
        `_tool_geom`; usable before the machines exist)."""
        c = self.cfg
        if name == "excavator":
            return float(site_machine(c.excavator).tool.geometry.width)
        return float(MODELS[c.loader].bucket.width)

    def _proxy_targets(self) -> dict:
        """World pose of every tool that has a proxy (particle tools, or both tools with the
        grain pool)."""
        return {name: self._tool_T(name) for name in ("excavator", "loader")
                if name in self.proxies}

    def _gtool_targets(self) -> dict:
        """World pose of every particle tool (with or without a proxy: the physical loader
        couples itself)."""
        return {name: self._tool_T(name) for name in ("excavator", "loader")
                if name in self._gtools}

    def _tool_T(self, name: str) -> np.ndarray:
        """World pose of a tool's link (the excavator's bucket, the loader's bucket)."""
        if name == "excavator":
            return self.exc.link_T(self.exc.spec.tool.link)
        return self.loader.link_T(self.loader.spec.bucket_link)

    def _add_granular_entities(self) -> None:
        from coaria.backends.genesis_granular import GenesisParticlePatch, in_domain
        from coaria.backends.genesis_tool_proxy import ToolProxy
        from coaria.terrain import tool_plates as TP
        from coaria.terrain.granular_lifecycle import CutFeeder
        sp, go = self._gspec, self._granular_opts()
        self.patch = GenesisParticlePatch(self.scene, sp, go, self.material)
        self.patch.want_overlay = False  # the sync cameras draw the particles themselves
        pdir = self.out / "proxy"
        for name, m in self._gtools.items():
            geom = self._tool_geom(name)
            # the physical loader's own hollow bucket couples with the particles (as
            # genesis_wl's physical dig): no proxy
            if not (self.physical and name == "loader"):
                self.proxies[name] = ToolProxy(self.scene, TP.bucket_plates(geom),
                                               f"{name}_proxy", pdir, visible=False,
                                               body="meshset")
            if m.tool == "cut":
                self.feeders[name] = CutFeeder(
                    self.patch, geom, m.spawn,
                    lambda p: in_domain(p, sp, go) & (p[:, 2] < sp.z_hi))
        if "excavator" in self._rspecs:  # T0 bucket off inside its active patch (as the site)
            life = self._lives["excavator"]
            self.exc.t0_tool_off = lambda: (self._region_active["excavator"]
                                            and life.trigger.inside(self.exc.gt.tool_edge))

    def _granular_post_build(self) -> None:
        """Proxies / patch after scene.build(); the particle kernels compile now (the trucks
        are not placed yet: the warm-up ends with a scene reset)."""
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
        for px in self.proxies.values():
            px.stats.update(drives=0, drive_ms=0.0)
            px._cmd_next = None
        self._granular_reset()
        try:
            out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used",
                                  "--format=csv,noheader,nounits"], capture_output=True,
                                 text=True, timeout=10, check=False).stdout
            self.granular_log["gpu_mem_mb"] = float(out.strip().splitlines()[0])
        except (OSError, ValueError, IndexError, subprocess.SubprocessError) as e:
            self.granular_log["gpu_mem_mb"] = f"unavailable: {e}"

    def _granular_reset(self) -> None:
        self.patch.reset()
        for fd in self.feeders.values():
            fd.reset(self.terrain)
        for n in self._region_active:
            self._region_active[n] = False
        for life in self._lives.values():
            life.reset()
        self._T_prev = self._proxy_targets()

    def _hook(self, name: str | None) -> None:
        """Point the shared terrain's cut sink at this tool's feeder (armed) or at nobody; with
        the grain pool, at the pool with this tool as the owner of what it spawns."""
        t = self.terrain
        if self.pool is not None:
            t.cut_sink = self._pool_cut if name else None
            if name:
                self.pool.set_owner(POOL_OWNERS[name])
            return
        fd = self.feeders.get(name) if name else None
        if fd is not None and fd.armed:
            t.cut_sink, t.cut_exclusive, fd._terrain = fd.sink, True, t
        else:
            t.cut_sink, t.cut_exclusive = None, False

    def _hold_fn(self, name: str, T: np.ndarray):
        from coaria.terrain.granular import bucket_hold_mask
        from coaria.terrain.granular_profile import hold_tol
        R, o = T[:3, :3], T[:3, 3]
        geom, tol = self._tool_geom(name), hold_tol(self._gspec.psize)
        rep = float(self.material.repose_angle_deg)
        return lambda p: bucket_hold_mask((p - o) @ R, geom, tol, rep, R[2, :])

    def _tool_life(self, name: str, edge: np.ndarray) -> None:
        """Arm / disarm one tool's cut, or activate / release its region patch (its tool slot
        is swapped in: the disarm / release puts the held particles into this tool's T0
        payload)."""
        if name in self._rspecs:
            self._region_life(name, edge)
            return
        fd = self.feeders.get(name)
        if fd is None:
            return
        t = self.terrain
        act = self._lives[name].tick(self.dt, edge, fd.armed,
                                     gate=lambda: t.payload_volume < 1e-9)
        if act == "activate":
            fd.arm(t)
            self.granular_log["events"].append((round(self.t, 2), name, "arm"))
        elif act == "release":
            T = self._tool_T(name)
            rel = fd.disarm(t, self._hold_fn(name, T))
            self.granular_log["events"].append((round(self.t, 2), name, "disarm",
                                                round(rel.to_payload, 4)))
        t.cut_sink, t.cut_exclusive = None, False

    def _region_life(self, name: str, edge: np.ndarray) -> None:
        """"region" scheme: when the edge enters the patch (no T0 payload, material in the patch,
        enough free slots) the T0 columns of the patch become particles at rest; when it leaves
        (or nears the ceiling) the particles this bucket holds become its T0 payload and the
        other particles inside the patch go to the cell under them (`release_selected`)."""
        t, life = self.terrain, self._lives[name]
        lg = self.granular_log

        def gate() -> bool:
            # the T0 dump leaves a residue that decays geometrically (3e-8 m^3 after a
            # backhoe dump, first run 2026-12-09): with the 1e-9 of the cut gate every later
            # cycle silently stayed T0. 1e-6 m^3 (1 cm^3) still keeps T0 payload and particles
            # apart in practice; ticks blocked by a payload are counted.
            if t.payload_volume >= REGION_PAYLOAD_TOL:
                lg["region_blocked_payload_ticks"][name] = \
                    lg["region_blocked_payload_ticks"].get(name, 0) + 1
                return False
            need = self._rspecs[name].required(t)
            if need > self.patch.free_slots():
                lg["region_skipped"][name] = lg["region_skipped"].get(name, 0) + 1
                return False
            return need > 0
        act = life.tick(self.dt, edge, self._region_active[name], gate=gate)
        if act == "activate":
            self._region_activate(name)
        elif act == "release":
            self._region_release(name)

    def _region_activate(self, name: str) -> None:
        from coaria.backends.genesis_granular import in_domain
        from coaria.terrain.granular import columns_to_particles, particles_to_columns
        t, pt, sp = self.terrain, self.patch, self._rspecs[name]
        t0 = time.perf_counter()
        conv = columns_to_particles(t, sp)  # gate: fits the free slots (raises otherwise)
        ok = in_domain(conv.pos, self._gspec, self._granular_opts()) \
            & (conv.pos[:, 2] < self._gspec.z_hi)
        if not ok.all():  # outside the solver box: straight back to their columns
            particles_to_columns(t, conv.pos[~ok], sp.psize)
        n = pt.spawn(t, conv.pos[ok], None) if ok.any() else 0
        self._region_active[name] = True
        lg = self.granular_log
        lg["region_activations"][name] = lg["region_activations"].get(name, 0) + 1
        lg["region_converted_m3"][name] = lg["region_converted_m3"].get(name, 0.0) \
            + n * sp.psize ** 3
        lg["events"].append((round(self.t, 2), name, "activate", n,
                             round((time.perf_counter() - t0) * 1e3, 1)))

    def _region_release(self, name: str) -> None:
        T = self._gtool_targets()
        hold = self._hold_fn(name, T[name])
        others = [self._hold_fn(n, T[n]) for n in self._gtools if n != name]
        x0, y0, x1, y1 = self._gregions[name]

        def select(p: np.ndarray) -> np.ndarray:
            m = (p[:, 0] >= x0) & (p[:, 0] <= x1) & (p[:, 1] >= y0) & (p[:, 1] <= y1)
            for h in others:
                m &= ~h(p)
            return m | hold(p)
        rel = self.patch.release_selected(self.terrain, select, hold)
        self._region_active[name] = False
        self.granular_log["events"].append(
            (round(self.t, 2), name, "release", round(rel.to_payload, 4),
             round(rel.to_ground, 4), round(rel.to_outside, 4)))

    def _granular_refresh(self) -> None:
        """Terrain rate: particles in a truck bed join its load, particles that reached the T0
        surface go back into it, then the in-tool volumes; ledger check."""
        from coaria.terrain.granular_lifecycle import (
            particles_to_vessel,
            to_frame,
            vessel_hold_mask,
        )
        from coaria.terrain.granular_profile import hold_tol
        pt, t, ps = self.patch, self.terrain, self._gspec.psize
        tol = hold_tol(ps)
        T = self._gtool_targets()
        holds = {n: self._hold_fn(n, T[n]) for n in self._gtools}
        # the particles of an active "region" patch stay particles while it is active (they
        # rest on the solver floor, T0 there is only the remainder): not merged
        boxes = [self._gregions[n] for n, a in self._region_active.items() if a]

        def held(p: np.ndarray) -> np.ndarray:
            m = np.zeros(len(p), bool)
            for h in holds.values():
                m |= h(p)
            for x0, y0, x1, y1 in boxes:
                m |= (p[:, 0] >= x0) & (p[:, 0] <= x1) & (p[:, 1] >= y0) & (p[:, 1] <= y1)
            return m
        lg = self.granular_log
        if pt.state == "active":
            pos = pt.read_positions()
            for tr in self.trucks:
                box = (tr.load.box_x, tr.load.box_y, tr.load.floor)
                Ttr = tr.T

                def in_bed(p, Ttr=Ttr, box=box):
                    return vessel_hold_mask(p, Ttr, box, height=2.5, tol=tol) & ~held(p)

                def sink(q, tr=tr, Ttr=Ttr):
                    return particles_to_vessel(tr.load, to_frame(q, Ttr), ps)
                idx_before = pt.n_active
                n = pt.capture(t, in_bed, sink, pos=pos)
                if n:
                    keep = np.ones(idx_before, bool)
                    fin = np.isfinite(pos).all(axis=1)
                    m = np.zeros(idx_before, bool)
                    m[fin] = in_bed(pos[fin])
                    keep &= ~m
                    pos = pos[keep]
                    lg["captured_m3"][tr.name] = lg["captured_m3"].get(tr.name, 0.0) + n * ps ** 3
            pt.merge(t, held)
        if pt.state == "active":
            pt.update(t, held)
            pos = pt._pos if pt._pos is not None else np.empty((0, 3))
            for n_ in self._gtools:
                v = float(holds[n_](pos).sum()) * ps ** 3 if len(pos) else 0.0
                if n_ in self.feeders:
                    self.feeders[n_].held_volume = v
                lg["held_max_m3"][n_] = max(lg["held_max_m3"].get(n_, 0.0), v)
            for n_, px in self.proxies.items():
                e_p, e_a = px.check()
                lg["proxy_err_max_m"] = max(lg["proxy_err_max_m"], e_p)
                if e_p > 0.05 and len(lg["proxy_jumps"]) < 20:  # first large tracking errors
                    lg["proxy_jumps"].append((round(self.t, 2), n_, round(e_p, 4), round(e_a, 2)))
        else:
            for fd in self.feeders.values():
                fd.held_volume = 0.0
        for fd in self.feeders.values():
            fd.pending = 0.0
        self._ledger_check()

    def _ledger_check(self) -> None:
        lg = self.granular_log
        errs = self.patch.check(self.terrain)
        tot = self.total_volume()
        rel = abs(tot - self.v0) / max(self.v0, 1e-12)
        lg["ledger_checks"] += 1
        lg["ledger_rel_err_max"] = max(lg["ledger_rel_err_max"], rel)
        if rel > 1e-9:
            errs = errs + [f"total {tot:.9g} != initial {self.v0:.9g}"]
        if errs:
            lg["ledger_errors"] += 1
            if len(lg["ledger_first_errors"]) < 5:
                lg["ledger_first_errors"].append((round(self.t, 2), errs))

    def granular_summary(self) -> dict | None:
        """Particle statistics for the run report (None without particles)."""
        if not self.particles:
            return None
        from coaria.backends.genesis_granular import particle_domain
        lo, hi = particle_domain(self._gspec, self._granular_opts())
        schemes = {n: m.tool for n, m in self._gtools.items()}
        # the scheme of the run for the demo tables (scripts/video_coverage.py): "region" when
        # a tool uses a region patch, else "cut"; per tool in "schemes"
        out = {"kind": "mpm", "psize": self._gspec.psize,
               "scheme": "region" if "region" in schemes.values() else "cut",
               "schemes": schemes, "profile": self._gprof.to_dict(), "tools": sorted(self._gtools),
               "regions": {k: list(v) for k, v in self._gregions.items()},
               "domain": [list(map(float, lo)), list(map(float, hi))],
               "substeps": self._substeps, "mpm_substeps_requested": self.cfg.granular_substeps,
               "mpm_substeps_used": self._substeps, **self.granular_log}
        if self.patch is not None:
            out["patch"] = self.patch.summary()
            out["proxies"] = [px.summary() for px in self.proxies.values()]
        return out

    # ------------------------------------------------------------------ grain pool
    def _init_pool(self) -> None:
        """Resolve the pool size (no Genesis import): the genesis_wl rule, and no pool while a
        tool uses particles (whatever the material)."""
        c = self.cfg
        self.pool = None
        self.n_grains = resolve_pool_size(c.grain_pool, self.material, self.particles,
                                          rocky_with_particles_ok=False)
        if c.grain_cohesion < 0:
            raise ValueError("grain_cohesion must be >= 0")
        self.pool_log = _new_pool_log()
        self._tool_prev: dict = {}

    @property
    def dynamic_layer(self) -> str:
        """"rigid_pool", "t0" or "mpm" (a tool cuts into particles)."""
        return "mpm" if self.particles else ("rigid_pool" if self.n_grains else "t0")

    def _add_pool_entities(self) -> None:
        import genesis as gs

        from coaria.backends.genesis_tool_proxy import PROXY_MASK, ToolProxy
        from coaria.terrain import tool_plates as TP
        pdir = self.out / "proxy"
        for name in POOL_OWNERS:
            if name == "loader" and self.physical:  # the grains hit its hollow bucket itself
                continue
            self.proxies[name] = ToolProxy(self.scene, TP.bucket_plates(self._tool_geom(name)),
                                           f"{name}_proxy", pdir, visible=False, body="meshset")
        # grains: Genesis default masks plus the proxy bit (MeshSet proxies: contype
        # PROXY_MASK, conaffinity 0), so they hit the proxies, the ground and the trucks
        self.pool = GrainPool(self, self.n_grains, conaffinity=0xFFFF | PROXY_MASK)
        self.pool.generic_opening = True
        ctr, size = POOL_SHELF
        self.scene.add_entity(gs.morphs.Box(pos=ctr, size=size, fixed=True, visualization=False))

    def _pool_post_build(self) -> None:
        """After scene.build(), before the trucks are placed: compile the grain contact kernels
        now (a first contact otherwise stalls a step, genesis_wl._warmup), then reset."""
        for px in self.proxies.values():
            px.post_build()
        pool = self.pool
        pool.post_build()
        k = min(8, pool.n)
        idx = np.arange(k)
        pos = np.column_stack([np.full(k, 3.0) + 0.05 * idx, np.full(k, -12.0),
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
        """Pool state and hooks for the current terrain (reset / after the build)."""
        pool = self.pool
        if not hasattr(pool, "links"):  # reset() before the build: attached after it
            return
        pool.reset()
        pool.vessel_sink = self._grain_to_bed
        pool.payload_sink = self._grain_to_payload
        self.terrain.spill_sink = truck_spill_sink(self.trucks, self.material, self.stats,
                                                   grains=self._pool_spill)
        self.pool_log = _new_pool_log()
        self._tool_prev = {}
        self._T_prev = self._proxy_targets()

    def _pool_cut(self, dv: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Terrain cut sink with the pool: GrainPool.cut_sink without a pose-jump velocity."""
        return self.pool.cut_sink(dv, geom, _calm_pose(pose))

    def _pool_spill(self, out: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Grain hook of truck_spill_sink: GrainPool.spill_sink without a pose-jump velocity."""
        return self.pool.spill_sink(out, geom, _calm_pose(pose))

    def _carry_grains(self, name: str, T_a: np.ndarray, T_b: np.ndarray) -> np.ndarray:
        """A tool pose jump (faster than POOL_JUMP_SPEED): move the grains that are inside
        this tool's bucket at T_a rigidly to T_b (positions only, velocities kept) and return
        T_b, from which the proxy is driven this tick (no velocity spike). Every active grain
        in the bucket is carried, whichever tool spawned it: the proxy is re-posed through
        whatever it holds."""
        lg = self.pool_log
        lg["tool_jumps"] += 1
        lg["carried"] += carry_grains(self.scene.sim.rigid_solver, self.pool,
                                     self._tool_geom(name), T_a, T_b)
        return T_b

    def _tool_slot(self, owner: int) -> _ToolSlot:
        return self.exc_slot if owner == POOL_OWNERS["excavator"] else self.loader.slot

    def _grain_to_payload(self, owner: int, vol: float) -> None:
        """GrainPool.payload_sink: grains that settled in a bucket join that tool's payload."""
        self._tool_slot(owner).payload_volume += vol

    def _grain_to_bed(self, p: np.ndarray, vol: float) -> bool:
        """GrainPool.vessel_sink: a grain that came to rest / landed over a truck bed, above its
        floor, joins that truck's load (the bed rule of genesis_wl._grain_to_bed)."""
        for tr in self.trucks:
            T = tr.T
            loc = T[:3, :3].T @ (np.asarray(p, float) - T[:3, 3])
            vl = tr.load
            if vl.inside(loc) and loc[2] > vl.floor - 0.05:
                vl.add(loc[:2], vol)
                tb = self.pool_log["to_bed"]
                tb[tr.name] = tb.get(tr.name, 0) + 1
                return True
        return False

    def _pool_update(self, dt: float) -> None:
        """Terrain rate: merge grains (payload of their owner / truck bed / terrain), proxy
        tracking error, dynamic-volume ledger of the pool."""
        tools = {}
        for name, o in POOL_OWNERS.items():
            T = self._tool_T(name)
            R, org = T[:3, :3], T[:3, 3]
            geom = self._tool_geom(name)
            # cutting-edge velocity, as genesis_wl and the terrain hooks give the pool
            edge = org + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
            prev = self._tool_prev.get(name)
            vel = np.zeros(3) if prev is None else (edge - prev) / dt
            self._tool_prev[name] = edge
            tools[o] = (geom, BucketPose(org, R, vel))
        self.pool.update_tools(tools, dt)
        lg = self.pool_log
        for name, px in self.proxies.items():
            e_p, e_a = px.check()
            lg["proxy_err_max_m"] = max(lg["proxy_err_max_m"], e_p)
            if e_p > 0.05 and len(lg["proxy_jumps"]) < 20:
                lg["proxy_jumps"].append((round(self.t, 2), name, round(e_p, 4), round(e_a, 2)))
        lg["dynamic_err_max_m3"] = max(lg["dynamic_err_max_m3"],
                                       abs(self.terrain.dynamic_volume - self.pool.active_volume))

    def pool_summary(self) -> dict | None:
        """Grain pool statistics for the run report (None without a pool)."""
        if self.pool is None:
            return None
        p = self.pool
        names = {o: n for n, o in POOL_OWNERS.items()}
        return {"n": p.n, "grain_cohesion": self.cfg.grain_cohesion, "stats": dict(p.stats),
                "by_tool": {names[o]: dict(v) for o, v in p.owner_stats.items()},
                "active_end": int(p.active.sum()), "cohesion_wall_s": p.cohesion_wall_s,
                **{k: v for k, v in self.pool_log.items()},
                "proxies": [px.summary() for px in self.proxies.values()]}

    # ------------------------------------------------------------------ display
    def _build(self) -> None:
        import genesis as gs
        c = self.cfg
        if not getattr(gs, "_initialized", False):
            gs.init(backend=gs.gpu if self.particles else gs.cpu, logging_level="warning",
                    seed=c.seed)
        _disable_marker_xray()
        extra = {}
        if self.particles:
            from coaria.backends.genesis_granular import solver_scene_kwargs
            extra = solver_scene_kwargs(self._gspec, self._granular_opts())
        # grains: room for their contacts (genesis_wl's bound); T0 only: Genesis' default
        pairs = {"max_collision_pairs": max(300, 12 * self.n_grains)} if self.n_grains else {}
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(
                dt=self.dt, substeps=self._substeps if self.particles else 2),
            **extra,
            # trucks: wheels hang from suspension hubs, never collide with their own chassis
            rigid_options=gs.options.RigidOptions(enable_self_collision=False, **pairs),
            vis_options=vis_options(self.quality),
            **scene_kwargs(self.quality),
            show_viewer=False)
        from coaria.backends import scene_assets as A
        ctr = (c.terrain_origin[0] + c.terrain_size[0] / 2,
               c.terrain_origin[1] + c.terrain_size[1] / 2)
        if c.scenery:
            add_quarry_collision(self.scene, ctr, c.seed, field=c.scenery_field)
        else:
            self.scene.add_entity(gs.morphs.Plane())
        # kinematic excavator and loader: drawn, not simulated, no collision. Physical: the
        # excavator is drawn the same way, posed from its simulated crawler; the
        # loader is genesis_wl's physical machine, drawn itself
        exc_urdf = self.exc.spec.urdf_path(self.out / "urdf")
        self.exc_robot = self.scene.add_entity(gs.morphs.URDF(file=str(exc_urdf), fixed=True),
                                               material=gs.materials.Kinematic())
        if self.physical:
            from coaria.backends.site_physical import PhysicalSiteCrawler
            self.exc.scene = self.scene  # the crawler lives in (and is stepped with) this scene
            pp = self.exc.cfg.physical_params
            if pp is None and c.scenery:
                # the quarry ground is a collision heightfield: sphere-pair rollers (a cylinder
                # shakes on it)
                from dataclasses import replace

                from coaria.backends.site_physical import crawler_params
                pp = replace(crawler_params(self.exc.spec.name), roller_shape="sphere_pair")
            self.exc._phys = PhysicalSiteCrawler(self.exc, pp)
            self.exc._phys.add_entities(self.scene, gs, self.out / "exc",
                                        particles=self.particles)
            lp = "loader" in self._gtools  # its bucket couples with the particles
            self.loader.add_entities(self.scene, gs, hollow_bucket=bool(self.n_grains) or lp,
                                     particles=self.particles, couple=lp)
            self.wl_robot = None
        else:
            self.wl_robot = self.scene.add_entity(gs.morphs.URDF(file=str(self.loader.urdf),
                                                                 fixed=True),
                                                  material=gs.materials.Kinematic())
        truck_urdf_path = self.out / "urdf" / "dump_truck.urdf"
        _write_atomic(truck_urdf_path, truck_urdf(self.trucks[0].spec,
                                                  suspension=self.trucks[0].suspension))
        # with particles the trucks do not couple with them: what falls into a bed joins its
        # heightfield load (`_granular_refresh`), the bed geometry is not a particle wall
        tmat = ({"needs_coup": False} if self.particles else {})
        truck_ents = [self.scene.add_entity(gs.morphs.URDF(file=str(truck_urdf_path),
                                                           visualization=False,
                                                           links_to_keep=["payload"]),
                                            material=gs.materials.Rigid(friction=1.0, **tmat))
                      for _ in self.trucks]
        if self.physical:  # the physical excavator's work-link colliders meet the trucks and
            # the loader (contact bit, site_physical.set_tool_masks; docs/contacts.md)
            from coaria.backends.site_physical import add_tool_affinity
            for ent in truck_ents:
                add_tool_affinity(ent)
            add_tool_affinity(self.loader.entity)
        if self.particles:
            self._add_granular_entities()
        elif self.n_grains:
            self._add_pool_entities()
        # CAD truck bodies (about 1e5 faces): kinematic URDF entities posed every frame; a debug
        # mesh re-drawn on every move leaks renderer memory (2026-12-06: OOM in the 4-camera run)
        self._truck_ents = {}
        if self.trucks[0].spec.name == "cad_truck":
            # display copy with a prismatic joint above each wheel: the wheels follow the
            # suspension travel and the rotation of the simulated (box and cylinder) truck
            from coaria.robots.cad_models import cad_model, urdf_text
            text = urdf_text(cad_model("cad_truck"))
            cad_urdf = self.out / "urdf" / "cad_truck_susp.urdf"
            _write_atomic(cad_urdf, add_wheel_suspension(
                text, [f"{w}_joint" for w in CAD_TRUCK_WHEELS]))
            self._truck_ents = {tr.name: self.scene.add_entity(
                gs.morphs.URDF(file=str(cad_urdf), fixed=True),
                material=gs.materials.Kinematic()) for tr in self.trucks}
        self.cams = {n: self.scene.add_camera(res=render_res(self.quality, c.camera_res),
                                              pos=(0, -15, 5),
                                              lookat=(0, 0, 1),
                                              fov=self._ego[n].vfov_deg if n in self._ego else 55,
                                              far=600,
                                              **camera_kwargs(self.quality))
                     for n in c.cameras}
        self.scene.build()
        if self.particles:  # before the trucks are placed: the warm-up resets the scene
            self._granular_post_build()
        elif self.pool is not None:
            self._pool_post_build()
        for tr, ent in zip(self.trucks, truck_ents, strict=True):
            tr.attach(ent)
        if self.physical:  # after the pool warm-up's scene reset, as the trucks
            self.exc._phys.post_build()
            self.exc._phys_sync()
            self.exc._update_tool()
            self.loader.post_build()
            if self.pool is not None or self.particles:  # the proxy starts at the simulated
                self._T_prev = self._proxy_targets()     # excavator's tool
        self._dofs = {}
        for key, ent in (("exc", self.exc_robot), ("wl", self.wl_robot)):
            if ent is None:
                continue
            self._dofs[key] = ([j.name for j in ent.joints if j.n_dofs],
                               [j.dofs_idx_local[0] for j in ent.joints if j.n_dofs])
        self.A = A
        rng = np.random.default_rng(c.seed + 3)
        self.mirror = make_mirror(self.scene, self.quality)
        if c.scenery:
            # background stockpiles clear of the truck lanes (y = 5.3 and -34)
            piles = [((ctr[0] - 26.0, ctr[1] + 40.0), 8.0, 4.5, (0.55, 0.53, 0.50)),
                     ((ctr[0] + 30.0, ctr[1] + 42.0), 7.0, 4.0, (0.66, 0.55, 0.42))]
            for i, m in enumerate(A.field_scenery(c.scenery_field, ctr, c.seed, piles,
                                                  plant=c.plant or False)):
                self._replace(f"scenery_{i}", m)
        self._noise = rng.normal(0, 1, self.terrain.height.shape)
        self._fnoise = (fractal_noise(self.terrain.height.shape, np.random.default_rng(c.seed + 11))
                        if self.quality.terrain_detail else None)
        self._h0 = self.terrain.height.copy()
        self.pipe = CameraPipeline(self.quality, c.cameras, c.seed, res=c.camera_res)
        if c.cameras:
            from coaria.rendering.payload_heap import warm_up as warm_up_payload_heap
            warm_up_payload_heap()  # payload heap kernels: at setup, not at the first draw
        self._tiles = A.TerrainTiles(self.terrain.height.shape)
        self._truck_mesh = {tr.name: A.truck_mesh(tr.spec)
                            for tr in self.trucks if tr.name not in self._truck_ents}
        self._truck_drawn = {}
        self._built = True

    def _replace(self, key: str, mesh, T=None) -> None:
        if self.mirror is not None:  # ray tracer: LuisaRender shapes instead of debug meshes
            self.mirror.set(key, mesh, T)
            return
        self._dbg_sig.pop(key, None)
        # the drawn mesh is rewritten in place when it can be (marker_inplace): no new
        # renderer node, so no rebuild of the renderer's primitive table
        marker_inplace.replace(self.scene, self._dbg, self._dbg_T, key, mesh, T)

    def _place(self, key: str, same, build, T: np.ndarray) -> None:
        """Draw the debug mesh `key` at `T`, keeping the drawn mesh when `same(signature)` holds
        for the signature it was built with: then only its pose is updated
        (`scene.update_debug_objects`), without a new mesh upload and renderer node. `build()`
        returns (mesh, signature); the mesh None removes it."""
        held = self._dbg_sig.get(key)
        if self.mirror is None and held is not None and key in self._dbg and same(held[0]):
            if not np.array_equal(held[1], T):
                self.scene.update_debug_objects([self._dbg[key]], [T])
                self._dbg_T[key] = np.array(T, float, copy=True)
                self._dbg_sig[key] = (held[0], np.array(T, copy=True))
            return
        mesh, sig = build()
        self._replace(key, mesh, T)
        if mesh is not None and self.mirror is None:
            self._dbg_sig[key] = (sig, np.array(T, copy=True))

    def _pose_entities(self, poses) -> None:
        """Pose the drawn kinematic entities: (entity, dof values, local dof indices, T) each.
        One solver call each for the dofs, the base positions and the base orientations of all
        of them (instead of three calls per entity), per solver."""
        by_solver: dict = {}
        for ent, q, idx, T in poses:
            by_solver.setdefault(id(ent._solver), (ent._solver, []))[1].append((ent, q, idx, T))
        for solver, items in by_solver.values():
            dofs = np.concatenate([ent._dof_start + np.asarray(idx, int)
                                   for ent, _, idx, _ in items])
            solver.set_dofs_position(np.concatenate([np.asarray(q, float)
                                                     for _, q, _, _ in items]), dofs)
            links = [ent.base_link_idx for ent, *_ in items]
            solver.set_base_links_pos(np.stack([T[:3, 3] for *_, T in items]), links,
                                      relative=True)
            solver.set_base_links_quat(np.stack([_R_to_quat(T[:3, :3]) for *_, T in items]),
                                       links, relative=True)

    def _pose_cad_truck(self, tr, ent, T: np.ndarray) -> None:
        """CAD truck display from the simulated truck: chassis pose, wheel angles and the
        suspension travel (display q = simulated q - design compression; the CAD geometry is the
        design ride height)."""
        if not hasattr(self, "_cad_truck_dofs"):
            names = {j.name: j.dofs_idx_local[0] for j in ent.joints if j.n_dofs}
            self._cad_truck_dofs = (
                [names[f"{w}_joint"] for w in CAD_TRUCK_WHEELS],
                [names[f"{w}_joint{SUSP_SUFFIX}"] for w in CAD_TRUCK_WHEELS])
        spin_idx, susp_idx = self._cad_truck_dofs
        q, idx = cad_truck_wheel_q(tr, spin_idx, susp_idx)
        return ent, q, idx, T

    def _pose_robot(self, key: str, ent, q: dict, T: np.ndarray):
        names, idx = self._dofs[key]
        return ent, [q.get(n, 0.0) for n in names], idx, T

    def _render(self) -> None:
        if not self._built:
            self._build()
        t0 = time.perf_counter()
        A, t = self.A, self.terrain
        q = dict(self.exc.q)
        q.update(self.exc._linkage(q))
        poses = [self._pose_robot("exc", self.exc_robot, q, self.exc.base_T())]
        if self.wl_robot is not None:  # (physical: the simulated loader is drawn itself)
            poses.append(self._pose_robot("wl", self.wl_robot, self.loader.display_q(),
                                          self.loader.base_T()))
        if t.revision != self._drawn_rev:
            # only the changed tiles are coloured and re-uploaded
            dirty = self._tiles.dirty(t.height)
            cols = terrain_tile_colors(t.height, t.base, t.cell, self.material.color,
                                       [sl for _, sl in dirty],
                                       noise=self._noise, noise_amp=0.05, pile_height=2.0,
                                       shade=(0.8, 0.25), detail=self.quality.terrain_detail,
                                       h0=self._h0, fnoise=self._fnoise)
            for (key, sl), col in zip(dirty, cols, strict=True):
                X, Y, Z, m = A.terrain_tile_arrays(t, sl)
                self._replace(key, A.grid_mesh(X, Y, Z, col, mask=m))
            self._drawn_rev = t.revision
        # bucket contents (the material inside the bucket; drawn in the bucket frame)
        for key, slot, geom, T in (
                ("pay_exc", self.exc_slot, self.exc.spec.tool.geometry,
                 self.exc.link_T(self.exc.spec.tool.link)),
                ("pay_wl", self.loader.slot, self.loader.spec.bucket,
                 self.loader.link_T(self.loader.spec.bucket_link))):
            if slot.payload_volume > 0.005:
                # heap (rough top, repose across the width), not an extruded prism; its shape
                # depends on the volume and on the world up in the bucket frame alone, so it is
                # rebuilt when one of them changed (PAYLOAD_REBUILD), else only moved
                v, up = slot.payload_volume, T[2, :3].copy()

                def build(T=T, geom=geom, v=v, up=up):
                    surf = payload_heap(t, geom, BucketPose(T[:3, 3], T[:3, :3]),
                                        v, geom.width / 2 - 0.08, shrink=0.95)
                    return (None if surf is None
                            else A.heap_mesh(surf, self.material.color)), (v, up)
                self._place(key, lambda s, v=v, up=up: payload_same(s, v, up), build, T)
            else:
                self._replace(key, None)
        for tr in self.trucks:
            T = tr.T
            # a truck that has left stays at the end of its route (still in view)
            moved = self._truck_drawn.get(tr.name) is None or \
                not np.allclose(self._truck_drawn[tr.name][0], T)
            if tr.name in self._truck_ents:  # every frame: wheels turn and move on their springs
                poses.append(self._pose_cad_truck(tr, self._truck_ents[tr.name], T))
            elif moved:
                self._place(tr.name, lambda s: True,
                            lambda tr=tr: (self._truck_mesh[tr.name], None), T)
            h = tr.load.hf
            if moved or self._truck_drawn[tr.name][1] != h.revision:
                dh = h.height - h.base
                if dh.max() > 0.01:
                    def build(tr=tr, dh=dh, rev=h.revision):
                        col = np.asarray(self.material.color)[None, None] * (
                            0.82 + 0.25 * np.clip(dh / 1.2, 0, 1)[..., None])
                        return A.vessel_load_mesh(tr.load, col), rev
                    # the same load moved with its truck: only re-posed
                    self._place(tr.name + "_load", lambda s, r=h.revision: s == r, build, T)
                self._truck_drawn[tr.name] = (T.copy(), h.revision)
        self._pose_entities(poses)
        if self.pool is not None:
            self.pool.show_active()
        t1 = time.perf_counter()
        cf = self._cam_frames
        # one current GL context for all the cameras of the tick (gl_context)
        with gl_context.holding(self.cams.values()):
            cf.begin(self.pipe)  # deferred: the images of the previous camera tick
            for k, (name, cam) in enumerate(self.cams.items()):
                pos, look, *up = self.camera_pose(name)
                cam.set_pose(pos=np.asarray(pos, float), lookat=np.asarray(look, float),
                             up=tuple(up[0]) if up else (0.0, 0.0, 1.0))
                # the scene is never stepped: force the renderer to re-read the entity poses.
                # acquisition time: the state just drawn
                cf.render(self.pipe, name, cam, self.t_ns, force_render=k == 0)
            cf.end(self.pipe)
        self.timing["vis"] += t1 - t0
        self.timing["render"] += time.perf_counter() - t1

    def flush_render(self) -> int:
        """Read back the images still pending (render_mode "deferred": the last camera tick of a
        run) into `frames`; the number read (0 in sync mode)."""
        if not self._built:
            return 0
        t = time.perf_counter()
        with gl_context.holding(self.cams.values()):
            n = self._cam_frames.flush(self.pipe)
        self.timing["render"] += time.perf_counter() - t
        return n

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
                           MATERIALS[cfg.material])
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
