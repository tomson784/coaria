"""Kinematic wheel loader (`KinematicLoader`), the joint-level command schema of a wheel loader
(`loader_joint_schema`) and the handling of kinematic tool pose jumps
(`POOL_JUMP_SPEED`, `carry_grains`, `_calm_pose`), shared by every scene. No Genesis import.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from coaria.backends.parts.grain_pool import _inside_profile
from coaria.backends.parts.tool import _ToolSlot, tool_pose, tool_step
from coaria.backends.parts.util import _np, _rot_y, _rot_z
from coaria.core.contracts import Action, Observation, RobotState, Stamp
from coaria.core.machine import MachineSchema, joint_rate_schema
from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD
from coaria.robots.kinematics import URDFKinematics
from coaria.robots.site_commands import SiteJointCommand
from coaria.robots.wheel_loader import MODELS, WheelLoaderSpec
from coaria.robots.wheel_suspension import wheel_mount
from coaria.terrain.heightfield import BucketGeometry, BucketPose, HeightfieldTerrain


@dataclass
class KinematicLoaderConfig:
    model: str = "cad_wl"
    start: tuple[float, float, float] = (0.0, 0.0, 0.0)  # rear axle (base link) x, y, yaw
    max_speed: float = 3.0  # same actuator limits as GenesisWLConfig
    accel: float = 1.5
    steer_rate: float = 0.5
    boom_rate: float = 0.35
    bucket_rate: float = 0.8


def loader_joint_schema(spec: WheelLoaderSpec, cfg) -> MachineSchema:
    """Joint-level command schema of a wheel-loader model (provisional):
    `<model>_joints/0.1`, inputs in the order articulation, boom, bucket (URDF joint names,
    COARIA signs: left / raise / curl positive) then the wheels (`spec.wheel_joints`, forward
    roll positive). Limits: the steer / boom / bucket rates and max_speed / wheel_radius for the
    wheels of `cfg`, a GenesisWLConfig or KinematicLoaderConfig (provisional simulation values,
    not machine data)."""
    w = cfg.max_speed / spec.wheel_radius
    return joint_rate_schema(
        f"{spec.name}_joints",
        ((spec.steer_joint, cfg.steer_rate), (spec.boom_joint, cfg.boom_rate),
         (spec.bucket_joint, cfg.bucket_rate)),
        tuple((n, w) for n in spec.wheel_joints))


class KinematicLoader:
    """Articulated wheel loader moved kinematically (no tyre slip, no traction limit, no
    stalling in the pile): rear axle speed / articulation rate -> rear-body yaw rate
    w = (v sin g - Lf dg/dt) / (Lr cos g + Lf) (the model of TruckLoadingPolicy's odometry).
    Contract Observation / Action as the Genesis wheel-loader backend (provisional), or
    joint-level commands (`send`, the inputs of `loader_joint_schema`): the mean wheel speed is
    the travel speed, the work joints follow their rates, all within the same limits.
    A `parts.unit.ToolUnit`."""

    def __init__(self, cfg: KinematicLoaderConfig, material, out_dir: Path) -> None:
        self.cfg = cfg
        self.spec = MODELS[cfg.model]
        self.tool_geometry = self.spec.bucket
        self.urdf = self.spec.urdf_path(out_dir / "urdf")
        self.kin = URDFKinematics(self.urdf)
        self.material = material
        k, s = self.kin, self.spec
        self.Lr = float(k.joints[s.steer_joint].origin[0, 3])
        self.Lf = float(wheel_mount(k, s.wheel_joints[2])[0, 3])
        self.lim = {j: k.limits(j) for j in (s.steer_joint, s.boom_joint, s.bucket_joint)}
        self.slot = _ToolSlot()
        self.reset()

    def reset(self, terrain: HeightfieldTerrain | None = None) -> None:
        """Start pose, joints at 0, no Action and no joint command. `terrain` is not used: the
        axles stay at the height of flat ground until `place` or the first `advance`."""
        self.x, self.y, self.yaw = self.cfg.start
        self.v = 0.0
        self.q = {j.name: 0.0 for j in self.kin.joints.values() if j.type != "fixed"}
        self.v_t = 0.0
        self.base_z, self.pitch = self.spec.wheel_radius, 0.0
        self.action: Action | None = None
        self.joint_cmd: SiteJointCommand | None = None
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

    def send(self, cmd: SiteJointCommand) -> None:
        """Joint-level command: it replaces the Action and holds until the next one."""
        self.joint_cmd = cmd

    def joint_velocity(self) -> dict[str, float]:
        """Measured work-joint velocities: none without a simulated body (as `SiteUnit`)."""
        return {}

    def base_twist(self) -> None:
        """Measured velocity of the base link: none without a simulated body (as `SiteUnit`)."""
        return

    def drive_velocity(self) -> list[float]:
        """Wheel speeds [rad/s] of the travel speed (no slip), in the order of the spec."""
        return [self.v / self.spec.wheel_radius] * len(self.spec.wheel_joints)

    def base_T(self) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3] = _rot_z(self.yaw) @ _rot_y(-self.pitch)
        T[:3, 3] = (self.x, self.y, self.base_z)
        return T

    def link_T(self, link: str) -> np.ndarray:
        return self.kin.link_transform(link, self.q, self.base_T())

    def tool_T(self) -> np.ndarray:
        """4x4 world pose of the bucket link."""
        return self.link_T(self.spec.bucket_link)

    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """`advance` the machine, then the bucket's terrain interaction at the new pose."""
        self.advance(dt, t_ns, terrain)
        g = self.tool_geometry
        T = self.tool_T()
        pose, edge = tool_pose(g, T[:3, 3], T[:3, :3], self._prev_edge, dt)
        self._prev_edge = self.edge = edge
        self.last = tool_step(terrain, g, pose, edge, dt, slot=self.slot)

    def advance(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Integrate the joint command, else the Action valid at `t_ns`, over dt (pose and
        joints) and place the axles on `terrain`; no tool interaction (genesis_wl's kinematic
        variant runs its own)."""
        c, s, a = self.cfg, self.spec, self.action
        g0 = self.q[s.steer_joint]
        if self.joint_cmd is not None:
            r = self.joint_cmd.rates
            omega = sum(float(r.get(n, 0.0)) for n in s.wheel_joints) / len(s.wheel_joints)
            v_cmd = float(np.clip(omega * s.wheel_radius, -c.max_speed, c.max_speed))
            dg = float(r.get(s.steer_joint, 0.0)) * dt
            br = float(np.clip(r.get(s.boom_joint, 0.0), -c.boom_rate, c.boom_rate))
            kr = float(np.clip(r.get(s.bucket_joint, 0.0), -c.bucket_rate, c.bucket_rate))
        elif a is None or not (a.stamp.ns <= t_ns < a.valid_until_ns):
            v_cmd, dg, br, kr = 0.0, 0.0, 0.0, 0.0  # hold (Mock timeout)
        else:
            v_cmd = float(np.clip(a.target_vehicle_velocity, -c.max_speed, c.max_speed))
            # COARIA angle limit (as in genesis_wl action mode); the URDF stop below still applies
            g_cmd = float(np.clip(a.target_articulation_angle,
                                  -ARTICULATION_LIMIT_RAD, ARTICULATION_LIMIT_RAD))
            br = float(np.clip(a.target_boom_velocity, -c.boom_rate, c.boom_rate))
            kr = float(np.clip(a.target_bucket_velocity, -c.bucket_rate, c.bucket_rate))
            dg = g_cmd - g0
        self.v += float(np.clip(v_cmd - self.v, -c.accel * dt, c.accel * dt))
        g1 = float(np.clip(g0 + np.clip(dg, -c.steer_rate * dt, c.steer_rate * dt),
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
        self.place(terrain)

    def place(self, terrain: HeightfieldTerrain) -> None:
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

    _place = place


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
