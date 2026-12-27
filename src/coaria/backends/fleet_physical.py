"""Dynamic variant of the fleet's wheel loader: `FleetConfig.motion="dynamic"`.

The loader is the physical wheel loader of `genesis_wl` (action mode, the machine of
`run_dig.py` / `run_truck_loading.py`) placed in the fleet's Genesis scene: the same URDF entity
(hollow bucket with the grain pool, wheel suspension springs, URDF mimic joints), the same dof
binding (`parts.loader_dynamics.bind_loader`), wheel-velocity drive with the tractive torque limit
and stiff articulation / boom / bucket position PDs
(`parts.loader_dynamics.configure_action_actuators`), and the same Action targets, link poses and
support boxes, one per wheel, that follow the T0 heightfield under it
(`parts.loader_dynamics.LoaderBody`).
Two differences from genesis_wl:
- the articulation / boom / bucket torques are limited (`PhysicalLoaderParams.joint_torque`,
  provisional; genesis_wl's action mode has 1e7 N m, i.e. no limit),
- the T0 bucket reaction goes through `site_physical.tool_reaction` (the cutting part resists
  the edge motion only, at most what stops the machine in one step, never pushes; the payload
  weight at the profile centroid; all clamped to 1.25 W), as the physical crawlers. With a
  digging resistance other than "simple" it is that of genesis_wl (`LoaderBody.resist`), the
  resistance clamped to 1.25 W.

The excavator of the physical fleet is `site_unit.CrawlerUnit` (cad_backhoe), stepped by the fleet.
The dump trucks are the fleet's rigid `DumpTruck`s in both variants.

Imports Genesis only through the entities / scene handed in (no module-level import).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from coaria.backends.parts.loader_dynamics import (
    ACTION_ARM_KP,
    ACTION_ARM_KV,
    LoaderBody,
    _pose_of,
    bind_loader,
    configure_action_actuators,
)
from coaria.backends.parts.loader_kinematics import KinematicLoaderConfig
from coaria.backends.parts.tool import _ToolSlot, tool_pose, tool_step
from coaria.backends.parts.util import _np
from coaria.backends.parts.wheel_support import warm_up_wheel_support
from coaria.backends.site_physical import GRAVITY, REACTION_CLAMP_W, tool_reaction
from coaria.core.contracts import Action, Observation, RobotState, Stamp
from coaria.robots.dump_truck import pose_matrix
from coaria.robots.site_commands import SiteJointCommand
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.heightfield import BucketPose, HeightfieldTerrain

ROLES = ("steering", "boom", "bucket")


@dataclass
class PhysicalLoaderParams:
    """Provisional actuator values of the fleet's physical wheel loader (not machine data).
    joint_torque: articulation / boom / bucket torque limits (N m, both directions): 1.5 x the
    largest torque of the fleet run with unlimited actuators (20 Hz samples, from 0.5 s after
    each loader phase change: 90.9 / 996 / 359 kN m), rounded. The
    boom and bucket carry the uncalibrated T0 crowd reaction; the relief-pressure values of the
    machine-level drive model (0.4 / 1.0 / 0.4 MN m) are just below that need."""
    joint_torque: dict = field(default_factory=lambda: {
        "steering": 1.4e5, "boom": 1.5e6, "bucket": 5.5e5})
    tractive_force: float = 200e3  # N at the wheels (genesis_wl's default; wheel torque F/4 r)
    reaction_clamp_w: float = REACTION_CLAMP_W
    reaction_tau: float = 0.1  # s, low-pass of the edge velocity the reaction opposes


class PhysicalLoader(LoaderBody):
    """The fleet's wheel loader as genesis_wl's physical machine. The command and the state are
    those of `parts.loader_kinematics.KinematicLoader` (`action` or `send`, `observe`, `base_T`,
    `link_T`, `slot`, `q`, `x`, `y`, `yaw`, `v`, `edge`, `last`), but a tick is split around the shared scene step: `tick`
    (action -> targets, terrain interaction at the bucket pose of the last step, bucket
    reaction) and `support` (wheel support boxes) before it, `sync` (read the simulated state)
    after it. A `parts.unit.SyncedUnit`.

    The base and bucket poses are those of the last `sync`; other links are read live. Before
    `post_build` the machine stands at its start pose with the joints at 0."""

    def __init__(self, cfg: KinematicLoaderConfig, material, out_dir: Path,
                 params: PhysicalLoaderParams | None = None) -> None:
        super().__init__(MODELS[cfg.model], cfg, out_dir)
        self.p = params or PhysicalLoaderParams()
        self.material = material
        self.slot = _ToolSlot()
        self.tau_lim = np.array([float(self.p.joint_torque[r]) for r in ROLES])
        self.reset()

    # -- build
    def add_entities(self, scene, gs, hollow_bucket: bool, particles: bool = False,
                     couple: bool = False, visible: bool = True) -> None:
        """visible: False when another scene draws the machine. particles: the scene has an MPM patch. couple: this loader's tool uses
        it, so the machine couples with the particles itself (genesis_wl's physical dig: the
        hollow bucket, wheels and body, `coup_friction` 0.5; no proxy); else it does not couple
        (`needs_coup=False`). The support boxes never couple (genesis_wl)."""
        s = self.spec
        x, y, yaw = self.cfg.start
        self._urdf_sim = s.urdf_path(self.out_dir / "urdf", hollow_bucket=hollow_bucket)
        mat, smat = {}, {}
        if particles:
            mat = {"material": gs.materials.Rigid(coup_friction=0.5) if couple
                   else gs.materials.Rigid(needs_coup=False)}
            smat = {"material": gs.materials.Rigid(needs_coup=False)}
        self.entity = scene.add_entity(gs.morphs.URDF(file=str(self._urdf_sim),
                                                      visualization=visible,
                                                      pos=(x, y, s.spawn_height),
                                                      euler=(0.0, 0.0, math.degrees(yaw))),
                                       **mat)
        # one support box per wheel (genesis_wl's boxes and parking spots)
        self.supports = [scene.add_entity(gs.morphs.Box(pos=(-120.0 - 3 * k, 30.0, -2.0),
                                                        size=(2.0, 0.8, 1.0), fixed=True,
                                                        visualization=False), **smat)
                         for k in range(len(s.wheel_joints))]
        self.scene = scene

    def post_build(self) -> None:
        """Bind the entities, set the gains and torque limits, go to the start pose."""
        e = self.entity
        d = self.d = bind_loader(e, self.spec, self._urdf_sim)
        e.set_dofs_kp(np.array(ACTION_ARM_KP), d.arm_dofs)
        e.set_dofs_kv(np.array(ACTION_ARM_KV), d.arm_dofs)
        self.wheel_tau = self.p.tractive_force / len(d.wheel_dofs) * self.spec.wheel_radius
        configure_action_actuators(e, d, self.wheel_tau, arm_force=self.tau_lim)
        self.support_links = np.array([b.base_link.idx for b in self.supports], dtype=int)
        self.mass = float(np.sum(_np(e.get_mass())))
        self._qpos0 = _np(e.get_qpos()).copy()
        # wheel-support kernel (numba): compile / load now, not in the first tick
        warm_up_wheel_support(_np(self.scene.sim.rigid_solver.get_links_quat(d.wheel_links)).dtype)
        self.reset()

    # -- state
    def reset(self, terrain: HeightfieldTerrain | None = None) -> None:
        """No command, targets to 0, statistics cleared; once built also the start pose at
        standstill. `terrain` is not used."""
        super().reset(terrain)
        self.action: Action | None = None
        self.joint_cmd: SiteJointCommand | None = None
        self.targets_log = np.zeros(4)
        self.q = {j.name: 0.0 for j in self.kin.joints.values() if j.type != "fixed"}
        self.v = 0.0
        self.edge = np.zeros(3)
        self._prev_edge = None
        self.last = None
        self._T = pose_matrix(*self.cfg.start)
        self._T[2, 3] = self.spec.spawn_height
        self._T_bucket = self.kin.link_transform(self.spec.bucket_link, self.q, self._T)
        self._reset_stats()
        if self.d is not None:  # built
            self.restart()

    def restart(self) -> None:
        """Put the body to the start pose at standstill and read it."""
        self.entity.set_qpos(self._qpos0)
        self.entity.zero_all_dofs_velocity()
        self.sync()
        self._reset_stats()

    def _reset_stats(self) -> None:
        self.ticks = 0
        self.tau_max = np.zeros(3)
        self.sat_ticks = np.zeros(3, int)
        self.wheel_sat_ticks = 0
        self.reaction_max = 0.0
        self.support_active_ticks = 0
        self.pitch_max = 0.0
        self.roll_max = 0.0

    def observe(self, stamp: Stamp) -> Observation:
        s = self.spec
        return Observation(stamp, RobotState(self.v, self.q[s.steer_joint], self.q[s.boom_joint],
                                             self.q[s.bucket_joint]))

    @property
    def x(self) -> float:
        return float(self._T[0, 3])

    @property
    def y(self) -> float:
        return float(self._T[1, 3])

    @property
    def yaw(self) -> float:
        return math.atan2(self._T[1, 0], self._T[0, 0])

    def joint_velocity(self) -> dict[str, float]:
        """Velocities [rad/s] of the simulated work joints now; empty without a body."""
        if self.d is None:
            return {}
        s, d, dq = self.spec, self.d, _np(self.entity.get_dofs_velocity())
        return {j: float(dq[i]) for j, i in ((s.steer_joint, d.steer_dof),
                                             (s.boom_joint, d.boom_dof),
                                             (s.bucket_joint, d.bucket_dof))}

    def base_twist(self) -> tuple[np.ndarray, np.ndarray] | None:
        """Linear and angular velocity of the simulated base link (at its origin, world frame)
        now; None without a body."""
        if self.d is None:
            return None
        return (_np(self.entity.get_vel()).astype(float).reshape(3),
                _np(self.entity.get_ang()).astype(float).reshape(3))

    def drive_velocity(self) -> list[float]:
        """Spin [rad/s] of the simulated wheels now, in the order of the spec."""
        if self.d is None:
            return [0.0] * len(self.spec.wheel_joints)
        dq = _np(self.entity.get_dofs_velocity())
        return [float(dq[i]) for i in self.d.wheel_dofs]

    def display_q(self) -> dict[str, float]:
        """Values of every simulated joint (wheels, suspension and linkage too), read now."""
        if self.d is None:
            return dict(self.q)
        q = _np(self.entity.get_dofs_position())
        return {j.name: float(q[j.dofs_idx_local[0]]) for j in self.entity.joints
                if j.n_dofs == 1}

    def base_T(self) -> np.ndarray:
        """4x4 world pose of the base link at the last `sync`."""
        return self._T.copy()

    def link_T(self, link: str) -> np.ndarray:
        """4x4 world pose of a URDF link: the bucket link at the last `sync`, any other link
        now (`LoaderBody.link_T`)."""
        if link == self.spec.bucket_link:
            return self._T_bucket.copy()
        if self.entity is None:
            return self.kin.link_transform(link, self.q, self._T)
        return super().link_T(link)

    # -- every tick
    def send(self, cmd: SiteJointCommand) -> None:
        """Joint-level command (the inputs of `loader_joint_schema`): it replaces the Action and
        holds until the next one."""
        self.joint_cmd = cmd

    def _joint_inputs(self) -> np.ndarray:
        """Rates of the articulation, boom, bucket and wheels [rad/s] within their limits."""
        c, s, r = self.cfg, self.spec, self.joint_cmd.rates
        w = c.max_speed / s.wheel_radius
        lim = [(s.steer_joint, c.steer_rate), (s.boom_joint, c.boom_rate),
               (s.bucket_joint, c.bucket_rate), *((n, w) for n in s.wheel_joints)]
        return np.array([float(np.clip(r.get(n, 0.0), -m, m)) for n, m in lim])

    def _effort_limit(self) -> np.ndarray:
        return self.tau_lim

    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Before the scene step: the joint command, else the Action valid at `t_ns` (else stop /
        hold) -> wheel and joint targets; the bucket (pose of the last step) meets the terrain with this tool's
        slot swapped in; its reaction goes to the bucket link (resisting only)."""
        if self.joint_cmd is not None:
            self.targets_log = self.apply_joint(self._joint_inputs(), dt)
        else:
            a = self.action
            if a is not None and not (a.stamp.ns <= t_ns < a.valid_until_ns):
                a = None
            self.targets_log = self.apply_action(a, dt)
        g = self.tool_geometry
        T = self._T_bucket
        pose, edge = tool_pose(g, T[:3, 3], T[:3, :3], self._prev_edge, dt)
        self._prev_edge = self.edge = edge
        self.last = rep = tool_step(terrain, g, pose, edge, dt, slot=self.slot)
        if terrain.resistance.name == "simple":
            self._reaction(rep, pose, edge, dt)
        else:
            self.resist(self.slot.last_resistance, rep.force_weight, pose, edge, dt,
                        self.p.reaction_clamp_w * self.mass * GRAVITY)
            self.reaction_max = max(self.reaction_max, self.reaction_last)

    def _reaction(self, rep, pose: BucketPose, edge: np.ndarray, dt: float) -> None:
        cxz = np.asarray(self.spec.bucket.profile_xz).mean(0)
        centroid = pose.origin + pose.rotation @ np.array([cxz[0], 0.0, cxz[1]])
        p = self.p
        a = min(dt / p.reaction_tau, 1.0) if p.reaction_tau > 0 else 1.0
        self.v_edge_f = self.v_edge_f + a * (np.asarray(pose.velocity, float) - self.v_edge_f)
        f, torque, _ = tool_reaction(rep, edge, centroid, pose.origin, pose.velocity, self.mass,
                                     dt, p.reaction_clamp_w * self.mass * GRAVITY,
                                     v_dir=self.v_edge_f)
        n = float(np.linalg.norm(f))
        self.reaction_max = max(self.reaction_max, n)
        if n > 0:
            self.scene.sim.rigid_solver.apply_links_external_wrench(
                force=f[None], torque=torque[None], links_idx=[self.d.bucket_link_idx])

    def support(self, terrain: HeightfieldTerrain) -> None:
        """`LoaderBody.support`, and count the ticks with a wheel on its box."""
        super().support(terrain)
        if self.support_active.any():
            self.support_active_ticks += 1

    def sync(self) -> None:
        """After the scene step: base and bucket poses, forward speed, joint values, torques."""
        e, d, s = self.entity, self.d, self.spec
        self._T = _pose_of(e)
        R = self._T[:3, :3]
        self._T_bucket = _pose_of(e.get_link(s.bucket_link))
        self.v = float(_np(e.get_vel()) @ R[:, 0])  # rear-body forward speed (genesis_wl)
        qa = _np(e.get_dofs_position())
        self.q[s.steer_joint] = float(qa[d.steer_dof])
        self.q[s.boom_joint] = float(qa[d.boom_dof])
        self.q[s.bucket_joint] = float(qa[d.bucket_dof])
        tau = e.get_dofs_control_force(d.arm_dofs)
        if tau is not None:
            self.ticks += 1
            t_ = np.abs(_np(tau).astype(float))
            self.tau_max = np.maximum(self.tau_max, t_)
            self.sat_ticks += t_ >= 0.999 * self.tau_lim
            tw = e.get_dofs_control_force(d.wheel_dofs)
            if tw is not None and np.any(np.abs(_np(tw)) >= 0.999 * self.wheel_tau):
                self.wheel_sat_ticks += 1
        pitch = math.asin(float(np.clip(R[2, 0], -1.0, 1.0)))
        roll = math.atan2(R[2, 1], R[2, 2])
        self.pitch_max = max(self.pitch_max, abs(pitch))
        self.roll_max = max(self.roll_max, abs(roll))

    def summary(self) -> dict:
        return {
            "model": ("genesis_wl physical wheel loader (action mode: wheel velocity with the "
                      "tractive torque limit, articulation / boom / bucket position PD), wheel "
                      "support boxes; bucket reaction resisting only"),
            "mass_kg": round(getattr(self, "mass", 0.0), 1),
            "joint_torque_limit_Nm": dict(zip(ROLES, self.tau_lim.tolist(), strict=True)),
            "joint_torque_max_Nm": dict(zip(ROLES, np.round(self.tau_max, 1).tolist(),
                                            strict=True)),
            "joint_saturated_ticks": dict(zip(ROLES, self.sat_ticks.tolist(), strict=True)),
            "joint_kp": list(ACTION_ARM_KP), "joint_kv": list(ACTION_ARM_KV),
            "ticks": self.ticks,
            "wheel_torque_limit_Nm": round(getattr(self, "wheel_tau", 0.0), 1),
            "wheel_saturated_ticks": self.wheel_sat_ticks,
            "reaction_clamp_N": round(self.p.reaction_clamp_w * getattr(self, "mass", 0.0)
                                      * GRAVITY, 1),
            "reaction_max_N": round(self.reaction_max, 1),
            "support_active_ticks": self.support_active_ticks,
            "pitch_max_deg": round(math.degrees(self.pitch_max), 2),
            "roll_max_deg": round(math.degrees(self.roll_max), 2),
        }
