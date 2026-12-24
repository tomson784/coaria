"""Dynamic variant of the fleet's wheel loader: `FleetConfig.motion="dynamic"`.

The loader is the physical wheel loader of `genesis_wl` (action mode, the machine of
`run_dig.py` / `run_truck_loading.py`) placed in the fleet's Genesis scene: the same URDF entity
(hollow bucket with the grain pool, wheel suspension springs, URDF mimic joints), the same dof
binding (`genesis_wl.bind_loader`), wheel-velocity drive with the tractive torque limit and stiff
articulation / boom / bucket position PDs (`genesis_wl.configure_action_actuators`,
`apply_action_targets`), and one support box per wheel that follows the T0 heightfield under it
(`genesis_wl.wheel_support_poses`). Two differences from genesis_wl:
- the articulation / boom / bucket torques are limited (`PhysicalLoaderParams.joint_torque`,
  provisional; genesis_wl's action mode has 1e7 N m, i.e. no limit),
- the T0 bucket reaction goes through `site_physical.tool_reaction` (the cutting part resists
  the edge motion only, at most what stops the machine in one step, never pushes; the payload
  weight at the profile centroid; all clamped to 1.25 W), as the physical crawlers.

The excavator of the physical fleet is `site_physical.PhysicalSiteCrawler` on the fleet's
`SiteSimulator` (cad_backhoe), stepped by the fleet (`SiteSimulator.crawler_pre` / `crawler_post`).
The dump trucks are the fleet's rigid `DumpTruck`s in both variants.

Imports Genesis only through the entities / scene handed in (no module-level import).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from coaria.backends.genesis_fleet import KinematicLoaderConfig, _ToolSlot
from coaria.backends.genesis_wl import (
    ACTION_ARM_KP,
    ACTION_ARM_KV,
    _np,
    _quat_to_R,
    apply_action_targets,
    bind_loader,
    configure_action_actuators,
    warm_up_wheel_support,
    wheel_support_poses,
)
from coaria.backends.site_physical import GRAVITY, REACTION_CLAMP_W, tool_reaction
from coaria.core.contracts import Action, Observation, RobotState, Stamp
from coaria.robots.kinematics import URDFKinematics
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


class PhysicalLoader:
    """The fleet's wheel loader as genesis_wl's physical machine. Same interface as
    `genesis_fleet.KinematicLoader` (`action`, `observe`, `base_T`, `link_T`, `slot`, `q`, `v`,
    `edge`, `last`), but a tick is split around the shared scene step: `pre_step` (action ->
    targets, terrain interaction at the bucket pose of the last step, bucket reaction, wheel
    support) and `post_step` (read the simulated state)."""

    def __init__(self, cfg: KinematicLoaderConfig, material, out_dir: Path,
                 params: PhysicalLoaderParams | None = None) -> None:
        self.cfg = cfg
        self.p = params or PhysicalLoaderParams()
        self.spec = MODELS[cfg.model]
        self.out_dir = Path(out_dir)
        self.urdf = self.spec.urdf_path(self.out_dir / "urdf")  # policy geometry (as kinematic)
        self.kin = URDFKinematics(self.urdf)
        self.material = material
        self.slot = _ToolSlot()
        self.tau_lim = np.array([float(self.p.joint_torque[r]) for r in ROLES])
        self.entity = None
        self.reset()

    # -- build
    def add_entities(self, scene, gs, hollow_bucket: bool, particles: bool = False,
                     couple: bool = False) -> None:
        """particles: the scene has an MPM patch. couple: this loader's tool uses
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
        e = self.entity
        d = self.d = bind_loader(e, self.spec, self._urdf_sim)
        e.set_dofs_kp(np.array(ACTION_ARM_KP), d.arm_dofs)
        e.set_dofs_kv(np.array(ACTION_ARM_KV), d.arm_dofs)
        self.wheel_tau = self.p.tractive_force / len(d.wheel_dofs) * self.spec.wheel_radius
        configure_action_actuators(e, d, self.wheel_tau, arm_force=self.tau_lim)
        self.support_links = [b.base_link.idx for b in self.supports]
        self.mass = float(np.sum(_np(e.get_mass())))
        self._qpos0 = _np(e.get_qpos()).copy()
        self._support_on = False
        # wheel-support kernel (numba): compile / load now, not in the first tick
        warm_up_wheel_support(_np(self.scene.sim.rigid_solver.get_links_quat(d.wheel_links)).dtype)
        self.reset()

    # -- state
    def reset(self) -> None:
        self.action: Action | None = None
        self.targets = np.zeros(3)  # articulation, boom, bucket position targets (genesis_wl)
        self.wheel_target = 0.0
        self.targets_log = np.zeros(4)
        self.q = {j.name: 0.0 for j in self.kin.joints.values() if j.type != "fixed"}
        self.v = 0.0
        self.edge = np.zeros(3)
        self._prev_edge = None
        self.v_edge_f = np.zeros(3)
        self.last = None
        self._T = None
        self._T_bucket = None
        self._reset_stats()
        if self.entity is not None and hasattr(self, "d"):
            e = self.entity
            e.set_qpos(self._qpos0)
            e.zero_all_dofs_velocity()
            self.post_step()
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

    def base_T(self) -> np.ndarray:
        return self._T.copy()

    def link_T(self, link: str) -> np.ndarray:
        """World pose of a URDF link: the simulated link, or for one Genesis merged into its
        parent (a fixed joint: the rear frame) that parent's pose and the fixed offset
        (`merged_link_poses`)."""
        if link == self.spec.bucket_link:
            return self._T_bucket.copy()
        anchors = self.__dict__.setdefault("_anchors", {})
        if link not in anchors:
            from coaria.robots.clearance import merged_link_poses

            def has(n: str) -> bool:
                try:
                    self.entity.get_link(n)
                except Exception:  # noqa: BLE001 - Genesis raises its own exception type
                    return False
                return True
            cur, off = merged_link_poses(self.kin, (link,), has)[link]
            anchors[link] = (self.entity.get_link(cur), off)
        lk, off = anchors[link]
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = _quat_to_R(_np(lk.get_quat())), _np(lk.get_pos())
        return T @ off

    # -- every tick
    def pre_step(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Before the scene step: the Action valid at `t_ns` (else stop / hold) -> wheel and
        joint targets; the bucket (pose of the last step) meets the terrain with this tool's
        slot swapped in; its reaction goes to the bucket link (resisting only); the wheel
        support boxes follow the heightfield."""
        a = self.action
        if a is not None and not (a.stamp.ns <= t_ns < a.valid_until_ns):
            a = None
        self.wheel_target, self.targets_log = apply_action_targets(
            self.entity, a, dt, self.cfg, self.d, self.targets, self.wheel_target,
            self.spec.wheel_radius)
        g = self.spec.bucket
        T = self._T_bucket
        R, o = T[:3, :3], T[:3, 3]
        edge = o + R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])
        vel = np.zeros(3) if self._prev_edge is None else (edge - self._prev_edge) / dt
        self._prev_edge = self.edge = edge
        pose = BucketPose(o, R, vel)
        self.slot.swap_in(terrain)
        rep = terrain.interact(g, pose, dt)
        if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
            terrain.relax_local(edge, half=3.0)
        self.slot.swap_out(terrain)
        self.last = rep
        self._reaction(rep, pose, edge, dt)
        self._update_support(terrain)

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

    def _update_support(self, terrain: HeightfieldTerrain) -> None:
        """genesis_wl._update_support: each wheel's box top face = the heightfield under it."""
        solver = self.scene.sim.rigid_solver
        pos = _np(solver.get_links_pos(self.d.wheel_links))
        quat = _np(solver.get_links_quat(self.d.wheel_links))
        active, _, center, q = wheel_support_poses(terrain, pos, quat)
        if active.any():
            self.support_active_ticks += 1
        if not active.any() and not self._support_on:
            return
        self._support_on = bool(active.any())
        solver.set_base_links_pos(center, self.support_links)
        solver.set_base_links_quat(q, self.support_links)

    def post_step(self) -> None:
        """After the scene step: base and bucket poses, forward speed, joint values, torques."""
        e, d, s = self.entity, self.d, self.spec
        R = _quat_to_R(_np(e.get_quat()))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, _np(e.get_pos())
        self._T = T
        lk = e.get_link(s.bucket_link)
        Tb = np.eye(4)
        Tb[:3, :3], Tb[:3, 3] = _quat_to_R(_np(lk.get_quat())), _np(lk.get_pos())
        self._T_bucket = Tb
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
