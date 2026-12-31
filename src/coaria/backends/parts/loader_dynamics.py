"""Dynamic wheel loader: dof binding of the URDF entity, the action-mode actuators and targets
(shared by the wheel-loader backend and the fleet), the simulated machine of a scene
(`LoaderBody`) and the unit of the wheel-loader backend (`DynamicLoader`).

No Genesis import: the code works on the scene and the entities handed in.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, replace
from functools import cached_property
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np

from coaria.backends.parts.loader_kinematics import acting_action, loader_response
from coaria.backends.parts.tool_wrench import tool_wrench
from coaria.backends.parts.util import _np, _quat_to_R, write_dofs
from coaria.backends.parts.wheel_support import wheel_support_poses
from coaria.core.contracts import Action, RobotState, Stamp
from coaria.core.joint_response import CommandResponse
from coaria.core.machine import MachineSchema
from coaria.machines.wheel_loader import (
    ARTICULATION_LIMIT_RAD,
    DriveOutput,
    WheelLoaderDrive,
    WheelLoaderDriveParams,
)
from coaria.robots.kinematics import URDFKinematics
from coaria.robots.wheel_loader import WheelLoaderSpec
from coaria.robots.wheel_suspension import SUFFIX as SUSP_SUFFIX
from coaria.robots.wheel_suspension import spring as susp_spring
from coaria.terrain.heightfield import BucketPose, HeightfieldTerrain
from coaria.terrain.pit_entry import SupportHold
from coaria.terrain.resistance import ResistanceParts

if TYPE_CHECKING:
    from coaria.machine_io.sensors.models import SensorTaps

# action mode: stiff position PD of articulation, boom, bucket; wheel velocity gain
ACTION_ARM_KP = (2e6, 2e7, 5e6)
ACTION_ARM_KV = (2e5, 2e6, 5e5)
ACTION_WHEEL_KV = 4e4
EDGE_VELOCITY_TAU = 0.1  # s, low-pass of the edge velocity that sets a digging resistance
ACTION_ARM_FORCE = 1e7  # N m, both directions (no actuator limit in practice)
WHEEL_HOLD_KV = 1e6  # N m s/rad, machine mode: brake hold at standstill (implicit in Genesis)
WHEEL_HOLD_OMEGA = 0.2  # rad/s below which a wheel the brake can stop is held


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
                         targets: np.ndarray, wheel_target: float, wheel_radius: float,
                         respond: Callable[[np.ndarray], Sequence[float | None]] | None = None
                         ) -> tuple[float, np.ndarray]:
    """Action mode, one physics tick: articulation / boom / bucket position targets (`targets`,
    updated in place; rate- and joint-limited, at most 0.1 rad ahead of the boom / bucket) and
    the wheel-speed target ramp (1.5 m/s^2). `lim`: max_speed, steer_rate, boom_rate,
    bucket_rate (GenesisWLConfig or the fleet's loader config). No Action: stop the wheels,
    hold the implement (Mock timeout behaviour). `respond`: dof
    positions -> the values of the Action that act now (`loader_kinematics.acting_action`), None:
    those of `a`. Returns the new wheel target and the logged targets."""
    q = _np(r.get_dofs_position())
    if respond is not None:
        v_cmd, steer_cmd, boom_rate, bucket_rate = respond(q)
    else:
        v_cmd, steer_cmd, boom_rate, bucket_rate = ((0.0, None, 0.0, 0.0) if a is None
                                                    else a.values)
    v_cmd = float(np.clip(v_cmd, -lim.max_speed, lim.max_speed))
    # COARIA angle limit; the URDF stop (arm_lo/arm_hi below) still applies if narrower
    steer_cmd = targets[0] if steer_cmd is None else float(np.clip(
        steer_cmd, -ARTICULATION_LIMIT_RAD, ARTICULATION_LIMIT_RAD))
    boom_rate = float(np.clip(boom_rate, -lim.boom_rate, lim.boom_rate))
    bucket_rate = float(np.clip(bucket_rate, -lim.bucket_rate, lim.bucket_rate))
    tg = targets
    tg[0] += float(np.clip(steer_cmd - tg[0], -lim.steer_rate * dt, lim.steer_rate * dt))
    tg[1] += boom_rate * dt
    tg[2] += bucket_rate * dt
    tg[:] = np.clip(tg, d.arm_lo, d.arm_hi)
    # anti wind-up: target never runs more than 0.1 rad ahead of the joint
    actual = q[d.arm_dofs]
    tg[1:] = np.clip(tg[1:], actual[1:] - 0.1, actual[1:] + 0.1)
    write_dofs(r.control_dofs_position, d.arm_dofs, tg.copy())
    # longitudinal: first-order ramp of wheel speed target (no slip / driveline model)
    acc = 1.5 * dt
    wheel_target += float(np.clip(v_cmd - wheel_target, -acc, acc))
    write_dofs(r.control_dofs_velocity, d.wheel_dofs,
               np.full(len(d.wheel_dofs), wheel_target / wheel_radius))
    return wheel_target, np.array([wheel_target, tg[0], tg[1], tg[2]])


def _pose_of(x) -> np.ndarray:
    """4x4 world pose of a Genesis entity or link."""
    T = np.eye(4)
    T[:3, :3] = _quat_to_R(_np(x.get_quat()).reshape(-1)[:4])
    T[:3, 3] = _np(x.get_pos()).reshape(-1)[:3]
    return T


class LoaderBody(ABC):
    """A wheel loader simulated in a scene: its URDF entity and one support box per wheel. The
    poses are read from the simulation at every call; a subclass may keep some of them.

    `cfg`: model limits of the Action (max_speed, steer_rate, boom_rate, bucket_rate).
    `d`: dof / link indices (`bind_loader`), set by `post_build`.
    `support_active`, `support_h`: per wheel, whether its box carries it and the top height of
    the box, of the last `support` call (None before the first one)."""

    response: CommandResponse | None = None  # `cfg.actuators`; None: the commands act at once

    def __init__(self, spec: WheelLoaderSpec, cfg: Any, out_dir: Path) -> None:
        self.spec = spec
        self.cfg = cfg
        self.out_dir = Path(out_dir)
        self.tool_geometry = spec.bucket
        self.scene: Any = None
        self.entity: Any = None
        self.supports: list = []
        self.support_links = np.zeros(0, int)
        self.d: LoaderDofs | None = None
        self._hold_at = SupportHold(0.3)
        self.support_on = False  # a box carries a wheel; not cleared by a reset
        self.support_active: np.ndarray | None = None
        self.support_h: np.ndarray | None = None
        self.targets = np.zeros(3)  # articulation, boom, bucket position targets (action mode)
        self.wheel_target = 0.0  # m/s, ramped wheel-speed target (action mode)
        self.response = loader_response(spec, cfg)
        self.release_commands()
        self._anchors: dict[str, tuple[Any, np.ndarray]] = {}

    @cached_property
    def urdf(self) -> Path:
        """URDF with the machine's own bucket geometry (the simulated one may have a hollow
        bucket); written at the first use."""
        return self.spec.urdf_path(self.out_dir / "urdf")

    @cached_property
    def kin(self) -> URDFKinematics:
        """Kinematics of `urdf`, read at the first use."""
        return URDFKinematics(self.urdf)

    @abstractmethod
    def post_build(self) -> None:
        """Bind the built entities."""

    def reset(self, terrain: HeightfieldTerrain | None = None) -> None:
        """Action-mode targets to 0 and `release_commands`. `terrain` is not used."""
        self.targets = np.zeros(3)
        self.wheel_target = 0.0
        self.release_commands()
        self.v_edge_f = np.zeros(3)  # m/s, low-passed edge velocity
        self.v_edge_last: np.ndarray | None = None  # m/s, edge velocity of the tick before
        self.resist_last = 0.0  # N, the resistance applied by `resist` ...
        self.resist_clamped = False  # ... and whether its limit held it down
        self.reaction_last = 0.0  # N, the same with the payload weight

    def release_commands(self) -> None:
        """Forget the state of the joint and machine modes. No simulation access."""
        if self.response is not None:
            self.response.clear()
        self.m_targets: np.ndarray | None = None  # articulation, boom, bucket position targets
        self.m_latched = np.zeros(3, bool)
        self.wheel_speed = 0.0  # m/s from the mean wheel spin (transmission output); a
        # sensor-model input (`sensor_taps().wheel_surface_speed`), not part of `obs.state`

    # -- poses
    def base_T(self) -> np.ndarray:
        """4x4 world pose of the base link."""
        return _pose_of(self.entity)

    def tool_T(self) -> np.ndarray:
        """4x4 world pose of the bucket link."""
        return self.link_T(self.spec.bucket_link)

    def resolve_links(self, links: Iterable[str]) -> None:
        """Look up the simulated link of each URDF link. For one Genesis merged into its parent
        (a fixed joint): that parent and the fixed offset (`merged_link_poses`)."""
        from coaria.robots.clearance import merged_link_poses

        def has(n: str) -> bool:
            try:
                self.entity.get_link(n)
            except Exception:  # noqa: BLE001 - Genesis raises its own exception type
                return False
            return True
        for n, (a, off) in merged_link_poses(self.kin, dict.fromkeys(links), has).items():
            self._anchors[n] = (self.entity.get_link(a), off)

    def link_T(self, link: str) -> np.ndarray:
        """4x4 world pose of a URDF link (`resolve_links`)."""
        if link not in self._anchors:
            self.resolve_links((link,))
        lk, off = self._anchors[link]
        return _pose_of(lk) @ off

    # -- every tick
    def apply_action(self, a: Action | None, dt: float) -> np.ndarray:
        """Action mode, one physics tick (`apply_action_targets`). Returns the logged targets."""
        respond = None
        if self.response is not None:
            def respond(q: np.ndarray) -> Sequence[float | None]:
                omega = _np(self.entity.get_dofs_velocity())[self.d.wheel_dofs]
                return acting_action(self.response, self.spec, a, self._arm_q(q),
                                     float(np.mean(omega)) * self.spec.wheel_radius, dt)
        self.wheel_target, log = apply_action_targets(
            self.entity, a, dt, self.cfg, self.d, self.targets, self.wheel_target,
            self.spec.wheel_radius, respond)
        return log

    def _arm_q(self, q: np.ndarray) -> dict[str, float]:
        """Work joints by name from the dof positions `q`."""
        s = self.spec
        return dict(zip((s.steer_joint, s.boom_joint, s.bucket_joint),
                        q[self.d.arm_dofs].tolist(), strict=True))

    def supports_parked(self) -> None:
        """The host has put the support boxes back to where they were built (a scene reset)."""
        self.support_on = False
        self._hold_at.forget()

    def support(self, terrain: HeightfieldTerrain) -> None:
        """Move each wheel's support box so its top face is the heightfield under the wheel.

        Batched: one read of the wheel poses and one write of the box poses per tick."""
        if not self.supports:
            return
        solver = self.scene.sim.rigid_solver
        pos = _np(solver.get_links_pos(self.d.wheel_links))
        quat = _np(solver.get_links_quat(self.d.wheel_links))
        active, self.support_h, center, q = wheel_support_poses(terrain, pos, quat)
        self.support_active = active
        if not active.any() and not self.support_on:
            return
        self.support_on = bool(active.any())
        if getattr(terrain, "pit_box", None) is not None and not self._hold_at.moved(center, q):
            return
        solver.set_base_links_pos(center, self.support_links)
        solver.set_base_links_quat(q, self.support_links)

    def apply_joint(self, values: Sequence[float], dt: float, hold: bool = False) -> np.ndarray:
        """Joint-level inputs (articulation, boom, bucket, wheels; rad/s) -> wheel spin velocity
        targets and work-joint rate tracking. hold: `values` are the fallback of an expired
        command."""
        r, d = self.entity, self.d
        q = _np(r.get_dofs_position())
        dq = _np(r.get_dofs_velocity())
        v = np.asarray(values, float)
        self._measure_wheels(dq)
        if self.response is not None:
            s = self.spec
            names = (s.steer_joint, s.boom_joint, s.bucket_joint, *s.wheel_joints)
            speed = zip(s.wheel_joints, dq[self.d.wheel_dofs].tolist(), strict=True)
            u = self.response.step("joint", dict(zip(names, v.tolist(), strict=True)),
                                   self._arm_q(q), dict(speed), dt, hold)
            v = np.array([u[n] for n in names])
        rates, omega = v[:3], v[3:]
        write_dofs(r.control_dofs_velocity, d.wheel_dofs, omega.copy())
        tg = self._track_arm_rates(rates, q, dt)
        return np.array([float(np.mean(omega)) * self.spec.wheel_radius, tg[0], tg[1], tg[2]])

    def apply_tool_wrench(self, force: np.ndarray, torque: np.ndarray) -> None:
        """World wrench on the bucket link (N, N m about its origin) for the next scene step.
        Independent of the command targets."""
        self.scene.sim.rigid_solver.apply_links_external_wrench(
            force=force[None], torque=torque[None], links_idx=[self.d.bucket_link_idx])

    def resist(self, parts: ResistanceParts | None, weight: np.ndarray, pose: BucketPose,
               edge: np.ndarray, dt: float, clamp: float) -> None:
        """A digging resistance other than "simple" (`parts.tool_wrench`) and the payload weight on
        the bucket link for the next scene step. Call it in every tick, also without a resistance:
        it follows the edge velocity. clamp: largest resistance (N), 0: none acts."""
        v = np.asarray(pose.velocity, float)
        last = v if self.v_edge_last is None else self.v_edge_last
        self.v_edge_last = v
        self.v_edge_f = self.v_edge_f + min(dt / EDGE_VELOCITY_TAU, 1.0) * (v - self.v_edge_f)
        x, z = np.asarray(self.spec.bucket.profile_xz).mean(0)
        centroid = pose.origin + pose.rotation @ np.array([x, 0.0, z])
        w = tool_wrench(parts if clamp > 0 else None, weight, edge, centroid, pose.origin, v, last,
                        self.v_edge_f, self.resist_last,
                        lambda u: self._edge_mass(pose, edge, u), dt, clamp)
        self.resist_last, self.resist_clamped = w.resistance, w.clamped
        self.reaction_last = float(np.linalg.norm(w.force))
        if w.force.any():
            self.apply_tool_wrench(w.force, w.torque)

    def _edge_mass(self, pose: BucketPose, edge: np.ndarray, direction: np.ndarray) -> float:
        """Mass (kg) that a force on the cutting edge along `direction` (unit) moves: the whole
        machine with its joints and wheels free."""
        r = self.entity
        J = _np(r.get_jacobian(r.get_link(self.spec.bucket_link),
                               pose.rotation.T @ (edge - pose.origin))).astype(float)
        j = direction @ J[:3]
        return 1.0 / float(j @ np.linalg.solve(_np(r.get_mass_mat()).astype(float), j))

    def _measure_wheels(self, dq: np.ndarray) -> None:
        self.wheel_speed = float(np.mean(dq[self.d.wheel_dofs])) * self.spec.wheel_radius

    @abstractmethod
    def _effort_limit(self) -> np.ndarray:
        """Largest torques of the articulation, boom and bucket [N m] outside the action mode."""

    def _track_arm_rates(self, rates: np.ndarray, q: np.ndarray, dt: float) -> np.ndarray:
        """Articulation / boom / bucket rate demands (rad/s) -> position targets with the
        effort limit capping the force ("machine" and "joint" modes). Integrates the rates
        (cylinder with a check valve: holds where it is when the spool is closed). Returns the
        targets."""
        r, d = self.entity, self.d
        actual = q[d.arm_dofs].astype(float)
        if self.m_targets is None:
            self.m_targets = actual.copy()
        tg = self.m_targets
        idle = rates == 0.0
        tg[idle & ~self.m_latched] = actual[idle & ~self.m_latched]
        self.m_latched = idle
        tg += rates * dt
        tg[:] = np.clip(tg, d.arm_lo, d.arm_hi)
        # anti wind-up: the target leads the joint by at most the error that saturates the force
        lead = self._effort_limit() / np.array(ACTION_ARM_KP) + 0.01
        tg[:] = np.clip(tg, actual - lead, actual + lead)
        write_dofs(r.control_dofs_position_velocity, d.arm_dofs, tg.copy(), rates)
        return tg


class DynamicLoader(LoaderBody):
    """The simulated machine of the wheel-loader backend, driven by an Action, by machine-level
    inputs through the drive model or by joint rates (`configure` sets the actuators of the
    mode). The host runs the bucket on the terrain. A `parts.unit.BodyUnit`.

    `cfg`: the backend's config (rates, tractive_force, drive_params).
    `drive`: drive model of the machine mode; without `cfg.drive_params`, `post_build` replaces
    it by one with this model's mass."""

    def __init__(self, spec: WheelLoaderSpec, cfg: Any, drive: WheelLoaderDrive) -> None:
        super().__init__(spec, cfg, Path(cfg.out_dir))
        self.drive = drive
        self._taps: dict | None = None

    # -- build
    def attach(self, scene, entity, urdf: Path, supports: list) -> None:
        """Before the scene build: the machine's entity, the URDF it was made from and its wheel
        support boxes (none: the wheels have the ground plane only)."""
        self.scene, self.entity, self.supports = scene, entity, supports
        self._urdf_sim = urdf

    def post_build(self) -> None:
        """Bind the entities; a drive model with the mass of the built machine."""
        self.d = bind_loader(self.entity, self.spec, self._urdf_sim)
        self.support_links = np.array([b.base_link.idx for b in self.supports], dtype=int)
        if self.cfg.drive_params is None:  # provisional drive parameters with this model's mass
            self.drive = WheelLoaderDrive(replace(WheelLoaderDriveParams(),
                                                  mass=float(_np(self.entity.get_mass()))))

    def configure(self, mode: str) -> None:
        """Gains and force ranges of the driven dofs for control mode `mode` ("action",
        "machine", "joint"). Only the wheel, articulation, boom and bucket dofs are driven;
        suspension (`*_susp`, spring-damper) and URDF mimic joints (Genesis equality
        constraints) are left passive in every mode."""
        r, d = self.entity, self.d
        n = len(d.wheel_dofs)
        torque = self.cfg.tractive_force / 4 * self.spec.wheel_radius
        r.set_dofs_kp(np.array(ACTION_ARM_KP), d.arm_dofs)
        r.set_dofs_kv(np.array(ACTION_ARM_KV), d.arm_dofs)
        if mode == "action":
            configure_action_actuators(r, d, torque)
            return
        # hydraulic force limit at relief pressure (provisional, drive model parameters)
        eff = self._effort_limit()
        r.set_dofs_force_range(-eff, eff, d.arm_dofs)
        if mode == "joint":
            # wheel spin demands: velocity mode, the action mode's gain and torque range
            r.set_dofs_kv(np.full(n, ACTION_WHEEL_KV), d.wheel_dofs)
            r.set_dofs_force_range(np.full(n, -torque), np.full(n, torque), d.wheel_dofs)
        else:  # stiff hold for the brake at standstill (velocity mode, see _apply_wheels)
            r.set_dofs_kv(np.full(n, WHEEL_HOLD_KV), d.wheel_dofs)

    # -- resets
    def release_commands(self) -> None:
        """Also forget the wheel spin of the machine mode."""
        super().release_commands()
        self.wheel_omega: np.ndarray | None = None  # wheel spin at the last tick (rad/s)

    def reset(self, terrain: HeightfieldTerrain | None = None) -> None:
        """Targets to 0 and `release_commands`. No simulation access; `terrain` is not used.
        The measured taps stay: the host clears them at the end of its reset (`clear_taps`)."""
        super().reset(terrain)

    def hold_here(self) -> None:
        """Action-mode targets: the joints where they are now, the wheels stopped."""
        q = _np(self.entity.get_dofs_position())
        self.targets = q[self.d.arm_dofs].astype(float).copy()
        self.wheel_target = 0.0

    # -- reads of the simulation, live at every call; positions and velocities as Genesis
    # returns them (float32, maybe the simulator's memory: not to be kept across a scene step)
    def base_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """World position and rotation matrix of the base link."""
        return _np(self.entity.get_pos()), _quat_to_R(_np(self.entity.get_quat()))

    def tool_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """World position and rotation matrix of the bucket link."""
        lk = self.entity.get_link(self.spec.bucket_link)
        return _np(lk.get_pos()), _quat_to_R(_np(lk.get_quat()))

    def state(self, q: np.ndarray) -> RobotState:
        """Forward speed of the rear body and the work joints. `q`: dof positions now."""
        r, d = self.entity, self.d
        R = _quat_to_R(_np(r.get_quat()))
        v = float(_np(r.get_vel()) @ R[:, 0])
        return RobotState(v, float(q[d.steer_dof]), float(q[d.boom_dof]), float(q[d.bucket_dof]))

    def machine_values(self, schema: MachineSchema, q: np.ndarray) -> tuple[float, ...]:
        """Feedback values of the machine mode (`schema` outputs): the drive model's last output,
        the measured wheel speed and the work joints. `q`: dof positions now."""
        d, out = self.d, self.drive.last
        named = {"engine_speed": self.drive.engine_rpm, "vehicle_speed": self.wheel_speed,
                 "articulation_angle": q[d.steer_dof], "boom_angle": q[d.boom_dof],
                 "bucket_angle": q[d.bucket_dof],
                 "pump_pressure": out.pump_pressure if out else self.drive.p.standby_bar,
                 "direction_state": out.direction if out else 0.0,
                 "parking_brake_state": out.parking_brake if out else 0.0}
        values = [0.0] * len(schema.outputs)
        for k, v in named.items():
            values[schema.output_index(k)] = float(v)
        return tuple(values)

    def joint_values(self, schema: MachineSchema, q: np.ndarray) -> tuple[float, ...]:
        """Feedback values of the joint mode (`schema` outputs): joint and wheel encoders.
        `q`: dof positions now."""
        dq = _np(self.entity.get_dofs_velocity())
        sp, d = self.spec, self.d
        values = [0.0] * len(schema.outputs)
        for name, i in ((sp.steer_joint, d.steer_dof), (sp.boom_joint, d.boom_dof),
                        (sp.bucket_joint, d.bucket_dof)):
            values[schema.output_index(f"{name}_position")] = float(q[i])
            values[schema.output_index(f"{name}_velocity")] = float(dq[i])
        for name, i in zip(sp.wheel_joints, d.wheel_dofs, strict=True):
            values[schema.output_index(f"{name}_velocity")] = float(dq[i])
        return tuple(values)

    # -- privileged link and joint states for the machine I/O sensor models
    def measure_taps(self) -> dict:
        """Logical links of the machine I/O sensor suites -> model links (resolved through
        the joints, so any wheel loader model works): rear_body = parent link of the
        articulation joint, front_body / boom / bucket = child links of the articulation /
        boom / bucket joints.
        The rear_body logical origin is the ground point under the middle of the rear axle
        (rear wheel centres now, minus the wheel radius), expressed in the base link frame; the
        other logical frames are the link frames (front_body: the hinge).
        {"names", "idx" (local link indices), "rear_offset"}; measured at the first call after
        `clear_taps`, the same dict until then."""
        if self._taps is not None:
            return self._taps
        r = self.entity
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

    def clear_taps(self) -> None:
        """The next `measure_taps` measures again."""
        self._taps = None

    def taps(self, stamp: Stamp) -> SensorTaps:
        """Link and joint states now, stamped `stamp`. One read of each link quantity
        (positions, quaternions wxyz -> xyzw, linear and angular velocities, world frame)."""
        from coaria.machine_io.sensors.models import LinkState, SensorTaps
        t = self.measure_taps()
        r, d = self.entity, self.d
        idx = t["idx"]
        pos, quat = _np(r.get_links_pos(idx)), _np(r.get_links_quat(idx))
        vel, ang = _np(r.get_links_vel(idx)), _np(r.get_links_ang(idx))
        links = {}
        for k, name in enumerate(t["names"]):
            p, v, w = pos[k].astype(float), vel[k].astype(float), ang[k].astype(float)
            if name == "rear_body":  # move the origin to the ground point under the rear axle
                o = _quat_to_R(quat[k]) @ t["rear_offset"]
                p, v = p + o, v + np.cross(w, o)
            qw, qx, qy, qz = (float(c) for c in quat[k])
            links[name] = LinkState(tuple(float(c) for c in p), (qx, qy, qz, qw),
                                    tuple(float(c) for c in v), tuple(float(c) for c in w))
        q = _np(r.get_dofs_position())
        dq = _np(r.get_dofs_velocity())
        dofs = {"articulation": d.steer_dof, "boom": d.boom_dof, "bucket": d.bucket_dof}
        return SensorTaps(stamp, links, {j: float(q[i]) for j, i in dofs.items()},
                          {j: float(dq[i]) for j, i in dofs.items()}, float(self.wheel_speed))

    # -- every tick
    # command -> actuator targets; each returns the logged targets
    def apply_action(self, a: Action | None, dt: float) -> np.ndarray:
        """Action mode (`LoaderBody.apply_action`); also measures `wheel_speed`, as the other
        modes do."""
        self._measure_wheels(_np(self.entity.get_dofs_velocity()))
        return super().apply_action(a, dt)

    def apply_machine(self, values: Sequence[float], dt: float) -> np.ndarray:
        """Machine-level inputs (WHEEL_LOADER_SCHEMA) -> drive model -> wheel torques and
        implement rate targets with effort limits."""
        r, d = self.entity, self.d
        q = _np(r.get_dofs_position())
        dq = _np(r.get_dofs_velocity())
        self._measure_wheels(dq)
        # joint loads for the pump pressure estimate: |control effort| / effort limit (last step)
        loads = {}
        f = r.get_dofs_control_force(d.arm_dofs)
        if f is not None:
            f = np.abs(_np(f))
            e = self.drive.p.effort_limit
            loads = {c: float(f[i]) / e[c] for i, c in enumerate(("steering", "boom", "bucket"))}
        out = self.drive.update(values, dt, self.wheel_speed, loads)
        self._apply_wheels(out, dq[d.wheel_dofs])
        rates = np.array([out.articulation_rate, out.boom_rate, out.bucket_rate])
        tg = self._track_arm_rates(rates, q, dt)
        return np.array([self.wheel_speed, tg[0], tg[1], tg[2]])

    def _effort_limit(self) -> np.ndarray:
        """N m, articulation / boom / bucket."""
        e = self.drive.p.effort_limit
        return np.array([e["steering"], e["boom"], e["bucket"]], float)

    def _apply_wheels(self, out: DriveOutput, omega: np.ndarray) -> None:
        """Wheel torques: tractive force split evenly; service / parking brake and rolling
        resistance oppose the wheel spin. A spinning wheel gets an explicit torque (force mode,
        no added implicit damping); a wheel the brake can stop is held in velocity mode toward
        zero with its torque range [drive - resist, drive + resist] (Coulomb-like hold)."""
        r, dofs = self.entity, self.d.wheel_dofs
        n = len(dofs)
        rw = self.spec.wheel_radius
        t_drive = out.tractive_force / n * rw
        t_res = (out.brake_force + out.rolling_force) / n * rw
        r.set_dofs_force_range(np.full(n, t_drive - t_res), np.full(n, t_drive + t_res), dofs)
        # hold also when the spin reversed since the last tick (an explicit brake torque
        # overshot zero, e.g. a lightly loaded wheel)
        prev = self.wheel_omega if self.wheel_omega is not None else omega
        reversed_ = np.sign(omega) * np.sign(prev) < 0
        hold = ((np.abs(omega) < WHEEL_HOLD_OMEGA) | reversed_) & (abs(t_drive) <= t_res)
        self.wheel_omega = omega.copy()
        idx = np.asarray(dofs)
        if hold.any():
            write_dofs(r.control_dofs_velocity, idx[hold], np.zeros(int(hold.sum())))
        if (~hold).any():
            torque = t_drive - t_res * np.sign(omega[~hold])
            write_dofs(r.control_dofs_force, idx[~hold], torque)
