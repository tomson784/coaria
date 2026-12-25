"""Dynamic wheel loader: dof binding of the URDF entity and the action-mode actuators and
targets, shared by the wheel-loader backend and the fleet.

No Genesis import: the functions work on the entity handed in.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from coaria.backends.parts.util import _np
from coaria.core.contracts import Action
from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD
from coaria.robots.wheel_loader import WheelLoaderSpec
from coaria.robots.wheel_suspension import SUFFIX as SUSP_SUFFIX
from coaria.robots.wheel_suspension import spring as susp_spring

# action mode: stiff position PD of articulation, boom, bucket; wheel velocity gain
ACTION_ARM_KP = (2e6, 2e7, 5e6)
ACTION_ARM_KV = (2e5, 2e6, 5e5)
ACTION_WHEEL_KV = 4e4
ACTION_ARM_FORCE = 1e7  # N m, both directions (no actuator limit in practice)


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
