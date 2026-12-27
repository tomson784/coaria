"""PRIVILEGED link, joint and drive states of a machine for the machine I/O sensor models
(`coaria.machine_io.sensors`) and for evaluation only, never algorithm inputs. No Genesis import.

`site_taps`: a machine with joint-level commands that is not a wheel loader; the logical names are
its URDF names (`coaria.machines.site_machine_io`). `loader_taps`: a wheel loader from its URDF
kinematics; `rear_body` is the ground point under the middle of the rear axle (`rear_offset`)."""
from __future__ import annotations

from collections.abc import Mapping, Sequence

import numpy as np

from coaria.core.contracts import Stamp
from coaria.machine_io.sensors.models import LinkState, SensorTaps


def twist_fd(T0: np.ndarray, T1: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """Backward finite difference of a pose over dt: (origin velocity, angular velocity), world
    frame (rotation vector of R1 R0^T / dt)."""
    v = (T1[:3, 3] - T0[:3, 3]) / dt
    R = T1[:3, :3] @ T0[:3, :3].T
    c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    a = float(np.arccos(c))
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    k = 0.5 if a < 1e-9 else a / (2.0 * np.sin(a))
    return v, axis * k / dt


def quat_xyzw(R: np.ndarray) -> tuple[float, float, float, float]:
    """Unit quaternion (x, y, z, w) of a rotation matrix."""
    tr = float(np.trace(R))
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = (s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = ((R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4, (R[1, 0] - R[0, 1]) / s)
    n = float(np.sqrt(sum(c * c for c in q)))
    return tuple(float(c) / n for c in q)  # type: ignore[return-value]


def _link(kin, link: str, q, dq, T_base, twist, offset=None) -> LinkState:
    T, v, w = kin.link_twist(link, q, dq, T_base, *twist)
    p = T[:3, 3]
    if offset is not None:  # another point of the link
        o = T[:3, :3] @ offset
        p, v = p + o, v + np.cross(w, o)
    return LinkState(tuple(float(c) for c in p), quat_xyzw(T[:3, :3]),
                     tuple(float(c) for c in v), tuple(float(c) for c in w))


def site_taps(machine: str, crawler: bool, kin, layout, stamp: Stamp, q: Mapping[str, float],
              dq: Mapping[str, float], T_base: np.ndarray, twist: tuple[np.ndarray, np.ndarray],
              drive_velocity: Sequence[float]) -> SensorTaps:
    """`layout`: `site_joint.DriveLayout`; `twist`: linear and angular velocity of the base link
    (world); `crawler`: False for a dump truck, which has no track speeds."""
    from coaria.machines.site_machine_io import logical_names
    names, joints, _ = logical_names(machine)
    links = {n: _link(kin, n, q, dq, T_base, twist) for n in names}
    surf = [float(x) * layout.radius for x in drive_velocity]
    sides: dict[str, list[float]] = {}
    if crawler and layout.steering == "skid":  # left / right drives
        for _n, side, v in zip(layout.names, layout.sides, surf, strict=True):
            sides.setdefault(side, []).append(v)
    return SensorTaps(stamp, links, {j: float(q[j]) for j in joints},
                      {j: float(dq.get(j, 0.0)) for j in joints},
                      float(sum(surf) / len(surf)) if surf else 0.0,
                      {k: sum(v) / len(v) for k, v in sides.items()})


def rear_offset(kin, spec) -> np.ndarray:
    """Origin of the logical frame `rear_body` of a wheel loader in its base link: the middle of
    the rear wheel centres (URDF, joints at 0), one wheel radius lower."""
    pos = [kin.link_transform(kin.joints[j].child, {})[:3, 3] for j in spec.wheel_joints[:2]]
    off = np.mean(pos, axis=0)
    off[2] -= spec.wheel_radius
    return off


def loader_taps(kin, spec, stamp: Stamp, q: Mapping[str, float], dq: Mapping[str, float],
                T_base: np.ndarray, twist: tuple[np.ndarray, np.ndarray],
                drive_velocity: Sequence[float]) -> SensorTaps:
    """As `site_taps`, with the logical links and joints of a wheel loader
    (`coaria.machines.wheel_loader_io`)."""
    joints = {"articulation": spec.steer_joint, "boom": spec.boom_joint,
              "bucket": spec.bucket_joint}
    root = next(j.parent for j in kin.joints.values() if j.parent not in kin.parent_joint)
    links = {"rear_body": _link(kin, root, q, dq, T_base, twist, rear_offset(kin, spec))}
    for name, joint in (("front_body", spec.steer_joint), ("boom", spec.boom_joint),
                        ("bucket", spec.bucket_joint)):
        links[name] = _link(kin, kin.joints[joint].child, q, dq, T_base, twist)
    return SensorTaps(stamp, links, {n: float(q[j]) for n, j in joints.items()},
                      {n: float(dq.get(j, 0.0)) for n, j in joints.items()},
                      float(np.mean(drive_velocity)) * spec.wheel_radius)


__all__ = ["loader_taps", "quat_xyzw", "rear_offset", "site_taps", "twist_fd"]
