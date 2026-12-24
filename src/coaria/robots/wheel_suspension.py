"""Wheel suspension for wheeled machine URDFs (wheel loaders; the dump-truck display).

`add_wheel_suspension` puts a vertical spring-damper between each wheel and its parent link: the
wheel joint moves onto a new hub link (`<wheel link>_hub`, mass only) that hangs from the parent on
a prismatic joint `<wheel joint>_susp` along the parent's up axis at the zero pose.

- q = 0 is the geometry of the description (unloaded tyre / free spring), q > 0 compresses (the
  wheel moves up relative to the body). Under the machine's weight each corner settles at about
  `sag` m: the body rides that much lower than the description.
- Damping is in the URDF (`<dynamics damping>`); the spring rate is set after the simulator build
  (`set_dofs_stiffness`, as the dump truck of coaria.robots.dump_truck).

The values are provisional (not product data): one spring rate for all wheels, from the total
mass of the URDF shared equally, the static sag and a damping ratio. They stand for the tyre
plus axle compliance; wheel loaders have no axle springs, a road truck has leaf springs.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class WheelSuspension:
    sag: float = 0.04  # m, static compression of each corner under the machine weight
    zeta: float = 0.3  # damping ratio on the corner mass
    bump: float = 0.10  # m, compression travel (q upper limit)
    droop: float = 0.03  # m, extension travel (q lower limit)
    hub_mass: float = 60.0  # kg, unsprung mass added per wheel (the hub link)


SUFFIX = "_susp"


def total_mass(urdf: str) -> float:
    return float(sum(float(m.get("value")) for m in ET.fromstring(urdf).iter("mass")))


def spring(urdf: str, n_wheels: int, s: WheelSuspension, g: float = 9.81) -> tuple[float, float]:
    """(k N/m, c N s/m) per corner: k from the static load per wheel and `sag`."""
    m_corner = total_mass(urdf) / n_wheels
    k = m_corner * g / s.sag
    return k, 2 * s.zeta * float(np.sqrt(k * m_corner))


def suspension_joints(urdf: str) -> list[str]:
    return [j.get("name") for j in ET.fromstring(urdf).findall("joint")
            if j.get("name", "").endswith(SUFFIX)]


def add_wheel_suspension(urdf: str, wheel_joints, s: WheelSuspension | None = None) -> str:
    """URDF with a prismatic spring-damper above each of `wheel_joints` (see the module doc).
    Idempotent: joints that already hang from a suspension hub are left as they are."""
    from coaria.robots.kinematics import URDFKinematics
    s = s or WheelSuspension()
    root = ET.fromstring(urdf)
    joints = {j.get("name"): j for j in root.findall("joint")}
    if any(f"{n}{SUFFIX}" in joints for n in wheel_joints):
        return urdf
    kin = URDFKinematics(urdf)
    _, c = spring(urdf, len(wheel_joints), s)
    for name in wheel_joints:
        j = joints[name]
        parent = j.find("parent").get("link")
        child = j.find("child").get("link")
        o = j.find("origin")
        xyz = o.get("xyz", "0 0 0") if o is not None else "0 0 0"
        rpy = o.get("rpy", "0 0 0") if o is not None else "0 0 0"
        # up axis of the world at the zero pose, in the parent frame
        up = kin.link_transform(parent, {})[:3, :3].T @ np.array([0.0, 0.0, 1.0])
        hub = f"{child}_hub"
        m = s.hub_mass
        ET.SubElement(root, "link", name=hub).append(ET.fromstring(
            f'<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="{m}"/><inertia '
            f'ixx="{m * 0.02:.3f}" ixy="0" ixz="0" iyy="{m * 0.02:.3f}" iyz="0" '
            f'izz="{m * 0.02:.3f}"/></inertial>'))
        sj = ET.SubElement(root, "joint", name=f"{name}{SUFFIX}", type="prismatic")
        ET.SubElement(sj, "origin", xyz=xyz, rpy="0 0 0")
        ET.SubElement(sj, "parent", link=parent)
        ET.SubElement(sj, "child", link=hub)
        ET.SubElement(sj, "axis", xyz=" ".join(f"{v:.9g}" for v in up))
        ET.SubElement(sj, "limit", lower=f"{-s.droop}", upper=f"{s.bump}", effort="1e7",
                      velocity="10")
        ET.SubElement(sj, "dynamics", damping=f"{c:.1f}")
        # the wheel joint keeps its orientation, now from the hub (same frame as the parent)
        j.find("parent").set("link", hub)
        if o is None:
            o = ET.SubElement(j, "origin")
        o.set("xyz", "0 0 0")
        o.set("rpy", rpy)
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def wheel_mount(kin, wheel_joint: str):
    """Origin (4x4, in the parent body frame) where a wheel is mounted: that of its suspension
    joint if it has one, else that of the wheel joint itself."""
    j = kin.joints.get(f"{wheel_joint}{SUFFIX}") or kin.joints[wheel_joint]
    return j.origin
