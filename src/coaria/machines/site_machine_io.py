"""Site machine I/O names: logical links / joints / drives of the site machines with
joint-level commands (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck) for
sensor suites.

A sensor suite names a machine kind (`suite.machine`, default "wheel_loader" =
`coaria.machines.wheel_loader_io.LOGICAL_LINKS` / `LOGICAL_JOINTS`). For a site machine:

- logical links = URDF link names of the public CAD export (assets/models), the
  names the camera / LiDAR extrinsics already use as parents (`base_link`, `swing_link`), so
  the sensor mounts and those extrinsics form one /tf_static tree. `base_link` is the URDF root
  (ground point of the machine, the frame `SiteSimulator.base_T` places in both variants);
- logical joints = URDF joint names of the joint command schema `<machine>_joints/0.1`
  (`coaria.backends.site_joint.site_joint_schema`; the same URDF joints as
  `SiteMachineSpec.joints` and the bridge's joint_states, cross-checked by tests);
- track sides (crawlers only): the `track_speed` sensor reads the left / right track surface
  speed (track roller speed x roller radius, the `track_left` / `track_right` drives).

Pure Python, no assets needed (the suite loader validates names without the models).
"""
from __future__ import annotations

WHEEL_LOADER = "wheel_loader"

SITE_LOGICAL_LINKS: dict[str, tuple[str, ...]] = {
    "cad_backhoe": ("base_link", "swing_link", "boom_link", "arm_link", "bucket_link"),
    "cad_backhoe20": ("base_link", "swing_link", "boom_link", "arm_link", "bucket_link"),
    "cad_dozer": ("base_link", "blade_arm", "blade"),
    "cad_truck": ("base_link", "bed"),
}
SITE_LOGICAL_JOINTS: dict[str, tuple[str, ...]] = {
    "cad_backhoe": ("swing_joint", "boom_joint", "arm_joint", "bucket_joint"),
    "cad_backhoe20": ("swing_joint", "boom_joint", "arm_joint", "bucket_joint"),
    "cad_dozer": ("blade_lift_joint", "blade_tilt_joint"),
    "cad_truck": ("bed_joint",),
}
# per machine (not coaria.core.sensors.TRACK_SIDES, the allowed `params.side` values)
SITE_TRACK_SIDES: dict[str, tuple[str, ...]] = {"cad_backhoe": ("left", "right"),
                                                "cad_backhoe20": ("left", "right"),
                                                "cad_dozer": ("left", "right"), "cad_truck": ()}
MACHINE_KINDS = (WHEEL_LOADER, *SITE_LOGICAL_LINKS)


def logical_names(machine: str) -> tuple[tuple[str, ...], tuple[str, ...], tuple[str, ...]]:
    """(links, joints, track sides) a suite for `machine` may name."""
    if machine == WHEEL_LOADER:
        from coaria.machines.wheel_loader_io import LOGICAL_JOINTS, LOGICAL_LINKS
        return LOGICAL_LINKS, LOGICAL_JOINTS, ()
    if machine not in SITE_LOGICAL_LINKS:
        names = package_logical_names(machine)
        if names is not None:
            return names
        raise ValueError(f"suite.machine must be one of {MACHINE_KINDS} or a machine package "
                         f"name ($COARIA_MACHINE_PATH), got {machine!r}")
    return SITE_LOGICAL_LINKS[machine], SITE_LOGICAL_JOINTS[machine], SITE_TRACK_SIDES[machine]


def package_logical_names(machine: str):
    """(links, joints, track sides) of a machine package, or None: links = the URDF
    root link, the upper structure (excavator) and the links the role joints move; joints = the
    role joints ([joints] order); track sides: both for a crawler (and a custom machine with
    tracks or skid-steered wheels), none for a dump truck. A
    wheel-loader package names the wheel loader's logical links / joints (as "wheel_loader")."""
    from coaria.machines.package import find
    pkg = find(machine)
    if pkg is None:
        return None
    if pkg.kind == "wheel_loader":
        from coaria.machines.wheel_loader_io import LOGICAL_JOINTS, LOGICAL_LINKS
        return LOGICAL_LINKS, LOGICAL_JOINTS, ()
    import xml.etree.ElementTree as ET
    root = ET.parse(pkg.urdf).getroot()
    child = {j.get("name"): j.find("child").get("link") for j in root.findall("joint")}
    children = set(child.values())
    root_link = next(lk.get("name") for lk in root.findall("link")
                     if lk.get("name") not in children)
    links = [root_link]
    for lk in [pkg.body_link, *(child.get(j) for j in pkg.joints.values())]:
        if lk and lk not in links:
            links.append(lk)
    sides = () if pkg.kind == "dump_truck" else ("left", "right")
    if pkg.kind == "custom" and pkg.locomotion.get("type") not in ("tracks", "wheels"):
        sides = ()  # articulated / no drive have no left / right drive speeds
    return tuple(links), tuple(pkg.joints.values()), sides


__all__ = ["MACHINE_KINDS", "SITE_LOGICAL_JOINTS", "SITE_LOGICAL_LINKS", "SITE_TRACK_SIDES",
           "WHEEL_LOADER", "logical_names", "package_logical_names"]
