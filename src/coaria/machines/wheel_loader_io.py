"""Wheel loader machine I/O: intent schema, logical links / joints, geometry.

- `INTENT_SCHEMA` (`wheel_loader_intent/0.1`, role INTENT): what a path follower / planner
  outputs. Vehicle speed (m/s, forward +), REAR-body yaw rate (rad/s, CCW +, = cmd_vel
  angular.z), boom and bucket joint rates (rad/s, raise / curl +). Fallback = all zero = hold.
  PROVISIONAL ranges (they reject nonsense; they are not machine limits).
- `LOGICAL_LINKS` / `LOGICAL_JOINTS`: names sensor suites use for mounts and encoders; a
  backend maps them onto the links of the loaded model.
- `ArticulatedGeometry`: the two lengths of the articulated kinematics used to turn
  (v, yaw rate) into an articulation target. `geometry_from_model` reads them at runtime:
  cad_wl from the public CAD export's URDF (assets/models); the non-public
  models only with the opt-in (`coaria.private_models`), from the local description, never
  written to the repository.

Pure Python at import (the model readers import their modules lazily).
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, replace

from coaria.core.machine import ChannelSpec, MachineSchema, SchemaRole

INTENT_SCHEMA = MachineSchema(
    machine="wheel_loader_intent", version="0.1",
    inputs=(
        ChannelSpec("vehicle_velocity", "m/s", -15.0, 15.0, doc="forward positive"),
        ChannelSpec("yaw_rate", "rad/s", -2.0, 2.0,
                    doc="rear-body yaw rate, CCW (left) positive, = cmd_vel angular.z"),
        ChannelSpec("boom_velocity", "rad/s", -1.5, 1.5, doc="raise positive"),
        ChannelSpec("bucket_velocity", "rad/s", -2.0, 2.0, doc="curl (tilt back) positive"),
    ),
    outputs=(),
    role=SchemaRole.INTENT,
)

LOGICAL_LINKS = ("rear_body", "front_body", "boom", "bucket")
LOGICAL_JOINTS = ("articulation", "boom", "bucket")


def _default_limit() -> float:
    from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD
    return ARTICULATION_LIMIT_RAD


@dataclass(frozen=True)
class ArticulatedGeometry:
    rear_axle_to_hinge_m: float
    hinge_to_front_axle_m: float
    # articulation target limit used by the controllers; default = the simulated drive model's
    # limit (+-40 deg). geometry_from_model / geometry_from_urdf narrow it to the model's joint
    # stop when that is narrower (targets are never driven into the stop); a profile may
    # narrow it further with geometry.articulation_limit_deg
    articulation_limit_rad: float = field(default_factory=_default_limit)

    def __post_init__(self) -> None:
        if not (self.rear_axle_to_hinge_m > 0 and self.hinge_to_front_axle_m > 0
                and math.isfinite(self.rear_axle_to_hinge_m)
                and math.isfinite(self.hinge_to_front_axle_m)):
            raise ValueError("articulated geometry lengths must be positive and finite")
        if not 0 < self.articulation_limit_rad < math.pi / 2:
            raise ValueError("articulation limit must be in (0, 90) deg")


def geometry_from_model(model: str) -> ArticulatedGeometry:
    """Geometry of a wheel loader model, read at runtime (never hard-coded here)."""
    from coaria.private_models import check_private_model, is_private
    if is_private(model):
        check_private_model(model, "geometry_from_model")
        from coaria.robots.wheel_loader import MODELS, local_xacro_text
        spec = MODELS[model]
        return geometry_from_urdf(local_xacro_text(model), spec.steer_joint, spec.wheel_joints)
    if model == "cad_wl":
        return _cad_wl_geometry()
    from coaria.machines.package import find_kind
    pkg = find_kind(model, ("wheel_loader",))
    if pkg is not None:  # a wheel-loader machine package: its URDF as written
        return geometry_from_urdf(pkg.urdf.read_text(encoding="utf-8"), pkg.joints["steer"],
                                  pkg.wheels)
    raise ValueError(f"no articulated geometry for model {model!r} (known: ['cad_wl'] and the "
                     "wheel-loader machine packages; private models need the opt-in); give rear_axle_to_hinge_m / hinge_to_front_axle_m "
                     "in the profile")


def _cad_wl_geometry() -> ArticulatedGeometry:
    """cad_wl (public CAD export, assets/models): read from the export's URDF as it
    is in assets/models (no mesh cache, no trimesh). The lengths are differences of x at zero
    joint positions, so the simulator copy (root moved to the rear-axle centre, frames turned
    to the world axes) gives the same values; the articulation stop is the export's (that
    copy only widens the bucket joint)."""
    from coaria.robots.cad_models import CAD_MODELS, CAD_WL_JOINTS
    m = CAD_MODELS["cad_wl"]
    if not m.available():
        raise ValueError("geometry of 'cad_wl' needs assets/models/wheel_loader_description, "
                         "which is not present here")
    return geometry_from_urdf(m.source.read_text(encoding="utf-8"), CAD_WL_JOINTS["steer"],
                              CAD_WL_JOINTS["wheels"])


def geometry_from_mapping(g: dict) -> ArticulatedGeometry:
    """`geometry:` of a profile: {from_model: name} or the two lengths (both with an optional
    articulation_limit_deg). With from_model the profile's limit can only narrow the model's
    (min of both): a wider value would drive the articulation target into the joint stop."""
    if "from_model" in g:
        geo = geometry_from_model(str(g["from_model"]))
    else:
        geo = ArticulatedGeometry(float(g["rear_axle_to_hinge_m"]),
                                  float(g["hinge_to_front_axle_m"]))
    if g.get("articulation_limit_deg") is not None:
        lim = math.radians(float(g["articulation_limit_deg"]))
        if "from_model" in g:
            lim = min(lim, geo.articulation_limit_rad)
        geo = replace(geo, articulation_limit_rad=lim)
    return geo


# ---------------------------------------------------------------------------- URDF reader
def _rpy_matrix(r: float, p: float, y: float) -> list[list[float]]:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _origin(joint: ET.Element) -> tuple[list[list[float]], list[float]]:
    o = joint.find("origin")
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return _rpy_matrix(*rpy), xyz


def _link_positions(root: ET.Element) -> dict[str, tuple[list[list[float]], list[float]]]:
    """Pose (R, p) of every link in the root link frame at zero joint positions."""
    joints = root.findall("joint")
    children = {j.find("child").get("link") for j in joints}
    links = [lk.get("name") for lk in root.findall("link")]
    roots = [n for n in links if n not in children]
    if len(roots) != 1:
        raise ValueError(f"URDF must have exactly one root link, found {roots}")
    ident = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    pose = {roots[0]: (ident, [0.0, 0.0, 0.0])}
    pending = list(joints)
    while pending:
        progressed = False
        for j in list(pending):
            parent, child = j.find("parent").get("link"), j.find("child").get("link")
            if parent not in pose:
                continue
            Rp, pp = pose[parent]
            Rj, pj = _origin(j)
            R = [[sum(Rp[i][k] * Rj[k][c] for k in range(3)) for c in range(3)] for i in range(3)]
            p = [pp[i] + sum(Rp[i][k] * pj[k] for k in range(3)) for i in range(3)]
            pose[child] = (R, p)
            pending.remove(j)
            progressed = True
        if not progressed:
            raise ValueError("URDF joint tree is not connected")
    return pose


def geometry_from_urdf(urdf: str, steer_joint: str,
                       wheel_joints: tuple[str, ...]) -> ArticulatedGeometry:
    """Rear axle -> hinge and hinge -> front axle along x at zero joint positions, and the
    articulation limit = min(COARIA's 40 deg, |lower|, |upper| of the steer joint's <limit>).

    The limit is symmetric (one value for both sides). A side equal to 0 is ignored, since
    URDF defaults an omitted lower/upper to 0; a genuinely one-sided stop is therefore not
    represented and the other side's value (or 40 deg) applies to both sides.

    wheel_joints: (rear left, rear right, front left, front right) as in WheelLoaderSpec."""
    root = ET.fromstring(urdf)
    joints = {j.get("name"): j for j in root.findall("joint")}
    pose = _link_positions(root)
    if steer_joint not in joints:
        raise ValueError(f"articulation joint {steer_joint!r} not in the URDF")

    def child_pos(name: str) -> list[float]:
        if name not in joints:
            raise ValueError(f"joint {name!r} not in the URDF")
        return pose[joints[name].find("child").get("link")][1]

    hinge = child_pos(steer_joint)
    rear_x = sum(child_pos(n)[0] for n in wheel_joints[:2]) / 2.0
    front_x = sum(child_pos(n)[0] for n in wheel_joints[2:4]) / 2.0
    limit = _default_limit()
    lim_el = joints[steer_joint].find("limit")
    if joints[steer_joint].get("type") == "revolute" and lim_el is not None:
        for k in ("lower", "upper"):
            if lim_el.get(k) is not None and abs(float(lim_el.get(k))) > 0:
                limit = min(limit, abs(float(lim_el.get(k))))
    return ArticulatedGeometry(hinge[0] - rear_x, front_x - hinge[0], limit)


__all__ = ["INTENT_SCHEMA", "LOGICAL_JOINTS", "LOGICAL_LINKS", "ArticulatedGeometry",
           "geometry_from_mapping", "geometry_from_model", "geometry_from_urdf"]
