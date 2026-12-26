"""Simulator descriptions of the machine packages (coaria.machines.package).

The registry lookups of the built-in tables fall back to these functions for a name that is
not built in: `cad_models.cad_model`, `site_machines.site_machine`, `camera_mounts.ego_mount`,
`lidar_mounts.lidar_mount`, `clearance.work_links`, `site_physical.crawler_params`,
`wheel_loader.MODELS` (`package_wheel_loader_spec`), `dump_truck.TRUCKS`
(`package_truck_spec`, `package_tipping_bed`). Each returns None for a name that is no package
of that kind (the caller raises its usual error).

Built once per package (cached by manifest path and modification time).
"""
from __future__ import annotations

import math

from coaria.machines.package import MachinePackage, find

_CACHE: dict[tuple, object] = {}


def _cached(pkg: MachinePackage, what: str, build):
    key = (str(pkg.manifest), pkg.manifest.stat().st_mtime_ns, what)
    if key not in _CACHE:
        _CACHE[key] = build(pkg)
    return _CACHE[key]


def _cad(pkg: MachinePackage):
    from coaria.robots.cad_models import CadModel, Linkage, Paint
    kw = dict(pkg.model)
    if "linkages" in kw:
        kw["linkages"] = tuple(Linkage(d["barrel"], d["rod"], d["attach_link"],
                                       tuple(d["tip"]) if d["tip"] else None)
                               for d in kw["linkages"])
    if "paint" in kw:
        kw["paint"] = tuple(Paint(d["link"], d["rgba"], tuple(d["bodies"]), d["label"])
                            for d in kw["paint"])
    for k in ("flip", "no_collision"):
        if k in kw:
            kw[k] = tuple(kw[k])
    return CadModel(pkg.name, pkg.dir.name, str(pkg.urdf.relative_to(pkg.dir)), pkg.dir.name,
                    pkg.kind, note=pkg.note or f"machine package {pkg.dir}",
                    root_dir=str(pkg.dir), **kw)


def package_cad_model(name: str):
    pkg = find(name)
    return None if pkg is None else _cached(pkg, "cad", _cad)


def _check_names(pkg: MachinePackage, text: str) -> None:
    """Joint / link names of the manifest against the URDF (clear errors before the
    simulator meets them)."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(text)
    links = {lk.get("name") for lk in root.findall("link")}
    joints = {j.get("name"): j for j in root.findall("joint")}
    src = pkg.manifest
    for role, j in pkg.joints.items():
        if j not in joints:
            raise ValueError(f"{src}: joints.{role} = {j!r} is not a joint of {pkg.urdf.name} "
                             f"(joints: {sorted(joints)})")
        if joints[j].get("type") not in ("revolute", "continuous", "prismatic"):
            raise ValueError(f"{src}: joints.{role} = {j!r} is a {joints[j].get('type')} joint")
    for i, j in enumerate(pkg.wheels):
        if j not in joints:
            raise ValueError(f"{src}: joints.wheels[{i}] = {j!r} is not a joint of "
                             f"{pkg.urdf.name} (joints: {sorted(joints)})")
        if joints[j].get("type") not in ("revolute", "continuous"):
            raise ValueError(f"{src}: joints.wheels[{i}] = {j!r} is a {joints[j].get('type')} "
                             "joint (a wheel turns: continuous or revolute)")
    if pkg.kind == "wheel_loader":  # the wheels touch the ground: collision cylinders
        wheels = pkg.model.get("wheels", {})
        for i, j in enumerate(pkg.wheels):
            lk = joints[j].find("child").get("link")
            if lk not in wheels:
                raise ValueError(f"{src}: joints.wheels[{i}] = {j!r}: its link {lk!r} is not in "
                                 "[model.wheels] (give [radius, width]: the collision cylinder)")
            if abs(wheels[lk][0] - pkg.travel["wheel_radius"]) > 1e-3:
                raise ValueError(f"{src}: model.wheels.{lk} radius {wheels[lk][0]} differs from "
                                 f"travel.wheel_radius {pkg.travel['wheel_radius']}")
    named = [("travel.body_link", pkg.body_link), ("travel.base_link",
                                                    pkg.travel.get("base_link"))]
    if pkg.tool:
        named += [("tool.link", pkg.tool["link"])]
        named += [(f"tool.work_links[{i}]", lk) for i, lk in enumerate(pkg.tool["work_links"])]
    if pkg.bed is not None:
        named += [("bed.link", pkg.bed["link"])]
    named += [(f"cameras.{n}.parent", d["parent"]) for n, d in pkg.cameras.items()]
    named += [(f"lidars.{n}.parent", d["parent"]) for n, d in pkg.lidars.items()]
    for where, lk in named:
        if lk is not None and lk != "base" and lk not in links:
            raise ValueError(f"{src}: {where} = {lk!r} is not a link of {pkg.urdf.name} "
                             f"(links: {sorted(links)})")


RAKE_TOL = 45.0  # deg: rake_deg at most this far from the plate angle of the tool outline
EDGE_TOL = 0.02  # m: edge_xz / lip_xz at most this far from the tool outline


def _check_on_outline(pkg: MachinePackage, geo) -> None:
    """edge_xz and lip_xz must lie on the T0 outline (the convex hull of the tool mesh side
    view): the ledger measures the opening between them."""
    import numpy as np
    hull = np.asarray(geo.profile_xz, float)
    a, b = hull, np.roll(hull, -1, axis=0)
    for key in ("edge_xz", "lip_xz"):
        p = np.asarray(pkg.tool[key], float)
        ab = b - a
        t = np.clip(((p - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0.0, 1.0)
        d = float(np.min(np.hypot(*(a + t[:, None] * ab - p).T)))
        if d > EDGE_TOL:
            corners = ", ".join(f"[{x:.3f}, {z:.3f}]" for x, z in hull)
            raise ValueError(f"{pkg.manifest}: tool.{key} {tuple(pkg.tool[key])} is {d:.3f} m "
                             f"off the tool outline (the convex hull of the {pkg.tool['link']} "
                             f"mesh side view, corners: {corners}); put it on the outline")


def _tool_geometry(pkg: MachinePackage, m):
    """BucketGeometry of the [tool] from the tool link's prepared visual mesh (as the
    built-in machines: `site_machines.tool_from_mesh`), edge and lip checked on the outline."""
    from dataclasses import replace

    from coaria.robots.cad_models import mesh_dir
    from coaria.robots.site_machines import tool_from_mesh
    t = pkg.tool
    mesh = mesh_dir(m) / f"{t['link']}_visual.stl"
    if not mesh.is_file():
        raise ValueError(f"{pkg.manifest}: tool.link {t['link']!r} has no visual geometry (the "
                         "tool outline is taken from it)")
    try:
        geo = tool_from_mesh(mesh, edge_xz=t["edge_xz"], lip_xz=t["lip_xz"],
                             heap_factor=t["heap_factor"], width_margin=t["width_margin"],
                             side_spill_cost=t["side_spill_cost"],
                             extra_xz=t.get("extra_xz", ()), mode=t["mode"],
                             shell_abs_y=t["shell_abs_y"], mouth_lip_xz=t["mouth_lip_xz"],
                             teeth=t["teeth"], side_pour=t.get("side_pour", False))
    except ValueError as e:
        raise ValueError(f"{pkg.manifest}: [tool]: {e}") from None
    _check_on_outline(pkg, geo)
    edge_width, full = t.get("edge_width"), geo.width + 2 * t["width_margin"]
    if edge_width is not None and edge_width > full + 1e-6:
        raise ValueError(f"{pkg.manifest}: tool.edge_width {edge_width:g} is wider than the tool "
                         f"({full:.3f} m)")
    if t.get("rake_deg") is not None:
        from coaria.terrain.resistance import tool_shape
        drawn = math.degrees(tool_shape(geo).floor_angle)
        if abs((t["rake_deg"] - drawn + 180.0) % 360.0 - 180.0) > RAKE_TOL:
            raise ValueError(f"{pkg.manifest}: tool.rake_deg {t['rake_deg']:g} is more than "
                             f"{RAKE_TOL:g} deg from the plate of the tool outline ({drawn:.1f} "
                             "deg to the horizontal, + = rising away from the edge)")
    return replace(geo, edge_thickness=t.get("edge_thickness"), rake_deg=t.get("rake_deg"),
                   edge_width=edge_width)


def _site_spec(pkg: MachinePackage):
    from coaria.robots.cad_models import urdf_text
    from coaria.robots.site_machines import SiteMachineSpec, ToolSpec
    m = package_cad_model(pkg.name)
    text = urdf_text(m)
    _check_names(pkg, text)
    if pkg.kind == "dump_truck":
        return SiteMachineSpec(pkg.name, pkg.kind, joints=dict(pkg.joints),
                               joint_speed=dict(pkg.joint_speed), note=m.note,
                               extra=_vessel_extra(pkg, text), cad=pkg.name, **pkg.travel)
    geo = _tool_geometry(pkg, m)
    extra = {"body_link": pkg.body_link} if pkg.body_link else {}
    if pkg.kind == "custom":  # drive modes, efforts and the locomotion type
        extra.update(drive={r: dict(d) for r, d in pkg.drive.items()},
                     locomotion=dict(pkg.locomotion))
    return SiteMachineSpec(pkg.name, pkg.kind, joints=dict(pkg.joints),
                           joint_speed=dict(pkg.joint_speed), tool=ToolSpec(pkg.tool["link"], geo),
                           note=m.note, extra=extra, cad=pkg.name, **pkg.travel)


def vessel_hinge(pkg: MachinePackage, text: str) -> tuple[float, float]:
    """(x, z) of the vessel joint in the truck frame at the zero pose (the bed link origin)."""
    from coaria.robots.kinematics import URDFKinematics
    T = URDFKinematics(text).link_transform(pkg.bed["link"], {})
    return float(T[0, 3]), float(T[2, 3])


def _vessel_extra(pkg: MachinePackage, text: str) -> dict:
    """SiteMachineSpec.extra of a dump truck: the [bed] inner floor in the bed link frame (hinge
    at the origin, as cad_truck's vessel_box) and the rear edge the load pours over."""
    b = pkg.bed
    hx, hz = vessel_hinge(pkg, text)
    r = lambda v: round(float(v), 6)  # no float noise in reports
    x0, x1 = r(b["floor_x"][0] - hx), r(b["floor_x"][1] - hx)
    fz = r(b["floor_z"] - hz)
    return {"vessel_link": b["link"], "vessel_box": ((x0, x1), tuple(b["floor_y"]), fz),
            "vessel_lip": (r(x0 - b["wall"] - 0.025), 0.0, r(fz + 0.025))}


def package_site_spec(name: str):
    """Site machine spec of an excavator / dozer / dump truck package (None otherwise)."""
    from coaria.machines.package import SITE_KINDS
    pkg = find(name)
    if pkg is None or pkg.kind not in SITE_KINDS:
        return None
    return _cached(pkg, "site", _site_spec)


# ------------------------------------------------------------------------- wheel loaders
DIG_ATTACK = 0.06  # rad: the dig demo's edge-down tilt (policies.wheel_loader_dig.DigParams)


def dig_edge_x(spec, dig_boom: float) -> float:
    """Cutting-edge x of a wheel-loader spec at the dig demo's approach pose (boom `dig_boom`,
    bucket floor tilted DIG_ATTACK down), base link at x = 0, wheels unloaded (kinematics of
    the prepared URDF; the dynamic machine sags by its suspension)."""
    import numpy as np

    from coaria.robots.cad_models import cad_model, urdf_text
    from coaria.robots.kinematics import URDFKinematics
    kin = URDFKinematics(urdf_text(cad_model(spec.cad)))
    base = np.eye(4)
    base[2, 3] = spec.spawn_height
    q = {spec.boom_joint: dig_boom, spec.bucket_joint: -dig_boom - DIG_ATTACK}
    T = kin.link_transform(spec.bucket_link, q, base)
    e = T[:3, :3] @ np.array([spec.bucket.edge_xz[0], 0.0, spec.bucket.edge_xz[1]]) + T[:3, 3]
    return float(e[0])


def _wl_spec(pkg: MachinePackage):
    from dataclasses import replace

    from coaria.robots.cad_models import urdf_text
    from coaria.robots.wheel_loader import WheelLoaderSpec
    from coaria.robots.wheel_suspension import WheelSuspension
    m = package_cad_model(pkg.name)
    text = urdf_text(m)
    _check_names(pkg, text)
    geo = _tool_geometry(pkg, m)
    dyn = pkg.dynamic or {}
    susp = dyn.get("suspension", {})
    tr = pkg.travel
    import xml.etree.ElementTree as ET
    root = ET.fromstring(text)
    children = {j.find("child").get("link") for j in root.findall("joint")}
    root_link = next(lk.get("name") for lk in root.findall("link")
                     if lk.get("name") not in children)
    j = pkg.joints
    spec = WheelLoaderSpec(
        pkg.name, "", wheel_radius=tr["wheel_radius"], spawn_height=tr["spawn_height"],
        bucket=geo, steer_joint=j["steer"], boom_joint=j["boom"], bucket_joint=j["bucket"],
        wheel_joints=tuple(pkg.wheels), bucket_link=pkg.tool["link"],
        base_link=tr.get("base_link") or root_link, note=m.note, cad=pkg.name,
        dig_boom=pkg.demo.get("dig_boom", 0.04),
        suspension=None if susp is None else WheelSuspension(**susp))
    edge_x0 = pkg.demo.get("edge_x0")
    return replace(spec, edge_x0=edge_x0 if edge_x0 is not None
                   else dig_edge_x(spec, spec.dig_boom))


def package_wheel_loader_spec(name: str):
    """WheelLoaderSpec of a wheel-loader package (None for any other name)."""
    pkg = find(name)
    if pkg is None or pkg.kind != "wheel_loader":
        return None
    return _cached(pkg, "wl", _wl_spec)


# wheel-loader config fields a package sets (GenesisWLConfig; [travel] / [joint_speed] /
# [dynamic]): the package value replaces the config's default, an explicit value wins
WL_CONFIG_KEYS = {"max_speed": ("travel", "max_speed"), "steer_rate": ("joint_speed", "steer"),
                  "boom_rate": ("joint_speed", "boom"), "bucket_rate": ("joint_speed", "bucket"),
                  "tractive_force": ("dynamic", "tractive_force"),
                  "max_terrain_force": ("dynamic", "max_terrain_force")}


def package_wl_config(name: str) -> dict:
    """GenesisWLConfig values of a wheel-loader package ({} for any other name)."""
    pkg = find(name)
    if pkg is None or pkg.kind != "wheel_loader":
        return {}
    src = {"travel": pkg.travel, "joint_speed": pkg.joint_speed, "dynamic": pkg.dynamic or {}}
    return {k: float(src[sec][key]) for k, (sec, key) in WL_CONFIG_KEYS.items()
            if key in src[sec]}


# --------------------------------------------------------------------------- dump trucks
def _truck_spec(pkg: MachinePackage):
    from coaria.robots.dump_truck import DumpTruckSpec
    b = pkg.bed
    return DumpTruckSpec(pkg.name, bed_x=b["floor_x"], bed_y=b["floor_y"], floor_z=b["floor_z"],
                         side_height=b["side_height"], wall=b["wall"],
                         guard_height=b["guard_height"], cab_x=b["cab_x"],
                         cab_width=b["cab_width"], cab_z=b["cab_z"],
                         wheel_radius=b["wheel_radius"], axles_x=b["axles_x"], track=b["track"],
                         nominal_payload_kg=b["nominal_payload_kg"],
                         floor_top_z=b["floor_top_z"])


def package_truck_spec(name: str):
    """DumpTruckSpec of a dump-truck package (None for any other name)."""
    pkg = find(name)
    if pkg is None or pkg.kind != "dump_truck":
        return None
    return _cached(pkg, "truck", _truck_spec)


def _tipping_bed(pkg: MachinePackage):
    """TippingBed of the physical truck: the vessel joint (hinge, limits after `flip`) and the
    bed link's URDF mass."""
    import xml.etree.ElementTree as ET

    from coaria.robots.cad_models import urdf_text
    from coaria.robots.dump_truck import TippingBed
    from coaria.robots.kinematics import URDFKinematics
    text = urdf_text(package_cad_model(pkg.name))
    lo, hi = URDFKinematics(text).limits(pkg.joints["vessel"])
    mass = 0.0
    for lk in ET.fromstring(text).findall("link"):
        if lk.get("name") == pkg.bed["link"]:
            m = lk.find("inertial/mass")
            mass = float(m.get("value")) if m is not None else 0.0
    return TippingBed(hinge=vessel_hinge(pkg, text), mass=mass if mass > 0 else 2050.0,
                      lower=float(lo), upper=float(hi))


def package_tipping_bed(name: str):
    """TippingBed of a dump-truck package (None for any other name)."""
    pkg = find(name)
    if pkg is None or pkg.kind != "dump_truck":
        return None
    return _cached(pkg, "bed", _tipping_bed)


def package_ego_mount(name: str, mount: str = "ego"):
    from coaria.robots.camera_mounts import CameraMount
    pkg = find(name)
    if pkg is None or mount not in pkg.cameras:
        return None
    return CameraMount.from_dict(pkg.cameras[mount])


def package_lidar_mounts(name: str) -> dict | None:
    from coaria.robots.lidar_mounts import LidarMount
    pkg = find(name)
    if pkg is None:
        return None
    return {n: LidarMount.from_dict(d) for n, d in pkg.lidars.items()}


def package_work_links(name: str) -> tuple | None:
    """Links checked for clearance / given colliders: [tool] work_links, else the tool link."""
    pkg = find(name)
    if pkg is None:
        return None
    if not pkg.tool:  # dump truck: no tool (as cad_truck: the caller's default)
        return None
    return tuple(pkg.tool["work_links"]) or (pkg.tool["link"],)


def package_crawler_params(name: str):
    from coaria.backends.site_physical import CrawlerParams
    from coaria.machines.package import CRAWLER_KINDS
    pkg = find(name)
    if pkg is None or pkg.kind not in CRAWLER_KINDS:
        return None
    if pkg.dynamic is None:
        raise ValueError(f"{pkg.manifest}: --motion dynamic needs a [dynamic] section "
                         "(roller crawler parameters)")
    kw = dict(pkg.dynamic)
    kw["body"] = tuple(kw["body"])
    if pkg.kind == "custom":  # the effort of each [joints.<role>]
        kw["joint_torque"] = {r: d["effort"] for r, d in pkg.drive.items()}
    return CrawlerParams(**kw)


__all__ = ["dig_edge_x", "package_cad_model", "package_crawler_params", "package_ego_mount",
           "package_lidar_mounts", "package_site_spec", "package_tipping_bed",
           "package_truck_spec", "package_wheel_loader_spec", "package_wl_config",
           "package_work_links", "vessel_hinge"]
