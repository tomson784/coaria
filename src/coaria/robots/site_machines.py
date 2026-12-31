"""Crawler site machines (provisional).

assets/models CAD exports (`CAD_SITE_MACHINES`: cad_backhoe, cad_backhoe20, cad_dozer,
cad_truck). Tool geometry below is derived from the meshes (not manufacturer data).
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from coaria.core.naming import KIND_LEGACY, warn_renamed
from coaria.robots.kinematics import URDFKinematics, rpy_matrix
from coaria.robots.wheel_loader import convex_hull_2d
from coaria.terrain.heightfield import BucketGeometry


@dataclass(frozen=True)
class ToolSpec:
    link: str
    geometry: BucketGeometry  # profile in the link frame, x out of the opening


@dataclass(frozen=True)
class SiteMachineSpec:
    name: str
    kind: str
    joints: dict[str, str]  # role -> URDF joint name
    joint_speed: dict[str, float]  # role -> max |rate| (rad/s), provisional
    track_length: float  # m, contact length of one track
    track_gauge: float  # m, distance between track centre lines
    max_speed: float  # m/s travel, provisional
    max_yaw_rate: float  # rad/s, provisional
    tool: ToolSpec | None = None
    note: str = ""
    extra: dict = field(default_factory=dict)
    cad: str | None = None  # coaria.robots.cad_models name (assets/models): normalised URDF

    def __post_init__(self) -> None:
        # contract 0.4.0 (S2): kind "carrier" is the old name of "dump_truck"
        if self.kind in KIND_LEGACY:
            new = KIND_LEGACY[self.kind]
            warn_renamed(f"kind={self.kind}", f"kind={new}", "SiteMachineSpec")
            object.__setattr__(self, "kind", new)

    def urdf_text(self) -> str:
        from coaria.robots.cad_models import cad_model, urdf_text
        return urdf_text(cad_model(self.cad))

    def urdf_path(self, out_dir: Path) -> Path:
        out_dir.mkdir(parents=True, exist_ok=True)
        p = out_dir / f"{self.name}.urdf"
        text = self.urdf_text()
        if not p.exists() or p.read_text() != text:
            tmp = p.with_name(f".{p.name}.{os.getpid()}.tmp")  # atomic for parallel jobs
            tmp.write_text(text)
            os.replace(tmp, p)
        return p

    def kinematics(self) -> URDFKinematics:
        return URDFKinematics(self.urdf_text())


def _mesh_vertices(path: Path, rpy=(0.0, 0.0, 0.0)) -> np.ndarray:
    import trimesh  # optional dependency (sim extra); geometry only
    v = np.asarray(trimesh.load(path, force="mesh").vertices, dtype=float)
    return v @ rpy_matrix(*rpy).T


def tool_from_mesh(path: Path, edge_xz, lip_xz, rpy=(0.0, 0.0, 0.0), heap_factor=1.0,
                   width_margin: float = 0.0, side_spill_cost: float = 1.0,
                   extra_xz=(), mode: str = "attitude",
                   shell_abs_y: float | None = None,
                   mouth_lip_xz=None, teeth: bool = False,
                   side_pour: bool = False) -> BucketGeometry:
    """Envelope = convex hull of the mesh side (x-z) profile in the link frame (plus
    `extra_xz` points, e.g. the blade-load wedge in front of a dozer blade).

    shell_abs_y: when given, `shell_profile_xz` = the hull of the vertices with |y| above it
    (the side plates, without the pin bosses between them that the envelope closes over). The
    cutting edge and the lip must lie on it.

    mouth_lip_xz: when given (not with mode "push"), the particle collision plates get their
    own outline on the mid-width inner outline (`plate_outline_xz`, clipped to the shell or
    the envelope) with the opening from the cutting edge through this point, the front edge
    of the top plate (`coaria.robots.bucket_outline.plate_outline_with_mouth`; its lip is
    `plate_lip_xz`). Without it the plates follow the shell, else the envelope
    (`BucketGeometry.plate_profile_xz`).

    teeth (with mouth_lip_xz): the cutting edge is a row of teeth (edge_xz = the tips). The
    floor plate then starts at the drawn base edge between the teeth (`tooth_base_xz`) and
    each drawn tooth gets its own plate (`tooth_plates_xz`, `bucket_outline.tooth_row`); the
    plate outline, its mouth and the T0 edge stay on the tips.

    mode "push": `blade_face_xz` = the drawn front face of the blade
    (`bucket_outline.blade_face_outline`), where the particle proxy's moldboard lies.

    side_pour (opt-in): the T0 bucket also pours over its lower side plate when it
    tilts sideways (`BucketGeometry.side_pour`)."""
    v = _mesh_vertices(path, rpy)
    pts = v[:, [0, 2]]
    if len(extra_xz):
        pts = np.vstack([pts, np.asarray(extra_xz, float)])
    hull = convex_hull_2d(pts)
    width = float(np.ptp(v[:, 1])) - 2 * width_margin
    shell = None
    if shell_abs_y is not None:
        shell = tuple(map(tuple, convex_hull_2d(v[np.abs(v[:, 1]) > shell_abs_y][:, [0, 2]])))
    inner = plates = plate_lip = tooth_base = face = None
    tooth_plates: tuple = ()
    if mode != "push":  # a dozer blade carries no payload
        from coaria.robots.bucket_outline import plate_outline_with_mouth, tool_inner_outline
        inner = tool_inner_outline(path, hull, edge_xz, lip_xz, width / 2, rpy=rpy)
        if inner is not None and mouth_lip_xz is not None:
            plates, plate_lip = plate_outline_with_mouth(inner, shell or hull, edge_xz,
                                                         mouth_lip_xz, envelope_xz=hull)
            if teeth:
                tooth_base, tooth_plates = _tooth_row(path, rpy, edge_xz, plates, plate_lip,
                                                      width)
    else:
        try:
            from coaria.robots.bucket_outline import blade_face_outline
            face = blade_face_outline(path, edge_xz, lip_xz, width / 2, rpy=rpy)
        except ImportError:
            face = None
    return BucketGeometry(tuple(map(tuple, hull)), tuple(edge_xz), tuple(lip_xz), width,
                          heap_factor=heap_factor, side_spill_cost=side_spill_cost, mode=mode,
                          shell_profile_xz=shell, inner_profile_xz=inner,
                          plate_outline_xz=plates, plate_lip_xz=plate_lip,
                          tooth_base_xz=tooth_base, tooth_plates_xz=tooth_plates,
                          blade_face_xz=face, side_pour=side_pour)


def _tooth_row(path, rpy, edge_xz, plates, plate_lip, width):
    """(base edge, tooth plates) of a bucket with a row of teeth (`tool_from_mesh` teeth=True),
    or (None, ()) when the mesh sections find no gap between teeth. Forward = from the floor
    plate's back corner (the tip's neighbour on the plate outline that is not the plate lip)
    to the tips."""
    from coaria.robots.bucket_outline import tooth_row
    p = np.asarray(plates, float)
    ie = int(np.argmin(np.hypot(*(p - np.asarray(edge_xz, float)).T)))
    nb = [p[ie - 1], p[(ie + 1) % len(p)]]
    toward = max(nb, key=lambda q: float(np.hypot(*(q - np.asarray(plate_lip, float)))))
    row = tooth_row(path, edge_xz, toward, width / 2, rpy=rpy)
    if row is None:
        return None, ()
    return row


def _cad_specs() -> dict[str, SiteMachineSpec]:
    """Machines of assets/models (coaria.robots.cad_models), if present. Tool edge / lip
    points from the meshes in the normalised link frames (2026-12-06)."""
    from coaria.robots.cad_models import CAD_MODELS, mesh_dir
    out = {}
    m = CAD_MODELS["cad_backhoe"]
    if m.available():
        out["cad_backhoe"] = SiteMachineSpec(
            "cad_backhoe", "excavator",
            joints={"swing": "swing_joint", "boom": "boom_joint", "arm": "arm_joint",
                    "bucket": "bucket_joint"},
            joint_speed={"swing": 0.7, "boom": 0.4, "arm": 0.5, "bucket": 0.8},
            track_length=1.8, track_gauge=1.2, max_speed=1.0, max_yaw_rate=0.4,
            tool=ToolSpec("bucket_link", tool_from_mesh(
                mesh_dir(m) / "bucket_link_visual.stl", edge_xz=(-0.27, -0.66),
                lip_xz=(-0.10, 0.10), width_margin=0.02, mode="drive",
                # side plates (|y| 0.16..0.2 m): the envelope closes over the pin bosses up to
                # z 0.29 above the top plate (z ~0); particles held there were drawn outside
                # the bucket (2026-12-18)
                shell_abs_y=0.15,
                # collision plates on the inner outline (2026-12-19): on the shell, 6 % of the
                # held particles ended outside the drawn walls (the floor, back and top plates
                # lie inside the side plates). The cavity opens below the top plate (z 0; the
                # strip x -0.1, z 0..0.1 closes the pocket above it), so the plates' opening
                # runs from the tooth tips to its front edge
                mouth_lip_xz=(-0.10, 0.0),
                # the floor plate starts at the base edge between the teeth, one plate per tooth
                # (2026-12-19: from the tips the floor plate ran 0.12 m past the drawn base
                # edge in the gaps and held particles drawn between the teeth)
                teeth=True)),
            extra={"body_link": "swing_link"}, note=m.note, cad=m.name)
    m = CAD_MODELS["cad_backhoe20"]
    if m.available():
        # 20 t class. Tracks from the export's collision boxes /
        # base mesh: ground contact x -1.93..1.93 (3.8 m), track centres y +-1.1 (gauge 2.2).
        # Bucket (normalised bucket_link frame): edge = tooth tips (-0.90, -1.40); lip = a vertex
        # of the profile hull (-0.13, 0.12) next to the pin boss (the top plate's front edge,
        # -0.18, -0.13 in the mesh section at y 0.2, lies 0.07 m inside the hull, which
        # tool_from_mesh rejects; the hull runs from the teeth straight to the boss, as with
        # cad_backhoe's lip (-0.10, 0.10)). Joint speeds and travel limits are cad_backhoe's
        # (provisional).
        out["cad_backhoe20"] = SiteMachineSpec(
            "cad_backhoe20", "excavator",
            joints={"swing": "swing_joint", "boom": "boom_joint", "arm": "arm_joint",
                    "bucket": "bucket_joint"},
            joint_speed={"swing": 0.7, "boom": 0.4, "arm": 0.5, "bucket": 0.8},
            track_length=3.9, track_gauge=2.2, max_speed=1.0, max_yaw_rate=0.35,
            tool=ToolSpec("bucket_link", tool_from_mesh(
                mesh_dir(m) / "bucket_link_visual.stl", edge_xz=(-0.90, -1.40),
                lip_xz=(-0.13, 0.12), width_margin=0.05, mode="drive",
                # collision plates on the inner outline below the top plate, opening from the
                # tooth tips to the top plate's front edge (2026-12-19; on the hull they
                # reached up to the pin bosses)
                mouth_lip_xz=(-0.18, -0.13),
                teeth=True)),  # floor plate from the base edge, one plate per tooth (2026-12-19)
            extra={"body_link": "swing_link"}, note=m.note, cad=m.name)
    m = CAD_MODELS["cad_dozer"]
    if m.available():
        out["cad_dozer"] = SiteMachineSpec(
            "cad_dozer", "dozer",
            joints={"lift": "blade_lift_joint", "tilt": "blade_tilt_joint"},
            joint_speed={"lift": 0.25, "tilt": 0.1},
            track_length=2.6, track_gauge=1.9, max_speed=1.5, max_yaw_rate=0.4,
            tool=ToolSpec("blade", tool_from_mesh(
                mesh_dir(m) / "blade_visual.stl", edge_xz=(0.32, -0.45), lip_xz=(0.30, 0.79),
                side_spill_cost=10.0, mode="push")),
            note=m.note, cad=m.name)
    m = CAD_MODELS["cad_truck"]
    if m.available():
        # the dump truck (loaded under a conveyor, tips its bed): wheelbase as the contact
        # length for the ground fit
        out["cad_truck"] = SiteMachineSpec(
            "cad_truck", "dump_truck",
            joints={"vessel": "bed_joint"}, joint_speed={"vessel": 0.25},
            track_length=5.0, track_gauge=1.86, max_speed=1.5, max_yaw_rate=0.35,
            extra={"vessel_link": "bed",
                   # inner floor box in the bed link frame (hinge at the origin): x, y, floor z
                   "vessel_box": ((-0.35, 4.95), (-1.17, 1.17), 0.075),
                   "vessel_lip": (-0.45, 0.0, 0.1)},  # rear edge (tailgate) in the bed frame
            note=m.note, cad=m.name)
    return out


_CACHE: dict[str, SiteMachineSpec] = {}


def on_tracks(spec) -> bool:
    """Whether a site machine stands on tracks, not on wheels (which rollers stand in for in a machine
    package)."""
    return spec.kind != "dump_truck" and \
        spec.extra.get("locomotion", {}).get("type") not in ("wheels", "articulated")


def site_machine(name: str) -> SiteMachineSpec:
    """Spec of a built-in site machine (`CAD_SITE_MACHINES`) or of a machine package
    (excavator / dozer / dump truck, `coaria.machines.package`)."""
    if name not in CAD_SITE_MACHINES:
        from coaria.robots.packaged import package_site_spec
        spec = package_site_spec(name)
        if spec is not None:
            return spec
    if not _CACHE:
        _CACHE.update(_cad_specs())
    if name not in _CACHE:
        raise KeyError(f"site machine {name!r} is not available (assets/models: "
                       f"{', '.join(CAD_SITE_MACHINES)}; machine packages: "
                       "$COARIA_MACHINE_PATH)")
    return _CACHE[name]


def is_site_machine(name: str) -> bool:
    """A built-in site machine or a machine package (without building its spec)."""
    if name in CAD_SITE_MACHINES:
        return True
    from coaria.machines.package import SITE_KINDS, find_kind
    return find_kind(name, SITE_KINDS) is not None


CAD_SITE_MACHINES = ("cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck")
