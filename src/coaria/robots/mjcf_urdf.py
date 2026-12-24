"""MJCF -> URDF conversion for CAD exports written as MuJoCo XML (cad_backhoe20).

Handles the subset a SolidCraft export uses: a body tree with `pos` + `xyaxes` frames,
`inertial` with `fullinertia`, hinge / slide joints at the body origin, mesh and box geoms with
their own `pos` / `xyaxes`, and `equality connect` loop closures. The result is a URDF tree:

- link = body (renamed through `links`), its frame = the MJCF body frame, so mesh vertices and
  anchors keep their coordinates;
- inertial: MJCF `fullinertia` is M(xx yy zz xy xz yz) about the centre of mass in the body
  axes (no inertial quat in these exports) -> URDF ixx ixy ixz iyy iyz izz, origin = the
  inertial pos, rpy 0;
- joint origin = the child body pose in the parent body frame (joint `pos` must be 0, as in the
  export); hinge with a range -> revolute, without -> continuous; slide -> prismatic; axis in the
  child frame; effort / velocity placeholders (1000 / 10, as the other CAD exports; COARIA sets
  its own actuator limits);
- geoms: group 3 (hidden in MuJoCo, collision-only by convention) -> `<collision>`;
  `contype="0" conaffinity="0"` -> `<visual>` only; any other geom (default contype /
  conaffinity, i.e. it collides in MuJoCo) -> both `<visual>` and `<collision>` (the arm mesh of
  the 20 t backhoe);
- `equality connect` closures (hydraulic cylinder rods pinned to the boom / arm / side links,
  the side links pinned to the H-link) cannot be expressed in a URDF tree: they are dropped and
  listed in a comment; the loop links become display links whose pose COARIA solves
  kinematically (`coaria.robots.cad_models.LinkageSolver`: `Linkage.tip`, `FourBar`);
- actuators are dropped.

Anything outside this subset that would change the result is refused with a ValueError instead
of being ignored (`check_supported`): `<default>` classes and `class` / `childclass`, `<include>`
and `<frame>`, a `<compiler>` without `angle="radian"` or with other frame options, joint `ref`
other than 0, `limited="false"` with a `range`, mesh `scale` / `refpos` / `refquat`, geom
`fromto`, orientations other than `xyaxes` (`frame`). Re-exports and other MJCF files are
checked this way; `tests/test_cad_backhoe20.py` compares the result with MuJoCo's forward
kinematics and inertia when mujoco is installed.

NumPy and the standard library only.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

EFFORT, VELOCITY = 1000, 10  # URDF placeholders (not used by COARIA)

# assets/models/backhoe20_description (cad_backhoe20): MJCF body / joint names -> URDF names
# consistent with cad_backhoe (swing_link / boom_link / arm_link / bucket_link and the work
# joints keep their roles; display joints *_base_joint (barrel pivot) / *_stroke_joint (rod)).
BACKHOE20_LINKS = {
    "base_link_2": "base_link_2",  # under an empty root `base_link` (as the other exports)
    "upper_structure": "swing_link",
    "boom_cyl_l_barrel": "boom_cyl_l_barrel_link",
    "boom_cyl_l_rod": "boom_cyl_l_rod_link",
    "boom_cyl_r_barrel": "boom_cyl_r_barrel_link",
    "boom_cyl_r_rod": "boom_cyl_r_rod_link",
    "boom": "boom_link",
    "arm_cyl_barrel": "arm_cyl_barrel_link",
    "arm_cyl_rod": "arm_cyl_rod_link",
    "arm": "arm_link",
    "bucket": "bucket_link",  # the bucket itself (the tool link, as cad_backhoe)
    "bucket_link": "h_link",  # the export's "bucket_link" is the H-link (four-bar coupler)
    "bucket_cyl_barrel": "bucket_cyl_barrel_link",
    "bucket_cyl_rod": "bucket_cyl_rod_link",
    "side_links": "side_link",  # the pair of side links (four-bar rocker on the arm)
}
BACKHOE20_JOINTS = {
    "swing_joint": "swing_joint",
    "boom_joint": "boom_joint",
    "arm_joint": "arm_joint",
    "bucket_joint": "bucket_joint",
    "boom_cyl_l_root": "boom_cyl_l_base_joint",
    "boom_cyl_l_stroke": "boom_cyl_l_stroke_joint",
    "boom_cyl_r_root": "boom_cyl_r_base_joint",
    "boom_cyl_r_stroke": "boom_cyl_r_stroke_joint",
    "arm_cyl_root": "arm_cyl_base_joint",
    "arm_cyl_stroke": "arm_cyl_stroke_joint",
    "bucket_cyl_root": "bucket_cyl_base_joint",
    "bucket_cyl_stroke": "bucket_cyl_stroke_joint",
    "bucket_link_lower": "h_link_joint",
    "side_link_joint": "side_link_joint",
}
BACKHOE20 = {"robot": "backhoe20", "ros_package": "backhoe20_description",
             "links": BACKHOE20_LINKS, "joints": BACKHOE20_JOINTS, "root": "base_link"}


def _vec(s: str | None, default: str) -> np.ndarray:
    return np.array([float(v) for v in (s or default).split()])


def xyaxes_matrix(s: str | None) -> np.ndarray:
    """Rotation of an MJCF `xyaxes` frame (columns x, y, z; y orthogonalised as MuJoCo)."""
    if s is None:
        return np.eye(3)
    v = _vec(s, "")
    x = v[:3] / np.linalg.norm(v[:3])
    y = v[3:] - x * (x @ v[3:])
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


def frame(e: ET.Element) -> np.ndarray:
    """4x4 transform of an MJCF element (`pos`, `xyaxes`; other orientation forms refused)."""
    for a in ("quat", "axisangle", "euler", "zaxis"):
        if e.get(a) is not None:
            raise ValueError(f"MJCF {e.tag} {e.get('name')}: orientation '{a}' not supported")
    T = np.eye(4)
    T[:3, :3] = xyaxes_matrix(e.get("xyaxes"))
    T[:3, 3] = _vec(e.get("pos"), "0 0 0")
    return T


def matrix_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """URDF rpy of R = Rz(y) Ry(p) Rx(r) (as `coaria.robots.cad_models.matrix_rpy`)."""
    p = float(np.arcsin(np.clip(-R[2, 0], -1.0, 1.0)))
    if abs(np.cos(p)) > 1e-9:
        r = float(np.arctan2(R[2, 1], R[2, 2]))
        y = float(np.arctan2(R[1, 0], R[0, 0]))
    else:
        r = 0.0
        y = float(np.arctan2(-R[0, 1], R[1, 1]))
    return r, p, y


def _f(v) -> str:
    return " ".join(f"{float(x) + 0.0:.12g}" for x in np.atleast_1d(v))  # + 0.0: no "-0"


def _origin(T: np.ndarray) -> str:
    rpy = np.array(matrix_rpy(T[:3, :3]))
    p = T[:3, 3].copy()
    for a in (rpy, p):
        a[np.abs(a) < 1e-12] = 0.0
    return f'<origin xyz="{_f(p)}" rpy="{_f(rpy)}"/>'


def _geom_kind(g: ET.Element) -> tuple[bool, bool]:
    """(visual, collision) per the rules of the module docstring."""
    if g.get("group") == "3":
        return False, True
    if g.get("contype") == "0" and g.get("conaffinity") == "0":
        return True, False
    return True, True


def _geometry(g: ET.Element, meshes: dict, ros_package: str) -> str:
    t = g.get("type", "sphere")
    if t == "mesh":
        return f'<mesh filename="package://{ros_package}/meshes/{meshes[g.get("mesh")]}"/>'
    s = _vec(g.get("size"), "0")
    if t == "box":
        return f'<box size="{_f(2 * s)}"/>'  # MJCF half sizes
    if t == "sphere":
        return f'<sphere radius="{_f(s[0])}"/>'
    if t == "cylinder":
        return f'<cylinder radius="{_f(s[0])}" length="{_f(2 * s[1])}"/>'
    raise ValueError(f"MJCF geom type {t!r} not supported")


_COMPILER_OK = {"angle", "autolimits", "meshdir", "texturedir", "assetdir", "strippath"}


def check_supported(doc: ET.Element) -> None:
    """Raise ValueError for MJCF features the converter would silently mis-convert."""
    def bad(e: ET.Element, what: str) -> ValueError:
        return ValueError(f"MJCF <{e.tag} name={e.get('name')!r}>: {what} not supported "
                          "(coaria.robots.mjcf_urdf handles a subset, see the module docstring)")

    for tag in ("default", "include", "frame", "replicate", "attach"):
        e = doc.find(f".//{tag}")
        if e is not None:
            raise bad(e, f"<{tag}>")
    comps = doc.findall(".//compiler")
    if not any(c.get("angle") == "radian" for c in comps):
        raise ValueError('MJCF: <compiler angle="radian"/> required (the MJCF default is degree)')
    for c in comps:
        extra = set(c.attrib) - _COMPILER_OK
        if extra:
            raise bad(c, f"compiler attribute(s) {sorted(extra)}")
        if c.get("autolimits") == "false":
            raise bad(c, 'autolimits="false"')
    for e in doc.iter():
        for a in ("class", "childclass"):
            if e.get(a) is not None:
                raise bad(e, f"attribute '{a}'")
    for j in doc.iter("joint"):
        if j.get("ref") is not None and abs(float(j.get("ref"))) > 0.0:
            raise bad(j, "joint ref != 0")
        if j.get("limited") == "false" and j.get("range") is not None:
            raise bad(j, 'limited="false" with a range')
    for m in doc.iter("mesh"):
        for a in ("scale", "refpos", "refquat"):
            if m.get(a) is not None:
                raise bad(m, f"mesh '{a}'")
    for g in doc.iter("geom"):
        if g.get("fromto") is not None:
            raise bad(g, "geom 'fromto'")


def convert(mjcf: str | Path, robot: str, ros_package: str, links: dict, joints: dict,
            root: str | None = "base_link") -> str:
    """URDF text of an MJCF body tree (rules in the module docstring). `links` / `joints`: MJCF
    name -> URDF name (every body / joint must be listed). `root`: name of an empty root link
    fixed to the top body at its pose (None: the top body is the root, at the origin)."""
    path = Path(mjcf)
    doc = ET.parse(path).getroot()
    check_supported(doc)
    meshes = {m.get("name"): Path(m.get("file")).name for m in doc.iter("mesh")
              if m.get("file") is not None}
    material_n = [0]
    out_links, out_joints = [], []
    tops = doc.find("worldbody").findall("body")
    if len(tops) != 1:
        raise ValueError(f"expected one top body, got {len(tops)}")

    def color(g):
        rgba = g.get("rgba")
        if rgba is None:
            return ""
        material_n[0] += 1
        return f'<material name="{robot}_mat{material_n[0]}"><color rgba="{_f(_vec(rgba, ""))}"/></material>'

    def body(b: ET.Element, parent: str | None, T_parent_body: np.ndarray) -> None:
        name = links[b.get("name")]
        parts = [f'  <link name="{name}">']
        inr = b.find("inertial")
        if inr is not None:
            if inr.get("quat") is not None or inr.get("diaginertia") is not None:
                raise ValueError(f"{b.get('name')}: only fullinertia without quat is supported")
            I = _vec(inr.get("fullinertia"), "")  # xx yy zz xy xz yz
            parts.append(f'    <inertial><origin xyz="{_f(_vec(inr.get("pos"), "0 0 0"))}" '
                         f'rpy="0 0 0"/><mass value="{_f(float(inr.get("mass")))}"/><inertia '
                         f'ixx="{_f(I[0])}" ixy="{_f(I[3])}" ixz="{_f(I[4])}" iyy="{_f(I[1])}" '
                         f'iyz="{_f(I[5])}" izz="{_f(I[2])}"/></inertial>')
        for g in b.findall("geom"):
            vis, col = _geom_kind(g)
            geo = _geometry(g, meshes, ros_package)
            o = _origin(frame(g))
            if vis:
                parts.append(f"    <visual>{o}<geometry>{geo}</geometry>{color(g)}</visual>")
            if col:
                parts.append(f"    <collision>{o}<geometry>{geo}</geometry></collision>")
        parts.append("  </link>")
        out_links.append("\n".join(parts))
        js = b.findall("joint")
        if len(js) > 1:
            raise ValueError(f"{b.get('name')}: more than one joint")
        if parent is not None:
            if js:
                j = js[0]
                if np.linalg.norm(_vec(j.get("pos"), "0 0 0")) > 1e-12:
                    raise ValueError(f"joint {j.get('name')}: pos must be the body origin")
                t = j.get("type", "hinge")
                rng = j.get("range")
                if t == "hinge":
                    kind = "revolute" if rng is not None else "continuous"
                elif t == "slide":
                    kind = "prismatic"
                    if rng is None:
                        raise ValueError(f"slide joint {j.get('name')} without a range")
                else:
                    raise ValueError(f"joint type {t!r} not supported")
                lim = (f'<limit lower="{_f(_vec(rng, "")[0])}" upper="{_f(_vec(rng, "")[1])}" '
                       f'effort="{EFFORT}" velocity="{VELOCITY}"/>' if rng is not None else
                       f'<limit effort="{EFFORT}" velocity="{VELOCITY}"/>')
                out_joints.append(
                    f'  <joint name="{joints[j.get("name")]}" type="{kind}">'
                    f'{_origin(T_parent_body)}<parent link="{parent}"/><child link="{name}"/>'
                    f'<axis xyz="{_f(_vec(j.get("axis"), "0 0 1"))}"/>{lim}</joint>')
            else:
                out_joints.append(f'  <joint name="{name}_fixed" type="fixed">'
                                  f'{_origin(T_parent_body)}<parent link="{parent}"/>'
                                  f'<child link="{name}"/></joint>')
        for c in b.findall("body"):
            body(c, name, frame(c))

    top = tops[0]
    if root is not None:
        out_links.append(f'  <link name="{root}"/>')
        body(top, root, frame(top))
    else:
        if np.abs(frame(top) - np.eye(4)).max() > 1e-12:
            raise ValueError("the top body is not at the origin: give a root link")
        body(top, None, np.eye(4))
    closures = []
    for c in doc.iter("connect"):
        closures.append(f"  {c.get('name')}: {links[c.get('body1')]} anchor ({c.get('anchor')})"
                        f" -> {links[c.get('body2')]}")
    rel = path.name
    head = ('<?xml version="1.0"?>\n'
            f"<!-- Generated by coaria.robots.mjcf_urdf (scripts/mjcf_to_urdf.py) from "
            f"mjcf/{rel}; do not edit.\n"
            "     MJCF equality connect closures dropped (URDF is a tree; COARIA solves the loop\n"
            "     links for display, coaria.robots.cad_models), anchors in the first link frame:\n"
            + "\n".join("    " + c for c in closures) + " -->")
    return "\n".join([head, f'<robot name="{robot}">', *out_links, *out_joints, "</robot>", ""])


def connect_anchors(mjcf: str | Path, links: dict) -> dict:
    """{closure name: (URDF link of body1, anchor (3,) in its frame, URDF link of body2)}."""
    doc = ET.parse(Path(mjcf)).getroot()
    return {c.get("name"): (links[c.get("body1")], _vec(c.get("anchor"), "0 0 0"),
                            links[c.get("body2")]) for c in doc.iter("connect")}


__all__ = ["BACKHOE20", "BACKHOE20_JOINTS", "BACKHOE20_LINKS", "check_supported",
           "connect_anchors", "convert", "frame", "xyaxes_matrix"]
