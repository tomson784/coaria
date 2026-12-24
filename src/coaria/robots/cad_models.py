"""Machine models from assets/models (CAD exports written for COARIA).

The packages under assets/models (`<machine>_description/{urdf,meshes}`) are used unchanged.
Their link frames are whatever the CAD export chose, so `prepare()` writes a simulator copy:

- **frames normalised**: every link frame keeps its origin (the joint position) but is turned to
  the world axes of the zero pose (x forward, z up), as in the COARIA generic models. Wheel
  links instead get z along the axle (+y), so positive wheel rotation rolls forward. Joint axes
  follow, and joints listed in `flip` change sign (limits and mimic factors with them) so that
  the COARIA conventions hold (boom raise +, bucket curl +, articulation left +, ...).
- **root moved** to `root_origin` (wheel loader: rear-axle centre, as the generic loaders).
- **meshes**: visual and collision meshes are baked into the new link frames and decimated
  (fast_simplification, a Genesis dependency) into a cache (outputs/cache/cad_models); wheels
  collide as cylinders; display-only linkage links (cylinders, rods) have no collision.
- **paint**: the export gives one colour per link, and the cabs are part of the body links (one
  STL per link, no per-face colour). The STL keeps the CAD bodies as separate connected
  components, so `paint` picks bodies by their bounding box (normalised link frame) and gives
  them their own colour: they become extra `<visual>` elements of that link.
- **display linkages**: hydraulic cylinders that are not `mimic` joints in the URDF are solved
  from the driven links (`linkage_q`) for kinematic display.

Geometry and masses are those of the CAD export (provisional, not manufacturer data).
"""
from __future__ import annotations

import hashlib
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from coaria.robots.kinematics import URDFKinematics, axis_angle, rpy_matrix

REPO_ROOT = Path(__file__).resolve().parents[3]
MODELS_DIR = REPO_ROOT / "assets" / "models"
CACHE_DIR = REPO_ROOT / "outputs" / "cache" / "cad_models"
FORMAT = 8  # bump when the generated files change


@dataclass(frozen=True)
class Linkage:
    """Display cylinder: `barrel` pivots on its parent and points at the rod pin; `rod` either
    pivots on the driven link (revolute / continuous, its parent) and points back at the barrel
    pin, or slides out of the barrel (prismatic) to an attachment point on `attach_link`.

    Prismatic rod: the attachment point is `tip` (rod pin in the rod link's frame of the source
    URDF, e.g. an MJCF `equality connect` anchor) or, without it, the far end of the rod mesh
    along the stroke. `tip` is runtime data only (repr=False: it does not enter the mesh-cache
    key, the generated files do not depend on it)."""
    barrel: str
    rod: str
    attach_link: str | None = None  # prismatic rod: link that carries the rod end
    tip: tuple[float, float, float] | None = field(default=None, repr=False)


@dataclass(frozen=True)
class FourBar:
    """Display four-bar of a bucket linkage (cad_backhoe20): the `rocker` link (side links)
    pivots on the fixed link (the arm), the `coupler` link (H-link) pivots on the driven link
    (the bucket), and the two are pinned together at `pin` (rocker link frame of the source
    URDF). For any driven pose, the rocker angle puts the pin at the coupler length from the
    coupler pivot (circle intersection in the rocker plane, the branch of the zero pose), and
    the coupler turns to point at the pin. Solved before the `linkages`, so a cylinder may
    attach to the rocker. Runtime data only (not in the mesh-cache key)."""
    rocker: str  # joint (revolute / continuous) of the rocker link on the fixed link
    coupler: str  # joint of the coupler link on the driven link
    pin: tuple[float, float, float]


@dataclass(frozen=True)
class Paint:
    """Colour for some CAD bodies of a link: the connected components of the link's visual mesh
    whose bounding box matches one of `bodies` ((lo xyz, hi xyz) in the normalised link frame,
    within 0.01 m). The first matching paint of a link wins."""
    link: str
    rgba: str
    bodies: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...]
    label: str = ""


GLASS = "0.3725 0.5098 0.5882 0.4"  # the backhoe export's cab glass colour
# cad_backhoe20 scheme (fictional, generic; see its CadModel)
BH_CHARCOAL = "0.1686 0.1686 0.1686 1"  # cad_backhoe's barrels / cab trim
BH_STEEL = "0.2275 0.2275 0.2275 1"  # cad_backhoe's bucket
BH_COUNTERWEIGHT = "0.3333 0.3333 0.3333 1"  # cad_backhoe's upper structure
BH_BLACK = "0.08 0.08 0.08 1"
BH_PIN = "0.55 0.56 0.57 1"
BH_LAMP = "0.85 0.85 0.8 1"


@dataclass(frozen=True)
class CadModel:
    name: str
    package: str  # assets/models/<package>
    urdf: str  # relative to the package
    ros_package: str  # name used in package:// URIs
    kind: str
    root_origin: tuple[float, float, float] = (0.0, 0.0, 0.0)  # new base origin (CAD frame)
    wheels: dict = field(default_factory=dict)  # wheel link -> (radius, width)
    flip: tuple[str, ...] = ()
    limits: dict = field(default_factory=dict)  # joint -> (lower, upper), COARIA sign
    no_collision: tuple[str, ...] = ()
    linkages: tuple[Linkage, ...] = ()
    # display four-bars (solved before `linkages`); runtime only, kept out of the cache key
    four_bars: tuple[FourBar, ...] = field(default=(), repr=False)
    paint: tuple[Paint, ...] = ()
    # link -> rgba replacing the export's colour of the link's visual (its unpainted bodies);
    # in the URDF only, which urdf_text() rebuilds on every call. The meshes do not change, so
    # it stays out of the mesh-cache key (repr=False; the other models' caches stay valid)
    colors: dict = field(default_factory=dict, repr=False)
    visual_faces: tuple[float, int, int] = (0.12, 1500, 40000)  # fraction, min, max per mesh
    collision_faces: int = 1500
    note: str = ""
    # machine package (coaria.machines.package): the package directory, outside
    # assets/models. Mesh URIs are then resolved inside it (`package://<any>/<rest>` or a path
    # relative to the URDF), and links whose visuals are primitives (box / cylinder / sphere)
    # get a mesh of them in the cache. Kept out of the cache key's repr (built-in caches stay)
    root_dir: str | None = field(default=None, repr=False)

    @property
    def package_dir(self) -> Path:
        return Path(self.root_dir) if self.root_dir else MODELS_DIR / self.package

    @property
    def source(self) -> Path:
        return self.package_dir / self.urdf

    def available(self) -> bool:
        return self.source.is_file()


# ---------------------------------------------------------------------------- transforms
def _T(R=None, p=None) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


def _origin(e) -> np.ndarray:
    o = e.find("origin") if e is not None else None
    if o is None:
        return np.eye(4)
    xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
    return _T(rpy_matrix(*rpy), xyz)


def matrix_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Inverse of `rpy_matrix` (R = Rz(y) Ry(p) Rx(r))."""
    p = float(np.arcsin(np.clip(-R[2, 0], -1.0, 1.0)))
    if abs(np.cos(p)) > 1e-9:
        r = float(np.arctan2(R[2, 1], R[2, 2]))
        y = float(np.arctan2(R[1, 0], R[0, 0]))
    else:  # gimbal lock: put everything in yaw
        r = 0.0
        y = float(np.arctan2(-R[0, 1], R[1, 1]))
    return r, p, y


def _fmt(v) -> str:
    return " ".join(f"{float(x):.12g}" for x in v)


def _origin_xml(T: np.ndarray) -> str:
    return f'<origin xyz="{_fmt(T[:3, 3])}" rpy="{_fmt(matrix_rpy(T[:3, :3]))}"/>'


def _clean_axis(a: np.ndarray) -> np.ndarray:
    a = a / np.linalg.norm(a)
    a[np.abs(a) < 1e-9] = 0.0
    return a


WHEEL_R = rpy_matrix(-np.pi / 2, 0.0, 0.0)  # wheel link: z along +y (world, zero pose)


# ---------------------------------------------------------------------------- preparation
@dataclass
class _Parsed:
    root: ET.Element
    links: dict
    joints: list
    world: dict  # link -> CAD-frame transform at the zero pose
    new: dict  # link -> normalised frame (CAD coordinates)
    sign: dict  # joint -> +1 / -1
    root_link: str


def _parse(m: CadModel) -> _Parsed:
    root = ET.parse(m.source).getroot()
    links = {lk.get("name"): lk for lk in root.findall("link")}
    joints = root.findall("joint")
    children = {j.find("child").get("link") for j in joints}
    root_link = next(n for n in links if n not in children)
    world = {root_link: np.eye(4)}
    pending = list(joints)
    while pending:
        rest = []
        for j in pending:
            p, c = j.find("parent").get("link"), j.find("child").get("link")
            if p in world:
                world[c] = world[p] @ _origin(j)
            else:
                rest.append(j)
        if len(rest) == len(pending):
            raise ValueError(f"{m.name}: joints not connected to the root")
        pending = rest
    # the root and the links fixed to it at the same place (CAD "base_link_2") move together
    base = {root_link}
    for j in joints:
        if (j.get("type") == "fixed" and j.find("parent").get("link") in base
                and np.allclose(_origin(j), np.eye(4))):
            base.add(j.find("child").get("link"))
    new = {}
    for n, T in world.items():
        R = WHEEL_R if n in m.wheels else np.eye(3)
        new[n] = _T(R, np.asarray(m.root_origin, float) if n in base else T[:3, 3])
    sign = {}
    for j in joints:
        c = j.find("child").get("link")
        if j.get("type") == "fixed":
            continue
        ax = j.find("axis")
        a = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()])
        a_w = world[c][:3, :3] @ a
        s = -1.0 if j.get("name") in m.flip else 1.0
        if c in m.wheels:  # wheels: forward roll positive (axis +y in world)
            s = 1.0 if a_w[1] > 0 else -1.0
        sign[j.get("name")] = s
    return _Parsed(root, links, joints, world, new, sign, root_link)


def _mesh_file(m: CadModel, uri: str) -> Path:
    if m.root_dir:  # machine package: any package name, or a path relative to the URDF
        if uri.startswith("package://"):
            from coaria.local_models import resolve_package_uris
            return Path(resolve_package_uris(uri, m.package_dir))
        if uri.startswith("file://"):
            return Path(uri[len("file://"):])
        return (m.source.parent / uri).resolve()
    pre = f"package://{m.ros_package}/"
    if not uri.startswith(pre):
        raise ValueError(f"{m.name}: unexpected mesh uri {uri}")
    return m.package_dir / uri[len(pre):]


def _decimate(mesh, faces: int):
    import fast_simplification
    import trimesh
    n = len(mesh.faces)
    if n <= faces:
        return mesh
    v, f = fast_simplification.simplify(np.asarray(mesh.vertices, np.float32),
                                        np.asarray(mesh.faces, np.int32),
                                        target_reduction=1.0 - faces / n)
    return trimesh.Trimesh(v, f, process=True)


def _painted_parts(m: CadModel, link: str, mesh) -> dict:
    """{None: the rest of the link mesh, k: the bodies of m.paint[k]} (k only for this link)."""
    paints = [(k, p) for k, p in enumerate(m.paint) if p.link == link]
    if not paints:
        return {None: mesh}
    import trimesh
    groups: dict = {}
    hit = {k: 0 for k, _ in paints}
    for c in mesh.split(only_watertight=False):
        key = None
        for k, p in paints:
            if any(np.abs(c.bounds - np.array(b)).max() < 0.01 for b in p.bodies):
                key = k
                hit[k] += 1
                break
        groups.setdefault(key, []).append(c)
    for k, p in paints:
        if hit[k] != len(p.bodies):
            raise ValueError(f"{m.name}: paint {p.label or k} on {link} matched {hit[k]} of "
                             f"{len(p.bodies)} bodies (did the export change?)")
    return {k: trimesh.util.concatenate(v) for k, v in groups.items()}


_NOT_GEOMETRY = (".py", ".pyc", ".yaml", ".yml", ".md", ".txt", ".toml", ".png", ".jpg")


def _source_hash(m: CadModel) -> str:
    h = hashlib.sha256()
    h.update(repr((FORMAT, m)).encode())
    h.update(m.source.read_bytes())
    files = (sorted(f for f in m.package_dir.rglob("*") if f.is_file()  # package: geometry
                    and f.suffix.lower() not in _NOT_GEOMETRY and "__pycache__" not in f.parts)
             if m.root_dir
             else sorted((m.package_dir / "meshes").glob("*")))
    if m.root_dir:
        h.update(str(m.root_dir).encode())
    for f in files:
        st = f.stat()
        h.update(f"{f.name}:{st.st_size}:{int(st.st_mtime)}".encode())
    return h.hexdigest()[:12]


def _primitive_visuals(lk) -> list:
    return [v for v in lk.findall("visual")
            if v.find("geometry") is not None and v.find("geometry/mesh") is None
            and any(g.tag in ("box", "cylinder", "sphere") for g in v.find("geometry"))]


def _primitive_mesh(lk, to_new: np.ndarray):
    """All primitive visuals of a link as one mesh in the normalised link frame (machine
    packages: URDFs drawn with boxes / cylinders / spheres)."""
    import trimesh
    parts = []
    for v in _primitive_visuals(lk):
        for g in v.find("geometry"):
            if g.tag == "box":
                p = trimesh.creation.box(extents=[float(x) for x in g.get("size").split()])
            elif g.tag == "cylinder":
                p = trimesh.creation.cylinder(radius=float(g.get("radius")),
                                              height=float(g.get("length")), sections=32)
            elif g.tag == "sphere":
                p = trimesh.creation.icosphere(subdivisions=2, radius=float(g.get("radius")))
            else:
                continue
            p.apply_transform(to_new @ _origin(v))
            parts.append(p)
    return trimesh.util.concatenate(parts)


def _material_colors(root) -> dict:
    """name -> rgba of the robot-level <material> elements (URDF material references)."""
    return {mt.get("name"): mt.find("color").get("rgba") for mt in root.findall("material")
            if mt.find("color") is not None}


def mesh_dir(m: CadModel) -> Path:
    """Decimated meshes in the normalised link frames (built once, cached)."""
    out = CACHE_DIR / f"{m.name}_{_source_hash(m)}"
    if (out / "done").exists():
        return out
    import trimesh
    P = _parse(m)
    tmp = out.with_name(f".{out.name}.{os.getpid()}.tmp")
    tmp.mkdir(parents=True, exist_ok=True)
    frac, lo, hi = m.visual_faces
    for name, lk in P.links.items():
        to_new = np.linalg.inv(P.new[name]) @ P.world[name]
        for tag in ("visual", "collision"):
            e = lk.find(tag)
            g = e.find("geometry/mesh") if e is not None else None
            if g is None:
                if tag == "visual" and m.root_dir and _primitive_visuals(lk):
                    mesh = _primitive_mesh(lk, to_new)  # machine package: box / cylinder / ...
                    for k, part in _painted_parts(m, name, mesh).items():  # [[model.paint]]
                        part.export(tmp / (f"{name}_visual.stl" if k is None
                                           else f"{name}_visual_paint{k}.stl"))
                continue
            mesh = trimesh.load(_mesh_file(m, g.get("filename")), force="mesh")
            scale = g.get("scale")
            if scale:
                mesh.apply_scale([float(s) for s in scale.split()])
            mesh.apply_transform(to_new @ _origin(e))
            if tag == "visual":
                for k, part in _painted_parts(m, name, mesh).items():
                    part = _decimate(part, int(np.clip(frac * len(part.faces),
                                                       min(lo, len(part.faces)), hi)))
                    part.export(tmp / (f"{name}_visual.stl" if k is None
                                       else f"{name}_visual_paint{k}.stl"))
                continue
            mesh = _decimate(mesh, m.collision_faces)
            mesh.export(tmp / f"{name}_{tag}.stl")
    (tmp / "done").write_text("ok\n")
    try:
        os.replace(tmp, out)
    except OSError:  # another process finished first
        import shutil
        shutil.rmtree(tmp, ignore_errors=True)
    return out


def urdf_text(m: CadModel, collision_override: dict | None = None,
              meshes: Path | None = None) -> str:
    """Normalised URDF (absolute mesh paths into the cache). `collision_override`: link ->
    collision XML replacing that link's collision."""
    P = _parse(m)
    if set(m.colors) - set(P.links):
        raise ValueError(f"{m.name}: colors for unknown links "
                         f"{sorted(set(m.colors) - set(P.links))}")
    meshes = meshes or mesh_dir(m)
    materials = _material_colors(P.root) if m.root_dir else {}
    collision_override = collision_override or {}
    try:
        shown = m.source.relative_to(REPO_ROOT)
    except ValueError:  # machine package outside the repository
        shown = m.source
    xml = [(f'<?xml version="1.0"?>\n<!-- COARIA simulator copy of {shown}'
           f' (frames normalised, meshes decimated; generated by coaria.robots.cad_models) -->'),
           f'<robot name="{m.name}">']
    links = list(P.links.items())
    if m.root_dir:  # package: links in joint order (Genesis pairs geometry with links by
        # declaration order but numbers links by the joint tree; a mismatch swaps meshes)
        order = [n for n in P.links if n not in {j.find("child").get("link") for j in P.joints}]
        order += [j.find("child").get("link") for j in P.joints]
        links = [(n, P.links[n]) for n in order]
    for name, lk in links:
        to_new = np.linalg.inv(P.new[name]) @ P.world[name]
        parts = [f'<link name="{name}">']
        inert = lk.find("inertial")
        if inert is not None:
            Ti = to_new @ _origin(inert)
            mass = inert.find("mass").get("value")
            ii = inert.find("inertia")
            parts.append(f'<inertial>{_origin_xml(Ti)}<mass value="{mass}"/><inertia '
                         + " ".join(f'{k}="{ii.get(k)}"' for k in
                                    ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")) + "/></inertial>")
        vis = lk.find("visual")
        prim = m.root_dir is not None and vis is not None and vis.find("geometry/mesh") is None \
            and bool(_primitive_visuals(lk))
        if vis is not None and (vis.find("geometry/mesh") is not None or prim):
            mat = vis.find("material")
            col = mat.find("color").get("rgba") if mat is not None and mat.find("color") \
                is not None else "0.5 0.5 0.5 1"
            if m.root_dir and mat is not None and mat.find("color") is None:
                col = materials.get(mat.get("name"), col)  # package: material reference
            col = m.colors.get(name, col)
            vis_files = [(f"{name}_visual.stl", f"{name}_color", col)]
            vis_files += [(f"{name}_visual_paint{k}.stl", f"{name}_paint{k}_color", p.rgba)
                          for k, p in enumerate(m.paint) if p.link == name]
            for f, mname, c in vis_files:
                parts.append(f'<visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh '
                             f'filename="{meshes / f}"/></geometry><material name="{mname}">'
                             f'<color rgba="{c}"/></material></visual>')
        if name in collision_override:
            parts.append(collision_override[name])
        elif name in m.wheels:
            r, w = m.wheels[name]
            parts.append(f'<collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><cylinder '
                         f'radius="{r}" length="{w}"/></geometry></collision>')
        elif name not in m.no_collision:
            if lk.find("collision/geometry/mesh") is not None:
                parts.append(f'<collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh '
                             f'filename="{meshes / (name + "_collision.stl")}"/></geometry>'
                             f'</collision>')
            for c in lk.findall("collision"):  # primitives (MJCF export boxes), re-expressed
                prim = [g for g in c.find("geometry") if g.tag in ("box", "cylinder", "sphere")]
                for g in prim:
                    attrs = " ".join(f'{k}="{v}"' for k, v in g.attrib.items())
                    parts.append(f'<collision>{_origin_xml(to_new @ _origin(c))}<geometry>'
                                 f'<{g.tag} {attrs}/></geometry></collision>')
        parts.append("</link>")
        xml.append("".join(parts))
    for j in P.joints:
        n, t = j.get("name"), j.get("type")
        p, c = j.find("parent").get("link"), j.find("child").get("link")
        O = np.linalg.inv(P.new[p]) @ P.new[c]
        parts = [(f'<joint name="{n}" type="{t}">{_origin_xml(O)}<parent link="{p}"/>'
                 f'<child link="{c}"/>')]
        if t != "fixed":
            s = P.sign[n]
            ax = j.find("axis")
            a = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0")
                          .split()])
            a_new = _clean_axis(s * (P.new[c][:3, :3].T @ P.world[c][:3, :3] @ a))
            parts.append(f'<axis xyz="{_fmt(a_new)}"/>')
            lim = j.find("limit")
            if lim is not None:
                attrs = dict(lim.attrib)
                if t != "continuous" and "lower" in attrs:
                    lo, hi = float(attrs["lower"]), float(attrs["upper"])
                    if s < 0:
                        lo, hi = -hi, -lo
                    lo, hi = m.limits.get(n, (lo, hi))
                    if j.find("mimic") is not None:  # followers: the leader's limit applies
                        lo, hi = -np.pi, np.pi
                    attrs["lower"], attrs["upper"] = f"{lo:.9g}", f"{hi:.9g}"
                parts.append("<limit " + " ".join(f'{k}="{v}"' for k, v in attrs.items()) + "/>")
            mim = j.find("mimic")
            if mim is not None:
                lead = mim.get("joint")
                k = float(mim.get("multiplier", "1")) * s * P.sign[lead]
                off = float(mim.get("offset", "0")) * s
                parts.append(f'<mimic joint="{lead}" multiplier="{k:.9g}" offset="{off:.9g}"/>')
            dyn = j.find("dynamics")
            if dyn is not None:
                parts.append("<dynamics " + " ".join(f'{k}="{v}"' for k, v in dyn.attrib.items())
                             + "/>")
        parts.append("</joint>")
        xml.append("".join(parts))
    xml.append("</robot>\n")
    return "\n".join(xml)


def write_urdf(m: CadModel, out_dir: Path, suffix: str = "",
               collision_override: dict | None = None) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    dst = out_dir / f"{m.name}{suffix}.urdf"
    text = urdf_text(m, collision_override)
    if not dst.exists() or dst.read_text() != text:
        tmp = dst.with_name(f".{dst.name}.{os.getpid()}.tmp")  # atomic for parallel jobs
        tmp.write_text(text)
        os.replace(tmp, dst)
    return dst


# ---------------------------------------------------------------------------- kinematics
def mimic_q(kin: URDFKinematics, urdf_text_: str, q: dict) -> dict:
    """Values of the URDF `mimic` joints for joint values q (kinematic display; Genesis applies
    mimic joints itself in dynamic simulation)."""
    out = {}
    for j in ET.fromstring(urdf_text_).findall("joint"):
        mim = j.find("mimic")
        if mim is not None:
            out[j.get("name")] = float(mim.get("multiplier", "1")) * q.get(mim.get("joint"), 0.0) \
                + float(mim.get("offset", "0"))
    return out


class LinkageSolver:
    """Joint values of the display cylinders (`CadModel.linkages`) from the driven joints."""

    def __init__(self, m: CadModel, kin: URDFKinematics, meshes: Path | None = None) -> None:
        self.kin = kin
        self.items = []
        q0: dict = {}
        P = _parse(m) if m.four_bars or any(lk.tip is not None for lk in m.linkages) else None

        def src_point(link: str, p) -> np.ndarray:  # source-URDF link point -> base frame, q0
            p_new = np.linalg.inv(P.new[link]) @ P.world[link] @ np.append(np.asarray(p, float),
                                                                            1.0)
            return (kin.link_transform(link, q0) @ p_new)[:3]

        self.four_bars = []
        for fb in m.four_bars:
            jr, jc = kin.joints[fb.rocker], kin.joints[fb.coupler]
            pin = src_point(jr.child, fb.pin)
            Rf0 = kin.link_transform(jr.parent, q0) @ jr.origin  # rocker joint frame
            Cf0 = kin.link_transform(jc.parent, q0) @ jc.origin  # coupler joint frame
            p_r = np.linalg.solve(Rf0, np.append(pin, 1.0))[:3]  # pin in the rocker frame
            v_c = Cf0[:3, :3].T @ (pin - Cf0[:3, 3])  # coupler pivot -> pin, coupler frame
            self.four_bars.append((fb, p_r, v_c, float(np.linalg.norm(pin - Cf0[:3, 3])),
                                   self._branch(jr, p_r, Rf0, Cf0[:3, 3],
                                                float(np.linalg.norm(pin - Cf0[:3, 3])))))
        for lk in m.linkages:
            jb, jr = kin.joints[lk.barrel], kin.joints[lk.rod]
            Bf0 = kin.link_transform(jb.parent, q0) @ jb.origin  # barrel joint frame
            if jr.type == "prismatic":
                Rf0 = kin.link_transform(jr.parent, q0) @ jr.origin
                d = Rf0[:3, :3] @ (jr.axis / np.linalg.norm(jr.axis))
                if lk.tip is not None:
                    tip = src_point(jr.child, lk.tip)
                    s = np.array([(tip - Rf0[:3, 3]) @ d])
                else:
                    import trimesh
                    v = np.asarray(trimesh.load((meshes or mesh_dir(m))
                                                / f"{jr.child}_visual.stl",
                                                force="mesh").vertices)
                    Tc = kin.link_transform(jr.child, q0)
                    vw = v @ Tc[:3, :3].T + Tc[:3, 3]
                    s = (vw - Rf0[:3, 3]) @ d
                    tip = Rf0[:3, 3] + d * s.max()  # rod end along the stroke
                A = kin.link_transform(lk.attach_link, q0)
                a_local = np.linalg.solve(A, np.append(tip, 1.0))
                self.items.append((lk, Bf0[:3, :3].T @ (tip - Bf0[:3, 3]), a_local,
                                   float(s.max())))
            else:
                Rf0 = kin.link_transform(jr.parent, q0) @ jr.origin
                self.items.append((lk, Bf0[:3, :3].T @ (Rf0[:3, 3] - Bf0[:3, 3]),
                                   Rf0[:3, :3].T @ (Bf0[:3, 3] - Rf0[:3, 3]), None))

    @staticmethod
    def _angle(axis, v0, v1) -> float:
        k = axis / np.linalg.norm(axis)
        a = v0 - k * (v0 @ k)
        b = v1 - k * (v1 @ k)
        return float(np.arctan2(k @ np.cross(a, b), a @ b))

    @staticmethod
    def _rocker_roots(jr, p_r: np.ndarray, Rf: np.ndarray, c: np.ndarray, L: float):
        """Rocker angles phi with |pin(phi) - c| = L (pin(phi): p_r turned by phi about the
        rocker axis, rocker joint frame Rf; c: coupler pivot, base frame). Returns (phi+,
        phi-), the two circle intersections (a cos + b sin = e), or None if out of reach."""
        k = jr.axis / np.linalg.norm(jr.axis)
        cr = np.linalg.solve(Rf, np.append(c, 1.0))[:3]  # coupler pivot in the rocker frame
        u_par = k * (p_r @ k)
        u = p_r - u_par
        w = cr - u_par
        a, b = 2 * (u @ w), 2 * (np.cross(k, u) @ w)
        e = u @ u + w @ w - L * L
        r = float(np.hypot(a, b))
        if r < 1e-12 or abs(e) > r:
            return None
        base, half = float(np.arctan2(b, a)), float(np.arccos(np.clip(e / r, -1.0, 1.0)))
        return base + half, base - half

    @classmethod
    def _branch(cls, jr, p_r, Rf, c, L) -> int:
        """0 or 1: the root (of `_rocker_roots`) that is the zero pose (phi = 0)."""
        roots = cls._rocker_roots(jr, p_r, Rf, c, L)
        if roots is None:
            raise ValueError(f"four-bar {jr.name}: the zero pose does not close")
        d = [abs((x + np.pi) % (2 * np.pi) - np.pi) for x in roots]
        return int(np.argmin(d))

    def __call__(self, q: dict) -> dict:
        out = {}
        kin = self.kin
        for fb, p_r, v_c, L, branch in self.four_bars:
            jr, jc = kin.joints[fb.rocker], kin.joints[fb.coupler]
            Rf = kin.link_transform(jr.parent, q) @ jr.origin
            Cf = kin.link_transform(jc.parent, q) @ jc.origin
            roots = self._rocker_roots(jr, p_r, Rf, Cf[:3, 3], L)
            if roots is None:  # out of reach (outside the joint range): hold the zero pose
                phi = 0.0
            else:
                phi = float((roots[branch] + np.pi) % (2 * np.pi) - np.pi)
            out[fb.rocker] = phi
            Rr = Rf.copy()
            Rr[:3, :3] = Rf[:3, :3] @ axis_angle(jr.axis, phi)
            pin = (Rr @ np.append(p_r, 1.0))[:3]
            out[fb.coupler] = self._angle(jc.axis, v_c, Cf[:3, :3].T @ (pin - Cf[:3, 3]))
        if out:
            q = {**q, **out}  # cylinders attached to a rocker see its solved angle
        for lk, vb0, extra, stroke0 in self.items:
            jb, jr = kin.joints[lk.barrel], kin.joints[lk.rod]
            Bf = kin.link_transform(jb.parent, q) @ jb.origin
            if jr.type == "prismatic":
                tip = (kin.link_transform(lk.attach_link, q) @ extra)[:3]
                v = Bf[:3, :3].T @ (tip - Bf[:3, 3])
                out[lk.barrel] = self._angle(jb.axis, vb0, v)
                out[lk.rod] = float(np.linalg.norm(v) - np.linalg.norm(vb0))
            else:
                Rf = kin.link_transform(jr.parent, q) @ jr.origin
                out[lk.barrel] = self._angle(jb.axis, vb0, Bf[:3, :3].T @ (Rf[:3, 3] - Bf[:3, 3]))
                # the rod frame turns with its parent and the barrel: its own joint angle
                q1 = {**q, lk.barrel: out[lk.barrel]}
                Bf1 = kin.link_transform(jb.parent, q1) @ jb.origin
                out[lk.rod] = self._angle(jr.axis, extra, Rf[:3, :3].T @ (Bf1[:3, 3] - Rf[:3, 3]))
        return out


def display_q(m: CadModel, kin: URDFKinematics, text: str, q: dict,
              solver: LinkageSolver | None = None) -> dict:
    """q completed with mimic and display-linkage joints."""
    out = dict(q)
    out.update(mimic_q(kin, text, out))
    if solver is not None:
        out.update(solver(out))
    return out


def merged_mesh(m: CadModel, q: dict | None = None, text: str | None = None):
    """All visual meshes at joint values q, in the base frame, with vertex colours (trimesh)."""
    import trimesh
    text = text or urdf_text(m)
    kin = URDFKinematics(text)
    meshes = mesh_dir(m)
    solver = LinkageSolver(m, kin, meshes) if m.linkages else None
    qq = display_q(m, kin, text, q or {}, solver)
    parts = []
    root = ET.fromstring(text)
    for lk in root.findall("link"):
        for vis in lk.findall("visual"):
            mesh = trimesh.load(vis.find("geometry/mesh").get("filename"), force="mesh")
            rgba = [float(v) for v in vis.find("material/color").get("rgba").split()]
            mesh.apply_transform(kin.link_transform(lk.get("name"), qq))
            mesh.visual.vertex_colors = np.tile((np.array(rgba) * 255).astype(np.uint8),
                                                (len(mesh.vertices), 1))
            parts.append(mesh)
    return trimesh.util.concatenate(parts)


# cad_wl joint names (articulation, boom, bucket, wheels rear left / right, front left / right;
# WheelLoaderSpec order), here so that the geometry reader needs neither trimesh nor the mesh cache
CAD_WL_JOINTS = {"steer": "articulation_joint", "boom": "boom_joint", "bucket": "bucket_joint",
                 "wheels": ("wheel_rear_left_joint", "wheel_rear_right_joint",
                            "wheel_front_left_joint", "wheel_front_right_joint")}


# ---------------------------------------------------------------------------- registry
def _models() -> dict[str, CadModel]:
    wl = CadModel(
        "cad_wl", "wheel_loader_description", "urdf/wheel_loader.urdf", "wheel_loader_description",
        "wheel_loader", root_origin=(-1.65, 0.0, 0.8),
        # the export limits the bucket to -50 deg (dump) relative to the boom, which cannot dump
        # with the boom raised; widened to the generic loaders' -100 deg (linkage display follows
        # the linear mimic factors of the export)
        limits={"bucket_joint": (-1.745, 0.698)},
        wheels={f"wheel_{a}_{s}": (0.8, 0.62) for a in ("rear", "front")
                for s in ("left", "right")},
        no_collision=("lift_cylinder_barrel_left", "lift_cylinder_barrel_right",
                      "lift_cylinder_rod_left", "lift_cylinder_rod_right", "bellcrank",
                      "tilt_link", "tilt_cylinder_barrel", "tilt_cylinder_rod"),
        # cab frame, roof, beacon base in the front-frame yellow; glass
        paint=(Paint("base_link_2", "0.9608 0.702 0.0039 1",
                     (((0.27, -0.7, 0.6), (1.62, 0.7, 2.45)),
                      ((0.2, -0.76, 2.45), (1.7, 0.76, 2.53)),
                      ((0.75, -0.35, 2.53), (1.35, 0.35, 2.62))), "cab"),
               Paint("base_link_2", GLASS, (((0.3, -0.67, 0.63), (1.59, 0.67, 2.42)),),
                     "glass")),
        note="wheel loader written for COARIA (assets/models, CAD export)")
    bh = CadModel(
        "cad_backhoe", "backhoe_description", "urdf/backhoe.urdf", "backhoe_description",
        "excavator", flip=("bucket_joint",),  # bucket curl positive (site_scripts convention)
        no_collision=("boom_cyl_barrel_link", "boom_cyl_rod_link", "arm_cyl_barrel_link",
                      "arm_cyl_rod_link", "bucket_cyl_barrel_link", "bucket_cyl_rod_link",
                      "cab_glass_link"),
        linkages=(Linkage("boom_cyl_base_joint", "boom_cyl_tip_joint"),
                  Linkage("arm_cyl_base_joint", "arm_cyl_tip_joint"),
                  Linkage("bucket_cyl_base_joint", "bucket_cyl_tip_joint")),
        # cab frame in the boom yellow (the glass is its own link in the export)
        paint=(Paint("swing_trim_link", "0.949 0.7176 0.0196 1",
                     (((-0.08, 0.07, 0.78), (0.79, 0.74, 2.16)),), "cab"),),
        note="backhoe (hydraulic excavator) written for COARIA")
    # 20 t class backhoe, made for this project and exported from CAD as MJCF (mjcf/excavator.xml),
    # converted to the URDF by coaria.robots.mjcf_urdf (scripts/mjcf_to_urdf.py; name mapping
    # there). The MJCF closes the cylinder and bucket linkages with `equality connect`; here
    # they are display links:
    # the cylinder rods slide to the connect anchors (`tip`, rod link frame) and the side links /
    # H-link form a four-bar (`FourBar`, pin = the side_links -> H-link anchor). The bucket
    # cylinder rod is pinned to the side links, so the four-bar is solved first.
    bh20 = CadModel(
        "cad_backhoe20", "backhoe20_description", "urdf/backhoe20.urdf", "backhoe20_description",
        "excavator",
        # same frames as cad_backhoe: boom + raises, arm + swings the arm out, the export's
        # bucket + opens the bucket -> flipped (bucket curl +)
        flip=("bucket_joint",),
        no_collision=("boom_cyl_l_barrel_link", "boom_cyl_l_rod_link", "boom_cyl_r_barrel_link",
                      "boom_cyl_r_rod_link", "arm_cyl_barrel_link", "arm_cyl_rod_link",
                      "bucket_cyl_barrel_link", "bucket_cyl_rod_link", "side_link", "h_link"),
        linkages=(Linkage("boom_cyl_l_base_joint", "boom_cyl_l_stroke_joint", "boom_link",
                          tip=(0.0, 2.9464035575301752e-6, 2.1919986016399093)),
                  Linkage("boom_cyl_r_base_joint", "boom_cyl_r_stroke_joint", "boom_link",
                          tip=(0.0, 2.9464035575301752e-6, 2.1919986016399093)),
                  Linkage("arm_cyl_base_joint", "arm_cyl_stroke_joint", "arm_link",
                          tip=(1.2799918631571928e-5, 0.0, 2.8497192843920884)),
                  Linkage("bucket_cyl_base_joint", "bucket_cyl_stroke_joint", "side_link",
                          tip=(0.0, 1.214388713651715e-5, 2.807448302258214))),
        four_bars=(FourBar("side_link_joint", "h_link_joint", (0.01, -0.4998999999999996, 0.0)),),
        # Paint scheme (a fictional machine: a generic yellow-and-charcoal scheme, no
        # manufacturer's livery or marks). The export paints everything but the undercarriage
        # yellow; here only the boom, arm, engine hood and right-hand tool box / tank cover stay
        # yellow. Charcoal (as cad_backhoe's barrels and cab trim): cab shell (so that the glass
        # reads as tinted windows), sun visor, handrails, step, engine-hood grille, pre-cleaner,
        # cylinder barrels. Dark steel grey: bucket, side links, H-link, revolving frame deck,
        # boom foot brackets, car body and track frames. Counterweight mid grey, exhaust stack
        # and boom hoses black, revolving-frame pins bare steel, roof work lights pale. The
        # bucket is one colour (teeth and pin bosses included): site_machines derives the tool
        # geometry from bucket_link_visual.stl, which must keep the whole bucket.
        # Bodies: connected components of the export's meshes.
        colors={**{n: BH_CHARCOAL for n in ("boom_cyl_l_barrel_link", "boom_cyl_r_barrel_link",
                                            "arm_cyl_barrel_link", "bucket_cyl_barrel_link")},
                **{n: BH_STEEL for n in ("bucket_link", "side_link", "h_link")}},
        paint=(Paint("swing_link", GLASS,  # window panes (separate thin bodies): front upper /
                     # lower, rear, left front / rear, right side
                     (((1.775, 0.51, 1.0), (1.785, 1.295, 1.78)),
                      ((1.775, 0.51, 0.35), (1.785, 1.295, 0.94)),
                      ((0.125, 0.51, 1.1), (0.135, 1.295, 1.78)),
                      ((0.76, 1.33, 0.35), (1.74, 1.34, 1.78)),
                      ((0.16, 1.33, 0.9), (0.7, 1.34, 1.78)),
                      ((0.16, 0.465, 0.9), (1.74, 0.475, 1.78))), "glass"),
               Paint("swing_link", BH_CHARCOAL,
                     (((0.1, 0.45, 0.2), (1.8, 1.355, 1.94)),  # cab shell
                      ((1.8, 0.5, 1.79), (1.95, 1.305, 1.82)),  # sun visor
                      ((1.65, 1.355, 0.25), (1.73, 1.385, 0.28)),  # cab step / handle
                      ((-1.9, 0.98, 1.2), (-0.3, 1.02, 1.62)),  # handrail, left rear
                      ((0.1, -1.02, 1.2), (1.8, -0.98, 1.62)),  # handrail, right front
                      ((-1.8, -0.8, 1.2), (-0.4, 0.8, 1.23)),  # engine hood grille
                      ((-0.85, -1.1, 1.2), (-0.55, -0.8, 1.6))), "cab+trim"),  # pre-cleaner
               Paint("swing_link", BH_BLACK,
                     (((-1.16, -1.01, 1.2), (-1.04, -0.89, 1.8)),), "exhaust"),
               Paint("swing_link", BH_STEEL,
                     (((-2.05, -1.355, 0.0), (1.9, 1.355, 0.2)),  # revolving frame deck
                      ((0.5, 0.15, 0.2), (1.3, 0.25, 1.1)),  # boom foot brackets
                      ((0.5, -0.55, 0.2), (1.3, -0.45, 1.1))), "frame"),
               Paint("swing_link", BH_COUNTERWEIGHT,
                     (((-2.75, -1.355, 0.0), (-2.05, 1.355, 1.1)),), "counterweight"),
               Paint("swing_link", BH_PIN,
                     (((0.83, -0.6, 0.73), (0.97, 0.3, 0.87)),
                      ((1.44, -0.65, 0.14), (1.56, 0.35, 0.26))), "pins"),
               Paint("swing_link", BH_LAMP,
                     (((1.55, 0.6, 1.94), (1.67, 0.75, 2.04)),
                      ((1.55, 1.055, 1.94), (1.67, 1.205, 2.04))), "work lights"),
               Paint("boom_link", BH_BLACK,
                     (((0.184, -0.26, 0.627), (4.459, -0.22, 3.085)),
                      ((0.184, -0.21, 0.627), (4.459, -0.17, 3.085)),
                      ((0.184, 0.17, 0.627), (4.459, 0.21, 3.085)),
                      ((0.184, 0.22, 0.627), (4.459, 0.26, 3.085))), "hoses"),
               Paint("base_link_2", BH_STEEL,
                     (((-1.7, 0.83, 0.15), (1.7, 1.37, 0.75)),  # track frames
                      ((-1.7, -1.37, 0.15), (1.7, -0.83, 0.75)),
                      ((-1.3, -0.8, 0.5), (1.3, 0.8, 1.0)),  # car body
                      ((-0.8, -0.8, 1.0), (0.8, 0.8, 1.1))), "frame")),
        note="20 t class backhoe (hydraulic excavator), MJCF CAD export converted to URDF")
    dz = CadModel(
        "cad_dozer", "bulldozer_description", "urdf/robot.urdf", "robot_description", "dozer",
        flip=("blade_lift_joint",),  # positive lowers the blade (site_scripts convention)
        no_collision=("lift_cylinder_left", "lift_cylinder_right", "lift_rod_left",
                      "lift_rod_right"),
        linkages=(Linkage("lift_cylinder_left_joint", "lift_rod_left_joint", "blade_arm"),
                  Linkage("lift_cylinder_right_joint", "lift_rod_right_joint", "blade_arm")),
        # cab frame, roof and roof unit in the blade yellow; glass
        paint=(Paint("base_link_2", "0.949 0.7059 0.0392 1",
                     (((-0.85, -0.6, 1.08), (0.45, 0.6, 2.7)),
                      ((-0.93, -0.67, 2.7), (0.53, 0.67, 2.79)),
                      ((-0.7, -0.45, 2.79), (0.0, 0.45, 2.9))), "cab"),
               Paint("base_link_2", GLASS, (((-0.815, -0.57, 1.55), (0.415, 0.57, 2.7)),),
                     "glass")),
        note="bulldozer written for COARIA (URDF robot name 'robot')")
    dt = CadModel(
        "cad_truck", "dump_truck_description", "urdf/dump_truck.urdf", "dump_truck_description",
        "dump_truck", root_origin=(0.8, 0.0, 0.0),  # on the ground under the bed centre
        flip=("bed_joint",),  # negative tips the bed up (site_scripts convention)
        wheels={n: (0.525, 0.29 if "front" in n else 0.58) for n in
                ("wheel_front_left", "wheel_front_right", "wheel_rear1_left", "wheel_rear1_right",
                 "wheel_rear2_left", "wheel_rear2_right")},
        no_collision=("hoist_cylinder", "hoist_rod"),
        linkages=(Linkage("hoist_pivot_joint", "hoist_tip_joint"),),
        # cab shell and sun visor in the bed green; windscreen, side and rear windows
        paint=(Paint("base_link_2", "0.1843 0.4902 0.2275 1",
                     (((2.9, -1.2, 0.85), (5.02, 1.2, 2.95)),
                      ((4.67, -1.12, 2.895), (4.86, 1.12, 2.92))), "cab"),
               Paint("base_link_2", GLASS,
                     (((4.703, -1.05, 2.057), (4.966, 1.05, 2.83)),
                      ((3.68, 1.196, 1.95), (4.58, 1.206, 2.7)),
                      ((3.68, -1.206, 1.95), (4.58, -1.196, 2.7)),
                      ((2.894, -0.6, 2.1), (2.904, 0.6, 2.65))), "glass")),
        note="dump truck written for COARIA")
    bc = CadModel(
        "cad_conveyor", "belt_conveyor_description", "urdf/belt_conveyor.urdf",
        "belt_conveyor_description", "plant",
        note="belt conveyor with feed hopper (static)")
    return {m.name: m for m in (wl, bh, bh20, dz, dt, bc)}


CAD_MODELS: dict[str, CadModel] = _models()


def cad_model(name: str) -> CadModel:
    if name not in CAD_MODELS:  # a machine package (coaria.machines.package)
        from coaria.robots.packaged import package_cad_model
        m = package_cad_model(name)
        if m is None:
            raise KeyError(f"unknown model {name!r} (built in: {sorted(CAD_MODELS)}; machine "
                           "packages: $COARIA_MACHINE_PATH)")
        return m
    m = CAD_MODELS[name]
    if not m.available():
        raise FileNotFoundError(f"{name}: {m.source} not found (local asset, see assets/README.md)")
    return m


__all__ = ["CAD_MODELS", "CAD_WL_JOINTS", "GLASS", "CadModel", "FourBar", "Linkage",
           "LinkageSolver",
           "Paint", "cad_model", "display_q", "merged_mesh", "mesh_dir", "mimic_q", "urdf_text",
           "write_urdf"]
