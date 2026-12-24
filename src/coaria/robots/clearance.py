"""Machine-vs-truck clearance geometry (pure NumPy, no simulator imports;
docs/contacts.md).

Three users share the machine's own collision model (its CAD URDF, not ground truth):

- `ExcavatorDigPolicy` (planner clearance): oriented boxes fitted to the work links
  (`link_clash_boxes`) against the truck of the site plan (park pose + `DumpTruckSpec`, given at
  construction like the dump point), inflated by a margin that covers the park tolerance;
- `ClashMonitor` (report only, both dynamics): per physics tick the posed link boxes against
  every truck's part boxes as a conservative first stage; where boxes overlap, the surface
  samples of the link's collision geometry are tested against the (un-inflated) part boxes, and
  that sample depth is what is reported as contact (contact ticks, max depth, first / last time);
- the physical crawler URDF (`site_physical.work_link_collisions`): the CAD collision meshes of
  the work links (Genesis takes the convex hull of each) as `<collision>`, masked with
  `TOOL_CONTACT_BIT` so they meet the trucks and other machines but not the ground, the support
  plates or the grains.

Collision geometry of a link (`link_geometry`): its `<collision>` elements, or its `<visual>`
ones when the collision geometry covers less than `COVER_MIN` of the visual bounding-box volume
(a decimated collision mesh that lost most of the link: cad_backhoe boom_link keeps only its
upper end).

Link boxes (`link_clash_boxes`): per link, a few oriented boxes fitted to that geometry
(principal axes of the surface samples; a long link is cut into up to `max_boxes` slices along
its main axis, each slice its own extent); they are larger than the geometry (up to a few dm at
the corners of a bucket). Truck part boxes (`truck_part_boxes`): frame (ground clearance to the
floor, the bed floor is its top), tailgate, front guard, two side boards (with rails), cab, and
with `floor` the bed floor plate of the physical truck (`dump_truck.bed_collision_boxes`; the
monitor uses it, the planner does not), in the truck frame (origin on the ground under the bed
centre, x to the cab). The walls are the same boxes as the physical truck's hollow bed
(`dump_truck.truck_collision_boxes`, since 2026-12-16; before it the physics bed was one solid
box floor to rim and the monitor added a "bed_solid" part for it).

Penetration depth (`obb_depth`): separating-axis test of two oriented boxes over the 15 axes;
the depth is the smallest overlap over the axes, i.e. how far one box must move to separate
(> 0: penetrating; <= 0: separated, its magnitude a lower bound of the gap). It is a true
distance inside, not the depth below a box top.
"""
from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# Genesis contact bit of the work-link colliders of a physical machine. A pair of geoms collides
# when (contype_a & conaffinity_b) | (contype_b & conaffinity_a) != 0 (Genesis 1.5.0
# collider.py); the work links get contype = conaffinity = this bit, the trucks and the other
# machines add it to their conaffinity. The ground plane, the quarry heightfield, the support
# plates / boxes (default 0xFFFF, Terrain 1) and the grains (0xFFFF | PROXY_MASK) do not carry
# it. PROXY_MASK (genesis_tool_proxy) is 1 << 16.
TOOL_CONTACT_BIT = 1 << 17
# work links per machine (CAD link names) that get colliders / are monitored
WORK_LINKS = {"cad_backhoe": ("bucket_link", "arm_link", "boom_link"),
              "cad_backhoe20": ("bucket_link", "arm_link", "boom_link"),
              "cad_dozer": ("blade",)}


def work_links(name: str, default: tuple[str, ...] = ()) -> tuple[str, ...]:
    """`WORK_LINKS` of a built-in machine, [tool] work_links of a machine package,
    else `default`."""
    if name in WORK_LINKS:
        return WORK_LINKS[name]
    from coaria.robots.packaged import package_work_links
    return package_work_links(name) or default


# ---------------------------------------------------------------------------- boxes
@dataclass(frozen=True, eq=False)
class Boxes:
    """Oriented boxes: centres (K, 3), rotations (K, 3, 3) (columns = box axes), half extents
    (K, 3), one label per box."""
    c: np.ndarray
    R: np.ndarray
    h: np.ndarray
    labels: tuple[str, ...] = ()

    def __len__(self) -> int:
        return len(self.c)

    def transformed(self, T: np.ndarray) -> Boxes:
        T = np.asarray(T, float)
        return Boxes(self.c @ T[:3, :3].T + T[:3, 3], T[:3, :3] @ self.R, self.h, self.labels)

    def inflated(self, m) -> Boxes:
        """Half extents + m (scalar or (3,) per box axis)."""
        return Boxes(self.c, self.R, self.h + np.asarray(m, float), self.labels)

    def corners(self) -> np.ndarray:
        """(K, 8, 3) corners."""
        s = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
        return self.c[:, None] + np.einsum("kij,knj->kni", self.R, s[None] * self.h[:, None])


def boxes_from(items) -> Boxes:
    """Axis-aligned boxes from [(label, centre (3,), size (3,))]."""
    items = list(items)
    if not items:
        return Boxes(np.zeros((0, 3)), np.zeros((0, 3, 3)), np.zeros((0, 3)))
    return Boxes(np.array([c for _, c, _ in items], float),
                 np.repeat(np.eye(3)[None], len(items), axis=0),
                 0.5 * np.array([s for _, _, s in items], float),
                 tuple(n for n, _, _ in items))


def obb_depth_pairs(ca, Ra, ha, cb, Rb, hb) -> np.ndarray:
    """(P,) penetration depth of P box pairs (centres (P, 3), rotations (P, 3, 3), half
    extents (P, 3) of each side): separating-axis test over the 15 axes, the smallest overlap
    (> 0 penetrating, <= 0 separated)."""
    P = len(ca)
    if P == 0:
        return np.zeros(0)
    ax_a, ax_b = np.swapaxes(Ra, -1, -2), np.swapaxes(Rb, -1, -2)  # rows = box axes
    cr = np.cross(ax_a[:, :, None, :], ax_b[:, None, :, :]).reshape(P, 9, 3)
    n = np.linalg.norm(cr, axis=-1, keepdims=True)
    cr = np.where(n > 1e-6, cr / np.maximum(n, 1e-12), 0.0)
    L = np.concatenate([ax_a, ax_b, cr], axis=1)  # (P, 15, 3)
    dist = np.abs((L @ (cb - ca)[:, :, None])[..., 0])
    # projection radius of a box on axis l: sum_i h_i |l . axis_i| (axis_i = column i of R)
    ra = (np.abs(L @ Ra) * ha[:, None]).sum(-1)
    rb = (np.abs(L @ Rb) * hb[:, None]).sum(-1)
    ov = np.where(np.concatenate([np.ones((P, 6), bool), n[..., 0] > 1e-6], axis=1),
                  ra + rb - dist, np.inf)
    return ov.min(axis=1)


def obb_depth(A: Boxes, B: Boxes, cull: bool = True) -> np.ndarray:
    """(len(A), len(B)) penetration depth of every box pair (separating-axis test, see the
    module doc): > 0 overlap distance, <= 0 separated. cull: pairs whose bounding spheres do
    not meet get the (negative) sphere gap instead of the exact separation."""
    out = np.zeros((len(A), len(B)))
    if len(A) == 0 or len(B) == 0:
        return out
    gap = (np.linalg.norm(A.c[:, None] - B.c[None], axis=-1)
           - np.linalg.norm(A.h, axis=1)[:, None] - np.linalg.norm(B.h, axis=1)[None])
    if cull:
        out[:] = np.minimum(-gap, 0.0)
        i, k = np.nonzero(gap <= 0.0)
    else:
        i, k = np.indices(out.shape).reshape(2, -1)
    out[i, k] = obb_depth_pairs(A.c[i], A.R[i], A.h[i], B.c[k], B.R[k], B.h[k])
    return out


# ---------------------------------------------------------------------------- truck
def truck_part_boxes(spec, clearance: float = 0.55, floor: bool = False) -> Boxes:
    """Truck parts in the truck frame (`DumpTruckSpec`): frame (ground `clearance` to the
    floor; its top is the bed floor), tailgate, front_guard, side_left / side_right (side boards
    with rails, out to `outer_half_width`), cab. The walls are the boxes of the physical truck's
    hollow bed (`dump_truck.bed_collision_boxes`). floor: also "floor", the bed floor plate of
    the physical truck (`truck_urdf`), so that the parts are its collision boxes (on the fixed
    bed the frame top is already the floor level; on the tipping bed the plate is the floor)."""
    from coaria.robots.dump_truck import bed_collision_boxes
    (x0, _), _, fz = spec.bed_box
    w, ow = spec.wall, spec.outer_half_width
    xa = min(x0 - w, min(spec.axles_x) - spec.wheel_radius)
    xb = spec.cab_x[1]
    bed = {n: (c, sz) for n, c, sz in bed_collision_boxes(spec)}
    return boxes_from([
        ("frame", ((xa + xb) / 2, 0.0, (clearance + fz) / 2), (xb - xa, 2 * ow - 0.3, fz - clearance)),
        *[(n, *bed[n]) for n in ("tailgate", "front_guard", "side_left", "side_right")],
        ("cab", ((spec.cab_x[0] + spec.cab_x[1]) / 2, 0.0, (spec.cab_z[0] + spec.cab_z[1]) / 2),
         (spec.cab_x[1] - spec.cab_x[0], spec.cab_width, spec.cab_z[1] - spec.cab_z[0]))]
        + ([("floor", *bed["floor"])] if floor else []))


def truck_guard_box(spec) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """(centre, size) in the truck frame of the front guard above the rim (the part of the front
    guard that sticks up over the side boards)."""
    x1 = spec.bed_x[1]
    w = spec.wall
    rim, gt = spec.rim_z, spec.floor_z + spec.guard_height
    return (x1 + w / 2, 0.0, (rim + gt) / 2), (w, 2 * spec.outer_half_width, gt - rim)


def truck_wall_boxes(spec) -> list[tuple[tuple[float, float, float], tuple[float, float, float]]]:
    """(centre, size) of the four bed walls above the floor in the truck frame (tailgate, front
    guard, side boards with rails), as static colliders (run_truck_loading)."""
    b = truck_part_boxes(spec)
    return [(tuple(b.c[k]), tuple(2 * b.h[k])) for k, n in enumerate(b.labels)
            if n in ("tailgate", "front_guard", "side_left", "side_right")]


# ---------------------------------------------------------------------------- links
def _origin_T(el) -> np.ndarray:
    from coaria.robots.kinematics import rpy_matrix
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
        T[:3, :3] = rpy_matrix(*[float(v) for v in o.get("rpy", "0 0 0").split()])
    return T


# a link's collision geometry is replaced by its visual geometry when its bounding box has less
# than this share of the visual bounding-box volume (`link_geometry`)
COVER_MIN = 0.5


def _urdf_text_base(urdf: str | Path, mesh_dir: Path | None) -> tuple[str, Path]:
    is_text = str(urdf).lstrip().startswith("<")
    text = str(urdf) if is_text else Path(urdf).read_text()
    base = Path(mesh_dir) if mesh_dir is not None else (
        Path.cwd() if is_text else Path(urdf).resolve().parent)
    return text, base


def _mesh_triangles(geo, base: Path) -> np.ndarray:
    from coaria.rendering.lidar_objects import _read_mesh_triangles
    p = Path(geo.get("filename", "").removeprefix("file://"))
    p = p if p.is_absolute() else base / p
    return _read_mesh_triangles(p) * np.array([float(v) for v in geo.get("scale", "1 1 1").split()])


def _geometry_bounds(items, base: Path) -> tuple[np.ndarray, np.ndarray] | None:
    """Link-frame bounding box (lo, hi) of [(origin T, geometry element)]."""
    pts = []
    for Tc, geo in items:
        if geo.tag == "mesh":
            v = _mesh_triangles(geo, base).reshape(-1, 3)
        else:
            v = _primitive_points(geo)
            if v is None:
                continue
        pts.append(v @ Tc[:3, :3].T + Tc[:3, 3])
    if not pts:
        return None
    P = np.concatenate(pts)
    return P.min(axis=0), P.max(axis=0)


def _primitive_points(geo) -> np.ndarray | None:
    """Box corners, edge and face centres of a box / cylinder / sphere element (None: other)."""
    if geo.tag == "box":
        h = 0.5 * np.array([float(v) for v in geo.get("size").split()])
    elif geo.tag == "cylinder":
        r, ln = float(geo.get("radius")), float(geo.get("length"))
        h = np.array([r, r, ln / 2])
    elif geo.tag == "sphere":
        h = np.full(3, float(geo.get("radius")))
    else:
        return None
    g3 = np.array([[x, y, z] for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1)], float)
    return g3 * h


def _grid(a: float, b: float, spacing: float) -> np.ndarray:
    return np.linspace(a, b, max(2, math.ceil((b - a) / spacing) + 1))


def _primitive_surface(geo, spacing: float) -> np.ndarray | None:
    """Surface samples about every `spacing` m of a box / cylinder (axis z) / sphere element
    (None: other)."""
    if geo.tag == "box":
        h = 0.5 * np.array([float(v) for v in geo.get("size").split()])
        out = []
        for a in range(3):
            b, c = (i for i in range(3) if i != a)
            U, V = np.meshgrid(_grid(-h[b], h[b], spacing), _grid(-h[c], h[c], spacing),
                               indexing="ij")
            for sgn in (-1.0, 1.0):
                P = np.zeros((U.size, 3))
                P[:, a], P[:, b], P[:, c] = sgn * h[a], U.ravel(), V.ravel()
                out.append(P)
        return np.concatenate(out)
    if geo.tag == "cylinder":
        r, ln = float(geo.get("radius")), float(geo.get("length"))
        out = []
        for z in _grid(-ln / 2, ln / 2, spacing):  # side rings
            a = np.linspace(0.0, 2 * math.pi, max(8, math.ceil(2 * math.pi * r / spacing)),
                            endpoint=False)
            out.append(np.stack([r * np.cos(a), r * np.sin(a), np.full_like(a, z)], axis=1))
        for rr in _grid(0.0, r, spacing)[:-1]:  # caps (the outer ring is a side ring)
            a = np.linspace(0.0, 2 * math.pi, max(1, math.ceil(2 * math.pi * rr / spacing)),
                            endpoint=False)
            for z in (-ln / 2, ln / 2):
                out.append(np.stack([rr * np.cos(a), rr * np.sin(a), np.full_like(a, z)], axis=1))
        return np.concatenate(out)
    if geo.tag == "sphere":
        r = float(geo.get("radius"))
        n = max(12, math.ceil(4 * math.pi * r * r / spacing ** 2))
        k = np.arange(n) + 0.5
        z = 1.0 - 2.0 * k / n
        a = math.pi * (1.0 + math.sqrt(5.0)) * k
        rho = np.sqrt(1.0 - z * z)
        return r * np.stack([rho * np.cos(a), rho * np.sin(a), z], axis=1)
    return None


def link_geometry(urdf: str | Path, link: str, mesh_dir: Path | None = None
                  ) -> tuple[str, list[tuple[np.ndarray, ET.Element]]]:
    """("collision" | "visual", [(origin T in the link frame, geometry element)]) of `link`:
    its `<collision>` geometry, or its `<visual>` geometry when the collision bounding box has
    less than `COVER_MIN` of the visual bounding-box volume (a decimated collision mesh that lost
    most of the link; cad_backhoe boom_link: x 1.24..2.0 m of the visual -0.12..2.21 m) or the
    link has no collision geometry."""
    text, base = _urdf_text_base(urdf, mesh_dir)
    kinds: dict[str, list] = {"collision": [], "visual": []}
    for lk in ET.fromstring(text).findall("link"):
        if lk.get("name") != link:
            continue
        for kind, items in kinds.items():
            for el in lk.findall(kind):
                g = el.find("geometry")
                if g is not None and len(g):
                    items.append((_origin_T(el), g[0]))
    col, vis = kinds["collision"], kinds["visual"]
    if not vis:
        return "collision", col
    bv = _geometry_bounds(vis, base)
    bc = _geometry_bounds(col, base) if col else None
    if bv is None:
        return "collision", col
    vol_v = float(np.prod(np.maximum(bv[1] - bv[0], 1e-3)))
    vol_c = 0.0 if bc is None else float(np.prod(np.maximum(bc[1] - bc[0], 1e-3)))
    return ("collision", col) if vol_c >= COVER_MIN * vol_v else ("visual", vis)


def voxel_points(P: np.ndarray, voxel: float) -> np.ndarray:
    """One point (the first) per `voxel`-sized cell of `P` (N, 3), in their original order."""
    if len(P) == 0:
        return P
    key = np.floor(np.asarray(P, float) / voxel).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    return P[np.sort(idx)]


def link_collision_points(urdf: str | Path, link: str, spacing: float = 0.04,
                          mesh_dir: Path | None = None, voxel: float | None = None,
                          dense: bool = False) -> np.ndarray:
    """Surface samples (N, 3) of the collision geometry of `link` (`link_geometry`: the visual
    geometry where the collision mesh lost most of the link) in the link frame (meshes sampled
    every `spacing` m, primitive boxes / cylinders / spheres by their box corners, edge and face
    centres, or with `dense` on their surface every `spacing` m: a wheel cylinder). voxel:
    thinned to one sample per cell of that size (`voxel_points`; the triangle samples repeat the
    shared vertices, a dense CAD mesh gives tens of thousands)."""
    from coaria.rendering.lidar_objects import surface_samples
    _, base = _urdf_text_base(urdf, mesh_dir)
    pts = []
    for Tc, geo in link_geometry(urdf, link, mesh_dir)[1]:
        if geo.tag == "mesh":
            v = surface_samples(_mesh_triangles(geo, base), spacing)
        else:
            v = _primitive_surface(geo, spacing) if dense else _primitive_points(geo)
            if v is None:
                continue
        pts.append(v @ Tc[:3, :3].T + Tc[:3, 3])
    P = np.concatenate(pts) if pts else np.zeros((0, 3))
    return P if voxel is None else voxel_points(P, voxel)


def fit_boxes(points: np.ndarray, max_boxes: int = 3, aspect: float = 1.6) -> list[
        tuple[np.ndarray, np.ndarray]]:
    """[(T 4x4 box frame, half extents (3,))] covering `points`: principal axes of the points,
    cut into n = ceil(length / (aspect x second extent)) <= max_boxes slices along the main
    axis, each slice the extent of its points."""
    p = np.asarray(points, float).reshape(-1, 3)
    if len(p) == 0:
        return []
    mu = p.mean(axis=0)
    _, _, Vt = np.linalg.svd(p - mu, full_matrices=False)
    R = Vt.T
    if np.linalg.det(R) < 0:
        R[:, 2] *= -1
    u = (p - mu) @ R
    lo, hi = u.min(axis=0), u.max(axis=0)
    e = hi - lo
    n = int(np.clip(math.ceil(e[0] / max(aspect * e[1], 1e-6) - 1e-9), 1, max_boxes))
    edges = np.linspace(lo[0], hi[0], n + 1)
    out = []
    for k in range(n):
        m = (u[:, 0] >= edges[k] - 1e-9) & (u[:, 0] <= edges[k + 1] + 1e-9)
        if not m.any():
            continue
        a, b = u[m].min(axis=0), u[m].max(axis=0)
        a[0], b[0] = edges[k], edges[k + 1]
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = mu + R @ ((a + b) / 2)
        out.append((T, np.maximum((b - a) / 2, 0.01)))
    return out


@dataclass(frozen=True, eq=False)
class LinkClashBoxes:
    """Oriented boxes of some links of a URDF in their link frames (`link_clash_boxes`)."""
    links: tuple[str, ...]  # link of each box
    T: np.ndarray  # (K, 4, 4) box frame in its link frame
    h: np.ndarray  # (K, 3)
    # link -> surface samples (N, 3) of its collision geometry in the link frame (the monitor's
    # second stage); None: boxes only
    points: dict | None = None

    def __len__(self) -> int:
        return len(self.links)

    def world(self, link_T: Callable[[str], np.ndarray] | dict) -> Boxes:
        get = link_T.__getitem__ if isinstance(link_T, dict) else link_T
        poses = {lk: np.asarray(get(lk), float) for lk in dict.fromkeys(self.links)}
        W = np.array([poses[lk] for lk in self.links]).reshape(-1, 4, 4) @ self.T
        return Boxes(W[:, :3, 3], W[:, :3, :3], self.h, self.links)

    def for_links(self, links) -> LinkClashBoxes:
        keep = set(links)
        m = [k for k, lk in enumerate(self.links) if lk in keep]
        pts = None if self.points is None else {k: v for k, v in self.points.items() if k in keep}
        return LinkClashBoxes(tuple(self.links[k] for k in m), self.T[m], self.h[m], pts)


def link_clash_boxes(urdf: str | Path, links, max_boxes: int = 3,
                     mesh_dir: Path | None = None, spacing: float | None = None
                     ) -> LinkClashBoxes:
    """`fit_boxes` of the collision geometry (`link_geometry`) of each of `links` (links without
    geometry are left out). spacing: also keep the surface samples at that spacing (m), thinned
    to one per spacing / 2 cell, as `points` (the clash monitor's second stage)."""
    ls, Ts, hs, pts = [], [], [], {}
    for lk in links:
        P = link_collision_points(urdf, lk, mesh_dir=mesh_dir)
        if spacing is not None and len(P):
            pts[lk] = voxel_points(P if abs(spacing - 0.04) < 1e-12
                                   else link_collision_points(urdf, lk, spacing, mesh_dir),
                                   spacing / 2)
        for T, h in fit_boxes(P, max_boxes):
            ls.append(lk)
            Ts.append(T)
            hs.append(h)
    return LinkClashBoxes(tuple(ls), np.array(Ts).reshape(-1, 4, 4), np.array(hs).reshape(-1, 3),
                          pts if spacing is not None else None)


def collision_links(urdf: str | Path, mesh_dir: Path | None = None) -> tuple[str, ...]:
    """The links of `urdf` that have `<collision>` geometry (the physics colliders), in order."""
    text, _ = _urdf_text_base(urdf, mesh_dir)
    out = []
    for lk in ET.fromstring(text).findall("link"):
        if any(el.find("geometry") is not None and len(el.find("geometry"))
               for el in lk.findall("collision")):
            out.append(lk.get("name"))
    return tuple(out)


def body_clash_boxes(urdf: str | Path, exclude=(), spacing: float = 0.08, max_boxes: int = 3,
                     mesh_dir: Path | None = None) -> LinkClashBoxes:
    """`LinkClashBoxes` of a machine's body: every link with collision geometry
    (`collision_links`) except `exclude` (the work links), its samples every `spacing` m (the
    wheel cylinders on their surface) thinned to one per `spacing` cell, its boxes fitted to
    them."""
    skip = set(exclude)
    ls, Ts, hs, pts = [], [], [], {}
    for lk in collision_links(urdf, mesh_dir):
        if lk in skip:
            continue
        P = link_collision_points(urdf, lk, spacing, mesh_dir, voxel=spacing, dense=True)
        if not len(P):
            continue
        pts[lk] = P
        for T, h in fit_boxes(P, max_boxes):
            ls.append(lk)
            Ts.append(T)
            hs.append(h)
    return LinkClashBoxes(tuple(ls), np.array(Ts).reshape(-1, 4, 4), np.array(hs).reshape(-1, 3),
                          pts)


def merged_link_poses(kin, links, has: Callable[[str], bool]) -> dict[str, tuple[str,
                                                                                np.ndarray]]:
    """link -> (anchor, pose of the link in the anchor frame): the link itself (identity) where
    `has(link)` (the simulator knows it), else its nearest ancestor through fixed joints that the
    simulator knows (Genesis merges a fixed child into its parent). `kin`: the URDF's
    `URDFKinematics`. KeyError: no such ancestor."""
    out = {}
    for lk in links:
        cur = lk
        while not has(cur):
            j = kin.joints.get(kin.parent_joint.get(cur, ""))
            if j is None or j.type != "fixed":
                raise KeyError(f"link {lk!r}: not in the simulation and not fixed to one that is")
            cur = j.parent
        off = np.eye(4) if cur == lk else (np.linalg.inv(kin.link_transform(cur, {}))
                                           @ kin.link_transform(lk, {}))
        out[lk] = (cur, off)
    return out


def points_in_boxes(P: np.ndarray, B: Boxes, margin: float = 0.0) -> np.ndarray:
    """(N,) mask: the points `P` (N, 3) within `margin` of (inside the inflated) any box of B."""
    if len(P) == 0 or len(B) == 0:
        return np.zeros(len(P), bool)
    loc = np.einsum("kji,knj->kni", B.R, P[None] - B.c[:, None])
    return (np.abs(loc) <= B.h[:, None] + margin).all(axis=2).any(axis=0)


def points_min_gap(A: np.ndarray, B: np.ndarray, chunk: int = 1024) -> float:
    """Smallest distance between the point sets A (N, 3) and B (M, 3) (inf: one is empty)."""
    if len(A) == 0 or len(B) == 0:
        return math.inf
    b2 = (B * B).sum(axis=1)
    best = math.inf
    for i in range(0, len(A), chunk):
        a = A[i:i + chunk]
        d2 = (a * a).sum(axis=1)[:, None] + b2[None] - 2.0 * a @ B.T
        best = min(best, float(d2.min()))
    return math.sqrt(max(best, 0.0))


def points_depth(P: np.ndarray, B: Boxes) -> tuple[float, int]:
    """(largest depth of the points `P` (N, 3) inside any box of `B`, that box) where the depth
    of a point inside a box is its distance to the nearest face (> 0 inside; <= 0: no point
    inside, the value is not a distance then)."""
    if len(P) == 0 or len(B) == 0:
        return -1.0, -1
    loc = np.einsum("kji,knj->kni", B.R, P[None] - B.c[:, None])  # (K, N, 3) box coordinates
    d = (B.h[:, None] - np.abs(loc)).min(axis=2)  # (K, N)
    k, n = np.unravel_index(int(np.argmax(d)), d.shape)
    return float(d[k, n]), int(k)


# ---------------------------------------------------------------------------- planner
@dataclass(frozen=True)
class TruckSite:
    """A truck of the site plan, given to a planner at construction (like the dump point; not
    a live pose): park pose (x, y, yaw) of the truck frame in the planner's frame (the machine
    base frame at its start), its spec, and the clearance margins: horizontal (covers the park
    tolerance of the truck) and vertical."""
    spec: object  # DumpTruckSpec
    pose: tuple[float, float, float]
    margin_xy: float = 0.35
    margin_z: float = 0.15


def _pose_T(x: float, y: float, yaw: float) -> np.ndarray:
    T = np.eye(4)
    c, s = math.cos(yaw), math.sin(yaw)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = (x, y)
    return T


class ExcavatorClearance:
    """Clearance of an excavator's work links (its CAD URDF collision geometry) against a
    `TruckSite` (given in the base frame at the start pose): `depth(joints, swings)` gives the
    largest penetration over the given swing angles (<= 0: clear by at least the margins).
    `set_base_motion(D)`: the machine's base has moved since the start (its own pose; D = the
    start base frame expressed in the current one), so the planned truck is moved into the
    current base frame (a physical crawler slides / yaws under the swing reaction)."""

    BASE_TOL = (0.005, 0.002)  # m, rad: base motion below this keeps the truck boxes

    def __init__(self, spec, truck: TruckSite, links: tuple[str, ...] | None = None) -> None:
        self.spec = spec
        self.kin = spec.kinematics()
        self.j = spec.joints
        links = links or work_links(spec.name, ("bucket_link", "arm_link", "boom_link"))
        self.boxes = link_clash_boxes(spec.urdf_text(), links)
        tb = truck_part_boxes(truck.spec)
        m = np.array([truck.margin_xy, truck.margin_xy, truck.margin_z])
        self._truck0 = tb.inflated(m).transformed(_pose_T(*truck.pose))  # start base frame
        self._D = np.eye(4)
        sj = self.kin.joints[self.j["swing"]]
        self._Tj = self.kin.link_transform(sj.parent, {}) @ sj.origin
        self._Tj_inv = np.linalg.inv(self._Tj)
        self._axis = sj.axis / np.linalg.norm(sj.axis)
        # swing-joint frame basis (u, v across the axis, k along it) and the truck's azimuth
        # interval / height range in it, for the cull of `depth` (a necessary condition of a
        # box overlap: azimuth intervals and height ranges overlap)
        k = self._axis
        u = np.cross(k, [1.0, 0.0, 0.0] if abs(k[0]) < 0.9 else [0.0, 1.0, 0.0])
        u /= np.linalg.norm(u)
        self._uvk = np.stack([u, np.cross(k, u), k])  # rows
        self.stats = {"queries": 0, "sat_pairs": 0, "base_updates": 0}
        self._place_truck(np.eye(4))

    def _place_truck(self, D: np.ndarray) -> None:
        self._D = np.asarray(D, float)
        self.truck = self._truck0.transformed(self._D)
        # bounding sphere of the inflated truck (cheap reject)
        cor = self.truck.corners().reshape(-1, 3)
        self._tc = cor.mean(axis=0)
        self._tr = float(np.linalg.norm(cor - self._tc, axis=1).max())
        az, w, hz, inside = self._az_hz(cor[None])
        self._t_az, self._t_w, self._t_hz = float(az[0]), float(w[0]), hz[0]
        self._t_all = bool(inside[0])  # the truck surrounds the swing axis: no cull

    def set_base_motion(self, D: np.ndarray) -> None:
        """D (4x4): the start base frame in the current base frame (inv(T_now) @ T_start, from
        the machine's own pose). The truck boxes move when D differs from the last one by more
        than `BASE_TOL`."""
        E = np.linalg.solve(self._D, np.asarray(D, float))
        if (np.linalg.norm(E[:3, 3]) > self.BASE_TOL[0]
                or math.acos(float(np.clip((np.trace(E[:3, :3]) - 1) / 2, -1, 1)))
                > self.BASE_TOL[1]):
            self._place_truck(D)
            self.stats["base_updates"] += 1

    def _az_hz(self, corners: np.ndarray):
        """Per corner set (K, 8, 3) in the base frame: mid azimuth, half azimuth span about the
        swing axis, height range (K, 2) along it, and whether the set may surround the axis
        (its bounding sphere holds the axis: full span)."""
        p = (corners - self._Tj[:3, 3]) @ self._Tj[:3, :3]  # joint frame
        q = p @ self._uvk.T  # (K, 8, 3): u, v, k
        a = np.arctan2(q[..., 1], q[..., 0])
        cen = q.mean(axis=1)
        mid = np.arctan2(cen[:, 1], cen[:, 0])
        rel = (a - mid[:, None] + np.pi) % (2 * np.pi) - np.pi
        w = np.abs(rel).max(axis=1)
        rad = np.linalg.norm(q[..., :2] - cen[:, None, :2], axis=-1).max(axis=1)
        inside = np.hypot(cen[:, 0], cen[:, 1]) <= rad
        hz = np.stack([q[..., 2].min(axis=1), q[..., 2].max(axis=1)], axis=1)
        return mid, w, hz, inside

    def _swing_Ts(self, th: np.ndarray) -> np.ndarray:
        """(S, 4, 4) base-frame transforms of the swing by the angles `th` (Rodrigues)."""
        k = self._axis
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        s, c = np.sin(th)[:, None, None], np.cos(th)[:, None, None]
        M = np.repeat(np.eye(4)[None], len(th), axis=0)
        M[:, :3, :3] = np.eye(3) + s * K + (1 - c) * (K @ K)
        return self._Tj @ M @ self._Tj_inv

    def depth(self, joints: dict, swings) -> float:
        """Max penetration of the work links into the inflated truck over `swings` (rad), with
        boom / arm / bucket from `joints` (role -> value)."""
        q = {self.j[r]: float(joints[r]) for r in ("boom", "arm", "bucket")}
        q[self.j["swing"]] = 0.0
        self.stats["queries"] += 1
        B0 = self.boxes.world(lambda lk: self.kin.link_transform(lk, q))
        th = np.atleast_1d(np.asarray(swings, float))
        # cull (exact necessary condition at each swing sample): the box's azimuth interval,
        # turned by the swing, must overlap the truck's, and the height ranges must overlap
        az, w, hz, inside = self._az_hz(B0.corners())
        keep_k = (hz[:, 1] >= self._t_hz[0]) & (hz[:, 0] <= self._t_hz[1])
        if not self._t_all:
            d = (az[None] + th[:, None] - self._t_az + np.pi) % (2 * np.pi) - np.pi  # (S, K)
            near = (np.abs(d) <= w[None] + self._t_w + 1e-9) | inside[None]
            near &= keep_k[None]
        else:
            near = np.broadcast_to(keep_k[None], (len(th), len(B0)))
        if not near.any():
            return -1.0
        si, ki = np.nonzero(near)
        Ts = self._swing_Ts(th)  # (S, 4, 4)
        c = np.einsum("pij,pj->pi", Ts[si, :3, :3], B0.c[ki]) + Ts[si, :3, 3]
        R = np.einsum("pij,pjl->pil", Ts[si, :3, :3], B0.R[ki])
        h = B0.h[ki]
        sph = np.linalg.norm(c - self._tc, axis=1) <= np.linalg.norm(h, axis=1) + self._tr
        if not sph.any():
            return -1.0
        self.stats["sat_pairs"] += int(sph.sum()) * len(self.truck)
        return float(obb_depth(Boxes(c[sph], R[sph], h[sph]), self.truck).max())


# ---------------------------------------------------------------------------- monitor
@dataclass
class _PairStat:
    contact_ticks: int = 0  # ticks with a collision-geometry sample inside a part box
    episodes: int = 0
    max_depth: float = 0.0  # sample depth (m)
    first_s: float | None = None
    last_s: float | None = None
    worst: dict = field(default_factory=dict)
    box_ticks: int = 0  # ticks with a (conservative) box overlap
    max_box_depth: float = 0.0
    skip_until: float = -1.0  # no check before this time (the pair is far apart)
    _in: bool = False

    def hit(self, t: float, d: float, worst: dict, tol: float) -> None:
        """One checked tick with contact depth `d` (> tol: a contact; worst: where, if deepest)."""
        if d > tol:
            self.contact_ticks += 1
            if not self._in:
                self.episodes += 1
            self._in = True
            self.first_s = t if self.first_s is None else self.first_s
            self.last_s = t
            if d > self.max_depth:
                self.max_depth = d
                self.worst = {**worst, "t": round(t, 2)}
        else:
            self._in = False

    def as_dict(self, boxes: bool = True) -> dict:
        out = {"contact_ticks": self.contact_ticks, "episodes": self.episodes,
               "max_depth_m": round(self.max_depth, 4),
               "first_s": None if self.first_s is None else round(self.first_s, 2),
               "last_s": None if self.last_s is None else round(self.last_s, 2),
               "worst": self.worst}
        if boxes:
            out.update(box_overlap_ticks=self.box_ticks,
                       max_box_depth_m=round(self.max_box_depth, 4))
        return out


@dataclass
class _NearStat:
    near_ticks: int = 0  # ticks with two collision-geometry samples closer than `near`
    episodes: int = 0
    min_gap: float = math.inf  # smallest sample distance on those ticks (m)
    first_s: float | None = None
    last_s: float | None = None
    worst: dict = field(default_factory=dict)
    box_ticks: int = 0  # ticks with a (conservative) box overlap
    skip_until: float = -1.0
    _in: bool = False

    def as_dict(self) -> dict:
        return {"near_ticks": self.near_ticks, "episodes": self.episodes,
                "min_gap_m": None if math.isinf(self.min_gap) else round(self.min_gap, 4),
                "first_s": None if self.first_s is None else round(self.first_s, 2),
                "last_s": None if self.last_s is None else round(self.last_s, 2),
                "worst": self.worst, "box_overlap_ticks": self.box_ticks}


def _merge(a: LinkClashBoxes | None, b: LinkClashBoxes | None) -> LinkClashBoxes:
    parts = [x for x in (a, b) if x is not None and len(x)]
    pts: dict = {}
    for x in parts:
        pts.update(x.points or {})
    return LinkClashBoxes(tuple(lk for x in parts for lk in x.links),
                          np.concatenate([x.T for x in parts]).reshape(-1, 4, 4),
                          np.concatenate([x.h for x in parts]).reshape(-1, 3), pts)


class ClashMonitor:
    """Report-only clash monitor (both dynamics): each `update(t)` poses the registered machine
    link boxes (`add_machine`) and truck part boxes (`add_truck`), per machine / truck pair:

    1. box stage (conservative): OBB separating-axis depth of the link boxes against the part
       boxes (the link boxes are larger than the link: a box overlap is not a contact);
    2. sample stage, only where boxes overlap: the surface samples of the link's collision
       geometry (`LinkClashBoxes.points`) against the part boxes; a sample inside a part box
       by more than `tol` is a contact (its depth: distance to the nearest box face).

    Recorded: contact ticks, episodes, max sample depth and where, first / last time, and the box
    overlap ticks / depth. A pair whose boxes are apart by a gap g is not checked again for
    g / `rel_speed` s (the parts cannot meet sooner at that relative speed). Never changes the
    simulation.

    Bodies (`add_body`: a machine's other links with collision geometry, `body_clash_boxes`)
    add the "bodies" section of the summary, timed apart from the work links:

    - body / truck: as the work links (sample depth in the part boxes);
    - machine / machine (work links and body of each): box stage with the boxes inflated by
      `near`, then the smallest distance between the two machines' samples near those boxes; a
      distance below `near` is a suspected contact ("near", no depth: samples of two surfaces
      do not give one);
    - truck / truck: OBB depth of the part boxes (they are the colliders, the wheels are not
      among them)."""

    def __init__(self, tol: float = 0.0, rel_speed: float = 12.0, near: float = 0.08) -> None:
        self.tol = float(tol)
        self.rel_speed = float(rel_speed)  # m/s: bound of the link / truck relative speed
        self.near = float(near)  # m: machine / machine sample distance counted as near
        self.machines: dict[str, tuple[LinkClashBoxes, Callable]] = {}
        self.bodies: dict[str, tuple[LinkClashBoxes, Callable]] = {}
        self.trucks: dict[str, tuple[Boxes, Callable]] = {}
        self.stats: dict[tuple[str, str], _PairStat] = {}
        self.body_stats: dict[tuple[str, str], _PairStat] = {}
        self.machine_stats: dict[tuple[str, str], _NearStat] = {}
        self.truck_stats: dict[tuple[str, str], _PairStat] = {}
        self.ticks = 0
        self.checks = 0  # machine / truck pair checks done (the others were skipped)
        self.body_checks = 0
        self.wall = 0.0
        self.body_wall = 0.0

    def add_machine(self, name: str, boxes: LinkClashBoxes, link_T: Callable[[str], np.ndarray]
                    ) -> None:
        if len(boxes):
            self.machines[name] = (boxes, link_T)

    def add_body(self, name: str, boxes: LinkClashBoxes, link_T: Callable[[str], np.ndarray]
                 ) -> None:
        """The body links of machine `name` (the same name as its `add_machine` work links)."""
        if len(boxes):
            self.bodies[name] = (boxes, link_T)

    def add_truck(self, name: str, spec, T: Callable[[], np.ndarray]) -> None:
        """The truck's parts: its collision boxes (`truck_part_boxes(floor=True)`: frame, the
        hollow bed's floor plate and walls, cab)."""
        self.trucks[name] = (truck_part_boxes(spec, floor=True), T)

    def reset(self) -> None:
        for d in (self.stats, self.body_stats, self.machine_stats, self.truck_stats):
            d.clear()
        self.ticks = 0
        self.checks = self.body_checks = 0
        self.wall = self.body_wall = 0.0

    # -- per tick
    def update(self, t: float) -> None:
        t0 = time.perf_counter()
        poses: dict = {}  # (machine, link) -> pose this tick (work and body share it)
        trucks: dict = {}  # truck -> (posed boxes, centre, radius) this tick
        self.checks += self._machine_truck(t, self.machines, self.stats, poses, trucks)
        t1 = time.perf_counter()
        self.wall += t1 - t0
        if self.bodies:
            n = self._machine_truck(t, self.bodies, self.body_stats, poses, trucks)
            n += self._machine_machine(t, poses)
            n += self._truck_truck(t, trucks)
            self.body_checks += n
            self.body_wall += time.perf_counter() - t1
        self.ticks += 1

    def _pose(self, mn: str, lT: Callable, poses: dict) -> Callable[[str], np.ndarray]:
        def pose(lk):
            key = (mn, lk)
            if key not in poses:
                poses[key] = np.asarray(lT(lk), float)
            return poses[key]
        return pose

    def _truck(self, tn: str, trucks: dict):
        if tn not in trucks:
            tb, Tf = self.trucks[tn]
            B = tb.transformed(Tf())
            cor = B.corners().reshape(-1, 3)
            c = cor.mean(axis=0)
            trucks[tn] = (B, c, float(np.linalg.norm(cor - c, axis=1).max()))
        return trucks[tn]

    def _machine_truck(self, t, machines, stats, poses, trucks) -> int:
        due = [(mn, tn) for mn in machines for tn in self.trucks
               if stats.setdefault((mn, tn), _PairStat()).skip_until <= t]
        for mn in dict.fromkeys(mn for mn, _ in due):
            lb, lT = machines[mn]
            pose = self._pose(mn, lT, poses)
            M = lb.world(pose)
            rm = np.linalg.norm(M.h, axis=1)
            for tn in [tn for m2, tn in due if m2 == mn]:
                self._check(t, stats[(mn, tn)], lb, M, rm, self._truck(tn, trucks), pose)
        return len(due)

    def _check(self, t, st, lb, M, rm, truck, pose) -> None:
        B, c, r = truck
        gap_s = np.linalg.norm(M.c - c, axis=1) - rm - r
        sel = np.flatnonzero(gap_s <= 0.0)
        d_box, d, where = -float(gap_s.min()), -1.0, None
        if len(sel):
            D = obb_depth(Boxes(M.c[sel], M.R[sel], M.h[sel]), B)
            far = np.flatnonzero(gap_s > 0.0)  # boxes whose spheres miss: the sphere gap
            d_box = max(float(D.max()), -float(gap_s[far].min()) if len(far) else -np.inf)
            if d_box > 0.0:
                st.box_ticks += 1
                st.max_box_depth = max(st.max_box_depth, d_box)
                if lb.points is None:  # boxes only: the box depth is the contact depth
                    i, k = np.unravel_index(int(np.argmax(D)), D.shape)
                    d, where = d_box, (M.labels[sel[i]], B.labels[k])
                else:
                    links = dict.fromkeys(M.labels[sel[i]] for i, k in zip(*np.nonzero(D > 0)))
                    for lk in links:
                        P = lb.points.get(lk)
                        if P is None or not len(P):
                            continue
                        Tl = pose(lk)
                        dk, k = points_depth(P @ Tl[:3, :3].T + Tl[:3, 3], B)
                        if dk > d:
                            d, where = dk, (lk, B.labels[k])
        if d_box <= 0.0:  # apart by at least -d_box: skip while they cannot meet
            st.skip_until = t + (-d_box) / self.rel_speed
        st.hit(t, d, {} if where is None else {"link": where[0], "part": where[1]}, self.tol)

    def _whole(self, mn: str) -> LinkClashBoxes:
        """Work links and body of machine `mn` (cached)."""
        cache = self.__dict__.setdefault("_whole_cache", {})
        if mn not in cache:
            cache[mn] = _merge(self.machines.get(mn, (None,))[0], self.bodies.get(mn, (None,))[0])
        return cache[mn]

    def _link_T(self, mn: str) -> Callable:
        return (self.machines.get(mn) or self.bodies[mn])[1]

    def _machine_machine(self, t, poses) -> int:
        names = list(dict.fromkeys([*self.machines, *self.bodies]))
        n = 0
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                st = self.machine_stats.setdefault((a, b), _NearStat())
                if st.skip_until > t:
                    continue
                n += 1
                self._near(t, st, a, b, poses)
        return n

    def _near(self, t, st, a, b, poses) -> None:
        la, lb = self._whole(a), self._whole(b)
        pa, pb = self._pose(a, self._link_T(a), poses), self._pose(b, self._link_T(b), poses)
        A, B = la.world(pa), lb.world(pb)
        thr = self.near
        Dn = obb_depth(A.inflated(thr), B)  # > 0: the boxes are within about thr
        if float(Dn.max()) <= 0.0:
            st.skip_until = t + (-float(Dn.max())) / self.rel_speed
            st._in = False
            return
        if float(obb_depth(A, B).max()) > 0.0:
            st.box_ticks += 1
        gmin, where = math.inf, None
        for la_k, lb_k in dict.fromkeys((A.labels[i], B.labels[k])
                                        for i, k in zip(*np.nonzero(Dn > 0))):
            Pa, Pb = (la.points or {}).get(la_k), (lb.points or {}).get(lb_k)
            ia = [i for i, x in enumerate(A.labels) if x == la_k]
            ib = [k for k, x in enumerate(B.labels) if x == lb_k]
            if Pa is None or Pb is None or not len(Pa) or not len(Pb):
                g = 0.0 if float(obb_depth(Boxes(A.c[ia], A.R[ia], A.h[ia]),
                                           Boxes(B.c[ib], B.R[ib], B.h[ib])).max()) > 0 else math.inf
            else:
                Ta, Tb = pa(la_k), pb(lb_k)
                Wa = Pa @ Ta[:3, :3].T + Ta[:3, 3]
                Wb = Pb @ Tb[:3, :3].T + Tb[:3, 3]
                Wa = Wa[points_in_boxes(Wa, Boxes(B.c[ib], B.R[ib], B.h[ib]), thr)]
                Wb = Wb[points_in_boxes(Wb, Boxes(A.c[ia], A.R[ia], A.h[ia]), thr)]
                g = points_min_gap(Wa, Wb)
            if g < gmin:
                gmin, where = g, (la_k, lb_k)
        if gmin < thr:
            st.near_ticks += 1
            if not st._in:
                st.episodes += 1
            st._in = True
            st.first_s = t if st.first_s is None else st.first_s
            st.last_s = t
            if gmin < st.min_gap:
                st.min_gap = gmin
                st.worst = {"links": [where[0], where[1]], "t": round(t, 2)}
        else:
            st._in = False

    def _truck_truck(self, t, trucks) -> int:
        names = list(self.trucks)
        n = 0
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                st = self.truck_stats.setdefault((a, b), _PairStat())
                if st.skip_until > t:
                    continue
                n += 1
                (Ba, ca, ra), (Bb, cb, rb) = self._truck(a, trucks), self._truck(b, trucks)
                gap = float(np.linalg.norm(ca - cb)) - ra - rb
                if gap > 0.0:
                    st.skip_until = t + gap / self.rel_speed
                    st._in = False
                    continue
                D = obb_depth(Ba, Bb)
                d = float(D.max())
                if d <= 0.0:
                    st.skip_until = t + (-d) / self.rel_speed
                i, k = np.unravel_index(int(np.argmax(D)), D.shape)
                st.hit(t, d, {"parts": [Ba.labels[i], Bb.labels[k]]}, self.tol)
        return n

    # -- report
    def summary(self) -> dict:
        pairs = {f"{mn}/{tn}": st.as_dict() for (mn, tn), st in self.stats.items()}
        out = {"pairs": pairs,
               "contact_ticks": sum(p["contact_ticks"] for p in pairs.values()),
               "max_depth_m": max([p["max_depth_m"] for p in pairs.values()], default=0.0),
               "box_overlap_ticks": sum(p["box_overlap_ticks"] for p in pairs.values()),
               "ticks": self.ticks, "pair_checks": self.checks,
               "ms_per_tick": round(1e3 * self.wall / max(self.ticks, 1), 4),
               "method": "conservative OBB stage (work-link boxes fitted to the CAD collision "
                         "geometry vs truck part boxes: frame, tailgate, front guard, side "
                         "boards, cab, bed floor plate: the physics colliders), then the "
                         "collision-geometry surface samples inside the part boxes = contact "
                         "(max_depth_m); report only (docs/contacts.md)"}
        if self.bodies:
            bp = {f"{mn}/{tn}": st.as_dict() for (mn, tn), st in self.body_stats.items()}
            mm = {f"{a}/{b}": st.as_dict() for (a, b), st in self.machine_stats.items()}
            tt = {f"{a}/{b}": st.as_dict(boxes=False) for (a, b), st in self.truck_stats.items()}
            gaps = [p["min_gap_m"] for p in mm.values() if p["min_gap_m"] is not None]
            out["bodies"] = {
                "pairs": bp, "machines": mm, "trucks": tt,
                "contact_ticks": (sum(p["contact_ticks"] for p in bp.values())
                                  + sum(p["contact_ticks"] for p in tt.values())),
                "max_depth_m": max([p["max_depth_m"] for p in (*bp.values(), *tt.values())],
                                   default=0.0),
                "near_ticks": sum(p["near_ticks"] for p in mm.values()),
                "min_gap_m": min(gaps) if gaps else None,
                "near_m": self.near, "pair_checks": self.body_checks,
                "ms_per_tick": round(1e3 * self.body_wall / max(self.ticks, 1), 4),
                "method": "body links (every other link with collision geometry, samples every "
                          f"{self.near:g} m) vs truck part boxes: sample depth as the work "
                          "links; machine / machine (work links and body): OBB stage inflated "
                          f"by {self.near:g} m, then the smallest sample distance < {self.near:g}"
                          " m = suspected contact (near, no depth); truck / truck: OBB depth of "
                          "the part boxes (wheels not included); report only "
                          "(docs/contacts.md)"}
        return out


__all__ = ["COVER_MIN", "TOOL_CONTACT_BIT", "WORK_LINKS", "Boxes", "ClashMonitor",
           "ExcavatorClearance", "LinkClashBoxes", "TruckSite", "body_clash_boxes", "boxes_from",
           "collision_links", "fit_boxes", "link_clash_boxes", "link_collision_points",
           "link_geometry", "merged_link_poses", "obb_depth", "obb_depth_pairs", "points_depth",
           "points_in_boxes", "points_min_gap", "truck_guard_box", "truck_part_boxes",
           "truck_wall_boxes", "voxel_points", "work_links"]
