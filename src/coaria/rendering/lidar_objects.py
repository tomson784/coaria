"""Objects a LiDAR sees besides the T0 terrain (pure NumPy).

`LidarObjects` is a snapshot, taken on the physics thread at the LiDAR tick, of what the scan
intersects in addition to the terrain height field:

- triangle mesh instances (`meshes`, `coaria.rendering.lidar_mesh.MeshGroup`):
  the machine's own links and a parked truck, as the visual meshes the renderer draws;
- spheres (world centre, radius): rigid grains of the pool (volume-equivalent radius);
- height fields in a frame (`FrameHeightfield`): a truck bed / vessel load (`VesselLoad.hf`) in
  its vessel frame. The bed floor is the field's base height, so an empty bed shows its floor;
- oriented boxes (world centre, world rotation, half extents; `boxes`): a generic primitive
  (the floor plate of a frame height field is solved as one).

`intersect(objects, origin, dirs, rmax)` gives, per ray, the distance to the first object hit
and the world normal there (inf / 0 where nothing is hit). Boxes that contain the ray origin
are skipped and counted in `IntersectStats.inside`: a box cannot be seen from inside, and its
faces would otherwise wrap the sensor.
Debug (opt-in): `intersect(..., return_index=True)` also gives
the index of the object hit, and `LidarObjects.names` / `object_names()` a name per object
("link:<link>", "truck:<link>", "load", "rock"); the names are never read by the scan.

URDF helpers shared with `lidar_mesh.LinkMeshes` and `coaria.robots.clearance`: `urdf_joints`,
`urdf_link_poses`, `_origin_T`, `_read_mesh_triangles`, `surface_samples`.
"""
from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import NamedTuple

import numpy as np

from coaria.robots.kinematics import axis_angle, rpy_matrix
from coaria.terrain.raycast import heightfield_normals, raycast_heightfield

LIDAR_OBJECTS = ("off", "scene", "all")  # off | other bodies | other bodies + own machine
_EPS = 1e-12


class FrameHeightfield(NamedTuple):
    """A height field (as HeightfieldTerrain: cell [i, j] centred at x0 + (i + .5) cell, ...)
    in a frame with world pose `T` (4x4). Solid inside its xy extent from `thickness` below its
    lowest cell (the bed floor) up to its surface; open below that (no phantom wall under a
    raised bed)."""
    height: np.ndarray
    x0: float
    y0: float
    cell: float
    T: np.ndarray
    thickness: float = 0.1  # m below the lowest cell (bed floor plate)


@dataclass(frozen=True, eq=False)
class LidarObjects:
    box_c: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))  # (K, 3) world centre
    box_R: np.ndarray = field(default_factory=lambda: np.zeros((0, 3, 3)))  # (K, 3, 3) world
    box_h: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))  # (K, 3) half extents
    sph_c: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))  # (S, 3)
    sph_r: np.ndarray = field(default_factory=lambda: np.zeros(0))  # (S,)
    fields: tuple[FrameHeightfield, ...] = ()
    # optional debug names, one per object in index order (boxes, spheres, fields; see
    # `object_names`); () = unnamed. Never read by the scan itself.
    names: tuple[str, ...] = ()
    # triangle mesh instances (`coaria.rendering.lidar_mesh.MeshGroup`),
    # after the fields in the index order; their debug names are the groups' own
    meshes: tuple = ()

    @property
    def n_boxes(self) -> int:
        return len(self.box_c)

    def object_names(self) -> tuple[str, ...]:
        """One name per object in the index order of `intersect(..., return_index=True)`:
        boxes 0..K-1, spheres K..K+S-1, then the fields, then the mesh instances. `names` when
        it has one per box / sphere / field, otherwise generic "box" / "sphere" / "field"; the
        mesh instances are named by their groups."""
        n0 = self.n_boxes + self.n_spheres + len(self.fields)
        if len(self.names) == n0:
            base = tuple(self.names)
        else:
            base = (("box",) * self.n_boxes + ("sphere",) * self.n_spheres
                    + ("field",) * len(self.fields))
        return base + tuple(n for g in self.meshes for n in g.object_names())

    @property
    def n_spheres(self) -> int:
        return len(self.sph_c)

    @property
    def n_mesh_instances(self) -> int:
        return sum(len(g) for g in self.meshes)

    def __len__(self) -> int:
        return self.n_boxes + self.n_spheres + len(self.fields) + self.n_mesh_instances


def concat(*parts: LidarObjects | None) -> LidarObjects:
    """One `LidarObjects` of several (None entries ignored)."""
    ps = [p for p in parts if p is not None]
    if not ps:
        return LidarObjects()
    if len(ps) == 1:
        return ps[0]
    names: tuple[str, ...] = ()
    if any(p.names for p in ps):  # regroup by kind: all boxes, then spheres, then fields
        nm = [p.object_names()[:len(p) - p.n_mesh_instances] for p in ps]
        names = (tuple(n for p, a in zip(ps, nm, strict=True) for n in a[:p.n_boxes])
                 + tuple(n for p, a in zip(ps, nm, strict=True)
                         for n in a[p.n_boxes:p.n_boxes + p.n_spheres])
                 + tuple(n for p, a in zip(ps, nm, strict=True)
                         for n in a[p.n_boxes + p.n_spheres:]))
    return LidarObjects(
        np.concatenate([p.box_c for p in ps]).reshape(-1, 3),
        np.concatenate([p.box_R for p in ps]).reshape(-1, 3, 3),
        np.concatenate([p.box_h for p in ps]).reshape(-1, 3),
        np.concatenate([p.sph_c for p in ps]).reshape(-1, 3),
        np.concatenate([p.sph_r for p in ps]).reshape(-1),
        tuple(f for p in ps for f in p.fields), names, tuple(g for p in ps for g in p.meshes))


def boxes(centres, sizes, T: np.ndarray | None = None, R=None, names=()) -> LidarObjects:
    """Boxes of full `sizes` (K, 3) at `centres` (K, 3), axes `R` ((K, 3, 3) or None:
    identity), all in a frame of world pose `T` (None: world). `names`: optional debug name
    per box."""
    c = np.asarray(centres, dtype=float).reshape(-1, 3)
    h = 0.5 * np.asarray(sizes, dtype=float).reshape(-1, 3)
    Rl = np.broadcast_to(np.eye(3), (len(c), 3, 3)) if R is None \
        else np.asarray(R, dtype=float).reshape(-1, 3, 3)
    if T is not None:
        T = np.asarray(T, dtype=float).reshape(4, 4)
        c = c @ T[:3, :3].T + T[:3, 3]
        Rl = T[:3, :3] @ Rl
    return LidarObjects(c, np.array(Rl), h, names=tuple(names))


def spheres(centres, radii, names=()) -> LidarObjects:
    c = np.asarray(centres, dtype=float).reshape(-1, 3)
    r = np.broadcast_to(np.asarray(radii, dtype=float), (len(c),)).copy()
    return LidarObjects(sph_c=c, sph_r=r, names=tuple(names))


# ---------------------------------------------------------------------------- intersection
@dataclass
class IntersectStats:
    inside: int = 0  # boxes skipped: they contain the ray origin
    pairs: int = 0  # ray-box pairs tested after the bounding-sphere cull


class _AzimuthIndex:
    """The rays binned by world elevation (2 deg bands) and sorted by world azimuth inside each
    band, to find the rays that can pass a sphere seen from the common origin (all rays of a
    scan share it) without testing every ray: a ray that passes the sphere is within its
    angular radius asin(rad / dist) in elevation, and within asin(rad / horizontal dist) in
    azimuth (the xy projection of the ray passes the projected sphere)."""

    BAND = np.radians(2.0)
    SPAN = 8.0  # key = band * SPAN + azimuth + pi (azimuth + pi < 2 pi < SPAN)

    def __init__(self, d: np.ndarray) -> None:
        az = np.arctan2(d[:, 1], d[:, 0])
        el = np.arcsin(np.clip(d[:, 2], -1.0, 1.0))
        self.nb = int(np.ceil(np.pi / self.BAND))
        band = np.clip(((el + np.pi / 2) / self.BAND).astype(int), 0, self.nb - 1)
        key = band * self.SPAN + az + np.pi
        self.order = np.argsort(key, kind="stable")
        self.key = key[self.order]
        # a ray within ~0 of +-z has no defined azimuth: always a candidate
        self.vertical = np.flatnonzero(np.hypot(d[:, 0], d[:, 1]) < 1e-6)

    def candidates(self, o, c, rad):
        """(ray ids, sphere ids) of the rays within the elevation / azimuth bounds."""
        v = c - o
        dist = np.linalg.norm(v, axis=1)
        hd = np.hypot(v[:, 0], v[:, 1])
        el = np.arcsin(np.clip(v[:, 2] / np.maximum(dist, 1e-12), -1.0, 1.0))
        az = np.arctan2(v[:, 1], v[:, 0])
        inside = dist <= rad
        be = np.where(inside, np.pi, np.arcsin(np.clip(rad / np.maximum(dist, 1e-12), 0, 1)))
        ratio = rad / np.maximum(hd, 1e-12)
        full_az = inside | (ratio >= 1.0)
        al = np.where(full_az, np.pi, np.arcsin(np.clip(ratio, 0.0, 1.0)))
        b0 = np.clip(((el - be - 1e-9 + np.pi / 2) / self.BAND).astype(int), 0, self.nb - 1)
        b1 = np.clip(((el + be + 1e-9 + np.pi / 2) / self.BAND).astype(int), 0, self.nb - 1)
        nbk = b1 - b0 + 1
        k = np.repeat(np.arange(len(c)), nbk)  # one row per (sphere, band)
        b = np.arange(int(nbk.sum())) - np.repeat(np.cumsum(nbk) - nbk, nbk) + b0[k]
        base = b * self.SPAN + np.pi
        lo = az[k] - al[k] - 1e-9
        hi = az[k] + al[k] + 1e-9
        full = full_az[k]
        lo = np.where(full, -np.pi, lo)
        hi = np.where(full, np.pi, hi)
        ss = [np.searchsorted(self.key, base + np.maximum(lo, -np.pi), "left")]
        ee = [np.searchsorted(self.key, base + np.minimum(hi, np.pi), "right")]
        kk = [k]
        w = lo < -np.pi  # wraps below -pi
        ss.append(np.searchsorted(self.key, base[w] + lo[w] + 2 * np.pi, "left"))
        ee.append(np.searchsorted(self.key, base[w] + np.pi, "right"))
        kk.append(k[w])
        w = hi > np.pi  # wraps above pi
        ss.append(np.searchsorted(self.key, base[w] - np.pi, "left"))
        ee.append(np.searchsorted(self.key, base[w] + hi[w] - 2 * np.pi, "right"))
        kk.append(k[w])
        st, en, kr = np.concatenate(ss), np.concatenate(ee), np.concatenate(kk)
        cnt = np.maximum(en - st, 0)
        rep = np.repeat(np.arange(len(cnt)), cnt)
        idx = np.arange(int(cnt.sum())) - np.repeat(np.cumsum(cnt) - cnt, cnt) + st[rep]
        ii, kk_ = self.order[idx], kr[rep]
        if len(self.vertical):
            ii = np.concatenate([ii, np.repeat(self.vertical, len(c))])
            kk_ = np.concatenate([kk_, np.tile(np.arange(len(c)), len(self.vertical))])
        return ii, kk_


def _sphere_pairs(o, d, c, rad, rmax, sweep):
    """(ray ids, sphere ids) of the rays passing within the spheres (c, rad), ahead of o."""
    ii, kk = sweep.candidates(o, c, rad)
    if len(ii) == 0:
        return ii, kk
    v = c[kk] - o
    tc = np.einsum("pj,pj->p", d[ii], v)
    perp2 = np.einsum("pj,pj->p", v, v) - tc * tc
    r = rad[kk]
    ok = (perp2 <= r * r) & (tc + r >= 0) & (tc - r <= rmax)
    return ii[ok], kk[ok]


def _ray_boxes(o, d, c, R, h, rmax, st, sweep=None):
    """(t, normal, box index or -1) per ray."""
    n = len(d)
    t_best = np.full(n, np.inf)
    nrm = np.zeros((n, 3))
    idx = np.full(n, -1, dtype=np.int64)
    if len(c) == 0:
        return t_best, nrm, idx
    ob = np.einsum("kji,kj->ki", R, o[None] - c)  # origin in each box frame (K, 3)
    inside = np.all(np.abs(ob) <= h, axis=1)
    st.inside += int(inside.sum())
    keep = np.flatnonzero(~inside)
    if len(keep) == 0:
        return t_best, nrm, idx
    c, R, h, ob = c[keep], R[keep], h[keep], ob[keep]
    # broad phase: the ray must pass within the box's bounding sphere, ahead of the origin
    ii, kk = _sphere_pairs(o, d, c, np.linalg.norm(h, axis=1), rmax,
                           sweep if sweep is not None else _AzimuthIndex(d))
    st.pairs += len(ii)
    if len(ii) == 0:
        return t_best, nrm, idx
    db = np.einsum("pj,pji->pi", d[ii], R[kk])  # ray directions in the box frames
    obp, hp = ob[kk], h[kk]
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / np.where(np.abs(db) < _EPS, _EPS, db)
        t1 = (-hp - obp) * inv
        t2 = (hp - obp) * inv
    tlo = np.minimum(t1, t2)
    thi = np.maximum(t1, t2)
    tmin = tlo.max(axis=1)
    tmax = thi.min(axis=1)
    hit = (tmax >= tmin) & (tmin >= 0.0) & (tmin <= rmax)
    ii, kk, tmin, tlo, db = ii[hit], kk[hit], tmin[hit], tlo[hit], db[hit]
    if len(ii) == 0:
        return t_best, nrm, idx
    np.minimum.at(t_best, ii, tmin)
    win = tmin == t_best[ii]
    ii, kk, tlo, db = ii[win], kk[win], tlo[win], db[win]
    ax = np.argmax(tlo, axis=1)  # entry face: the slab entered last
    sgn = -np.sign(db[np.arange(len(ax)), ax])
    nrm[ii] = R[kk, :, ax] * sgn[:, None]
    idx[ii] = keep[kk]
    return t_best, nrm, idx


def _ray_spheres(o, d, c, r, rmax, sweep=None):
    """(t, normal, sphere index or -1) per ray."""
    n = len(d)
    t_best = np.full(n, np.inf)
    nrm = np.zeros((n, 3))
    idx = np.full(n, -1, dtype=np.int64)
    if len(c) == 0:
        return t_best, nrm, idx
    ii, kk = (sweep if sweep is not None else _AzimuthIndex(d)).candidates(o, c, r)
    if len(ii) == 0:
        return t_best, nrm, idx
    v = c[kk] - o
    tc = np.einsum("pj,pj->p", d[ii], v)
    disc = r[kk] ** 2 - (np.einsum("pj,pj->p", v, v) - tc * tc)
    ok = disc >= 0
    ii, kk, tc, disc = ii[ok], kk[ok], tc[ok], disc[ok]
    t0 = tc - np.sqrt(disc)
    ok = (t0 >= 0.0) & (t0 <= rmax)  # origin inside a sphere: not seen
    ii, kk, t0 = ii[ok], kk[ok], t0[ok]
    if len(ii) == 0:
        return t_best, nrm, idx
    np.minimum.at(t_best, ii, t0)
    win = t0 == t_best[ii]
    ii, kk, t0 = ii[win], kk[win], t0[win]
    p = o + t0[:, None] * d[ii]
    nrm[ii] = (p - c[kk]) / r[kk, None]
    idx[ii] = kk
    return t_best, nrm, idx


def _ray_field(o, d, f: FrameHeightfield, rmax):
    T = np.asarray(f.T, dtype=float)
    Rt = T[:3, :3].T
    ov = Rt @ (o - T[:3, 3])
    dv = d @ T[:3, :3]  # = (Rt @ d.T).T
    h = np.asarray(f.height, dtype=float)
    nx, ny = h.shape
    hmin, hmax = float(h.min()), float(h.max())
    # the floor plate: footprint x [hmin - thickness, hmin], a box solved exactly (it also
    # gives the side faces below the lowest cell their own normals)
    th = max(float(f.thickness), 1e-3)
    c = np.array([f.x0 + nx * f.cell / 2, f.y0 + ny * f.cell / 2, hmin - th / 2])
    hb = np.array([nx * f.cell / 2, ny * f.cell / 2, th / 2])
    t, nl, _ = _ray_boxes(ov, dv, c[None], np.eye(3)[None], hb[None], rmax, IntersectStats())
    if hmax - hmin < 1e-9:
        # a level field (an empty bed) is just the plate: the height-field march would get a
        # zero-thickness z slab whose hit depends on rounding
        return t, nl @ Rt
    tf = raycast_heightfield(h, f.x0, f.y0, f.cell, ov, dv, 0.0, rmax,
                             coarse_step=max(f.cell * 2, 0.2))
    # the march treats a ray below the surface as inside the solid with no lower bound: keep
    # only hits at or above the plate's top (anything lower is the plate's or nothing)
    hit = np.flatnonzero(np.isfinite(tf))
    if len(hit):
        z = ov[2] + tf[hit] * dv[hit, 2]
        tf[hit[z < hmin - 1e-6]] = np.inf
    better = tf < t
    t = np.where(better, tf, t)
    nrm = nl.copy()
    hit = np.flatnonzero(better)
    if len(hit):
        p = ov + t[hit, None] * dv[hit]
        nrm[hit] = heightfield_normals(h, f.x0, f.y0, f.cell, p[:, 0], p[:, 1])
    return t, nrm @ Rt


def intersect(objects: LidarObjects, origin, dirs, rmax: float,
              stats: IntersectStats | None = None, *, return_index: bool = False):
    """(N,) distance to the first object hit along the unit world `dirs` (N, 3) from `origin`
    (inf: none within rmax) and (N, 3) the unit world normal there (zero where none).
    `return_index` (debug, opt-in): also (N,) int64 index of the object hit (-1: none), in the
    order of `LidarObjects.object_names` (boxes, spheres, fields, mesh instances); t and normal
    unchanged."""
    o = np.asarray(origin, dtype=float).reshape(3)
    d = np.asarray(dirs, dtype=float).reshape(-1, 3)
    st = stats if stats is not None else IntersectStats()
    sweep = _AzimuthIndex(d) if (objects.n_boxes or objects.n_spheres) else None
    t, nrm, idx = _ray_boxes(o, d, objects.box_c, objects.box_R, objects.box_h, rmax, st,
                             sweep)
    ts, ns, ks = _ray_spheres(o, d, objects.sph_c, objects.sph_r, rmax, sweep)
    parts = [(ts, ns, np.where(ks >= 0, ks + objects.n_boxes, -1))]
    base = objects.n_boxes + objects.n_spheres
    for i, f in enumerate(objects.fields):
        tf, nf = _ray_field(o, d, f, rmax)
        parts.append((tf, nf, base + i))
    if objects.meshes:
        from coaria.rendering.lidar_mesh import intersect_group
        base += len(objects.fields)
        for g in objects.meshes:
            tm, nm, km = intersect_group(g, o, d, rmax)
            parts.append((tm, nm, np.where(km >= 0, km + base, -1)))
            base += len(g)
    for tp, np_, kp in parts:
        better = tp < t
        if better.any():
            t = np.where(better, tp, t)
            nrm[better] = np_[better]
            if return_index:
                idx = np.where(better, kp, idx)
    if return_index:
        return t, nrm, idx
    return t, nrm


# ---------------------------------------------------------------------------- URDF helpers
def _origin_T(el) -> np.ndarray:
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, :3] = rpy_matrix(*[float(v) for v in o.get("rpy", "0 0 0").split()])
        T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
    return T


def _read_mesh_triangles(path: Path) -> np.ndarray:
    """(F, 3, 3) triangles of an STL (binary / ASCII) or OBJ (v / f lines) file."""
    data = path.read_bytes()
    suf = path.suffix.lower()
    if suf == ".obj":
        v, faces = [], []
        for line in data.decode("utf-8", "replace").splitlines():
            if line.startswith("v "):
                v.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                ids = [int(t.split("/")[0]) for t in line.split()[1:]]
                ids = [i - 1 if i > 0 else len(v) + i for i in ids]
                faces += [(ids[0], ids[k], ids[k + 1]) for k in range(1, len(ids) - 1)]
        V = np.asarray(v, dtype=float).reshape(-1, 3)
        return V[np.asarray(faces, dtype=np.int64).reshape(-1, 3)]
    if suf != ".stl":
        raise ValueError(f"unsupported mesh format {path.suffix!r} ({path})")
    if data[:5] == b"solid" and b"facet" in data[:400]:
        v = re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data)
        return np.asarray(v, dtype=float).reshape(-1, 3, 3)
    n = int(np.frombuffer(data[80:84], np.uint32)[0])
    rec = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype(
        [("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(float)


def surface_samples(tri: np.ndarray, spacing: float) -> np.ndarray:
    """Deterministic points on the triangles (F, 3, 3): the vertices plus a barycentric grid
    per triangle with at most `spacing` between neighbours along each edge."""
    tri = np.asarray(tri, dtype=float).reshape(-1, 3, 3)
    if len(tri) == 0:
        return np.zeros((0, 3))
    edge = np.max(np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2), axis=1)
    ns = np.clip(np.ceil(edge / spacing), 1, 64).astype(int)
    out = [tri.reshape(-1, 3)]
    for m in np.unique(ns):
        if m < 2:
            continue
        a, b = np.meshgrid(np.arange(m + 1), np.arange(m + 1), indexing="ij")
        sel = (a + b) <= m
        w = np.stack([a[sel], b[sel], m - a[sel] - b[sel]], axis=1) / m  # (G, 3)
        t = tri[ns == m]  # (F', 3, 3)
        out.append(np.einsum("gk,fkj->fgj", w, t).reshape(-1, 3))
    return np.concatenate(out)


def urdf_joints(root) -> tuple[dict[str, dict], dict[str, str]]:
    """(joints by name: type, parent, child, T, axis, mimic; joint name by child link) of a
    parsed URDF."""
    joints: dict[str, dict] = {}
    parent_joint: dict[str, str] = {}
    for j in root.findall("joint"):
        ax = j.find("axis")
        mim = j.find("mimic")
        jd = {"name": j.get("name"), "type": j.get("type"),
              "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
              "T": _origin_T(j),
              "axis": np.array([float(v) for v in (ax.get("xyz") if ax is not None
                                                   else "1 0 0").split()]),
              "mimic": None if mim is None else (mim.get("joint"),
                                                 float(mim.get("multiplier", "1")),
                                                 float(mim.get("offset", "0")))}
        joints[jd["name"]] = jd
        parent_joint[jd["child"]] = jd["name"]
    return joints, parent_joint


def urdf_link_poses(joints, parent_joint, links, q: Mapping[str, float], base_T: np.ndarray,
                    *, continuous: bool = False) -> dict[str, np.ndarray]:
    """World 4x4 of `links` from joint values `q` (missing: 0) and the root pose. Mimic joints
    follow their leader; continuous joints are taken at 0 unless `continuous` (then as
    revolute)."""
    base_T = np.asarray(base_T, dtype=float).reshape(4, 4)
    moving = ("revolute", "prismatic", "continuous") if continuous else ("revolute", "prismatic")
    memo: dict[str, np.ndarray] = {}

    def pose(link: str) -> np.ndarray:
        if link in memo:
            return memo[link]
        jn = parent_joint.get(link)
        if jn is None:
            memo[link] = base_T
            return base_T
        j = joints[jn]
        T = pose(j["parent"]) @ j["T"]
        if j["type"] in moving:
            if j["mimic"] is not None:
                lead, k, off = j["mimic"]
                v = k * float(q.get(lead, 0.0)) + off
            else:
                v = float(q.get(jn, 0.0))
            M = np.eye(4)
            if j["type"] == "prismatic":
                M[:3, 3] = j["axis"] / np.linalg.norm(j["axis"]) * v
            else:
                M[:3, :3] = axis_angle(j["axis"], v)
            T = T @ M
        memo[link] = T
        return T

    return {lk: pose(lk) for lk in links}


def vessel_field(load, T: np.ndarray) -> LidarObjects:
    """A `VesselLoad` (its height field copied now) in the vessel frame of world pose `T`."""
    hf = load.hf
    return LidarObjects(fields=(FrameHeightfield(np.array(hf.height, dtype=float, copy=True),
                                                 float(hf.x0), float(hf.y0), float(hf.cell),
                                                 np.asarray(T, dtype=float).reshape(4, 4)
                                                 .copy()),), names=("load",))


__all__ = ["LIDAR_OBJECTS", "FrameHeightfield", "IntersectStats", "LidarObjects", "boxes",
           "concat", "intersect", "spheres", "surface_samples", "urdf_joints", "urdf_link_poses",
           "vessel_field"]
