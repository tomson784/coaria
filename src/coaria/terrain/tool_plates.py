"""Plates of the tool proxies that touch the particles (site machines, particle mode).

The display URDFs of the site machines are fixed and collision-free; in particle mode
a separate free-joint proxy body per tool carries these plates (built in Genesis by
`coaria.backends.genesis_tool_proxy`). This module only produces the geometry, in the tool link
frame (x out of the opening, z up at zero curl, y across the width):

- `BoxPlate`: centre, full size (plate x = along the profile segment, y = across, z = thickness)
  and pitch about the tool y axis (MJCF / Genesis `euler="0 pitch 0"`).
- `PrismPlate`: convex x-z polygon extruded over [y0, y1] (side plates shaped as the profile).

Generators:
- `profile_plates` / `bucket_plates`: one plate per (decimated) profile edge except the mouth
  (cutting edge -> lip), outer face on the profile line, thickness inwards; two side plates.
- `blade_plates`: moldboard chord(s) from the cutting edge to the top, optionally bowed back
  (sagitta), thickness behind the front face; optional end plates reaching forward.
- `blade_face_plates`: moldboard plates on the drawn face polyline and end plates within it
  (cad_dozer since 2026-12-19).
- `bed_plates`: dump-truck bed floor, front, sides and (optional) tailgate, inner faces on the
  inner floor box, thickness outwards.
- `proxy_twist`, `quat_wxyz`, `rotvec`: the proxy velocity between two consecutive tool poses
  (linear in the world frame, angular in the body frame, as the free-joint dofs expect).

Pure NumPy. No simulator imports.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

# m, thickness of the tool proxy plates and of the hollow-bucket collision of a physical wheel
# loader (`coaria.robots.wheel_loader.bucket_plates_xml`); the spawn lattice keeps clear of it
PLATE_THICKNESS = 0.05


@dataclass(frozen=True)
class BoxPlate:
    name: str
    center: np.ndarray  # (3,) tool frame
    size: np.ndarray  # (3,) full extents along the plate axes (length, width, thickness)
    pitch: float = 0.0  # rotation about the tool y axis (rad)

    @property
    def rotation(self) -> np.ndarray:
        return ry(self.pitch)

    @property
    def half(self) -> np.ndarray:
        return np.asarray(self.size, float) / 2

    def corners(self) -> np.ndarray:
        """(8, 3) corners in the tool frame."""
        s = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)], float)
        return (s * self.half) @ self.rotation.T + np.asarray(self.center, float)

    def contains(self, p: np.ndarray, tol: float = 0.0) -> np.ndarray:
        """Points (N, 3, tool frame) inside the plate (widened by tol)."""
        q = (np.asarray(p, float).reshape(-1, 3) - self.center) @ self.rotation
        return (np.abs(q) <= self.half + tol).all(axis=1)


@dataclass(frozen=True)
class PrismPlate:
    name: str
    poly_xz: np.ndarray  # (M, 2) convex polygon, CCW in x-z
    y0: float
    y1: float

    def vertices(self) -> np.ndarray:
        """(2M, 3): the polygon at y0, then at y1."""
        p = np.asarray(self.poly_xz, float)
        n = len(p)
        return np.concatenate([np.c_[p[:, 0], np.full(n, self.y0), p[:, 1]],
                               np.c_[p[:, 0], np.full(n, self.y1), p[:, 1]]])

    def contains(self, p: np.ndarray, tol: float = 0.0) -> np.ndarray:
        p = np.asarray(p, float).reshape(-1, 3)
        ok = (p[:, 1] >= self.y0 - tol) & (p[:, 1] <= self.y1 + tol)
        return ok & _in_convex(p[:, [0, 2]], np.asarray(self.poly_xz, float), tol)


Plate = BoxPlate | PrismPlate


@dataclass(frozen=True)
class ToolPlates:
    """Plates of one proxy body. `skipped` lists the profile segments left open (the mouth)."""
    plates: tuple[Plate, ...]
    skipped: tuple[tuple[tuple[float, float], tuple[float, float]], ...] = field(default=())

    def __iter__(self):
        return iter(self.plates)

    def __len__(self) -> int:
        return len(self.plates)

    def by_name(self, prefix: str) -> list[Plate]:
        return [p for p in self.plates if p.name.startswith(prefix)]

    def contains(self, p: np.ndarray, tol: float = 0.0) -> np.ndarray:
        p = np.asarray(p, float).reshape(-1, 3)
        out = np.zeros(len(p), bool)
        for pl in self.plates:
            out |= pl.contains(p, tol)
        return out


# ------------------------------------------------------------------ small geometry helpers
def ry(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _area2(p: np.ndarray) -> float:
    return float(np.dot(p[:, 0], np.roll(p[:, 1], -1)) - np.dot(p[:, 1], np.roll(p[:, 0], -1)))


def _ccw(p: np.ndarray) -> np.ndarray:
    return p if _area2(p) >= 0 else p[::-1].copy()


def _in_convex(q: np.ndarray, poly: np.ndarray, tol: float = 0.0) -> np.ndarray:
    poly = _ccw(poly)
    ok = np.ones(len(q), bool)
    for k in range(len(poly)):
        a, b = poly[k], poly[(k + 1) % len(poly)]
        d = b - a
        ln = float(np.hypot(*d))
        if ln < 1e-12:
            continue
        n_in = np.array([-d[1], d[0]]) / ln
        ok &= (q - a) @ n_in >= -tol
    return ok


def _signed_depth(q: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Signed distance of points q (N, 2) into the convex polygon (> 0 inside)."""
    p = _ccw(np.asarray(poly, float))
    d = np.roll(p, -1, axis=0) - p
    ln = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-12)
    n_in = np.stack([-d[:, 1], d[:, 0]], 1) / ln[:, None]
    q = np.asarray(q, float).reshape(-1, 2)
    inside = (q @ n_in.T - (p * n_in).sum(1)[None]).min(1)
    if (inside >= 0).all():
        return inside
    a = p
    t = np.clip(((q[:, None] - a[None]) * d[None]).sum(2) / (ln ** 2)[None], 0, 1)
    c = a[None] + t[..., None] * d[None]
    dist = np.sqrt(((q[:, None] - c) ** 2).sum(2)).min(1)
    return np.where(inside >= 0, inside, -dist)


def _seg(a, b, L_extra: float, thickness: float, outward: np.ndarray, width: float,
         name: str, y: float = 0.0) -> BoxPlate:
    """Plate whose outer face lies on segment a-b (outer side = `outward`), thickness inwards,
    lengthened by L_extra (overlap at the joints)."""
    d = b - a
    L = float(np.hypot(*d))
    mid = (a + b) / 2 - outward * thickness / 2
    return BoxPlate(name, np.array([mid[0], y, mid[1]]),
                    np.array([L + L_extra, width, thickness]), float(np.arctan2(-d[1], d[0])))


def _attach(prof: np.ndarray, q: np.ndarray, tol: float) -> np.ndarray:
    """The profile with a vertex at q: unchanged when a vertex lies within tol of q, else q's
    projection on the nearest segment is inserted (ValueError when that is farther than tol)."""
    if np.hypot(*(prof - q).T).min() <= tol:
        return prof
    n = len(prof)
    best, bk, bp = np.inf, -1, None
    for i in range(n):
        a, b = prof[i], prof[(i + 1) % n]
        d = b - a
        s = float(np.clip(np.dot(q - a, d) / max(float(np.dot(d, d)), 1e-18), 0.0, 1.0))
        pr = a + s * d
        dist = float(np.hypot(*(q - pr)))
        if dist < best:
            best, bk, bp = dist, i, pr
    if best > tol:
        raise ValueError(f"point {tuple(map(float, q))} is {best:.3f} m from the profile "
                         f"(tolerance {tol})")
    return np.insert(prof, bk + 1, bp, axis=0)


def decimate(prof: np.ndarray, min_seg: float, keep: tuple[int, ...] = ()) -> tuple[np.ndarray,
                                                                                    list[int]]:
    """Drop vertices closer than min_seg to the previous kept vertex (never the ones in `keep`;
    the closing segment is checked too). Returns the polygon and the new indices of `keep`."""
    kept: list[int] = []
    for k, p in enumerate(prof):
        if not kept or k in keep or np.hypot(*(p - prof[kept[-1]])) >= min_seg:
            kept.append(k)
    while len(kept) > 3 and np.hypot(*(prof[kept[-1]] - prof[kept[0]])) < min_seg:
        if kept[-1] not in keep:
            kept.pop()
        elif kept[0] not in keep:
            kept.pop(0)
        else:
            break
    return prof[kept].copy(), [kept.index(k) for k in keep]


# ------------------------------------------------------------------ generators
def profile_plates(profile_xz, width: float, mouth, thickness: float = PLATE_THICKNESS,
                   min_seg: float = 0.06, mouth_tol: float = 0.05,
                   sides: bool = True, floor_start=None,
                   front_thickness: float | None = None) -> ToolPlates:
    """Hollow-bucket proxy plates. profile_xz: convex x-z polygon (either orientation);
    mouth = (edge_xz, lip_xz), each within `mouth_tol` of the profile (a vertex, or a point on a
    segment that is inserted as a vertex). The mouth is the shorter of the two boundary paths
    from the edge to the lip; its segments get no plate (the opening). Every other segment gets
    a plate whose outer face lies on the profile line, `thickness` inside it, lengthened by
    `thickness` to close the joints. Side plates: the decimated profile polygon over
    [w/2 - t, w/2] and [-w/2, -w/2 + t] (width = outer width). Vertices closer than `min_seg`
    are merged first (the edge and lip vertices are kept). floor_start (x, z): the plate
    next to the cutting edge (the floor) starts at this point's projection on its segment
    instead of at the edge (a row of teeth: the drawn base edge between them), lengthened
    only at its other end; the side plates keep the whole outline. front_thickness (with
    floor_start): a thinner plate "wall<k>_front" on the same line from the edge to
    `thickness` behind that point (overlapping the floor plate, the same outer face, so no
    seam), `front_thickness` thick inwards: the floor under a row of teeth, as high as the
    teeth."""
    prof = _ccw(np.asarray(profile_xz, float))
    edge, lip = np.asarray(mouth[0], float), np.asarray(mouth[1], float)
    prof = _attach(_attach(prof, edge, mouth_tol), lip, mouth_tol)
    ie = int(np.argmin(np.hypot(*(prof - edge).T)))
    il = int(np.argmin(np.hypot(*(prof - lip).T)))
    if ie == il:
        raise ValueError("cutting edge and lip map to the same profile vertex")
    prof, (ie, il) = decimate(prof, min_seg, keep=(ie, il))
    n = len(prof)

    def path(a: int, b: int) -> list[int]:  # segment start indices a -> b going forward
        out, k = [], a
        while k != b:
            out.append(k)
            k = (k + 1) % n
        return out

    def length(ks: list[int]) -> float:
        return sum(float(np.hypot(*(prof[(k + 1) % n] - prof[k]))) for k in ks)

    pa, pb = path(ie, il), path(il, ie)
    mouth_segs = set(pa if length(pa) <= length(pb) else pb)
    plates, skipped = [], []
    for k in range(n):
        a, b = prof[k], prof[(k + 1) % n]
        if k in mouth_segs:
            skipped.append((tuple(map(float, a)), tuple(map(float, b))))
            continue
        d = b - a
        L = float(np.hypot(*d))
        if L < 1e-9:
            continue
        outward = np.array([d[1], -d[0]]) / L  # CCW polygon
        if floor_start is not None and ie in (k, (k + 1) % n):  # the floor: from floor_start
            u = d / L
            f = np.asarray(floor_start, float)
            s0 = float(np.clip((f - a) @ u, 0.0, L))
            e_pt = a if k == ie else b  # the cutting edge end
            if k == ie:  # edge -> b
                a2, b2 = a + u * s0, b + u * thickness / 2
                front = (e_pt, a + u * min(s0 + thickness, L))
            else:  # a -> edge
                a2, b2 = a - u * thickness / 2, a + u * s0
                front = (a + u * max(s0 - thickness, 0.0), e_pt)
            plates.append(_seg(a2, b2, 0.0, thickness, outward, width, f"wall{k}"))
            if front_thickness is not None and front_thickness > 0:
                plates.append(_seg(front[0], front[1], 0.0, front_thickness, outward, width,
                                   f"wall{k}_front"))
            continue
        plates.append(_seg(a, b, thickness, thickness, outward, width, f"wall{k}"))
    if sides:
        w = width / 2
        plates.append(PrismPlate("side_neg", prof.copy(), -w, -w + thickness))
        plates.append(PrismPlate("side_pos", prof.copy(), w - thickness, w))
    return ToolPlates(tuple(plates), tuple(skipped))


def bucket_plates(geom, thickness: float = PLATE_THICKNESS, min_seg: float = 0.06,
                  mouth_tol: float = 0.05) -> ToolPlates:
    """`profile_plates` of a `BucketGeometry` on its `plate_profile_xz` (`plate_outline_xz`,
    else the visible shell, else profile_xz); mouth = `plate_mouth_xz` (edge_xz -> lip_xz, or
    the plate lip of the backhoe buckets). With a `tooth_base_xz` (a row of teeth), the floor
    plate starts at the base edge between the teeth (`floor_start`); in front of it a plate
    on the same line only as thick as the teeth reach inside it (`front_thickness`), and one
    prism per drawn tooth (`tooth_plates_xz`, named "tooth<k>")."""
    prof = getattr(geom, "plate_profile_xz", None) or geom.profile_xz
    mouth = getattr(geom, "plate_mouth_xz", None) or (geom.edge_xz, geom.lip_xz)
    base = getattr(geom, "tooth_base_xz", None)
    teeth = getattr(geom, "tooth_plates_xz", ()) if base is not None else ()
    front = _teeth_height(prof, mouth, teeth, thickness) if teeth else None
    tp = profile_plates(prof, geom.width, mouth, thickness, min_seg, mouth_tol,
                        floor_start=base if teeth else None, front_thickness=front)
    if not teeth:
        return tp
    extra = tuple(PrismPlate(f"tooth{k}", np.asarray(poly, float), y0, y1)
                  for k, (poly, y0, y1) in enumerate(teeth))
    return ToolPlates(tp.plates + extra, tp.skipped)


def _teeth_height(profile_xz, mouth, teeth, thickness: float) -> float:
    """How far the drawn teeth reach inside the outline's floor line (from the cutting edge
    to its neighbour vertex farther from the mouth's lip): the largest distance of a tooth
    vertex from it inwards, clipped to [0.01, thickness]."""
    p = _ccw(np.asarray(profile_xz, float))
    e, lip = np.asarray(mouth[0], float), np.asarray(mouth[1], float)
    ie = int(np.argmin(np.hypot(*(p - e).T)))
    nb = max((p[ie - 1], p[(ie + 1) % len(p)]), key=lambda q: float(np.hypot(*(q - lip))))
    a, b = (p[ie], nb) if np.array_equal(nb, p[(ie + 1) % len(p)]) else (nb, p[ie])
    d = b - a
    n_in = np.array([-d[1], d[0]]) / float(np.hypot(*d))
    v = np.vstack([np.asarray(poly, float) for poly, _, _ in teeth])
    return float(np.clip(((v - a) @ n_in).max(), 0.01, thickness))


def blade_front(edge_xz, lip_xz, n_chord: int = 1, sagitta: float = 0.0,
                front=(1.0, 0.0)) -> tuple[np.ndarray, np.ndarray]:
    """Moldboard front line from the cutting edge to the top: (n_chord + 1, 2) points bowed
    back (against `front`) by `sagitta` at mid height (parabola), and the chord's unit front
    normal."""
    a, b = np.asarray(edge_xz, float), np.asarray(lip_xz, float)
    d = b - a
    L = float(np.hypot(*d))
    if L < 1e-9:
        raise ValueError("blade edge and top coincide")
    nf = np.array([d[1], -d[0]]) / L
    if np.dot(nf, np.asarray(front, float)) < 0:
        nf = -nf
    s = np.linspace(0.0, 1.0, max(1, int(n_chord)) + 1)
    pts = a + s[:, None] * d - (sagitta * 4 * s * (1 - s))[:, None] * nf
    return pts, nf


def blade_plates(edge_xz, lip_xz, width: float, thickness: float = 0.05, n_chord: int = 1,
                 sagitta: float = 0.0, end_depth: float = 0.0,
                 front=(1.0, 0.0)) -> ToolPlates:
    """Dozer blade proxy: `n_chord` plates along the moldboard front line (edge -> top, bowed
    back by `sagitta`), front face on the line, thickness behind, full width. With
    end_depth > 0, two end plates at y = +-(w/2 - t/2) (thickness t): the region between the
    front line and the chord pushed forward by end_depth (keeps the load from slipping past the
    blade ends)."""
    pts, nf = blade_front(edge_xz, lip_xz, n_chord, sagitta, front)
    plates = []
    for k in range(len(pts) - 1):
        a, b = pts[k], pts[k + 1]
        d = b - a
        L = float(np.hypot(*d))
        n_seg = np.array([d[1], -d[0]]) / L
        if np.dot(n_seg, nf) < 0:
            n_seg = -n_seg
        ext = thickness if len(pts) > 2 else 0.0
        plates.append(_seg(a, b, ext, thickness, n_seg, width, f"moldboard{k}"))
    if end_depth > 0:
        poly = _ccw(np.vstack([pts, pts[-1] + end_depth * nf, pts[0] + end_depth * nf]))
        w = width / 2
        plates.append(PrismPlate("end_neg", poly, -w, -w + thickness))
        plates.append(PrismPlate("end_pos", poly, w - thickness, w))
    return ToolPlates(tuple(plates))


def blade_face_plates(face_xz, width: float, thickness: float = PLATE_THICKNESS,
                      ends: bool = True, front=(1.0, 0.0), tol: float = 0.03) -> ToolPlates:
    """Dozer blade proxy on the drawn moldboard face (`BucketGeometry.blade_face_xz`, a
    polyline from the cutting edge to the top). The face is simplified to within `tol`
    (Douglas-Peucker; cad_dozer: 3 segments, all joints concave), then a convex vertex next
    to a segment shorter than the thickness is dropped (the chord lies behind it). One plate
    per segment, front face on the segment, thickness behind it, full width, lengthened by
    the thickness (t/2 at each end) as the chord plates of `blade_plates`: the plates overlap
    behind the concave joints, and the lowest one reaches t/2 below the cutting edge. With
    `ends`, two end plates at the blade ends, y in +-[w/2 - t, w/2]: the convex hull of the
    face and of the face moved back by the thickness (the drawn end plates of cad_dozer
    cover it; nothing reaches in front of the face's chord). Above the cutting edge the
    moldboard lies at most about `tol` in front of the drawn face (the chords of the concave
    face). On the GPU (cad_dozer `cut`, 2026-12-19) a plate per 1 cm-accurate segment (8,
    not lengthened, or mitred prisms) let particles through the joints in the hollow of the
    face and leave a trail behind the blade; 3 lengthened plates did not."""
    raw = np.asarray(face_xz, float)
    if len(raw) < 2:
        raise ValueError("blade face needs >= 2 points")
    d = raw[-1] - raw[0]
    nf = np.array([d[1], -d[0]]) / float(np.hypot(*d))
    if np.dot(nf, np.asarray(front, float)) < 0:
        nf = -nf

    def normal(a, b):
        dd = b - a
        n = np.array([dd[1], -dd[0]]) / float(np.hypot(*dd))
        return n if np.dot(n, nf) >= 0 else -n

    pts = raw[np.r_[True, np.hypot(*np.diff(raw, axis=0).T) > 1e-9]]
    if tol > 0 and len(pts) > 2:
        pts = np.asarray(simplify_open(pts, tol), float)
    changed = True
    while changed and len(pts) > 2:  # drop convex vertices next to a short segment
        changed = False
        for k in range(1, len(pts) - 1):
            a, v, b = pts[k - 1], pts[k], pts[k + 1]
            short = min(np.hypot(*(v - a)), np.hypot(*(b - v))) < thickness
            if short and np.dot(v - a, normal(a, b)) > 0:  # v in front of the chord a-b
                pts = np.delete(pts, k, axis=0)
                changed = True
                break
    plates = [_seg(pts[k], pts[k + 1], thickness, thickness, normal(pts[k], pts[k + 1]),
                   width, f"moldboard{k}") for k in range(len(pts) - 1)]
    if ends:
        poly = _ccw(convex_hull(np.vstack([raw, raw - thickness * nf])))
        w = width / 2
        plates.append(PrismPlate("end_neg", poly, -w, -w + thickness))
        plates.append(PrismPlate("end_pos", poly, w - thickness, w))
    return ToolPlates(tuple(plates))


def simplify_open(p: np.ndarray, tol: float) -> np.ndarray:
    """Douglas-Peucker on an open polyline (the end points are kept)."""
    p = np.asarray(p, float)
    if len(p) < 3:
        return p
    a, b = p[0], p[-1]
    d = b - a
    L = max(float(np.hypot(*d)), 1e-12)
    dist = np.abs(d[0] * (p[:, 1] - a[1]) - d[1] * (p[:, 0] - a[0])) / L
    k = int(np.argmax(dist))
    if dist[k] <= tol:
        return np.vstack([a, b])
    return np.vstack([simplify_open(p[:k + 1], tol)[:-1], simplify_open(p[k:], tol)])


def convex_hull(points) -> np.ndarray:
    """Convex hull (CCW) of 2-D points (monotone chain), for the plate polygons."""
    p = np.unique(np.asarray(points, float), axis=0)
    if len(p) < 3:
        return p

    def half(q):
        h: list[np.ndarray] = []
        for r in q:
            while len(h) > 1 and ((h[-1][0] - h[-2][0]) * (r[1] - h[-2][1])
                                  - (h[-1][1] - h[-2][1]) * (r[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(r)
        return h
    lo, hi = half(p), half(p[::-1])
    return np.asarray(lo[:-1] + hi[:-1])


def bed_plates(box, side_h: float = 1.0, front_h: float = 1.5, tailgate_h: float | None = None,
               thickness: float = 0.05, tailgate: bool = True) -> ToolPlates:
    """Dump-truck bed proxy. box = ((x0, x1), (y0, y1), floor_z) of the inner floor in the bed
    frame; x0 is the rear (hinge / tailgate side, cad_truck), x1 the front (cab side). Inner
    faces on the box: floor (top at floor_z), front wall at x1 (front_h high), side walls at
    y0 / y1 (side_h), tailgate at x0 (tailgate_h, default side_h; named "tailgate" so the caller
    can open or drop it while tipping). Walls are lengthened by the thickness to close the
    corners."""
    (x0, x1), (y0, y1), fz = box
    t = thickness
    cx, cy, L, W = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    B = BoxPlate
    plates = [B("floor", np.array([cx, cy, fz - t / 2]), np.array([L + 2 * t, W + 2 * t, t])),
              B("front", np.array([x1 + t / 2, cy, fz + front_h / 2]),
                np.array([t, W + 2 * t, front_h])),
              B("side_neg", np.array([cx, y0 - t / 2, fz + side_h / 2]),
                np.array([L + 2 * t, t, side_h])),
              B("side_pos", np.array([cx, y1 + t / 2, fz + side_h / 2]),
                np.array([L + 2 * t, t, side_h]))]
    if tailgate:
        th = side_h if tailgate_h is None else tailgate_h
        plates.append(B("tailgate", np.array([x0 - t / 2, cy, fz + th / 2]),
                        np.array([t, W + 2 * t, th])))
    return ToolPlates(tuple(plates))


# ------------------------------------------------------------------ proxy velocity
def rotvec(R: np.ndarray) -> np.ndarray:
    """Rotation vector (axis * angle, angle in [0, pi]) of a rotation matrix."""
    R = np.asarray(R, float)
    c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    ang = float(np.arccos(c))
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2.0
    s = float(np.linalg.norm(v))  # = sin(ang)
    if ang < 1e-6:
        return v  # first order
    if np.pi - ang > 1e-4:
        return v * (ang / s)
    # near pi: axis from the symmetric part (R = 2 a a^T - I)
    M = (R + np.eye(3)) / 2.0
    k = int(np.argmax(np.diag(M)))
    a = M[:, k] / np.sqrt(max(M[k, k], 1e-18))
    if np.dot(a, v) < 0:
        a = -a
    return a * ang


def proxy_twist(T_a: np.ndarray, T_b: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """Velocity that takes the proxy from pose T_a to T_b (4x4, world) in dt: linear velocity of
    the body origin in the world frame and angular velocity in the body frame (R_a^T w_world),
    the order of a free joint's dofs ([v_world, w_body], measured on Genesis 1.5.0, see the
    plan)."""
    T_a, T_b = np.asarray(T_a, float), np.asarray(T_b, float)
    v = (T_b[:3, 3] - T_a[:3, 3]) / dt
    w_world = rotvec(T_b[:3, :3] @ T_a[:3, :3].T) / dt
    return v, T_a[:3, :3].T @ w_world


def tailgate_plate(box, height: float = 1.0, t: float = 0.05) -> BoxPlate:
    """Tailgate of a truck bed (`box`: as in `bed_plates`) in its own frame: the origin on the hinge
    along its top edge, the plate hanging down."""
    y0, y1 = box[1]
    return BoxPlate("tailgate", np.array([0.0, (y0 + y1) / 2, -height / 2]),
                    np.array([t, y1 - y0 + 2 * t, height]))


def tailgate_T(bed_T: np.ndarray, box, height: float = 1.0, t: float = 0.05) -> np.ndarray:
    """World pose of `tailgate_plate` on a bed at `bed_T`: it hangs plumb, closed on a level bed, and
    swings open (outwards, never into the bed) as the bed tips."""
    x0, fz = box[0][0], box[2]
    d = bed_T[:3, :3].T @ np.array([0.0, 0.0, -1.0])  # world down in the bed frame
    phi = float(np.clip(np.arctan2(-d[0], -d[2]), 0.0, 1.4))
    H = np.eye(4)
    c, s = np.cos(phi), np.sin(phi)
    H[:3, :3] = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    H[:3, 3] = (x0 - t / 2, 0.0, fz + height)
    return bed_T @ H


def orthonormalize(R: np.ndarray) -> np.ndarray:
    """Nearest rotation matrix (polar decomposition, SVD) of a nearly orthonormal R, e.g. one
    built from a float32 quaternion that is not exactly unit."""
    U, _, Vt = np.linalg.svd(np.asarray(R, float))
    Q = U @ Vt
    if np.linalg.det(Q) < 0:
        U[:, -1] *= -1
        Q = U @ Vt
    return Q


def extrapolate_pose(T_prev: np.ndarray, T_now: np.ndarray) -> np.ndarray:
    """Pose one step after T_now with the twist of T_prev -> T_now (4x4, world): the world-frame
    increment D = T_now T_prev^-1 applied once more (rotation re-orthonormalized). With
    `proxy_twist(T_now, extrapolate_pose(T_prev, T_now), dt)` a proxy keeps the last velocity of
    a tool whose next pose is not known before the step (a simulated machine)."""
    Ta, Tb = np.asarray(T_prev, float), np.asarray(T_now, float)
    Ra, Rb = orthonormalize(Ta[:3, :3]), orthonormalize(Tb[:3, :3])
    out = np.eye(4)
    out[:3, :3] = orthonormalize(Rb @ Ra.T @ Rb)
    out[:3, 3] = 2.0 * Tb[:3, 3] - Ta[:3, 3]
    return out


def quat_wxyz(R: np.ndarray) -> np.ndarray:
    """Unit quaternion (w, x, y, z), w >= 0, of a rotation matrix."""
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        q = np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
                      (R[1, 0] - R[0, 1]) / s])
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s,
                      (R[0, 2] + R[2, 0]) / s])
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s,
                      (R[1, 2] + R[2, 1]) / s])
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s,
                      (R[1, 2] + R[2, 1]) / s, 0.25 * s])
    q /= np.linalg.norm(q)
    return -q if q[0] < 0 else q


__all__ = ["PLATE_THICKNESS", "BoxPlate", "Plate", "PrismPlate", "ToolPlates", "bed_plates",
           "blade_face_plates", "blade_front", "blade_plates", "bucket_plates", "convex_hull",
           "decimate", "extrapolate_pose", "orthonormalize", "profile_plates", "proxy_twist",
           "quat_wxyz", "rotvec", "ry", "simplify_open", "tailgate_T", "tailgate_plate"]
