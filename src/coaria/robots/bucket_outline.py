"""Inner outline of a bucket (side view, x-z), for drawing the payload inside the plates.

`BucketGeometry.profile_xz` is the outer envelope (the convex hull of the tool mesh, or the
outer faces of the generic bucket's plates): it gives the ledger its capacity. A payload drawn
on it lies on the outer skin of the bucket and shows through the back and the floor plates
(user report, 2026-12-09). `inner_outline` casts rays from inside the envelope against the
plates' side-view segments and keeps the first hit, a small margin inside; where a ray meets
no plate (the opening) the envelope is kept. Display only: the ledger keeps `profile_xz`.

The outer outline of the particle collision plates is built on the inner outline too
(`plate_outline_on_inner`, `plate_outline_with_mouth`; `BucketGeometry.plate_outline_xz`):
the plates' inner faces on it, so particles held by them are drawn inside the bucket.

Pure NumPy (the caller cuts the mesh into segments, e.g. `mesh_segments`).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from coaria.terrain.tool_plates import PLATE_THICKNESS
from coaria.terrain.tool_plates import simplify_open as _simplify_open


def _turn(o: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    """z of (a - o) x (b - o): > 0 when o -> a -> b turns counter-clockwise."""
    return float((a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]))


def _convex_chain(pts: np.ndarray) -> list[np.ndarray]:
    """Keep only the points of an x-monotone sequence where the path turns left."""
    chain: list[np.ndarray] = []
    for q in pts:
        while len(chain) > 1 and _turn(chain[-2], chain[-1], q) <= 0.0:
            del chain[-1]
        chain.append(q)
    return chain


def convex_hull_2d(points: np.ndarray) -> np.ndarray:
    """Convex hull of 2-D points, counter-clockwise, without collinear vertices.

    Andrew's monotone-chain algorithm (A. M. Andrew, "Another efficient algorithm for
    convex hulls in two dimensions", Information Processing Letters
    9(5):216-219, 1979, doi:10.1016/0020-0190(79)90072-3).
    Points are rounded to 0.1 mm first. Only the lowest and highest point of each x
    column can be a hull vertex, so the two chains are built from those alone.
    Fewer than three distinct points are returned sorted by (x, y).
    """
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 2:
        raise ValueError(f"convex_hull_2d expects (N, 2) points, got shape {pts.shape}")
    uniq = np.unique(np.round(pts, 4), axis=0)
    if len(uniq) < 3:
        return uniq
    # np.unique sorts by x, then y: the first/last row of each x column is its min/max y.
    first = np.r_[True, uniq[1:, 0] != uniq[:-1, 0]]
    last = np.r_[uniq[1:, 0] != uniq[:-1, 0], True]
    ring = _convex_chain(uniq[first]) + _convex_chain(uniq[last][::-1])
    # The chains meet at the leftmost and rightmost columns: drop the repeated joints.
    hull = [ring[0]] + [p for p, q in zip(ring[1:], ring) if not np.array_equal(p, q)]
    if len(hull) > 1 and np.array_equal(hull[-1], hull[0]):
        hull.pop()
    return np.asarray(hull)


def _ray_hits(c: np.ndarray, d: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Distance along each ray c + t d (d: (R, 2) unit) to the nearest segment a-b (S, 2);
    inf where none is hit."""
    e = b - a  # (S, 2)
    w = a - c  # (S, 2)
    den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]  # (R, S)
    ok = np.abs(den) > 1e-12
    den = np.where(ok, den, 1.0)
    t = (w[None, :, 0] * e[None, :, 1] - w[None, :, 1] * e[None, :, 0]) / den
    s = (w[None, :, 0] * d[:, None, 1] - w[None, :, 1] * d[:, None, 0]) / den
    hit = ok & (t > 1e-9) & (s >= -1e-9) & (s <= 1 + 1e-9)
    return np.where(hit, t, np.inf).min(axis=1)


def _simplify(p: np.ndarray, tol: float) -> np.ndarray:
    """Drop vertices of the closed polygon closer than `tol` to the chord of their
    neighbours (repeated until none)."""
    p = np.asarray(p, float)
    while len(p) > 3:
        a, b = np.roll(p, 1, axis=0), np.roll(p, -1, axis=0)
        ab = b - a
        L = np.maximum(np.hypot(ab[:, 0], ab[:, 1]), 1e-12)
        dist = np.abs(ab[:, 0] * (p[:, 1] - a[:, 1]) - ab[:, 1] * (p[:, 0] - a[:, 0])) / L
        k = int(np.argmin(dist))
        if dist[k] >= tol:
            break
        p = np.delete(p, k, axis=0)
    return p


def tool_inner_outline(mesh_or_path, envelope, edge_xz, lip_xz, half_width: float,
                       rpy=(0.0, 0.0, 0.0), offset=(0.0, 0.0, 0.0)):
    """`inner_outline` of a tool mesh as a tuple of points, or None without trimesh / with a
    mesh that gives no section (the caller then draws on the envelope as before)."""
    try:
        seg = mesh_segments(mesh_or_path, half_width, rpy, offset)
    except ImportError:
        return None
    if len(seg) == 0:
        return None
    return tuple(map(tuple, inner_outline(seg, envelope, edge_xz, lip_xz).tolist()))


def inner_outline(segments, envelope, edge_xz, lip_xz, margin: float = 0.01,
                  n_rays: int = 240, tol: float = 0.004) -> np.ndarray:
    """Inner side-view outline (counter-clockwise like `profile_xz`).

    segments: plate segments in x-z, (S, 2, 2), or a list of such arrays, one per section of
    the tool mesh between the side plates. envelope: the outer outline (profile_xz). Rays
    from the centroid of the envelope stop at the first plate, or at the envelope where they
    meet no plate before it (the opening), and are pulled in by `margin`. With several
    sections a plate counts at the nearest distance that at least half of them reach (a
    bracket or a cross member cut by only some sections is not a wall of the interior).
    edge_xz / lip_xz are not forced in (`opening_corners` gives the outline's own corners
    for drawing), so the outline keeps to the top of a thick cutting edge."""
    env = np.asarray(envelope, float)
    slices = [np.asarray(q, float).reshape(-1, 2, 2) for q in
              (segments if isinstance(segments, (list, tuple)) else [segments])]
    slices = [q for q in slices if len(q)]
    x, z = env[:, 0], env[:, 1]
    cross = x * np.roll(z, -1) - np.roll(x, -1) * z
    area = 0.5 * cross.sum()
    c = np.array([((x + np.roll(x, -1)) * cross).sum(), ((z + np.roll(z, -1)) * cross).sum()])
    c /= 6.0 * area
    ang = np.linspace(-np.pi, np.pi, n_rays, endpoint=False)
    d = np.stack([np.cos(ang), np.sin(ang)], 1)
    t_env = _ray_hits(c, d, env, np.roll(env, -1, axis=0))
    t_env = np.where(np.isfinite(t_env), t_env, 0.0)
    if slices:
        hits = np.sort(np.stack([_ray_hits(c, d, q[:, 0], q[:, 1]) for q in slices]), axis=0)
        t_seg = hits[(len(slices) - 1) // 2]  # reached by at least half of the sections
    else:
        t_seg = np.full(n_rays, np.inf)
    plate = t_seg < t_env
    # the margin also off the envelope: where no plate counts (e.g. tooth adapters cut by
    # few sections) the envelope is the outer skin of the bucket
    t = np.maximum(np.where(plate, t_seg, t_env) - margin, 0.0)
    pts = c + d * t[:, None]
    return _simplify(pts, tol)


def opening_corners(inner, edge_xz, lip_xz) -> tuple[tuple[float, float], tuple[float, float]]:
    """The vertices of the inner outline nearest to the cutting edge and to the lip: the
    opening corners to draw with (the ledger's own are on the outer envelope)."""
    p = np.asarray(inner, float)
    e = p[int(np.argmin(np.linalg.norm(p - np.asarray(edge_xz, float), axis=1)))]
    q = p[int(np.argmin(np.linalg.norm(p - np.asarray(lip_xz, float), axis=1)))]
    return (float(e[0]), float(e[1])), (float(q[0]), float(q[1]))


def offset_segments(profile, thickness: float, skip_edges=()) -> np.ndarray:
    """Inner faces of plates of `thickness` laid inside the outline `profile` (CCW) along
    each edge except `skip_edges` (indices k of edges k -> k+1, e.g. the opening)."""
    p = np.asarray(profile, float)
    out = []
    n = len(p)
    for k in range(n):
        if k in skip_edges:
            continue
        a, b = p[k], p[(k + 1) % n]
        dd = b - a
        L = float(np.hypot(*dd))
        if L < 1e-6:
            continue
        inward = np.array([-dd[1], dd[0]]) / L  # left of a CCW edge
        out.append([a + inward * thickness, b + inward * thickness])
    return np.asarray(out, float).reshape(-1, 2, 2)


def mesh_segments(mesh_or_path, half_width: float, rpy=(0.0, 0.0, 0.0),
                  offset=(0.0, 0.0, 0.0), frac: float = 0.7, n: int = 7) -> list[np.ndarray]:
    """Side-view segments of a tool mesh (rotated by `rpy`, then shifted by `offset`, as the
    envelope was made), one (S, 2, 2) array per section: n planes y in +-frac half_width
    (between the side plates, so the side plates themselves are not cut)."""
    import trimesh  # optional dependency (sim extra); geometry only
    m = mesh_or_path
    if isinstance(m, (str, Path)):
        m = trimesh.load(m, force="mesh")
    if any(rpy) or any(offset):
        from coaria.robots.kinematics import rpy_matrix
        R = np.eye(4)
        R[:3, :3] = rpy_matrix(*rpy)
        R[:3, 3] = offset
        m = m.copy()
        m.apply_transform(R)
    out = []
    for y in np.linspace(-frac * half_width, frac * half_width, n):
        s = m.section(plane_origin=[0.0, y, 0.0], plane_normal=[0.0, 1.0, 0.0])
        if s is None:
            continue
        seg = [np.stack([q[:-1], q[1:]], 1) for q in
               (np.asarray(e)[:, [0, 2]] for e in s.discrete) if len(q) > 1]
        if seg:
            out.append(np.concatenate(seg).astype(float))
    return out


def _grow_hull(inner_xz, thickness: float) -> np.ndarray:
    """Convex hull of `inner_xz` with every edge pushed out by `thickness` along its outward
    normal (CCW), corners mitred."""
    h = convex_hull_2d(np.asarray(inner_xz, float))
    n = len(h)
    lines = []
    for k in range(n):  # each edge pushed out along its outward normal (CCW)
        d = h[(k + 1) % n] - h[k]
        d = d / np.hypot(*d)
        lines.append((h[k] + np.array([d[1], -d[0]]) * thickness, d))
    grown = []
    for k in range(n):  # mitred corners: intersection of consecutive pushed-out edges
        (a1, d1), (a2, d2) = lines[k - 1], lines[k]
        den = d1[0] * d2[1] - d1[1] * d2[0]
        w = a2 - a1
        grown.append(a2 if abs(den) < 1e-12 else a1 + d1 * (w[0] * d2[1] - w[1] * d2[0]) / den)
    return np.asarray(grown)


def _clip_half_plane(p, a, n_in) -> np.ndarray:
    """The part of polygon `p` (any simple polygon) on the side (q - a) . n_in >= 0 of the
    line through `a` (Sutherland-Hodgman, one clip line)."""
    p = np.asarray(p, float)
    a, n_in = np.asarray(a, float), np.asarray(n_in, float)
    f = (p - a) @ n_in
    out = []
    for i in range(len(p)):
        j = i - 1
        if (f[i] >= 0) != (f[j] >= 0):
            out.append(p[j] + (p[i] - p[j]) * (f[j] / (f[j] - f[i])))
        if f[i] >= 0:
            out.append(p[i])
    if len(out) < 3:
        raise ValueError("the polygon lies behind the clip line")
    return np.asarray(out)


def _clip_convex(subject: np.ndarray, clipper: np.ndarray) -> np.ndarray:
    """Intersection of two convex CCW polygons (Sutherland-Hodgman clipping)."""
    out = np.asarray(subject, float)
    c = np.asarray(clipper, float)
    for k in range(len(c)):
        a, b = c[k], c[(k + 1) % len(c)]
        e = b - a
        side = (e[0] * (out[:, 1] - a[1]) - e[1] * (out[:, 0] - a[0])) >= -1e-12
        nxt = []
        for i in range(len(out)):
            p, q = out[i - 1], out[i]
            if side[i] != side[i - 1]:  # the edge p -> q crosses the clip line
                d = q - p
                s = (e[0] * (a[1] - p[1]) - e[1] * (a[0] - p[0])) / (e[0] * d[1] - e[1] * d[0])
                nxt.append(p + s * d)
            if side[i]:
                nxt.append(q)
        if len(nxt) < 3:
            raise ValueError("convex polygons do not overlap")
        out = np.asarray(nxt)
    return out


def _drop_short_edges(p: np.ndarray, min_seg: float, keep: tuple[int, ...]) -> np.ndarray:
    """Remove vertices of a convex polygon until no edge is shorter than `min_seg` (the
    `keep` vertices stay): of the two ends of a short edge, the one nearest to the chord of
    its neighbours. A convex polygon only shrinks (by that distance), so plates on it stay
    inside; `tool_plates.decimate` would drop the later end whatever the cost."""
    pts = [np.asarray(q, float) for q in p]
    kept = [any(np.array_equal(q, p[k]) for k in keep) for q in pts]

    def cut(i: int) -> float:  # how far the outline moves in when vertex i goes
        a, b, q = pts[i - 1], pts[(i + 1) % len(pts)], pts[i]
        d = b - a
        return abs(d[0] * (q[1] - a[1]) - d[1] * (q[0] - a[0])) / max(float(np.hypot(*d)), 1e-12)

    while len(pts) > 3:
        cand = []
        for i in range(len(pts)):
            j = (i + 1) % len(pts)
            if np.hypot(*(pts[j] - pts[i])) < min_seg:
                cand += [(cut(k), k) for k in (i, j) if not kept[k]]
        if not cand:
            break
        k = min(cand)[1]
        del pts[k], kept[k]
    return np.asarray(pts)


def plate_outline_on_inner(inner_xz, outer_xz, edge_xz, lip_xz,
                           thickness: float = PLATE_THICKNESS,
                           min_seg: float = 0.06) -> tuple[tuple[float, float], ...]:
    """Outer outline of collision plates (`thickness` thick, laid inwards) whose inner faces
    lie on the convex hull of the inner outline `inner_xz` (`BucketGeometry.inner_profile_xz`:
    the plates' inner faces at mid-width, 1 cm inside them), clipped to `outer_xz` (the
    visible shell) so no plate reaches past it: where the drawn steel is thinner than
    `thickness` (the floor of cad_wl) the plate keeps its outer face on the shell and its inner
    face stays above the drawn one. The opening corners of the shell are kept, so the cutting
    edge and the lip stay on the outline (their nearest vertices are kept when edges shorter
    than `min_seg`, the `tool_plates.bucket_plates` decimation length, are removed)."""
    grown = _grow_hull(inner_xz, thickness)
    out = convex_hull_2d(_clip_convex(grown, convex_hull_2d(np.asarray(outer_xz))))
    keep = tuple(int(np.argmin(np.hypot(*(out - np.asarray(q, float)).T)))
                 for q in (edge_xz, lip_xz))
    out = _drop_short_edges(out, min_seg, keep)
    return tuple((float(x), float(z)) for x, z in out)


def plate_outline_with_mouth(inner_xz, outer_xz, edge_xz, mouth_lip_xz, envelope_xz=None,
                             thickness: float = PLATE_THICKNESS, min_seg: float = 0.06,
                             margin: float = 0.01
                             ) -> tuple[tuple[tuple[float, float], ...], tuple[float, float]]:
    """`plate_outline_on_inner` for a bucket whose `lip_xz` is not the top of its cavity and
    whose cutting edge is a row of teeth: (outline, plate lip).

    The backhoe buckets (cad_backhoe, cad_backhoe20): lip_xz lies on the hull over the pin
    bosses (or the side plates) above the top plate, and the tooth tips lie below the hull of
    the drawn floor. Where the rays of `inner_outline` met no plate (past the top plate's front
    edge, between the teeth) the inner outline is the envelope `envelope_xz` (default
    `outer_xz`) pulled in by `margin`; those points are not walls and are left out, and so are
    the points in front of the opening line from the cutting edge through `mouth_lip_xz` (the
    front edge of the top plate). The other points' hull is pushed out by `thickness`, closed
    with the cutting edge and `mouth_lip_xz`, and clipped to `outer_xz` and to the opening
    line: the floor plate runs from the tooth tips straight to the floor's back corner (the
    teeth stay on the plates and still cut; behind them its inner face is near the drawn
    floor), the ceiling plate is not tilted up to the hull. The plate lip is the outline's
    corner on the opening line farthest from the edge (where the ceiling plate meets it);
    `BucketGeometry.plate_lip_xz`."""
    e = np.asarray(edge_xz, float)
    q = np.asarray(mouth_lip_xz, float)
    t = (q - e) / np.hypot(*(q - e))
    inner = np.asarray(inner_xz, float)
    n_in = np.array([-t[1], t[0]])  # towards the cavity
    if (inner.mean(0) - e) @ n_in < 0:
        n_in = -n_in
    env = convex_hull_2d(np.asarray(outer_xz if envelope_xz is None else envelope_xz, float))
    # wall points: deeper than 1.5 * margin inside the envelope. This is a distance test, not
    # the ray-hit flag (inner_outline does not return it): a real wall whose inner face lies
    # within 1.5 * margin of the envelope (steel drawn thinner than 0.5 cm on the hull) is
    # dropped too, and the plate hull then cuts into the cavity there instead of following
    # that wall. Conservative (the plates move inwards, never out through the drawn steel);
    # cad_backhoe / cad_backhoe20 (2026-12-19): the dropped points lie 0.3-1.0 cm inside the
    # envelope, the kept ones >= 3.2 cm, so no wall is dropped there.
    wall = (_depth_in(inner, env) > 1.5 * margin) & ((inner - e) @ n_in > -1e-6)
    if wall.sum() < 3:
        raise ValueError("the inner outline has fewer than 3 wall points behind the opening")
    grown = convex_hull_2d(np.vstack([_grow_hull(inner[wall], thickness), e, q]))
    out = _clip_convex(grown, convex_hull_2d(np.asarray(outer_xz, float)))
    out = convex_hull_2d(_clip_half_plane(out, e, n_in))
    on_line = np.abs((out - e) @ n_in) < 1e-3
    s = np.where(on_line, (out - e) @ t, -np.inf)
    ie = int(np.argmin(np.hypot(*(out - e).T)))
    il = int(np.argmax(s))
    if il == ie or not np.isfinite(s[il]):
        raise ValueError("no plate lip on the opening line")
    lip = out[il].copy()
    out = _drop_short_edges(out, min_seg, (ie, il))
    return tuple((float(x), float(z)) for x, z in out), (float(lip[0]), float(lip[1]))


def _load_mesh(mesh_or_path, rpy=(0.0, 0.0, 0.0)):
    import trimesh  # optional dependency (sim extra); geometry only
    m = mesh_or_path
    if isinstance(m, (str, Path)):
        m = trimesh.load(m, force="mesh")
    if any(rpy):
        from coaria.robots.kinematics import rpy_matrix
        R = np.eye(4)
        R[:3, :3] = rpy_matrix(*rpy)
        m = m.copy()
        m.apply_transform(R)
    return m


def _section_paths(m, y: float) -> list[np.ndarray]:
    s = m.section(plane_origin=[0.0, y, 0.0], plane_normal=[0.0, 1.0, 0.0])
    if s is None:
        return []
    return [np.asarray(e)[:, [0, 2]] for e in s.discrete if len(e) > 1]


def tooth_row(mesh_or_path, edge_xz, toward_xz, half_width: float, rpy=(0.0, 0.0, 0.0),
              step: float = 0.005, gap_depth: float = 0.03, back: float = 0.03
              ) -> tuple[tuple[float, float], tuple] | None:
    """The base edge between the teeth and the side view of each tooth of a bucket whose
    cutting edge is a row of teeth: (base_edge_xz, ((poly_xz, y0, y1), ...)), or None when the
    sections find no gap (a plain cutting edge).

    Forward f = unit(edge_xz - toward_xz) (along the floor, towards the tooth tips edge_xz).
    The mesh is cut every `step` across |y| < half_width; a section whose most forward point
    (along f) lies more than `gap_depth` behind the tooth tips is a gap. The base edge is that
    most forward point of the gap section with the median reach (the base edge is straight
    across, so the median avoids the side plates' front edges and a tooth's flank). The
    other sections, in runs of consecutive y, are the teeth: each tooth plate is the convex
    hull of the tooth's vertices in front of the base edge, with copies moved back by `back`
    (the plate reaches into the base edge, no seam with the floor plate), over the y extent
    of those vertices less 1 mm each side."""
    m = _load_mesh(mesh_or_path, rpy)
    e = np.asarray(edge_xz, float)
    f = e - np.asarray(toward_xz, float)
    f /= np.hypot(*f)
    ys = np.arange(-half_width + step / 2, half_width, step)
    reach = np.full(len(ys), np.nan)
    front = np.zeros((len(ys), 2))
    for k, y in enumerate(ys):
        paths = _section_paths(m, float(y))
        if not paths:
            continue
        P = np.concatenate(paths)
        pr = (P - e) @ f
        i = int(np.argmax(pr))
        reach[k], front[k] = pr[i], P[i]
    ok = np.isfinite(reach)
    gap = ok & (reach < -gap_depth)
    if not gap.any() or not (ok & ~gap).any():
        return None
    gi = np.flatnonzero(gap)
    k_med = gi[np.argsort(reach[gi])[len(gi) // 2]]
    base = front[k_med]
    pb = float(reach[k_med])
    v = np.asarray(m.vertices, float)
    vxz, vy = v[:, [0, 2]], v[:, 1]
    vpr = (vxz - e) @ f
    teeth = []
    tooth = ok & ~gap
    k = 0
    while k < len(ys):
        if not tooth[k]:
            k += 1
            continue
        j = k
        while j + 1 < len(ys) and tooth[j + 1]:
            j += 1
        y0, y1 = ys[k] - step / 2, ys[j] + step / 2
        sel = (vy >= y0) & (vy <= y1) & (vpr > pb + 1e-3)
        if sel.sum() >= 3:
            # the drawn tooth's own y extent, 1 mm in (a section through its side face is
            # degenerate)
            y0, y1 = float(vy[sel].min()) + 1e-3, float(vy[sel].max()) - 1e-3
            q = vxz[sel]
            near = q[(q - e) @ f < pb + back]
            poly = convex_hull_2d(np.vstack([q, near - back * f]))
            if len(poly) >= 3:
                teeth.append((tuple(map(tuple, np.round(poly, 6).tolist())), float(y0), float(y1)))
        k = j + 1
    if not teeth:
        return None
    return (float(base[0]), float(base[1])), tuple(teeth)


def blade_face_outline(mesh_or_path, edge_xz, lip_xz, half_width: float,
                       rpy=(0.0, 0.0, 0.0), front=(1.0, 0.0), frac: float = 0.9, n: int = 9,
                       step: float = 0.01, tol: float = 0.005) -> tuple[tuple[float, float], ...]:
    """Drawn front face of a dozer blade from the cutting edge to the top (x-z points).

    Stations every `step` along the chord edge_xz -> lip_xz; at each, the most forward point
    (along the chord normal on the side of `front`) of the mesh sections at n planes
    |y| <= frac * half_width, the median over the planes (the moldboard is a constant section;
    the median ignores a bracket cut by a few planes). The polyline is simplified with `tol`
    (a chord of the concave face lies at most `tol` in front of it)."""
    m = _load_mesh(mesh_or_path, rpy)
    a, b = np.asarray(edge_xz, float), np.asarray(lip_xz, float)
    d = b - a
    L = float(np.hypot(*d))
    t = d / L
    nf = np.array([t[1], -t[0]])
    if nf @ np.asarray(front, float) < 0:
        nf = -nf
    st = np.arange(step / 2, L, step)
    F = np.full((n, len(st)), np.nan)
    for r, y in enumerate(np.linspace(-frac * half_width, frac * half_width, n)):
        for P in _section_paths(m, float(y)):
            u, w = (P - a) @ t, (P - a) @ nf
            u0, u1, w0, w1 = u[:-1], u[1:], w[:-1], w[1:]
            for k, s in enumerate(st):
                c = (u0 - s) * (u1 - s) <= 0
                if not c.any():
                    continue
                du = u1[c] - u0[c]
                safe = np.where(np.abs(du) > 1e-12, du, 1.0)
                lam = np.where(np.abs(du) > 1e-12, (s - u0[c]) / safe, 0.0)
                wf = float((w0[c] + lam * (w1[c] - w0[c])).max())
                F[r, k] = wf if np.isnan(F[r, k]) else max(F[r, k], wf)
    med = np.nanmedian(F, axis=0)
    good = np.isfinite(med)
    if good.sum() < 2:
        raise ValueError("no blade face found in the mesh sections")
    pts = a + st[good, None] * t + med[good, None] * nf
    pts = _simplify_open(pts, tol)
    return tuple((float(x), float(z)) for x, z in pts)


def _depth_in(q, poly) -> np.ndarray:
    """Signed distance of points q (N, 2) into the convex CCW polygon (> 0 inside)."""
    p = np.asarray(poly, float)
    d = np.roll(p, -1, axis=0) - p
    n_in = np.stack([-d[:, 1], d[:, 0]], 1) / np.hypot(d[:, 0], d[:, 1])[:, None]
    q = np.asarray(q, float).reshape(-1, 2)
    return (np.einsum("nk,mk->nm", q, n_in) - (p * n_in).sum(1)[None]).min(1)


__all__ = ["blade_face_outline", "convex_hull_2d", "inner_outline", "mesh_segments",
           "offset_segments", "opening_corners", "plate_outline_on_inner",
           "plate_outline_with_mouth", "tool_inner_outline", "tooth_row"]
