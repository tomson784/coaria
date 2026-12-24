"""Tool-proxy plate geometry and proxy velocity (site machines). Pure NumPy."""
import pytest

np = pytest.importorskip("numpy")

from coaria.terrain.heightfield import BucketGeometry
from coaria.terrain.tool_plates import (
    BoxPlate,
    PrismPlate,
    bed_plates,
    blade_front,
    blade_plates,
    bucket_plates,
    decimate,
    profile_plates,
    proxy_twist,
    quat_wxyz,
    rotvec,
)

# synthetic backhoe-like bucket (CCW): mouth = edge (0, -0.6) -> lip (0, 0.1), opening -x
PROF = ((0.0, -0.6), (0.3, -0.55), (0.45, -0.3), (0.45, 0.0), (0.3, 0.2), (0.0, 0.1))
EDGE, LIP = (0.0, -0.6), (0.0, 0.1)
T = 0.05


def _outer_face_on_segment(p: BoxPlate, a, b, outward):
    """The plate's outer face centre lies on segment a-b, its normal along `outward`."""
    c = np.asarray(p.center)[[0, 2]] + outward * p.size[2] / 2
    d = np.asarray(b) - np.asarray(a)
    cross = d[0] * (c[1] - a[1]) - d[1] * (c[0] - a[0])
    n_plate = (p.rotation @ np.array([0.0, 0.0, 1.0]))[[0, 2]]
    return abs(cross) < 1e-9 and abs(abs(n_plate @ outward) - 1) < 1e-9


def test_profile_plates_skip_mouth_only():
    tp = profile_plates(PROF, 0.4, (EDGE, LIP), thickness=T, min_seg=0.0)
    walls = tp.by_name("wall")
    assert len(walls) == len(PROF) - 1
    assert len(tp.skipped) == 1
    (a, b), = tp.skipped
    assert {a, b} == {EDGE, LIP}
    # no plate covers the middle of the mouth; every other segment midpoint is under a plate
    mid = (np.array(EDGE) + np.array(LIP)) / 2
    assert not tp.contains(np.array([[mid[0] + 0.01, 0.0, mid[1]]])).any()
    prof = np.array(PROF)
    for k in range(len(prof)):
        a, b = prof[k], prof[(k + 1) % len(prof)]
        if {tuple(a), tuple(b)} == {EDGE, LIP}:
            continue
        m = (a + b) / 2
        d = b - a
        outward = np.array([d[1], -d[0]]) / np.hypot(*d)
        q = m - outward * T / 2  # inside the plate
        assert tp.contains(np.array([[q[0], 0.0, q[1]]])).any()
        assert any(_outer_face_on_segment(w, a, b, outward) for w in walls)
    # side plates: the profile polygon, thickness T at the outer width
    sides = tp.by_name("side")
    assert len(sides) == 2 and all(isinstance(s, PrismPlate) for s in sides)
    assert np.allclose(sorted((s.y0, s.y1) for s in sides), [(-0.2, -0.15), (0.15, 0.2)])
    # all plates inside the outer width
    for w in walls:
        assert np.abs(w.corners()[:, 1]).max() <= 0.2 + 1e-12


def test_profile_plates_orientation_and_errors():
    a = profile_plates(PROF, 0.4, (EDGE, LIP), min_seg=0.0)
    b = profile_plates(PROF[::-1], 0.4, (EDGE, LIP), min_seg=0.0)
    ca = sorted(tuple(np.round(p.center, 9)) for p in a.by_name("wall"))
    cb = sorted(tuple(np.round(p.center, 9)) for p in b.by_name("wall"))
    assert ca == cb
    with pytest.raises(ValueError):
        profile_plates(PROF, 0.4, ((2.0, 2.0), LIP))
    with pytest.raises(ValueError):
        profile_plates(PROF, 0.4, (EDGE, EDGE))


def test_mouth_point_on_a_segment_is_inserted():
    # lip in the middle of the (0.3, 0.2) - (0.0, 0.1) segment: only the part lip -> edge opens
    lip = (0.15, 0.15)
    tp = profile_plates(PROF, 0.4, (EDGE, lip), min_seg=0.0)
    assert len(tp.skipped) == 2  # lip -> (0, 0.1) -> edge
    assert tp.skipped[0][0] == pytest.approx(lip) or tp.skipped[-1][1] == pytest.approx(lip)
    assert len(tp.by_name("wall")) == len(PROF) - 1  # (0.3, 0.2) - lip keeps a plate


def test_decimate_keeps_marked_vertices():
    p = np.array([[0, 0], [0.01, 0], [1, 0], [1, 1], [0.02, 1.0], [0, 1], [0, 0.03]], float)
    out, idx = decimate(p, 0.06, keep=(1, 5))
    assert np.allclose(out[idx[0]], p[1]) and np.allclose(out[idx[1]], p[5])
    seg = np.hypot(*np.diff(np.vstack([out, out[:1]]), axis=0).T)
    # only segments that touch a kept vertex may be shorter than min_seg
    assert (seg >= 0.06).sum() >= len(out) - 2


def test_bucket_plates_from_geometry():
    g = BucketGeometry(PROF, EDGE, LIP, 0.4)
    tp = bucket_plates(g)
    assert len(tp.skipped) == 1 and len(tp.by_name("side")) == 2


def test_cad_backhoe_bucket_plates():
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_backhoe"].available():
        pytest.skip("cad_backhoe assets not available")
    from coaria.robots.site_machines import site_machine
    g = site_machine("cad_backhoe").tool.geometry
    tp = bucket_plates(g)
    assert len(tp.skipped) == 1
    (a, b), = tp.skipped
    ends = np.array([a, b])
    # the opening of the plates: the tooth tips -> the plate lip below the top plate's front
    # edge (2026-12-19; lip_xz is on the side plates above it)
    edge, lip = g.plate_mouth_xz
    assert min(np.hypot(*(ends - edge).T)) < 0.01
    assert min(np.hypot(*(ends - lip).T)) < 0.01
    # decimated: no wall shorter than ~min_seg except next to the kept edge / lip vertices
    walls = tp.by_name("wall")
    assert 5 <= len(walls) <= 20
    mid = (np.array(edge) + np.array(lip)) / 2
    assert not tp.contains(np.array([[mid[0], 0.0, mid[1]]])).any()


def test_blade_plates():
    edge, top = (0.32, -0.45), (0.30, 0.79)
    pts, nf = blade_front(edge, top, n_chord=3, sagitta=0.1)
    assert len(pts) == 4 and nf[0] > 0.99
    assert np.allclose(pts[0], edge) and np.allclose(pts[-1], top)
    # bowed back (against the front normal) in between
    assert all((p - np.array(edge)) @ nf < 0 for p in pts[1:-1])
    tp = blade_plates(edge, top, 3.36, n_chord=3, sagitta=0.1, end_depth=0.4)
    mb = tp.by_name("moldboard")
    assert len(mb) == 3 and len(tp.by_name("end")) == 2
    for k, p in enumerate(mb):
        a, b = pts[k], pts[k + 1]
        d = b - a
        n = np.array([d[1], -d[0]]) / np.hypot(*d)
        n = n if n @ nf > 0 else -n
        assert _outer_face_on_segment(p, a, b, n)
        assert p.size[1] == pytest.approx(3.36)
    # end plates reach end_depth in front of the moldboard, at the blade ends
    ends = tp.by_name("end")
    front_q = np.array([[edge[0] + 0.3, 1.66, 0.0]])
    assert any(e.contains(front_q) for e in ends)
    assert not tp.contains(np.array([[edge[0] + 0.3, 0.0, 0.0]])).any()  # load zone open
    single = blade_plates(edge, top, 3.36)
    assert len(single) == 1
    p = single.plates[0]
    assert p.size[0] == pytest.approx(np.hypot(0.02, 1.24))
    with pytest.raises(ValueError):
        blade_front(edge, edge)


BOX = ((-0.35, 4.95), (-1.17, 1.17), 0.075)


def test_bed_plates_inner_faces_on_box():
    tp = bed_plates(BOX, side_h=1.0, front_h=1.5, thickness=T)
    names = [p.name for p in tp]
    assert names == ["floor", "front", "side_neg", "side_pos", "tailgate"]
    (x0, x1), (y0, y1), fz = BOX
    byn = {p.name: p for p in tp}

    def lo_hi(p):
        c = p.corners()
        return c.min(0), c.max(0)
    assert lo_hi(byn["floor"])[1][2] == pytest.approx(fz)
    assert lo_hi(byn["front"])[0][0] == pytest.approx(x1)
    assert lo_hi(byn["tailgate"])[1][0] == pytest.approx(x0)
    assert lo_hi(byn["side_neg"])[1][1] == pytest.approx(y0)
    assert lo_hi(byn["side_pos"])[0][1] == pytest.approx(y1)
    assert lo_hi(byn["front"])[1][2] == pytest.approx(fz + 1.5)
    assert lo_hi(byn["tailgate"])[1][2] == pytest.approx(fz + 1.0)
    # the inner box is free, the corners closed
    inner = np.array([[(x0 + x1) / 2, 0.0, fz + 0.5], [x0 + 0.01, y0 + 0.01, fz + 0.01]])
    assert not tp.contains(inner).any()
    assert tp.contains(np.array([[x1 + T / 2, y1 + T / 2, fz + 0.5]])).any()
    open_ = bed_plates(BOX, tailgate=False)
    assert [p.name for p in open_] == names[:-1]
    assert bed_plates(BOX, tailgate_h=0.6).by_name("tailgate")[0].size[2] == pytest.approx(0.6)


# ---------------------------------------------------------------- proxy velocity
def _rot(axis, ang):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def test_rotvec_and_quat():
    rng = np.random.default_rng(1)
    for ang in (0.0, 1e-8, 0.3, 2.0, np.pi - 1e-6, np.pi):
        ax = rng.normal(size=3)
        ax /= np.linalg.norm(ax)
        r = rotvec(_rot(ax, ang))
        assert np.allclose(_rot(r, np.linalg.norm(r)) if np.linalg.norm(r) > 0 else np.eye(3),
                           _rot(ax, ang), atol=1e-6)
    for _ in range(20):
        ax = rng.normal(size=3)
        ang = rng.uniform(0, np.pi)
        q = quat_wxyz(_rot(ax, ang))
        assert q[0] >= 0 and np.isclose(np.linalg.norm(q), 1.0)
        ax_n = ax / np.linalg.norm(ax)
        want = np.r_[np.cos(ang / 2), np.sin(ang / 2) * ax_n]
        assert np.allclose(q, want if want[0] >= 0 else -want, atol=1e-9)


def test_proxy_twist_body_frame():
    dt = 0.01
    Ta = np.eye(4)
    Ta[:3, :3] = _rot([0, 1, 0], -0.7) @ _rot([1, 0, 0], 0.2)
    Ta[:3, 3] = [2.0, -1.0, 0.8]
    w_world = np.array([0.1, -0.2, 0.5])  # swing + curl
    v_world = np.array([0.3, 0.1, -0.2])
    Tb = np.eye(4)
    Tb[:3, :3] = _rot(w_world, np.linalg.norm(w_world) * dt) @ Ta[:3, :3]
    Tb[:3, 3] = Ta[:3, 3] + v_world * dt
    v, w_body = proxy_twist(Ta, Tb, dt)
    assert np.allclose(v, v_world)
    assert np.allclose(w_body, Ta[:3, :3].T @ w_world)
    # integrating the body rate from Ta reaches Tb
    Rb = Ta[:3, :3] @ _rot(w_body, np.linalg.norm(w_body) * dt)
    assert np.allclose(Rb, Tb[:3, :3])
    v0, w0 = proxy_twist(Ta, Ta, dt)
    assert np.allclose(v0, 0) and np.allclose(w0, 0)


def test_plate_trimeshes_match_the_plates():
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_tool_proxy import plate_trimeshes
    plates = bucket_plates(BucketGeometry(PROF, EDGE, LIP, 0.4))
    meshes = plate_trimeshes(plates)
    assert len(meshes) == len(plates)
    for pl, m in zip(plates, meshes, strict=True):
        assert m.is_watertight and m.is_convex
        ref = pl.corners() if isinstance(pl, BoxPlate) else pl.vertices()
        assert np.allclose(np.sort(m.bounds, axis=0), np.sort(
            np.array([ref.min(axis=0), ref.max(axis=0)]), axis=0), atol=1e-9)
        if isinstance(pl, BoxPlate):
            assert m.volume == pytest.approx(float(np.prod(pl.size)))


def test_extrapolate_pose_repeats_the_last_twist():
    """A proxy at T_now driven towards extrapolate_pose(T_prev, T_now) gets the
    twist of T_prev -> T_now (linear world, angular body of T_now)."""
    from coaria.robots.kinematics import axis_angle
    from coaria.terrain.tool_plates import extrapolate_pose, orthonormalize
    T0 = np.eye(4)
    T0[:3, :3] = axis_angle(np.array([0.3, -0.2, 0.9]), 0.7)
    T0[:3, 3] = (1.0, -2.0, 0.5)
    T1 = np.eye(4)
    T1[:3, :3] = axis_angle(np.array([0.0, 1.0, 0.0]), 0.02) @ T0[:3, :3]
    T1[:3, 3] = T0[:3, 3] + (0.01, 0.002, -0.003)
    T2 = extrapolate_pose(T0, T1)
    v01, w01 = proxy_twist(T0, T1, 0.01)
    v12, w12 = proxy_twist(T1, T2, 0.01)
    np.testing.assert_allclose(v12, v01, atol=1e-9)
    np.testing.assert_allclose(T1[:3, :3] @ w12, T0[:3, :3] @ w01, atol=1e-7)  # same world w
    np.testing.assert_allclose(T2[:3, :3] @ T2[:3, :3].T, np.eye(3), atol=1e-12)
    # a slightly scaled rotation (float32 quaternion) is put back on SO(3)
    Q = orthonormalize(1.0003 * T0[:3, :3])
    np.testing.assert_allclose(Q, T0[:3, :3], atol=1e-9)
    assert np.linalg.det(Q) == pytest.approx(1.0)


def test_blade_face_plates_stay_behind_the_face():
    """`blade_face_plates` (2026-12-19): a concave moldboard face (bowed back 0.2 m),
    simplified to within `tol` and covered by overlapping plates. Above the cutting edge no
    moldboard point lies more than `tol` in front of the face polyline, and each is at most
    about the thickness (+ the chord sag) behind it; the lowest plate reaches t/2 below the
    edge; the end plates (the face's convex hull) stay behind its chord."""
    from coaria.terrain.tool_plates import blade_face_plates
    z = np.linspace(-0.45, 0.8, 14)
    x = 0.32 - 0.2 * (1 - ((z - 0.175) / 0.625) ** 2)  # concave: 0.12 m at mid height
    face = np.column_stack([x, z])
    tp = blade_face_plates(face, 3.36, 0.05, tol=0.03)
    n_mb = len(tp.by_name("moldboard"))
    assert 2 <= n_mb <= 5 and len(tp.by_name("end_")) == 2
    rng = np.random.default_rng(0)
    P = rng.uniform([-0.2, -1.7, -0.6], [0.6, 1.7, 0.9], (200000, 3))
    P = P[tp.contains(P)]
    fx = np.interp(P[:, 2], z, x)
    inz = (P[:, 2] > z[0]) & (P[:, 2] < z[-1])
    mid = np.abs(P[:, 1]) < 1.68 - 0.05 - 1e-6  # the moldboard, inside the end plates
    m = mid & inz
    assert (P[m, 0] - fx[m]).max() < 0.03 + 2e-3  # at most tol in front (chords)
    assert (fx[m] - P[m, 0]).max() < 0.05 + 0.04  # thickness behind (+ sag, overlaps)
    # the lowest plate reaches about thickness / 2 below the cutting edge (particles passed
    # under the edge without it); its back corner a little lower
    assert z[0] - 0.05 < P[:, 2].min() < z[0] - 0.015
    # end plates: up to the chord edge -> top, never in front of it
    for p in tp.by_name("end_"):
        E = np.asarray(p.poly_xz)
        chord = x[0] + (E[:, 1] - z[0]) / (z[-1] - z[0]) * (x[-1] - x[0])
        assert (E[:, 0] - chord).max() < 1e-6
    # tol 0: one plate per segment
    assert len(blade_face_plates(face, 3.36, 0.05, tol=0.0).by_name("moldboard")) == 13
    with pytest.raises(ValueError):
        blade_face_plates(face[:1], 3.36)


def test_cad_dozer_blade_proxy_on_the_drawn_face():
    """cad_dozer: `blade_face_xz` follows the drawn moldboard face (mesh sections), so the
    particle proxy no longer lies up to 0.13 m in front of it at mid height (the 2 chords
    bowed back by 6 cm), nor 0.3 m further with its end plates; the T0 side is unchanged."""
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_dozer"].available():
        pytest.skip("cad_dozer assets not available")
    pytest.importorskip("trimesh")
    from coaria.robots.site_machines import site_machine
    from coaria.terrain.granular_lifecycle import blade_hold_behind
    from coaria.terrain.tool_plates import blade_face_plates
    g = site_machine("cad_dozer").tool.geometry
    assert g.mode == "push" and g.edge_xz == (0.32, -0.45) and g.lip_xz == (0.30, 0.79)
    face = np.asarray(g.blade_face_xz)
    assert np.hypot(*(face[0] - g.edge_xz)) < 0.03 and np.hypot(*(face[-1] - g.lip_xz)) < 0.08
    # the drawn face curves back about 0.185 m behind the edge
    assert 0.12 < face[:, 0].min() < 0.16
    tp = blade_face_plates(face, g.width)
    # 3 overlapping plates (a plate per 1 cm-accurate segment let particles through the
    # joints on the GPU); above the cutting edge at most 3 cm in front of the drawn face
    mb = tp.by_name("moldboard")
    assert len(mb) == 3
    o = np.argsort(face[:, 1])
    for p in mb:
        C = p.corners()[:, [0, 2]]
        up = C[:, 1] >= g.edge_xz[1]
        assert (C[up, 0] - np.interp(C[up, 1], face[o, 1], face[o, 0])).max() < 0.035
    for p in tp.by_name("end_"):  # within the drawn end plates (x 0.06 .. 0.32)
        assert np.asarray(p.poly_xz)[:, 0].max() <= 0.32 + 1e-6
    # the hold band reaches under the whole blade (T0 envelope x 0 .. 0.32), 2026-12-20
    assert blade_hold_behind(g) == pytest.approx(0.05 + g.edge_xz[0]
                                                 - min(face[:, 0].min(),
                                                       np.asarray(g.profile_xz)[:, 0].min()))
    assert blade_hold_behind(g) == pytest.approx(0.37, abs=1e-6)
