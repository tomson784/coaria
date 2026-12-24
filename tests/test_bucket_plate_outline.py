"""Particle collision plates of the buckets inside the drawn tool (CPU only, no Genesis).

Owner report 2026-12-18: MPM particles held in the cad_wl bucket were drawn below and behind
its back wall. The plates were built on `BucketGeometry.profile_xz`, a hull that includes the
brackets about 0.3 m behind the back wall (cad_wl) or the pin bosses above the top plate
(cad_backhoe); particles rested on those invisible plates outside the drawn bucket. On the
hull of the cad_wl side plates (the shell) the inner faces were still 0.3-3.9 cm outside the
curved back wall drawn between them; the cad_wl plates now sit on the mid-width inner outline
(`plate_outline_xz`), checked against sections of the visual mesh. The backhoe buckets
(cad_backhoe, cad_backhoe20) followed on 2026-12-19: on the side-plate shell (cad_backhoe) or
the hull over the pin bosses (cad_backhoe20) the floor, back and top plates drawn between the
side plates lay inside the plates' inner faces.
"""
from __future__ import annotations

import itertools
import re
from dataclasses import replace

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain import tool_plates as TP
from coaria.terrain.granular import bucket_fill_lattice, bucket_hold_mask, clamp_into_plates
from coaria.terrain.heightfield import BucketGeometry, polygon_area

PROF = ((0.0, 0.0), (0.6, 0.0), (0.6, 0.5), (0.0, 0.5))


def _cad_wl_bucket():
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_wl"].available():
        pytest.skip("cad_wl assets not available")
    pytest.importorskip("trimesh")
    from coaria.robots.wheel_loader import _cad_specs
    return _cad_specs()["cad_wl"].bucket


def _cad_backhoe_bucket(name: str = "cad_backhoe"):
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS[name].available():
        pytest.skip(f"{name} assets not available")
    pytest.importorskip("trimesh")
    from coaria.robots.site_machines import site_machine
    return site_machine(name).tool.geometry


def _bucket(machine: str):
    return _cad_wl_bucket() if machine == "cad_wl" else _cad_backhoe_bucket(machine)


def test_plate_profile_falls_back_to_profile():
    g = BucketGeometry(PROF, (0.6, 0.0), (0.6, 0.5), 1.0)
    assert g.plate_profile_xz == PROF
    shell = ((0.1, 0.0), (0.6, 0.0), (0.6, 0.5), (0.1, 0.5))
    assert BucketGeometry(PROF, (0.6, 0.0), (0.6, 0.5), 1.0,
                          shell_profile_xz=shell).plate_profile_xz == shell


def test_tool_plates_follow_the_shell():
    shell = ((0.2, 0.0), (0.6, 0.0), (0.6, 0.5), (0.2, 0.5))
    g = BucketGeometry(PROF, (0.6, 0.0), (0.6, 0.5), 1.0, shell_profile_xz=shell)
    tp = TP.bucket_plates(g)
    # a point between the hull back (x 0) and the shell back (x 0.2) is outside the cavity:
    # in no plate and not held; the shell interior is held
    wedge = np.array([[0.1, 0.0, 0.25]])
    assert not tp.contains(wedge).any()
    up = np.array([0.0, 0.0, 1.0])
    assert not bucket_hold_mask(wedge, g, 0.0, 35.0, up).any()
    assert bucket_hold_mask(np.array([[0.4, 0.0, 0.25]]), g, 0.0, 35.0, up).all()
    # the back plate lies in [0.2, 0.25]
    assert tp.contains(np.array([[0.225, 0.0, 0.25]])).all()


def _xml_boxes(xml: str):
    """(centre x, z, pitch, length, thickness) of the profile plates of bucket_plates_xml."""
    out = []
    for m in re.finditer(r'xyz="(\S+) (\S+) (\S+)" rpy="0 (\S+) 0"/><geometry><box size="(\S+) '
                         r'(\S+) (\S+)"', xml):
        x, y, z, p, L, _w, t = map(float, m.groups())
        if abs(y) < 1e-9:
            out.append((x, z, p, L, t))
    return out


def test_plate_outline_on_inner():
    from coaria.robots import bucket_outline, wheel_loader
    assert wheel_loader.plate_outline_on_inner is bucket_outline.plate_outline_on_inner
    from coaria.robots.bucket_outline import plate_outline_on_inner
    inner = ((0.2, 0.1), (0.9, 0.1), (0.9, 0.9), (0.2, 0.9))
    shell = ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0))
    p = np.asarray(plate_outline_on_inner(inner, shell, (1.0, 0.0), (1.0, 1.0), 0.05))
    # pushed out by the thickness on every side
    assert p[:, 0].min() == pytest.approx(0.15) and p[:, 0].max() == pytest.approx(0.95)
    assert p[:, 1].min() == pytest.approx(0.05) and p[:, 1].max() == pytest.approx(0.95)
    # never past the shell: where the steel is thin the outer face stays on it
    p = np.asarray(plate_outline_on_inner(inner, shell, (1.0, 0.0), (1.0, 1.0), 0.15))
    assert p[:, 1].min() == pytest.approx(0.0) and p[:, 0].min() == pytest.approx(0.05)
    assert polygon_area(p) > 0  # CCW


def test_cad_wl_plates_on_the_drawn_wall_not_the_brackets():
    from coaria.robots.wheel_loader import bucket_plates_xml
    b = _cad_wl_bucket()
    assert b.shell_profile_xz is not None and b.plate_outline_xz is not None
    shell = np.asarray(b.shell_profile_xz)
    hull = np.asarray(b.profile_xz)
    assert hull[:, 0].min() < -0.05 and shell[:, 0].min() > 0.05  # brackets vs back wall
    assert b.plate_profile_xz == b.plate_outline_xz
    # inside the shell, with the cutting edge and the lip on it
    assert TP._in_convex(np.asarray(b.plate_outline_xz), shell, 1e-3).all()
    assert TP.bucket_plates(b).skipped  # the mouth was found
    # physical robot (URDF hollow bucket): no plate behind the drawn back wall
    for x, z, pitch, L, t in _xml_boxes(bucket_plates_xml(b)):
        d = np.array([np.cos(pitch), -np.sin(pitch)]) * L / 2  # along the plate (x, z)
        for e in (np.array([x, z]) + d, np.array([x, z]) - d):
            assert e[0] >= shell[:, 0].min() - 0.06
    # kinematic proxy and fleet: the same outline
    tp = TP.bucket_plates(b)
    # the wedge between the brackets and the back wall (x -0.07..0.05 at the heel height)
    # is outside the plates and not held
    zc = float(shell[np.argmin(shell[:, 0]), 1])
    wedge = np.array([[x, 0.0, zc] for x in (-0.07, -0.02, 0.03)])
    assert not tp.contains(wedge).any()
    assert not bucket_hold_mask(wedge, b, 0.0, 35.0, np.array([0.0, 0.0, 1.0])).any()
    # the ledger (T0) keeps the hull
    assert b.struck_capacity == pytest.approx(polygon_area(hull) * b.width)


def test_cad_wl_plate_outline_golden():
    """The cad_wl plate outline is unchanged by the move of `plate_outline_on_inner` and its
    helpers to `bucket_outline` (2026-12-19; same 7 vertices as on main before the move)."""
    g = _cad_wl_bucket()
    assert g.plate_outline_xz == ((0.16, 0.0539), (0.2306, -0.2433), (0.43, -0.43),
                                  (1.7, -0.43), (0.5936, 0.9033), (0.4405, 0.7984),
                                  (0.2318, 0.4539))
    assert g.plate_lip_xz is None


def test_cad_backhoe_plates_without_the_pin_bosses():
    g = _cad_backhoe_bucket()
    assert g.shell_profile_xz is not None
    shell = np.asarray(g.shell_profile_xz)
    assert np.asarray(g.profile_xz)[:, 1].max() > 0.25  # the hull over the bosses (z 0.29)
    assert shell[:, 1].max() < 0.12  # the side plates (top z 0.1)
    tp = TP.bucket_plates(g)
    for p in tp.plates:  # nothing above the shell
        if isinstance(p, TP.PrismPlate):
            assert np.asarray(p.poly_xz)[:, 1].max() <= shell[:, 1].max() + 1e-9
    assert not tp.contains(np.array([[0.15, 0.0, 0.2]])).any()  # above the top plate


@pytest.mark.parametrize("ps", [0.05, 0.1])
@pytest.mark.parametrize("machine", ["cad_wl", "cad_backhoe", "cad_backhoe20"])
def test_spawn_lattice_starts_clear_of_the_plates(machine, ps):
    """Every bucket slot of the cut scheme is in the cavity, none inside a plate slab (with a
    psize / 2 margin the outer rows of 0.05 m particles started halfway through the plates)."""
    g = _bucket(machine)
    lat = bucket_fill_lattice(g, ps)
    assert len(lat)
    assert not TP.bucket_plates(g).contains(lat).any()
    up = np.array([0.0, 0.0, 1.0])
    assert bucket_hold_mask(lat, g, 0.0, 35.0, up).all()
    if machine == "cad_backhoe" and ps == 0.1:
        assert len(np.unique(lat[:, 1])) >= 3  # MIN_TOOL_PARTICLES across


def _section_hull(mesh, y: float) -> np.ndarray:
    from scipy.spatial import ConvexHull
    sec = mesh.section(plane_origin=[0.0, y, 0.0], plane_normal=[0.0, 1.0, 0.0])
    p = np.asarray(sec.vertices)[:, [0, 2]]
    return p[ConvexHull(p).vertices]


def _depth(xz: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Signed distance of points into the convex polygon (> 0 inside)."""
    poly = TP._ccw(np.asarray(poly, float))
    d = []
    for k in range(len(poly)):
        a, c = poly[k], poly[(k + 1) % len(poly)]
        e = c - a
        n_in = np.array([-e[1], e[0]]) / np.hypot(*e)
        d.append((xz - a) @ n_in)
    return np.min(d, axis=0)


@pytest.mark.parametrize("y", [-1.2, -0.5, 0.3, 0.9])
def test_cad_wl_plate_inner_faces_inside_the_drawn_section(y):
    """Against the visual mesh at mid-width: the inner face of every plate behind the mouth
    lies inside the convex hull of the mesh section (the outer skin of the drawn back wall,
    heel and floor), so a particle resting on a plate is drawn inside the bucket. On the
    shell (round 1) it was up to 1.4 cm outside; the outline on the inner faces keeps it
    2.5 cm inside (measured 3.0 cm)."""
    trimesh = pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    from coaria.robots.cad_models import CAD_MODELS, mesh_dir
    b = _cad_wl_bucket()
    mesh = trimesh.load(mesh_dir(CAD_MODELS["cad_wl"]) / "bucket_visual.stl", force="mesh")
    hull = _section_hull(mesh, y)
    e, lip = np.asarray(b.edge_xz), np.asarray(b.lip_xz)
    u = (lip - e) / np.hypot(*(lip - e))
    n_back = np.array([-u[1], u[0]])  # normal of the mouth line, towards the back wall
    if (np.asarray(b.profile_xz).mean(0) - e) @ n_back < 0:
        n_back = -n_back

    def inner_faces(prof):
        g = BucketGeometry(b.profile_xz, b.edge_xz, b.lip_xz, b.width, plate_outline_xz=prof)
        out = []
        for p in TP.bucket_plates(g).plates:
            if not isinstance(p, TP.BoxPlate):
                continue
            h = p.half
            for s in np.linspace(-1.0, 1.0, 41):
                for sz in (-1.0, 1.0):
                    out.append(p.center + p.rotation @ np.array([s * (h[0] - h[2]), 0.0,
                                                                 sz * h[2]]))
        xz = np.asarray(out)[:, [0, 2]]
        xz = xz[_depth(xz, prof) > 0.9 * TP.PLATE_THICKNESS]  # the inner face of each slab
        return xz[(xz - e) @ n_back >= 0.15]  # behind the mouth

    new = _depth(inner_faces(b.plate_outline_xz), hull)
    assert new.min() > 0.025
    old = _depth(inner_faces(b.shell_profile_xz), hull)
    assert old.min() < 0.0  # the failure this guards against


def test_plate_outline_with_mouth():
    """Backhoe-like bucket: lip_xz above the cavity, tooth tip below the floor hull. The
    envelope points of the inner outline (rays that met no plate) are left out, the opening
    runs from the edge through the mouth lip, the edge stays on the outline."""
    from coaria.robots.bucket_outline import plate_outline_with_mouth
    env = ((-0.3, -0.7), (0.6, -0.5), (0.6, 0.4), (0.0, 0.4))  # hull up to the bosses (z 0.4)
    walls = [(0.0, -0.4), (0.5, -0.4), (0.5, 0.0), (0.0, 0.0)]  # floor -0.4, ceiling 0
    # an envelope point 1 cm inside the hull below the floor (between the teeth) and one past
    # the ceiling's front edge, as `inner_outline` gives them
    inner = walls[:1] + [(-0.2, -0.668)] + walls[1:] + [(0.019, 0.25)]
    edge, mouth_lip = (-0.3, -0.7), (0.0, 0.0)
    out, lip = plate_outline_with_mouth(inner, env, edge, mouth_lip, thickness=0.05)
    p = np.asarray(out)
    assert polygon_area(p) > 0  # CCW
    assert edge in out and lip in out
    assert p[:, 1].max() == pytest.approx(0.05)  # ceiling: wall + thickness, not tilted up
    assert lip[1] == pytest.approx(0.05)
    t = np.subtract(mouth_lip, edge)
    w = np.subtract(lip, edge)
    assert abs(t[0] * w[1] - t[1] * w[0]) < 1e-3 * np.hypot(*t)  # on the opening
    assert p[:, 0].max() == pytest.approx(0.55)  # back wall + thickness
    # floor: straight from the tooth tip to the back corner (0.55, -0.45), not down to the
    # envelope point
    k = np.argmin(np.hypot(*(p - (0.55, -0.45)).T))
    assert np.hypot(*(p[k] - (0.55, -0.45))) < 1e-3
    assert len(p) == 4  # tooth tip, floor-back, back-top, plate lip
    assert TP._in_convex(p, np.asarray(env), 1e-6).all()


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_backhoe20"])
def test_backhoe_plates_on_the_inner_outline(machine):
    g = _cad_backhoe_bucket(machine)
    assert g.plate_outline_xz is not None and g.plate_lip_xz is not None
    assert g.plate_profile_xz == g.plate_outline_xz
    p = np.asarray(g.plate_outline_xz)
    assert polygon_area(p) > 0
    # the tooth tips are a corner of the outline (its mouth and the hold test); the floor
    # plate starts at the drawn base edge between the teeth (`tooth_base_xz`, 2026-12-19) and
    # the tooth plates cover the tips; the plate lip is on the outline, below lip_xz (on the
    # hull over the bosses / the side plates)
    assert np.min(np.hypot(*(p - np.asarray(g.edge_xz)).T)) < 1e-3
    assert g.tooth_base_xz is not None
    assert tuple(g.plate_lip_xz) in g.plate_outline_xz
    assert g.plate_mouth_xz == (g.edge_xz, g.plate_lip_xz)
    assert g.plate_lip_xz[1] < g.lip_xz[1] - 0.04
    tp = TP.bucket_plates(g)
    assert tp.skipped  # the opening was found
    assert TP._in_convex(p, np.asarray(g.profile_xz), 1e-3).all()
    if g.shell_profile_xz is not None:
        assert TP._in_convex(p, np.asarray(g.shell_profile_xz), 1e-3).all()
    # nothing near the pin bosses: the plates stay below the hull's top by > 0.15 m
    assert p[:, 1].max() < np.asarray(g.profile_xz)[:, 1].max() - 0.15
    # the ledger (T0) keeps the hull
    assert g.struck_capacity == pytest.approx(polygon_area(np.asarray(g.profile_xz)) * g.width)


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_backhoe20"])
def test_backhoe_heap_on_the_plate_mouth_is_held(machine):
    """The heap band starts on the plates' opening (edge_xz -> plate_lip_xz), not on the
    higher edge_xz -> lip_xz line: a particle 1 cm outside the plate mouth of a curled bucket
    (mouth facing straight up) is held. Review 2026-12-19: with the band on lip_xz such points
    lay in a wedge between the plate outline and the heap (about 3.5 L cad_backhoe, 64 L
    cad_backhoe20) and were not counted as held."""
    g = _cad_backhoe_bucket(machine)
    e, lip = (np.asarray(v, np.float64) for v in g.plate_mouth_xz)
    t = (lip - e) / np.hypot(*(lip - e))
    n = np.array([t[1], -t[0]])
    if np.dot(np.asarray(g.plate_outline_xz).mean(0) - e, n) > 0:
        n = -n
    up_b = np.array([n[0], 0.0, n[1]])  # world up along the outward mouth normal
    xz = np.array([e + f * (lip - e) + 0.01 * n for f in (0.5, 0.8, 0.95)])
    pb = np.column_stack([xz[:, 0], np.zeros(len(xz)), xz[:, 1]])
    assert bucket_hold_mask(pb, g, tol=0.0, repose_deg=35.0, up_b=up_b).all()
    # not while the opening faces sideways (the pile): only the plate outline holds
    side = np.array([t[0], 0.0, t[1]])
    assert not bucket_hold_mask(pb, g, tol=0.0, repose_deg=35.0, up_b=side).any()


@pytest.mark.parametrize("ps", [0.05, 0.1])
@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_backhoe20"])
def test_spawn_past_the_lattice_inside_the_plates(machine, ps):
    """The feeder spawns past the lattice at the cut position moved inside the plates: the T0
    cut covers profile_xz (over the pin bosses, above the top plate); particles spawned there
    started outside the drawn bucket (2026-12-19)."""
    g = _cad_backhoe_bucket(machine)
    hull = np.asarray(g.profile_xz)
    rng = np.random.default_rng(0)
    lo, hi = hull.min(0), hull.max(0)
    xz = rng.uniform(lo, hi, (4000, 2))
    xz = xz[TP._in_convex(xz, hull, 0.0)]
    y = rng.uniform(-g.width / 2, g.width / 2, len(xz))
    pb = np.column_stack([xz[:, 0], y, xz[:, 1]])
    q = clamp_into_plates(pb, g, ps)
    m = TP.PLATE_THICKNESS + ps / 4
    prof = np.asarray(g.plate_profile_xz)
    assert (_depth(q[:, [0, 2]], prof) >= m - 1e-6).all()
    assert (np.abs(q[:, 1]) <= g.width / 2 - m + 1e-9).all()
    # already inside: unchanged; the lattice is inside
    lat = bucket_fill_lattice(g, ps)
    assert np.allclose(clamp_into_plates(lat, g, ps), lat)
    inside = _depth(xz, prof) >= m
    assert np.allclose(q[inside][:, [0, 2]], xz[inside])


def _plate_inner_faces(g, prof, mouth=None):
    gg = replace(g, plate_outline_xz=prof, plate_lip_xz=None if mouth is None else mouth[1])
    out = []
    for p in TP.bucket_plates(gg).plates:
        if not isinstance(p, TP.BoxPlate):
            continue
        h = p.half
        for s in np.linspace(-1.0, 1.0, 41):
            for sz in (-1.0, 1.0):
                out.append(p.center + p.rotation @ np.array([s * (h[0] - h[2]), 0.0, sz * h[2]]))
    xz = np.asarray(out)[:, [0, 2]]
    return xz[_depth(xz, prof) > 0.9 * TP.PLATE_THICKNESS]


@pytest.mark.parametrize("machine,inside", [("cad_backhoe", 0.04), ("cad_backhoe20", 0.005)])
def test_backhoe_plate_inner_faces_inside_the_drawn_section(machine, inside):
    """Against the visual mesh at 7 y between the side plates: behind the opening (>= 0.15 m
    from the plates' opening line) every plate inner face lies inside the convex hull of the
    section (measured min 5.6 cm cad_backhoe, 1.3 cm cad_backhoe20; on the shell / hull 4.6 cm
    and -26 cm) and not below the drawn inner faces (the inner outline, 1 cm inside them;
    measured <= 0.5 cm past it, on the shell / hull 6.7 cm / 27.5 cm). Near the cutting edge
    the floor plate runs from the tooth tips: between the teeth it is up to 5.6 cm in front of
    the drawn base edge (cad_backhoe; cad_backhoe20 5.2 cm; 6.3 / 9.4 cm before)."""
    trimesh = pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    from coaria.robots.cad_models import CAD_MODELS, mesh_dir
    from coaria.robots.wheel_loader import convex_hull_2d
    g = _cad_backhoe_bucket(machine)
    mesh = trimesh.load(mesh_dir(CAD_MODELS[machine]) / "bucket_link_visual.stl", force="mesh")
    hw = float(np.ptp(mesh.vertices[:, 1])) / 2
    e, lip = np.asarray(g.edge_xz), np.asarray(g.plate_lip_xz)
    u = (lip - e) / np.hypot(*(lip - e))
    n_back = np.array([-u[1], u[0]])
    if (np.asarray(g.profile_xz).mean(0) - e) @ n_back < 0:
        n_back = -n_back
    old_prof = g.shell_profile_xz or g.profile_xz
    new, old = _plate_inner_faces(g, g.plate_outline_xz, g.plate_mouth_xz), \
        _plate_inner_faces(g, old_prof)
    back_new, back_old = (f[(f - e) @ n_back >= 0.15] for f in (new, old))
    near = new[np.hypot(*(new - e).T) < 0.3 * np.hypot(*(lip - e))]
    d_back, d_old, d_near = [], [], []
    for y in np.linspace(-0.75, 0.75, 7) * hw:
        hull = _section_hull(mesh, y)
        d_back.append(_depth(back_new, hull).min())
        d_old.append(_depth(back_old, hull).min())
        d_near.append(_depth(near, hull).min())
    assert min(d_back) > inside
    assert min(d_near) > -0.06  # the teeth constraint (convex plates through the tooth tips)
    if machine == "cad_backhoe20":
        assert min(d_old) < -0.2  # the hull over the pin bosses
    ih = convex_hull_2d(np.asarray(g.inner_profile_xz))
    assert _depth(back_new, ih).min() > -0.01
    assert _depth(back_old, ih).min() < -0.05  # the gap below the drawn floor this fixes


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_backhoe20"])
def test_backhoe_teeth_plates_and_no_plate_in_the_gaps(machine):
    """Row of teeth (2026-12-19): the floor plate starts at the drawn base edge between the
    teeth; in front of it only a plate as high as the teeth (its outer face on the floor
    line) and one plate per drawn tooth. Checked against sections of the visual mesh: in the
    gaps between the teeth nothing past the base edge reaches above the teeth's height (the
    5 cm floor plate from the tips did, cad_backhoe: its top 3.5 cm above the teeth), the
    tooth tips lie in the tooth plates, and plate points outside the drawn section hull are
    rare (cad_backhoe 0.9 % > 1 cm, mostly the front plate in the gaps; cad_backhoe20, teeth
    0.1 m thick: the front plate is the full 5 cm, 5.7 %)."""
    import trimesh
    from scipy.spatial import ConvexHull

    from coaria.robots.cad_models import CAD_MODELS, mesh_dir
    from coaria.robots.site_machines import site_machine
    g = _cad_backhoe_bucket(machine)
    assert len(g.tooth_plates_xz) == 5
    tp = TP.bucket_plates(g)
    teeth = tp.by_name("tooth")
    assert len(teeth) == 5
    # each tooth plate holds its tip (x-z of edge_xz at the tooth's mid y)
    e = np.asarray(g.edge_xz)
    for pl in teeth:
        q = np.array([[e[0] + 0.01 * np.sign(g.tooth_base_xz[0] - e[0]), (pl.y0 + pl.y1) / 2,
                       e[1] + 0.01]])
        assert np.hypot(*(np.asarray(pl.poly_xz) - e).T).min() < 0.03
        assert pl.contains(q, tol=0.02).all()
    # the plates next to the opening end on its corners (no overhang into the gaps)
    m = trimesh.load(mesh_dir(CAD_MODELS[site_machine(machine).cad]) / "bucket_link_visual.stl",
                     force="mesh")
    rng = np.random.default_rng(0)
    lo = np.r_[m.bounds[0][0] - 0.05, -g.width / 2, m.bounds[0][2] - 0.05]
    hi = np.r_[m.bounds[1][0] + 0.05, g.width / 2, m.bounds[1][2] + 0.05]
    P = rng.uniform(lo, hi, (200000, 3))
    P = P[tp.contains(P)]
    # gap y: between consecutive teeth, 3 mm in from each tooth
    spans = sorted((pl.y0, pl.y1) for pl in teeth)
    # forward along the floor (from its back corner on the outline to the tips), as tooth_row
    po = np.asarray(g.plate_outline_xz)
    ie = int(np.argmin(np.hypot(*(po - e).T)))
    back = max((po[ie - 1], po[(ie + 1) % len(po)]),
               key=lambda q: float(np.hypot(*(q - np.asarray(g.plate_lip_xz)))))
    f = e - back
    f /= np.hypot(*f)
    pb = (np.asarray(g.tooth_base_xz) - e) @ f  # base edge along forward (< 0)
    # in the gaps, past the base edge only the thin front floor plate: its outer face on the
    # floor line, as high as the teeth reach inside it (<= the plate thickness)
    front = tp.by_name("wall0_front")
    assert len(front) == 1
    t_front = float(front[0].size[2])
    n_in = np.array([-f[1], f[0]])
    if (np.asarray(g.plate_outline_xz).mean(0) - e) @ n_in < 0:
        n_in = -n_in
    assert 0.01 <= t_front <= TP.PLATE_THICKNESS
    if machine == "cad_backhoe":
        assert t_front < 0.03  # thin teeth: the front plate is about half the floor plate
    for (_a0, a1), (b0, _b1) in itertools.pairwise(spans):
        gap = (P[:, 1] > a1 + 0.003) & (P[:, 1] < b0 - 0.003)
        assert gap.any()
        q = P[gap][:, [0, 2]]
        past = (q - e) @ f - pb > 0.005
        assert past.any()
        assert ((q[past] - e) @ n_in).max() < t_front + 1e-3
    out = []
    for y in np.linspace(-g.width / 2 + 0.01, g.width / 2 - 0.01, 9):
        sec = m.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0])
        Q = np.asarray(sec.vertices)[:, [0, 2]]
        H = Q[ConvexHull(Q).vertices]
        sel = np.abs(P[:, 1] - y) < 0.0025
        out.append(-np.minimum(TP._signed_depth(P[sel][:, [0, 2]], H), 0.0))
    out = np.concatenate(out)
    assert np.mean(out > 0.01) < (0.015 if machine == "cad_backhoe" else 0.07)


def test_profile_plates_floor_start():
    """floor_start: the plate next to the cutting edge starts at the given point's projection
    on its segment (lengthened at its other end only); the other plates and the side plates
    are unchanged (without it, every bucket without teeth, e.g. cad_wl, as before)."""
    mouth = ((0.6, 0.0), (0.6, 0.5))
    a = TP.profile_plates(PROF, 1.0, mouth)
    b = TP.profile_plates(PROF, 1.0, mouth, floor_start=(0.45, -0.02))
    assert [p.name for p in a] == [p.name for p in b]
    for pa, pb in zip(a, b):
        if pa.name == "wall0":  # the floor, edge (0.6, 0) -> (0, 0) on the CCW outline
            xa, xb = pa.corners()[:, 0], pb.corners()[:, 0]
            assert xa.max() == pytest.approx(0.6 + TP.PLATE_THICKNESS / 2)
            assert xb.max() == pytest.approx(0.45)
            assert xb.min() == pytest.approx(xa.min())
        elif isinstance(pa, TP.BoxPlate):
            np.testing.assert_allclose(pa.center, pb.center)
            np.testing.assert_allclose(pa.size, pb.size)
        else:
            np.testing.assert_allclose(pa.poly_xz, pb.poly_xz)
