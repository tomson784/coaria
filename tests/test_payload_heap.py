"""Display of the payload in the bucket and of the spill at the dump (2026-12-08).

CPU only (no Genesis). The payload was drawn as the fill polygon extruded over the bucket
width (a prism with flat faces up to the open front), and the spill landed as a uniform
square slab under the cutting edge. Now: a heap-shaped mesh (a loaf across the width since
2026-12-09, rough top, display rocks on the free top only) and a repose heap on the ground.
"""
from dataclasses import replace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.scene_assets import heap_mesh
from coaria.backends.wl_visuals import payload_heap, payload_rock_select
from coaria.rendering.payload_heap import heap_surface
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain, polygon_area


def _disp(b):
    """The bucket as drawn: its inner outline (inside the plates), else its display outline
    (the visible shell), else the ledger profile."""
    p = b.inner_profile_xz or b.shell_profile_xz
    return b if p is None else replace(b, profile_xz=p)


def _frac(b):
    """Volume drawn per ledger volume: the inner outline is drawn at the ledger's fill
    fraction (its area / the ledger profile's)."""
    if b.inner_profile_xz is None:
        return 1.0
    return min(polygon_area(np.asarray(b.inner_profile_xz)) / polygon_area(
        np.asarray(b.profile_xz)), 1.0)


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _signed_dist(pxz, poly):
    """Signed distance to the polygon boundary (> 0 inside; any orientation, convex or not:
    the drawn outlines follow the inner faces of the plates and need not be convex)."""
    poly = np.asarray(poly, float)
    pxz = np.asarray(pxz, float)
    a, c = poly, np.roll(poly, -1, axis=0)
    d = np.min([_seg_dist(pxz, a[k], c[k]) for k in range(len(poly))], axis=0)
    x, z = pxz[:, 0, None], pxz[:, 1, None]
    cross = (a[None, :, 1] > z) != (c[None, :, 1] > z)
    with np.errstate(divide="ignore", invalid="ignore"):
        xi = a[None, :, 0] + (z - a[None, :, 1]) * (c[None, :, 0] - a[None, :, 0]) \
            / (c[None, :, 1] - a[None, :, 1])
    inside = (np.sum(cross & (x < xi), axis=1) % 2) == 1
    return np.where(inside, d, -d)


def _seg_dist(p, a, b):
    d = b - a
    s = np.clip((p - a) @ d / (d @ d), 0, 1)
    return np.linalg.norm(p - (a + s[:, None] * d), axis=1)


def _wall_dist(p, prof, e, lip):
    """Distance to the profile edges that are not on the open front (edge-lip line)."""
    n = np.array([-(lip - e)[1], (lip - e)[0]]) / np.linalg.norm(lip - e)
    out = np.full(len(p), np.inf)
    for k in range(len(prof)):
        a, c = prof[k], prof[(k + 1) % len(prof)]
        if abs((a - e) @ n) < 0.03 and abs((c - e) @ n) < 0.03:
            continue
        out = np.minimum(out, _seg_dist(p, a, c))
    return out


# (model, bucket angle about y, volume as a fraction of the struck capacity)
# 0.3: cutting edge lowest (confined, in the pile); -0.2 / -0.6: rolled back (carry)
CASES = [(m, a, f) for m in ("cad_wl",) for a in (0.3, -0.2, -0.6)
         for f in (0.3, 0.8, 1.1)]


@pytest.mark.parametrize("material", ["soil", "crushed_stone", "coarse_rock"])
@pytest.mark.parametrize("model,ang,frac", CASES)
def test_heap_mesh_is_closed_and_keeps_the_payload_volume(model, ang, frac, material):
    b = MODELS[model].bucket
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS[material])
    pose = BucketPose(np.zeros(3), _rot_y(ang))
    vol = frac * b.struck_capacity * _frac(b)  # as drawn
    d = _disp(b)
    poly = t.fill_polygon(d, pose, vol)
    drawn = abs(polygon_area(poly)) * b.width
    surf = payload_heap(t, b, pose, vol / _frac(b), b.width / 2, shrink=1.0)
    m = heap_mesh(surf, MATERIALS[material].color)
    assert m.is_watertight and m.volume > 0
    assert m.volume == pytest.approx(drawn, rel=0.06)
    # fill_polygon shows the whole payload (above the struck volume only if the opening
    # faces up: nothing heaps on an opening facing down)
    assert drawn >= 0.97 * min(vol, d.struck_capacity)
    assert drawn <= 1.02 * vol


@pytest.mark.parametrize("model,ang,frac", CASES)
def test_heap_stays_in_the_bucket_and_falls_off_to_the_side_plates(model, ang, frac):
    """The end walls of the mesh (in the side-plate planes) lie inside the bucket profile:
    no flat face beyond the side plates (the old prism stood there with its whole heap). The
    heap above the profile is a loaf across the width: zero at the side plates, shoulders at
    most 1.5 x the angle of repose (2026-12-09; the old repose ramps met in a ridge)."""
    b = MODELS[model].bucket
    mat = MATERIALS["coarse_rock"]
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=mat)
    pose = BucketPose(np.zeros(3), _rot_y(ang))
    hw = b.width / 2
    surf = payload_heap(t, b, pose, frac * b.struck_capacity, hw, shrink=1.0)
    prof = np.asarray(_disp(b).profile_xz)
    for j in (0, -1):  # side walls
        side = np.concatenate([surf.top[:, j], surf.bottom[:, j]])
        assert np.all(np.isclose(np.abs(side[:, 1]), hw))
        assert _signed_dist(side[:, [0, 2]], prof).min() > -0.02
    top = surf.top.reshape(-1, 3)
    out = -_signed_dist(top[:, [0, 2]], prof)  # > 0: above the profile (heap)
    up = np.array([surf.up[0], surf.up[2]])
    tan = np.tan(np.radians(mat.repose_angle_deg))
    # height above the profile limited by the repose ramp from the side plate (the volume-
    # keeping raise in the middle at most doubles it; plus the surface noise)
    lim = 2.0 * tan * (hw - np.abs(top[:, 1])) + 3 * 0.35 * mat.display_stone_diameter[1] + 0.02
    assert np.all(out <= lim)
    assert np.all(np.isfinite(top @ np.array([up[0], 0, up[1]])))


def test_heap_top_is_not_flat():
    """Top of a heaped carry load: higher in the middle than at the side plates, rough."""
    b = MODELS["cad_wl"].bucket
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS["coarse_rock"])
    pose = BucketPose(np.zeros(3), _rot_y(-0.2))
    surf = payload_heap(t, b, pose, 1.1 * b.struck_capacity, b.width / 2, shrink=1.0)
    w = surf.top @ surf.up  # height along gravity
    ny = w.shape[1]
    heaped = surf.free > 0.9
    assert heaped.sum() > 5
    mid, side = w[heaped, ny // 2], np.maximum(w[heaped, 0], w[heaped, -1])
    assert np.median(mid - side) > 0.15
    # roughness: deviation from the smooth across-width shape (second differences)
    d2 = np.diff(w[heaped][:, 2:-2], 2, axis=1)
    assert np.std(d2) > 0.005
    # no top face stands vertical on the free surface
    m = heap_mesh(surf, (0.5, 0.5, 0.5))
    nt = surf.top.shape[0]
    n_top = 2 * (nt - 1) * (ny - 1)
    nrm, area = m.face_normals[:n_top], m.area_faces[:n_top]
    i_face = np.tile(np.repeat(np.arange(nt - 1), ny - 1), 2)
    sel = (area > 1e-6) & (surf.free[i_face] > 0.9)
    assert (nrm[sel] @ surf.up).min() > 0.2


def test_confined_payload_slopes_down_to_the_opening_at_repose():
    """Payload held in by the pile (cutting edge lowest): the free surface descends towards
    the opening at the angle of repose (was: level up to the opening plane, a flat face)."""
    b = MODELS["cad_wl"].bucket
    mat = MATERIALS["coarse_rock"]
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=mat)
    R = _rot_y(0.3)
    pose = BucketPose(np.zeros(3), R)
    assert t.bucket_capacity(b, pose, confined=False) < 0.05
    poly = t.fill_polygon(b, pose, 2.0)
    assert abs(polygon_area(poly)) * b.width == pytest.approx(2.0, rel=0.02)
    u = R[2, [0, 2]] / np.linalg.norm(R[2, [0, 2]])
    tv = np.array([u[1], -u[0]])
    prof = np.asarray(b.profile_xz)
    # the two vertices where the surface crosses the profile (not profile vertices)
    new = poly[np.linalg.norm(poly[:, None] - prof[None], axis=2).min(1) > 1e-6]
    assert len(new) == 2
    free = new
    tan = np.tan(np.radians(mat.repose_angle_deg))
    slope = np.polyfit(free @ tv, free @ u, 1)[0]
    mid_open = 0.5 * (np.asarray(b.edge_xz) + np.asarray(b.lip_xz))
    towards = np.sign((mid_open - prof.mean(0)) @ tv)
    assert slope * towards == pytest.approx(-tan, rel=0.05)


def test_overfull_carry_load_heaps_on_the_opening():
    b = MODELS["cad_wl"].bucket
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS["soil"])
    pose = BucketPose(np.zeros(3), _rot_y(-0.6))
    vol = 1.1 * b.struck_capacity
    poly = t.fill_polygon(b, pose, vol)
    assert abs(polygon_area(poly)) * b.width == pytest.approx(vol, rel=0.02)
    assert _signed_dist(poly, np.asarray(b.profile_xz)).min() < -0.05  # apex above the lip


def test_payload_rocks_on_the_visible_top_only():
    b = MODELS["cad_wl"].bucket
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS["coarse_rock"])
    rng = np.random.default_rng(0)
    n = 1500
    a, s, r = rng.uniform(0.03, 0.97, n), rng.uniform(-0.9, 0.9, n), rng.uniform(0.05, 0.1, n)
    assert len(payload_rock_select(None, a, s, r)[0]) == 0
    prof = np.asarray(_disp(b).profile_xz)
    for ang, frac in ((0.3, 0.5), (-0.2, 0.8), (-0.6, 1.1), (0.3, 1.0)):
        pose = BucketPose(np.zeros(3), _rot_y(ang))
        surf = payload_heap(t, b, pose, frac * b.struck_capacity, b.width / 2 - 0.08)
        idx, pos = payload_rock_select(surf, a, s, r)
        assert 0 < len(idx) <= 300
        # centres just under the top surface (sunk by 0.3 r), not inside the load or around it
        top = surf.top.reshape(-1, 3)
        d = np.linalg.norm(pos[:, None] - top[None], axis=2).min(1)
        assert np.all(d < 0.3 * r[idx] + 0.2)
        assert np.all(np.abs(pos[:, 1]) < b.width / 2)
        # inside the bucket, or outside only through the open front (heap / material held
        # in the opening), never through a wall
        pxz = pos[:, [0, 2]]
        out = _signed_dist(pxz, prof) < -0.03
        if out.any():
            e, lip = np.asarray(b.edge_xz), np.asarray(b.lip_xz)
            assert np.all(_seg_dist(pxz[out], e, lip)
                          < _wall_dist(pxz[out], prof, e, lip) + 0.05)
    # a small load in a rolled-back bucket: rocks only where the top is free
    surf = payload_heap(t, b, BucketPose(np.zeros(3), _rot_y(-0.2)), 0.3, b.width / 2 - 0.08)
    idx, _ = payload_rock_select(surf, a, s, r)
    assert len(idx) < 0.5 * 300


@pytest.mark.parametrize("ang", [0.3, 0.0, -0.2, -0.6])
@pytest.mark.parametrize("frac", [0.3, 0.8, 1.1])
def test_cad_wl_payload_is_drawn_in_the_visible_shell(ang, frac):
    """cad_wl: the ledger profile is the hull of the bucket mesh including the brackets
    behind the back wall (about 0.3 m behind it). The payload is drawn in the shell outline
    (shell_profile_xz) and never behind the back wall (the drawn block stuck out behind the
    bucket at 3-4 s of the dig, 2026-12-08). The ledger profile is unchanged."""
    b = MODELS["cad_wl"].bucket
    assert b.shell_profile_xz is not None
    shell = np.asarray(b.shell_profile_xz)
    assert polygon_area(shell) < polygon_area(np.asarray(b.profile_xz))
    assert shell[:, 0].min() > 0.05  # the back wall, not the brackets at x = -0.12
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS["soil"])
    surf = payload_heap(t, b, BucketPose(np.zeros(3), _rot_y(ang)), frac * b.struck_capacity,
                        b.width / 2 - 0.08)
    pts = np.concatenate([surf.top.reshape(-1, 3), surf.bottom.reshape(-1, 3)])
    out = _signed_dist(pts[:, [0, 2]], shell) < -0.02
    if out.any():  # only through the open front (heap above the opening)
        e, lip = np.asarray(b.edge_xz), np.asarray(b.lip_xz)
        assert np.all(_seg_dist(pts[out][:, [0, 2]], e, lip)
                      < _wall_dist(pts[out][:, [0, 2]], shell, e, lip) + 0.05)
    assert pts[:, 0].min() > 0.05


def test_heap_surface_rejects_empty_polygons():
    b = MODELS["cad_wl"].bucket
    args = (b.profile_xz, (b.edge_xz, b.lip_xz), 1.0, (0.0, 1.0), 40.0)
    assert heap_surface(np.zeros((0, 2)), *args) is None
    assert heap_surface(np.tile(np.asarray(b.profile_xz)[3], (4, 1)), *args) is None


# ------------------------------------------------------------------ spill on the ground
@pytest.mark.parametrize("material", ["soil", "coarse_rock"])
def test_spill_lands_as_a_repose_heap_not_a_slab(material):
    """Spilled payload falls from the cutting edge onto flat ground as a heap at the angle of
    repose (exact ledger). Was a uniform square under the edge: a flat-topped slab."""
    mat = MATERIALS[material]
    t = HeightfieldTerrain(10.0, 10.0, 0.1, (0.0, -5.0), material=mat)
    for _ in range(50):  # 2 m^3 in 0.04 m^3 steps, as the spill at 4 m^3/s and 100 Hz
        t._deposit_heap((5.0, -1.175), (5.0, 1.175), 0.04)
        t.relax_local((5.0, 0.0), half=3.0)
    assert t.total_volume() == pytest.approx(2.0, rel=1e-9)
    h = t.height
    tan = np.tan(np.radians(mat.repose_angle_deg))
    steep = max(np.abs(np.diff(h, axis=0)).max(), np.abs(np.diff(h, axis=1)).max()) / t.cell
    assert steep <= tan * 1.05
    plateau = float((h > h.max() - 0.02).sum()) * t.cell_area
    assert plateau < 1.0  # the old square: ~4 m^2 flat top
    i, j = np.unravel_index(np.argmax(h), h.shape)
    assert abs(t.xs[i] - 5.0) < 0.15 and abs(t.ys[j]) < 1.3  # under the edge


def test_spill_heap_outside_the_grid_is_ledgered():
    t = HeightfieldTerrain(2.0, 2.0, 0.1)
    t._deposit_heap((50.0, 50.0), (51.0, 50.0), 1.0)
    assert t.outside_volume == pytest.approx(1.0)
    assert t.total_volume() == pytest.approx(1.0)


# ------------------------------------------------- rounded heap (2026-12-09: no pointed top)
def test_rounded_heap_points_keep_the_area_and_stay_below_the_old_apex():
    from coaria.terrain.heightfield import rounded_heap_points
    tan = np.tan(np.radians(40.0))
    a, b, up = np.array([0.0, 0.0]), np.array([1.5, 0.0]), np.array([0.0, 1.0])
    span = 1.5
    tri = span * span * tan / 4
    h_max = span / 2 * tan * 1.5
    for f in (0.05, 0.3, 0.7, 0.99, 1.0, 1.2, 1.6, 3.0):
        area = f * tri
        p = rounded_heap_points(a, b, up, area, tan, h_max)
        q = np.r_[[a], p, [b]]
        want = min(area, h_max * span / 2)
        if want >= 1.5 * tan * span * span / 4 * (1 - 1e-6):  # beyond the steepest heap
            want = 0.95 * 1.5 * tan * span * span / 4
        assert np.trapezoid(q[:, 1], q[:, 0]) == pytest.approx(want, rel=1e-9)
        # ends at most 1.5 x the repose slope
        assert np.abs(np.diff(q[:, 1]) / np.diff(q[:, 0])).max() <= 1.5 * tan * 1.05
        assert np.all(np.diff(q[:, 0]) > 0) and q[:, 1].min() >= 0
        # lower than the single apex of the same area (2 A / span), crest not a corner
        assert q[:, 1].max() < min(2 * area / span, h_max) - 1e-6
        top = np.argmax(q[:, 1])
        assert 0 < top < len(q) - 1
        assert abs(q[top + 1, 1] - 2 * q[top, 1] + q[top - 1, 1]) < 0.2 * q[top, 1]
    assert len(rounded_heap_points(a, b, up, 0.0, tan, h_max)) == 0


@pytest.mark.parametrize("tilt", [0.3, 0.6, 0.9])
def test_rounded_heap_on_a_tilted_opening_is_not_a_wall(tilt):
    """The heap on a tilted opening (the rolled-back bucket): seen along gravity, it falls to
    the lower end at most at 1.5 x the angle of repose, not as a wall (2026-12-09)."""
    from coaria.terrain.heightfield import rounded_heap_points
    tan = np.tan(np.radians(40.0))
    span = 1.6
    a = np.array([0.0, 0.0])
    b = a + span * np.array([np.cos(tilt), np.sin(tilt)])
    up = np.array([0.0, 1.0])
    for area in (0.2, 0.5, 1.0):
        q = np.r_[[a], rounded_heap_points(a, b, up, area, tan, span / 2 * tan * 1.5), [b]]
        slope = np.diff(q[:, 1]) / np.maximum(np.abs(np.diff(q[:, 0])), 1e-9)
        assert np.all(np.isfinite(q))
        # rising from a, falling to b: the world slope stays within the steep ramp (at the
        # lower end, a steep opening keeps a small heap: 0.2 tan per unit length of it)
        assert slope.max() <= max(1.5 * tan, np.tan(tilt) + 0.2 * tan / np.cos(tilt)) * 1.05
        assert slope.min() >= -1.5 * tan * 1.05


def test_width_heap_is_a_loaf_under_the_shoulder_ramps():
    from coaria.rendering.payload_heap import _width_heap
    hw, tan = 1.3, np.tan(np.radians(40.0))
    y = np.linspace(-hw, hw, 17)
    ex = np.array([0.0, 0.05, 0.4, 0.7, 0.9])
    h = _width_heap(ex, y, hw, tan)
    # the mean the mesh draws (trapezoid rule) is the ledger's excess while the shoulder ramps
    # can hold it (below RAMP_FILL x 0.82 m here)
    assert np.allclose(np.trapezoid(h[:4], y, axis=1) / (2 * hw), ex[:4])
    assert np.allclose(h[:, 0], 0) and np.allclose(h[:, -1], 0)  # zero at the side plates
    assert np.allclose(h, h[:, ::-1])
    # shoulders at most 1.5 x the repose slope while the ramps can hold the column
    # (1.5 tan hw / 2 = 0.82 m here), and no point: the old ramps stood ~2 x the mean
    for e, row in zip(ex[1:4], h[1:4], strict=True):
        assert np.abs(np.diff(row) / np.diff(y)).max() <= 1.5 * tan * 1.02
        assert row.max() <= 1.6 * e
    # beyond what the ramps hold the column is clipped to RAMP_FILL x their mean (no tent
    # twice as high as the excess, 2026-12-19; display only: drawn below the ledger there)
    from coaria.rendering.payload_heap import RAMP_FILL
    cap = 1.5 * tan * hw / 2
    assert np.trapezoid(h[-1], y) / (2 * hw) == pytest.approx(RAMP_FILL * cap, rel=1e-3)
    assert h[-1].max() <= 1.5 * tan * hw * 1.001  # under the ramps' apex
    assert np.abs(np.diff(h[-1]) / np.diff(y)).max() <= 1.5 * tan * 1.02
    # repose ~0: the bare loaf, still the right mean, nothing NaN
    h0 = _width_heap(np.array([0.3]), y, hw, 0.0)
    assert np.isfinite(h0).all() and np.trapezoid(h0[0], y) / (2 * hw) == pytest.approx(0.3)


def test_zero_repose_draws_no_nan():
    b = MODELS["cad_wl"].bucket
    m = replace(MATERIALS["soil"], repose_angle_deg=0.0)
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (0.0, 0.0))
    t.material = m
    pose = BucketPose(np.zeros(3), _rot_y(-0.3))
    poly = t.fill_polygon(b, pose, 1.2 * t.bucket_capacity(b, pose))
    assert np.isfinite(poly).all()


@pytest.mark.parametrize("ang", [-0.9, -0.6, -0.3])
@pytest.mark.parametrize("frac", [1.0, 1.3])
def test_carry_heap_polygon_holds_the_payload(ang, frac):
    b = MODELS["cad_wl"].bucket
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (0.0, 0.0))
    t.material = MATERIALS["crushed_stone"]
    pose = BucketPose(np.zeros(3), _rot_y(ang))
    vol = frac * t.bucket_capacity(b, pose)
    poly = t.fill_polygon(b, pose, vol)
    # the drawn cross-section holds the ledger's payload (the heap is capped at h_max)
    assert abs(polygon_area(poly)) * b.width <= vol + 1e-6
    if frac == 1.0:
        assert abs(polygon_area(poly)) * b.width == pytest.approx(vol, rel=1e-3)


@pytest.mark.parametrize("width", [0.4, 0.9])
@pytest.mark.parametrize("frac", [0.8, 1.2])
def test_narrow_bucket_heap_changes_smoothly_with_the_attitude(width, frac):
    """A bucket narrower than its opening (an excavator's): the drawn heap neither stands as
    a spike nor jumps while the bucket turns (2026-12-19). Before, the heap across the width
    became a tent about twice as high as the excess, and the fill polygon switched from the
    heap to the confined shape at h_max in one step (crest -0.6 .. -0.9 m in 0.01 rad)."""
    b = replace(MODELS["cad_wl"].bucket, width=width)
    mat = MATERIALS["crushed_stone"]
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=mat)
    hw = width / 2 - 0.05
    crest = []
    for ang in np.arange(0.4, -1.6, -0.01):
        R = _rot_y(ang)
        s = payload_heap(t, b, BucketPose(np.zeros(3), R), frac * b.struck_capacity, hw,
                         shrink=1.0)
        top = s.top @ R[2]
        ny = top.shape[1]
        crest.append(float((top[:, ny // 2] - np.maximum(top[:, 0], top[:, -1])).max()))
    crest = np.array(crest)
    # under the shoulder ramps' apex (1.5 tan hw) plus the crown (3 x 0.1 tan hw) and the
    # surface noise (at most ~2 x 0.05 x width); the old tent stood at 0.7 .. 1.3 m here
    tan = np.tan(np.radians(mat.repose_angle_deg))
    assert crest.max() <= 1.8 * tan * hw + 0.1 * width
    assert np.abs(np.diff(crest)).max() <= 0.05


def test_blend_fill_is_linear_in_area_and_exact_at_the_ends():
    from coaria.terrain.heightfield import blend_fill
    up = np.array([0.0, 1.0])
    a = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 0.2], [0.0, 0.2]])
    b = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 0.1], [0.5, 0.5], [0.0, 0.1]])
    assert blend_fill(a, b, up, 0.0) is a or np.array_equal(blend_fill(a, b, up, 0.0), a)
    assert np.array_equal(blend_fill(a, b, up, 1.0), b)
    for al in (0.25, 0.5, 0.75):
        p = blend_fill(a, b, up, al)
        want = (1 - al) * abs(polygon_area(a)) + al * abs(polygon_area(b))
        assert abs(polygon_area(p)) == pytest.approx(want, rel=1e-6)
    # tilted frame, a polygon that does not cover all columns of the other
    R = np.array([[np.cos(0.4), -np.sin(0.4)], [np.sin(0.4), np.cos(0.4)]])
    c = np.array([[0.2, 0.0], [0.6, 0.0], [0.6, 0.3], [0.2, 0.3]])
    p = blend_fill(a @ R.T, c @ R.T, up @ R.T, 0.5)
    assert abs(polygon_area(p)) == pytest.approx(
        0.5 * abs(polygon_area(a)) + 0.5 * abs(polygon_area(c)), rel=1e-6)


def test_rounded_heap_grows_steadily_up_to_its_cap():
    """The heap along the bucket is clipped at 0.95 x what its steepest shape holds; until
    2026-12-19 it fell back to that from the full cap in one step (a fifth of its height)."""
    from coaria.terrain.heightfield import rounded_heap_points
    tan, span = 0.84, 0.55
    h_max = span / 2 * tan * 1.5
    a, b, up = np.zeros(2), np.array([span, 0.0]), np.array([0.0, 1.0])
    peaks = [rounded_heap_points(a, b, up, f * h_max * span / 2, tan, h_max)[:, 1].max()
             for f in np.linspace(0.8, 1.3, 51)]
    # no step: before, the peak fell by ~0.06 m at the cap (here 0.4 mm per 1 % at most)
    assert np.abs(np.diff(peaks)).max() <= 0.01
