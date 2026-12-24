"""Rocks in and around the bucket (2026-12-07).

CPU only (no Genesis): the payload polygon and its display rocks when the pile holds the
payload in, the rigid-rock settle rule, the cut_sink cap on a GrainPool without a scene, and the
surface-rock redraw throttle of WLVisuals.
"""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_wl import BucketPose, GenesisWLConfig, GrainPool, grain_settle_mask
from coaria.backends.wl_visuals import WLVisuals
from coaria.robots.wheel_loader import MODELS


def _mask(in_bucket, rel_v, age, t_in, n_free=40, settle_time=0.8):
    a = [np.asarray(v, float) for v in (rel_v, age, t_in)]
    return grain_settle_mask(np.asarray(in_bucket, bool), *a, n_free, settle_time).tolist()


def test_rock_in_bucket_merges_after_settle_time_even_when_tumbling():
    # rel_v 1.2 m/s: rocks in a moving bucket rarely calm down (old rule kept them ~forever)
    assert _mask([True, True], [1.2, 1.2], [0.9, 0.9], [0.5, 0.85]) == [False, True]


def test_rock_outside_bucket_never_merges_into_payload():
    assert _mask([False], [0.0], [10.0], [5.0], n_free=0) == [False]


def test_old_calm_rule_still_applies():
    # calm, older than 4 s (t_in reset by a short bounce) / pool nearly empty
    assert _mask([True, True, True], [0.2, 0.2, 0.2], [4.5, 1.5, 0.5], [0.1, 0.1, 0.1]) \
        == [True, False, False]
    assert _mask([True], [0.2], [1.5], [0.1], n_free=5) == [True]


def _pool(n=20, bucket_max=12):
    cfg = GenesisWLConfig(grain_spawn_rate=1000.0, grain_bucket_max=bucket_max)
    terrain = SimpleNamespace(dynamic_volume=0.0)
    be = SimpleNamespace(cfg=cfg, _tick=0, terrain=terrain)
    p = object.__new__(GrainPool)
    p.be, p.n = be, n
    p.radius = np.full(n, 0.2)
    p.vol = np.full(n, 0.01)
    p.active = np.zeros(n, bool)
    p.t_spawn, p.t_rest, p.t_in = np.zeros(n), np.zeros(n), np.zeros(n)
    p.in_bucket_count = 0
    p._rate_acc = 0.0
    p.stats = {"spawned": 0, "to_ground": 0, "to_payload": 0}
    p._set = lambda idx, pos, vel: None  # no scene
    return p


def test_cut_sink_spawns_no_more_than_the_bucket_cap():
    p = _pool()
    geom = MODELS["cad_wl"].bucket
    pose = BucketPose(np.zeros(3), np.eye(3))
    p.in_bucket_count = 9
    taken = p.cut_sink(1.0, geom, pose)  # rate 1000/s -> 10 per call before the cap
    assert int(p.active.sum()) == 3
    assert np.isclose(taken, 0.03) and np.isclose(p.be.terrain.dynamic_volume, 0.03)
    # the new rocks count at once: a second physics tick before update() spawns nothing
    assert p.in_bucket_count == 12
    assert p.cut_sink(1.0, geom, pose) == 0.0  # the cut stays heightfield payload
    assert int(p.active.sum()) == 3


def test_surface_rocks_redrawn_after_a_cut_inside_the_throttle_window():
    v = object.__new__(WLVisuals)
    v._rocks_revision, v._last_rock_draw = 5, 1.0
    assert not v._rocks_due(6, 1.1)  # throttled
    assert v._rocks_due(6, 1.25)  # same revision later: still redrawn (was skipped before)
    v._rocks_revision = 6
    assert not v._rocks_due(6, 2.0)  # nothing changed
    assert v._rocks_due(6, 1.05, force=True)


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _signed_dist(p, poly):
    d = np.full(len(p), np.inf)
    for k in range(len(poly)):
        a, c = poly[k], poly[(k + 1) % len(poly)]
        nx, nz = -(c[1] - a[1]), c[0] - a[0]
        ln = np.hypot(nx, nz)
        if ln > 1e-6:
            d = np.minimum(d, ((p[:, 0] - a[0]) * nx + (p[:, 2] - a[1]) * nz) / ln)
    return d


def test_fill_polygon_confined_payload_is_drawn_inside_the_bucket():
    """Cutting edge lowest (pile holds the payload in): no free-surface segment to heap on.
    Before, fill_polygon returned a polygon without area here."""
    from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain, polygon_area
    b = MODELS["cad_wl"].bucket
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS["coarse_rock"])
    pose = BucketPose(np.zeros(3), _rot_y(0.3))
    assert t.bucket_capacity(b, pose, confined=False) < 0.05  # free bucket holds ~nothing
    cap = abs(polygon_area(np.asarray(b.profile_xz))) * b.width
    for vol in (0.4, 2.0, 0.99 * cap):
        poly = t.fill_polygon(b, pose, vol)
        assert abs(polygon_area(poly)) * b.width == pytest.approx(vol, rel=0.02)
    # more than the bucket holds: the full interior plus a repose heap on the opening (it
    # faces up here), the apex capped at 1.5 x repose (2026-12-08; was the interior only)
    over = abs(polygon_area(t.fill_polygon(b, pose, 2 * cap))) * b.width
    assert cap < over < 2 * cap


def test_payload_display_rocks_stay_in_the_bucket():
    """Display rocks of the payload sit on its top (payload_rock_select, 2026-12-08; replaced
    payload_rock_mask): none without a payload, all inside the bucket in the confined attitude."""
    from coaria.backends.wl_visuals import payload_heap, payload_rock_select
    from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain
    b = MODELS["cad_wl"].bucket
    prof = np.asarray(b.profile_xz)
    rng = np.random.default_rng(0)
    m = 1500
    a, s, r = rng.uniform(0.03, 0.97, m), rng.uniform(-0.9, 0.9, m), rng.uniform(0.05, 0.1, m)
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS["coarse_rock"])
    pose = BucketPose(np.zeros(3), _rot_y(0.3))
    assert payload_heap(t, b, pose, 0.0, b.width / 2) is None
    assert len(payload_rock_select(None, a, s, r)[0]) == 0
    for vol in (0.4, 3.0):  # confined attitude (cutting edge lowest)
        surf = payload_heap(t, b, pose, vol, b.width / 2 - 0.08)
        idx, pos = payload_rock_select(surf, a, s, r)
        assert 0 < len(idx) <= 300
        # inside, or out through the open front by at most the crown + noise (the heap
        # bulges into the pile in front, 2026-12-08), never behind or below the bucket
        d = _signed_dist(pos, prof)
        assert (d > -0.2).all()
        out = d < -0.03
        if out.any():
            e, lip = np.asarray(b.edge_xz), np.asarray(b.lip_xz)
            n = np.array([-(lip - e)[1], (lip - e)[0]])
            n /= np.linalg.norm(n)
            n *= np.sign(n @ (e - prof.mean(0)))  # outward normal of the opening
            assert ((pos[out][:, [0, 2]] - e) @ n > 0.02).all()
