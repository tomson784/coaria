"""Hybrid "cut" scheme: T0 cut -> particles, settled particles -> T0.
No Genesis: the particle entity is NumPy arrays (as in tests/test_site_granular.py)."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain.granular import (
    GranularPatchSpec,
    cut_to_particles,
    settle_mask,
)
from coaria.terrain.heightfield import BucketGeometry, BucketPose, HeightfieldTerrain

PS = 0.05
VP = PS ** 3


def _terrain(h=0.0):
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (0.0, 0.0))
    t.height[:] = h
    return t


def test_cut_to_particles_count_cells_and_slab():
    t = _terrain()
    removed = np.array([[0.05, 0.0, 0.2], [0.12, 0.01, 0.0]])
    bottom = np.array([[0.3, 0.3, 0.1], [0.2, 0.25, 0.4]])
    pos = cut_to_particles(t, 5, 7, removed, bottom, PS, 10 ** 6)
    total = removed.sum() * t.cell ** 2
    assert len(pos) == int(np.floor(total / VP + 1e-9))
    i = np.floor((pos[:, 0] - t.x0) / t.cell).astype(int) - 5
    j = np.floor((pos[:, 1] - t.y0) / t.cell).astype(int) - 7
    assert removed[i, j].min() > 0  # only cells that were cut
    # stacked from the slab bottom upward, half a particle above it
    assert np.all(pos[:, 2] >= bottom[i, j] + PS / 2 - 1e-12)
    # per cell close to its share (largest remainder: within one particle)
    for a in range(2):
        for b in range(3):
            k = int(((i == a) & (j == b)).sum())
            assert abs(k - removed[a, b] * t.cell ** 2 / total * len(pos)) < 1.0 + 1e-9
    # no two particles on the same spot
    assert len(np.unique(np.round(pos, 6), axis=0)) == len(pos)


def test_cut_to_particles_cap_and_empty():
    t = _terrain()
    removed = np.full((3, 3), 0.1)
    assert len(cut_to_particles(t, 0, 0, removed, np.zeros((3, 3)), PS, 7)) == 7
    assert len(cut_to_particles(t, 0, 0, removed, np.zeros((3, 3)), PS, 0)) == 0
    assert len(cut_to_particles(t, 0, 0, np.zeros((3, 3)), np.zeros((3, 3)), PS, 99)) == 0
    tiny = np.full((2, 2), 0.2 * VP / t.cell ** 2)  # < one particle in total
    assert len(cut_to_particles(t, 0, 0, tiny, np.zeros((2, 2)), PS, 99)) == 0


def test_settle_mask_rules():
    t = _terrain(0.5)
    pos = np.array([
        [1.0, 1.0, 0.5 + PS / 2],        # resting on the surface -> merge
        [1.0, 1.0, 0.3],                 # sunk into T0 -> merge
        [1.0, 1.0, 0.5 + PS / 2 + 0.01],  # just above -> stays
        [1.0, 1.0, 1.5],                 # in the air -> stays
        [-1.0, 1.0, 0.0],                # off the grid -> merge (lost: outside_volume)
        [np.nan, 1.0, 1.0],              # non-finite -> merge (lost)
        [1.2, 1.2, 0.4],                 # sunk but held by the bucket -> stays
    ])
    held = np.array([0, 0, 0, 0, 0, 0, 1], bool)
    assert settle_mask(pos, t, PS, held).tolist() == [1, 1, 0, 0, 1, 1, 0]
    assert settle_mask(pos[2:3], t, PS, tol=0.02).tolist() == [True]


def _bucket():
    geom = BucketGeometry(width=1.0, profile_xz=((0.0, 0.0), (0.6, 0.0), (0.6, 0.5),
                                                  (0.0, 0.5)),
                          edge_xz=(0.6, 0.0), lip_xz=(0.6, 0.5))
    return geom


def _tall_bucket():
    """_bucket 1 m tall: a 0.8 m pile never stands above it. Material above a bucket's top
    plate is shoved aside, not loaded (HeightfieldTerrain._opening_share, 2026-12-16); these
    tests are about the cut sink, so all of the cut comes in through the opening."""
    return BucketGeometry(width=1.0, profile_xz=((0.0, 0.0), (0.6, 0.0), (0.6, 1.0),
                                                 (0.0, 1.0)),
                          edge_xz=(0.6, 0.0), lip_xz=(0.6, 1.0))


def test_heightfield_cut_exclusive_pushes_rest_and_reports_last_cut():
    t = _terrain()
    t.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
    geom = _tall_bucket()
    pose = BucketPose(np.array([1.2, 2.0, 0.05]), np.eye(3), np.array([0.5, 0.0, 0.0]))
    seen = {}

    def sink(dv, g, p):
        _i0, _j0, removed, new_h = t.last_cut
        seen.update(dv=dv, removed=float(removed.sum()) * t.cell ** 2, cap=t.last_capacity)
        assert new_h.shape == removed.shape
        return 0.5 * dv
    total0 = t.total_volume()
    t.cut_sink, t.cut_exclusive = sink, True
    rep = t.interact(geom, pose, 0.01)
    assert rep.cut_volume > 0
    assert seen["removed"] == pytest.approx(seen["dv"])
    assert t.payload_volume == 0.0  # exclusive: nothing into the T0 payload
    assert rep.pushed == pytest.approx(0.5 * rep.cut_volume)
    assert t.last_cut is None
    # the sink took half of the cut out of the ledger (the caller books it elsewhere)
    assert t.total_volume() == pytest.approx(total0 - 0.5 * rep.cut_volume)
    # not exclusive: the rest goes into the payload as before
    t2 = _terrain()
    t2.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
    t2.cut_sink = lambda dv, g, p: 0.5 * dv
    rep2 = t2.interact(geom, pose, 0.01)
    assert t2.payload_volume > 0 and rep2.to_payload > 0


# ------------------------------------------------------------- patch with a NumPy entity
class _NpEntity:
    def __init__(self, n):
        self.pos = np.zeros((n, 3))
        self.vel = np.zeros((n, 3))
        self.active = np.zeros(n, bool)

    def set_particles_pos(self, p, idx):
        self.pos[np.asarray(idx)] = np.asarray(p)

    def set_particles_vel(self, v, idx):
        self.vel[np.asarray(idx)] = np.asarray(v)

    def set_particles_active(self, flags):
        self.active[:] = np.asarray(flags)

    def get_particles_pos(self):
        return self.pos

    def get_particles_active(self):
        return self.active


def _np_patch(spec):
    from coaria.backends.genesis_granular import GenesisParticlePatch

    class NpPatch(GenesisParticlePatch):
        def __init__(self):
            self.spec, self.state, self.surface_revision, self.n_active = spec, "idle", 0, 0
            self._surface = self._pos = None
            self.in_bucket_volume, self.nonfinite, self.want_overlay = 0.0, 0, False
            self.entity = _NpEntity(spec.budget)
            self.stats = {k: 0.0 for k in ("read_ms", "to_payload_m3", "to_ground_m3",
                                            "to_outside_m3", "converted_m3", "converted_last_m3",
                                            "remainder_m3", "to_held_m3")}
            self.stats.update(activations=0, releases=0, reads=0, n_outside=0,
                              active_mismatch=0, activate_ms=[], release_ms=[])

        def _t(self, a, dtype=None):
            return np.asarray(a)

        def _idx(self, n):
            return np.arange(n)

        def _idx_of(self, idx):
            return np.asarray(idx)

        def _upload_flags(self, mask):
            self.entity.active[:] = mask

    return NpPatch()


def _ledger(t):
    return t.total_volume()


def test_patch_spawn_merge_release_keeps_the_ledger():
    t = _terrain(1.0)
    spec = GranularPatchSpec("mpm", (0.5, 0.5, 3.5, 3.5), 0.0, 2.6, PS, 400)
    pt = _np_patch(spec)
    total0 = _ledger(t)
    # cut 0.02 m^3 out of T0 by hand and spawn it in the air above a cell
    removed = np.zeros((2, 2))
    removed[:] = 0.02 / (4 * t.cell ** 2)
    t.height[10:12, 10:12] -= removed
    pos = cut_to_particles(t, 10, 10, removed, t.height[10:12, 10:12], PS, pt.free_slots())
    pos[:, 2] += 1.0  # in the air: nothing settles yet
    n = pt.spawn(t, pos, np.array([0.1, 0.0, 0.0]))
    assert n == len(pos) == 160 and pt.n_active == 160 and pt.state == "active"
    rest = 0.02 - n * VP  # cut volume not turned into particles (here 0)
    assert _ledger(t) + rest == pytest.approx(total0)
    assert pt.check(t) == []
    assert np.allclose(pt.entity.vel[pt.entity.active], [0.1, 0.0, 0.0])
    # nothing touches the ground yet
    assert pt.merge(t, lambda p: np.zeros(len(p), bool)).count == 0
    # 40 fall onto the surface, 10 fall off the grid: they merge; the rest are "held"
    idx = np.flatnonzero(pt.entity.active)
    pt.entity.pos[idx[:40], 2] = t.height[11, 11] - 0.01
    pt.entity.pos[idx[40:50], 0] = -5.0
    held_ids = set(idx[100:].tolist())

    def in_bucket(p):  # the bucket holds the particles with ids >= 100
        return np.array([tuple(q) in {tuple(pt.entity.pos[k]) for k in held_ids} for q in p])
    rel = pt.merge(t, in_bucket)
    assert rel.n_ground == 40 and rel.n_outside == 10
    assert pt.n_active == 110 and pt.check(t) == []
    assert _ledger(t) == pytest.approx(total0)
    # slots are reused
    assert pt.free_slots() == 400 - 110
    # leaving the region: held -> T0 payload, the other 50 stay active
    rel = pt.release_held(t, in_bucket)
    assert rel.n_payload == 60 and t.payload_volume == pytest.approx(60 * VP)
    assert pt.n_active == 50 and pt.state == "active" and pt.check(t) == []
    assert _ledger(t) == pytest.approx(total0)
    # the last ones settle -> idle
    pt.entity.pos[pt.entity.active, 2] = 0.0
    pt.merge(t, lambda p: np.zeros(len(p), bool))
    assert pt.n_active == 0 and pt.state == "idle" and t.dynamic_volume == 0.0
    assert _ledger(t) == pytest.approx(total0)


def test_capture_moves_particles_out_of_the_ledger():
    t = _terrain(0.0)
    spec = GranularPatchSpec("mpm", (0.5, 0.5, 3.5, 3.5), 0.0, 2.6, PS, 100)
    pt = _np_patch(spec)
    pos = np.column_stack([np.linspace(1.0, 3.0, 40), np.full(40, 2.0), np.full(40, 1.0)])
    pt.spawn(t, pos)
    total0 = _ledger(t)
    bed = {"v": 0.0}

    def sink(p):  # a "truck bed" that takes every particle it is given
        bed["v"] += len(p) * VP
        return len(p) * VP
    cur = pt.entity.pos[pt._active_idx()]
    n = pt.capture(t, lambda p: p[:, 0] > 2.0, sink, pos=cur)
    assert n == 20 and pt.n_active == 20 and pt.check(t) == []
    assert _ledger(t) + bed["v"] == pytest.approx(total0)
    assert pt.stats["captured"] == 20
    # a sink that loses volume is refused, nothing changed
    with pytest.raises(ValueError):
        pt.capture(t, lambda p: np.ones(len(p), bool), lambda p: 0.0)
    assert pt.n_active == 20
    # everything captured -> idle
    pt.capture(t, lambda p: np.ones(len(p), bool), sink)
    assert pt.n_active == 0 and pt.state == "idle" and t.dynamic_volume == 0.0
    assert _ledger(t) + bed["v"] == pytest.approx(total0)


def test_spawn_rejects_overflow_and_nan():
    t = _terrain()
    spec = GranularPatchSpec("mpm", (0.5, 0.5, 3.5, 3.5), 0.0, 2.6, PS, 10)
    pt = _np_patch(spec)
    with pytest.raises(ValueError):
        pt.spawn(t, np.ones((11, 3)))
    with pytest.raises(ValueError):
        pt.spawn(t, np.array([[np.nan, 1.0, 1.0]]))
    assert pt.n_active == 0 and t.dynamic_volume == 0.0


# ------------------------------------------------------------- CutFeeder with T0 interact
def test_cut_feeder_full_cycle_keeps_the_ledger():
    from coaria.terrain.granular_lifecycle import CutFeeder
    t = _terrain()
    t.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
    spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 2.6, PS, 30000)
    pt = _np_patch(spec)
    geom = _bucket()
    fd = CutFeeder(pt, geom, "bucket")
    total0 = t.total_volume()
    fd.arm(t)
    assert t.cut_sink == fd.sink and t.cut_exclusive
    pose = BucketPose(np.array([1.2, 2.0, 0.05]), np.eye(3), np.array([0.5, 0.0, 0.0]))
    pushed = 0.0
    for k in range(20):  # drive the bucket into the pile
        pose = BucketPose(pose.origin + np.array([0.02, 0.0, 0.0]), np.eye(3), pose.velocity)
        rep = t.interact(geom, pose, 0.01)
        pushed += rep.pushed
    assert pt.n_active > 0 and t.payload_volume == 0.0
    assert t.total_volume() == pytest.approx(total0)  # T0 + dynamic (particles) is exact
    assert pt.check(t) == []
    # spawned inside the bucket at its pose of the time (the NumPy entity does not move them;
    # the bucket advanced 0.4 m since the first spawn)
    pos = pt.entity.pos[pt.entity.active] - pose.origin
    assert np.all((pos[:, 0] >= -0.4) & (pos[:, 0] <= 0.6) & (np.abs(pos[:, 1]) <= 0.5))
    # the lattice (1440 slots) fills first; past it the cut location (up to the pile top)
    from coaria.terrain.granular import bucket_fill_lattice
    n_lat = len(bucket_fill_lattice(geom, PS))
    # 0.6 x 0.5 x 1.0 m bucket, margin plate thickness + psize / 4 (0.0625 m)
    assert n_lat == 10 * 8 * 18
    inside = (pos[:, 2] >= 0.0) & (pos[:, 2] <= 0.5)
    assert inside.sum() >= min(pt.n_active, n_lat)
    assert np.all(pos[:, 2] <= 0.8 + PS)
    # capacity bound: never more particles than the bucket capacity at the time
    assert pt.n_active * VP <= geom.struck_capacity * 2

    def hold(p):  # everything spawned is "held" (the NumPy entity does not move particles)
        q = p - pose.origin
        return (q[:, 0] >= -0.4) & (q[:, 0] <= 0.6) & (np.abs(q[:, 1]) <= 0.5) & (q[:, 2] <= 0.6)
    fd.refresh(t, hold)
    assert t.total_volume() == pytest.approx(total0)
    n_held = pt.n_active
    rel = fd.disarm(t, hold)
    assert rel.n_payload == n_held and t.payload_volume == pytest.approx(n_held * VP)
    assert t.cut_sink is None and not t.cut_exclusive and not fd.armed
    assert t.total_volume() == pytest.approx(total0) and pt.check(t) == []
    # disarmed: the T0 bucket takes the cut again (payload grows)
    pose = BucketPose(pose.origin + np.array([0.1, 0.0, 0.0]), np.eye(3), pose.velocity)
    before = t.payload_volume
    t.interact(geom, pose, 0.01)
    assert t.payload_volume >= before


def test_cut_feeder_respects_domain_and_slots():
    from coaria.terrain.granular_lifecycle import CutFeeder
    t = _terrain()
    t.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
    spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 2.6, PS, 50)
    pt = _np_patch(spec)
    fd = CutFeeder(pt, _bucket(), "cut", in_domain=lambda p: p[:, 1] < 2.0)  # half the width
    fd.arm(t)
    total0 = t.total_volume()
    pose = BucketPose(np.array([1.25, 2.0, 0.05]), np.eye(3), np.zeros(3))
    for k in range(10):
        pose = BucketPose(pose.origin + np.array([0.03, 0.0, 0.0]), np.eye(3), np.zeros(3))
        t.interact(_bucket(), pose, 0.01)
    assert 0 < pt.n_active <= 50  # the slot budget bounds the live particles
    assert np.all(pt.entity.pos[pt.entity.active][:, 1] < 2.0)
    assert t.total_volume() == pytest.approx(total0) and pt.check(t) == []
    with pytest.raises(ValueError):
        CutFeeder(pt, _bucket(), "air")


def test_patch_carry_moves_the_selected_particles_rigidly():
    """A kinematic tool pose jump carries the held particles (positions only)."""
    from coaria.robots.kinematics import axis_angle
    t = _terrain(1.0)
    spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 2.6, PS, 100)
    pt = _np_patch(spec)
    pos = np.array([[1.0, 1.0, 0.3], [1.1, 1.0, 0.3], [3.0, 3.0, 0.2]])
    t.height[10, 10] -= 3 * VP / t.cell ** 2  # take the volume out of T0 by hand
    pt.spawn(t, pos, np.zeros(3))
    total0 = t.total_volume()
    Ta = np.eye(4)
    Ta[:3, 3] = (1.0, 1.0, 0.0)
    Tb = np.eye(4)
    Tb[:3, :3] = axis_angle(np.array([0.0, 0.0, 1.0]), np.pi / 2)
    Tb[:3, 3] = (1.0, 1.0, 0.1)
    n = pt.carry(lambda p: p[:, 0] < 2.0, Ta, Tb)
    assert n == 2 and pt.stats["carried"] == 2
    moved = pt.entity.pos[pt.entity.active]
    np.testing.assert_allclose(moved[0], [1.0, 1.0, 0.4], atol=1e-12)
    np.testing.assert_allclose(moved[1], [1.0, 1.1, 0.4], atol=1e-12)
    np.testing.assert_allclose(moved[2], [3.0, 3.0, 0.2])  # not selected: untouched
    assert t.total_volume() == pytest.approx(total0) and pt.check(t) == []
    assert pt.carry(lambda p: np.zeros(len(p), bool), Ta, Tb) == 0


def test_cut_feeder_calm_sets_the_spawn_velocity():
    """A kinematic machine gives its cut particles the calm velocity (0 on a pose
    jump), the default keeps the tool velocity."""
    from coaria.terrain.granular_lifecycle import CutFeeder
    for calm, want in ((None, 0.5), (lambda p: BucketPose(p.origin, p.rotation, np.zeros(3)),
                                     0.0)):
        t = _terrain(1.0)
        t.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
        spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 2.6, PS, 30000)
        pt = _np_patch(spec)
        fd = CutFeeder(pt, _bucket(), "bucket")
        fd.calm = calm
        fd.arm(t)
        pose = BucketPose(np.array([1.2, 2.0, 0.05]), np.eye(3), np.array([0.5, 0.0, 0.0]))
        for _ in range(10):
            pose = BucketPose(pose.origin + np.array([0.02, 0.0, 0.0]), np.eye(3),
                              pose.velocity)
            t.interact(_bucket(), pose, 0.01)
        assert pt.n_active > 0
        v = pt.entity.vel[pt.entity.active]
        np.testing.assert_allclose(v[:, 0], want)


def test_cut_feeder_room_bounded_by_the_plate_outline():
    """The feeder spawns no more than the plate outline holds (`plate_hold_volume`), even
    when the T0 capacity (profile_xz) is larger: the held volume, counted inside the plate
    outline, could not reach the room while digging and the bucket was overfilled
    (cad_backhoe, 2026-12-19). Only for plates with their own lip (`plate_lip_xz`, the backhoe
    buckets); without it (cad_wl) the T0 capacity alone, as before."""
    from dataclasses import replace

    from coaria.terrain.granular import plate_hold_volume
    from coaria.terrain.granular_lifecycle import CutFeeder
    full = _tall_bucket()
    small = replace(full, plate_outline_xz=((0.0, 0.0), (0.6, 0.0), (0.6, 0.2), (0.0, 0.2)),
                    plate_lip_xz=(0.6, 0.2))
    nolip = replace(small, plate_lip_xz=None)
    cap = plate_hold_volume(small)
    assert cap == pytest.approx(0.6 * 0.2 * 1.0) and cap < full.struck_capacity
    assert plate_hold_volume(full) == pytest.approx(full.struck_capacity)
    n = {}
    for name, geom in (("full", full), ("small", small), ("nolip", nolip)):
        t = _terrain()
        t.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
        spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 2.6, PS, 30000)
        pt = _np_patch(spec)
        fd = CutFeeder(pt, geom, "bucket")
        total0 = t.total_volume()
        fd.arm(t)
        pose = BucketPose(np.array([1.2, 2.0, 0.05]), np.eye(3), np.array([0.5, 0.0, 0.0]))
        for _ in range(40):
            pose = BucketPose(pose.origin + np.array([0.02, 0.0, 0.0]), np.eye(3), pose.velocity)
            t.interact(geom, pose, 0.01)
        assert t.total_volume() == pytest.approx(total0) and pt.check(t) == []
        n[name] = pt.n_active
    assert n["small"] * VP <= cap + 1e-9
    assert n["full"] > n["small"]  # the T0 capacity alone lets more in
    assert n["nolip"] == n["full"]  # no plate lip (cad_wl): the T0 capacity, unchanged


def test_cut_feeder_past_the_lattice_inside_the_plates_rotated(monkeypatch):
    """Past the lattice the feeder moves the cut positions inside the plates in the bucket
    frame (`(pos - origin) @ R`, then back): checked with a yawed bucket, where R is not the
    identity. Without a plate lip the cut positions are kept (cad_wl, unchanged)."""
    from dataclasses import replace

    from coaria.robots.kinematics import axis_angle
    from coaria.terrain import granular_lifecycle as GL
    from coaria.terrain.granular import _shrunk_outline, bucket_fill_lattice
    from coaria.terrain.granular_lifecycle import CutFeeder
    from coaria.terrain.tool_plates import PLATE_THICKNESS
    cut_b = []  # the cut positions in the bucket frame, as clamp_into_plates gets them
    real = GL.clamp_into_plates
    monkeypatch.setattr(GL, "clamp_into_plates",
                        lambda pb, geom, ps: (cut_b.append(np.array(pb)), real(pb, geom, ps))[1])
    g = replace(_tall_bucket(), plate_outline_xz=((0.0, 0.0), (0.6, 0.0), (0.6, 0.2), (0.0, 0.2)),
                plate_lip_xz=(0.6, 0.2))
    n_lat = len(bucket_fill_lattice(g, PS))
    m = PLATE_THICKNESS + PS / 4
    poly = _shrunk_outline(g, m)
    lo, hi = poly.min(0), poly.max(0)
    yaw = 1.0
    R = axis_angle(np.array([0.0, 0.0, 1.0]), yaw)
    fwd = R[:, 0]
    seen, cur = [], {}  # spawn positions in the bucket frame; the pose origin of the tick
    for geom, bounded in ((g, True), (replace(g, plate_lip_xz=None), False)):
        t = _terrain()
        t.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
        spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 2.6, PS, 30000)
        pt = _np_patch(spec)
        seen.clear()
        cut_b.clear()
        fd = CutFeeder(pt, geom, "bucket",
                       in_domain=lambda p: (seen.append((p - cur["o"]) @ R)
                                            or np.ones(len(p), bool)))
        total0 = t.total_volume()
        fd.arm(t)
        o = np.array([2.0, 2.0, 0.05]) - 0.9 * fwd
        for _ in range(40):
            o = o + 0.02 * fwd
            cur["o"] = o
            t.interact(geom, BucketPose(o, R, 0.5 * fwd), 0.01)
        assert t.total_volume() == pytest.approx(total0) and pt.check(t) == []
        pb = np.concatenate(seen)
        assert len(pb) > n_lat  # spawned past the lattice
        rest = pb[n_lat:]
        xin = ((rest[:, 0] >= lo[0] - 1e-9) & (rest[:, 0] <= hi[0] + 1e-9)
               & (rest[:, 2] >= lo[1] - 1e-9) & (rest[:, 2] <= hi[1] + 1e-9)
               & (np.abs(rest[:, 1]) <= geom.width / 2 - m + 1e-9))
        if bounded:
            assert xin.all()
            # the cut cells lie under the bucket: in its frame x within the bucket length, |y|
            # within the half width (+ a cell); a wrong frame (e.g. R.T) puts them elsewhere
            cb = np.concatenate(cut_b)
            assert len(cb) == len(rest)
            assert (cb[:, 0] > -0.2).all() and (cb[:, 0] < 0.8).all()
            assert (np.abs(cb[:, 1]) <= geom.width / 2 + t.cell).all()
        else:
            assert not xin.all()  # the cut positions, above the plates
