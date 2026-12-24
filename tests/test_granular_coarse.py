"""Coarse particles (psize = k cell, k >= 2: 0.2 / 0.3 m on the 0.1 m grid).
Pure NumPy: the particle entity is NumPy arrays (as in tests/test_granular_hybrid.py)."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")

from test_granular_hybrid import _bucket, _np_patch, _tall_bucket

from coaria.terrain.granular import (
    GranularPatchSpec,
    bucket_fill_lattice,
    columns_to_particles,
    cut_to_particles,
    lattice_ratio,
    particles_to_columns,
    settle_mask,
    surface_proxy,
)
from coaria.terrain.granular_lifecycle import (
    CutFeeder,
    particles_to_vessel,
    vessel_to_particles,
)
from coaria.terrain.granular_profile import (
    GranularProfile,
    grid_density_for,
    hold_tol,
    particle_budget_for,
)
from coaria.terrain.heightfield import BucketPose, HeightfieldTerrain
from coaria.terrain.protocol import ledger_errors

CELL = 0.1
SIZES = [(0.2, 2), (0.3, 3)]


def _terrain():
    t = HeightfieldTerrain(8.0, 6.0, CELL, (-1.0, -3.0))
    t.add_pile((3.0, 0.0), 1.4, 0.7, 0.3)
    return t


def _spec(ps, **kw):
    d = {"kind": "mpm", "region": (1.05, -2.0, 5.0, 2.0), "psize": ps, "budget": 10 ** 6}
    d.update(kw)
    return GranularPatchSpec(**d)


# ------------------------------------------------------------------------ validation
def test_lattice_ratio_and_validate():
    assert lattice_ratio(0.1, 0.05) == (2, 1)
    assert lattice_ratio(0.1, 0.1) == (1, 1)
    assert lattice_ratio(0.1, 0.2) == (1, 2)
    assert lattice_ratio(0.1, 0.3) == (1, 3)  # 0.3 / 0.1 = 2.9999999999999996
    assert lattice_ratio(0.1, 0.1 / 3) == (3, 1)
    t = _terrain()
    for ps in (0.05, 0.1, 0.2, 0.3, 0.4):
        _spec(ps).validate(t)
    for ps in (0.03, 0.15, 0.25, 0.07):
        with pytest.raises(ValueError, match="multiple"):
            _spec(ps).validate(t)
    with pytest.raises(ValueError):
        lattice_ratio(0.0, 0.1)


# ------------------------------------------------------------------- region scheme
@pytest.mark.parametrize("ps,k", SIZES)
def test_columns_to_particles_blocks_exact(ps, k):
    t = _terrain()
    v0 = t.total_volume()
    h0 = t.height.copy()
    spec = _spec(ps)
    need = spec.required(t)
    counts = spec.counts(t)
    conv = columns_to_particles(t, spec)
    vp = ps ** 3
    n = len(conv.pos)
    assert n == need == int(counts.sum()) == int(conv.counts.sum()) > 20
    assert conv.volume == pytest.approx(n * vp, rel=1e-12)
    t.dynamic_volume += conv.volume
    assert ledger_errors(t, v0) == []
    si, sj = spec.cells(t)
    # remainder below one particle per k x k block of the global grid
    rem = (t.height[si, sj] - t.base[si, sj]) * CELL ** 2
    assert rem.min() >= 0.0
    gi = np.arange(si.start, si.stop) // k
    gj = np.arange(sj.start, sj.stop) // k
    for bi in np.unique(gi):
        for bj in np.unique(gj):
            assert rem[np.ix_(gi == bi, gj == bj)].sum() < vp * (1 + 1e-9)
    assert conv.remainder == pytest.approx(rem.sum(), rel=1e-12)
    out = np.ones_like(t.height, bool)
    out[si, sj] = False
    assert np.array_equal(t.height[out], h0[out])
    # positions: block centres inside the region cells, one particle per layer above the base
    x0r = t.x0 + si.start * CELL
    x1r = t.x0 + si.stop * CELL
    assert conv.pos[:, 0].min() >= x0r and conv.pos[:, 0].max() <= x1r
    assert np.all(conv.pos[:, 2] >= ps / 2 - 1e-12)
    xy = np.unique(np.round(conv.pos[:, :2], 9), axis=0)
    assert len(np.unique(np.round(conv.pos, 9), axis=0)) == n  # no two on the same spot
    # interior blocks: centre at the block centre of the global grid
    bx = (xy[:, 0] - t.x0) / (k * CELL)
    inner = (xy[:, 0] > x0r + k * CELL) & (xy[:, 0] < x1r - k * CELL)
    assert np.allclose(bx[inner] - np.floor(bx[inner]), 0.5)
    # back to T0 where they are: exact ledger, heights back up to one particle per block
    rel = particles_to_columns(t, conv.pos, ps)
    t.dynamic_volume -= rel.volume
    assert rel.n_ground == n and rel.n_outside == 0
    assert ledger_errors(t, v0) == []
    assert abs(t.dynamic_volume) < 1e-12
    # no spikes: per cell at most what the column under it held plus one particle's share
    assert np.max(t.height - h0) < vp / (k * CELL) ** 2 * 1.01 + 1e-9


@pytest.mark.parametrize("ps,k", SIZES)
def test_columns_to_particles_budget_and_partial_blocks(ps, k):
    t = HeightfieldTerrain(3.0, 3.0, CELL, (0.0, 0.0))
    t.height[:] = 1.0
    # region of 5 x 4 cells starting at cell 3 (not block aligned): partial edge blocks
    spec = GranularPatchSpec("mpm", (0.3, 0.3, 0.8, 0.7), 0.0, 3.0, ps, 10 ** 6)
    si, sj = spec.cells(t)
    assert (si.start, si.stop, sj.start, sj.stop) == (3, 8, 3, 7)
    n = spec.required(t)
    with pytest.raises(ValueError, match="budget"):
        columns_to_particles(t, GranularPatchSpec("mpm", spec.region, 0.0, 3.0, ps, n - 1))
    assert np.all(t.height == 1.0)
    conv = columns_to_particles(t, spec)
    assert len(conv.pos) == n
    assert float(np.sum(1.0 - t.height)) * CELL ** 2 == pytest.approx(n * ps ** 3, rel=1e-12)
    assert np.all(t.height[si, sj] >= 0.0)
    # every particle above the region cells
    assert np.all((conv.pos[:, 0] > 0.3) & (conv.pos[:, 0] < 0.8))
    assert np.all((conv.pos[:, 1] > 0.3) & (conv.pos[:, 1] < 0.7))


@pytest.mark.parametrize("ps,k", SIZES)
def test_vessel_round_trip_coarse(ps, k):
    from test_granular_lifecycle import _vessel

    from coaria.terrain.vessel import VesselLoad
    v = _vessel(2.5)
    assert isinstance(v, VesselLoad)
    v0 = v.volume
    conv = vessel_to_particles(v, ps, 10 ** 6)
    assert len(conv.pos) > 0
    assert abs(v.volume + conv.volume - v0) <= 1e-9 * v0
    back = particles_to_vessel(v, conv.pos, ps)
    assert back == pytest.approx(conv.volume, rel=1e-12)
    assert abs(v.volume - v0) <= 1e-9 * v0
    # a particle on (outside) a wall still counts in full, spread over the edge cells only
    h = v.hf
    h1 = h.height.copy()
    x_wall = h.x0 + h.nx * h.cell + 0.05
    assert particles_to_vessel(v, np.array([[x_wall, h.y0 + 0.5, 0.3]]), ps) == \
        pytest.approx(ps ** 3)
    d = h.height - h1
    assert float(d.sum()) * h.cell_area == pytest.approx(ps ** 3, rel=1e-12)
    assert np.all(d[: h.nx - k] == 0.0)
    assert d.max() <= ps ** 3 / h.cell_area / k + 1e-12


# ------------------------------------------------------------------ particles -> T0
@pytest.mark.parametrize("ps,k", SIZES)
def test_particles_to_columns_footprint(ps, k):
    t = HeightfieldTerrain(2.0, 2.0, CELL, (0.0, 0.0))
    vp = ps ** 3
    pts = np.array([[1.0, 1.0, 0.2],       # aligned on cell edges
                    [0.537, 1.21, 0.2],    # unaligned
                    [0.02, 1.98, 0.2],     # corner of the grid: clipped, renormalised
                    [-0.5, 1.0, 0.0],      # off the grid -> outside
                    [1.0, 1.0, -0.5]])     # below the floor -> outside
    v0 = t.total_volume()
    rel = particles_to_columns(t, pts, ps)
    assert (rel.n_ground, rel.n_outside) == (3, 2)
    assert t.total_volume() == pytest.approx(v0 + 5 * vp, rel=1e-12)
    assert float(t.height.sum()) * CELL ** 2 == pytest.approx(3 * vp, rel=1e-12)
    assert t.outside_volume == pytest.approx(2 * vp, rel=1e-12)
    one = vp / CELL ** 2  # all of a particle on one cell (the old spike)
    t2 = HeightfieldTerrain(2.0, 2.0, CELL, (0.0, 0.0))
    particles_to_columns(t2, pts[:2], ps)
    assert t2.height.max() <= one / k ** 2 * (1 + 1e-9)  # interior: no spike
    assert np.count_nonzero(t2.height[:, :] > 0) >= 2 * k * k
    # each particle's share stays within its footprint (+ the cells it partly overlaps)
    nz = np.argwhere(t2.height > 0)
    xs = (nz[:, 0] + 0.5) * CELL
    assert np.all(np.minimum(np.abs(xs - 1.0), np.abs(xs - 0.537)) <= ps / 2 + CELL / 2 + 1e-9)
    # psize <= cell: unchanged (one cell)
    t3 = HeightfieldTerrain(2.0, 2.0, CELL, (0.0, 0.0))
    particles_to_columns(t3, np.array([[1.03, 1.07, 0.0]]), 0.05)
    assert np.count_nonzero(t3.height) == 1


def test_floor_tol_default():
    t = HeightfieldTerrain(2.0, 2.0, CELL, (0.0, 0.0))
    # 0.05: 2 psize = 0.1 (as before)
    assert particles_to_columns(t, np.array([[1.0, 1.0, -0.09]]), 0.05).n_ground == 1
    assert particles_to_columns(t, np.array([[1.0, 1.0, -0.11]]), 0.05).n_outside == 1
    # 0.3: capped at 0.2
    assert particles_to_columns(t, np.array([[1.0, 1.0, -0.19]]), 0.3).n_ground == 1
    assert particles_to_columns(t, np.array([[1.0, 1.0, -0.21]]), 0.3).n_outside == 1


# ------------------------------------------------------------------- cut -> particles
@pytest.mark.parametrize("ps,k", SIZES)
def test_cut_to_particles_blocks(ps, k):
    t = HeightfieldTerrain(4.0, 4.0, CELL, (0.0, 0.0))
    rng = np.random.default_rng(1)
    removed = rng.uniform(0.0, 1.5, (7, 5))
    removed[rng.uniform(size=removed.shape) < 0.3] = 0.0
    bottom = rng.uniform(0.2, 0.6, removed.shape)
    i0, j0 = 5, 8
    vp = ps ** 3
    total = removed.sum() * CELL ** 2
    pos = cut_to_particles(t, i0, j0, removed, bottom, ps, 10 ** 6, phase=3)
    assert len(pos) == int(np.floor(total / vp + 1e-9)) > 3
    assert len(cut_to_particles(t, i0, j0, removed, bottom, ps, 2)) == 2
    assert len(cut_to_particles(t, i0, j0, removed * 0.0, bottom, ps, 99)) == 0
    # positions: centre of the cut cells of a k x k block of the global grid
    gi = np.arange(i0, i0 + 7)
    gj = np.arange(j0, j0 + 5)
    for p in np.unique(np.round(pos[:, :2], 9), axis=0):
        bi = int(np.floor((p[0] - t.x0) / (k * CELL)))
        bj = int(np.floor((p[1] - t.y0) / (k * CELL)))
        cut = removed[np.ix_(gi // k == bi, gj // k == bj)] > 0
        assert cut.any()
        cx = t.x0 + (gi[gi // k == bi] + 0.5) * CELL
        cy = t.y0 + (gj[gj // k == bj] + 0.5) * CELL
        X, Y = np.meshgrid(cx, cy, indexing="ij")
        assert p[0] == pytest.approx(X[cut].mean()) and p[1] == pytest.approx(Y[cut].mean())
        sel = np.all(np.isclose(pos[:, :2], p), axis=1)
        zb = bottom[np.ix_(gi // k == bi, gj // k == bj)][cut].mean()
        assert np.allclose(np.sort(pos[sel, 2]), zb + (np.arange(sel.sum()) + 0.5) * ps)
    # per block within one particle of its share (largest remainder)
    bid = (gi[:, None] // k) * 1000 + gj[None, :] // k
    pid = np.floor((pos[:, 0] - t.x0) / (k * CELL)).astype(int) * 1000 \
        + np.floor((pos[:, 1] - t.y0) / (k * CELL)).astype(int)
    for b in np.unique(bid):
        share = removed[bid == b].sum() * CELL ** 2 / total * len(pos)
        assert abs(int((pid == b).sum()) - share) < 1.0 + 1e-9


# ------------------------------------------------------------- settle / surface proxy
def test_settle_mask_uses_the_footprint():
    t = HeightfieldTerrain(2.0, 2.0, CELL, (0.0, 0.0))
    t.height[:] = 0.2
    t.height[11, 10] = 0.6  # a narrow ridge one cell beside the particle centre
    p = np.array([[1.05, 1.05, 0.6 + 0.1]])  # 0.2 particle resting on the ridge
    assert settle_mask(p, t, 0.2).tolist() == [True]
    # the same position for a 0.05 particle: only its own cell (height 0.2) counts
    assert settle_mask(np.array([[1.05, 1.05, 0.6 + 0.025]]), t, 0.05).tolist() == [False]
    assert settle_mask(np.array([[1.05, 1.05, 0.9]]), t, 0.2).tolist() == [False]
    assert settle_mask(np.array([[-1.0, 1.0, 0.0]]), t, 0.2).tolist() == [True]


@pytest.mark.parametrize("ps,k", SIZES)
def test_surface_proxy_covers_the_footprint(ps, k):
    t = HeightfieldTerrain(4.0, 4.0, CELL, (0.0, 0.0))
    spec = GranularPatchSpec("mpm", (1.0, 1.0, 3.0, 3.0), 0.0, 3.0, ps, 1000)
    x = 2.0 if k == 2 else 2.05  # footprint on k x k whole cells
    for xx in (x, 2.0, 2.03):  # any centre: exactly k x k cells
        one = surface_proxy(np.array([[xx, xx, ps / 2]]), t, spec, smooth=0)
        assert np.count_nonzero(one > 1e-9) == k * k
    pos = np.array([[x, x, ps / 2], [x, x, 1.5 * ps]])
    s = surface_proxy(pos, t, spec, smooth=0)
    raised = np.argwhere(s > 1e-9)
    assert len(raised) == k * k
    assert np.allclose(s[s > 1e-9], 2 * ps)
    # gap default keeps a touching stack connected, ignores a thrown particle
    far = np.vstack([pos, [[x, x, 2 * ps + 0.5]]])
    assert np.allclose(surface_proxy(far, t, spec, smooth=0), s)


def test_bucket_fill_lattice_margin_default():
    """Default margin: the plate thickness + psize / 4, every slot centre clear of the plate
    slabs (with psize / 2 the outer rows started inside the plates, 2026-12-18)."""
    geom = _bucket()
    assert np.array_equal(bucket_fill_lattice(geom, 0.05), bucket_fill_lattice(geom, 0.05, 0.0625))
    lat = bucket_fill_lattice(geom, 0.2)
    assert np.array_equal(lat, bucket_fill_lattice(geom, 0.2, 0.1))
    assert len(lat) == 3 * 2 * 5  # 0.6 x 0.5 x 1.0 m interior, 0.1 margin, spacing 0.2


# --------------------------------------------------------------- CutFeeder carry
class _Pose:
    def __init__(self):
        self.origin = np.array([1.0, 2.0, 0.0])
        self.rotation = np.eye(3)
        self.velocity = np.zeros(3)


@pytest.mark.parametrize("ps,k", SIZES)
def test_cut_feeder_carry_small_ticks(ps, k):
    """Many ticks each cutting less than one particle (a tool cutting a 2 x 2 cell spot down to
    a level lowered by 0.0011 m^3 per tick): nothing is pushed ahead, the dig ends up as
    particles plus < psize^3 still on the ground, and the ledger is exact at every tick."""
    t = HeightfieldTerrain(4.0, 4.0, CELL, (0.0, 0.0))
    t.height[:] = 9.0
    spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 9.5, ps, 400)
    pt = _np_patch(spec)
    fd = CutFeeder(pt, _bucket(), "cut")
    v0 = t.total_volume()
    vp = ps ** 3
    pose = _Pose()
    fd.arm(t)
    pushed = 0.0
    step = 0.0011 / (4 * CELL ** 2)
    level = 9.0
    for tick in range(300):
        if tick == 150:  # disarm / re-arm half way: the carry stays on the ground meanwhile
            fd.disarm(t, lambda p: np.zeros(len(p), bool))
            assert fd.carry == 0.0 and t.cut_sink is None
            fd.arm(t)
        level -= step
        t.last_capacity = 10.0
        sub = t.height[10:12, 12:14]
        removed = np.maximum(sub - level, 0.0)
        new_h = sub - removed
        t.height[10:12, 12:14] = new_h
        dv = float(removed.sum()) * CELL ** 2
        t.last_cut = (10, 12, removed, new_h.copy())
        taken = fd.sink(dv, _bucket(), pose)
        t.last_cut = None
        assert 0.0 <= taken <= dv * (1 + 1e-12)
        rest = dv - taken
        pushed += rest
        if rest > 0:
            t.deposit(3.0, 3.0, rest)
        fd.pending = 0.0  # refresh: nothing held (room never binds here)
        assert t.total_volume() == pytest.approx(v0, rel=1e-12)
        assert pt.check(t) == []
        assert 0.0 <= fd.carry < vp
    assert abs(pushed) <= 1e-12
    dug = 4 * CELL ** 2 * (9.0 - level)  # 0.33 m^3
    # all of the dig: particles + the carry (< psize^3) on the cut cells
    assert pt.n_active * vp + fd.carry == pytest.approx(dug, rel=1e-9)
    assert float(t.height[10:12, 12:14].sum() - 4 * level) * CELL ** 2 == \
        pytest.approx(fd.carry, abs=1e-12)
    assert fd.carried > 0
    fd.reset(t)
    assert fd.carry == fd.carried == 0.0 and not fd.armed and t.cut_sink is None
    assert t.total_volume() == pytest.approx(v0, rel=1e-12)


def test_cut_feeder_carry_off_loses_the_dig_and_default_unchanged():
    """carry off (the default for psize <= cell): the cut below one particle is pushed ahead."""
    for ps, carry, expect_pushed in ((0.2, False, True), (0.05, None, False)):
        t = HeightfieldTerrain(4.0, 4.0, CELL, (0.0, 0.0))
        t.height[:] = 1.0
        spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 3.0, ps, 40000)
        fd = CutFeeder(_np_patch(spec), _bucket(), "cut", carry=carry)
        fd.arm(t)
        t.last_capacity = 10.0
        removed = np.full((2, 2), 0.001 / (4 * CELL ** 2))
        t.height[10:12, 10:12] -= removed
        t.last_cut = (10, 10, removed, t.height[10:12, 10:12].copy())
        taken = fd.sink(0.001, _bucket(), _Pose())
        if expect_pushed:
            assert taken == 0.0 and fd.carry == 0.0
        else:  # 0.05: 8 particles exactly, nothing carried
            assert taken == pytest.approx(8 * ps ** 3) and fd.carry == 0.0


@pytest.mark.parametrize("ps", [0.2, 0.3])
def test_cut_feeder_carry_with_t0_interact(ps):
    """Real T0 cuts (slow bucket): exact ledger, nothing pushed while the bucket has room."""
    t = HeightfieldTerrain(4.0, 4.0, CELL, (0.0, 0.0))
    t.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
    spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 3.0, ps, 2000)
    pt = _np_patch(spec)
    geom = _tall_bucket()
    fd = CutFeeder(pt, geom, "bucket")
    v0 = t.total_volume()
    fd.arm(t)
    # starts outside the pile: the bucket never fills (room never binds the spawn)
    pose = BucketPose(np.array([0.5, 2.0, 0.05]), np.eye(3), np.array([0.2, 0.0, 0.0]))
    pushed = cut = 0.0
    for _ in range(120):
        pose = BucketPose(pose.origin + np.array([0.004, 0.0, 0.0]), np.eye(3), pose.velocity)
        rep = t.interact(geom, pose, 0.01)
        pushed += rep.pushed
        cut += rep.cut_volume
        assert t.total_volume() == pytest.approx(v0, rel=1e-12)
        assert pt.check(t) == [] and t.payload_volume == 0.0
    assert pt.n_active * ps ** 3 > 0.1
    assert pushed <= 1e-12  # carry off (psize <= cell) pushes the sub-particle rest ahead
    # the net cut is reported: the re-cut of the carry is not counted again (telemetry); the
    # carry left on the ground is not cut, so the sum is exactly what became particles
    assert cut == pytest.approx(pt.n_active * ps ** 3, rel=1e-9)
    assert fd.carried > 2 * fd.carry  # the carry was re-cut many times
    n = pt.n_active
    rel = fd.disarm(t, lambda p: np.ones(len(p), bool))
    assert rel.n_payload == n and t.total_volume() == pytest.approx(v0, rel=1e-12)


def test_cut_feeder_carry_keeps_rejected_positions():
    """Positions the solver rejects (in_domain) go back onto the cut cells with the carry, not
    ahead of the tool: the carry is computed from the count actually spawned."""
    ps = 0.2
    t = HeightfieldTerrain(4.0, 4.0, CELL, (0.0, 0.0))
    t.height[:] = 1.0
    spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 3.0, ps, 400)
    pt = _np_patch(spec)
    fd = CutFeeder(pt, _bucket(), "cut", in_domain=lambda p: np.arange(len(p)) % 2 == 0)
    fd.arm(t)
    t.last_capacity = 10.0
    v0 = t.total_volume()
    dv = 0.03  # 3 particles of 0.008 m^3 + 0.006
    removed = np.full((2, 2), dv / (4 * CELL ** 2))
    t.height[10:12, 10:12] -= removed
    t.last_cut = (10, 10, removed, t.height[10:12, 10:12].copy())
    taken = fd.sink(dv, _bucket(), _Pose())
    assert pt.n_active == 2  # 3 planned, 1 rejected
    assert taken == pytest.approx(dv) and fd.carry == pytest.approx(dv - 2 * ps ** 3)
    assert t.total_volume() == pytest.approx(v0, rel=1e-12)


def test_interact_reports_the_net_cut_without_a_put_back():
    """psize <= cell (carry off): StepReport unchanged by the net-cut rule."""
    t = HeightfieldTerrain(4.0, 4.0, CELL, (0.0, 0.0))
    t.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
    t2 = HeightfieldTerrain(4.0, 4.0, CELL, (0.0, 0.0))
    t2.add_pile((2.0, 2.0), 1.2, 0.8, 0.3, 0.6)
    spec = GranularPatchSpec("mpm", (0.2, 0.2, 3.8, 3.8), 0.0, 3.0, 0.05, 40000)
    geom = _bucket()
    fd = CutFeeder(_np_patch(spec), geom, "bucket")
    fd.arm(t)
    t2.cut_sink, t2.cut_exclusive = (lambda dv, g, p: 0.0), True  # never puts anything back
    pose = BucketPose(np.array([0.5, 2.0, 0.05]), np.eye(3), np.array([0.2, 0.0, 0.0]))
    for _ in range(60):
        pose = BucketPose(pose.origin + np.array([0.004, 0.0, 0.0]), np.eye(3), pose.velocity)
        a, b = t.interact(geom, pose, 0.01), t2.interact(geom, pose, 0.01)
        assert a.cut_volume == b.cut_volume and a.contact_depth == b.contact_depth


# ---------------------------------------------------------------------------- profile
def test_profile_coarse_helpers():
    assert grid_density_for(0.05) == 10.0
    assert grid_density_for(0.2) == 2.5
    assert particle_budget_for(0.05) == 32768
    assert particle_budget_for(0.2) == 512
    assert particle_budget_for(0.3) == 152
    assert particle_budget_for(0.3) * 0.3 ** 3 >= 32768 * 0.05 ** 3
    assert hold_tol(0.05) == 0.05 and hold_tol(0.2) == 0.05 and hold_tol(0.02) == 0.02
    # psize <= cell: exactly the values used so far (tol = psize, grid 10, budget 32768)
    assert hold_tol(0.1) == 0.1
    for ps in (0.1, 0.05, 0.025, 1 / 30):
        assert grid_density_for(ps) == 10.0
        assert particle_budget_for(ps) == 32768 and particle_budget_for(ps, 24576) == 24576
    for f in (grid_density_for, particle_budget_for, hold_tol):
        with pytest.raises(ValueError):
            f(0.0)


def test_profile_auto_grid_density_and_check():
    assert GranularProfile().grid_density == 10.0
    assert GranularProfile.from_dict({"solver": "mpm"}).grid_density == 10.0
    p = GranularProfile.from_dict({"solver": "mpm", "psize": 0.2})
    assert p.grid_density == 2.5
    assert GranularProfile.from_dict(p.to_dict()) == p
    assert GranularProfile.from_dict({"solver": "mpm", "psize": 0.3}).grid_density == \
        pytest.approx(1 / 0.6)
    assert GranularProfile(psize=0.05, grid_density=20.0).grid_density == 20.0  # 1.0: allowed
    # psize <= cell: default 10 and no psize x grid_density check (as before)
    for ps in (0.1, 0.025):
        assert GranularProfile.from_dict({"solver": "mpm", "psize": ps}).grid_density == 10.0
    assert GranularProfile(psize=0.1, grid_density=20.0).grid_density == 20.0
    with pytest.raises(ValueError, match="MPM cell"):
        GranularProfile.from_dict({"solver": "mpm", "psize": 0.2, "grid_density": 10})
    with pytest.raises(ValueError):
        GranularProfile(psize=0.05, grid_density=0.0)
