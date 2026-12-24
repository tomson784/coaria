"""numba kernels of the T0 heightfield (coaria.terrain.heightfield) against the NumPy code.

Ledger paths bit-identical (relax heights and moved volume, interact's column clip / cut,
bucket_capacity's clip); fill_polygon's plane fill (display only) to float rounding. Skipped
without numba. The NumPy code is selected per call with COARIA_TERRAIN_KERNEL=numpy.
"""
from __future__ import annotations

import copy

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("numba")

from coaria.terrain import heightfield as hf
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketGeometry,
    BucketPose,
    HeightfieldTerrain,
)

GEOM = BucketGeometry(((0.0, 0.0), (1.2, 0.0), (1.4, 0.3), (1.2, 0.9), (0.1, 0.9), (-0.1, 0.4)),
                      (1.4, 0.3), (1.2, 0.9), 2.0)


@pytest.fixture
def kernels(monkeypatch):
    """call(fn) -> (numba result, numpy result) with deep copies of the inputs."""
    monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
    assert hf.kernel_name() == "numba"

    def both(fn, *objs):
        a = copy.deepcopy(objs)
        b = copy.deepcopy(objs)
        monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
        ra = fn(*a)
        monkeypatch.setenv("COARIA_TERRAIN_KERNEL", "numpy")
        rb = fn(*b)
        monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
        return (ra, a), (rb, b)
    return both


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot(rng):
    q = rng.standard_normal(4)
    q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _terrain(rng, nx=None, ny=None, cell=0.1):
    nx = nx or int(rng.integers(3, 90))
    ny = ny or int(rng.integers(3, 90))
    t = HeightfieldTerrain(nx * cell, ny * cell, cell)
    t.add_pile((nx * cell / 2, ny * cell / 2), nx * cell / 3, 1.5, 0.2, 0.5)
    t.height += rng.random(t.height.shape) * rng.choice([0.0, 0.05, 0.5])
    return t


def _bits(a, b):
    a, b = np.asarray(a), np.asarray(b)
    assert a.shape == b.shape and a.dtype == b.dtype
    assert np.array_equal(a.view(np.uint8), b.view(np.uint8)) if a.dtype == float else \
        np.array_equal(a, b)


def _same_terrain(ta, tb):
    _bits(ta.height, tb.height)
    assert ta.payload_volume == tb.payload_volume
    assert ta.outside_volume == tb.outside_volume
    assert ta.revision == tb.revision


# ------------------------------------------------------------------ pairwise sum
def test_pairwise_sum_matches_numpy_sum():
    k = hf._numba_kernels()
    rng = np.random.default_rng(0)
    for n in [*range(300), 1000, 1023, 1024, 8191, 8192, 8193, 47760, 48000, 100001]:
        a = np.abs(rng.standard_normal(n)) * 10.0 ** rng.uniform(-8, 3, n)
        assert k.pairwise(a, 0, n) == a.sum()
    for shape in [(239, 200), (240, 199), (59, 60), (60, 59), (31, 7), (1, 1)]:
        a = np.abs(rng.standard_normal(shape))
        assert k.pairwise(a.ravel(), 0, a.size) == a.sum()


# ------------------------------------------------------------------ relax
@pytest.mark.parametrize("inplace_min", [8192, 1])
def test_relax_bit_identical_randomized(kernels, monkeypatch, inplace_min):
    monkeypatch.setattr(hf, "RELAX_INPLACE_MIN_CELLS", inplace_min)
    rng = np.random.default_rng(1)
    for _ in range(30):
        t = _terrain(rng)
        nx, ny = t.height.shape
        kw = {"iterations": int(rng.integers(0, 13)), "rate": float(rng.uniform(0.1, 0.5))}
        case = int(rng.integers(0, 4))
        if case >= 1:
            i0, j0 = int(rng.integers(0, nx - 2)), int(rng.integers(0, ny - 2))
            i1, j1 = int(rng.integers(i0 + 2, nx + 1)), int(rng.integers(j0 + 2, ny + 1))
            kw.update(window=(i0, i1, j0, j1), tol=float(rng.choice([0.005, 0.0, 1.0])))
            if case >= 2:
                kw["blocked"] = rng.random((i1 - i0, j1 - j0)) < 0.2
        elif rng.random() < 0.5:
            t.shove_blocked = rng.random(t.height.shape) < 0.1
        (ma, (ta,)), (mb, (tb,)) = kernels(lambda t, kw=kw: t.relax(**kw), t)
        assert ma == mb
        _same_terrain(ta, tb)


def test_relax_local_and_whole_grid_sequence_bit_identical(kernels):
    rng = np.random.default_rng(2)
    t = HeightfieldTerrain(24.0, 20.0, 0.1)
    t.add_pile((13.0, 0.0), 4.5, 2.2, 0.8, 3.0)
    t.height[100:110, 50:60] += 1.5  # a column to collapse

    spots = rng.uniform((5, 2), (19, 18), (12, 2))

    def seq(t):
        out = []
        for x, y in spots:
            t.deposit(float(x), float(y), 0.3)
            out.append(t.relax_local((10.5, 5.5), half=3.0))
            out.append(t.relax(iterations=2))
        return out
    (ma, (ta,)), (mb, (tb,)) = kernels(seq, t)
    assert ma == mb
    _same_terrain(ta, tb)


def test_relax_edge_cases_bit_identical(kernels):
    rng = np.random.default_rng(3)
    for shape in [(2, 2), (2, 9), (9, 2), (1, 5), (5, 1)]:
        t = HeightfieldTerrain(shape[0] * 0.1, shape[1] * 0.1, 0.1)
        t.height += rng.random(shape)
        (ma, (ta,)), (mb, (tb,)) = kernels(lambda t: t.relax(iterations=3, tol=0.001), t)
        assert ma == mb
        _same_terrain(ta, tb)
    # cells below base, at base (signed zeros), NaN cells, flat
    t = HeightfieldTerrain(3.0, 2.0, 0.1)
    t.height[:] = -0.0
    t.height[5:8, 5:8] = 0.5
    t.height[20, 3] = -0.2  # below base: refilled through the clamp
    (ma, (ta,)), (mb, (tb,)) = kernels(lambda t: t.relax(iterations=4), t)
    assert ma == mb
    _same_terrain(ta, tb)
    t.height[10, 10] = np.nan
    (ma, (ta,)), (mb, (tb,)) = kernels(lambda t: t.relax(iterations=2), t)
    assert np.array_equal(ta.height, tb.height, equal_nan=True)
    assert np.isnan(ma) and np.isnan(mb)
    (ma, (ta,)), (mb, (tb,)) = kernels(
        lambda t: t.relax(iterations=6, window=(0, 30, 0, 20), tol=0.005), t)
    assert np.array_equal(ta.height, tb.height, equal_nan=True)
    flat = HeightfieldTerrain(2.0, 2.0, 0.1)
    (ma, (ta,)), (mb, (tb,)) = kernels(lambda t: t.relax(iterations=2), flat)
    assert ma == mb == 0.0 and ta.revision == tb.revision == 0


def test_relax_many_nan_cells_same_positions(kernels):
    """Several NaN cells of both signs: finite cells bit-identical, NaN at the same cells (the
    sign of NaN op NaN is NumPy-internal: it depends on the SIMD lane, so it is not compared)."""
    rng = np.random.default_rng(11)
    for _ in range(4):
        t = HeightfieldTerrain(24.0, 20.0, 0.1)
        t.add_pile((13.0, 0.0), 4.5, 2.2, 0.8, 3.0)
        t.height += rng.random(t.height.shape) * 0.3
        t.height.flat[rng.integers(0, t.height.size, 20)] = np.nan
        t.height.flat[rng.integers(0, t.height.size, 20)] = -np.nan
        (ma, (ta,)), (mb, (tb,)) = kernels(lambda t: t.relax(iterations=4), t)
        na, nb = np.isnan(ta.height), np.isnan(tb.height)
        assert np.array_equal(na, nb) and np.isnan(ma) and np.isnan(mb)
        _bits(ta.height[~na], tb.height[~nb])


def test_relax_keeps_the_ledger_exact_with_numba(monkeypatch):
    monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
    rng = np.random.default_rng(4)
    t = _terrain(rng, 80, 70)
    v0 = t.total_volume()
    for _ in range(20):
        t.relax(iterations=int(rng.integers(1, 6)), rate=0.4)
        t.relax_local((4.0, 3.5), half=2.0)
    assert t.total_volume() == pytest.approx(v0, rel=1e-12, abs=1e-12)
    assert (t.height >= t.base - 1e-12).all()


# ------------------------------------------------------------------ interact
def _tools():
    out = [("generic", GEOM), ("generic_push", BucketGeometry(
        GEOM.profile_xz, GEOM.edge_xz, GEOM.lip_xz, 3.0, side_spill_cost=10.0, mode="push")),
        ("generic_drive", BucketGeometry(GEOM.profile_xz, GEOM.edge_xz, GEOM.lip_xz, 0.8,
                                         mode="drive"))]
    try:
        from coaria.robots.site_machines import site_machine
        from coaria.robots.wheel_loader import MODELS
        out += [("cad_wl", MODELS["cad_wl"].bucket),
                ("cad_backhoe", site_machine("cad_backhoe").tool.geometry),
                ("cad_dozer", site_machine("cad_dozer").tool.geometry)]
    except Exception:  # noqa: BLE001, S110 - CAD assets missing: the generic tools only
        pass
    return out


@pytest.mark.parametrize("name,geom", _tools())
def test_interact_sequence_bit_identical(kernels, name, geom):
    """A pass through a pile with random jitter: heights, payload, report bit-identical."""
    rng = np.random.default_rng(5)
    t = HeightfieldTerrain(12.0, 10.0, 0.1, material=MATERIALS["soil"])
    t.add_pile((7.0, 5.0), 3.0, 1.8, 0.5, 1.0)
    e = np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
    poses = []
    for k in range(160):
        a = float(rng.uniform(-0.2, 0.2)) - (0.9 * (k - 100) / 60 if k > 100 else 0.0)
        R = _rot_y(a)
        if rng.random() < 0.15:  # off-axis attitude (roll / yaw)
            R = _rot(rng)
        o = np.array([3.0 + 0.03 * k, 5.0 + rng.uniform(-0.3, 0.3), 0.05 + 0.002 * k]) - e
        v = np.array([1.0, rng.uniform(-0.2, 0.2), rng.uniform(-0.5, 0.3)])
        if rng.random() < 0.1:
            v *= 0.01  # slow ticks (sweep_dir, shove_hold)
        poses.append(BucketPose(o, R, v))

    def run(t):
        reps = []
        for k, p in enumerate(poses):
            r = t.interact(geom, p, 0.01)
            reps.append(r)
            if r.cut_volume > 0 or r.pushed > 0 or r.spilled > 0:
                t.relax_local(p.origin + p.rotation @ e, half=3.0)
            if k % 5 == 0:
                t.relax(iterations=2)
        return reps
    (ra, (ta,)), (rb, (tb,)) = kernels(run, t)
    _same_terrain(ta, tb)
    assert any(r.cut_volume > 0 for r in ra)
    for a, b in zip(ra, rb):
        for f in ("cut_volume", "to_payload", "pushed", "displaced", "capacity", "spilled",
                  "contact_depth", "surcharge_height"):
            assert getattr(a, f) == getattr(b, f), f
        _bits(a.force, b.force)
    if ta.blocked is not None or tb.blocked is not None:
        assert np.array_equal(ta.blocked, tb.blocked)


def test_interact_random_poses_bit_identical(kernels):
    """Random attitudes, positions (also at / beyond the grid border) and terrains."""
    rng = np.random.default_rng(6)
    tools = [g for _, g in _tools()]
    for _ in range(150):
        t = _terrain(rng, int(rng.integers(5, 60)), int(rng.integers(5, 60)))
        geom = tools[int(rng.integers(len(tools)))]
        o = np.array([rng.uniform(-1.0, t.nx * 0.1 + 1.0), rng.uniform(-1.0, t.ny * 0.1 + 1.0),
                      rng.uniform(-0.5, 2.0)])
        R = _rot(rng) if rng.random() < 0.5 else _rot_y(float(rng.uniform(-1.6, 1.6)))
        v = rng.standard_normal(3) * rng.choice([0.0, 0.01, 1.0])
        t.payload_volume = float(rng.uniform(0, 2.0))
        pose = BucketPose(o, R, v)
        (ra, (ta,)), (rb, (tb,)) = kernels(
            lambda t, g=geom, p=pose: t.interact(g, p, 0.01), t)
        _same_terrain(ta, tb)
        assert ra.cut_volume == rb.cut_volume and ra.to_payload == rb.to_payload
        assert ra.capacity == rb.capacity and ra.contact_depth == rb.contact_depth


def test_footprint_corners_match_numpy():
    """The AABB of o + R @ (px, +-w/2, pz): the window it gives is the NumPy one."""
    k = hf._numba_kernels()
    rng = np.random.default_rng(7)
    for _, geom in _tools():
        prof = np.asarray(geom.profile_xz, float)
        hw = geom.width / 2
        for _ in range(300):
            R, o = _rot(rng), rng.uniform(-30, 30, 3)
            c = np.asarray([o + R @ np.array([px, sy, pz]) for px, pz in prof
                            for sy in (-hw, hw)])
            lo, hi = k.corners(prof, hw, o, R)
            np.testing.assert_allclose(lo, c.min(0), rtol=0, atol=1e-12)
            np.testing.assert_allclose(hi, c.max(0), rtol=0, atol=1e-12)
            for cell in (0.1, 0.2):
                assert np.array_equal(np.floor(lo / cell), np.floor(c.min(0) / cell))
                assert np.array_equal(np.ceil(hi / cell), np.ceil(c.max(0) / cell))


def test_columns_edge_cases_bit_identical(kernels):
    """Opening straight up / down (|ds| ~ 0 faces), a tool below the base, an empty window."""
    rng = np.random.default_rng(8)
    for a in (0.0, np.pi / 2, -np.pi / 2, np.pi, 1e-13):
        t = _terrain(rng, 40, 40)
        t.base = t.base + 0.3  # base above part of the cut
        t.height = np.maximum(t.height, t.base)
        pose = BucketPose(np.array([2.0, 2.0, 0.2]), _rot_y(a), np.array([0.5, 0.0, -0.1]))
        (ra, (ta,)), (rb, (tb,)) = kernels(lambda t, p=pose: t.interact(GEOM, p, 0.01), t)
        _same_terrain(ta, tb)
        assert ra.cut_volume == rb.cut_volume
    t = _terrain(rng, 10, 10)
    pose = BucketPose(np.array([50.0, 50.0, 0.0]), np.eye(3))  # outside the grid
    (ra, (ta,)), (rb, (tb,)) = kernels(lambda t: t.interact(GEOM, pose, 0.01), t)
    _same_terrain(ta, tb)


# ------------------------------------------------------------------ capacity / clip
def test_clip_below_bit_identical():
    k = hf._numba_kernels()
    rng = np.random.default_rng(9)
    for _ in range(500):
        n = int(rng.integers(3, 30))
        ang = np.sort(rng.uniform(0, 2 * np.pi, n))
        p = np.stack([np.cos(ang), np.sin(ang)], 1) * rng.uniform(0.1, 3)
        lvl = float(rng.uniform(-3.5, 3.5))
        if rng.random() < 0.2:
            lvl = float(p[int(rng.integers(n)), 1])  # through a vertex
        a, b = hf.clip_below(p, lvl), k.clip_below_nb(p, lvl)
        assert a.shape == b.shape or (len(a) == 0 and len(b) == 0)
        if len(a):
            _bits(a, b)


def test_bucket_capacity_bit_identical(kernels):
    rng = np.random.default_rng(10)
    t = _terrain(rng, 60, 60)
    for _, geom in _tools():
        for _ in range(60):
            pose = BucketPose(np.array([3.0, 3.0, rng.uniform(-0.5, 1.5)]),
                              _rot(rng) if rng.random() < 0.3 else _rot_y(rng.uniform(-2, 2)))
            conf = bool(rng.random() < 0.7)
            (ca, _), (cb, _) = kernels(lambda t, g=geom, p=pose, c=conf: t.bucket_capacity(g, p, c), t)
            assert ca == cb


# ------------------------------------------------------------------ fill_polygon (display)
def test_fill_polygon_matches_numpy_to_rounding(kernels):
    rng = np.random.default_rng(11)
    t = HeightfieldTerrain(4.0, 4.0, 0.1)
    for _, geom in _tools():
        if geom.mode == "push":
            continue
        for ang in np.linspace(-1.5, 1.5, 13):
            for frac in (0.05, 0.3, 0.7, 0.99, 1.1, 1.6):
                pose = BucketPose(np.zeros(3), _rot_y(float(ang) + rng.uniform(-0.01, 0.01)))
                vol = frac * geom.struck_capacity
                (pa, _), (pb, _) = kernels(lambda t, g=geom, p=pose, w=vol: t.fill_polygon(g, p, w), t)
                assert pa.shape == pb.shape
                np.testing.assert_allclose(pa, pb, rtol=0, atol=1e-8)


def test_polygon_area_same_bits_as_roll():
    """polygon_area uses concatenate instead of np.roll (both kernels): the same bits."""
    rng = np.random.default_rng(12)
    for _ in range(3000):
        n = int(rng.integers(0, 40))
        p = rng.standard_normal((n, 2)) * rng.uniform(0.01, 10)
        x, z = p[:, 0], p[:, 1]
        ref = 0.5 * float(np.dot(x, np.roll(z, -1)) - np.dot(z, np.roll(x, -1)))
        assert hf.polygon_area(p) == ref


def test_numpy_kernel_forced(monkeypatch):
    monkeypatch.setenv("COARIA_TERRAIN_KERNEL", "numpy")
    assert hf.kernel_name() == "numpy" and hf._nb() is None
    hf.warm_up()  # no-op
    monkeypatch.setenv("COARIA_TERRAIN_KERNEL", "NumPy")
    assert hf.kernel_name() == "numpy"


def test_numba_import_failure_falls_back_to_numpy():
    """numba not importable: the NumPy code, same heights (a fresh process; numba blocked)."""
    import subprocess
    import sys

    code = (
        "import sys\n"
        "if sys.argv[1] == '1':\n"
        "    sys.modules['numba'] = None\n"
        "import hashlib, numpy as np\n"
        "from coaria.terrain import heightfield as hf\n"
        "t = hf.HeightfieldTerrain(6.0, 5.0, 0.1)\n"
        "t.add_pile((3.0, 2.5), 2.0, 1.5, 0.3, 0.5)\n"
        "t.height[7, 9] += 1.0\n"
        "m = t.relax(iterations=5)\n"
        "print(hf.kernel_name(), hashlib.md5(t.height.tobytes()).hexdigest(), repr(m))\n")
    import os
    env = {k: v for k, v in os.environ.items() if k != "COARIA_TERRAIN_KERNEL"}  # not forced
    out = [subprocess.run([sys.executable, "-c", code, a], capture_output=True, text=True,
                          check=True, timeout=300, env=env).stdout.split() for a in ("1", "0")]
    assert out[0][0] == "numpy" and out[1][0] == "numba"
    assert out[0][1:] == out[1][1:]
