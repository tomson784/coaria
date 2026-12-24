"""numba vs NumPy kernels of coaria.rendering.payload_heap (display only, CPU, no Genesis).

Column extents and the wall distance are elementwise / min-max: bit-identical. The loaf-height
bisection sums 17 terms in a scalar loop where NumPy uses a BLAS dot product, so the two can
differ by float rounding (and take the other branch at a near tie); the per-column volume
normalisation keeps each column's mean exact. Tolerance: atol 1e-9 m on heights.
"""
import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("numba")

from coaria.rendering import payload_heap as ph


@pytest.fixture(autouse=True)
def _numba_on(monkeypatch):
    monkeypatch.delenv("COARIA_PAYLOAD_HEAP_KERNEL", raising=False)
    assert ph.kernel_name() == "numba"


def _rand_poly(rng, n):
    a = np.sort(rng.uniform(0, 2 * np.pi, n))
    r = rng.uniform(0.3, 1.0, n)
    return np.c_[r * np.cos(a), r * np.sin(a)] + rng.normal(0, 0.2, 2)


def test_column_extent_bit_identical():
    rng = np.random.default_rng(1)
    for n in (3, 4, 7, 12, 30):
        for _ in range(20):
            p = _rand_poly(rng, n)
            pt, pw = p[:, 0], p[:, 1]
            t = np.linspace(pt.min() - 0.1, pt.max() + 0.1, 32)  # incl. misses (NaN)
            a = ph._column_extent(pt, pw, t)
            b = ph._column_extent_nb(pt, pw, t)
            for x, y in zip(a, b):
                np.testing.assert_array_equal(x, y)
    # vertical edges (dt == 0) and t exactly on vertices
    sq = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    t = np.array([-1e-10, 0.0, 0.5, 1.0, 1.0 + 1e-10, 2.0])
    for x, y in zip(ph._column_extent(sq[:, 0], sq[:, 1], t),
                    ph._column_extent_nb(sq[:, 0], sq[:, 1], t)):
        np.testing.assert_array_equal(x, y)


@pytest.mark.parametrize("tan", [0.0, 1e-6, 0.3, 0.7, 1.2])
def test_width_heap_matches(tan):
    rng = np.random.default_rng(2)
    y = np.linspace(-1.3, 1.3, 17)
    w = ph._trap_weights(17)
    for excess in (rng.uniform(0, 0.8, 32), np.zeros(32), np.r_[np.zeros(5), 3.0, 1e-13,
                   rng.uniform(0, 0.1, 25)], rng.uniform(0, 5.0, 32)):
        a = ph._width_heap(excess, y, 1.3, tan)
        b = ph._width_heap_nb(excess, y, 1.3, tan)
        np.testing.assert_allclose(b, a, rtol=1e-9, atol=1e-9)
        # the per-column volume (trapezoid mean) is kept, up to RAMP_FILL x what the shoulder
        # ramps hold (2026-12-19: clipped, not scaled into a tent)
        ramp = 1.5 * tan * (1.3 - np.abs(y))
        want = ph._clip_to_ramps(excess, ramp, w)
        np.testing.assert_allclose(b @ w, want, rtol=1e-9, atol=1e-12)
        if tan > 0:
            assert np.all(want <= ph.RAMP_FILL * (ramp @ w) + 1e-12)


def _cases():
    from coaria.backends import wl_visuals
    from coaria.robots.wheel_loader import MODELS
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain
    out = []
    orig = ph.heap_surface

    def grab(*a, **k):
        out.append((a, k))
        return orig(*a, **k)
    ph.heap_surface = grab
    try:
        b = MODELS["cad_wl"].bucket
        for mat in ("soil", "coarse_rock"):
            t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS[mat])
            for ang in (0.3, -0.2, -0.6):
                c, s = np.cos(ang), np.sin(ang)
                R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
                for frac in (0.05, 0.3, 0.8, 1.1, 1.3):
                    wl_visuals.payload_heap(t, b, BucketPose(np.zeros(3), R),
                                            frac * b.struck_capacity, b.width / 2)
    finally:
        ph.heap_surface = orig
    return out


def test_heap_surface_matches_numpy(monkeypatch):
    cases = _cases()
    assert len(cases) >= 20
    for a, k in cases:
        nb = ph.heap_surface(*a, **k)
        monkeypatch.setenv("COARIA_PAYLOAD_HEAP_KERNEL", "numpy")
        assert ph.kernel_name() == "numpy"
        npy = ph.heap_surface(*a, **k)
        monkeypatch.delenv("COARIA_PAYLOAD_HEAP_KERNEL")
        np.testing.assert_array_equal(nb.free, npy.free)
        np.testing.assert_array_equal(nb.noise, npy.noise)
        np.testing.assert_array_equal(nb.bottom, npy.bottom)
        np.testing.assert_allclose(nb.top, npy.top, rtol=0, atol=1e-9)
        np.testing.assert_allclose(nb.thickness, npy.thickness, rtol=0, atol=1e-9)


def test_degenerate_inputs():
    tri = np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]])  # no area
    assert ph.heap_surface(tri, tri, (tri[0], tri[1]), 0.5, (0, 1), 35.0) is None
    assert ph.heap_surface(tri[:2], tri, (tri[0], tri[1]), 0.5, (0, 1), 35.0) is None
    assert ph.warm_up() == "numba"


def test_env_forces_numpy(monkeypatch):
    monkeypatch.setenv("COARIA_PAYLOAD_HEAP_KERNEL", "numpy")
    assert ph.kernel_name() == "numpy"
    assert ph.warm_up() == "numpy"


def test_numba_missing_falls_back_to_numpy(monkeypatch):
    """numba not importable (_NB["k"] is None): the NumPy path, silently (display only)."""
    monkeypatch.setitem(ph._NB, "k", None)
    assert ph.kernel_name() == "numpy"
    sq = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    assert ph.heap_surface(sq, sq, (sq[2], sq[3]), 0.5, (0.0, 1.0), 35.0) is not None


def test_nan_inputs_match_numpy():
    """NaN in the polygon / points propagates as in NumPy (ndarray.min, np.fmin), not skipped
    (numba's builtin min() drops NaN)."""
    rng = np.random.default_rng(3)
    for _ in range(50):
        p = _rand_poly(rng, int(rng.integers(3, 12)))
        pt, pw = p[:, 0].copy(), p[:, 1].copy()
        k = int(rng.integers(len(pw)))
        if rng.random() < 0.5:
            pw[k] = np.nan
        else:
            pt[k] = np.nan
        t = np.linspace(np.nanmin(pt) - 0.1, np.nanmax(pt) + 0.1, 32)
        for x, y in zip(ph._column_extent(pt, pw, t), ph._column_extent_nb(pt, pw, t)):
            np.testing.assert_array_equal(x, y)
        pts = rng.normal(0, 1, (16, 2))
        pts[int(rng.integers(16))] = np.nan
        a, b = rng.normal(0, 1, (5, 2)), rng.normal(0, 1, (5, 2))
        a[int(rng.integers(5))] = np.nan
        out = np.empty(16)
        ph._numba_kernels()[1](pts[:, 0].copy(), pts[:, 1].copy(), a[:, 0].copy(),
                               a[:, 1].copy(), b[:, 0].copy(), b[:, 1].copy(), out)
        np.testing.assert_array_equal(out, ph._seg_dist(pts, a, b).min(1))
        pts = rng.normal(0, 1, (16, 2))  # finite: the same distances bit for bit
        a, b = rng.normal(0, 1, (5, 2)), rng.normal(0, 1, (5, 2))
        ph._numba_kernels()[1](pts[:, 0].copy(), pts[:, 1].copy(), a[:, 0].copy(),
                               a[:, 1].copy(), b[:, 0].copy(), b[:, 1].copy(), out)
        np.testing.assert_array_equal(out, ph._seg_dist(pts, a, b).min(1))
