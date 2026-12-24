"""numba kernel of `genesis_wl.wheel_support_poses` vs the NumPy path (needs neither Genesis nor a
GPU; skipped without numba)."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("numba")

from coaria.backends import genesis_wl as g
from coaria.terrain.heightfield import HeightfieldTerrain

# floats: the kernel sums / dots sequentially (NumPy: pairwise sum, BLAS dot) and uses libm
# trig, so a few ulp apart (max 1.8e-15 m over 3000 random scenes, numpy 2.5.5 / numba 0.68.1);
# `active` (and so the parking spots) is exact
ATOL = 1e-12


def _quat_wheel(yaw, pitch=0.0, roll=0.0):
    """Wheel link quaternions (wxyz): axle = link z; Rz(yaw) Ry(pitch) Rx(pi/2 + roll)."""
    def mul(a, b):
        w1, x1, y1, z1 = a.T
        w2, x2, y2, z2 = b.T
        return np.column_stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                                w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                                w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                                w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])
    n = len(yaw)
    z = np.zeros(n)
    qz = np.column_stack([np.cos(yaw / 2), z, z, np.sin(yaw / 2)])
    qy = np.column_stack([np.cos(pitch / 2) + z, z, np.sin(pitch / 2) + z, z])
    r = np.pi / 2 + roll
    qx = np.column_stack([np.cos(r / 2) + z, np.sin(r / 2) + z, z, z])
    return mul(mul(qz, qy), qx)


def _terrain(rng, cell=0.1):
    t = HeightfieldTerrain(20.0, 12.0, cell, origin=(-5.0, -6.0), base_height=0.3)
    t.height = t.base + rng.uniform(0.0, 0.5, t.base.shape) * (rng.random(t.base.shape) < 0.7)
    return t


def _compare(t, pos, quat, **kw):
    ref = g.wheel_support_poses(t, pos, quat, kernel="numpy", **kw)
    out = g.wheel_support_poses(t, pos, quat, kernel="numba", **kw)
    names = ("active", "a", "center", "q")
    for name, r, o in zip(names, ref, out):
        assert o.shape == r.shape and o.dtype == r.dtype, name
    np.testing.assert_array_equal(out[0], ref[0])
    for name, r, o in zip(names[1:], ref[1:], out[1:]):
        np.testing.assert_allclose(o, r, rtol=0, atol=ATOL, err_msg=name)
    return ref, out


@pytest.mark.parametrize("dtype", [np.float32, np.float64])
@pytest.mark.parametrize("seed", range(6))
def test_random_poses_match_numpy(seed, dtype):
    rng = np.random.default_rng(seed)
    t = _terrain(rng)
    n = 4
    pos = np.column_stack([rng.uniform(-6, 16, n), rng.uniform(-7, 7, n),
                           rng.uniform(0.3, 1.2, n)]).astype(dtype)
    quat = _quat_wheel(rng.uniform(-np.pi, np.pi, n), rng.uniform(-0.3, 0.3, n),
                       rng.uniform(-0.2, 0.2, n)).astype(dtype)
    _compare(t, pos, quat)


def test_site_physical_sampling_and_park_spots():
    """Truck sampling (7 x 3, other park spots) and inactive wheels (flat ground) parked."""
    rng = np.random.default_rng(42)
    t = _terrain(rng)
    t.height[:100] = t.base[:100]  # x < 5: flat base -> inactive
    pos = np.array([[0.0, 0.0, 0.5], [1.0, 2.0, 0.5], [9.0, -2.0, 0.5], [12.0, 3.0, 0.5]],
                   np.float32)
    quat = _quat_wheel(np.array([0.1, 2.0, -1.0, 3.0])).astype(np.float32)
    park = lambda k: (-140.0 - 3 * k, 30.0, -2.0)
    (act, _, c, q), _ = _compare(t, pos, quat, s_=np.linspace(-0.55, 0.55, 7),
                                 lat=(-0.2, 0.0, 0.2), park=park)
    assert list(act) == [False, False, True, True]
    np.testing.assert_array_equal(c[:2], [park(0), park(1)])
    np.testing.assert_array_equal(q[:2], [[1.0, 0, 0, 0]] * 2)


def test_edges_outside_grid_degenerate_axle_and_steep_slope():
    t = HeightfieldTerrain(4.0, 4.0, 0.25, origin=(0.0, 0.0))
    t.height = t.base.copy()
    t.height[8:, :] = 2.0  # step: slope clipped to +-0.9
    pos = np.array([[2.0, 2.0, 1.0],      # on the step
                    [-0.3, 2.0, 1.0],     # partly outside (base_mean)
                    [50.0, 50.0, 1.0],    # fully outside: inactive
                    [3.9, 3.9, 1.0]])     # corner
    quat = _quat_wheel(np.array([0.0, np.pi / 2, 0.3, -2.5]))
    quat[3] = [1.0, 0.0, 0.0, 0.0]  # axle vertical: forward = 0 -> clamped norm
    _compare(t, pos, quat)
    # exactly on cell boundaries
    pos2 = np.array([[1.0, 1.0, 0.5], [2.0, 0.0, 0.5], [0.25, 3.75, 0.5], [4.0, 4.0, 0.5]])
    _compare(t, pos2, _quat_wheel(np.zeros(4)))


def test_other_terrain_types_use_numpy():
    """A terrain with its own `heights_at` (e.g. a view) takes the NumPy path."""
    rng = np.random.default_rng(3)
    base = _terrain(rng)

    class View(HeightfieldTerrain):
        def heights_at(self, x, y):
            return HeightfieldTerrain.heights_at(self, x, y) + 1.0

    v = View.__new__(View)
    v.__dict__.update(base.__dict__)
    pos = np.array([[0.0, 0.0, 1.0]] * 4)
    quat = _quat_wheel(np.zeros(4))
    a_np = g.wheel_support_poses(v, pos, quat, kernel="numpy")[1]
    a_nb = g.wheel_support_poses(v, pos, quat, kernel="numba")[1]
    np.testing.assert_array_equal(a_nb, a_np)


def test_env_forces_numpy(monkeypatch):
    monkeypatch.setenv("COARIA_WHEEL_SUPPORT_KERNEL", "numpy")
    assert g.wheel_support_kernel_name() == "numpy"
    monkeypatch.delenv("COARIA_WHEEL_SUPPORT_KERNEL")
    assert g.wheel_support_kernel_name() == "numba"
    g.warm_up_wheel_support(np.float32)


def test_numba_missing_falls_back(monkeypatch):
    """numba not importable: NumPy path by default, RuntimeError when numba is asked for."""
    monkeypatch.setitem(g._WS_NB, "k", None)
    assert g.wheel_support_kernel_name() == "numpy"
    t = _terrain(np.random.default_rng(0))
    pos, quat = np.array([[0.0, 0.0, 1.0]] * 4), _quat_wheel(np.zeros(4))
    out = g.wheel_support_poses(t, pos, quat)
    ref = g.wheel_support_poses(t, pos, quat, kernel="numpy")
    for o, r in zip(out, ref):
        np.testing.assert_array_equal(o, r)
    g.warm_up_wheel_support()  # no-op
    with pytest.raises(RuntimeError):
        g.wheel_support_poses(t, pos, quat, kernel="numba")


@pytest.mark.filterwarnings("ignore::RuntimeWarning")  # NumPy path: NaN / empty-slice warnings
def test_nan_inf_and_degenerate_sampling_match_numpy():
    """NaN heights propagate like ndarray.max (wheel inactive, a = NaN); NaN / inf / huge positions
    fall outside the grid (no undefined float->int); one sample along s gives slope NaN, not
    ZeroDivisionError; empty s_ / lat raise ValueError as the NumPy path does."""
    rng = np.random.default_rng(7)
    t = _terrain(rng)
    t.height[:] = t.base + 0.4  # everywhere active
    t.height[100, 60] = np.nan  # under the first wheel (x = 5, y = 0)
    pos = np.array([[5.0, 0.0, 0.5], [np.nan, 0.0, 0.5], [np.inf, 1.0, 0.5], [1e30, 0.0, 0.5],
                    [1.0, 1.0, 0.5]])
    quat = _quat_wheel(np.zeros(5))
    (act, a, _, _), _ = _compare(t, pos, quat)
    assert not act[0] and np.isnan(a[0])
    _compare(t, pos[4:], quat[4:], s_=np.array([0.0]))
    for kw in ({"s_": np.array([])}, {"lat": ()}):
        for k in ("numpy", "numba"):
            with pytest.raises(ValueError):
                g.wheel_support_poses(t, pos[4:], quat[4:], kernel=k, **kw)
