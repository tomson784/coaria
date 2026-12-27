"""The compiled wedge resistance against its NumPy code: the same bits. No Genesis."""
import dataclasses

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("numba")

from coaria.terrain import resistance as R
from coaria.terrain.heightfield import MATERIALS, BucketGeometry, BucketPose, HeightfieldTerrain

BUCKET = BucketGeometry(
    width=2.0, profile_xz=((0.0, 0.0), (1.0, 0.0), (0.9, 0.8), (0.1, 0.9)), edge_xz=(1.0, 0.0),
    lip_xz=(0.9, 0.8))


def both(monkeypatch, f):
    monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
    assert R._nb() is not None
    a = f()
    monkeypatch.setenv("COARIA_TERRAIN_KERNEL", "numpy")
    assert R._nb() is None
    return a, f()


def rotation(yaw, pitch):
    c, s, p, q = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ np.array([[p, 0, q], [0, 1, 0],
                                                                      [-q, 0, p]])


@pytest.mark.parametrize("cell", [0.05, 0.1, 0.2, 0.3, 0.45, 0.9])
def test_profile_ahead(monkeypatch, cell):
    rng = np.random.default_rng(int(cell * 100))
    t = HeightfieldTerrain(9.0, 7.2, cell, (-2.0, 1.0), base_height=-0.1)
    t.add_pile((2.0, 4.0), 3.0, 1.5, 0.4)
    t.height += rng.uniform(-0.05, 0.05, t.height.shape)
    model, outside = R.WedgeResistance(), 0
    for _ in range(300):  # also over the border of the grid and beyond it
        pose = BucketPose(np.array([rng.uniform(-3.5, 8.0), rng.uniform(0, 9.0),
                                    rng.uniform(-0.6, 1.0)]),
                          rotation(rng.uniform(-np.pi, np.pi), rng.uniform(-1, 1)), np.zeros(3))
        a, b = both(monkeypatch, lambda p=pose: model.observe(t, BUCKET, p))
        assert np.array_equal(a.x, b.x) and np.array_equal(a.h, b.h)
        assert np.array_equal(a.forward, b.forward)
        outside += not b.h.any()
    assert 0 < outside < 300


@pytest.mark.parametrize("n", [3, 8, 16, 40])
def test_trial_wedges(monkeypatch, n):
    rng = np.random.default_rng(n)
    for i in range(300):
        x = np.concatenate([[0.0], np.cumsum(rng.uniform(0.05, 0.4, n - 1))])
        h = np.maximum(rng.uniform(-0.2, 1.5, (5, n)), 0.0)
        phi = rng.uniform(0.3, 0.9)
        delta = phi * rng.uniform(0.3, 1.0)
        args = (x, h, rng.uniform(R.RAKE_MIN, R.WEDGE_SUM_MAX - phi - delta), phi, delta,
                *rng.uniform(0, 3e3, 2), rng.uniform(1e4, 2e4), (np.inf, 0.4)[i % 2])
        a, b = both(monkeypatch, lambda args=args: R.solve_wedge(*args))
        assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])
        if i < 20:  # the side faces stay NumPy
            a, b = both(monkeypatch, lambda args=args: R.solve_wedge(*args, 2.0))
            assert np.array_equal(a[0], b[0])


@pytest.mark.parametrize("material", sorted(MATERIALS))
def test_a_dig(monkeypatch, material):
    def dig():
        t = HeightfieldTerrain(8.0, 6.0, 0.1, (-2.0, -3.0), MATERIALS[material],
                               resistance="wedge")
        t.add_pile((3.0, 0.0), 2.0, 1.2, 0.5)
        out = []
        for k in range(150):
            pose = BucketPose(np.array([-0.5 + 0.02 * k, 0.1, 0.1 + 0.003 * k]),
                              rotation(0.1, -0.004 * k), np.array([2.0, 0.0, 0.3]))
            t.interact(BUCKET, pose, 0.01)
            out.append([*dataclasses.asdict(t.last_resistance).values()])
        return np.array([np.concatenate([np.ravel(v) for v in row]) for row in out]), t.height
    a, b = both(monkeypatch, dig)
    assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])
    assert a[0].any()
