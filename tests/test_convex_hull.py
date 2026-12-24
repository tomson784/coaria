"""convex_hull_2d: Andrew's monotone chain (no Genesis)."""
from __future__ import annotations

import itertools

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.robots.wheel_loader import convex_hull_2d


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _brute_force_vertices(pts: np.ndarray) -> set[tuple[float, float]]:
    """Strict hull vertices: points not inside any triangle / segment of the others."""
    pts = np.unique(np.round(pts, 4), axis=0)
    out = set()
    for i, p in enumerate(pts):
        others = np.delete(pts, i, axis=0)
        inside = False
        for a, b in itertools.combinations(others, 2):  # on a segment between two others
            if abs(_cross(a, b, p)) < 1e-12 and np.all(p >= np.minimum(a, b)) \
                    and np.all(p <= np.maximum(a, b)):
                inside = True
                break
        if not inside:
            for a, b, c in itertools.combinations(others, 3):
                if abs(_cross(a, b, c)) < 1e-12:  # degenerate triangle
                    continue
                s = [_cross(a, b, p), _cross(b, c, p), _cross(c, a, p)]
                if min(s) >= 0 or max(s) <= 0:
                    inside = True
                    break
        if not inside:
            out.add(tuple(p))
    return out


@pytest.mark.parametrize("seed", range(40))
def test_hull_matches_brute_force(seed):
    rng = np.random.default_rng(seed)
    n = int(rng.integers(3, 14))
    pts = rng.integers(0, 5, (n, 2)).astype(float) if seed % 2 else rng.normal(size=(n, 2))
    hull = convex_hull_2d(pts)
    if len(hull) >= 3:
        assert {tuple(p) for p in hull} == _brute_force_vertices(pts)


@pytest.mark.parametrize("seed", range(20))
def test_hull_is_ccw_convex_and_contains_all_points(seed):
    rng = np.random.default_rng(100 + seed)
    pts = rng.normal(size=(500, 2))
    hull = convex_hull_2d(pts)
    m = len(hull)
    assert m >= 3
    assert len({tuple(p) for p in hull}) == m
    # strictly counter-clockwise turns (no collinear vertices)
    for i in range(m):
        assert _cross(hull[i - 1], hull[i], hull[(i + 1) % m]) > 0
    # every input point is on the left of (or on) every edge
    q = np.round(pts, 4)
    for i in range(m):
        a, b = hull[i], hull[(i + 1) % m]
        assert np.all(_cross(a, b, q.T) >= -1e-9)
    # starts at the lowest-x (then lowest-y) point
    assert tuple(hull[0]) == tuple(np.unique(q, axis=0)[0])


def test_degenerate_inputs():
    assert convex_hull_2d(np.zeros((4, 2))).tolist() == [[0.0, 0.0]]
    assert convex_hull_2d(np.array([[1.0, 0.0], [0.0, 0.0]])).tolist() == [[0, 0], [1, 0]]
    # collinear: only the two ends remain
    line = np.array([[0, 0], [1, 1], [2, 2], [3, 3]], float)
    assert convex_hull_2d(line).tolist() == [[0, 0], [3, 3]]
    vertical = np.array([[0, 2], [0, 0], [0, 1]], float)
    assert convex_hull_2d(vertical).tolist() == [[0, 0], [0, 2]]
    # square with points on its edges: corners only, CCW from (0, 0)
    sq = np.array([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0], [0, 0.5], [0.5, 0.5]], float)
    assert convex_hull_2d(sq).tolist() == [[0, 0], [1, 0], [1, 1], [0, 1]]


def test_rounds_to_tenth_millimetre():
    pts = np.array([[0, 0], [1, 0], [1.00001, 0.00001], [0, 1]], float)
    assert convex_hull_2d(pts).tolist() == [[0, 0], [1, 0], [0, 1]]


def test_rejects_wrong_shape():
    with pytest.raises(ValueError):
        convex_hull_2d(np.zeros((4, 3)))
