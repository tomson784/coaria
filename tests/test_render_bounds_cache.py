"""Rasterizer rebuild: vertex bounds cached per primitive (render_setup._cache_primitive_bounds)."""
import pytest

np = pytest.importorskip("numpy")

from coaria.backends.render_setup import _BoundsCachedPositions


def test_cached_bounds_equal_numpy_and_are_reused():
    rng = np.random.default_rng(0)
    p = rng.normal(size=(1000, 3)).astype(np.float32)
    v = p.view(_BoundsCachedPositions)
    lo, hi = v.min(axis=0), v.max(axis=0)
    np.testing.assert_array_equal(lo, p.min(axis=0))
    np.testing.assert_array_equal(hi, p.max(axis=0))
    assert v.min(axis=0) is lo and v.max(axis=0) is hi  # computed once
    # other reductions are not cached
    assert v.min() == p.min() and v.max(axis=1).shape == (1000,)


def test_patch_is_installed_once():
    pytest.importorskip("genesis")
    import genesis.ext.pyrender.jit_render as jr

    from coaria.backends.render_setup import _cache_primitive_bounds
    _cache_primitive_bounds()
    f = jr.JITRenderer.set_primitive
    _cache_primitive_bounds()
    assert jr.JITRenderer.set_primitive is f and f._coaria_bounds
