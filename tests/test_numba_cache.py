"""coaria.numba_cache: no writable numba cache directory -> warn once, compile per process."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")
numba = pytest.importorskip("numba")


def _no_locator(monkeypatch):
    from numba.core import caching
    monkeypatch.setattr(caching.CacheImpl, "_locator_classes", [])  # as a read-only install


def test_cache_ok_true_normally(monkeypatch):
    from coaria import numba_cache
    monkeypatch.setattr(numba_cache, "_CHECKED", {})

    def probe(x):  # pragma: no cover - only decorated
        return x

    assert numba_cache.cache_ok(probe, "t") is True


def test_no_writable_cache_dir_warns_and_compiles(monkeypatch):
    from coaria import numba_cache
    from coaria.robots import kinematics as km
    _no_locator(monkeypatch)
    monkeypatch.setattr(numba_cache, "_CHECKED", {})
    monkeypatch.setattr(km, "_NB", {})
    monkeypatch.delenv("COARIA_KINEMATICS_KERNEL", raising=False)
    with pytest.warns(RuntimeWarning, match="no writable cache directory"):
        assert km.kernel_name() == "numba"  # built with cache=False, not a RuntimeError
    urdf = ('<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute">'
            '<parent link="a"/><child link="b"/><origin xyz="0 0 1"/><axis xyz="0 0 1"/>'
            '<limit lower="-1" upper="1"/></joint></robot>')
    k = km.URDFKinematics(urdf)
    T = k.link_transform("b", {"j": 0.3})
    np.testing.assert_allclose(T, k._link_transform_np("b", {"j": 0.3}, None), rtol=1e-12,
                               atol=1e-15)
