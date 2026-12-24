"""Lock policy of the parallel numba kernels (coaria.rendering.numba_threads) and the
setup-time warm-up of the camera models (CameraPipeline(res=...))."""
import threading
import warnings

import pytest

np = pytest.importorskip("numpy")

from coaria.rendering import numba_threads as nt


def test_shared_lock_until_the_layer_is_known_and_under_workqueue(monkeypatch):
    own = threading.Lock()
    monkeypatch.setattr(nt, "_STATE", {})
    monkeypatch.setattr(nt, "threading_layer", lambda: None)
    assert nt.kernel_lock(own) is nt._SHARED_LOCK
    monkeypatch.setattr(nt, "threading_layer", lambda: "workqueue")
    assert nt.kernel_lock(own) is nt._SHARED_LOCK
    for layer in ("omp", "tbb"):
        monkeypatch.setattr(nt, "threading_layer", lambda layer=layer: layer)
        assert nt.kernel_lock(own) is own


def test_layer_after_a_parallel_launch():
    pytest.importorskip("numba")
    from coaria.rendering.camera_model import CameraModel, CameraModelParams, kernel_name
    if kernel_name() != "numba":
        pytest.skip("camera kernel forced to NumPy")
    CameraModel(CameraModelParams()).warm_up(16, 24)
    layer = nt.threading_layer()
    assert layer in ("omp", "tbb", "workqueue")
    own = threading.Lock()
    assert nt.kernel_lock(own) is (nt._SHARED_LOCK if layer == "workqueue" else own)


def test_only_the_tbb_version_warning_is_filtered(monkeypatch):
    pytest.importorskip("numba")
    from numba.core.errors import NumbaWarning
    monkeypatch.setattr(nt, "_STATE", {})
    with warnings.catch_warnings(record=True) as rec:
        warnings.simplefilter("always")
        nt.quiet_tbb_warning()  # inserted in front of "always"
        warnings.warn("\x1b[1mThe TBB threading layer requires TBB version 2021 update 6 or "
                      "later\x1b[0m", NumbaWarning, stacklevel=1)
        warnings.warn("some other numba warning", NumbaWarning, stacklevel=1)
    # NumbaWarning wraps its message in ANSI highlighting
    assert ["some other numba warning" in str(w.message) for w in rec] == [True]


def test_camera_pipeline_warms_up_its_models(monkeypatch):
    """With res: every model's warm_up at the render size (warm_up itself is a no-op for
    identity models and with the NumPy kernel)."""
    from coaria.backends.render_setup import CameraPipeline
    from coaria.rendering.camera_model import CameraModel
    from coaria.rendering.quality import render_quality
    calls = []
    monkeypatch.setattr(CameraModel, "warm_up",
                        lambda self, h, w: calls.append((self.identity, h, w)))
    CameraPipeline(render_quality("camera"), ["a", "b"])  # no res: no warm-up
    assert calls == []
    q = render_quality("camera")
    CameraPipeline(q, ["a", "b"], res=(64, 36))
    assert [(h, w) for _, h, w in calls] == [(36 * q.supersample, 64 * q.supersample)] * 2
