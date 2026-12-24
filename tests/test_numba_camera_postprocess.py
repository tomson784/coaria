"""numba vs NumPy camera post-processing (CameraModel.process, src/coaria/rendering/camera_model.py).

Both kernels run the same float32 operations in the same order; float32 exp (haze weight) and
the 3-term luma dot can round differently, so the documented tolerance is max 1 LSB of the
uint8 output on a small fraction of pixels (measured: <= 1e-5 of the values on 640x360 photo
frames). JPEG is turned off for the comparison (an 1 LSB input change can move JPEG blocks by
more; the JPEG round trip itself is the same PIL call on both paths).
"""
from __future__ import annotations

from dataclasses import replace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("numba")

from coaria.rendering import CameraModel, CameraModelParams, CameraModelRanges
from coaria.rendering import camera_model as cm

_MAX_LSB = 1
_MAX_FRAC = 1e-3


def _scene(h, w, seed=0, sky=True):
    rng = np.random.default_rng(seed)
    rgb = rng.integers(0, 256, (h, w, 3), dtype=np.uint8)
    depth = rng.uniform(0.5, 800.0, (h, w)).astype(np.float32)
    if sky:
        depth[: h // 4] = np.inf
        depth[h // 4, ::3] = 0.0
        depth[h // 4 + 1, ::5] = np.nan
        depth[h // 4 + 2, ::4] = 6e3  # beyond the 5 km cut
        depth[h // 4 + 3, ::2] = -1.0
    return rgb, depth


def _pair(params, k, sky_haze, seed=11):
    a = CameraModel(params, k, sky_haze, rng=np.random.default_rng(seed))
    b = CameraModel(params, k, sky_haze, rng=np.random.default_rng(seed))
    return a, b


def _run(monkeypatch, a, b, rgb, depth, frames=2):
    for _ in range(frames):
        monkeypatch.setenv("COARIA_CAMERA_KERNEL", "numpy")
        assert cm.kernel_name() == "numpy"
        x = a.process(rgb, depth)
        monkeypatch.setenv("COARIA_CAMERA_KERNEL", "numba")
        assert cm.kernel_name() == "numba"
        y = b.process(rgb, depth)
        assert x.shape == y.shape and x.dtype == y.dtype == np.uint8
        d = np.abs(x.astype(np.int16) - y.astype(np.int16))
        assert d.max() <= _MAX_LSB
        assert (d > 0).mean() <= _MAX_FRAC
    return x, y


def _no_jpeg(p):
    return replace(p, jpeg_quality=0)


@pytest.mark.parametrize("seed", [0, 1, 2, 3])
def test_full_ranges_random_params(monkeypatch, seed):
    p = _no_jpeg(CameraModelRanges.full().sample(np.random.default_rng(seed)))
    a, b = _pair(p, 2, True)
    rgb, depth = _scene(2 * 90, 2 * 160, seed)
    _run(monkeypatch, a, b, rgb, depth)


@pytest.mark.parametrize("seed", [0, 1])
def test_mild_no_depth(monkeypatch, seed):
    p = CameraModelRanges.mild().sample(np.random.default_rng(seed))
    a, b = _pair(p, 1, False)
    rgb, _ = _scene(90, 160, seed)
    _run(monkeypatch, a, b, rgb, None)


@pytest.mark.parametrize("k,sky_haze", [(1, False), (2, False), (3, False), (1, True),
                                        (2, True), (3, True)])
def test_edge_params(monkeypatch, k, sky_haze):
    # every stage on, extreme values (clipping both ways, strong warp, saturation > 1)
    p = CameraModelParams(exposure_ev=1.5, wb_gain=(1.2, 1.0, 0.8), contrast=1.0, saturation=1.6,
                          vignette=0.6, k1=-0.2, k2=0.05, chromatic_px=2.0, blur_sigma=1.3,
                          shot_noise=0.01, read_noise=0.01)
    a, b = _pair(p, k, sky_haze)
    rgb, depth = _scene(k * 37, k * 53, 5)  # odd sizes
    _run(monkeypatch, a, b, rgb, depth)


def test_identity_stages_bit_identical(monkeypatch):
    # no exp (no haze) and no saturation: the same float32 ops in the same order
    p = CameraModelParams(exposure_ev=-0.4, vignette=0.3, k1=-0.05, chromatic_px=0.7,
                          blur_sigma=0.6, shot_noise=0.002, read_noise=0.002)
    a, b = _pair(p, 2, False)
    rgb, _ = _scene(2 * 60, 2 * 80, 3)
    x, y = _run(monkeypatch, a, b, rgb, None)
    np.testing.assert_array_equal(x, y)


def test_constant_and_extreme_images(monkeypatch):
    p = _no_jpeg(CameraModelRanges.full().nominal())
    for v in (0, 255):
        a, b = _pair(p, 2, True)
        rgb = np.full((2 * 20, 2 * 30, 3), v, np.uint8)
        depth = np.full((40, 60), np.inf, np.float32)  # all sky
        _run(monkeypatch, a, b, rgb, depth, frames=1)
        depth = np.full((40, 60), 1.0, np.float32)  # all near ground
        _run(monkeypatch, a, b, rgb, depth, frames=1)


def test_params_none_supersample(monkeypatch):
    a, b = _pair(None, 2, True)
    rgb, depth = _scene(2 * 30, 2 * 40, 7)
    _run(monkeypatch, a, b, rgb, depth)
    a, b = _pair(None, 2, False)
    _run(monkeypatch, a, b, rgb, None)


def test_jpeg_path_runs_and_identity_untouched(monkeypatch):
    monkeypatch.setenv("COARIA_CAMERA_KERNEL", "numba")
    p = CameraModelRanges.full().nominal()
    assert p.jpeg_quality > 0
    m = CameraModel(p, 2, True)
    rgb, depth = _scene(2 * 36, 2 * 64, 1)
    m.warm_up(*rgb.shape[:2])
    out = m.process(rgb, depth)
    assert out.shape == (36, 64, 3) and out.dtype == np.uint8
    ident = CameraModel(None)
    assert ident.process(rgb) is rgb


def test_warm_up_draws_no_noise(monkeypatch):
    monkeypatch.setenv("COARIA_CAMERA_KERNEL", "numba")
    p = CameraModelParams(shot_noise=0.003, read_noise=0.002)
    m = CameraModel(p, 1, False, rng=np.random.default_rng(4))
    st = m.rng.bit_generator.state
    m.warm_up(20, 30)
    assert m.rng.bit_generator.state == st


def test_numpy_forced_by_env(monkeypatch):
    monkeypatch.setenv("COARIA_CAMERA_KERNEL", "numpy")
    assert cm.kernel_name() == "numpy"
    monkeypatch.delenv("COARIA_CAMERA_KERNEL")
    assert cm.kernel_name() == "numba"


def test_shape_mismatch_raises(monkeypatch):
    # the kernels do not bounds-check: a wrong depth / rgb shape must raise, not read past the end
    monkeypatch.setenv("COARIA_CAMERA_KERNEL", "numba")
    m = CameraModel(CameraModelParams(vignette=0.2), 2, True)
    rgb, depth = _scene(40, 60, 2)
    with pytest.raises(ValueError):
        m.process(rgb, depth[:10, :10])
    with pytest.raises(ValueError):
        m.process(rgb[..., 0], depth)


def test_non_finite_params_stay_in_lut(monkeypatch):
    # exposure overflow -> inf gain, 0 * inf = NaN on black pixels: clipped to 0 on both paths
    p = CameraModelParams(exposure_ev=200.0, saturation=1.2)
    a, b = _pair(p, 1, False)
    rgb = np.zeros((12, 16, 3), np.uint8)
    rgb[::2] = 200
    _run(monkeypatch, a, b, rgb, None, frames=1)


def test_numpy_fallback_when_numba_missing(monkeypatch):
    import sys
    monkeypatch.setitem(sys.modules, "numba", None)  # import numba -> ImportError
    monkeypatch.setattr(cm, "_NB", {})
    monkeypatch.delenv("COARIA_CAMERA_KERNEL", raising=False)
    assert cm.kernel_name() == "numpy"
    m = CameraModel(CameraModelParams(vignette=0.2, blur_sigma=0.5), 2, True)
    m.warm_up(40, 60)  # no-op
    rgb, depth = _scene(40, 60, 3)
    assert m.process(rgb, depth).shape == (20, 30, 3)
