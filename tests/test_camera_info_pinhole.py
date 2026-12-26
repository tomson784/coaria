"""CameraInfo is an undistorted pinhole (K, plumb_bob zeros): fail closed for render qualities
whose camera model warps the geometry. No Genesis rendering: the configs
and the camera model are pure; GenesisWheelLoaderBackend is only constructed (not connected)."""
from __future__ import annotations

from dataclasses import replace

import pytest

np = pytest.importorskip("numpy")

from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping
from coaria.rendering.camera_model import CameraModel, CameraModelRanges
from coaria.rendering.quality import PRESETS, parse_overrides, pinhole_refusal, render_quality

# (renderer, quality) pairs
WARPED = (("rasterizer", "camera"), ("raytracer", "camera"), ("nyx", "camera"))
# nyx: projection measured against the pinhole model (centre and corners within 0.5 px at
# 640x360, gs-nyx-plugin 0.1.12, 2026-12-26)
PINHOLE = (("rasterizer", "fast"), ("rasterizer", "balanced"), ("nyx", "balanced"))


def test_presets_split_into_pinhole_and_warped():
    assert set(PRESETS) == set(WARPED) | set(PINHOLE)  # a new preset must be classified here
    for r, q in PINHOLE:
        assert pinhole_refusal(render_quality(q, r)) is None
    for r, q in WARPED:
        reason = pinhole_refusal(render_quality(q, r))
        assert reason is not None and "lens distortion" in reason and q in reason and r in reason


def test_randomize_and_overrides():
    assert "render_randomize" in pinhole_refusal(render_quality("balanced", randomize=True))
    for v in ("mild", "none"):
        q = render_quality("camera", **parse_overrides(f"camera_model={v}"))
        assert pinhole_refusal(q) is None
    q = render_quality("fast", **parse_overrides("camera_model=full"))
    assert pinhole_refusal(q) is not None


def test_warps_geometry_flags_each_pixel_moving_parameter():
    assert not CameraModelRanges().warps_geometry
    assert not CameraModelRanges.mild().warps_geometry
    assert CameraModelRanges.full().warps_geometry
    for f in ("k1", "k2", "chromatic_px"):
        assert replace(CameraModelRanges(), **{f: (0.0, 0.01)}).warps_geometry


def _dot_centroid(params, xy=(30, 20), size=(160, 90)):
    w, h = size
    img = np.zeros((h, w, 3), np.uint8)
    img[xy[1], xy[0]] = 255
    g = replace(params, blur_sigma=0.0, shot_noise=0.0, read_noise=0.0, jpeg_quality=0,
                vignette=0.0, exposure_ev=0.0, contrast=0.0)
    out = CameraModel(g).process(img)[..., 1].astype(float)
    yy, xx = np.nonzero(out > 0.3 * out.max())
    wt = out[yy, xx]
    return (xx * wt).sum() / wt.sum(), (yy * wt).sum() / wt.sum()


def test_flag_matches_what_the_camera_model_does():
    """The accepted model keeps every pixel in place; the refused one moves them."""
    cx, cy = _dot_centroid(CameraModelRanges.mild().nominal())
    assert (cx, cy) == pytest.approx((30, 20), abs=1e-6)
    cx, cy = _dot_centroid(CameraModelRanges.full().nominal())
    assert np.hypot(cx - 30, cy - 20) > 0.5


@pytest.mark.parametrize("rq", PINHOLE + WARPED)
def test_bridge_config_refuses_warped_presets_with_genesis_cameras(rq):
    r, q = rq
    kw = {"backend": "genesis", "model": "cad_wl", "cameras": ("ego",), "renderer": r,
          "render_quality": q}
    if rq in WARPED:
        with pytest.raises(ValueError, match="CameraInfo would not describe") as e:
            BridgeConfig(**kw)
        assert "camera_model=" not in str(e.value)  # the bridge CLI has no such override
    else:
        c = BridgeConfig(**kw)
        assert (c.renderer, c.render_quality) == rq
    # not checked where the preset does not reach the images: no cameras, or the Mock
    BridgeConfig(backend="genesis", model="cad_wl", renderer=r, render_quality=q)
    BridgeConfig(backend="mock", cameras=("ego",), renderer=r, render_quality=q)


@pytest.mark.parametrize("old", ["photo", "raytrace"])
def test_bridge_config_old_presets_warn_and_are_refused_with_cameras(old):
    with (pytest.warns(DeprecationWarning, match=f"quality={old}"),
          pytest.raises(ValueError, match="CameraInfo would not describe")):
        BridgeConfig(backend="genesis", model="cad_wl", cameras=("ego",), render_quality=old)
    with pytest.warns(DeprecationWarning):
        c = BridgeConfig(backend="genesis", model="cad_wl", render_quality=old)
    assert (c.renderer, c.render_quality) == (
        "raytracer" if old == "raytrace" else "rasterizer", "camera")


def test_bridge_config_cli_mapping_and_unknown_preset():
    with pytest.raises(ValueError, match="lens distortion"):
        config_from_mapping({"backend": "genesis", "model": "cad_wl", "cameras": "ego",
                             "render_quality": "camera"})
    with pytest.raises(ValueError, match="lens distortion"):
        config_from_mapping({"backend": "genesis", "model": "cad_wl", "cameras": "ego",
                             "renderer": "raytracer"})  # quality unset: camera
    with pytest.raises(ValueError, match="offers only the quality 'camera'"):
        config_from_mapping({"backend": "genesis", "model": "cad_wl",
                             "renderer": "raytracer", "render_quality": "fast"})
    with pytest.raises(ValueError, match="unknown render quality"):
        BridgeConfig(backend="genesis", model="cad_wl", cameras=("ego",),
                     render_quality="cinema")


@pytest.mark.parametrize("rq", PINHOLE + WARPED)
def test_genesis_wl_camera_intrinsics_per_preset(rq):
    r, q = rq
    pytest.importorskip("genesis")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_wl"].available():
        pytest.skip("assets/models cad_wl not present")
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", cameras=("ego",),
                                                   camera_res=(160, 96), renderer=r,
                                                   render_quality=q))
    if rq in WARPED:
        with pytest.raises(ValueError, match="lens distortion.*camera_model=mild"):
            be.camera_intrinsics()
        return
    K = be.camera_intrinsics()["ego"]["K"]
    assert K[0, 2] == 80 and K[1, 2] == 48 and K[0, 0] == K[1, 1]


def test_bridge_cli_refuses_with_exit_code_2(capsys):
    pytest.importorskip("rclpy")
    from coaria.adapters.ros2.bridge import main
    rc = main(["--backend", "genesis", "--model", "cad_wl", "--cameras", "ego",
               "--render-quality", "camera"])
    assert rc == 2
    assert "lens distortion" in capsys.readouterr().err
    rc = main(["--backend", "genesis", "--model", "cad_wl", "--cameras", "ego",
               "--render-quality", "photo"])  # old name: deprecation line, same refusal
    err = capsys.readouterr().err
    assert rc == 2 and "lens distortion" in err
    assert "--render-quality photo is deprecated, use --render-quality camera" in err
