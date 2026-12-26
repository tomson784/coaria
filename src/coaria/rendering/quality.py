"""Render settings: rendering method and look, realism versus render time.

Two axes: the renderer (the rendering method) and the quality (the look). Together they set
what the renderer draws (lights, shadows, terrain detail, supersampling, sky and haze from
depth) and the camera image post-processing applied afterwards. Physics, terrain ledger, sensor
timing and the Observation contract do not change with them; only the pixels and the render
time do. Values are provisional (not calibrated against a real camera).

  renderer rasterizer (default; Genesis rasterizer, real time):
    fast:     current look, no post-processing (highest RTF; training at scale, smoke tests)
    balanced: sun + sky light, terrain detail, image post-processing without lens warp (data)
    camera:   + 2x supersampling, sky gradient and haze from depth, lens distortion,
              chromatic aberration, JPEG (camera-like look)
  renderer raytracer (Genesis RayTracer = LuisaRender, CUDA; offline, far slower than real time;
  needs LuisaRender built, docs/manual.md):
    camera:   path tracing: sun as a distant sphere light, sky as an emissive environment
              sphere, `spp` samples per pixel (+ denoiser), and the camera post-processing
              without the depth-based sky / haze (tracer depth output not checked). The only
              look of the ray tracer: fast / balanced are refused (ValueError).

The quality left unset is the renderer's default (rasterizer: fast, raytracer: camera). The old
single-word presets are deprecated aliases for contract 0.4.x: "photo" = rasterizer + camera,
"raytrace" = raytracer + camera (`coaria.core.naming.normalize_render`).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

from coaria.core.naming import (
    RENDER_QUALITY_LEGACY,
    RENDERER_QUALITIES,
    RENDERERS,
    legacy_preset_name,
    normalize_render,
)
from coaria.rendering.camera_model import CameraModelRanges


@dataclass(frozen=True)
class Sun:
    elevation_deg: float = 42.0
    azimuth_deg: float = 215.0  # direction the light comes FROM, from +x towards +y
    color: tuple[float, float, float] = (1.0, 0.96, 0.88)
    intensity: float = 5.0

    def direction(self) -> tuple[float, float, float]:
        """Unit vector the light travels along (towards the ground)."""
        el, az = math.radians(self.elevation_deg), math.radians(self.azimuth_deg)
        d = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
        return (-d[0], -d[1], -d[2])


@dataclass(frozen=True)
class RenderQuality:
    name: str = "fast"
    shadow: bool = True
    sun: Sun | None = None  # None: the Genesis default light (as before)
    ambient: tuple[float, float, float] = (0.35, 0.35, 0.35)
    background: tuple[float, float, float] = (0.62, 0.74, 0.88)
    terrain_detail: bool = False  # albedo noise octaves, slope / disturbed-ground colours
    supersample: int = 1  # render at k x resolution, box-filter down (anti-aliasing)
    sky_haze: bool = False  # needs a depth render: sky gradient and distance haze
    haze_distance: float = 450.0  # m, distance at which 63 % of the colour is haze
    camera_model: CameraModelRanges | None = None  # None: no post-processing
    randomize: bool = False  # sample camera-model parameters per episode (seeded)
    renderer: str = "rasterizer"  # "rasterizer" | "raytracer" | "nyx"
    spp: int = 64  # ray tracer, nyx: samples per pixel
    denoise: bool = True  # ray tracer (OptiX denoiser), nyx
    sky_rgb: tuple[float, float, float] = (0.55, 0.70, 0.92)  # ray tracer: environment emission
    sky_intensity: float = 1.0

    def with_overrides(self, **kw) -> RenderQuality:
        return replace(self, **{k: v for k, v in kw.items() if v is not None})


class _Presets(dict):
    """(renderer, quality) -> RenderQuality. The old string keys ("fast", "balanced", "photo",
    "raytrace") still resolve, with a DeprecationWarning for the renamed ones."""

    def __missing__(self, key):
        if isinstance(key, str):
            r, q = normalize_render(None, key, "PRESETS", stacklevel=3)
            return self[(r, q)]
        raise KeyError(key)


# the values of the old presets fast / balanced / photo / raytrace, unchanged
PRESETS: dict[tuple[str, str], RenderQuality] = _Presets({
    ("rasterizer", "fast"): RenderQuality("fast"),
    ("rasterizer", "balanced"): RenderQuality(
        "balanced", sun=Sun(), ambient=(0.30, 0.33, 0.38), terrain_detail=True,
        camera_model=CameraModelRanges.mild()),
    ("rasterizer", "camera"): RenderQuality(
        "camera", sun=Sun(intensity=5.5), ambient=(0.28, 0.32, 0.38), terrain_detail=True,
        supersample=2, sky_haze=True, camera_model=CameraModelRanges.full()),
    ("raytracer", "camera"): RenderQuality(
        "camera", sun=Sun(intensity=5.5), terrain_detail=True, renderer="raytracer",
        camera_model=CameraModelRanges.full()),
    ("nyx", "balanced"): RenderQuality(
        "balanced", sun=Sun(), terrain_detail=True, renderer="nyx", spp=16,
        camera_model=CameraModelRanges.mild()),
    ("nyx", "camera"): RenderQuality(
        "camera", sun=Sun(), terrain_detail=True, renderer="nyx", spp=64,
        camera_model=CameraModelRanges.full()),
})


_SCALAR_FIELDS = {"shadow": bool, "terrain_detail": bool, "supersample": int, "sky_haze": bool,
                  "haze_distance": float, "randomize": bool, "spp": int, "denoise": bool,
                  "sky_intensity": float, "renderer": str}


def parse_overrides(text: str) -> dict:
    """'supersample=1,sky_haze=0,camera_model=none,sun=none' -> field overrides. Only scalar
    fields, plus `camera_model=none|mild|full` and `sun=none|default`."""
    from coaria.rendering.camera_model import CameraModelRanges
    out: dict = {}
    for item in filter(None, (t.strip() for t in text.split(","))):
        k, _, v = item.partition("=")
        k, v = k.strip(), v.strip().lower()
        if k in _SCALAR_FIELDS:
            typ = _SCALAR_FIELDS[k]
            out[k] = v in ("1", "true", "yes", "on") if typ is bool else typ(v)
            if k == "renderer" and v not in RENDERERS:
                raise ValueError(f"renderer must be one of {', '.join(RENDERERS)}, not {v!r}")
        elif k == "camera_model":
            out[k] = {"none": None, "mild": CameraModelRanges.mild(),
                      "full": CameraModelRanges.full()}[v]
        elif k == "sun":
            out[k] = {"none": None, "default": Sun()}[v]
        else:
            raise ValueError(f"unknown render quality field {k!r}")
    return out


def preset(quality: str | None = None, renderer: str | None = None,
           where: str = "render") -> RenderQuality:
    """The preset of a (renderer, quality) pair (`normalize_render`: None = default, old
    qualities map with a DeprecationWarning, the ray tracer with fast / balanced raises)."""
    return PRESETS[normalize_render(renderer, quality, where, stacklevel=3)]


def render_quality(name: str | None = None, renderer: str | None = None,
                   **overrides) -> RenderQuality:
    """Preset by quality `name` and `renderer` (see `preset`), with optional field overrides
    (None values are ignored). The `renderer` field itself is not an override here: raw
    `renderer=` overrides (`parse_overrides`) are applied by `quality_of` after the preset."""
    q = PRESETS[normalize_render(renderer, name, "render_quality", stacklevel=3)]
    q = q.with_overrides(**{k: v for k, v in overrides.items() if k not in ("camera_model", "sun")})
    # None is a meaningful value for these two (switch off), so apply them when given
    return replace(q, **{k: overrides[k] for k in ("camera_model", "sun") if k in overrides})


def label(q: RenderQuality) -> str:
    """'<renderer> / <quality>' for messages, e.g. 'rasterizer / camera'."""
    return f"{q.renderer} / {q.name}"


def pinhole_refusal(q: RenderQuality) -> str | None:
    """Why an undistorted pinhole description (K, plumb_bob with zero coefficients, as
    `camera_intrinsics` and the ROS 2 CameraInfo give it) would NOT describe the images rendered
    with `q`, or None when it does. Fail closed: refused are `randomize` (a sensor model sampled
    per camera) and a camera model that warps the geometry (`CameraModelRanges.warps_geometry`;
    the quality "camera", with either renderer). Supersampling (centred box filter), blur, exposure,
    vignetting, noise and JPEG do not move the image geometry and are accepted."""
    if q.randomize:
        return ("render_randomize samples a sensor model per camera that this pinhole "
                "description does not cover")
    if q.camera_model is not None and q.camera_model.warps_geometry:
        return (f"render quality {q.name!r} ({q.renderer}) applies lens distortion / chromatic "
                "aberration that an undistorted pinhole (plumb_bob zeros) does not describe and "
                "no exact plumb_bob coefficients exist for; use the rasterizer with a quality "
                "without it (fast, balanced)")
    return None


__all__ = ["PRESETS", "RENDERERS", "RENDERER_QUALITIES", "RENDER_QUALITY_LEGACY", "RenderQuality",
           "Sun", "label", "legacy_preset_name", "normalize_render", "parse_overrides",
           "pinhole_refusal", "preset", "render_quality"]
