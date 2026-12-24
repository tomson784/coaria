"""Rendering quality and camera image post-processing (pure NumPy; no simulator imports).

- `quality`: render settings that trade appearance against render time: renderer
  rasterizer | raytracer, quality fast / balanced / camera; only the raytracer computes
  physically based light transport.
- `camera_model`: post-processing of rendered RGB into a camera-like image (exposure, white
  balance, tone curve, lens, sensor noise, compression), with per-episode randomisation.
- `shading`: display colours of the terrain height field (albedo noise, slope, disturbed ground).
"""
from coaria.rendering.camera_model import CameraModel, CameraModelParams, CameraModelRanges
from coaria.rendering.quality import PRESETS, RenderQuality, Sun, render_quality

__all__ = ["PRESETS", "CameraModel", "CameraModelParams", "CameraModelRanges",
           "RenderQuality", "Sun", "render_quality"]
