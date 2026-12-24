"""Depth images of the rasterized cameras (opt-in per camera). Pure NumPy.

What Genesis 1.5.0 returns (`Camera.render(depth=True)` with the rasterizer, checked in the
pinned source): the same forward pass as the colour image (flag `RET_DEPTH`; no extra draw),
then a blit of the multisampled depth buffer and a `glReadPixels(GL_DEPTH_COMPONENT, GL_FLOAT)`
linearized by `ext/pyrender/jit_render.read_depth_buf`:
z = 2 n f / (f + n - z_ndc (f - n)), the distance along the optical axis (z-depth, OpenGL eye
space) in metres, not the distance along the ray. A pixel where nothing was drawn keeps the
cleared depth 1.0, i.e. z = far (600 m in the COARIA scenes). The ray tracer computes depth
with the rasterizer as well (refused here: `depth_refusal`).

Output convention (REP-118, sensor_msgs/Image "32FC1"): metres along the optical axis,
float32; no return (nothing drawn up to the far plane: sky, beyond `far`) = +inf. NaN is not
used. Depth never goes through the camera sensor model (no noise, blur, vignette, JPEG): it is
the rasterized geometry. It sees every drawn mesh (terrain display, machines, truck, rocks),
unlike the height-field LiDAR. Not ground truth handed to a policy unless the user opts in:
a real depth sensor (stereo / ToF) would deliver a comparable image, without its noise model.
"""
from __future__ import annotations

import numpy as np

DEPTH_ENCODING = "32FC1"
DEPTH_DTYPE = "float32"
# far-plane test: a pixel with linearized depth >= far * (1 - FAR_REL_TOL) is "no return".
# With a 24-bit depth buffer, n = 0.1 m and f = 600 m, the representable depth next to the far
# plane is about 0.21 m nearer (dz = z^2 (f - n) / (2 n f) * 2^-23), so 600 * 1e-4 = 0.06 m
# separates the cleared value from any drawn surface.
FAR_REL_TOL = 1e-4


def depth_from_render(raw, far: float) -> np.ndarray:
    """Rendered depth (h, w) (metres along the optical axis, `far` where nothing was drawn) ->
    a NEW C-contiguous float32 array (never a view of `raw`: the renderer may reuse its
    buffer) with +inf for no return (>= far (1 - FAR_REL_TOL), <= 0 or not finite)."""
    if not far > 0:
        raise ValueError("far must be positive")
    d = np.array(raw, dtype=np.float32, copy=True, order="C")
    if d.ndim != 2:
        raise ValueError(f"depth image must be (h, w), got {d.shape}")
    bad = ~np.isfinite(d) | (d <= 0) | (d >= np.float32(far * (1.0 - FAR_REL_TOL)))
    d[bad] = np.inf
    return d


def depth_sensor_frame(cam: str, stamp, depth: np.ndarray):
    """The hand-over of a depth image: `SensorFrame` named like the colour frame of
    the camera (`camera_<cam>`), same stamp (acquisition) and frame_id
    (`camera_<cam>_optical`), encoding "32FC1", (h, w) float32 on the CPU. The backends put it
    into their drain right after the colour frame of the same render (`drain_frames()`), so
    consumers pair it by order, name and stamp (`coaria.adapters.ros2.camera_out`)."""
    from coaria.core.contracts import SensorFrame
    if depth.dtype != np.float32 or depth.ndim != 2:
        raise ValueError(f"depth must be (h, w) float32, got {depth.shape} {depth.dtype}")
    return SensorFrame(f"camera_{cam}", stamp, f"camera_{cam}_optical", DEPTH_ENCODING,
                       depth.shape, DEPTH_DTYPE, "cpu", depth)


def is_depth_frame(frame) -> bool:
    return getattr(frame, "encoding", None) == DEPTH_ENCODING


def validate_depth_cameras(depth_cameras, cameras) -> tuple[str, ...]:
    """`depth_cameras` as a tuple: distinct names, each one of `cameras`."""
    d = tuple(depth_cameras)
    if len(set(d)) != len(d) or not all(isinstance(c, str) and c for c in d):
        raise ValueError(f"depth_cameras must be distinct camera names, got {d!r}")
    missing = [c for c in d if c not in tuple(cameras)]
    if missing:
        raise ValueError(f"depth_cameras {missing} are not among the cameras "
                         f"{tuple(cameras)}")
    return d


def depth_refusal(q) -> str | None:
    """Why a depth image cannot be published with the RGB of render quality `q`
    (`coaria.rendering.quality.RenderQuality`), or None. Fail closed: the ray tracer (depth
    would come from a second, rasterized pass, not the traced image) and supersampling (the
    depth would have to be resampled to the output size; not implemented)."""
    if q.renderer != "rasterizer":
        return f"depth needs the rasterizer (render quality {q.name!r} uses {q.renderer!r})"
    if q.supersample != 1:
        return (f"depth needs supersample 1 (render quality {q.name!r} renders at "
                f"{q.supersample}x)")
    return None


__all__ = ["DEPTH_DTYPE", "DEPTH_ENCODING", "FAR_REL_TOL", "depth_from_render", "depth_refusal",
           "depth_sensor_frame", "is_depth_frame", "validate_depth_cameras"]
