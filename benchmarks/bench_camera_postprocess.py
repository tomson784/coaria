"""Micro-benchmark of CameraModel.process (camera post-processing, src/coaria/rendering/camera_model.py).

Realistic sizes: photo preset renders 1280x720 (supersample 2) with depth for sky / haze and
writes 640x360; balanced renders 640x360 without depth. Synthetic image: smooth gradients plus
texture noise; depth with a sky band (inf) on top and a ramp of distances below.

Usage:
  PYTHONPATH=src python benchmarks/bench_camera_postprocess.py [--n 50] [--kernel numpy|numba|both]

The kernel is chosen per run by COARIA_CAMERA_KERNEL (the script sets it). Times are wall-clock
medians per call (time.perf_counter), after one warm-up call; JPEG (PIL) is included when the
preset samples a quality, and reported separately as `jpeg-off`.
"""
from __future__ import annotations

import argparse
import os
import statistics
import time

import numpy as np


def scene(h: int, w: int, seed: int = 0):
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    base = np.stack([xx / w, yy / h, 0.5 + 0.5 * np.sin(xx / 37.0) * np.cos(yy / 23.0)], -1)
    rgb = np.clip(base * 200 + rng.normal(0, 18, (h, w, 3)), 0, 255).astype(np.uint8)
    depth = (5.0 + 600.0 * (1.0 - yy / h) ** 2).astype(np.float32)
    depth[: h // 4] = np.inf  # sky
    depth[h // 4: h // 4 + 3, ::7] = 0.0  # a few invalid samples
    return rgb, depth


def build(preset: str, randomize: bool, jpeg: bool):
    from coaria.rendering import render_quality
    from coaria.rendering.camera_model import make_camera_models
    q = render_quality(preset).with_overrides(randomize=randomize)
    m = make_camera_models(q, ["cam"], seed=1)["cam"]
    if not jpeg and m.p is not None:
        from dataclasses import replace
        m.p = replace(m.p, jpeg_quality=0)
    return m, q


def timeit(fn, n: int) -> tuple[float, float]:
    fn()
    ts = []
    for _ in range(n):
        t = time.perf_counter()
        fn()
        ts.append(1e3 * (time.perf_counter() - t))
    return statistics.median(ts), min(ts)


def run(kernel: str, n: int) -> None:
    os.environ["COARIA_CAMERA_KERNEL"] = kernel
    import coaria.rendering.camera_model as cm
    print(f"kernel={kernel} (active: {cm.kernel_name() if hasattr(cm, 'kernel_name') else 'numpy'})")
    for preset, randomize, jpeg in [("photo", False, True), ("photo", False, False),
                                    ("photo", True, True), ("balanced", False, False),
                                    ("balanced", True, False)]:
        m, q = build(preset, randomize, jpeg)
        out_h, out_w = 360, 640
        rgb, depth = scene(out_h * q.supersample, out_w * q.supersample)
        d = depth if m.needs_depth else None
        med, mn = timeit(lambda m=m, rgb=rgb, d=d: m.process(rgb, d), n)
        tag = f"{preset}{'-rand' if randomize else ''}{'' if jpeg else ' jpeg-off'}"
        print(f"  {tag:24s} in {rgb.shape[1]}x{rgb.shape[0]}  median {med:6.2f} ms  min {mn:6.2f} ms"
              f"  (blur {m.p.blur_sigma:.2f}, jpeg {m.p.jpeg_quality})")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=50)
    ap.add_argument("--kernel", default="both", choices=["numpy", "numba", "both"])
    a = ap.parse_args()
    for k in (["numpy", "numba"] if a.kernel == "both" else [a.kernel]):
        run(k, a.n)


if __name__ == "__main__":
    main()
