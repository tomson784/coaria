"""Micro-benchmark of coaria.rendering.payload_heap.heap_surface (display only, CPU).

Inputs are captured from the real call path (`wl_visuals.payload_heap`) for the CAD bucket
cad_wl (36 cases: 3 materials x 4 bucket angles x 3 fill fractions), then
heap_surface alone is timed on them with the kernel selected by COARIA_PAYLOAD_HEAP_KERNEL
(numba / numpy). Usage:

    PYTHONPATH=src python benchmarks/bench_numba_payload_heap.py [--reps 200]
"""
from __future__ import annotations

import argparse
import time

import numpy as np


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def capture_cases():
    from coaria.backends import wl_visuals
    from coaria.rendering import payload_heap as ph
    from coaria.robots.wheel_loader import MODELS
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain

    cases, calls = [], []
    orig = ph.heap_surface

    def grab(*a, **k):
        cases.append((a, k))
        return orig(*a, **k)

    ph.heap_surface = grab
    try:
        for model in ("cad_wl",):
            b = MODELS[model].bucket
            for mat in ("soil", "crushed_stone", "coarse_rock"):
                t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS[mat])
                for ang in (0.3, 0.0, -0.2, -0.6):
                    for frac in (0.3, 0.8, 1.1):
                        pose = BucketPose(np.zeros(3), _rot_y(ang))
                        calls.append((t, b, pose, frac * b.struck_capacity, b.width / 2))
                        wl_visuals.payload_heap(t, b, pose, frac * b.struck_capacity,
                                                b.width / 2)
    finally:
        ph.heap_surface = orig
    return cases, calls


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=200)
    args = ap.parse_args()
    t0 = time.perf_counter()
    from coaria.rendering import payload_heap as ph
    k = ph.warm_up() if hasattr(ph, "warm_up") else "numpy(orig)"
    print(f"kernel={k} import+warm_up: {(time.perf_counter() - t0) * 1e3:.1f} ms")
    from coaria.backends import wl_visuals
    cases, calls = capture_cases()
    print(f"cases={len(cases)}")
    for a, k in cases:
        ph.heap_surface(*a, **k)
    ts = []
    for _ in range(args.reps):
        for a, k in cases:
            t0 = time.perf_counter()
            ph.heap_surface(*a, **k)
            ts.append(time.perf_counter() - t0)
    ts = np.array(ts) * 1e3
    tr = []
    for _ in range(args.reps // 4):
        for c in calls:
            t0 = time.perf_counter()
            wl_visuals.payload_heap(*c)
            tr.append(time.perf_counter() - t0)
    tr = np.array(tr) * 1e3
    print(f"wl_visuals.payload_heap (incl. fill_polygon): mean {tr.mean():.3f} ms  "
          f"median {np.median(tr):.3f} ms  (n={len(tr)})")
    print(f"heap_surface: mean {ts.mean():.3f} ms  median {np.median(ts):.3f} ms  "
          f"p95 {np.percentile(ts, 95):.3f} ms  max {ts.max():.3f} ms  (n={len(ts)})")


if __name__ == "__main__":
    main()
