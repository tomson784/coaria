"""Micro-benchmark of the T0 heightfield hot paths (coaria.terrain.heightfield), CPU only.

Scripted tool passes through the standard dig pile (24 x 20 m, 0.1 m cell, pile at (13, 0),
r 4.5 m, h 2.2 m; genesis_wl defaults) with the CAD tools only: cad_wl bucket ("attitude",
drive in + curl + lift), cad_backhoe bucket ("drive", drag), cad_dozer blade ("push").
Per 100 Hz tick as the backends do: interact; relax_local(edge, 3 m) after a cut / push /
spill; every 5th tick relax(iterations=2) and fill_polygon (20 Hz terrain / camera).

The kernel is selected by COARIA_TERRAIN_KERNEL (numba / numpy). Prints the mean time per call
of each function (wrapped with perf_counter), the loop total and an md5 of the final heights
(the same with both kernels: bit-identical heights). Usage:

    PYTHONPATH=src python benchmarks/bench_numba_terrain_heightfield.py [--reps 3]
"""
from __future__ import annotations

import argparse
import hashlib
import time
from collections import defaultdict

import numpy as np

from coaria.terrain import heightfield as hf

TIMED = ("interact", "bucket_capacity", "relax_local", "relax", "fill_polygon", "_push_ahead",
         "_shove", "front_level")


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _tools():
    from coaria.robots.site_machines import site_machine
    from coaria.robots.wheel_loader import MODELS
    return {"cad_wl": MODELS["cad_wl"].bucket,
            "cad_backhoe": site_machine("cad_backhoe").tool.geometry,
            "cad_dozer": site_machine("cad_dozer").tool.geometry}


def _terrain():
    t = hf.HeightfieldTerrain(24.0, 20.0, 0.1)
    t.add_pile((13.0, 0.0), 4.5, 2.2, 0.8, 3.0)
    return t


def _poses(name, geom, dt):
    """(origin, R) per tick of a scripted pass (provisional trajectories, not site data)."""
    e = np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
    out = []
    if name == "cad_wl":  # drive in 3 s at 1 m/s, curl 1 s, lift 1 s
        for k in range(int(3 / dt)):
            out.append((np.array([6.5 + k * dt, 0.0, 0.0]) - e + [0, 0, 0.05], _rot_y(0.0)))
        x = out[-1][0][0]
        for k in range(int(1 / dt)):
            a = -0.9 * k * dt
            out.append((np.array([x, 0.0, 0.48 + 0.3 * k * dt]), _rot_y(a)))
        o = out[-1][0]
        for k in range(int(1 / dt)):
            out.append((o + [0.0, 0.0, 1.0 * k * dt], _rot_y(-0.9)))
    elif name == "cad_backhoe":  # bucket enters the pile top and drags towards -x
        for k in range(int(3 / dt)):
            a = 0.6 - 1.2 * k * dt / 3
            out.append((np.array([12.0 - 1.0 * k * dt, 0.5, 2.2 - 0.25 * k * dt]), _rot_y(a)))
        o = out[-1][0]
        for k in range(int(1 / dt)):
            out.append((o + [0.0, 0.0, 1.0 * k * dt], _rot_y(-0.6)))
    else:  # dozer: blade pushes through the pile at 1 m/s, 5 cm below the ground
        for k in range(int(6 / dt)):
            out.append((np.array([6.0 + k * dt, -1.0, 0.0]) - e - [0, 0, 0.05], _rot_y(0.0)))
    return out


def run(reps: int = 1):
    stats = defaultdict(list)
    orig = {n: getattr(hf.HeightfieldTerrain, n) for n in TIMED}

    def wrap(n, f):
        def g(*a, **k):
            t0 = time.perf_counter()
            r = f(*a, **k)
            stats[n].append(time.perf_counter() - t0)
            return r
        return g

    for n, f in orig.items():
        setattr(hf.HeightfieldTerrain, n, wrap(n, f))
    dt = 0.01
    tools = _tools()
    total = 0.0
    digest = hashlib.md5()
    try:
        for _ in range(reps):
            for name, geom in tools.items():
                t = _terrain()
                prev_e = None
                poses = _poses(name, geom, dt)
                t0 = time.perf_counter()
                for k, (o, R) in enumerate(poses):
                    e = o + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
                    v = np.zeros(3) if prev_e is None else (e - prev_e) / dt
                    prev_e = e
                    pose = hf.BucketPose(o, R, v)
                    rep = t.interact(geom, pose, dt)
                    if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
                        t.relax_local(e, half=3.0)
                    if k % 5 == 0:
                        t.relax(iterations=2)
                        if geom.mode != "push" and t.payload_volume > 0:
                            t.fill_polygon(geom, pose, t.payload_volume)
                total += time.perf_counter() - t0
                digest.update(t.height.tobytes())
                digest.update(np.float64(t.payload_volume).tobytes())
                stats[f"_ledger_{name}"].append(t.total_volume() + t.payload_volume
                                                + t.outside_volume)
    finally:
        for n, f in orig.items():
            setattr(hf.HeightfieldTerrain, n, f)
    return stats, total / reps, digest.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=3)
    args = ap.parse_args()
    kn = getattr(hf, "kernel_name", lambda: "numpy (no switch)")()
    t0 = time.perf_counter()
    if hasattr(hf, "warm_up"):
        hf.warm_up()
    print(f"kernel={kn} warm_up {(time.perf_counter() - t0) * 1e3:.1f} ms")
    run(1)  # warm caches
    stats, total, dig = run(args.reps)
    print(f"loop total per rep (3 tools, {total * 1e3:.1f} ms)  md5 {dig}")
    for n in TIMED:
        ts = np.array(stats.get(n, [0.0])) * 1e3
        print(f"  {n:16s} n={len(ts):5d}  mean {ts.mean():.4f} ms  median {np.median(ts):.4f}"
              f"  p95 {np.percentile(ts, 95):.4f}  max {ts.max():.3f}")


if __name__ == "__main__":
    main()
