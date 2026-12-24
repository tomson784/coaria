"""Micro-benchmark of `genesis_wl.wheel_support_poses` (one call per physics tick in the
physical dig / truck / fleet scenes): 4 wheels x 9 x 3 samples on a 0.1 m heightfield, wheel
poses as Genesis returns them (float32). Times the NumPy path and, when available, the numba
kernel (`COARIA_WHEEL_SUPPORT_KERNEL`).

    PYTHONPATH=src python benchmarks/bench_numba_wheel_support.py [--n 20000]
    PYTHONPATH=src python benchmarks/bench_numba_wheel_support.py --scene [--ticks 1200]

`--scene`: the real call inside a physical cad_wl dig (Genesis, CPU backend): per-call time of
`wheel_support_poses` and of `_update_support` (with the Genesis pose read / write), one
episode per kernel in the same process (needs Genesis; run serialised with other GPU jobs).
"""
from __future__ import annotations

import argparse
import inspect
import time

import numpy as np

from coaria.backends import genesis_wl as g
from coaria.terrain.heightfield import HeightfieldTerrain


def scene(seed: int = 0, dtype=np.float32):
    rng = np.random.default_rng(seed)
    t = HeightfieldTerrain(40.0, 30.0, 0.1, origin=(-10.0, -15.0))
    t.height = t.base + rng.uniform(0.0, 0.4, t.base.shape)
    pos = np.column_stack([rng.uniform(-5, 25, 4), rng.uniform(-10, 10, 4),
                           np.full(4, 0.8)]).astype(dtype)
    yaw = rng.uniform(-np.pi, np.pi, 4)
    # wheel link: axle = link z axis -> rotate x by +90 deg then yaw about world z
    qx = np.array([np.cos(np.pi / 4), np.sin(np.pi / 4), 0, 0])
    qz = np.column_stack([np.cos(yaw / 2), np.zeros(4), np.zeros(4), np.sin(yaw / 2)])
    w1, x1, y1, z1 = qz.T
    w2, x2, y2, z2 = qx
    quat = np.column_stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2]).astype(dtype)
    return t, pos, quat


def bench(fn, n: int) -> float:
    for _ in range(200):
        fn()
    best = np.inf
    for _ in range(5):
        t0 = time.perf_counter()
        for _ in range(n):
            fn()
        best = min(best, (time.perf_counter() - t0) / n)
    return best * 1e3


def scene_bench(ticks: int) -> None:
    import os
    import tempfile

    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
    from coaria.robots.wheel_loader import MODELS

    calls: list[float] = []
    upd: list[float] = []
    orig_ws, orig_up = g.wheel_support_poses, GenesisWheelLoaderBackend._update_support

    def ws(*a, **k):
        t0 = time.perf_counter()
        r = orig_ws(*a, **k)
        calls.append(time.perf_counter() - t0)
        return r

    def up(self):
        t0 = time.perf_counter()
        orig_up(self)
        upd.append(time.perf_counter() - t0)

    g.wheel_support_poses = ws
    GenesisWheelLoaderBackend._update_support = up
    cfg = GenesisWLConfig(model="cad_wl", material="soil", scenery=False,
                          out_dir=tempfile.mkdtemp())
    be = GenesisWheelLoaderBackend(cfg)
    spec = MODELS["cad_wl"]
    per = be.cfg.physics_hz // 20
    be.connect()
    try:
        for kern in ("numpy", "numba", "numpy", "numba"):
            os.environ["COARIA_WHEEL_SUPPORT_KERNEL"] = kern
            pol = WheelLoaderDigPolicy(per * be.tick_ns, DigParams(
                dig_boom=spec.dig_boom,
                approach_distance=cfg.pile_center[0] - cfg.pile_radius + 3.0 - spec.edge_x0))
            obs = be.reset()
            calls.clear()
            upd.clear()
            t0 = time.perf_counter()
            for _ in range(ticks // per):
                be.send_action(pol.act(obs))
                obs = be.step(per)
            wall = time.perf_counter() - t0
            c, u = np.array(calls[20:]) * 1e6, np.array(upd[20:]) * 1e6
            print(f"{kern:6s}: wheel_support_poses median {np.median(c):7.1f} us mean "
                  f"{c.mean():7.1f} p99 {np.percentile(c, 99):7.1f} | _update_support median "
                  f"{np.median(u):7.1f} us mean {u.mean():7.1f} | {len(c)} calls, "
                  f"{wall / ticks * 1e3:.2f} ms/tick")
    finally:
        be.disconnect()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20000)
    ap.add_argument("--scene", action="store_true")
    ap.add_argument("--ticks", type=int, default=1200)
    args = ap.parse_args()
    if args.scene:
        scene_bench(args.ticks)
        return
    t, pos, quat = scene()
    has_kernel = "kernel" in inspect.signature(g.wheel_support_poses).parameters
    kw = {"kernel": "numpy"} if has_kernel else {}
    ms = bench(lambda: g.wheel_support_poses(t, pos, quat, **kw), args.n)
    print(f"numpy : {ms * 1e3:8.2f} us/call")
    if has_kernel and g.wheel_support_kernel_name() == "numba":
        t0 = time.perf_counter()
        g.wheel_support_poses(t, pos, quat, kernel="numba")
        print(f"numba first call (compile or cache load): {time.perf_counter() - t0:.3f} s")
        ms2 = bench(lambda: g.wheel_support_poses(t, pos, quat, kernel="numba"), args.n)
        print(f"numba : {ms2 * 1e3:8.2f} us/call  ({ms / ms2:.1f}x)")


if __name__ == "__main__":
    main()
