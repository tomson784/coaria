"""Micro-benchmark of the forward-kinematics hot spots (URDFKinematics.link_transform /
link_twist, site_physical.holding_torques) for the public CAD machines.

No Genesis. Run:  PYTHONPATH=src python benchmarks/bench_kinematics_fk.py [--n 2000]
The kernel is chosen with COARIA_KINEMATICS_KERNEL (numpy | numba; default numba when it can be
imported). Prints us/call per function and machine.
"""
from __future__ import annotations

import argparse
import os
import time

import numpy as np

from coaria.backends.site_physical import holding_torques, lump_groups, parse_inertials
from coaria.robots import kinematics
from coaria.robots.site_machines import site_machine

MACHINES = ("cad_backhoe", "cad_dozer")


def _base(rng):
    from coaria.robots.kinematics import axis_angle
    T = np.eye(4)
    T[:3, :3] = axis_angle(rng.normal(size=3), rng.uniform(-np.pi, np.pi))
    T[:3, 3] = rng.normal(size=3) * 10
    return T


def _time(fn, n):
    fn()
    t0 = time.perf_counter()
    for _ in range(n):
        fn()
    return (time.perf_counter() - t0) / n * 1e6


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=2000)
    a = ap.parse_args()
    print("kernel:", kinematics.kernel_name() if hasattr(kinematics, "kernel_name") else "numpy",
          "| COARIA_KINEMATICS_KERNEL =", os.environ.get("COARIA_KINEMATICS_KERNEL", "(unset)"))
    rng = np.random.default_rng(0)
    for m in MACHINES:
        for k, v in _bench_machine(m, rng, a.n).items():
            print(f"{m:12s} {k:48s} {v:8.2f} us")


def _bench_machine(m: str, rng, n: int) -> dict[str, float]:
    spec = site_machine(m)
    kin = spec.kinematics()
    driven = [spec.joints[r] for r in spec.joints]
    _, props = lump_groups(kin, parse_inertials(spec.urdf_text()), driven)
    q = {j: float(rng.uniform(-0.5, 0.5)) for j in kin.joints}
    qd = {j: float(rng.uniform(-0.5, 0.5)) for j in kin.joints}
    base = _base(rng)
    tool = spec.tool.link
    depth = 0
    cur = tool
    while cur in kin.parent_joint:
        depth += 1
        cur = kin.joints[kin.parent_joint[cur]].parent
    v0, w0 = rng.normal(size=3), rng.normal(size=3)
    loads = [(tool, rng.normal(size=3), rng.normal(size=3) * 1000)]
    r = {
        f"link_transform(tool, depth {depth})": _time(
            lambda: kin.link_transform(tool, q, base), n),
        "link_transform(tool, base None)": _time(lambda: kin.link_transform(tool, q), n),
        "link_twist(tool)": _time(lambda: kin.link_twist(tool, q, qd, base, v0, w0), n),
        "axis_angle": _time(lambda: kinematics.axis_angle(np.array([0.0, 1.0, 0.0]), 0.3),
                            n),
        f"holding_torques({len(driven)} driven, {len(props)} props, 1 load)": _time(
            lambda: holding_torques(kin, driven, q, base, props, loads), n // 4),
    }
    return r


if __name__ == "__main__":
    main()
