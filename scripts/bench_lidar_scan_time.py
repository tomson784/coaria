"""LiDAR scan time per LiDAR tick, `lidar_objects` off vs scene / all.

Host, Genesis CPU, lockstep inline scans (lidar_wait), 300 ticks = 30 scans per case, one run.
Prints one JSON line per case (lidar_stats: scan_ms_mean, capture_ms_mean, objects_ms_mean,
objects_n, mean points per cloud, wall time of the step). Indicative only (not a benchmark).
The machine's links and the truck are seen as their visual triangle meshes (numba
from the sim extra).

    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/bench_lidar_scan_time.py
"""
from __future__ import annotations

import argparse
import json
import time

import numpy as np

OUT = "outputs/bench_lidar_scan_time"


def run(name, be, ticks=300):
    be.enable_lidar_drain(64)
    be.connect()
    t0 = time.perf_counter()
    be.step(ticks)
    wall = time.perf_counter() - t0
    fr = be.drain_lidar()
    st = be.lidar_stats()
    r = {"case": name, "scans": st["scans"], "scan_ms_mean": round(st["scan_ms_mean"], 2),
         "capture_ms_mean": round(st["capture_ms_mean"], 2),
         "objects_ms_mean": round(st.get("objects_ms_mean", 0.0), 3),
         "objects_n": st.get("objects_n", 0),
         "points_mean": int(np.mean([len(f.payload) for f, _ in fr])) if fr else 0,
         "step_wall_s": round(wall, 2)}
    print(json.dumps(r), flush=True)
    be.disconnect()


def main() -> None:
    argparse.ArgumentParser(description=__doc__.split("\n")[0]).parse_args()
    from coaria.adapters.ros2.backend import FLAT_PILE_CENTER
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.backends.site_joint import SiteJointBackend
    from coaria.backends.site_scenarios import build_scenario
    from coaria.backends.truck_scenario import truck_loading_config
    for mode in ("off", "all"):
        cfg, _ = build_scenario("cad_backhoe", grain_pool=0, out_dir=OUT, lidars=("roof",),
                                lidar_wait=True, lidar_objects=mode, motion="kinematic")
        run(f"cad_backhoe/kinematic objects={mode}", SiteJointBackend(SiteSimulator(cfg)))
    for model, dyn in (("cad_wl", "dynamic"), ("cad_wl", "kinematic")):
        for mode in ("off", "all"):
            be = GenesisWheelLoaderBackend(GenesisWLConfig(
                model=model, motion=dyn, lidars=("roof",), lidar_wait=True,
                lidar_objects=mode, pile_center=FLAT_PILE_CENTER,
                out_dir=OUT))
            run(f"{model}/{dyn} flat objects={mode} grain_pool={be.cfg.grain_pool}", be)
    for mode in ("off", "scene", "all"):
        cfg, _ = truck_loading_config(model="cad_wl", truck="cad_truck", motion="kinematic",
                                      lidars=("roof",), lidar_wait=True, lidar_objects=mode,
                                      out_dir=OUT)
        be = GenesisWheelLoaderBackend(cfg)
        run(f"cad_wl/kinematic truck_loading objects={mode} grain_pool={be.cfg.grain_pool}", be)


if __name__ == "__main__":
    main()
