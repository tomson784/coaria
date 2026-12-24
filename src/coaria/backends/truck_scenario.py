"""Truck-loading demo scenario (shared by scripts/run_truck_loading.py and tests).

Layout and policy parameters: `coaria.policies.truck_loading_site` (backend-free, also used by
the ROS 2 nodes and the bridge scenario "truck_loading"). This module adds the Genesis config.
"""
from __future__ import annotations

from pathlib import Path

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.policies.truck_loading import LoadingParams, TruckLoadingPolicy
from coaria.policies.truck_loading_site import (  # noqa: F401 - re-exported
    CAMERAS,
    PENETRATION,
    TERRAIN_ORIGIN,
    TERRAIN_SIZE,
    TRUCK_POSE,
    loading_params,
    loading_setup,
)
from coaria.robots.dump_truck import truck_spec


def truck_loading_config(model: str = "cad_wl", material: str = "crushed_stone",
                         passes: int = 2, truck: str = "cad_truck",
                         **kw) -> tuple[GenesisWLConfig, LoadingParams]:
    cfg = GenesisWLConfig(model=model, material=material, terrain_origin=TERRAIN_ORIGIN,
                          terrain_size=TERRAIN_SIZE, truck=truck_spec(truck), truck_pose=TRUCK_POSE,
                          camera_fixed=dict(CAMERAS), **kw)
    params = loading_params(model, truck, passes, cfg.pile_center, cfg.pile_radius)
    return cfg, params


def make_policy(be: GenesisWheelLoaderBackend, params: LoadingParams,
                control_hz: int = 20) -> TruckLoadingPolicy:
    geom, params = loading_setup(be.cfg.model, params,
                                 be.spec.urdf_path(Path(be.cfg.out_dir) / "urdf"),
                                 be.cfg.motion)
    ticks = be.cfg.physics_hz // control_hz
    return TruckLoadingPolicy(ticks * be.tick_ns, geom, params)
