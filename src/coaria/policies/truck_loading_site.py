"""Truck-loading demo layout and policy parameters (backend-free; numpy only).

Shared by the direct path (`coaria.backends.truck_scenario`, scripts/run_truck_loading.py) and
the ROS 2 nodes (`coaria.adapters.ros2.planner` / `tracker`, bridge scenario "truck_loading").

Layout (demo data, not site data): pile as in run_dig.py (centre x 13 m), loader starts at the
origin facing +x, truck parallel to the dig line on the right (bed centre (3, -10)). Terrain grid
enlarged so the truck area is on the grid (spillage stays visible).

The policy side uses prior machine / site data only (the machine description, the planned
layout above, `LoadingParams`); nothing here reads simulator ground truth.
"""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np

from coaria.core.naming import MOTION_MODELS, motion_arg
from coaria.policies.truck_loading import LoaderGeometry, LoadingParams, TruckLoadingPolicy
from coaria.robots.dump_truck import TRUCKS, truck_spec
from coaria.robots.wheel_loader import MODELS

PENETRATION = 3.0  # m beyond the pile toe at which crowding starts at the latest
TRUCK_POSE = (3.0, -10.0, 0.0)
TERRAIN_ORIGIN = (-4.0, -15.0)
TERRAIN_SIZE = (24.0, 25.0)
# pile of the default scene (= GenesisWLConfig.pile_center / pile_radius defaults)
PILE_CENTER = (13.0, 0.0)
PILE_RADIUS = 4.5
CAMERAS = {"truck_side": ((2.0, -21.0, 6.0), (3.5, -7.0, 2.0)),
           "bed": ((10.5, -15.5, 8.0), (3.0, -9.5, 1.6)),
           "overview": ((-13.0, -26.0, 19.0), (5.0, -5.0, 0.0))}
MOTIONS = MOTION_MODELS  # ("kinematic", "dynamic")
DYNAMICS = MOTIONS  # deprecated name



def loading_layout(truck: str = "cad_truck") -> dict:
    """The terrain, the parked truck and the cameras of the layout, as fields of the
    wheel-loader configuration (`genesis_wl.GenesisWLConfig`); the pile is its default one."""
    return {"terrain_origin": TERRAIN_ORIGIN, "terrain_size": TERRAIN_SIZE,
            "truck": truck_spec(truck), "truck_pose": TRUCK_POSE, "camera_fixed": dict(CAMERAS)}


def loading_params(model: str = "cad_wl", truck: str = "cad_truck", passes: int = 2,
                   pile_center: tuple[float, float] = PILE_CENTER,
                   pile_radius: float = PILE_RADIUS) -> LoadingParams:
    """Loading parameters of the demo layout in the machine's spawn frame (base link at the
    origin); `loading_setup` shifts them to the rear axle."""
    if model not in MODELS:
        raise ValueError(f"unknown wheel loader model {model!r} (choose from {sorted(MODELS)}, "
                         "or a wheel-loader machine package on $COARIA_MACHINE_PATH)")
    spec = truck_spec(truck)
    targets = tuple(float(x) for x in np.linspace(0.9, -0.9, passes)) if passes > 1 else (0.0,)
    return LoadingParams(
        dig_boom=MODELS[model].dig_boom,
        # travel from the start before crowding at the latest (as run_dig.py approach)
        dig_end_x=pile_center[0] - pile_radius + PENETRATION - MODELS[model].edge_x0,
        truck=spec, truck_pose=TRUCK_POSE, bed_x_targets=targets)


def loading_setup(model: str, params: LoadingParams, urdf: Path,
                  motion: str | None = None, *, dynamics: str | None = None
                  ) -> tuple[LoaderGeometry, LoadingParams]:
    """Loader geometry from the machine description and the parameters the policy runs with.
    `motion` "dynamic" (default) or "kinematic" (`dynamics=` is the old keyword)."""
    try:
        motion = motion_arg(motion, dynamics, "loading_setup")
    except ValueError as e:
        raise ValueError(f"motion must be one of {MOTIONS}: {e}") from None
    geom = LoaderGeometry.from_spec(MODELS[model], urdf, params.dump_boom, params.dump_rel)
    # the machine spawns with its base link (rear body origin) at the world origin; the policy
    # tracks the rear axle, which is offset along the body (e.g. a description whose base origin is the hitch)
    x0 = geom.base_to_rear_axle
    params = replace(params, start_pose=(x0, 0.0, 0.0), dig_end_x=params.dig_end_x + x0)
    if motion == "kinematic":  # no tyre slip: the odometry model as is (as the fleet's
        params = replace(params, yaw_rate_scale=1.0)  # kinematic loader)
    return geom, params


def make_loading_policy(period_ns: int, model: str = "cad_wl", truck: str = "cad_truck",
                        passes: int = 2, motion: str | None = None,
                        urdf_dir: Path | str = Path("outputs") / "urdf", *,
                        dynamics: str | None = None) -> TruckLoadingPolicy:
    """The truck-loading policy for the default layout (ROS nodes): machine description
    resolved locally (prior machine data, written to `urdf_dir`). The truck is static
    (`truck_ready` stays True). `motion` "dynamic" (default) or "kinematic"; `dynamics=` is
    the old keyword."""
    motion = motion_arg(motion, dynamics, "make_loading_policy")
    from coaria.private_models import check_private_model
    check_private_model(model, "the truck_loading policy")
    if model not in MODELS:
        raise ValueError(f"unknown wheel loader model {model!r} here (available: "
                         f"{sorted(MODELS)}; cad_wl needs assets/models)")
    if truck not in TRUCKS:
        raise ValueError(f"unknown truck {truck!r} (choose from {sorted(TRUCKS)})")
    if passes < 1:
        raise ValueError("passes must be >= 1")
    params = loading_params(model, truck, passes)
    geom, params = loading_setup(model, params, MODELS[model].urdf_path(Path(urdf_dir)),
                                 motion)
    return TruckLoadingPolicy(period_ns, geom, params)
