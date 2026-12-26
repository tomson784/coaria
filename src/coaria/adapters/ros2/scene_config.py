"""Configuration and command line of the scene bridge (`scene_bridge`), ROS-free.

`make_scene` builds what the bridge hosts, a `coaria.core.interfaces.SceneBackend`:
- "genesis": `coaria.backends.machine_scene.MachineScene`, headless and without pictures. Genesis
  is loaded for machines in the dynamic motion model and for rigid grains only.
- "mock": `coaria.backends.mock_scene.MockScene`, the same machine names without physics."""
from __future__ import annotations

import argparse
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from coaria.core.interfaces import SceneBackend
from coaria.core.naming import MOTION_MODELS
from coaria.machines.package import add_machine_file_option, apply_machine_files
from coaria.private_models import check_private_model
from coaria.sim_config import SCENE_BRIDGE, not_in_scene_bridge, parse_with_config

from .config import BridgeMode

SCENE_NS = "sim"  # namespace of what belongs to the whole scene: /sim/step, /sim/reset, ...
BACKENDS = ("genesis", "mock")


@dataclass(frozen=True)
class SceneBridgeConfig:
    mode: BridgeMode = BridgeMode.REALTIME
    real_time_factor: float = 1.0  # realtime pacing (simulated seconds per wall second)
    lockstep_queue: int = 1024  # bounded FIFO of topic commands of each machine
    status_period_s: float = 1.0  # bridge_status period, wall clock
    publish_clock: bool = True
    publish_joint_states: bool = True

    def __post_init__(self) -> None:
        if not self.real_time_factor > 0:
            raise ValueError("real_time_factor must be positive")
        if self.lockstep_queue < 1:
            raise ValueError("lockstep_queue must be >= 1")
        if not self.status_period_s > 0:
            raise ValueError("status_period_s must be positive")


def check_names(names) -> None:
    """ValueError for machine names that cannot be ROS namespaces beside `SCENE_NS`."""
    names = tuple(names)
    if not names:
        raise ValueError("the scene has no machine")
    for n in names:
        if n == SCENE_NS:
            raise ValueError(f"machine name {n!r} is the namespace of the scene; choose another")
        if "__" in n or n.endswith("_"):
            raise ValueError(f"machine name {n!r} cannot be a ROS namespace (no __ and no _ at "
                             "the end)")


def make_scene(backend: str, machines, piles=(), *, motion: str | None = None,
               **settings: Any) -> SceneBackend:
    """The hosted scene from the `machines` and `piles` of a configuration file (dicts).
    `settings`: fields of `MachineSceneConfig`; the mock ignores them."""
    if backend not in BACKENDS:
        raise ValueError(f"unknown backend {backend!r} (choose from {', '.join(BACKENDS)})")
    check_names(m["name"] for m in machines)
    for m in machines:
        check_private_model(m["model"], "the scene bridge")
    if backend == "mock":
        from coaria.backends.mock_scene import MockScene
        return MockScene(tuple((m["name"], m["model"]) for m in machines))
    from coaria.backends.machine_scene import (
        MachineScene,
        MachineSceneConfig,
        machine_entries,
        pile_entries,
    )
    return MachineScene(MachineSceneConfig(machines=machine_entries(machines, motion),
                                           piles=pile_entries(piles), **settings))


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """The command line. The machines, the piles and the terrain come from `--config`."""
    p = argparse.ArgumentParser(
        prog="python3 -m coaria.adapters.ros2.scene_bridge",
        description="COARIA SIM bridge (ROS 2) of a scene with several machines. Simulation only.")
    p.add_argument("--config", required=True, metavar="FILE",
                   help="configuration file with layout free (e.g. configs/sim/free_scene.toml); "
                        "typed arguments override it")
    p.add_argument("--mode", default=BridgeMode.REALTIME.value,
                   choices=[m.value for m in BridgeMode])
    p.add_argument("--backend", default="genesis", choices=list(BACKENDS),
                   help="genesis (default): the machine models; mock: the same names without "
                        "physics")
    p.add_argument("--motion", default=None, choices=list(MOTION_MODELS),
                   help="motion model of the machines that set none in the file (default dynamic; "
                        "kinematic for a machine package without a dynamic model)")
    p.add_argument("--material", default="crushed_stone", help="terrain material")
    p.add_argument("--grains", type=int, default=0,
                   help="number of rigid grains that all machines share (default 0)")
    p.add_argument("--cell", type=float, default=0.2, help="terrain grid cell [m]")
    add_machine_file_option(p)
    p.add_argument("--rtf", type=float, default=1.0, help="realtime pacing factor")
    p.add_argument("--no-clock", action="store_true", help="do not publish /clock")
    p.add_argument("--no-joint-states", action="store_true")
    p.add_argument("--status-period", type=float, default=1.0,
                   help="bridge_status period [s, wall clock]")
    p.set_defaults(machines=(), piles=(), terrain_origin=None, terrain_size=None)  # from the file
    a = parse_with_config(p, SCENE_BRIDGE, argv)
    apply_machine_files(p, a)
    a.skipped = not_in_scene_bridge(p._coaria_set[1])
    return a


def bridge_config(a: argparse.Namespace) -> SceneBridgeConfig:
    return SceneBridgeConfig(mode=BridgeMode(a.mode), real_time_factor=a.rtf,
                             status_period_s=a.status_period, publish_clock=not a.no_clock,
                             publish_joint_states=not a.no_joint_states)


def scene_from_args(a: argparse.Namespace) -> SceneBackend:
    area = {k: tuple(v) for k in ("terrain_origin", "terrain_size") if (v := getattr(a, k))}
    return make_scene(a.backend, a.machines, a.piles, motion=a.motion, material=a.material,
                      cell=a.cell, grain_pool=a.grains, contacts=False,
                      out_dir="outputs/scene_bridge", **area)


def describe(a: argparse.Namespace, scene: SceneBackend) -> list[str]:
    """What the bridge prints about its settings."""
    lines = [f"not used by the scene bridge: {', '.join(a.skipped)}"] if a.skipped else []
    if a.backend == "genesis":
        lines.append(f"material={a.material} cell={a.cell:g} grains={a.grains}")
    machines: Mapping[str, Any] = scene.machines
    return lines + [f"/{n}: {m.model}" + (f" ({m.motion})" if hasattr(m, "motion") else "")
                    + f" schema={m.schema.id}" for n, m in machines.items()]


__all__ = ["BACKENDS", "SCENE_NS", "SceneBridgeConfig", "bridge_config", "check_names", "describe",
           "make_scene", "parse_args", "scene_from_args"]
