"""Configuration and command line of the scene bridge (`scene_bridge`), ROS-free.

`make_scene` builds what the bridge hosts, a `coaria.core.interfaces.SceneBackend`, with a joint
converter (`coaria.joint_io.ConvertingScene`) in front of the machines that have one:
- "genesis": `coaria.backends.machine_scene.MachineScene`, headless. Genesis is loaded for
  machines in the dynamic motion model, for rigid grains and for cameras only.
- "mock": `coaria.backends.mock_scene.MockScene`, the same machine names without physics and
  without sensors."""
from __future__ import annotations

import argparse
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from coaria.cli_compat import (
    add_actuators_option,
    add_dig_area_options,
    add_firm_soil_options,
    add_ground_grip_option,
    add_lidar_options,
    add_pit_entry_options,
    add_relaxation_option,
    add_render_options,
    add_resistance_option,
    camera_resolution,
    check_renamed,
    firm_soil_values,
)
from coaria.core.interfaces import SceneBackend
from coaria.core.joint_response import NO_RESPONSE
from coaria.core.naming import MOTION_MODELS
from coaria.core.sensors import SensorSetup
from coaria.machines.package import add_machine_file_option, apply_machine_files, machine_actuators
from coaria.private_models import check_private_model
from coaria.sim_config import (
    SCENE_BRIDGE,
    check_dig_area_options,
    file_errors,
    not_in_scene_bridge,
    parse_with_config,
)

from .config import BridgeMode, add_transport_options, dig_area_text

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
    publish_tf_static: bool = False  # mounts of the sensors, frames named <machine>/<frame>
    transport: Any = None  # camera_encode.CameraTransport of all cameras; None: raw images
    topic_maps: tuple[str, ...] = ()  # remap tables (topic_map.find_topic_map), one per machine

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
               converters: Mapping[str, str] | None = None, actuators: object = None,
               **settings: Any) -> SceneBackend:
    """The hosted scene from the `machines` and `piles` of a configuration file (dicts).
    `converters`: spec of a joint converter (`joint_io.load_converter`) by machine name, before
    the `joint_converter` of a machine in `machines`. `actuators`: response of every machine to
    its commands, instead of `actuators` of the machines. `settings`: fields of `MachineSceneConfig`;
    the mock ignores them."""
    if backend not in BACKENDS:
        raise ValueError(f"unknown backend {backend!r} (choose from {', '.join(BACKENDS)})")
    check_names(m["name"] for m in machines)
    for m in machines:
        check_private_model(m["model"], "the scene bridge")
    specs = {**{m["name"]: m["joint_converter"] for m in machines if m.get("joint_converter")},
             **(converters or {})}
    scene = _scene(backend, machines, piles, motion, actuators, settings)
    if not specs:
        return scene
    from coaria.joint_io import ConvertingScene
    return ConvertingScene(scene, specs)


def _scene(backend: str, machines, piles, motion: str | None, actuators: object,
           settings: dict) -> SceneBackend:
    if backend == "mock":
        from coaria.backends.mock_scene import MockScene
        return MockScene(tuple((m["name"], m["model"]) for m in machines))
    from coaria.backends.machine_scene import (
        MachineScene,
        MachineSceneConfig,
        machine_entries,
        pile_entries,
    )
    return MachineScene(MachineSceneConfig(machines=machine_entries(machines, motion,
                                                                    actuators),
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
    add_resistance_option(p)
    add_relaxation_option(p)
    add_firm_soil_options(p)
    add_ground_grip_option(p)
    add_dig_area_options(p)
    add_pit_entry_options(p)
    add_actuators_option(p)
    p.add_argument("--device", default="cpu", choices=["cpu", "gpu"],
                   help="what Genesis calculates on (default cpu)")
    p.add_argument("--seed", type=int, default=0, help="of the pictures (scenery, camera model)")
    add_machine_file_option(p)
    p.add_argument("--joint-converter", action="append", default=[], metavar="MACHINE=SPEC",
                   help="the machine takes the signal of a converter instead of joint commands: "
                        "'identity', 'sample_wl_drive', 'sample_skid_drive', "
                        "'package.module:Factory', 'file.py:Factory' or 'package'; once per "
                        "machine, before joint_converter of the file")
    add_lidar_options(p)
    p.add_argument("--cameras", default="",
                   help="comma list of cameras on the machines: ego_<machine>")
    p.add_argument("--camera-res", default="640x360", help="WIDTHxHEIGHT")
    p.add_argument("--camera-hz", type=int, default=20, help="must divide the physics rate")
    p.add_argument("--depth-cameras", default="",
                   help="comma list: those of --cameras that also publish depth (32FC1, metres "
                        "along the optical axis, +inf = no return)")
    add_transport_options(p)
    add_render_options(p, "--render-quality")
    p.add_argument("--field", default="pit", choices=["pit", "river"],
                   help="background field in the images")
    p.add_argument("--no-scenery", action="store_true", help="do not draw the scenery")
    p.add_argument("--publish-tf-static", action="store_true",
                   help="mounts of the cameras, LiDARs and suite sensors on /tf_static")
    p.add_argument("--topic-map", action="append", default=[], metavar="TABLE",
                   help="remap table id (configs/machine_io/remaps) or YAML path that renames "
                        "the topics of the machine named like its namespace; once per machine")
    p.add_argument("--viewer", action="store_true",
                   help="interactive Genesis viewer (needs a display; not with --cameras); it "
                        "draws on the physics thread, so the real-time factor may drop")
    p.add_argument("--rtf", type=float, default=1.0, help="realtime pacing factor")
    p.add_argument("--no-clock", action="store_true", help="do not publish /clock")
    p.add_argument("--no-joint-states", action="store_true")
    p.add_argument("--status-period", type=float, default=1.0,
                   help="bridge_status period [s, wall clock]")
    p.set_defaults(machines=(), piles=(), terrain_origin=None, terrain_size=None)  # from the file
    a = parse_with_config(p, SCENE_BRIDGE, argv)
    check_renamed(p, a)
    apply_machine_files(p, a)
    try:
        with file_errors(a):
            check_dig_area_options(a)
    except ValueError as e:
        p.error(str(e))
    a.camera_res = camera_resolution(p, a.camera_res)
    a.cameras = tuple(c for c in a.cameras.split(",") if c)
    own = {f"ego_{m['name']}" for m in a.machines}
    if unknown := sorted(set(a.cameras) - own):
        p.error(f"--cameras: {', '.join(unknown)}: choose from {', '.join(sorted(own))}")
    a.depth_cameras = tuple(c for c in a.depth_cameras.split(",") if c)
    if unknown := sorted(set(a.depth_cameras) - set(a.cameras)):
        p.error(f"--depth-cameras: {', '.join(unknown)}: not among --cameras")
    converters = {}
    for x in a.joint_converter:
        name, _, spec = x.partition("=")
        if not name or not spec or name in converters:
            p.error(f"--joint-converter {x!r}: use MACHINE=SPEC, once per machine")
        converters[name] = spec
    a.joint_converter = converters
    a.skipped = not_in_scene_bridge(p._coaria_set[1], bool(a.cameras) or a.viewer)
    return a


def bridge_config(a: argparse.Namespace) -> SceneBridgeConfig:
    """ValueError for settings that do not fit together."""
    if a.viewer and a.backend != "genesis":
        raise ValueError("--viewer needs the Genesis backend")
    if a.viewer and a.cameras:
        raise ValueError("--viewer is not supported together with cameras")
    transport = (a.camera_transport, a.camera_quality, a.camera_bitrate_kbps, a.camera_encoder,
                 a.camera_preset, a.camera_gop_s)
    encode = None
    if transport != ("raw", None, 0, "auto", "", 1.0):
        from .camera_encode import CameraTransport
        encode = CameraTransport(*transport)
        if not a.cameras:
            raise ValueError("the --camera-transport options need --cameras")
        encode.check_size(a.camera_res)
    return SceneBridgeConfig(mode=BridgeMode(a.mode), real_time_factor=a.rtf,
                             status_period_s=a.status_period, publish_clock=not a.no_clock,
                             publish_joint_states=not a.no_joint_states,
                             publish_tf_static=a.publish_tf_static, transport=encode,
                             topic_maps=tuple(a.topic_map))


def scene_from_args(a: argparse.Namespace) -> SceneBackend:
    realtime = BridgeMode(a.mode) is BridgeMode.REALTIME
    area = {k: tuple(v) for k in ("terrain_origin", "terrain_size") if (v := getattr(a, k))}
    return make_scene(a.backend, a.machines, a.piles, motion=a.motion, actuators=a.actuators,
                      converters=a.joint_converter, material=a.material,
                      cell=a.cell, resistance=a.resistance, relaxation=a.relaxation,
                      pile_soil=a.pile_soil, firm_soil=firm_soil_values(a), ground_grip=a.ground_grip,
                      dig_area=a.dig_area,
                      ground_soil=a.ground_soil or "firm", pit_entry=a.pit_entry,
                      dig_ramp=a.dig_ramp, track_support=a.track_support,
                      grain_pool=a.grains, contacts=False,
                      out_dir="outputs/scene_bridge", **area,
                      lidar_hz=a.lidar_hz, lidar_pattern=a.lidar_pattern,
                      lidar_fields=a.lidar_fields, lidar_objects=a.lidar_objects,
                      # the physics thread of the realtime mode waits for no scan and no image
                      lidar_wait=not realtime,
                      render_mode="deferred" if realtime and not a.viewer else "sync",
                      show_viewer=a.viewer, device=a.device, seed=a.seed,
                      cameras=a.cameras, depth_cameras=a.depth_cameras, camera_res=a.camera_res, camera_hz=a.camera_hz,
                      all_images=True, renderer=a.renderer, render_quality=a.render_quality,
                      scenery=not a.no_scenery, scenery_field=a.field)


def describe(a: argparse.Namespace, scene: SceneBackend) -> list[str]:
    """What the bridge prints about its settings."""
    lines = [f"not used by the scene bridge: {', '.join(a.skipped)}"] if a.skipped else []
    if a.backend == "genesis":
        lines.append(f"material={a.material} cell={a.cell:g} grains={a.grains}"
                     f" resistance={scene.cfg.resistance} relaxation={scene.cfg.relaxation}"
                     f" pile_soil={scene.cfg.pile_soil} ground_grip={scene.cfg.ground_grip}"
                     + dig_area_text(scene.cfg))
    elif a.cameras or any(m.get("lidars") or m.get("sensor_suite") for m in a.machines):
        lines.append("the mock has no sensors")
    machines: Mapping[str, Any] = scene.machines
    setups = sensor_setups(scene)
    models = {m["name"]: m["model"] for m in a.machines}
    given = {m["name"]: m.get("actuators") for m in a.machines}
    response = {}  # of the machines that do not follow their commands at once
    for n in models if a.backend == "genesis" else ():
        config = machine_actuators(given[n] if a.actuators is None else a.actuators, models[n])
        if config.model != NO_RESPONSE:
            response[n] = f" actuators={config.model}"
    return lines + [f"/{n}: {m.model}" + (f" ({m.motion})" if hasattr(m, "motion") else "")
                    + f" schema={m.schema.id}" + (" (converter)" if hasattr(m, "conversion") else "")
                    + response.get(n, "")
                    + _sensors(setups.get(n))
                    for n, m in machines.items()]


def sensor_setups(scene: SceneBackend) -> dict[str, SensorSetup]:
    """The machines of the scene that have sensors (`MachineScene.sensor_setups`)."""
    get = getattr(scene, "sensor_setups", None)
    return {n: s for n, s in get().items() if s} if callable(get) else {}


def _sensors(s: SensorSetup | None) -> str:
    if s is None:
        return ""
    return "".join([*(f" camera={c}" + "+depth" * (c in s.depth_cameras) for c in s.cameras), *(f" lidar={n}" for n in s.lidars),
                    f" suite={s.suite.full_id}" if s.suite else ""])


__all__ = ["BACKENDS", "SCENE_NS", "SceneBridgeConfig", "bridge_config", "check_names", "describe",
           "make_scene", "parse_args", "scene_from_args", "sensor_setups"]
