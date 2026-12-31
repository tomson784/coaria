"""Backends the SIM bridge can host (ROS-free).

The bridge needs a simulation backend that accepts machine-level commands:
`coaria.core.interfaces.CommandSimBackend` (also importable from here). `make_backend` builds
- "mock": `MockMachineBackend` (no physics engine, any tick; `cameras`: synthetic frames;
  `lidars`: synthetic clouds of the flat ground).
- "genesis": `GenesisWheelLoaderBackend` with `control_mode="machine"`,
  no viewer unless `show_viewer` (docs/ros2.md §19), physics on the CPU by default. No
  cameras unless `cameras` is given
  (render_mode "auto": rendered by the render worker process (GenesisWLConfig.render_mode
  "async"); "sync": in the step). Only public models are
  allowed (`GENESIS_MODELS`); the non-public local descriptions (`local_*`) are refused
  unless the local opt-in is in force (`coaria.private_models`).
  Genesis is imported lazily (only when the backend connects).
- scenario "truck_loading": the truck-loading demo layout of `coaria.policies.truck_loading_site`
  (as scripts/run_truck_loading.py: static truck `truck` at TRUCK_POSE, enlarged terrain, the
  fixed views CAMERAS); Genesis wheel loader only (not the site machines).
- LiDAR (opt-in `lidars`): forwarded to the Genesis wheel loader, the site machines
  and the Mock (`lidar_hz`, `lidar_pattern`; `lidar_wait` = lockstep: no LiDAR tick
  skipped, the scan runs inline on the physics thread; realtime: worker
  thread, a busy tick is skipped).
`OneMachineScene` shows such a backend to the bridge as a scene with one machine.
"""
from __future__ import annotations

import gc
import importlib.util
import warnings
from typing import Any

from coaria.core.contracts import Observation, Stamp
from coaria.core.interfaces import CommandSimBackend
from coaria.core.naming import (
    BRIDGE_RENDER_MODE_LEGACY,
    LEGACY_MOTION,
    MOTION_MODELS,
    check_ground_grip,
    check_pile_soil,
    check_relaxation,
    check_resistance,
    warn_renamed,
)
from coaria.private_models import check_private_model, is_private, private_models_allowed
from coaria.robots.registry import (
    DOZER,
    DUMP_TRUCK,
    EXCAVATOR,
    SITE_KINDS,
    WHEEL_LOADER,
    default_motion,
    list_machines,
    machine_kind,
)

BACKENDS = ("mock", "genesis")
# public wheel loader: from assets/models (cad_wl; coaria.robots.registry)
GENESIS_MODELS = list_machines(WHEEL_LOADER)
# local-only wheel loaders (local_*, local manifest of coaria.local_models): not public;
# hosted only with the local opt-in COARIA_ALLOW_PRIVATE_MODELS=1 (coaria.private_models)
# site machines: joint-level commands only (`--joint-converter`); cameras
# and LiDAR; = coaria.backends.site_joint.JOINT_SITE_MACHINES (coaria.robots.registry)
SITE_JOINT_MODELS = list_machines(SITE_KINDS)


def is_site_joint_model(model: str) -> bool:
    """A site machine with joint-level commands: `SITE_JOINT_MODELS` or a machine package on
    $COARIA_MACHINE_PATH (excavator / dozer / dump truck / custom)."""
    if model in SITE_JOINT_MODELS:
        return True
    from coaria.machines.package import find_kind
    return find_kind(model, SITE_KINDS) is not None


def is_wheel_loader_package(model: str) -> bool:
    """A wheel-loader machine package on $COARIA_MACHINE_PATH."""
    from coaria.machines.package import find_kind
    return find_kind(model, ("wheel_loader",)) is not None


def is_truck_package(model: str) -> bool:
    """A dump-truck machine package on $COARIA_MACHINE_PATH."""
    from coaria.machines.package import find_kind
    return find_kind(model, ("dump_truck",)) is not None


SITE_MOTIONS = ("kinematic", "dynamic")  # motion models of a hosted site machine
SITE_DYNAMICS = SITE_MOTIONS  # deprecated name (S4); old value "physical" is still accepted
# motion model the bridge hosts when none is given: the wheel loader (and wheel-loader
# packages) dynamic, the site machines kinematic (as the site demos)
WL_DEFAULT_MOTION = "dynamic"
SITE_DEFAULT_MOTION = "dynamic"
WL_KINEMATIC_REFUSED = ("the bridge hosts the wheel loader with motion 'dynamic' only (its "
                        "default): the kinematic wheel loader takes the 4-value Action only, "
                        "and the bridge sends machine- or joint-level commands")
GENESIS_TICK_NS = 10_000_000  # Genesis physics dt 10 ms (100 Hz): the verified rate
# pile in front of the machine (default) | pile moved away | pile + static truck (loading demo)
SCENARIOS = ("pile", "flat", "truck_loading")
TRUCK_SCENARIOS = ("truck_loading",)  # scenarios with a truck (`truck`)
BRIDGE_TRUCKS = list_machines(DUMP_TRUCK)  # = coaria.robots.dump_truck.TRUCKS (built in)
DEFAULT_TRUCK = "cad_truck"
DEVICES = ("cpu", "gpu")
FLAT_PILE_CENTER = (100.0, 0.0)  # outside the 24 m x 20 m terrain: flat ground
# LiDAR pattern presets (coaria.rendering.lidar_model); checked here without
# importing the model so that the ROS-free config can validate the name
LIDAR_PATTERNS = ("generic16", "generic32")
# scan rate cap of these presets (lidar_model.MAX_LIDAR_HZ_3D): checked when the config is parsed, not only when the backend is built
MAX_LIDAR_HZ_3D = 10
# LiDAR point fields (lidar_model.LIDAR_FIELDS): "xyzi" (default,
# point_step 16) | "xyzirt" (+ ring uint16, time float32: point_step 22; provisional)
LIDAR_FIELDS = ("xyzi", "xyzirt")
# bodies the LiDAR sees besides the terrain (lidar_objects.LIDAR_OBJECTS):
# "off" (default: terrain only) | "scene" (rigid grains; plus the truck + bed load in the
# wheel loader's truck_loading scenario) | "all" (+ own links; on cad_truck also its bed load)
# (the machine's links and the truck as their visual triangle meshes)
LIDAR_OBJECTS = ("off", "scene", "all")
# bridge render_mode -> SiteConfig.render_mode (no render worker on the site).
# "auto" (the default; was "async"; still accepted) depends on the mode: realtime (render_wait False) -> "split" (vis / draw /
# read-back on separate ticks: no overrun spike, images identical to deferred), lockstep and
# direct (render_wait True) -> "deferred". "deferred" / "split" force one of them.
SITE_RENDER_MODES = {"auto": ("deferred", "split"), "sync": "sync", "deferred": "deferred",
                     "split": "split"}
# bridge render_mode -> GenesisWLConfig.render_mode (the wheel loader keeps its own value set:
# "auto" = its render worker process "async"; "deferred" is its own deferred read-back)
WL_RENDER_MODES = {"auto": "async", "sync": "sync", "deferred": "deferred"}


def bridge_render_mode(render_mode: str, where: str = "render_mode") -> str:
    """The canonical bridge render mode: the old value "async" maps to "auto" with a
    DeprecationWarning; other values are returned as they are."""
    if render_mode in BRIDGE_RENDER_MODE_LEGACY:
        new = BRIDGE_RENDER_MODE_LEGACY[render_mode]
        warn_renamed(f"{where}={render_mode}", f"{where}={new}", "bridge", stacklevel=2)
        return new
    return render_mode


def freeze_gc_after_connect() -> bool:
    """Bridge processes (the `bridge` / `shm_host` command lines, opt-in `freeze_gc=True`), after
    the backend connect: collect once, then move every object alive now (scene, kernels, model
    data) to the permanent generation, so that the collections triggered by the per-step ROS
    objects no longer scan them. Measured before this change: one full collection of about
    100 ms inside 3000 lockstep steps of the Genesis wheel loader (an earlier generated wheel
    loader, since removed; direct: none). Objects created later
    are collected as usual. Process-wide: library users (tests, in-process bridges) do not
    freeze unless they ask, and the bridge that froze undoes it in stop()
    (`unfreeze_gc`). Returns whether it may undo it: only when nothing else in the process
    had frozen objects before (gc.unfreeze() releases every frozen object)."""
    first = gc.get_freeze_count() == 0
    gc.collect()
    gc.freeze()
    return first


def unfreeze_gc() -> None:
    """Undo `freeze_gc_after_connect` (when it returned True)."""
    gc.unfreeze()


def resolve_truck(scenario: str, truck: str = "") -> str:
    """The truck of `scenario` ("" = DEFAULT_TRUCK for a truck scenario, "" otherwise);
    ValueError for an unknown truck or a truck asked of a scenario without one."""
    if scenario not in TRUCK_SCENARIOS:
        if truck:
            raise ValueError(f"truck {truck!r} needs a truck scenario {TRUCK_SCENARIOS} "
                             f"(scenario {scenario!r})")
        return ""
    truck = truck or DEFAULT_TRUCK
    if truck not in BRIDGE_TRUCKS and not is_truck_package(truck):
        raise ValueError(f"unknown truck {truck!r} (choose from {BRIDGE_TRUCKS}, or a "
                         "dump-truck machine package on $COARIA_MACHINE_PATH)")
    return truck


def check_genesis_options(tick_ns: int, model: str, material: str, scenario: str,
                          device: str, truck: str = "") -> None:
    """Validate the Genesis options without importing Genesis (raises ValueError)."""
    check_private_model(model, "the bridge")
    if model not in GENESIS_MODELS and not is_private(model) \
            and not is_site_joint_model(model) and not is_wheel_loader_package(model):
        raise ValueError(f"unknown Genesis model {model!r} (choose from {GENESIS_MODELS}, or a "
                         f"site machine {SITE_JOINT_MODELS} or a machine package "
                         "($COARIA_MACHINE_PATH))")
    if tick_ns != GENESIS_TICK_NS:
        raise ValueError(f"the Genesis backend runs its physics at 100 Hz: tick_ns must be "
                         f"{GENESIS_TICK_NS} (got {tick_ns}); other rates are not verified")
    if scenario not in SCENARIOS:
        raise ValueError(f"unknown scenario {scenario!r} (choose from {SCENARIOS})")
    truck = resolve_truck(scenario, truck)
    if truck and is_site_joint_model(model):
        raise ValueError(f"scenario {scenario!r} hosts a wheel loader, not the site machine "
                         f"{model!r}")
    if truck == "cad_truck":
        from coaria.robots.cad_models import CAD_MODELS
        if not CAD_MODELS["cad_truck"].available():
            raise ValueError("truck 'cad_truck' needs assets/models/dump_truck_description, "
                             "which is not present here")
    if device not in DEVICES:
        raise ValueError(f"unknown device {device!r} (choose from {DEVICES})")
    from coaria.terrain.heightfield import MATERIALS
    if material not in MATERIALS:
        raise ValueError(f"unknown material {material!r} (choose from {sorted(MATERIALS)})")
    if model == "cad_wl":
        from coaria.robots.cad_models import CAD_MODELS
        if not CAD_MODELS["cad_wl"].available():
            raise ValueError("model 'cad_wl' needs assets/models/wheel_loader_description, "
                             "which is not present here (hidden in the ROS containers)")


def resolve_motion(model: str, motion: str | None, where: str = "motion") -> str:
    """The concrete motion model the bridge hosts `model` with. `motion` None = the machine's
    default (site machines `SITE_DEFAULT_MOTION`, "kinematic" for a package without a dynamic
    model; the wheel loader `WL_DEFAULT_MOTION`); the old
    value "physical" maps to "dynamic". The wheel loader takes "dynamic" only ("kinematic":
    ValueError `WL_KINEMATIC_REFUSED`); unknown values raise ValueError."""
    if motion is not None:
        motion = LEGACY_MOTION.get(motion, motion)
        if motion not in MOTION_MODELS:
            raise ValueError(f"{where} must be one of {MOTION_MODELS}, got {motion!r}")
    if is_site_joint_model(model):
        return default_motion(model) if motion is None else motion
    if motion == "kinematic":
        raise ValueError(f"{where}: {WL_KINEMATIC_REFUSED}")
    return WL_DEFAULT_MOTION


def old_motion_ignored(model: str, value: object) -> bool:
    """True when an old spelling of the motion option (`site_motion` / `site_dynamics`,
    `--site-motion` / `--site-dynamics`) with `value` is ignored for `model`: as before the
    rename, the old option applies to the site machines only, so for the wheel loader (cad_wl,
    wheel-loader machine packages) it is ignored and the wheel loader stays "dynamic". A value
    that is not a motion model is not ignored (refused as before). The new `motion` keeps the
    refusal of "kinematic" for the wheel loader (`resolve_motion`)."""
    known = isinstance(value, str) and (value in MOTION_MODELS or value in LEGACY_MOTION)
    return known and not is_site_joint_model(model)


def old_motion_note(old: str, model: str, new: str = "motion") -> str:
    """The one note line of an old motion spelling ignored for the wheel loader."""
    return (f"{old} is ignored for the wheel loader ({model}): it stays {WL_DEFAULT_MOTION} "
            f"({old} applies to the site machines only; use {new})")


class _OnlyMachine:
    """The machine of a `OneMachineScene` (`core.interfaces.MachinePort`)."""

    def __init__(self, name: str, backend) -> None:
        self.name, self.backend = name, backend
        self.model = getattr(getattr(backend, "cfg", None), "model", "")
        self.schema = backend.schema

    def send_command(self, cmd) -> None:
        self.backend.send_command(cmd)


class OneMachineScene:
    """A backend of one machine as a `core.interfaces.SceneBackend` with that machine."""

    def __init__(self, name: str, backend: CommandSimBackend) -> None:
        self.backend, self.tick_ns = backend, backend.tick_ns
        self.name, self.machines = name, {name: _OnlyMachine(name, backend)}

    def connect(self) -> None:
        self.backend.connect()

    def disconnect(self) -> None:
        try:
            self.backend.disconnect()
        except RuntimeError:  # disconnected already
            pass

    def stamp(self) -> Stamp:
        return self.backend.observe().stamp

    def reset(self, *, seed: int = 0) -> dict[str, Observation]:
        return {self.name: self.backend.reset(seed=seed)}

    def step(self, ticks: int = 1) -> dict[str, Observation]:
        return {self.name: self.backend.step(ticks)}

    def observe(self) -> dict[str, Observation]:
        return {self.name: self.backend.observe()}


def check_hosted_backend(backend: CommandSimBackend) -> None:
    """Apply the model / tick guards to a backend built outside `make_backend` (injected into
    the bridge). A backend with a `cfg.model` (the Genesis wheel loader) must be a public
    model at the verified 100 Hz tick; other backends (Mock) are not checked here."""
    model = getattr(getattr(backend, "cfg", None), "model", None)
    if model is None:
        return
    check_private_model(model, "the bridge")
    if model not in GENESIS_MODELS and not is_private(model) \
            and not is_wheel_loader_package(model):
        raise ValueError(f"unknown Genesis model {model!r} (choose from {GENESIS_MODELS}, or a "
                         "wheel-loader machine package)")
    if backend.tick_ns != GENESIS_TICK_NS:
        raise ValueError(f"the Genesis backend runs its physics at 100 Hz: tick_ns must be "
                         f"{GENESIS_TICK_NS} (got {backend.tick_ns})")


__all__ = ["BACKENDS", "BRIDGE_TRUCKS", "DEFAULT_TRUCK", "DEVICES", "GENESIS_MODELS",
           "GENESIS_TICK_NS", "LIDAR_FIELDS", "LIDAR_OBJECTS", "LIDAR_PATTERNS", "MAX_LIDAR_HZ_3D",
           "SCENARIOS", "SITE_DEFAULT_MOTION", "SITE_DYNAMICS", "SITE_JOINT_MODELS",
           "SITE_MOTIONS", "SITE_RENDER_MODES", "TRUCK_SCENARIOS", "WL_DEFAULT_MOTION",
           "WL_KINEMATIC_REFUSED", "WL_RENDER_MODES", "CommandSimBackend", "OneMachineScene",
           "bridge_render_mode", "check_genesis_options", "check_hosted_backend",
           "is_site_joint_model", "is_truck_package", "is_wheel_loader_package", "make_backend",
           "old_motion_ignored", "old_motion_note", "private_models_allowed", "resolve_motion", "resolve_truck"]


_UNSET = object()  # marks an old keyword that was not given


def make_backend(name: str, tick_ns: int, *, model: str = "cad_wl", material: str = "soil",
                 scenario: str = "pile", device: str = "cpu", seed: int = 0,
                 cameras: tuple[str, ...] = (), camera_res: tuple[int, int] = (640, 360),
                 camera_hz: int = 20, render_mode: str = "auto", render_wait: bool = True,
                 render_quality: str = "fast", renderer: str = "rasterizer",
                 depth_cameras: tuple[str, ...] = (),
                 grain_pool: int | None = None,
                 control_mode: str = "machine",
                 motion: str | None = None, resistance: str = "auto",
                 relaxation: str = "isotropic", pile_soil: str = "loose",
                 firm_soil: object = None, ground_grip: str = "fixed",
                 dig_area: tuple[float, ...] | None = None,
                 ground_soil: str = "firm", pit_entry: bool = False,
                 dig_ramp: float | None = None, track_support: str = "surface",
                 actuators: object = None,
                 lidars: tuple[str, ...] = (), lidar_hz: int = 10,
                 lidar_pattern: str = "generic16",
                 lidar_wait: bool = True, truck: str = "",
                 lidar_fields: str = "xyzi", lidar_objects: str = "off",
                 show_viewer: bool = False,
                 scenery_field: str | None = None, scenery: bool = True,
                 plant: str | None = None, cell: float | None = None,
                 apply_material: bool = False,
                 rock_pool: object = _UNSET,
                 site_motion: object = _UNSET,
                 site_dynamics: object = _UNSET) -> CommandSimBackend:
    """Build (do not connect) a backend. The Genesis options are ignored by "mock".
    `grain_pool` (Genesis): rigid grain pool size, None = material default, 0 = T0 only
    (`rock_pool`: its deprecated old name).
    `render_mode` (bridge value, `SITE_RENDER_MODES`): "auto" (default; old name "async",
    accepted with a DeprecationWarning) = the wheel loader's render worker process
    (GenesisWLConfig.render_mode "async"), "sync" = in the step, "deferred" = deferred read-back.
    `render_wait` (Genesis "auto"): True = wait for the previous frame at a camera tick
    (lockstep, no frame lost), False = skip the camera tick while the worker is busy (realtime).
    `control_mode` (Genesis): "machine" (machine-level schema, default) or "joint" (joint-level
    schema; the bridge puts a `coaria.joint_io` converter in front).
    `motion` (Genesis, every machine; `resolve_motion`): None (default) = "dynamic"
    ("kinematic" for a machine package without a dynamic model);
    "kinematic" / "dynamic" otherwise (old value "physical" accepted). The wheel loader takes
    "dynamic" only ("kinematic" raises ValueError). `site_motion` and `site_dynamics` are its
    deprecated old names (DeprecationWarning; more than one of them given: TypeError); as
    before, they apply to the site machines only: for the wheel loader their value is ignored
    (it stays "dynamic"; one UserWarning, `old_motion_ignored`).
    `resistance` (Genesis): digging resistance model, "simple", "wedge" (in the
    dynamic motion model for cad_wl, cad_backhoe, cad_backhoe20 and cad_dozer only,
    ValueError otherwise) or "auto" (default: "wedge" where it acts on the machine, else
    "simple"). `relaxation` (Genesis): how slopes slump, "isotropic" (default) or "axis".
    `pile_soil` (Genesis): soil of the piles before they are dug, "loose" (default) or "firm"
    (material "soil"); `firm_soil`: its values by name, None = those of the material.
    `ground_grip` (Genesis, dynamic): friction of wheels and tracks, "fixed" (default) or "soil".
    `dig_area` (Genesis, excavators; with `pit_entry` also bulldozers): x, y, length, width, depth
    (m) of the ground that can be dug, `ground_soil`: "firm" (default) or "loose". `pit_entry`: the
    machine goes down into it, with `dig_ramp` and `track_support` (coaria.terrain.dig_area).
    `actuators` (Genesis, `control_mode` "joint"): response of the machine to its commands
    (`coaria.core.joint_response`), None = that of the machine package, else "none".
    A site machine (`SITE_JOINT_MODELS`) is hosted as a
    `coaria.backends.site_joint.SiteJointBackend` (its site scenario: terrain, piles, material
    crushed stone; `scenario` does not apply, `material` only with `apply_material`
    or with firm soil): control
    mode "joint" only; cameras with `render_mode` "auto" -> the site's "deferred" with `render_wait` (lockstep, direct) and
    "split" without (realtime), "sync" -> "sync", "deferred" / "split" force that mode
    (`SITE_RENDER_MODES`; "split" only for the site machines; the bridge's
    `BridgeConfig` takes "deferred" for the site machines only).
    `lidars`: LiDAR mount names, `lidar_hz` (divides the physics rate),
    `lidar_pattern` (`LIDAR_PATTERNS`), `lidar_wait` (True = lockstep: the scan runs inline on
    the physics thread, no scan lost; False = realtime: skip a LiDAR tick while the worker is busy),
    `lidar_fields` (`LIDAR_FIELDS`; "xyzirt" adds ring and time),
    `lidar_objects` (`LIDAR_OBJECTS`, Genesis only: "scene" / "all" add
    the truck, rigid grains and (all) the machine's own links to what the LiDAR sees; the
    links and the truck as their visual meshes).
    `truck` (scenario "truck_loading" only): `BRIDGE_TRUCKS`, "" = DEFAULT_TRUCK.
    `depth_cameras`: cameras that also hand over a depth image (subset of
    `cameras`; Mock: synthetic).
    `scenery_field`, `scenery`, `plant` (wheel loader only) and `cell` (m) go to the simulator
    configuration; None = its own value.
    `show_viewer` (Genesis only, docs/ros2.md §19): open the Genesis interactive viewer window
    (needs a display). The viewer draws on the physics thread; Genesis' own real-time pacing
    of the viewer is turned off (viewer_realtime_factor None: the bridge paces the physics).
    Refused with cameras (their offscreen render modes exclude the viewer) and with the Mock."""
    if rock_pool is not _UNSET:
        if grain_pool is not None:
            raise TypeError("make_backend: both 'grain_pool' and 'rock_pool' given")
        warn_renamed("rock_pool", "grain_pool", "make_backend")
        grain_pool = rock_pool  # type: ignore[assignment]
    olds = [(k, v) for k, v in (("site_motion", site_motion), ("site_dynamics", site_dynamics))
            if v is not _UNSET]
    given = (["motion"] if motion is not None else []) + [k for k, _ in olds]
    if len(given) > 1:
        raise TypeError(f"make_backend: both {' and '.join(repr(k) for k in given)} given")
    if olds:
        warn_renamed(olds[0][0], "motion", "make_backend")
        if old_motion_ignored(model, olds[0][1]):  # the wheel loader: as before the rename
            warnings.warn(f"make_backend: {old_motion_note(olds[0][0], model)}", UserWarning,
                          stacklevel=2)
        else:
            motion = olds[0][1]  # type: ignore[assignment]
    render_mode = bridge_render_mode(render_mode, "make_backend: render_mode")
    if control_mode not in ("machine", "joint"):
        raise ValueError("control_mode must be 'machine' or 'joint'")
    if control_mode == "joint" and name != "genesis":
        raise ValueError("control_mode 'joint' needs the Genesis backend")
    if lidar_objects not in LIDAR_OBJECTS:
        raise ValueError(f"unknown lidar_objects {lidar_objects!r} (choose from "
                         f"{LIDAR_OBJECTS})")
    if show_viewer and name != "genesis":
        raise ValueError("show_viewer needs the Genesis backend (the Mock has no scene to show)")
    if show_viewer and cameras:
        raise ValueError("show_viewer is not supported together with cameras (the camera "
                         "render modes of the bridge render offscreen)")
    vkw = {"show_viewer": True, "viewer_realtime_factor": None} if show_viewer else {}
    check_relaxation(relaxation, "make_backend: relaxation")
    check_ground_grip(ground_grip, "make_backend: ground_grip")
    check_pile_soil(pile_soil, "make_backend: pile_soil")
    check_pile_soil(ground_soil, "make_backend: ground_soil")
    if name == "mock":
        # it computes no force, but takes what the Genesis backend takes
        check_resistance(resistance, LEGACY_MOTION.get(motion, motion) if motion
                         else resolve_motion(model, None), "make_backend: resistance", model)
        if lidars and lidar_objects != "off":
            raise ValueError("lidar_objects: the Mock's synthetic flat-ground cloud has no "
                             "bodies to see (Genesis backend only)")
        from coaria.backends.mock_machine import MockMachineBackend
        lkw = ({"lidars": tuple(lidars), "lidar_hz": lidar_hz, "lidar_pattern": lidar_pattern,
                "lidar_fields": lidar_fields} if lidars else {})
        dkw = {"depth_cameras": tuple(depth_cameras)} if depth_cameras else {}
        return MockMachineBackend(tick_ns=tick_ns, cameras=tuple(cameras), camera_hz=camera_hz,
                                  camera_res=tuple(camera_res), **dkw, **lkw)
    if name == "genesis":
        check_genesis_options(tick_ns, model, material, scenario, device, truck)
        motion = resolve_motion(model, motion, "make_backend: motion")
        check_resistance(resistance, motion, "make_backend: resistance", model)
        if dig_area is not None and machine_kind(model) != EXCAVATOR and not (
                pit_entry and machine_kind(model) == DOZER):
            raise ValueError("dig_area is only for excavators, and with pit_entry for bulldozers, "
                             f"not {model!r}")
        if dig_area is not None or pit_entry or dig_ramp is not None or track_support != "surface":
            from coaria.terrain.dig_area import check_dig_area, check_pit_entry
            check_pit_entry(check_dig_area(dig_area, ground_soil), pit_entry, dig_ramp,
                            track_support, ground_soil)
        check_ground_grip(ground_grip, "make_backend: ground_grip", motion)
        if ground_grip != "fixed":
            from coaria.terrain.grip import scene_grip
            from coaria.terrain.heightfield import MATERIALS
            scene_grip(MATERIALS[material], ground_grip)
        if importlib.util.find_spec("genesis") is None:
            raise RuntimeError("Genesis is not installed in this environment "
                               "(use the coaria:ros2-genesis image, docs/ros2.md §12)")
        lkw = ({"lidars": tuple(lidars), "lidar_hz": lidar_hz, "lidar_pattern": lidar_pattern,
                "lidar_wait": lidar_wait, "lidar_fields": lidar_fields} if lidars else {})
        if lidars and lidar_objects != "off":  # the keys only when asked for (opt-in)
            lkw["lidar_objects"] = lidar_objects
        scene: dict[str, Any] = {} if scenery else {"scenery": False}
        if resistance != "auto":
            scene["resistance"] = resistance
        if relaxation != "isotropic":
            scene["relaxation"] = relaxation
        if pile_soil != "loose":
            scene["pile_soil"] = pile_soil
        if firm_soil:
            scene["firm_soil"] = firm_soil
        if ground_grip != "fixed":
            scene["ground_grip"] = ground_grip
        if dig_area is not None:
            scene |= {"dig_area": dig_area, "ground_soil": ground_soil, "pit_entry": pit_entry,
                      "dig_ramp": dig_ramp, "track_support": track_support}
        if actuators is not None:
            scene["actuators"] = actuators
        scene |= {k: v for k, v in (("scenery_field", scenery_field), ("plant", plant),
                                    ("cell", cell)) if v is not None}
        if is_site_joint_model(model):
            if plant is not None:
                raise ValueError(f"plant is not used for {model!r} (wheel loaders only)")
            if apply_material or pile_soil == "firm" or ground_grip != "fixed" or (
                    dig_area is not None and ground_soil == "firm"):
                # crushed stone has no firm soil; the grip is that of the material asked for
                scene["material"] = material
            ckw = ({"cameras": tuple(cameras), "camera_res": tuple(camera_res),
                    "camera_hz": camera_hz, "render_quality": render_quality,
                    "renderer": renderer,
                    "render_mode": _site_render_mode(render_mode, render_wait)}
                   if cameras else {})
            if depth_cameras:
                ckw["depth_cameras"] = tuple(depth_cameras)
            return _site_backend(model, control_mode, motion, device, seed, grain_pool,
                                 {**ckw, **lkw, **vkw, **scene})
        if cameras and render_mode == "split":  # ("deferred" is GenesisWLConfig's own mode)
            raise ValueError("render_mode 'split' is for the site machines "
                             f"({', '.join(SITE_JOINT_MODELS)})")
        from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
        kw = scene | ({"pile_center": FLAT_PILE_CENTER} if scenario == "flat" else {})
        if scenario in TRUCK_SCENARIOS:
            from coaria.policies.truck_loading_site import loading_layout
            kw.update(loading_layout(resolve_truck(scenario, truck)))
        if cameras:
            kw.update(camera_res=tuple(camera_res), camera_hz=camera_hz,
                      render_mode=WL_RENDER_MODES.get(render_mode, render_mode),
                      render_wait=render_wait,
                      render_quality=render_quality, renderer=renderer)
        if depth_cameras:
            kw["depth_cameras"] = tuple(depth_cameras)
        cfg = GenesisWLConfig(model=model, material=material, device=device, seed=seed,
                              physics_hz=1_000_000_000 // tick_ns, control_mode=control_mode,
                              cameras=tuple(cameras), grain_pool=grain_pool,
                              **_known_fields(GenesisWLConfig, {**lkw, **vkw}), **kw)
        return GenesisWheelLoaderBackend(cfg)
    raise ValueError(f"unknown backend {name!r} (choose from {BACKENDS})")


def _site_render_mode(render_mode: str, render_wait: bool = True) -> str:
    """The SiteConfig.render_mode for the bridge's `render_mode` (`SITE_RENDER_MODES`): "auto"
    (old name "async", accepted) is "deferred" when frames are waited for (lockstep, direct) and
    "split" in realtime."""
    render_mode = BRIDGE_RENDER_MODE_LEGACY.get(render_mode, render_mode)
    try:
        m = SITE_RENDER_MODES[render_mode]
    except KeyError:
        raise ValueError(f"render_mode must be one of {tuple(SITE_RENDER_MODES)}, got "
                         f"{render_mode!r}") from None
    if isinstance(m, tuple):
        return m[0] if render_wait else m[1]
    return m


def _known_fields(cls, kw: dict) -> dict:
    """`kw` unchanged if every key is a dataclass field of `cls`; ValueError otherwise (a
    sensor option asked of a config class that does not have it, e.g. before its LiDAR)."""
    import dataclasses
    names = {f.name for f in dataclasses.fields(cls)}
    missing = [k for k in kw if k not in names]
    if missing:
        raise ValueError(f"{cls.__name__} has no {missing}: this backend does not support the "
                         "requested sensors (LiDAR)")
    return kw


def _site_backend(model: str, control_mode: str, motion: str, device: str, seed: int,
                  grain_pool: int | None, sensors: dict):
    """`sensors`: SiteConfig camera / LiDAR fields (cameras, camera_res, camera_hz,
    render_quality, renderer, render_mode, lidars, lidar_hz, lidar_pattern, lidar_wait, lidar_fields,
    lidar_objects; show_viewer, viewer_realtime_factor) and scene fields (material, cell,
    scenery, scenery_field, resistance, relaxation, pile_soil, firm_soil, ground_grip,
    dig_area, ground_soil, pit_entry, dig_ramp, track_support, actuators),
    only those
    asked for."""
    if control_mode != "joint":
        raise ValueError(f"site machine {model!r}: the bridge hosts it with joint-level "
                         "commands only (--joint-converter)")
    motion = LEGACY_MOTION.get(motion, motion)
    if motion not in SITE_MOTIONS:
        raise ValueError(f"motion must be one of {SITE_MOTIONS}, got {motion!r}")
    from coaria.backends.genesis_site import SiteConfig, SiteSimulator
    from coaria.backends.site_joint import SiteJointBackend
    from coaria.backends.site_scenarios import build_scenario
    # grain_pool None: the site's own default (none: the bridge numbers stay T0-only)
    cfg, _ = build_scenario(model, motion=motion, device=device, seed=seed,
                            grain_pool=0 if grain_pool is None else grain_pool,
                            out_dir="outputs/bridge_site", **_known_fields(SiteConfig, sensors))
    return SiteJointBackend(SiteSimulator(cfg))
