"""Bridge configuration and SIM / real-machine domain separation (ROS-free).

The bridge only starts when ROS_DOMAIN_ID is set explicitly to an allowed SIM domain
(COARIA_SIM_DOMAIN_IDS, default "42") that is not a denied domain (COARIA_DENIED_DOMAIN_IDS,
default "0", the usual default of real robots), and discovery is restricted to localhost
(ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; set when unset). This is a configuration guard for
the simulation.
"""
from __future__ import annotations

import argparse
import functools
import inspect
import math
import os
import sys
import warnings
from collections.abc import Mapping, MutableMapping
from dataclasses import dataclass
from enum import Enum
from typing import Any

from coaria.adapters.ros2.backend import (
    LIDAR_FIELDS,
    LIDAR_OBJECTS,
    LIDAR_PATTERNS,
    MAX_LIDAR_HZ_3D,
    SITE_JOINT_MODELS,
    SITE_MOTIONS,
    TRUCK_SCENARIOS,
    bridge_render_mode,
    is_site_joint_model,
    old_motion_ignored,
    old_motion_note,
    resolve_motion,
    resolve_truck,
)
from coaria.cli_compat import old_spelling_used
from coaria.core.joint_response import NO_RESPONSE
from coaria.core.naming import (
    BRIDGE_RENDER_MODE_LEGACY,
    BRIDGE_RENDER_MODES,
    LEGACY_MOTION,
    check_ground_grip,
    check_pile_soil,
    check_relaxation,
    check_resistance,
    renamed_fields,
    render_fields,
    take_renamed,
    warn_renamed,
)
from coaria.machines.package import machine_actuators
from coaria.sim_config import DIG, SITE, TRUCK, SimFile, not_in_bridge

DEFAULT_SIM_DOMAIN_IDS = "42"
# Evaluation-only namespace: privileged topics (ground truth) live under it, outside
# every machine namespace. Algorithm-side nodes refuse to subscribe below it (safe_subscribe).
EVAL_PREFIX = "/coaria_eval"
EVAL_GT_ENV = "COARIA_EVAL_GT"  # must be "1" (with --publish-eval-gt) to publish ground truth
DEFAULT_DENIED_DOMAIN_IDS = "0"
LOCALHOST = "LOCALHOST"


class BridgeMode(str, Enum):
    REALTIME = "ros2_realtime"  # physics thread paced by wall clock, never waits on ROS
    LOCKSTEP = "ros2_lockstep"  # physics advances only on the step service


class DomainError(RuntimeError):
    """Raised when the ROS environment is not an explicit, local SIM domain."""


def parse_id_set(text: str) -> frozenset[int]:
    """Parse "42", "40-49", "42,43,50-52" into a set of domain ids (0..232)."""
    out: set[int] = set()
    for part in text.replace(" ", "").split(","):
        if not part:
            continue
        lo, sep, hi = part.partition("-")
        try:
            a = int(lo)
            b = int(hi) if sep else a
        except ValueError:
            raise ValueError(f"invalid domain id range {part!r}") from None
        if not 0 <= a <= b <= 232:
            raise ValueError(f"domain id range {part!r} outside 0..232")
        out.update(range(a, b + 1))
    return frozenset(out)


def check_sim_domain(env: MutableMapping[str, str] | None = None) -> int:
    """Return the SIM domain id or raise DomainError. Sets localhost discovery when unset.

    `env` defaults to os.environ (modified in place so that rclpy sees the discovery range).
    """
    env = os.environ if env is None else env
    raw = env.get("ROS_DOMAIN_ID")
    if raw is None or raw.strip() == "":
        raise DomainError("ROS_DOMAIN_ID is not set: set an explicit SIM domain "
                          f"(allowed: COARIA_SIM_DOMAIN_IDS, default {DEFAULT_SIM_DOMAIN_IDS})")
    try:
        domain = int(raw)
    except ValueError:
        raise DomainError(f"ROS_DOMAIN_ID={raw!r} is not an integer") from None
    allowed = parse_id_set(env.get("COARIA_SIM_DOMAIN_IDS", DEFAULT_SIM_DOMAIN_IDS))
    denied = parse_id_set(env.get("COARIA_DENIED_DOMAIN_IDS", DEFAULT_DENIED_DOMAIN_IDS))
    if domain in denied:
        raise DomainError(f"ROS_DOMAIN_ID={domain} is a denied (real-machine) domain")
    if domain not in allowed:
        raise DomainError(f"ROS_DOMAIN_ID={domain} is not an allowed SIM domain "
                          f"({sorted(allowed)})")
    rng = env.get("ROS_AUTOMATIC_DISCOVERY_RANGE")
    if rng is None or rng.strip() == "":
        env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = LOCALHOST
    elif rng.strip().upper() != LOCALHOST:
        raise DomainError(f"ROS_AUTOMATIC_DISCOVERY_RANGE={rng!r}: the SIM bridge requires "
                          f"{LOCALHOST}")
    if env.get("ROS_STATIC_PEERS", "").strip():
        raise DomainError("ROS_STATIC_PEERS is set: the SIM bridge allows no remote peers")
    return domain


SCENERY_FIELDS = ("pit", "river")
PLANTS = ("field", "cad")
TRUCK_LOADING_DEFAULT_MODEL = "cad_wl"  # --scenario truck_loading without --model (as the nodes)


@render_fields()  # renderer + render_quality, old presets photo / raytrace
@renamed_fields(rock_pool=("grain_pool", None),  # old name: read alias
                # machines as peers: site_motion (site machines only) -> motion (every
                # machine); site_dynamics was its S4 old name
                site_motion=("motion", LEGACY_MOTION),
                site_dynamics=("motion", LEGACY_MOTION))
@dataclass(frozen=True)
class BridgeConfig:
    machine: str = "wheel_loader"  # topic namespace: /<machine>/command, /feedback, ...
    mode: BridgeMode = BridgeMode.REALTIME
    backend: str = "mock"  # see coaria.adapters.ros2.backend.make_backend
    tick_ns: int = 10_000_000  # physics tick, 100 Hz
    # Genesis backend only (ignored by "mock"; validated by make_backend)
    model: str = "cad_wl"  # public model cad_wl (assets/models), or a site machine below
    material: str = "soil"
    scenario: str = "pile"  # "pile" (pile in front) | "flat" (pile moved away) | "truck_loading"
    # scenario "truck_loading" only: "cad_truck"; "" = cad_truck (refused with the other
    # scenarios)
    truck: str = ""
    device: str = "cpu"
    seed: int = 0
    # rigid grain pool of the Genesis backend: None = material default (60 grains for
    # materials with a GrainSpec), 0 = T0 height field only (the bridge numbers of older reports)
    grain_pool: int | None = None
    status_period_s: float = 1.0  # bridge_status (diagnostics) period, wall clock
    real_time_factor: float = 1.0  # realtime mode pacing (sim seconds per wall second)
    lockstep_queue: int = 1024  # bounded FIFO of topic commands in lockstep mode
    # lockstep: after answering a step, run the command-independent part of
    # the next tick (backend.prepare_next_tick, if the backend has one) while the client
    # prepares its next request; same results
    lockstep_prepare: bool = True
    publish_clock: bool = True
    publish_joint_states: bool = True  # true joint angles; forced off with a machine I/O profile
    # machine I/O: RAW command schema + sensor suite instead of the canonical schema
    machine_io_profile: str = ""  # profile id (configs/machine_io/profiles) or YAML path
    # "<id>/<version>"; default: the profile's suite. Without a profile: a site
    # machine's suite (suite.machine = the model) with joint_converter, e.g.
    # "cad_backhoe_basic/0.1"
    sensor_suite: str = ""
    publish_tf_static: bool = False  # sensor / body-fixed camera mounts on /tf_static
    publish_eval_gt: bool = False  # EVALUATION ground truth under EVAL_PREFIX (needs EVAL_GT_ENV)
    # joint-level commands: the Genesis backend in control mode "joint" behind a
    # converter (coaria.joint_io): "identity", "sample_wl_drive" or "package.module:Factory".
    # The command topic then carries the converter's schema. "" = machine-level (default)
    joint_converter: str = ""
    # motion model of the hosted machine (Genesis; backend.resolve_motion): None = the machine's
    # default ("dynamic"; "kinematic" for a machine package without a dynamic model) |
    # "kinematic" | "dynamic". The wheel loader takes "dynamic" only. Old names site_motion
    # (site machines only) and site_dynamics ("physical" = "dynamic")
    motion: str | None = None
    # digging resistance model (Genesis): "simple" | "wedge" (in the dynamic motion model for
    # cad_wl, cad_backhoe, cad_backhoe20 and cad_dozer only; its force is not published) |
    # "auto" ("wedge" where it acts on the machine, else "simple")
    resistance: str = "auto"
    # how slopes slump (Genesis): "axis" | "isotropic"
    relaxation: str = "isotropic"
    # soil of the piles before they are dug (Genesis): "loose" | "firm"; firm_soil: values of the
    # firm soil by name (coaria.terrain.heightfield.FirmSoil), None: those of the material
    pile_soil: str = "loose"
    firm_soil: object = None
    # friction of wheels and tracks (Genesis, dynamic): "fixed" | "soil" (coaria.terrain.grip)
    ground_grip: str = "fixed"
    # ground that can be dug (Genesis, excavators; with pit_entry also bulldozers): x, y, length,
    # width, depth (m); its soil
    dig_area: tuple[float, ...] | None = None
    ground_soil: str = "firm"
    # the machine goes down into it; dig_ramp: it starts as a pit with ramps, m of length per m of
    # depth; track_support: "surface" | "firm" (tracks press through loose soil)
    pit_entry: bool = False
    dig_ramp: float | None = None
    track_support: str = "surface"
    # response of the machine to its joint commands (Genesis; coaria.core.joint_response): None
    # (that of the machine package, else "none"), a model name or an ActuatorConfig. Not with the
    # lever commands of the wheel loader: their drive model has its own response
    actuators: object = None
    # cameras: opt-in; none by default (the no-sensor bridge is unchanged)
    cameras: tuple[str, ...] = ()  # e.g. ("ego",); Genesis: CAMERA_PRESETS; Mock: synthetic
    camera_res: tuple[int, int] = (640, 360)  # (width, height)
    camera_hz: int = 20  # must divide the physics rate
    # "auto" (default; old name "async"; accepted with a warning) picks per machine.
    # Genesis wheel loader: render worker process (realtime: skip a camera tick while busy;
    # lockstep: explicit wait, no frame lost). Site machines
    # (rendering stays on the physics thread): the site's "split" in realtime (vis / draw /
    # read back on 3 different ticks) and its "deferred" read-back in lockstep (same images and
    # stamps). "deferred" / "split" (site machines only) force one; "sync" = render / read in
    # the step (lockstep only)
    render_mode: str = "auto"
    # render settings. With Genesis cameras only the rasterizer with fast / balanced
    # (the camera look warps the image geometry: refused, see __post_init__)
    renderer: str = "rasterizer"
    render_quality: str = "fast"
    # depth images: opt-in subset of `cameras` that also publish
    # sensors/camera/<cam>/depth (32FC1, metres along the optical axis, +inf = no return) with
    # the header / frame_info / camera_info of the RGB image. Empty = nothing changes
    depth_cameras: tuple[str, ...] = ()
    # camera image transport (opt-in): "raw" (default, the
    # sensor_msgs/Image rgb8 image_raw as before) | "jpeg" | "png" (CompressedImage on
    # image_raw/compressed) | "zstd" (image_raw/zstd) | "h264" | "hevc" (FFMPEGPacket on
    # image_raw/ffmpeg); a non-raw transport replaces image_raw (camera_info, frame_info and
    # depth unchanged). Knobs: coaria.adapters.ros2.camera_encode.CameraTransport
    camera_transport: str = "raw"
    camera_quality: int | None = None  # None = the transport's default
    camera_bitrate_kbps: int = 0  # h264 / hevc: > 0 = bitrate target instead of CRF / CQ
    camera_encoder: str = "auto"  # h264 / hevc: auto | libx264 | h264_nvenc | libx265 | ...
    camera_preset: str = ""  # h264 / hevc: "" = ultrafast (software) / p1 (NVENC)
    camera_gop_s: float = 1.0  # h264 / hevc: seconds between keyframes
    # measurement only (off = ""): CSV of every published camera image (cam, epoch, sequence,
    # stamp_ns, t_capture, t_encoded, t_published; CLOCK_MONOTONIC seconds) written at stop
    camera_timing_log: str = ""
    # LiDAR: opt-in; none by default. Names of coaria.robots.lidar_mounts (e.g.
    # ("roof",)); Mock: synthetic flat-ground clouds. Points from the T0 height field only
    lidars: tuple[str, ...] = ()
    lidar_hz: int = 10  # must divide the physics rate
    lidar_pattern: str = "generic16"  # coaria.rendering.lidar_model preset
    # PointCloud2 fields (provisional until the real-machine integrator
    # agrees): "xyzi"
    # (default, point_step 16, unchanged) | "xyzirt" (+ ring uint16, time float32, step 22)
    lidar_fields: str = "xyzi"
    # bodies seen besides the terrain (opt-in, Genesis): "off" (default,
    # unchanged) | "scene" (rigid grains; + the truck and bed load in the wheel loader's
    # truck_loading) | "all" (+ the machine's own links; on cad_truck also its bed load). The
    # machine's links and the truck are seen as their visual triangle meshes (numba from the sim extra, else NumPy with one warning: slow scans)
    lidar_objects: str = "off"
    # measurement only (docs/ros2.md §16.7.2), opt-in: the backend's timers per tick in
    # bridge_status / tick_profile_stats() and, in realtime, the per-tick lateness profile
    # (coaria.adapters.ros2.tick_profile). Off: no extra keys and no profiling per tick
    tick_profile: bool = False
    # docs/machine_io.md §7.3, opt-in: a topic remap table id
    # (configs/machine_io/remaps/<id>.yaml, e.g. "wl_example_names") or YAML path; its rules
    # (--ros-args -r) rename some topics to a real stack's names. "" = no renaming
    topic_map: str = ""
    # opt-in (docs/ros2.md §19): open the Genesis interactive viewer window (Genesis backend,
    # no cameras; needs a display: DISPLAY / WSLg). The viewer draws on the physics thread
    # (as scripts/run_site.py --viewer), so the RTF may drop. Off = no window (default)
    viewer: bool = False
    # scene of the Genesis backend; None = the value of the simulator configuration
    scenery_field: str | None = None  # background field: "pit" | "river"
    scenery: bool = True
    plant: str | None = None  # wheel loaders only: "field" (the field's own) | "cad"
    cell: float | None = None  # m, terrain grid
    # site machines: True = `material` is used, False = the material of their scene (crushed
    # stone). The command line sets it with --config. The wheel loader always uses `material`
    apply_material: bool = False

    def __post_init__(self) -> None:
        if self.render_mode in BRIDGE_RENDER_MODE_LEGACY:  # async -> auto
            object.__setattr__(self, "render_mode",
                               bridge_render_mode(self.render_mode, "BridgeConfig: render_mode"))
        if not self.machine.replace("_", "").isalnum():
            raise ValueError(f"invalid machine name {self.machine!r}")
        if type(self.tick_ns) is not int or self.tick_ns <= 0:
            raise ValueError("tick_ns must be a positive integer")
        if not self.real_time_factor > 0:
            raise ValueError("real_time_factor must be positive")
        if self.lockstep_queue < 1:
            raise ValueError("lockstep_queue must be >= 1")
        if self.grain_pool is not None and (type(self.grain_pool) is not int or self.grain_pool < 0):
            raise ValueError("grain_pool must be None (material default) or an integer >= 0")
        if not self.status_period_s > 0:
            raise ValueError("status_period_s must be positive")
        if self.scenery_field not in (None, *SCENERY_FIELDS):
            raise ValueError(f"scenery_field must be one of {SCENERY_FIELDS}")
        if self.plant not in (None, *PLANTS):
            raise ValueError(f"plant must be one of {PLANTS}")
        if self.plant is not None and self.backend == "genesis" \
                and is_site_joint_model(self.model):
            raise ValueError(f"plant is not used for {self.model!r} (wheel loaders only)")
        if self.cell is not None and not (math.isfinite(self.cell) and self.cell > 0):
            raise ValueError("cell must be a positive number (m)")
        if self.joint_converter and self.backend != "genesis":
            raise ValueError("joint_converter needs the Genesis backend (control mode 'joint')")
        if self.motion is not None and self.motion not in SITE_MOTIONS:
            raise ValueError(f"motion must be one of {SITE_MOTIONS} (or None: the machine's "
                             "default)")
        if self.motion is not None and self.backend == "genesis":
            resolve_motion(self.model, self.motion)  # the wheel loader: "dynamic" only
        # every backend: the Mock computes no force, but takes what the Genesis backend takes
        check_resistance(self.resistance, self.motion or resolve_motion(self.model, None),
                         machine=self.model)
        check_relaxation(self.relaxation)
        check_pile_soil(self.pile_soil)
        check_ground_grip(self.ground_grip, motion="dynamic" if self.backend != "genesis" else
                          self.motion or resolve_motion(self.model, None))
        check_pile_soil(self.ground_soil, "ground_soil")
        pit = self.pit_entry or self.dig_ramp is not None or self.track_support != "surface"
        if self.dig_area is not None or pit:
            from coaria.terrain.dig_area import check_dig_area, check_pit_entry
            object.__setattr__(self, "dig_area", check_dig_area(self.dig_area))
            check_pit_entry(self.dig_area, self.pit_entry, self.dig_ramp, self.track_support,
                            self.ground_soil)
        if is_site_joint_model(self.model) and self.backend == "genesis" \
                and not self.joint_converter:
            raise ValueError(f"model {self.model!r} (site machine) needs joint_converter "
                             "(joint-level commands)")
        resolve_truck(self.scenario, self.truck)  # raises ValueError
        if self.scenario in TRUCK_SCENARIOS and is_site_joint_model(self.model):
            raise ValueError(f"scenario {self.scenario!r} hosts a wheel loader, not the site "
                             f"machine {self.model!r}")
        if self.joint_converter and self.machine_io_profile:
            raise ValueError("joint_converter and machine_io_profile are exclusive (a profile "
                             "maps to the machine-level schema)")
        if self.publish_eval_gt and not self.machine_io_profile:
            raise ValueError("publish_eval_gt needs machine_io_profile")
        # without a profile, a site machine's suite on its joint-level commands
        # (SensorSuiteBackend)
        if self.sensor_suite and not self.machine_io_profile \
                and not (self.joint_converter and is_site_joint_model(self.model)):
            raise ValueError("sensor_suite needs machine_io_profile, or joint_converter "
                             f"with a site machine ({', '.join(SITE_JOINT_MODELS)})")
        if self.publish_tf_static and not (self.machine_io_profile or self.sensor_suite
                                           or self.cameras or self.lidars):
            raise ValueError("publish_tf_static needs machine_io_profile, sensor_suite, cameras "
                             "or lidars (the mounts it publishes)")
        for what, names in (("cameras", self.cameras), ("lidars", self.lidars),
                            ("depth_cameras", self.depth_cameras)):
            if not isinstance(names, tuple) or len(set(names)) != len(names) \
                    or not all(isinstance(c, str) and c.replace("_", "").isalnum()
                               for c in names):
                raise ValueError(f"{what} must be a tuple of distinct names, got {names!r}")
        if len(self.camera_res) != 2 or min(self.camera_res) < 1:
            raise ValueError("camera_res must be (width, height) > 0")
        if self.cameras:
            hz = 1_000_000_000 // self.tick_ns
            if 1_000_000_000 % self.tick_ns or self.camera_hz < 1 or hz % self.camera_hz:
                raise ValueError(f"camera_hz {self.camera_hz} must divide the physics rate")
        if (self.camera_transport, self.camera_quality, self.camera_bitrate_kbps,
                self.camera_encoder, self.camera_preset, self.camera_gop_s) != (
                "raw", None, 0, "auto", "", 1.0):
            transport = self.camera_transport_options()  # raises ValueError
            if not self.cameras:
                raise ValueError("camera_transport options need cameras")
            transport.check_size(self.camera_res)
        if self.lidars:
            hz = 1_000_000_000 // self.tick_ns
            if 1_000_000_000 % self.tick_ns or self.lidar_hz < 1 or hz % self.lidar_hz:
                raise ValueError(f"lidar_hz {self.lidar_hz} must divide the physics rate")
            if self.lidar_hz > MAX_LIDAR_HZ_3D:
                raise ValueError(f"lidar_hz {self.lidar_hz} is above {MAX_LIDAR_HZ_3D} Hz, the "
                                 f"scan rate cap of the 3D LiDAR presets")
            if self.lidar_pattern not in LIDAR_PATTERNS:
                raise ValueError(f"unknown lidar_pattern {self.lidar_pattern!r} (choose from "
                                 f"{LIDAR_PATTERNS})")
            if self.lidar_fields not in LIDAR_FIELDS:
                raise ValueError(f"unknown lidar_fields {self.lidar_fields!r} (choose from "
                                 f"{LIDAR_FIELDS})")
            if self.lidar_objects not in LIDAR_OBJECTS:
                raise ValueError(f"unknown lidar_objects {self.lidar_objects!r} (choose from "
                                 f"{LIDAR_OBJECTS})")
        if self.cameras and self.backend == "genesis":
            # fail closed: CameraInfo is an undistorted pinhole, so refuse
            # a preset whose camera model warps the geometry before anything is built
            from coaria.rendering.quality import pinhole_refusal, render_quality
            reason = pinhole_refusal(render_quality(self.render_quality, self.renderer))
            if reason is not None:
                raise ValueError(f"cameras: CameraInfo would not describe the images: {reason}")
        if self.depth_cameras:
            missing = [c for c in self.depth_cameras if c not in self.cameras]
            if missing:
                raise ValueError(f"depth_cameras {missing} are not among the cameras "
                                 f"{self.cameras}")
            if self.backend == "genesis":
                from coaria.rendering.depth_image import depth_refusal
                from coaria.rendering.quality import render_quality
                reason = depth_refusal(render_quality(self.render_quality, self.renderer))
                if reason is not None:
                    raise ValueError(f"depth_cameras: {reason}")
        if self.topic_map:
            from .topic_map import load_topic_map
            tm = load_topic_map(self.topic_map)  # ValueError / FileNotFoundError
            if tm.namespace != f"/{self.machine}":
                raise ValueError(f"topic_map {tm.full_id} is for the namespace {tm.namespace}, "
                                 f"the bridge uses /{self.machine} (set machine accordingly)")
        if self.viewer and self.backend != "genesis":
            raise ValueError("viewer needs the Genesis backend (the Mock has no scene to show)")
        if self.viewer and self.cameras:
            raise ValueError("viewer is not supported together with cameras (the camera "
                             "render modes of the bridge render offscreen); drop one of them")
        if self.render_mode not in BRIDGE_RENDER_MODES:
            raise ValueError("render_mode must be 'auto', 'sync', 'deferred' or 'split'")
        if self.cameras and self.render_mode in ("split", "deferred") and not (
                self.backend == "genesis" and is_site_joint_model(self.model)):
            raise ValueError(f"render_mode {self.render_mode!r} is for the site machines on "
                             "Genesis "
                             f"({', '.join(SITE_JOINT_MODELS)})")
        if self.cameras and self.render_mode == "sync" and self.mode is BridgeMode.REALTIME:
            raise ValueError("render_mode 'sync' renders inside the physics step: refused in "
                             "ros2_realtime (physics must not wait for rendering); use auto")

    def camera_transport_options(self):
        """The camera encoding options (camera_encode.CameraTransport; ValueError if invalid)."""
        from .camera_encode import CameraTransport
        return CameraTransport(self.camera_transport, self.camera_quality,
                               self.camera_bitrate_kbps, self.camera_encoder,
                               self.camera_preset, self.camera_gop_s)

    @property
    def resolved_truck(self) -> str:
        """The truck of the scenario ("" without one)."""
        return resolve_truck(self.scenario, self.truck)

    def topic(self, leaf: str) -> str:
        return f"/{self.machine}/{leaf}"


def _old_motion_alias(old: str) -> property:
    """Read alias `old` of `motion`; "dynamic", the default, when no motion is
    given (the old field `site_motion` / `site_dynamics` was never None)."""
    def fget(self: BridgeConfig) -> str:
        warn_renamed(old, "motion", "BridgeConfig", stacklevel=2)
        return self.motion if self.motion is not None else "dynamic"
    return property(fget, doc="Deprecated alias of 'motion' (None reads as 'dynamic').")


# replaces the plain forwards of renamed_fields (BridgeConfig is frozen: read only)
BridgeConfig.site_motion = _old_motion_alias("site_motion")  # type: ignore[attr-defined]
BridgeConfig.site_dynamics = _old_motion_alias("site_dynamics")  # type: ignore[attr-defined]

_OLD_MOTION_KEYS = ("site_motion", "site_dynamics")


def _drop_old_motion_for_wheel_loader(kw: MutableMapping[str, object], where: str,
                                      stacklevel: int, model: object = None) -> None:
    """As before the rename, the old keys `site_motion` / `site_dynamics` apply to the site
    machines only: for the wheel loader (`old_motion_ignored`) the one old key given is dropped
    in place (DeprecationWarning + one UserWarning note; the machine's default "dynamic" is
    hosted). More than one spelling given: left to the both-given checks."""
    olds = [k for k in _OLD_MOTION_KEYS if k in kw]
    if len(olds) != 1 or "motion" in kw:
        return
    model = str(kw.get("model") or model or _DEFAULT_MODEL)
    if not old_motion_ignored(model, kw[olds[0]]):
        return
    del kw[olds[0]]
    warn_renamed(olds[0], "motion", where, stacklevel=stacklevel + 1)
    warnings.warn(f"{where}: {old_motion_note(olds[0], model)}", UserWarning,
                  stacklevel=stacklevel + 1)


_DEFAULT_MODEL = BridgeConfig.__dataclass_fields__["model"].default
_renamed_init = BridgeConfig.__init__
# position of `model` among the positional arguments after self
_MODEL_POS = list(inspect.signature(inspect.unwrap(_renamed_init)).parameters).index("model") - 1


@functools.wraps(_renamed_init)
def _bridge_config_init(self, *args, **kw):
    model = args[_MODEL_POS] if len(args) > _MODEL_POS else None
    _drop_old_motion_for_wheel_loader(kw, "BridgeConfig", stacklevel=2, model=model)
    _renamed_init(self, *args, **kw)


BridgeConfig.__init__ = _bridge_config_init  # type: ignore[method-assign]


def ignore_old_motion_flag(a: argparse.Namespace, file=None) -> None:
    """Front ends (bridge, shm host), after `check_renamed` and once `a.model` is final: as
    before the rename, `--site-motion` / `--site-dynamics` apply to the site machines only, so
    for the wheel loader the value is dropped (`a.motion` = None: the machine's default
    "dynamic") with one note line on stderr. `--motion kinematic` stays refused for the wheel
    loader (BridgeConfig)."""
    old = old_spelling_used(a, "motion")
    model = a.model or _DEFAULT_MODEL  # no --model: cad_wl (also for truck_loading)
    if old is not None and old_motion_ignored(model, a.motion):
        print(f"note: {old_motion_note(old, model, '--motion')}",
              file=sys.stderr if file is None else file)
        a.motion = None


def add_transport_options(c) -> None:
    """The options of `camera_encode.CameraTransport`, for the parsers of both bridges."""
    c.add_argument("--camera-transport", default="raw",
                   choices=["raw", "jpeg", "png", "zstd", "h264", "hevc"],
                   help="raw = sensor_msgs/Image rgb8 on image_raw "
                        "(default); jpeg / png = CompressedImage on image_raw/compressed; zstd "
                        "= image_raw/zstd; h264 / hevc = FFMPEGPacket on image_raw/ffmpeg "
                        "(standard image_transport names; replaces image_raw)")
    c.add_argument("--camera-quality", type=int, default=None,
                   help="jpeg quality 1-100 (default 75) | png level 0-9 (1) | zstd level "
                        "(1) | h264/hevc CRF or NVENC CQ (28 / 30, lower = better)")
    c.add_argument("--camera-bitrate-kbps", type=int, default=0,
                   help="h264/hevc: target bitrate instead of CRF/CQ (0 = CRF/CQ)")
    c.add_argument("--camera-encoder", default="auto",
                   help="h264/hevc: auto (NVENC if it opens, else libx264/libx265) or a name")
    c.add_argument("--camera-preset", default="",
                   help="h264/hevc: encoder preset (default ultrafast / NVENC p1)")
    c.add_argument("--camera-gop-s", type=float, default=1.0,
                   help="h264/hevc: seconds between keyframes (a lost packet breaks decoding "
                        "until the next one)")


def config_from_mapping(values: Mapping[str, object]) -> BridgeConfig:
    """Build a config from CLI-like string values (unknown keys rejected). The old key
    `rock_pool` is accepted for `grain_pool`, and `site_motion` and `site_dynamics` (old value
    "physical") for `motion` (deprecated, more than one given = ValueError; a None value counts
    as not given; as before, the old keys apply to the site machines only: ignored for the
    wheel loader with a note); `render_mode` "async" is the old name of "auto" (BridgeConfig
    maps it with a DeprecationWarning, S6)."""
    values = take_renamed(values, "grain_pool", "rock_pool", "bridge config")
    values = {k: v for k, v in values.items()
              if not (v is None and k in ("motion", "site_motion", "site_dynamics"))}
    if "site_motion" in values and "site_dynamics" in values:
        raise ValueError("bridge config: both 'site_motion' and 'site_dynamics' given (old "
                         "names of 'motion')")
    _drop_old_motion_for_wheel_loader(values, "bridge config", stacklevel=2)
    values = take_renamed(values, "motion", "site_motion", "bridge config", LEGACY_MOTION)
    values = take_renamed(values, "motion", "site_dynamics", "bridge config", LEGACY_MOTION)
    kw: dict[str, object] = {}
    for k, v in values.items():
        if v is None:
            continue
        if k == "mode":
            kw[k] = BridgeMode(str(v))
        elif k in ("cameras", "lidars", "depth_cameras"):
            kw[k] = (tuple(c for c in str(v).replace(" ", "").split(",") if c)
                     if isinstance(v, str) else tuple(v))  # type: ignore[arg-type]
        elif k == "camera_res":
            if isinstance(v, str):
                w, sep, h = v.lower().partition("x")
                if not sep:
                    raise ValueError(f"camera_res {v!r}: expected WIDTHxHEIGHT")
                kw[k] = (int(w), int(h))
            else:
                kw[k] = tuple(int(x) for x in v)  # type: ignore[union-attr]
        elif k == "grain_pool":
            kw[k] = None if v is None or v == "" else int(v)  # type: ignore[arg-type]
        elif k == "camera_quality":
            kw[k] = None if v == "" else int(v)  # type: ignore[arg-type]
        elif k in ("tick_ns", "lockstep_queue", "seed", "camera_hz", "lidar_hz",
                   "camera_bitrate_kbps"):
            kw[k] = int(v)  # type: ignore[arg-type]
        elif k == "dig_ramp":
            kw[k] = None if v is None or v == "" else float(v)  # type: ignore[arg-type]
        elif k in ("real_time_factor", "status_period_s", "camera_gop_s", "cell"):
            kw[k] = float(v)  # type: ignore[arg-type]
        elif k in ("publish_clock", "publish_joint_states", "publish_tf_static",
                   "publish_eval_gt", "lockstep_prepare", "tick_profile", "viewer",
                   "scenery", "apply_material", "pit_entry"):
            kw[k] = v if isinstance(v, bool) else str(v).lower() in ("1", "true", "yes")
        elif k in ("machine", "backend", "model", "material", "scenario", "device",
                   "machine_io_profile", "sensor_suite", "render_mode", "render_quality", "renderer",
                   "joint_converter", "motion", "lidar_pattern", "lidar_fields",
                   "lidar_objects", "truck", "topic_map", "camera_transport",
                   "camera_encoder", "camera_preset", "camera_timing_log",
                   "scenery_field", "plant", "resistance", "relaxation", "pile_soil",
                   "ground_soil", "ground_grip", "track_support"):
            kw[k] = str(v)
        elif k == "dig_area":
            kw[k] = None if v is None or v == "" else tuple(
                float(x) for x in (v.replace(",", " ").split() if isinstance(v, str)
                                   else v))  # type: ignore[union-attr]
        elif k in ("actuators", "firm_soil"):
            kw[k] = v
        else:
            raise ValueError(f"unknown bridge option {k!r}")
    if "model" not in kw and kw.get("scenario") == "truck_loading":
        kw["model"] = TRUCK_LOADING_DEFAULT_MODEL  # the planner/tracker default (cad_wl)
    return BridgeConfig(**kw)  # type: ignore[arg-type]


def dig_area_text(cfg: Any) -> str:
    """The ground that can be dug, of the configuration of a scene."""
    if getattr(cfg, "dig_area", None) is None:
        return ""
    out = f" dig_area={','.join(f'{v:g}' for v in cfg.dig_area)} ground_soil={cfg.ground_soil}"
    if cfg.pit_entry:
        ramp = "none" if cfg.dig_ramp is None else f"{cfg.dig_ramp:g}"
        out += f" pit_entry=on dig_ramp={ramp} track_support={cfg.track_support}"
    return out


def config_file_lines(sim: SimFile, given: Mapping[str, object], cfg: BridgeConfig,
                      inner: object) -> list[str]:
    """What the bridge prints for `--config`: the keys it skips, the settings of the built
    backend `inner`, and the omitted settings for which the run scripts have another default.
    `given`: dest -> value of what the file and the typed arguments set. ValueError for a camera
    that the scene of a site machine does not have."""
    lines = []
    skipped = not_in_bridge(sim)
    if skipped:
        lines.append(f"not used by the ROS bridge: {', '.join(skipped)}")
    cameras = (f"{','.join(cfg.cameras)} {cfg.camera_res[0]}x{cfg.camera_res[1]} "
               f"{cfg.camera_hz} Hz" if cfg.cameras else "none")
    if cfg.backend != "genesis":
        lines.append(f"the {cfg.backend} backend has no scene and uses only the namespace "
                     f"/{cfg.machine} and the cameras ({cameras}); --backend genesis uses the "
                     "whole file")
        return lines
    site = is_site_joint_model(cfg.model)
    c: Any = inner.sim.cfg if site else inner.cfg  # type: ignore[attr-defined]
    if site:
        names = [*c.camera_fixed, "chase", "closeup", "cab", "orbit", "ego"]
        for name in cfg.cameras:
            if name not in names:
                raise ValueError(f"unknown camera {name!r} (choose from {', '.join(names)})")
    plant = "" if site else f" plant={c.plant}"
    truck = f" truck={cfg.resolved_truck}" if cfg.resolved_truck else ""
    scenario = "" if site else f" scenario={cfg.scenario}"
    resistance = "" if c.resistance == "auto" else f" resistance={c.resistance}"
    resistance += "" if c.relaxation == "isotropic" else f" relaxation={c.relaxation}"
    resistance += "" if c.pile_soil == "loose" else f" pile_soil={c.pile_soil}"
    resistance += "" if c.ground_grip == "fixed" else f" ground_grip={c.ground_grip}"
    resistance += dig_area_text(c)
    response = machine_actuators(cfg.actuators, cfg.model) if cfg.joint_converter else None
    if response is not None and response.model != NO_RESPONSE:
        resistance += f" actuators={response.model}"
    lines.append(f"model={cfg.model} namespace=/{cfg.machine}{scenario}{truck} "
                 f"motion={c.motion}{resistance} material={c.material} field={c.scenery_field} "
                 f"scenery={'on' if c.scenery else 'off'}{plant} cell={c.cell:g} "
                 f"grains={c.grain_pool} device={c.device} cameras={cameras}")

    def differs(key: str, value: object, script: str, other: object) -> None:
        lines.append(f"{key} is not set: {value} in the ROS bridge, {other} in "
                     f"scripts/{script}")

    if site:
        from coaria.backends.parts.grain_pool import resolve_pool_size
        from coaria.terrain.heightfield import MATERIALS
        # no grains with ground that can be dug
        automatic = (0 if c.dig_area is not None else
                     resolve_pool_size(None, MATERIALS[c.material], False))
        if given.get("grains") is None and automatic != c.grain_pool:
            differs("method.grains", c.grain_pool, SITE, automatic)
        return lines
    loading = sim.layout == "truck_loading"
    script = TRUCK if loading else DIG
    if "plant" not in given:
        differs("world.plant", c.plant, script, "cad")
    if loading and "material" not in given:
        differs("world.material", c.material, script, "crushed_stone")
    return lines
