"""SIM bridge node: hosts a machine-level backend and exposes it over ROS 2.

Topics (namespace `/<machine>`, default `wheel_loader`):
- `command` (coaria_msgs/MachineCommand, subscribed)
- `feedback` (coaria_msgs/MachineFeedback, published; transient-local depth 1)
- `joint_states` (sensor_msgs/JointState: articulation, boom, bucket; site machines: their
  work joints by URDF name, position and velocity, from the backend's `joint_state(obs)`)
- `/clock` (rosgraph_msgs/Clock, simulation time of the current epoch)
- `step` (coaria_msgs/srv/Step, lockstep mode only)
- `bridge_status` (diagnostic_msgs/DiagnosticStatus, transient-local depth 1): ready / running /
  overruns (WARN) / failed (ERROR) / stopped (STALE), with tick and step-time statistics. No
  ground truth is published on any topic (the opt-in evaluation topic below aside).

Joint-level commands (`--joint-converter`, Genesis only): the backend runs in control
mode "joint" (one angular velocity per driven joint, wheels included) behind a converter
(`coaria.joint_io`): `command` carries the converter's schema (the developer's own signal;
"identity": the joint command itself, `<model>_joints/0.1`), `feedback` the joint and wheel
encoder values. Exclusive with a machine I/O profile.

Machine I/O profile (`--machine-io-profile`, docs/machine_io.md §7): the backend is
wrapped in `MachineIoBackend`; `command` / `feedback` use the profile's RAW schema (e.g. valve
duty and pedal percent), and the bridge publishes the sensor suite instead of the true joint angles:
- `sensors/<gnss|imu|joint|wheel_speed>/<name>` (NavSatFix / Imu / JointState /
  TwistWithCovarianceStamped; header.stamp = acquisition time, after the declared latency)
- `machine_io/info` (coaria_io_msgs/MachineIoInfo, transient local): ids, sha256, RAW ranges
- `machine_io/status` (DiagnosticStatus): RAW accepted / rejected / expired, sensor health
- `machine_io/sensor_sync` (coaria_io_msgs/SensorSync, lockstep only): per-sensor counts after
  the sensors of each step
- `/tf_static` (optional, `--publish-tf-static`): sensor mounts (and camera mounts, below)
- `joint_states` is NOT published. Sensor messages leave the physics thread through a bounded
  queue (oldest dropped and counted when full; realtime never waits on ROS).
- Site machines: `--sensor-suite <machine>_basic/0.1` with `--joint-converter`
  and no profile: the backend is wrapped in `SensorSuiteBackend` (commands unchanged) and the
  same `sensors/...`, `machine_io/info` (no profile fields; raw_* = the command schema),
  `machine_io/status`, `machine_io/sensor_sync` and /tf_static mounts are published;
  joint_states stays (the joint encoder values of the feedback).
- EVALUATION only: `/coaria_eval/<machine>/ground_truth/odom` (nav_msgs/Odometry, rear axle in
  the map frame) with BOTH `--publish-eval-gt` and the environment COARIA_EVAL_GT=1. Off by
  default; algorithm nodes never subscribe to it (safe_subscribe).

Cameras (`--cameras ego[,side]`, opt-in, none by default):
- `sensors/camera/<cam>/image_raw` (sensor_msgs/Image rgb8), `.../camera_info`
  (sensor_msgs/CameraInfo, pinhole K, no distortion; render qualities that distort the image,
  the quality "camera" with either renderer (old "photo" / "raytrace"), are refused at config
  time, never published with D = 0), `.../frame_info`
  (coaria_io_msgs/SensorFrameInfo: epoch, per-epoch sequence); same header: stamp = acquisition
  time (simulation clock of the rendered state), frame_id `camera_<cam>_optical`.
- realtime: best effort, keep last 1 (latest wins). The physics thread only moves the frame
  references into a per-camera latest-wins slot (`CameraOut`); conversion and publish run on the
  executor thread. The Genesis render worker skips a camera tick while busy (counted).
- lockstep: reliable, keep last 2 * frames of the largest step; no frame is lost: the render
  worker is waited for at camera ticks. Async rendering returns a frame one render late, so the
  frames published after a step are those that came back during it: the frame of a camera tick
  at the very end of a step goes out after the next step (at its next camera tick). At a reset
  and at stop the frame still being rendered is waited for and published in its own epoch,
  followed by another sync marker with the same stamp. After the frames the sync marker
  (`machine_io/sensor_sync` with a profile, else `sensors/sync`) lists the cumulative
  per-sensor counts of the epoch, cameras included. A step may span at most
  MAX_IO_STEP_TICKS ticks.
- `--publish-tf-static`: the static mount of each body-fixed camera (ego: rear_body ->
  `camera_ego_optical`, the extrinsic a real machine calibrates) on /tf_static, in one message
  with the sensor suite's mounts. World-fixed / tracking presets (side, chase, ...) have no
  transform: their frame_id cannot be resolved (their pose would be ground truth).
- Needs coaria_io_msgs (image coaria:ros2-mio). `--frontend cpp` refuses cameras (exit 2).
- Compression (`--camera-transport jpeg | png | zstd | h264 | hevc`;
  default raw = the above unchanged): one standard image_transport topic instead of
  image_raw (`image_raw/compressed` CompressedImage, `image_raw/zstd`, `image_raw/ffmpeg`
  ffmpeg_image_transport_msgs/FFMPEGPacket; `coaria.adapters.ros2.camera_encode`), encoded on
  a dedicated `camera-encode` thread in realtime (latest wins; the feedback never waits for an
  encode) and on the executor thread in lockstep (inline, before the sync marker); H.264 /
  HEVC: the first frame of every epoch is a keyframe. Needs
  coaria:ros2-camcomp for FFMPEGPacket.
- Depth (`--depth-cameras ego`, opt-in subset of --cameras): `sensors/camera/<cam>/depth`
  (sensor_msgs/Image 32FC1, metres along the optical axis, +inf = no return), published right
  after the camera's image_raw with the same header; camera_info / frame_info / sync count once
  per frame. The backend drains the depth frame right after its colour frame (`CameraOut` pairs
  them).
- `--render-mode auto` (default; old value `async` accepted with a warning): the
  wheel loader renders in its render worker process.
- Site machines: no render worker process. `render_mode` "auto"
  (default) is the site's "split" in realtime (vis at the camera tick, draw at the next tick,
  read-back at the tick before the next camera tick; 20 Hz: published 4 ticks after acquisition)
  and its "deferred" read-back in lockstep (read back at the next camera tick); the images and
  stamps of the two are identical. "deferred" / "split" force one of them; "sync" stays
  lockstep only.

LiDAR (`--lidars roof[,...]`, `--lidar-hz 10`, `--lidar-pattern generic16`, opt-in):
- `sensors/lidar/<name>` (sensor_msgs/PointCloud2, x y z intensity float32, unorganised, in the
  LiDAR frame `lidar_<name>`; header.stamp = acquisition time of the scan) and
  `sensors/lidar/<name>/frame_info` (coaria_io_msgs/SensorFrameInfo: epoch, per-epoch sequence).
  Points of the T0 terrain only (no machines, rocks, truck beds).
- Clouds come from the backend's `drain_lidar()` (a separate hand-over from the cameras,
  `LidarOut`) and follow the camera rules: realtime best effort keep last 1 (latest wins; a
  busy LiDAR worker skips the tick, counted by the backend), lockstep reliable with no cloud
  lost, counted in the sync marker (`lidar_<name>`; `sensors/sync` is published for LiDAR
  alone too), flushed at a reset / stop in its own epoch (`flush_lidar()`), stale-epoch clouds
  dropped and counted. `--publish-tf-static`: the LiDAR mounts (parent from the backend's
  `lidar_extrinsics()` -> `lidar_<name>`) in the same single message. `--frontend cpp` refuses
  LiDAR (exit 2).
- `--lidar-fields xyzirt` (opt-in; default xyzi = point_step 16 unchanged,
  provisional): the backend scans "xyzirt_f32" clouds and the PointCloud2 gets Velodyne-style
  ring (uint16, offset 16, channel index) and time (float32, offset 18, s from header.stamp by
  azimuth over 1 / lidar_hz; one pose per scan, no motion skew), point_step 22.
- `--lidar-objects scene|all` (opt-in, Genesis; default off = terrain only, unchanged):
  the scan also sees meshes / spheres snapshot at the LiDAR tick on the physics
  thread: "scene" the rigid grains and, in the wheel loader's truck_loading, the truck (its
  visual triangle meshes and the bed load), "all" also the machine's own links (their visual
  triangle meshes; the sensor sees its own machine, a part closer than
  rmin blocks the beam). The mesh kernel is numba (sim extra), else NumPy with one warning.

Reset (`reset`, coaria_msgs/srv/Reset, both modes, when the message package has it): the
backend is reset at a tick boundary (epoch + 1, simulation time 0); queued commands and camera
frames of the old epoch are dropped (counted). realtime: the physics thread performs it (the
service callback waits for it; once the physics thread has taken the request it waits until
done, without a deadline). lockstep: under the physics lock, after the topics of the last
step and the frame still being rendered are out; the step service and reset share one mutually
exclusive callback group, so no step is in flight. Lockstep topic commands are bound to the
current epoch: a command of another epoch is rejected on arrival and its sequence does not
count for `wait_sequence` (sequences restart in the new epoch). `/clock` goes back to 0.

Backends: "mock" or "genesis" (headless Genesis wheel loader in machine mode). The
backend is connected (Genesis: scene build and kernel compilation, can take minutes) before
rclpy is initialised, so nothing appears on ROS until the bridge is ready.

Failures: a backend error while applying a command (ValueError / RuntimeError) is a rejection.
Any other exception in the physics thread or in any ROS callback (step service, command,
feedback, status), and non-finite feedback values (diverged physics), mark the bridge as failed:
it is logged with the traceback, `bridge_status` turns ERROR at once, physics stops, further
commands and steps are refused (a step call in flight gets success=False), and `main` exits with
code 1. Callbacks never raise into the executor, so it keeps spinning to report the failure.

Modes:
- ros2_realtime: a physics thread advances the backend one tick per period of the wall clock.
  It never waits on ROS: commands arrive through a latest-wins slot (`LatestSlot`) and feedback
  leaves through another; a guard condition wakes the executor, which publishes. Overwritten
  commands are counted in the feedback (`commands_overwritten`).
- ros2_lockstep: no physics thread. Topic commands go to a bounded FIFO (refused when full, never
  dropped silently); the step service applies all queued commands in arrival order, then an
  optional command carried in the request, then steps. Single-threaded executor (default): the
  step callback is a coroutine; a `wait` for a topic command awaits a future (set by the command
  callback, or by a one-shot steady-clock timer on timeout) instead of blocking the thread, and
  the topics of a step are published by an executor task after the response. Multi-threaded
  executor (`--executor multi`): the previous behaviour, a blocking wait on a pool thread and the
  topics published before the response.

Topic map (`--topic-map wl_example_names`, opt-in; coaria.adapters.ros2.topic_map): ROS
remapping rules (`--ros-args -r`) on this node only rename the listed topics to the names of
a real stack (the shipped table is a generic example, e.g. /wl/gps/antenna1/navsat); contents and
tf frame names are unchanged.
Off by default (every name as above).

Configuration file (`--config configs/sim/x.toml`, coaria.sim_config): the same files as
scripts/simulate.py, with the order default < file < typed argument. The name of the machine is
the topic namespace, the layout truck_loading the scenario (the wheel loader receives the
commands). The layout fleet, `particles` and `--frontend cpp` are refused; the settings of the
built-in demo and `args` are skipped with one line. With a file the material also applies to the
site machines. The bridge prints the settings of the scene.

Simulation only. `check_sim_domain` must pass before rclpy is initialised (SIM domain, localhost
discovery).
"""
from __future__ import annotations

import argparse
import math
import os
import signal
import sys
import threading
import time
import traceback
from collections import deque
from typing import Self

import rclpy
from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
from coaria_msgs.srv import Step
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock as RosClock
from rclpy.clock import ClockType
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from coaria.cli_compat import (
    add_relaxation_option,
    add_renamed_option,
    add_render_options,
    add_resistance_option,
    check_renamed,
)
from coaria.core.naming import (
    BRIDGE_RENDER_MODE_LEGACY,
    BRIDGE_RENDER_MODES,
    LEGACY_MOTION,
    MOTION_MODELS,
)
from coaria.sim_config import BRIDGE, is_setting_error, parse_with_config

try:  # coaria_msgs built before srv/Reset.srv (images other than coaria:ros2-mio): no service
    from coaria_msgs.srv import Reset
except ImportError:  # pragma: no cover - depends on the image
    Reset = None

from coaria.core.contracts import Observation, SensorFrame
from coaria.core.machine import MachineCommand

from .backend import (
    CommandSimBackend,
    check_hosted_backend,
    freeze_gc_after_connect,
    make_backend,
    unfreeze_gc,
)
from .buffers import CLOSED, CommandFifo, LatestSlot, StaleEpochError
from .camera_out import CameraOut, LidarOut
from .config import (
    EVAL_GT_ENV,
    EVAL_PREFIX,
    PLANTS,
    SCENERY_FIELDS,
    BridgeConfig,
    BridgeMode,
    DomainError,
    check_sim_domain,
    config_file_lines,
    config_from_mapping,
    ignore_old_motion_flag,
)
from .mapping import feedback_to_msg, msg_to_command, ns_to_time
from .tick_profile import TickProfile, backend_timing, split_render, summarize

FEEDBACK_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                          reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
REALTIME_COMMAND_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                                  reliability=ReliabilityPolicy.RELIABLE)
LOCKSTEP_COMMAND_QOS = QoSProfile(history=HistoryPolicy.KEEP_ALL,
                                  reliability=ReliabilityPolicy.RELIABLE)
CLOCK_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                       reliability=ReliabilityPolicy.BEST_EFFORT)
STATUS_QOS = FEEDBACK_QOS  # latest status for late joiners
JOINTS = ("articulation", "boom", "bucket")
# machine I/O lockstep: a step may span at most this many ticks (1 s at 100 Hz) so that every
# sensor message of the step fits the queue and the topic depth below
MAX_IO_STEP_TICKS = 100
# machine I/O sensors: reliable, depth = twice the messages of a 100 Hz sensor in the largest
# lockstep step
SENSOR_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2 * MAX_IO_STEP_TICKS,
                        reliability=ReliabilityPolicy.RELIABLE)
INFO_QOS = FEEDBACK_QOS  # latched: late joiners get the contract description
# lockstep sensor sync markers: latched, so a client joining late gets the current counts as
# its baseline (it compares per-step differences, not totals since the epoch start)
SYNC_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
SENSOR_QUEUE_MIN = 2000  # frames between the physics thread and the executor (at least)
EVAL_GT_QUEUE_MAX = 100  # evaluation truth samples waiting for the executor
# cameras. realtime: latest wins (best effort, depth 1, volatile)
CAMERA_RT_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                           reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.VOLATILE)
RESET_WAIT_S = 120.0  # realtime: longest wait of the reset service for the physics thread
STOP_PHYSICS_WAIT_S = 120.0  # stop(): longest extra wait for a physics thread inside a reset
LATENCY_SAMPLES = 100_000  # capture -> publish latencies kept for the statistics


def camera_frames_per_step(tick_ns: int, camera_hz: int) -> int:
    """Frames of one camera in the largest lockstep step (MAX_IO_STEP_TICKS ticks)."""
    every = (1_000_000_000 // tick_ns) // camera_hz
    return math.ceil(MAX_IO_STEP_TICKS / every)


def camera_lockstep_qos(tick_ns: int, camera_hz: int) -> QoSProfile:
    """lockstep: reliable, depth = twice the frames of one camera in the largest step."""
    return QoSProfile(history=HistoryPolicy.KEEP_LAST,
                      depth=2 * camera_frames_per_step(tick_ns, camera_hz),
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)


class SimBridge:
    """Owns its own rclpy Context, node, executor thread and (realtime) physics thread."""

    def __init__(self, config: BridgeConfig | None = None,
                 backend: CommandSimBackend | None = None, *, env=None,
                 install_signal_handlers: bool = False, freeze_gc: bool = False) -> None:
        """`freeze_gc`: after the backend connect, freeze the process's garbage collector
        (`freeze_gc_after_connect`; process-wide, undone in stop()). The command line sets
        it; library users (tests, in-process bridges) leave it off."""
        self.config = config or BridgeConfig()
        self._freeze_gc = freeze_gc
        self._gc_frozen = False
        self.domain_id = check_sim_domain(env)  # raises DomainError before touching ROS
        cfg = self.config
        self.io_profile = self.io_suite = None
        if cfg.machine_io_profile:
            envm = os.environ if env is None else env
            if cfg.publish_eval_gt and envm.get(EVAL_GT_ENV) != "1":
                raise ValueError(f"publish_eval_gt needs the environment {EVAL_GT_ENV}=1 as "
                                 "well (evaluation ground truth is opt-in twice)")
            from coaria.machine_io import load_bound
            self.io_profile, self.io_suite = load_bound(cfg.machine_io_profile,
                                                        cfg.sensor_suite or None)
        elif cfg.sensor_suite:  # site machine suite on joint-level commands
            from coaria.machine_io import find_suite, load_suite
            self.io_suite = load_suite(find_suite(cfg.sensor_suite))
        # docs/machine_io.md §7.3, opt-in: remap rules for this node only; a target
        # that collides with an unmapped topic is refused before the backend is built
        self.topic_map = None
        self.topic_map_active = self.topic_map_inactive = ()
        if cfg.topic_map:
            from .topic_map import load_topic_map, published_topics
            self.topic_map = load_topic_map(cfg.topic_map)
            self.topic_map_active, self.topic_map_inactive = self.topic_map.check_against(
                published_topics(cfg, self.io_suite))
        lockstep = cfg.mode is BridgeMode.LOCKSTEP
        self.inner = backend or make_backend(
            cfg.backend, cfg.tick_ns, model=cfg.model, material=cfg.material,
            scenario=cfg.scenario, device=cfg.device, seed=cfg.seed, cameras=cfg.cameras,
            camera_res=cfg.camera_res, camera_hz=cfg.camera_hz, render_mode=cfg.render_mode,
            render_wait=lockstep, render_quality=cfg.render_quality, renderer=cfg.renderer,
            grain_pool=cfg.grain_pool,
            depth_cameras=cfg.depth_cameras,
            control_mode="joint" if cfg.joint_converter else "machine",
            motion=cfg.motion, resistance=cfg.resistance, relaxation=cfg.relaxation,
            lidars=cfg.lidars, lidar_hz=cfg.lidar_hz,
            lidar_pattern=cfg.lidar_pattern, lidar_wait=lockstep, truck=cfg.truck,
            lidar_fields=cfg.lidar_fields, lidar_objects=cfg.lidar_objects,
            show_viewer=cfg.viewer, scenery_field=cfg.scenery_field, scenery=cfg.scenery,
            plant=cfg.plant, cell=cfg.cell, apply_material=cfg.apply_material)
        check_hosted_backend(self.inner)  # an injected Genesis backend: public model, 100 Hz
        if self.inner.tick_ns != cfg.tick_ns:
            raise ValueError(f"backend tick_ns {self.inner.tick_ns} != bridge tick_ns "
                             f"{cfg.tick_ns}")
        if self.io_profile is not None:
            from coaria.machine_io import MachineIoBackend
            # already bound by load_bound above (which accepts the sensor_suite override;
            # binding again here would refuse every suite but the profile's own)
            self.backend = MachineIoBackend(self.inner, self.io_profile, self.io_suite,
                                            check_binding=False)
        elif cfg.joint_converter:
            # the topic carries the converter's schema; the converter turns it into
            # joint-level commands (wheels included) for the Genesis backend in mode "joint"
            from coaria.joint_io import ConvertingBackend, load_converter, wheel_loader_info
            if getattr(self.inner, "control_mode", None) != "joint":
                raise ValueError("joint_converter: the backend is not in control mode 'joint'")
            info = (self.inner.machine_info() if callable(getattr(self.inner, "machine_info",
                                                                   None))
                    else wheel_loader_info(self.inner))  # site machines: SiteJointBackend
            hosted = self.inner
            if self.io_suite is not None:  # the suite's sensors, commands unchanged
                from coaria.machine_io import SensorSuiteBackend
                hosted = SensorSuiteBackend(self.inner, self.io_suite)
            self.backend = ConvertingBackend(hosted, load_converter(cfg.joint_converter, info))
        else:
            self.backend = self.inner
        self.schema = self.backend.schema
        # cameras: every frame from backend.drain_frames() through CameraOut
        self._camout: CameraOut | None = None
        self.camera_info: dict[str, dict] = {}
        self._drain_max = 0
        if cfg.cameras:
            if not callable(getattr(self.backend, "drain_frames", None)):
                raise ValueError("cameras: the backend has no drain_frames()")
            self.camera_info = self.backend.camera_intrinsics()
            if set(self.camera_info) != set(cfg.cameras):
                raise ValueError(f"cameras {cfg.cameras}: the backend provides "
                                 f"{tuple(self.camera_info)}")
            per_cam = camera_frames_per_step(cfg.tick_ns, cfg.camera_hz) + 2  # + reset, rounding
            per_step = len(cfg.cameras) * per_cam
            # the drain also holds the depth frames (one after each colour frame of
            # a depth camera); CameraOut pairs them, so its FIFO counts colour frames only
            n_drain = len(cfg.cameras) + len(cfg.depth_cameras)
            self._drain_max = 2 * n_drain * per_cam if lockstep else 4 * n_drain
            self._camout = CameraOut(cfg.cameras, lockstep=lockstep, fifo_max=2 * per_step,
                                     depth=cfg.depth_cameras)
        # LiDAR: every cloud from backend.drain_lidar() through LidarOut
        self._lidout: LidarOut | None = None
        self._lidar_drain_max = 0
        if cfg.lidars:
            missing = [fn for fn in ("enable_lidar_drain", "drain_lidar", "flush_lidar",
                                     "lidar_extrinsics")
                       if not callable(getattr(self.backend, fn, None))]
            if missing:
                raise ValueError(f"lidars: the backend has no {', '.join(missing)}")
            got = set(self.backend.lidar_extrinsics())
            if got != set(cfg.lidars):
                raise ValueError(f"lidars {cfg.lidars}: the backend provides {tuple(got)}")
            per_step = len(cfg.lidars) * (camera_frames_per_step(cfg.tick_ns, cfg.lidar_hz)
                                          + 2)  # + the scan flushed at a reset, + rounding
            self._lidar_drain_max = 2 * per_step if lockstep else 4 * len(cfg.lidars)
            self._lidout = LidarOut(cfg.lidars, lockstep=lockstep, fifo_max=2 * per_step)
        self.lidar_tail_published = 0  # lockstep: clouds flushed at a reset / stop
        self._lid_stats = {"published": 0, "stale_dropped": 0, "convert_s": 0.0,
                           "publish_s": 0.0}
        self._lid: _LidarPublishers | None = None
        self._sync_pub = None  # lockstep sensors/sync (cameras / LiDAR without a profile)
        self._js_fn = None  # site machines: the backend's joint_state(obs)
        self._epoch_now: int | None = None  # epoch of the latest backend observation
        self._last_obs: Observation | None = None  # latest stepped / reset observation
        self.camera_tail_published = 0  # lockstep: frames flushed at a reset / stop
        self._latency_ms: deque[float] = deque(maxlen=LATENCY_SAMPLES)
        self._cam_stats = {"published": 0, "stale_dropped": 0, "convert_s": 0.0,
                           "publish_s": 0.0, "depth_published": 0, "depth_convert_s": 0.0,
                           "depth_publish_s": 0.0, "encoded": 0, "encode_s": 0.0,
                           "encode_ms": deque(maxlen=LATENCY_SAMPLES), "encoded_bytes": 0,
                           "keyframes": 0, "packet_mismatch": 0}
        # measurement only (camera_timing_log): per image (cam, epoch, sequence, stamp_ns,
        # t_capture, t_encoded, t_published), perf_counter = CLOCK_MONOTONIC, written at stop;
        # at most CAMERA_TIMING_MAX rows (short benchmark runs)
        self._cam_timing: list | None = [] if cfg.camera_timing_log else None
        self._cam: _CameraPublishers | None = None
        # reset service
        self.resets = 0
        self.commands_flushed = 0
        self._reset_lock = threading.Lock()
        self._reset_req: tuple[int, threading.Event, dict] | None = None
        # machine I/O: sensor frames from the physics thread (bounded; oldest dropped, counted)
        self._frames: deque[SensorFrame] = deque()
        self._frames_lock = threading.Lock()
        self.frames_overflow = 0
        # queue size from the suite: four times the frames of the largest lockstep step
        per_tick = (sum(sp.rate_hz for sp in self.io_suite.sensors if sp.supported) / 100.0
                    if self.io_suite is not None else 0.0)
        self.sensor_queue_max = max(SENSOR_QUEUE_MIN,
                                    math.ceil(4 * per_tick * MAX_IO_STEP_TICKS))
        self._sensor_counts: dict[str, int] = {}
        self._sensor_epoch: int | None = None
        # evaluation truth: small FIFO (each sample carries its own stamp)
        self._gt_queue: deque[object] = deque(maxlen=EVAL_GT_QUEUE_MAX)
        self._io: _IoPublishers | None = None
        self._install_signals = install_signal_handlers
        self._stats_lock = threading.Lock()
        self.received = 0
        self.rejected = 0
        self.last_reject_reason = ""
        self.ticks = 0
        self.overruns = 0  # realtime: ticks that started after their deadline
        self.resyncs = 0  # realtime: deadline reset after falling far behind
        self.failed: str | None = None  # first fatal error (bridge stops stepping)
        self.connect_s = 0.0  # backend connect time (Genesis: build + compile)
        self.step_s_max = 0.0  # backend.step wall time per tick, over the whole run
        self._step_s_sum = 0.0
        self._step_ticks = 0
        self._win = (0, 0.0, 0, 0.0, 0)  # status window: ticks, step sum, step ticks, wall, overruns
        self._win_max = 0.0
        # measurement only, opt-in (`tick_profile`, docs/ros2.md §16.7.2): per-tick lateness /
        # parts of the realtime loop and the backend's own timers (vis, render, read-back, ...)
        self._timing = backend_timing(self.inner) if self.config.tick_profile else None
        self._prof: TickProfile | None = None
        if self.config.tick_profile and self.config.mode is BridgeMode.REALTIME:
            self._prof = TickProfile(self._timing)
        self._last_step_s = 0.0
        self._cmd_slot: LatestSlot[MachineCommand] = LatestSlot()
        self._obs_slot: LatestSlot[Observation] = LatestSlot()
        self._fifo: CommandFifo[MachineCommand] = CommandFifo(self.config.lockstep_queue)
        self._physics_lock = threading.Lock()  # lockstep: one step at a time
        # lockstep with the multi-threaded executor keeps the previous blocking wait and
        # publish-before-response path (see _wait_sequence, _defer_publish)
        self._multi = self.config.effective_executor == "multi"
        # lockstep: steps awaiting a topic command sequence (sequence, future)
        self._waiters: list[tuple[int, Future]] = []
        self._waiters_lock = threading.Lock()
        self._wait_group: MutuallyExclusiveCallbackGroup | None = None
        # lockstep: topics of finished steps, published after the response (_defer_publish)
        self._pending_pub: deque[tuple[Observation, MachineFeedbackMsg]] = deque()
        self._pending_lock = threading.Lock()
        self._flush_lock = threading.Lock()
        # lockstep, single executor: the backend's command-independent part of the next tick,
        # run by the publish task after a step's response. None: not used.
        prepare = getattr(self.backend, "prepare_next_tick", None)
        self._prepare_fn = (prepare if cfg.lockstep_prepare and not self._multi
                            and cfg.mode is BridgeMode.LOCKSTEP else None)
        self._prepare_due = False
        self.prepares = 0
        self._prepare_s_sum = 0.0
        self._stop = threading.Event()
        self._physics: threading.Thread | None = None
        # realtime + a compressing camera transport: encoding runs on its
        # own thread, woken per feedback, so that it never delays or drops the 100 Hz feedback
        self._cam_thread: threading.Thread | None = None
        self._cam_wake = threading.Event()
        self._spin: threading.Thread | None = None
        self.context: Context | None = None
        self.node: Node | None = None
        self.executor: SingleThreadedExecutor | MultiThreadedExecutor | None = None
        self._status_pub = None
        self._status_guard = None
        self._spinning = False  # the executor thread is spinning (can publish the status)
        self.rmw = ""

    # ----------------------------------------------------------------- lifecycle
    def start(self) -> SimBridge:
        # Backend first: a long Genesis build must not leave a half-started node on ROS.
        # A failed connect is left to the caller (the backend may be connected elsewhere).
        if self._camout is not None:  # before connect: the reset's frame is kept as well
            self.backend.enable_frame_drain(self._drain_max)
        if self._lidout is not None:
            self.backend.enable_lidar_drain(self._lidar_drain_max)
        t0 = time.monotonic()
        self.backend.connect()
        self.connect_s = time.monotonic() - t0
        if self._freeze_gc:
            self._gc_frozen = freeze_gc_after_connect()
        try:
            return self._start_ros()
        except BaseException:
            self.stop()  # partial start: release ROS and disconnect the backend
            raise

    def _start_ros(self) -> SimBridge:
        cfg = self.config
        obs = self.backend.observe()
        if obs.machine is None:
            raise RuntimeError("backend reports no machine feedback (observe().machine is None): "
                               "the bridge needs a machine-level backend (Genesis: "
                               "control_mode='machine')")
        self._epoch_now = obs.stamp.epoch
        self._last_obs = obs
        if cfg.mode is BridgeMode.LOCKSTEP:
            self._fifo.set_epoch(obs.stamp.epoch)  # commands of another epoch: stale
        if self._camout is not None:
            self._camout.collect(self.backend.drain_frames())  # the frame of the connect reset
        if self._lidout is not None:
            self._lidout.collect(self.backend.drain_lidar())  # none expected (no t = 0 scan)
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain_id,
                   signal_handler_options=(SignalHandlerOptions.ALL if self._install_signals
                                           else SignalHandlerOptions.NO))
        self.rmw = rclpy.get_rmw_implementation_identifier()
        rules = (self.topic_map.ros_args(r.source for r in self.topic_map_active)
                 if self.topic_map is not None else None)
        node = self.node = Node(f"coaria_sim_bridge_{cfg.machine}", context=self.context,
                                cli_args=rules)
        cmd_group = MutuallyExclusiveCallbackGroup()
        srv_group = MutuallyExclusiveCallbackGroup()
        pub_group = MutuallyExclusiveCallbackGroup()
        self._fb_pub = node.create_publisher(MachineFeedbackMsg, cfg.topic("feedback"),
                                             FEEDBACK_QOS, callback_group=pub_group)
        self._clock_pub = (node.create_publisher(Clock, "/clock", CLOCK_QOS)
                           if cfg.publish_clock else None)
        # wheel loaders: the hard-wired JOINTS; site machines: the backend's joint_state(obs)
        # (work joints by URDF name); neither with a machine I/O profile (true joint angles)
        js_fn = getattr(self.inner, "joint_state", None)
        self._js_fn = js_fn if callable(js_fn) else None
        self._js_pub = (node.create_publisher(JointState, cfg.topic("joint_states"), 10)
                        if cfg.publish_joint_states and self.io_profile is None
                        and (self._js_fn is not None
                             or not getattr(self.inner, "is_site_machine", False))
                        else None)
        self._io = None
        if self.io_suite is not None:  # a profile's suite, or a site suite
            self._io = _IoPublishers(self, node, pub_group)
        self._cam = (_CameraPublishers(self, node, pub_group)
                     if self._camout is not None else None)
        self._lid = (_LidarPublishers(self, node, pub_group)
                     if self._lidout is not None else None)
        # without a machine I/O profile, lockstep publishes its own sync marker for the
        # cameras / LiDAR (with a profile: machine_io/sensor_sync, _IoPublishers)
        self._sync_pub = None
        if cfg.mode is BridgeMode.LOCKSTEP and self.io_suite is None \
                and (self._cam is not None or self._lid is not None):
            from coaria_io_msgs.msg import SensorSync
            self._SensorSync = SensorSync
            self._sync_pub = node.create_publisher(SensorSync, cfg.topic("sensors/sync"),
                                                   SYNC_QOS, callback_group=pub_group)
        self._tf_static = None
        if cfg.publish_tf_static:
            from tf2_msgs.msg import TFMessage
            self._tf_static = node.create_publisher(TFMessage, "/tf_static", INFO_QOS)
        self._status_pub = node.create_publisher(DiagnosticStatus, cfg.topic("bridge_status"),
                                                 STATUS_QOS, callback_group=pub_group)
        status_cb = self._guarded("status", self._publish_status)
        self._status_guard = node.create_guard_condition(status_cb, callback_group=pub_group)
        # steady clock: the node clock is the system clock (no use_sim_time here), which a host
        # can step back (WSL2: ~1.2 s every ~32 s) and pause this timer by the step
        node.create_timer(cfg.status_period_s, status_cb, callback_group=pub_group,
                          clock=RosClock(clock_type=ClockType.STEADY_TIME))
        lockstep = cfg.mode is BridgeMode.LOCKSTEP
        node.create_subscription(MachineCommandMsg, cfg.topic("command"),
                                 self._guarded("command", self._on_command),
                                 LOCKSTEP_COMMAND_QOS if lockstep else REALTIME_COMMAND_QOS,
                                 callback_group=cmd_group)
        if lockstep:
            # wait timeouts run in their own group: the step's group is busy while it awaits
            self._wait_group = MutuallyExclusiveCallbackGroup()
            node.create_service(Step, cfg.topic("step"), self._on_step, callback_group=srv_group)
        if Reset is not None:  # same group as step: never runs while a step is in flight
            node.create_service(Reset, cfg.topic("reset"), self._on_reset,
                                callback_group=srv_group)
        if not lockstep:
            self._guard = node.create_guard_condition(
                self._guarded("feedback", self._on_feedback_ready), callback_group=pub_group)
        if cfg.effective_executor == "multi":
            self.executor = MultiThreadedExecutor(num_threads=3, context=self.context)
        else:
            self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(node)
        self._win = (0, 0.0, 0, time.monotonic(), 0)
        if self._io is not None:
            self._io.publish_info(obs)
        if self._tf_static is not None:
            self._publish_tf_static()
        # initial feedback (epoch, stamp) for clients; nobody can have subscribed to the camera
        # topics yet (volatile), so the connect frame waits for the first step / tick
        self._publish(obs, sensors=False)
        self._publish_status("ready")
        self._spinning = True
        self._spin = threading.Thread(target=self._spin_loop, name="ros-executor", daemon=True)
        self._spin.start()
        if not lockstep and self._cam is not None and not self._cam.transport.raw:
            self._cam_thread = threading.Thread(target=self._camera_encode_loop,
                                                name="camera-encode", daemon=True)
            self._cam_thread.start()
        if not lockstep:
            self._physics = threading.Thread(target=self._physics_loop, name="physics",
                                             daemon=True)
            self._physics.start()
        return self

    def _camera_encode_loop(self) -> None:
        """Realtime with a compressing transport only: encode and publish the camera frames
        on this thread (woken by `_publish_sensors`; frames come from CameraOut's latest-wins
        slots, so a frame not yet taken when the next one arrives is overwritten and counted).
        Raw and lockstep keep publishing inline (lockstep: the sync marker follows the frames)."""
        try:
            while not self._stop.is_set():
                if not self._cam_wake.wait(0.1):
                    continue
                self._cam_wake.clear()
                obs = self._last_obs
                if obs is not None and not self._stop.is_set():
                    self._cam.publish(obs)
        except Exception as e:  # noqa: BLE001 - never die silently: log, ERROR, stop
            self._fail("camera encoder", e)

    def _spin_loop(self) -> None:
        try:
            self.executor.spin()
        except Exception as e:  # noqa: BLE001 - context shut down, or a callback raised
            self._spinning = False
            if not self._stop.is_set():
                self._fail("executor", e)
        finally:
            self._spinning = False

    def _guarded(self, where: str, fn):
        """Callback wrapper: an exception marks the bridge failed instead of killing the
        executor (rclpy re-raises callback exceptions out of spin())."""
        def cb(*args):
            try:
                return fn(*args)
            except Exception as e:  # noqa: BLE001 - never raise into the executor
                self._fail(f"{where} callback", e)
                return None
        return cb

    def _fail(self, where: str, exc: BaseException) -> None:
        """Record the first fatal error, log it with the traceback, stop stepping."""
        msg = f"{where}: {type(exc).__name__}: {exc}"
        with self._stats_lock:
            first = self.failed is None
            if first:
                self.failed = msg
        tb = "".join(traceback.format_exception(exc))
        if self.node is not None:
            self.node.get_logger().error(f"bridge failed: {msg}\n{tb}")
        else:
            print(f"coaria sim bridge failed: {msg}\n{tb}", file=sys.stderr, flush=True)
        if not first or self.context is None or not self.context.ok():
            return
        try:
            if self._spinning and self._status_guard is not None:
                self._status_guard.trigger()  # the executor publishes the ERROR status
            elif self._status_pub is not None:
                self._publish_status()  # no executor: publishing does not need one
        except Exception as e:  # noqa: BLE001 - best effort; logged above
            print(f"coaria sim bridge: status not published: {e}", file=sys.stderr)

    def stop(self) -> None:
        self._stop.set()
        physics_alive = False
        if self._physics is not None:
            self._physics.join(timeout=5.0)
            if self._physics.is_alive():  # e.g. inside a backend reset (Genesis: seconds)
                print("coaria sim bridge: waiting for the physics thread (reset in progress?)",
                      file=sys.stderr, flush=True)
                self._physics.join(timeout=STOP_PHYSICS_WAIT_S)
                physics_alive = self._physics.is_alive()
        if self.executor is not None:
            # Executor first, so that no timer can publish after the final status.
            self.executor.shutdown(timeout_sec=2.0)
            if self._spin is not None:
                self._spin.join(timeout=5.0)
            self.executor = None
        if self._pending_pub and self.context is not None and self.context.ok():
            self._flush_publish()  # lockstep: topics of the last step(s), if not yet out
        if (self.config.mode is BridgeMode.LOCKSTEP
                and (self._cam is not None or self._lid is not None)
                and self.failed is None and self.context is not None and self.context.ok()):
            try:  # the frame / scan still in progress: published in its epoch (no loss)
                with self._physics_lock:
                    self._publish_sensor_tail()
            except Exception as e:  # noqa: BLE001 - best effort while shutting down
                print(f"coaria sim bridge: last camera frame / LiDAR scan not published: {e}",
                      file=sys.stderr)
        if self.context is not None and self.context.ok() and self._status_pub is not None:
            try:
                self._publish_status("stopped")
            except Exception as e:  # noqa: BLE001 - best effort while shutting down
                print(f"coaria sim bridge: stop status not published: {e}", file=sys.stderr)
        if self._cam_thread is not None:
            self._cam_wake.set()
            self._cam_thread.join(timeout=5.0)
        if self._cam is not None and (self._cam_thread is None
                                      or not self._cam_thread.is_alive()):
            self._cam.close()  # encoders
        if self._cam_timing:
            self._write_camera_timing()
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
        if self.context is not None and self.context.ok():
            rclpy.shutdown(context=self.context)
        self._status_pub = None
        if physics_alive:  # never close the backend under a running physics thread
            print("coaria sim bridge: physics thread still running; backend not disconnected",
                  file=sys.stderr, flush=True)
        else:
            try:
                self.backend.disconnect()
            except RuntimeError:
                pass
        if self._gc_frozen:  # process-wide: give the frozen objects back to the collector
            unfreeze_gc()
            self._gc_frozen = False

    def __enter__(self) -> Self:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # ----------------------------------------------------------------- commands
    def _reject(self, reason: str) -> None:
        with self._stats_lock:
            self.rejected += 1
            self.last_reject_reason = reason

    def _convert(self, msg: MachineCommandMsg) -> MachineCommand | None:
        with self._stats_lock:
            self.received += 1
        try:
            return msg_to_command(msg, {self.schema.id: self.schema})
        except (ValueError, KeyError) as e:
            self._reject(f"seq {msg.sequence}: {e}")
            return None

    def _apply(self, cmd: MachineCommand) -> bool:
        if self.failed is not None:
            self._reject(f"seq {cmd.sequence}: bridge failed ({self.failed})")
            return False
        try:
            self.backend.send_command(cmd)  # schema, clock / epoch, expiry, sequence
            return True
        except (ValueError, RuntimeError) as e:  # RuntimeError: backend not in machine mode
            self._reject(f"seq {cmd.sequence}: {e}")
            return False

    def _on_command(self, msg: MachineCommandMsg) -> None:
        if self.failed is not None:
            with self._stats_lock:
                self.received += 1
            self._reject(f"seq {msg.sequence}: bridge failed ({self.failed})")
            return
        cmd = self._convert(msg)
        if self.config.mode is BridgeMode.LOCKSTEP:
            # bound to the current epoch (atomic with a reset's clear): a command of another
            # epoch is rejected here and its sequence is not seen, so it cannot satisfy a
            # step's wait for a sequence of the new epoch (sequences restart at a reset)
            try:
                if cmd is None:  # already counted as rejected by _convert
                    self._fifo.mark_seen(int(msg.sequence), int(msg.epoch))
                elif not self._fifo.put(cmd.sequence, cmd, cmd.stamp.epoch):
                    self._reject(f"seq {cmd.sequence}: lockstep queue full "
                                 f"({self._fifo.maxlen})")
            except StaleEpochError as e:
                if cmd is not None:
                    self._reject(str(e))
            self._wake_waiters()
        elif cmd is not None:
            self._cmd_slot.put(cmd)

    # ----------------------------------------------------------------- realtime
    def _physics_loop(self) -> None:
        try:
            self._run_physics()
        except Exception as e:  # noqa: BLE001 - never die silently: log, ERROR, stop
            self._fail("physics thread", e)

    def _record_step(self, seconds: float, ticks: int) -> None:
        with self._stats_lock:
            self.ticks += ticks
            self._step_s_sum += seconds
            self._step_ticks += ticks
            self._last_step_s = seconds
            per_tick = seconds / ticks
            self.step_s_max = max(self.step_s_max, per_tick)
            self._win_max = max(self._win_max, per_tick)

    def _timed_step(self, ticks: int) -> Observation:
        t0 = time.perf_counter()
        obs = self.backend.step(ticks)
        self._record_step(time.perf_counter() - t0, ticks)
        if obs.machine is None:
            raise RuntimeError("backend returned an observation without machine feedback")
        if not all(math.isfinite(v) for v in obs.machine.values):
            raise FloatingPointError(f"non-finite machine feedback (diverged physics): "
                                     f"{obs.machine.values}")
        self._last_obs = obs
        if self._camout is not None:  # frame references only; converted on the executor
            self._camout.collect(self.backend.drain_frames())
        if self._lidout is not None:  # cloud references only; converted on the executor
            self._lidout.collect(self.backend.drain_lidar())
        if self.io_suite is not None:
            self._queue_frames(obs.sensors)
            # evaluation truth: read on the physics thread (the backend is not shared), once per
            # command period in realtime (20 Hz with the shipped profiles), once per step in
            # lockstep
            if self.config.publish_eval_gt and (
                    self.config.mode is BridgeMode.LOCKSTEP
                    or self.ticks % self.backend.ticks_per_command == 0):
                gt = self.backend.eval_ground_truth()
                with self._frames_lock:
                    self._gt_queue.append(gt)
        return obs

    def _queue_frames(self, frames) -> None:
        if not frames:
            return
        with self._frames_lock:
            for f in frames:
                if len(self._frames) >= self.sensor_queue_max:
                    self._frames.popleft()
                    self.frames_overflow += 1
                self._frames.append(f)

    def _take_frames(self) -> list[SensorFrame]:
        with self._frames_lock:
            out = list(self._frames)
            self._frames.clear()
            return out

    def _take_gt(self) -> list[object]:
        with self._frames_lock:
            out = list(self._gt_queue)
            self._gt_queue.clear()
            return out

    def _run_physics(self) -> None:
        period = self.config.tick_ns / 1e9 / self.config.real_time_factor
        deadline = time.monotonic()
        while not self._stop.is_set() and self.failed is None:
            with self._reset_lock:
                req, self._reset_req = self._reset_req, None
            if req is not None:  # at a tick boundary
                seed, done, box = req
                flushed = int(self._cmd_slot.take() is not None)
                self._obs_slot.take()  # the old epoch's last observation: not published
                box["obs"] = obs = self._reset_backend(seed, flushed)
                self._obs_slot.put(obs)
                self._guard.trigger()
                done.set()
                deadline = time.monotonic()  # no overrun burst after the reset
                continue
            prof = self._prof  # None unless --tick-profile (no profiling work then)
            if prof is not None:
                prof.begin(time.monotonic())
            cmd = self._cmd_slot.take()
            if cmd is not None:
                self._apply(cmd)
            obs = self._timed_step(1)
            self._obs_slot.put(obs)
            self._guard.trigger()  # wakes the executor; does not wait for the publish
            deadline += period
            now = time.monotonic()
            delay = deadline - now
            if prof is not None:
                with self._stats_lock:  # measurement only (tick_profile)
                    prof.end(now, deadline, period, self._last_step_s)
            if delay > 0:
                self._stop.wait(delay)
            else:
                resync = delay < -5 * period  # far behind: do not burst to catch up
                with self._stats_lock:
                    self.overruns += 1
                    self.resyncs += resync
                if resync:
                    deadline = time.monotonic()

    def _on_feedback_ready(self) -> None:
        obs = self._obs_slot.take()
        if obs is not None:
            self._publish(obs)

    # ----------------------------------------------------------------- reset
    def _reset_backend(self, seed: int, flushed: int) -> Observation:
        """Reset the backend (physics thread in realtime; under the physics lock in lockstep).
        The backend drops its prepared tick and a frame still being rendered and bumps the
        epoch. Camera frames, LiDAR clouds and sensor values of the old epoch are dropped
        here."""
        obs = self.backend.reset(seed=int(seed))
        if obs.machine is None:
            raise RuntimeError("backend reset returned no machine feedback")
        self._epoch_now = obs.stamp.epoch
        self._last_obs = obs
        if self._camout is not None:
            self._camout.clear()
            self._camout.collect(self.backend.drain_frames())  # the reset's own frame
        if self._lidout is not None:
            self._lidout.clear()
            self._lidout.collect(self.backend.drain_lidar())  # none expected (no t = 0 scan)
        self._take_frames()
        self._take_gt()
        with self._stats_lock:
            self.resets += 1
            self.commands_flushed += flushed
        return obs

    def _on_reset(self, req, res):
        try:
            if self.failed is not None:
                res.success, res.message = False, f"bridge failed: {self.failed}"
                return res
            if self.config.mode is BridgeMode.LOCKSTEP:
                # topics of the old epoch's last step first (no prepare of a tick of the old
                # episode), then reset under the physics lock
                self._flush_publish(prepare=False)
                with self._physics_lock:
                    # the old epoch's frame / scan still in progress, then its sync marker
                    self._publish_sensor_tail()
                    # queued commands dropped; their sequences restart; nothing is accepted
                    # until the new epoch is known
                    flushed = self._fifo.clear(epoch=CLOSED)
                    self._prepare_due = False
                    try:
                        obs = self._reset_backend(int(req.seed), flushed)
                    finally:
                        if self._epoch_now is not None:
                            self._fifo.set_epoch(self._epoch_now)
                fb = self._publish(obs)  # feedback, /clock (0), the reset's camera frame, sync
            else:
                done, box = threading.Event(), {}
                with self._reset_lock:
                    if self._reset_req is not None:
                        res.success, res.message = False, "a reset is already pending"
                        return res
                    self._reset_req = (int(req.seed), done, box)
                t_end = time.monotonic() + RESET_WAIT_S
                while not done.wait(0.05):
                    timed_out = time.monotonic() > t_end
                    if self.failed is None and not self._stop.is_set() and not timed_out:
                        continue
                    with self._reset_lock:
                        pending = self._reset_req is not None and self._reset_req[1] is done
                        if pending:  # not taken by the physics thread: withdrawn
                            self._reset_req = None
                    if done.is_set():
                        break
                    if not pending and timed_out and self.failed is None \
                            and not self._stop.is_set():
                        continue  # taken: the reset happens; wait for it, no deadline
                    res.success = False
                    res.message = ("reset not performed: "
                                   f"{self.failed or 'stopping or timed out'}")
                    return res
                obs = box["obs"]
                fb = self._feedback_msg(obs)
            res.success, res.message = True, ""
            res.epoch, res.feedback = int(obs.stamp.epoch), fb
            return res
        except Exception as e:  # noqa: BLE001 - answer the call, never raise into the executor
            self._fail("reset service", e)
            res.success, res.message = False, f"bridge failed: {self.failed}"
            return res

    def _publish_sensor_tail(self) -> int:
        """Lockstep (under the physics lock): wait for the frame still being rendered (async:
        a frame returns one render late, so the last camera tick of an episode would otherwise
        never come back) and the LiDAR scan still running (`flush_lidar()`), hand them over in
        their own epoch and publish them with another sync marker (stamp of the last
        observation). Returns the frames + clouds published."""
        if (self._cam is None and self._lid is None) or self._last_obs is None:
            return 0
        flushed = False
        if self._cam is not None:
            flush = getattr(self.backend, "flush_render", None)
            if flush is not None and flush():
                self._camout.collect(self.backend.drain_frames())
                flushed = True
        if self._lid is not None and self.backend.flush_lidar():
            self._lidout.collect(self.backend.drain_lidar())
            flushed = True
        if not flushed:
            return 0
        obs = self._last_obs
        cam0, lid0 = self._cam_stats["published"], self._lid_stats["published"]
        self._publish_sensors(obs)
        nc = self._cam_stats["published"] - cam0
        nl = self._lid_stats["published"] - lid0
        self.camera_tail_published += nc
        self.lidar_tail_published += nl
        return nc + nl

    def _publish_tf_static(self) -> None:
        """One /tf_static message (transient local, depth 1: a second message would replace
        the first for late subscribers): the sensor suite's mounts and the body-fixed cameras'
        static mounts."""
        from tf2_msgs.msg import TFMessage
        msg = TFMessage()
        if self._io is not None:
            msg.transforms.extend(self._io.cv.tf_static_for(self.io_suite).transforms)
        from . import sensor_convert as sc
        if self._cam is not None:
            ext = getattr(self.backend, "camera_extrinsics", None)
            if callable(ext):
                msg.transforms.extend(sc.camera_tf_static(ext()))
        if self._lid is not None:  # LiDAR mounts: parent -> lidar_<name>
            msg.transforms.extend(sc.lidar_tf_static(self.backend.lidar_extrinsics()))
        self._tf_static.publish(msg)

    # ----------------------------------------------------------------- lockstep
    async def _on_step(self, req: Step.Request, res: Step.Response) -> Step.Response:
        try:
            if req.ticks < 1:
                res.success, res.message = False, "ticks must be >= 1"
                return res
            if (self.io_suite is not None or self._camout is not None
                    or self._lidout is not None) and req.ticks > MAX_IO_STEP_TICKS:
                res.success = False
                res.message = (f"ticks {req.ticks} > {MAX_IO_STEP_TICKS}: with a machine I/O "
                               "profile, cameras or LiDAR a lockstep step may span at most "
                               f"{MAX_IO_STEP_TICKS} ticks (every sensor message of the step "
                               "must fit the queue / topic depth); split the step")
                with self._physics_lock:
                    res.feedback = self._feedback_msg(self.backend.observe())
                return res
            if self.failed is not None:
                res.success, res.message = False, f"bridge failed: {self.failed}"
                return res
            timeout = req.wait_timeout_s if req.wait_timeout_s > 0 else 1.0
            if req.wait and not await self._wait_sequence(int(req.wait_sequence), timeout):
                res.success = False
                res.message = f"timeout waiting for command sequence {req.wait_sequence}"
                return res
            return self._step_service(req, res)
        except Exception as e:  # noqa: BLE001 - answer the call, never raise into the executor
            self._fail("step service", e)
            res.success, res.message = False, f"bridge failed: {self.failed}"
            return res

    def _wake_waiters(self) -> None:
        """Resolve the steps waiting for a sequence that has now been seen (executor thread).
        `max_sequence` is read under `_waiters_lock`, after the fifo update: a waiter either is
        registered already, or it reads the new value when it registers (no lost wakeup)."""
        with self._waiters_lock:
            if not self._waiters:
                return
            seen = self._fifo.max_sequence
            keep = []
            for seq, fut in self._waiters:
                if seq <= seen:
                    if not fut.done():
                        fut.set_result(True)
                else:
                    keep.append((seq, fut))
            self._waiters = keep

    async def _wait_sequence(self, sequence: int, timeout_s: float) -> bool:
        """True once a topic command with sequence >= `sequence` has been seen (queued, refused
        or rejected), False after `timeout_s` (steady wall clock).

        Single executor: awaits a future, the executor thread keeps taking commands. Multi
        executor: blocks this pool thread (the previous behaviour). Awaiting is not used there:
        rclpy's Task.__call__ drops a resume that a second thread schedules while the task is
        still finishing the step that yielded (`_executing` / `_task_lock`), and the step would
        never be answered."""
        if self._multi:
            return self._fifo.wait_for(sequence, timeout_s)
        fut = Future()
        with self._waiters_lock:
            if self._fifo.max_sequence >= sequence:
                return True
            self._waiters.append((sequence, fut))

        def expire() -> None:
            with self._waiters_lock:
                if not fut.done():
                    fut.set_result(False)

        # steady clock: the node clock would follow /clock under use_sim_time, and /clock only
        # advances on steps, so a waiting step would never time out
        timer = self.node.create_timer(timeout_s, expire, callback_group=self._wait_group,
                                       clock=RosClock(clock_type=ClockType.STEADY_TIME))
        try:
            return bool(await fut)
        finally:
            timer.cancel()
            self.node.destroy_timer(timer)
            with self._waiters_lock:
                self._waiters = [w for w in self._waiters if w[1] is not fut]

    def _step_service(self, req: Step.Request, res: Step.Response) -> Step.Response:
        with self._physics_lock:
            ok, message = True, ""
            for cmd in self._fifo.drain():
                if not self._apply(cmd):
                    message = f"queued command rejected: {self.last_reject_reason}"
            if req.with_command:
                cmd = self._convert(req.command)
                if cmd is None or not self._apply(cmd):
                    res.success = False
                    res.message = f"request command rejected: {self.last_reject_reason}"
                    res.feedback = self._feedback_msg(self.backend.observe())
                    return res
            obs = self._timed_step(int(req.ticks))  # any failure: _on_step marks it fatal
            if self._multi:
                fb = self._publish(obs)  # before the response (previous behaviour)
            else:
                fb = self._feedback_msg(obs)
                self._prepare_due = self._prepare_fn is not None
                self._defer_publish(obs, fb)
        res.success, res.message, res.feedback = ok, message, fb
        return res

    def _defer_publish(self, obs: Observation, fb: MachineFeedbackMsg) -> None:
        """Lockstep, single executor only: the topics (feedback, /clock, joint_states) of a step
        are published by an executor task that runs after the step's response has been sent, so
        the publishing overlaps the client's round trip instead of delaying the response. Steps
        are queued in order and drained under a lock (topics keep the step order). The single
        executor runs pending tasks before it waits again, so the topics of step k are out
        before step k+1 is taken. (Not used with multi: there the task could overlap the next
        step on another pool thread.)"""
        with self._pending_lock:
            self._pending_pub.append((obs, fb))
        ex = self.executor
        if ex is not None:  # None: stopping; stop() flushes what is left
            ex.create_task(self._flush_publish)

    def _flush_publish(self, prepare: bool = True) -> None:
        try:
            with self._flush_lock:
                while True:
                    with self._pending_lock:
                        if not self._pending_pub:
                            break
                        obs, fb = self._pending_pub.popleft()
                    self._publish(obs, fb)
        except Exception as e:  # noqa: BLE001 - a task must not raise into the executor
            self._fail("publish", e)
            return
        if prepare:
            self._prepare_next()

    def _prepare_next(self) -> None:
        """Lockstep, single executor: after the step's response and topics, run the backend's
        command-independent part of the next tick (`prepare_next_tick`, e.g. the Genesis
        terrain interaction; not the wheel support), so that it overlaps the client's round trip
        instead of following the next request. The next step applies its command first and
        skips that part; results are the same. Runs on the executor thread under
        the physics lock, never while stopping or after a failure."""
        if not self._prepare_due or self._stop.is_set() or self.failed is not None:
            return
        self._prepare_due = False
        try:
            with self._physics_lock:
                t0 = time.perf_counter()
                self._prepare_fn()
                dt = time.perf_counter() - t0
            with self._stats_lock:
                self.prepares += 1
                self._prepare_s_sum += dt
        except Exception as e:  # noqa: BLE001 - a task must not raise into the executor
            self._fail("prepare next tick", e)

    # ----------------------------------------------------------------- output
    def _feedback_msg(self, obs: Observation) -> MachineFeedbackMsg:
        if obs.machine is None:
            raise RuntimeError("observation without machine feedback")
        with self._stats_lock:
            received, rejected, reason = self.received, self.rejected, self.last_reject_reason
        return feedback_to_msg(obs.machine, self.schema, frame_id=self.config.machine,
                               received=received, rejected=rejected,
                               overwritten=self._cmd_slot.overwritten,
                               last_reject_reason=reason)

    def _publish_sensors(self, obs: Observation, extra_sensors: bool = True) -> None:
        """Cameras and LiDAR handed over since the last call, then the machine I/O sensors and
        the sync marker (lockstep; cumulative per-epoch counts of every sensor).
        `extra_sensors=False`: cameras / LiDAR not published now (the connect observation)."""
        counts = None
        if extra_sensors and (self._cam is not None or self._lid is not None):
            counts = {}
            if self._cam_thread is not None:
                self._cam_wake.set()  # realtime, compressed: the encoder thread publishes
            elif self._cam is not None:
                counts.update(self._cam.publish(obs))
            if self._lid is not None:
                counts.update(self._lid.publish(obs))
        if self._io is not None:
            # sensors (acquisition order), sync (cameras / LiDAR included), eval GT
            self._io.publish_step(obs, counts)
        elif counts is not None:
            self._publish_sync(obs, counts)  # lockstep only

    def _publish_sync(self, obs: Observation, counts: dict[str, int]) -> None:
        if self._sync_pub is None:
            return
        m = self._SensorSync()
        m.header.stamp = ns_to_time(obs.stamp.ns)
        m.stamp_ns, m.epoch = obs.stamp.ns, obs.stamp.epoch
        m.sensor_names = list(counts)
        m.published = [counts[n] for n in counts]
        self._sync_pub.publish(m)

    def _publish(self, obs: Observation, fb: MachineFeedbackMsg | None = None,
                 sensors: bool = True) -> MachineFeedbackMsg:
        fb = self._feedback_msg(obs) if fb is None else fb
        self._publish_sensors(obs, sensors)
        self._fb_pub.publish(fb)
        t = ns_to_time(obs.stamp.ns)
        if self._clock_pub is not None:
            self._clock_pub.publish(Clock(clock=t))
        if self._js_pub is not None:
            js = JointState()
            js.header.stamp = t
            if self._js_fn is not None:  # site machines: work joints, position and velocity
                names, pos, vel = self._js_fn(obs)
                js.name = list(names)
                js.position = [float(v) for v in pos]
                js.velocity = [float(v) for v in vel]
            else:
                js.name = list(JOINTS)
                s = obs.state
                js.position = [s.articulation_angle, s.boom_angle, s.bucket_angle]
            self._js_pub.publish(js)
        return fb

    def stats(self) -> dict[str, float]:
        """Run statistics (wall-clock step times of the backend, overruns). `step_ms_mean`
        includes the prepared parts of ticks (lockstep `prepare_next_tick`, also reported on
        their own as `prepare_ms_mean`, per prepare call), so it stays comparable with a
        backend stepped directly."""
        with self._stats_lock:
            n = self._step_ticks
            return {"ticks": self.ticks, "overruns": self.overruns, "resyncs": self.resyncs,
                    "step_ms_mean": (1e3 * (self._step_s_sum + self._prepare_s_sum) / n
                                     if n else 0.0),
                    "prepares": self.prepares,
                    "prepare_ms_mean": (1e3 * self._prepare_s_sum / self.prepares
                                        if self.prepares else 0.0),
                    "step_ms_max": 1e3 * self.step_s_max, "connect_s": self.connect_s,
                    "received": self.received, "rejected": self.rejected,
                    "overwritten": self._cmd_slot.overwritten, "resets": self.resets,
                    "commands_flushed": self.commands_flushed}

    def tick_profile_stats(self) -> dict:
        """Measurement only, opt-in (`BridgeConfig.tick_profile`, `--tick-profile`; {} when
        off; docs/ros2.md §16.7.2). The backend's cumulative timers as mean ms
        per tick over the bridge's life (`backend_<timer>_ms_per_tick`; site machines: machine,
        terrain, physics, vis, render_draw, readback, ...; {} for a backend without timers) and,
        in realtime, the per-tick lateness (`late_ms_p50/p99/max`: end of the tick - its
        deadline, on-time ticks as 0; `late_ticks` = overruns) with the mean ms per tick of each
        part for all ticks (`tick_ms_<part>`) and for the overrun ticks (`overrun_ms_<part>`):
        wake (start after its scheduled start), step (backend), the backend timers, step_other
        (step not covered by the timers), bridge (loop outside the step). `late_own`: overrun
        ticks whose own loop took longer than the period; `late_render`: those that rendered."""
        out: dict = {}
        if not self.config.tick_profile:
            return out
        with self._stats_lock:  # raw copy only: the physics thread takes this lock every tick
            n = self._step_ticks
            snap = self._prof.snapshot() if self._prof is not None else None
        prof = summarize(snap) if snap is not None else None  # sorts: outside the lock
        if self._timing is not None and n:
            for k, v in split_render(self._timing()).items():
                out[f"backend_{k}_ms_per_tick"] = round(1e3 * v / n, 3)
        if prof is not None:
            for part in ("tick_ms", "overrun_ms"):
                out.update({f"{part}_{k}": v for k, v in prof.pop(part).items()})
            out.update(prof)
        return out

    def camera_stats(self) -> dict:
        """Camera hand-over statistics; {} without cameras. Latency: capture start
        (async: snapshot submit; sync: render start; physics-process perf_counter) to the return
        of the image's publish(), frames at simulation time 0 (connect / reset) excluded.
        convert / publish: per image, executor thread (realtime with a compressing transport:
        the camera-encode thread; convert = encode + message build)."""
        co = self._camout
        if co is None:
            return {}
        lat = sorted(_snapshot(self._latency_ms))

        def pct(q: float) -> float | None:
            return round(lat[min(len(lat) - 1, int(q * len(lat)))], 3) if lat else None
        n = self._cam_stats["published"]
        out = {"cameras": ",".join(co.cameras), "camera_collected": co.collected,
               "camera_published": n, "camera_overwritten": co.overwritten,
               "camera_queue_overflow": co.overflow, "camera_cleared": co.cleared,
               "camera_stale_dropped": self._cam_stats["stale_dropped"],
               "camera_drain_dropped": self._inner_counter("drain_dropped"),
               "camera_reset_dropped": self._inner_counter("reset_dropped"),
               "camera_tail_published": self.camera_tail_published,
               "camera_latency_ms_p50": pct(0.5), "camera_latency_ms_p99": pct(0.99),
               "camera_convert_ms_mean": (round(1e3 * self._cam_stats["convert_s"] / n, 3)
                                          if n else None),
               "camera_publish_ms_mean": (round(1e3 * self._cam_stats["publish_s"] / n, 3)
                                          if n else None)}
        tr = self.config.camera_transport_options()
        if not tr.raw:  # raw: no extra keys
            st = self._cam_stats
            ne = st["encoded"]
            enc = sorted(_snapshot(st["encode_ms"]))
            eobj = next(iter(self._cam.enc.values()), None) if self._cam is not None else None
            out.update({
                "camera_transport": tr.transport, "camera_quality": tr.effective_quality,
                "camera_encoder": getattr(eobj, "encoder", tr.transport),
                "camera_encoded": ne,
                "camera_bytes_mean": round(st["encoded_bytes"] / ne) if ne else None,
                "camera_encode_ms_mean": round(1e3 * st["encode_s"] / ne, 3) if ne else None,
                "camera_encode_ms_p95": (round(enc[min(len(enc) - 1, int(0.95 * len(enc)))], 3)
                                         if enc else None)})
            if tr.transport in ("h264", "hevc"):
                out.update({"camera_keyframes": st["keyframes"],
                            "camera_packet_mismatch": st["packet_mismatch"]})
        if co.depth:
            nd = self._cam_stats["depth_published"]
            out.update({
                "depth_cameras": ",".join(sorted(co.depth)), "depth_published": nd,
                "depth_missing": co.depth_missing, "depth_orphaned": co.depth_orphaned,
                "depth_convert_ms_mean": (round(1e3 * self._cam_stats["depth_convert_s"] / nd,
                                                3) if nd else None),
                "depth_publish_ms_mean": (round(1e3 * self._cam_stats["depth_publish_s"] / nd,
                                                3) if nd else None)})
        rs = getattr(self.inner, "render_stats", None)
        r = rs() if callable(rs) else None
        if r:
            out.update({f"render_{k}": v for k, v in r.items()})
        dc = getattr(self.inner, "drain_copy_s", None)
        if dc is not None:
            out["camera_sync_copy_s"] = round(float(dc), 4)
        return out

    def _write_camera_timing(self) -> None:
        """Measurement only (camera_timing_log): one CSV line per published image."""
        rows, self._cam_timing = self._cam_timing, []
        try:
            with open(self.config.camera_timing_log, "w", encoding="utf-8") as fh:
                fh.write("cam,epoch,sequence,stamp_ns,t_capture,t_encoded,t_published\n")
                fh.writelines(",".join(str(x) for x in r) + "\n" for r in rows)
        except OSError as e:
            print(f"coaria sim bridge: camera timing log not written: {e}", file=sys.stderr)

    def _inner_counter(self, name: str) -> int:
        """A counter of the hosted backend (0 when it has none)."""
        return int(getattr(self.inner, name, 0) or 0)

    def lidar_stats(self) -> dict:
        """LiDAR hand-over statistics; {} without LiDAR. `lidar_skipped`: LiDAR
        ticks the backend skipped (realtime, worker busy: no cloud produced); drain / reset
        dropped: clouds the backend dropped before the bridge took them. convert / publish:
        per cloud, executor thread. `lidar_capture_ms_mean` / `lidar_scan_ms_mean` (when the
        backend has `lidar_stats()`): physics thread per LiDAR tick (lockstep: including the
        inline scans) / one scan's wall time. With `lidar_objects` other
        than "off" also `lidar_mesh_kernel` (numba / numpy)."""
        lo = self._lidout
        if lo is None:
            return {}
        n = self._lid_stats["published"]
        bs = getattr(self.inner, "lidar_stats", None)
        bs = bs() if callable(bs) else {}
        extra = {f"lidar_{k}": round(float(bs[k]), 3)
                 for k in ("capture_ms_mean", "scan_ms_mean", "objects_ms_mean") if k in bs}
        if self.config.lidar_objects != "off" and "mesh_kernel" in bs:
            extra["lidar_mesh_kernel"] = bs["mesh_kernel"]
        return {"lidars": ",".join(lo.lidars), "lidar_pattern": self.config.lidar_pattern,
                "lidar_fields": self.config.lidar_fields,
                "lidar_objects": self.config.lidar_objects,
                "lidar_hz": self.config.lidar_hz, "lidar_collected": lo.collected,
                "lidar_published": n, "lidar_overwritten": lo.overwritten,
                "lidar_queue_overflow": lo.overflow, "lidar_cleared": lo.cleared,
                "lidar_stale_dropped": self._lid_stats["stale_dropped"],
                "lidar_skipped": self._inner_counter("lidar_skipped"),
                "lidar_drain_dropped": self._inner_counter("lidar_drain_dropped"),
                "lidar_reset_dropped": self._inner_counter("lidar_reset_dropped"),
                "lidar_tail_published": self.lidar_tail_published,
                "lidar_convert_ms_mean": (round(1e3 * self._lid_stats["convert_s"] / n, 3)
                                          if n else None),
                "lidar_publish_ms_mean": (round(1e3 * self._lid_stats["publish_s"] / n, 3)
                                          if n else None), **extra}

    def _publish_status(self, state: str = "") -> None:
        """bridge_status: level and statistics of the last window (wall clock)."""
        now = time.monotonic()
        with self._stats_lock:
            t0, s0, n0, w0, o0 = self._win
            ticks, ssum, nst, over = self.ticks, self._step_s_sum, self._step_ticks, self.overruns
            wmax, self._win_max = self._win_max, 0.0
            self._win = (ticks, ssum, nst, now, over)
            failed = self.failed
        dt = now - w0
        rtf = (ticks - t0) * self.config.tick_ns / 1e9 / dt if dt > 0 else 0.0
        dn = nst - n0
        realtime = self.config.mode is BridgeMode.REALTIME
        if failed is not None:
            level, message = DiagnosticStatus.ERROR, f"failed: {failed}"
        elif state == "stopped":
            level, message = DiagnosticStatus.STALE, "stopped"
        elif realtime and over > o0:
            level, message = DiagnosticStatus.WARN, f"{over - o0} overruns in the last window"
        else:
            level, message = DiagnosticStatus.OK, state or "running"
        st = self.stats()
        values = {"backend": self.config.backend, "mode": self.config.mode.value,
                  "model": getattr(getattr(self.inner, "cfg", None), "model", ""),
                  "ticks": ticks, "overruns": over, "resyncs": st["resyncs"],
                  "window_s": round(dt, 3), "window_rtf": round(rtf, 3),
                  "window_step_ms_mean": round(1e3 * (ssum - s0) / dn, 3) if dn else 0.0,
                  "window_step_ms_max": round(1e3 * wmax, 3),
                  "step_ms_mean": round(st["step_ms_mean"], 3),
                  "step_ms_max": round(st["step_ms_max"], 3),
                  "connect_s": round(self.connect_s, 3),
                  "commands_received": st["received"], "commands_rejected": st["rejected"],
                  "resets": st["resets"], "commands_flushed": st["commands_flushed"],
                  "reset_service": Reset is not None}
        values.update(self.tick_profile_stats())
        cam = self.camera_stats()
        values.update(cam)
        if failed is None and state != "stopped" and cam and not realtime and (
                cam["camera_queue_overflow"] or cam["camera_drain_dropped"]
                or cam.get("depth_missing") or cam.get("depth_orphaned")):
            level, message = DiagnosticStatus.ERROR, "lockstep: camera frames dropped"
        lid = self.lidar_stats()
        values.update(lid)
        if failed is None and state != "stopped" and lid and not realtime and (
                lid["lidar_queue_overflow"] or lid["lidar_drain_dropped"]):
            level, message = DiagnosticStatus.ERROR, "lockstep: LiDAR clouds dropped"
        msg = DiagnosticStatus(level=level, name=f"coaria_sim_bridge/{self.config.machine}",
                               message=message, hardware_id="simulation",
                               values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
        self._status_pub.publish(msg)
        if self._io is not None:
            self._io.publish_status(failed)


class _IoPublishers:
    """Machine I/O topics of the bridge. Created in `_start_ros`; used on the
    executor thread (and, lockstep multi, the service thread under the physics lock)."""

    def __init__(self, bridge: SimBridge, node: Node, group) -> None:
        from coaria_io_msgs.msg import MachineIoInfo, SensorSync

        from .machine_io import convert
        self.b, self.cv = bridge, convert
        cfg = bridge.config
        self.ns = f"/{cfg.machine}"
        self.specs = {s.name: s for s in convert.produced(bridge.io_suite)}
        self.pubs = {name: node.create_publisher(convert.MSG_TYPES[s.type],
                                                 convert.sensor_topic(self.ns, s), SENSOR_QOS,
                                                 callback_group=group)
                     for name, s in self.specs.items()}
        self.info_pub = node.create_publisher(MachineIoInfo, cfg.topic("machine_io/info"),
                                              INFO_QOS, callback_group=group)
        self.status_pub = node.create_publisher(DiagnosticStatus, cfg.topic("machine_io/status"),
                                                STATUS_QOS, callback_group=group)
        self.sync_pub = (node.create_publisher(SensorSync, cfg.topic("machine_io/sensor_sync"),
                                               SYNC_QOS, callback_group=group)
                         if cfg.mode is BridgeMode.LOCKSTEP else None)
        self.SensorSync = SensorSync
        self.gt_pub = None
        self.gt_topic = f"{EVAL_PREFIX}/{cfg.machine}/ground_truth/odom"
        if cfg.publish_eval_gt:
            from nav_msgs.msg import Odometry
            self.Odometry = Odometry
            self.gt_pub = node.create_publisher(Odometry, self.gt_topic, 10,
                                                callback_group=group)
        self.published = 0
        self.gt_published = 0

    def publish_info(self, obs: Observation) -> None:
        from coaria.core.contracts import INTERFACE_VERSION
        b = self.b
        tm = {r.source: r.target for r in b.topic_map_active}  # names in the graph
        self.info_pub.publish(self.cv.info_msg(b.io_profile, b.io_suite, INTERFACE_VERSION,
                                               self.ns, obs.stamp.ns, schema=b.schema,
                                               topic_map=tm))

    def publish_step(self, obs: Observation, extra: dict[str, int] | None = None) -> None:
        """`extra`: cumulative counts of other sensors in this epoch (cameras), added to the
        sync marker after the suite's sensors."""
        b = self.b
        if b._sensor_epoch != obs.stamp.epoch:
            b._sensor_epoch = obs.stamp.epoch
            b._sensor_counts = dict.fromkeys(self.specs, 0)
        counts = b._sensor_counts
        for f in b._take_frames():
            spec = self.specs.get(f.name)
            if spec is None or f.stamp.epoch != obs.stamp.epoch:
                continue  # a frame of an older epoch (none with today's bridge: no reset)
            self.pubs[f.name].publish(self.cv.frame_to_msg(f, spec))
            counts[f.name] += 1
            self.published += 1
        if self.sync_pub is not None:
            m = self.SensorSync()
            m.header.stamp = ns_to_time(obs.stamp.ns)
            m.stamp_ns, m.epoch = obs.stamp.ns, obs.stamp.epoch
            allc = {**counts, **(extra or {})}
            m.sensor_names = list(allc)
            m.published = [allc[n] for n in allc]
            self.sync_pub.publish(m)
        if self.gt_pub is not None:
            for gt in b._take_gt():
                if gt is not None:
                    self.gt_pub.publish(self._odom(gt))
                    self.gt_published += 1

    def _odom(self, gt) -> object:
        m = self.Odometry()
        m.header.stamp = ns_to_time(int(gt["stamp_ns"]))
        m.header.frame_id = "map"
        m.child_frame_id = f"{self.b.config.machine}/rear_axle"
        p = m.pose.pose
        p.position.x, p.position.y, p.position.z = (float(gt["x"]), float(gt["y"]),
                                                    float(gt.get("z", 0.0)))
        yaw = float(gt["yaw"])
        p.orientation.z, p.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        m.twist.twist.linear.x = float(gt["v"])  # rear-body frame
        m.twist.twist.angular.z = float(gt["yaw_rate"])
        return m

    def publish_status(self, failed: str | None) -> None:
        b = self.b
        be = b.backend
        health = be.sensor_health()
        acquired = sum(h["acquired"] for h in health.values())
        dropped = sum(h["dropped"] for h in health.values())
        prof = b.io_profile  # None: a site suite on joint-level commands
        cnt = getattr(be, "counters", {})
        values = {"profile": prof.schema_id if prof is not None else "",
                  "profile_sha256": prof.sha256 if prof is not None else "",
                  "suite": b.io_suite.full_id, "raw_accepted": cnt.get("accepted", 0),
                  "raw_rejected": cnt.get("rejected", 0),
                  "raw_expired": cnt.get("expired", 0),
                  "raw_last_reject": getattr(be, "last_reject", ""),
                  "sensor_acquired": acquired, "sensor_dropped": dropped,
                  "sensor_published": self.published, "sensor_queue_overflow":
                  b.frames_overflow, "eval_gt_published": self.gt_published}
        for name, h in health.items():
            values[f"sensor.{name}"] = (f"acquired={h['acquired']} dropped={h['dropped']} "
                                        f"unsupported={h['unsupported']}")
        values["sensor_queue_max"] = b.sensor_queue_max
        lockstep = b.config.mode is BridgeMode.LOCKSTEP
        if failed is not None:
            level, message = DiagnosticStatus.ERROR, f"bridge failed: {failed}"
        elif lockstep and b.frames_overflow:  # lockstep promises every message of a step
            level, message = DiagnosticStatus.ERROR, (f"lockstep: {b.frames_overflow} sensor "
                                                      "frames dropped (queue overflow)")
        elif self.gt_pub is not None:
            level, message = DiagnosticStatus.WARN, (f"eval ground truth published on "
                                                     f"{self.gt_topic} (evaluation only)")
        elif b.frames_overflow or dropped:
            level, message = DiagnosticStatus.WARN, "sensor frames dropped"
        else:
            level, message = DiagnosticStatus.OK, "running"
        self.status_pub.publish(DiagnosticStatus(
            level=level, name=f"coaria_machine_io/{b.config.machine}", message=message,
            hardware_id="simulation",
            values=[KeyValue(key=k, value=str(v)) for k, v in values.items()]))


CAMERA_TIMING_MAX = 200_000  # --camera-timing-log rows kept (about 1.4 h of 2 cameras at 20 Hz)


def _snapshot(d: deque) -> list:
    """A list copy of a deque another thread may append to (the executor / the camera
    encoder thread): a copy that races with an append raises RuntimeError; retry."""
    for _ in range(100):
        try:
            return list(d)
        except RuntimeError:
            continue
    return []


class _CameraPublishers:
    """Camera topics of the bridge. Created in `_start_ros`; used on the executor
    thread (lockstep multi: the service thread, under the physics lock; realtime with a
    compressing transport: the bridge's camera-encode thread only)."""

    def __init__(self, bridge: SimBridge, node: Node, group) -> None:
        from coaria_io_msgs.msg import SensorFrameInfo

        from . import sensor_convert as sc
        self.b, self.sc = bridge, sc
        cfg = bridge.config
        ns = f"/{cfg.machine}"
        lockstep = cfg.mode is BridgeMode.LOCKSTEP
        qos = camera_lockstep_qos(cfg.tick_ns, cfg.camera_hz) if lockstep else CAMERA_RT_QOS
        from sensor_msgs.msg import CameraInfo, Image
        # image transport: raw = sensor_msgs/Image on image_raw (as
        # before); otherwise one encoder per camera and only the transport's topic
        self.transport = cfg.camera_transport_options()
        if self.transport.raw:
            img_type = Image
        elif self.transport.transport in ("h264", "hevc"):
            from ffmpeg_image_transport_msgs.msg import FFMPEGPacket as img_type
        else:
            from sensor_msgs.msg import CompressedImage as img_type
        self.img, self.info, self.meta, self.info_fields = {}, {}, {}, {}
        self.enc: dict = {}
        self.img_topic: dict[str, str] = {}
        for cam in cfg.cameras:
            self.img_topic[cam] = sc.camera_topic(ns, cam, self.transport.topic_leaf)
            self.img[cam] = node.create_publisher(img_type, self.img_topic[cam], qos,
                                                  callback_group=group)
            if not self.transport.raw:
                from .camera_encode import make_encoder
                w, h = bridge.camera_info[cam]["res"]
                self.enc[cam] = make_encoder(self.transport, int(w), int(h), cfg.camera_hz)
            self.info[cam] = node.create_publisher(
                CameraInfo, sc.camera_topic(ns, cam, "camera_info"), qos, callback_group=group)
            self.meta[cam] = node.create_publisher(
                SensorFrameInfo, sc.camera_topic(ns, cam, "frame_info"), qos,
                callback_group=group)
            ci = bridge.camera_info[cam]
            self.info_fields[cam] = sc.camera_info_fields(ci["K"], ci["res"])
        # depth of the opt-in cameras, same QoS; header / camera_info / frame_info
        # are those of the colour image (published once per frame)
        self.depth = {cam: node.create_publisher(Image, sc.camera_topic(ns, cam, "depth"), qos,
                                                 callback_group=group)
                      for cam in cfg.depth_cameras}
        self._epoch: int | None = None
        self._enc_epoch: dict[str, int] = {}
        self.counts: dict[str, int] = {}

    def publish(self, obs: Observation) -> dict[str, int]:
        """Publish the frames handed over since the last call; returns the cumulative counts
        per sensor (`camera_<cam>`) in the observation's epoch."""
        b, sc = self.b, self.sc
        if self._epoch != obs.stamp.epoch:
            self._epoch = obs.stamp.epoch
            self.counts = {f"camera_{c}": 0 for c in b.config.cameras}
        st = b._cam_stats
        for it in b._camout.take():
            f = it.frame
            if f.stamp.epoch != b._epoch_now:
                st["stale_dropped"] += 1  # a frame of an older epoch (reset in between)
                continue
            fid = f.frame_id
            t0 = time.perf_counter()
            if self.transport.raw:
                msgs = [sc.image_msg(f.payload, f.stamp.ns, fid)]
            else:
                msgs = self._encode(it, fid, st)
            t1 = time.perf_counter()
            for msg in msgs:
                self.img[it.cam].publish(msg)
            t2 = time.perf_counter()
            if b._cam_timing is not None and len(b._cam_timing) < CAMERA_TIMING_MAX:
                b._cam_timing.append((it.cam, f.stamp.epoch, it.sequence, f.stamp.ns,
                                      it.t_capture, t1, t2))
            if it.depth is not None and it.cam in self.depth:
                # after t2 (the colour timings stay as before); same stamp / frame_id as the
                # colour image (CameraOut paired them by stamp)
                ta = time.perf_counter()
                dmsg = sc.depth_image_msg(it.depth.payload, f.stamp.ns, fid)
                tb = time.perf_counter()
                self.depth[it.cam].publish(dmsg)
                st["depth_convert_s"] += tb - ta
                st["depth_publish_s"] += time.perf_counter() - tb
                st["depth_published"] += 1
            self.info[it.cam].publish(sc.camera_info_msg(self.info_fields[it.cam], f.stamp.ns,
                                                         fid))
            self.meta[it.cam].publish(sc.frame_info_msg(f.name, f.stamp.epoch, it.sequence,
                                                        f.stamp.ns, fid))
            st["convert_s"] += t1 - t0
            st["publish_s"] += t2 - t1
            st["published"] += 1
            if f.stamp.ns > 0:  # a connect / reset frame waits for the first step or tick
                b._latency_ms.append(1e3 * (t2 - it.t_capture))
            if f.stamp.epoch == self._epoch:
                self.counts[f.name] = self.counts.get(f.name, 0) + 1
        return dict(self.counts)

    def _encode(self, it, fid: str, st: dict) -> list:
        """The transport's messages of one frame (executor / camera-encode thread). H.264 / HEVC: a keyframe
        first in every epoch (late joiners and a reset start decodable); the packet pts maps
        back to the frame (one packet per frame with the low-latency settings)."""
        f, sc, enc = it.frame, self.sc, self.enc[it.cam]
        video = self.transport.transport in ("h264", "hevc")
        if video and self._enc_epoch.get(it.cam) != f.stamp.epoch:
            self._enc_epoch[it.cam] = f.stamp.epoch
            enc.force_keyframe()
        out = enc.encode(f.payload)
        msgs = []
        for e in out:
            st["encode_s"] += e.encode_s
            st["encode_ms"].append(1e3 * e.encode_s)
            st["encoded_bytes"] += len(e.data)
            st["encoded"] += 1
            if video:
                st["keyframes"] += e.keyframe
                msgs.append(sc.ffmpeg_packet_msg(e.data, e.format, e.width, e.height, e.pts,
                                                 e.flags, f.stamp.ns, fid))
            else:
                msgs.append(sc.compressed_image_msg(e.data, e.format, f.stamp.ns, fid))
        if video and len(out) != 1:
            st["packet_mismatch"] += 1  # not one packet for this frame (counted, published)
        return msgs

    def close(self) -> None:
        for e in self.enc.values():
            if hasattr(e, "close"):
                e.close()

    def publish_sync(self, obs: Observation, counts: dict[str, int] | None) -> None:
        """The bridge's lockstep `sensors/sync` marker (kept for callers of the camera-only
        API; the bridge merges camera and LiDAR counts itself)."""
        self.b._publish_sync(obs, counts or {})


class _LidarPublishers:
    """LiDAR topics of the bridge. Created in `_start_ros`; used on the executor
    thread (lockstep multi: the service thread, under the physics lock)."""

    def __init__(self, bridge: SimBridge, node: Node, group) -> None:
        from coaria_io_msgs.msg import SensorFrameInfo
        from sensor_msgs.msg import PointCloud2

        from . import sensor_convert as sc
        self.b, self.sc = bridge, sc
        cfg = bridge.config
        ns = f"/{cfg.machine}"
        lockstep = cfg.mode is BridgeMode.LOCKSTEP
        qos = camera_lockstep_qos(cfg.tick_ns, cfg.lidar_hz) if lockstep else CAMERA_RT_QOS
        self.cloud, self.meta = {}, {}
        for name in cfg.lidars:
            topic = sc.lidar_topic(ns, name)
            self.cloud[name] = node.create_publisher(PointCloud2, topic, qos,
                                                     callback_group=group)
            self.meta[name] = node.create_publisher(SensorFrameInfo, f"{topic}/frame_info", qos,
                                                    callback_group=group)
        self._epoch: int | None = None
        self.counts: dict[str, int] = {}

    def publish(self, obs: Observation) -> dict[str, int]:
        """Publish the clouds handed over since the last call; returns the cumulative counts
        per sensor (`lidar_<name>`) in the observation's epoch."""
        b, sc = self.b, self.sc
        if self._epoch != obs.stamp.epoch:
            self._epoch = obs.stamp.epoch
            self.counts = {f"lidar_{n}": 0 for n in b.config.lidars}
        st = b._lid_stats
        for it in b._lidout.take():
            f = it.frame
            if f.stamp.epoch != b._epoch_now:
                st["stale_dropped"] += 1  # a cloud of an older epoch (reset in between)
                continue
            fid = f.frame_id
            t0 = time.perf_counter()
            msg = sc.pointcloud2_from_payload(f.payload, f.encoding, f.stamp.ns, fid)
            t1 = time.perf_counter()
            self.cloud[it.cam].publish(msg)
            t2 = time.perf_counter()
            self.meta[it.cam].publish(sc.frame_info_msg(f.name, f.stamp.epoch, it.sequence,
                                                        f.stamp.ns, fid))
            st["convert_s"] += t1 - t0
            st["publish_s"] += t2 - t1
            st["published"] += 1
            if f.stamp.epoch == self._epoch:
                self.counts[f.name] = self.counts.get(f.name, 0) + 1
        return dict(self.counts)


def _cli_config(a) -> BridgeConfig:
    """BridgeConfig from the parsed CLI arguments (ValueError on invalid options)."""
    return config_from_mapping({"machine": a.machine, "mode": a.mode, "executor": a.executor,
                                "backend": a.backend, "tick_ns": a.tick_ns,
                                "real_time_factor": a.rtf, "publish_clock": not a.no_clock,
                                "publish_joint_states": not a.no_joint_states,
                                "model": a.model, "material": a.material,
                                "scenario": a.scenario, "truck": a.truck,
                                "device": a.device, "seed": a.seed,
                                "grain_pool": a.grains,
                                "status_period_s": a.status_period,
                                "machine_io_profile": a.machine_io_profile,
                                "joint_converter": a.joint_converter,
                                "motion": a.motion, "resistance": a.resistance,
                                "relaxation": a.relaxation,
                                "sensor_suite": a.sensor_suite,
                                "publish_tf_static": a.publish_tf_static,
                                "publish_eval_gt": a.publish_eval_gt,
                                "lockstep_prepare": not a.no_lockstep_prepare,
                                "cameras": a.cameras, "camera_res": a.camera_res,
                                "camera_hz": a.camera_hz, "render_mode": a.render_mode,
                                "depth_cameras": a.depth_cameras,
                                "camera_transport": a.camera_transport,
                                "camera_quality": a.camera_quality,
                                "camera_bitrate_kbps": a.camera_bitrate_kbps,
                                "camera_encoder": a.camera_encoder,
                                "camera_preset": a.camera_preset,
                                "camera_gop_s": a.camera_gop_s,
                                "camera_timing_log": a.camera_timing_log,
                                "render_quality": a.render_quality,
                                "renderer": a.renderer, "lidars": a.lidars,
                                "lidar_hz": a.lidar_hz, "lidar_pattern": a.lidar_pattern,
                                "lidar_fields": a.lidar_fields,
                                "lidar_objects": a.lidar_objects,
                                "tick_profile": a.tick_profile, "topic_map": a.topic_map,
                                "viewer": a.viewer,
                                "scenery_field": a.field, "scenery": not a.no_scenery,
                                "plant": a.plant, "cell": a.cell,
                                "apply_material": a.apply_material})


def main(argv: list[str] | None = None) -> int:
    from .backend import (
        BACKENDS,
        BRIDGE_TRUCKS,
        DEFAULT_TRUCK,
        DEVICES,
        GENESIS_MODELS,
        SCENARIOS,
        SITE_JOINT_MODELS,
    )
    p = argparse.ArgumentParser(description="COARIA SIM bridge (ROS 2). Simulation only.")
    p.add_argument("--config", default="", metavar="FILE",
                   help="configuration file of the simulator (configs/sim/*.toml, as "
                        "scripts/simulate.py); typed arguments override it")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--mode", default=BridgeMode.REALTIME.value,
                   choices=[m.value for m in BridgeMode])
    p.add_argument("--executor", default="single", choices=["single", "multi"])
    p.add_argument("--backend", default="mock", choices=list(BACKENDS))
    p.add_argument("--tick-ns", type=int, default=10_000_000)
    p.add_argument("--rtf", type=float, default=1.0, help="realtime pacing factor")
    p.add_argument("--no-clock", action="store_true")
    p.add_argument("--no-joint-states", action="store_true")
    p.add_argument("--no-lockstep-prepare", action="store_true",
                   help="lockstep: do not run the backend's command-independent part of the "
                        "next tick while waiting for the next request")
    m = p.add_argument_group("machine I/O profile (docs/machine_io.md)")
    m.add_argument("--machine-io-profile", default="",
                   help="profile id (configs/machine_io/profiles) or YAML path: RAW command "
                        "schema + sensor suite; disables joint_states")
    m.add_argument("--sensor-suite", default="",
                   help="<id>/<version> (default: the profile's); without a profile: a site "
                        "machine suite with --joint-converter, e.g. cad_backhoe_basic/0.1 "
                        "")
    m.add_argument("--joint-converter", default="",
                   help="joint-level commands (Genesis only): 'identity' (the topic "
                        "carries <model>_joints/0.1), 'sample_wl_drive' or "
                        "'package.module:Factory' / 'file.py:Factory' (your converter); "
                        "exclusive with --machine-io-profile; 'sample_skid_drive' for the site "
                        "machines; 'package': the converter of a machine package's manifest"),
    add_renamed_option(m, "--motion", ("--site-motion", "--site-dynamics"), LEGACY_MOTION,
                       default=None, choices=list(MOTION_MODELS),
                       help="motion model of the machine (Genesis): site machines (--model "
                            "cad_backhoe | cad_backhoe20 | cad_dozer | cad_truck, needs "
                            "--joint-converter; joint_states of the work joints) dynamic "
                            "(default) or kinematic; the wheel loader dynamic (default, the only "
                            "one it hosts). Old spellings --site-motion, --site-dynamics (site "
                            "machines only; ignored for the wheel loader)")
    m.add_argument("--publish-tf-static", action="store_true",
                   help="sensor, body-fixed camera and LiDAR mounts on /tf_static")
    m.add_argument("--publish-eval-gt", action="store_true",
                   help=f"EVALUATION ground truth on {EVAL_PREFIX}/<machine>/ground_truth/odom; "
                        f"also needs the environment {EVAL_GT_ENV}=1")
    g = p.add_argument_group("Genesis backend (--backend genesis)")
    g.add_argument("--model", default=None,
                   help=f"public wheel loader model {GENESIS_MODELS} (default "
                        f"cad_wl)"
                        f", or a site machine {SITE_JOINT_MODELS} with --joint-converter"
                        ", or a machine package on COARIA_MACHINE_PATH / --machine-file "
                        "(docs/extending/tutorial_own_machine.md)")
    from coaria.machines.package import add_machine_file_option, apply_machine_files
    add_machine_file_option(g)
    g.add_argument("--material", default="soil")
    g.add_argument("--scenario", default="pile", choices=list(SCENARIOS))
    g.add_argument("--truck", default="",  # checked by resolve_truck
                   help=f"--scenario truck_loading only: static truck {BRIDGE_TRUCKS} or a "
                        f"dump-truck machine package (default {DEFAULT_TRUCK})")
    g.add_argument("--device", default="cpu", choices=list(DEVICES))
    g.add_argument("--seed", type=int, default=0)
    add_renamed_option(g, "--grains", "--rocks", type=int, default=None,
                   help="rigid grain pool size (default: material default); "
                        "0 = T0 height field only")
    add_resistance_option(g)
    add_relaxation_option(g)
    g.add_argument("--field", default=None, choices=list(SCENERY_FIELDS),
                   help="background field (default pit)")
    g.add_argument("--no-scenery", action="store_true", help="do not draw the scenery")
    g.add_argument("--plant", default=None, choices=list(PLANTS),
                   help="wheel loaders only: plant beside the floor, the field's own (default) "
                        "or the assets/models conveyor")
    g.add_argument("--cell", type=float, default=None,
                   help="terrain grid cell [m] (default 0.1)")
    p.set_defaults(apply_material=False)  # set with --config (coaria.sim_config)
    c = p.add_argument_group("cameras (opt-in; needs coaria_io_msgs)")
    c.add_argument("--cameras", default="",
                   help="comma-separated camera names (Genesis: e.g. ego, side; Mock: "
                        "synthetic frames); default none")
    c.add_argument("--camera-res", default="640x360", help="WIDTHxHEIGHT")
    c.add_argument("--camera-hz", type=int, default=20, help="must divide the physics rate")
    add_renamed_option(c, "--render-mode", None, BRIDGE_RENDER_MODE_LEGACY, default="auto",
                       choices=list(BRIDGE_RENDER_MODES),
                       help="Genesis: auto (default) = render worker process for the wheel "
                            "loader; site machines: split in realtime, deferred read-back in "
                            "lockstep/direct (same images); sync = in the step (lockstep "
                            "only); deferred / split = site machines only, force that mode"
                            ". Old value async = auto (deprecated)")
    c.add_argument("--depth-cameras", default="",
                   help="comma-separated subset of --cameras that also publish "
                        "sensors/camera/<cam>/depth (32FC1, metres along the optical axis, "
                        "+inf = no return; same header as image_raw); default none")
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
    c.add_argument("--camera-timing-log", default="",
                   help="measurement only, short benchmark runs: CSV of per-image capture / "
                        "encode / publish times (CLOCK_MONOTONIC), kept in memory and written "
                        "at stop")
    add_render_options(c, "--render-quality",
                       renderer_help="Genesis rendering method: rasterizer (default)"
                                     " | raytracer (offline camera look; refused with --cameras)",
                       quality_help="Genesis look: fast (default) | balanced | camera (with "
                                    "--cameras only fast | balanced: camera distorts the image "
                                    "and is refused; old photo / raytrace likewise)")
    li = p.add_argument_group("LiDAR (opt-in; needs coaria_io_msgs)")
    li.add_argument("--lidars", default="",
                    help="comma-separated LiDAR mount names (e.g. roof; Mock: synthetic flat "
                         "ground); default none")
    li.add_argument("--lidar-hz", type=int, default=10,
                    help="must divide the physics rate; at most 10 (3D LiDAR presets)")
    li.add_argument("--lidar-pattern", default="generic16",
                    help="scan pattern preset (generic16, generic32)")
    li.add_argument("--lidar-fields", default="xyzi", choices=["xyzi", "xyzirt"],
                    help="PointCloud2 fields: xyzi (default, point_step 16) or xyzirt (+ ring "
                         "uint16, time float32; point_step 22, provisional)")
    li.add_argument("--lidar-objects", default="off", choices=["off", "scene", "all"],
                    help="bodies seen besides the terrain (Genesis): off (default), scene "
                         "(rigid grains; the truck + bed load in the wheel loader's "
                         "truck_loading) or all (+ the machine's own links; "
                         "the links and the truck as their visual "
                         "triangle meshes)")
    p.add_argument("--status-period", type=float, default=1.0,
                   help="bridge_status period [s, wall clock]")
    p.add_argument("--tick-profile", action="store_true",
                   help="measurement only (off by default): backend timers per tick in "
                        "bridge_status and a tick_profile line at stop; realtime also the "
                        "per-tick lateness and its parts (docs/ros2.md 16.7.2)")
    p.add_argument("--topic-map", default="",
                   help="opt-in: remap table id (configs/machine_io/remaps, e.g. "
                        "wl_example_names, needs --machine wl) or YAML path: rename topics to "
                        "a real stack's names (docs/machine_io.md 7.3)")
    p.add_argument("--viewer", action="store_true",
                   help="Genesis backend, opt-in: open the Genesis interactive viewer window "
                        "(needs a display; not with --cameras or --frontend cpp). It draws on the "
                        "physics thread, so the RTF may drop (docs/ros2.md §19)")
    p.add_argument("--frontend", default="python", choices=["python", "cpp"],
                   help="python: this rclpy node (default). cpp: EXPERIMENTAL C++ ROS front-end "
                        "+ ROS-free physics host over shared memory")
    # "--f" stays an abbreviation of --frontend beside --field
    p.add_argument("--f", dest="frontend", default=argparse.SUPPRESS, choices=["python", "cpp"],
                   help=argparse.SUPPRESS)
    p.add_argument("--spin-us", type=float, default=0.0,
                   help="--frontend cpp, lockstep only: poll the shared memory for up to this "
                        "many µs before blocking")
    a = parse_with_config(p, BRIDGE, argv)
    check_renamed(p, a)
    apply_machine_files(p, a)  # before the config checks (package names, suites, converter)
    # before the other checks of cpp: they also see the values of the file
    if a.frontend == "cpp" and a.config:
        print("coaria sim bridge refused to start: --frontend cpp does not take --config "
              "(rclpy front-end only)", file=sys.stderr)
        return 2
    if a.frontend == "cpp" and a.machine_io_profile:
        print("coaria sim bridge refused to start: --frontend cpp is not supported with "
              "--machine-io-profile", file=sys.stderr)
        return 2
    if a.frontend == "cpp" and a.sensor_suite:
        print("coaria sim bridge refused to start: --frontend cpp does not publish sensors "
              "(--sensor-suite: rclpy front-end only)", file=sys.stderr)
        return 2
    if a.frontend == "cpp" and a.cameras:
        print("coaria sim bridge refused to start: --frontend cpp does not publish cameras "
              "(rclpy front-end only)", file=sys.stderr)
        return 2
    if a.frontend == "cpp" and a.lidars:
        print("coaria sim bridge refused to start: --frontend cpp does not publish LiDAR "
              "(rclpy front-end only)", file=sys.stderr)
        return 2
    if a.frontend == "cpp" and a.topic_map:
        print("coaria sim bridge refused to start: --frontend cpp has no --topic-map "
              "(rclpy front-end only)", file=sys.stderr)
        return 2
    if a.frontend == "cpp" and a.viewer:
        print("coaria sim bridge refused to start: --frontend cpp has no --viewer "
              "(rclpy front-end only)", file=sys.stderr)
        return 2
    if a.frontend == "cpp" and a.tick_profile:
        print("coaria sim bridge refused to start: --frontend cpp has no --tick-profile "
              "(rclpy front-end only)", file=sys.stderr)
        return 2
    if a.frontend == "cpp" and (a.field or a.no_scenery or a.plant or a.cell is not None):
        print("coaria sim bridge refused to start: --frontend cpp has no --field, --no-scenery, "
              "--plant or --cell (rclpy front-end only)", file=sys.stderr)
        return 2
    if a.frontend == "cpp":
        if argv is not None:
            # called as a function (main([...])): run the host in this process instead of
            # replacing the caller (no rclpy context or thread is created here)
            from .shm_host import main as host_main
            return host_main(list(argv))
        # command line: replace this process with the ROS-free host (exec drops the rclpy
        # import as well)
        sys.stdout.flush()
        sys.stderr.flush()
        os.execv(sys.executable,
                 [sys.executable, "-m", "coaria.adapters.ros2.shm_host", *sys.argv[1:]])
    # after the cpp branch: there the host reads the same argv and prints the one note
    ignore_old_motion_flag(a)  # --site-motion / --site-dynamics: site machines only
    _, sim, given = p._coaria_set  # the file and what it and the typed arguments set
    if sim and a.motion is None:  # an ignored flag does not hide the value of the file
        a.motion = sim.get("method.motion")
    where = f"{a.config} (with the typed arguments): " if a.config else ""
    try:
        cfg = _cli_config(a)
    except ValueError as e:  # invalid / refused options (e.g. a render quality that distorts)
        print(f"coaria sim bridge refused to start: {where}{e}", file=sys.stderr)
        return 2
    try:
        bridge = SimBridge(cfg, freeze_gc=True)
        if sim:
            for line in config_file_lines(sim, given, cfg, bridge.inner):
                print(f"coaria sim bridge: {a.config}: {line}", flush=True)
    except (DomainError, ValueError, RuntimeError, FileNotFoundError) as e:
        at = where if isinstance(e, ValueError) else ""  # not the ROS domain or the installation
        print(f"coaria sim bridge refused to start: {at}{e}", file=sys.stderr)
        return 2
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    print(f"coaria sim bridge: connecting backend {cfg.backend} "
          f"({cfg.model if cfg.backend == 'genesis' else 'mock'}) ...", flush=True)
    try:
        bridge.start()
    except Exception as e:  # noqa: BLE001 - report any start failure, exit 1
        if a.config and is_setting_error(e):
            print(f"coaria sim bridge failed to start: {where}{type(e).__name__}: "
                  f"{' '.join(str(e).split())}", file=sys.stderr)
        else:
            print(f"coaria sim bridge failed to start: {type(e).__name__}: {e}", file=sys.stderr)
            traceback.print_exc()
        bridge.stop()
        return 1
    print(f"coaria sim bridge: ready after {bridge.connect_s:.1f} s, domain={bridge.domain_id} "
          f"rmw={bridge.rmw} mode={cfg.mode.value} executor={cfg.effective_executor} "
          f"backend={cfg.backend} schema={bridge.schema.id} topics={cfg.topic('')}*"
          + (f" suite={bridge.io_suite.full_id}" if bridge.io_suite is not None else "")
          + (f" topic_map={bridge.topic_map.full_id} (provisional names; "
             f"{len(bridge.topic_map_active)} active, {len(bridge.topic_map_inactive)} not "
             f"published with these options)" if bridge.topic_map is not None else ""),
          flush=True)
    for r in bridge.topic_map_active:
        print(f"coaria sim bridge: topic {r.source} -> {r.target}", flush=True)
    while not done.wait(0.2):
        if bridge.failed is not None:
            break
    bridge.stop()
    st = bridge.stats()
    print(f"coaria sim bridge: stopped after {bridge.ticks} ticks, received={st['received']} "
          f"rejected={st['rejected']} overwritten={st['overwritten']} "
          f"overruns={st['overruns']} resyncs={st['resyncs']} "
          f"step_ms_mean={st['step_ms_mean']:.3f} step_ms_max={st['step_ms_max']:.3f} "
          f"prepares={st['prepares']} prepare_ms_mean={st['prepare_ms_mean']:.3f} "
          f"connect_s={st['connect_s']:.1f} resets={st['resets']}", flush=True)
    if cfg.cameras:  # one JSON line (scripts/bench_ros2_genesis_rtf.py parses it)
        import json
        print("coaria sim bridge: camera_stats " + json.dumps(bridge.camera_stats()), flush=True)
    tp = bridge.tick_profile_stats()
    if tp:  # one JSON line, measurement only (scripts/bench_ros2_genesis_rtf.py parses it)
        import json
        print("coaria sim bridge: tick_profile " + json.dumps(tp), flush=True)
    if cfg.lidars:  # one JSON line
        import json
        print("coaria sim bridge: lidar_stats " + json.dumps(bridge.lidar_stats()), flush=True)
    if bridge.failed is not None:
        print(f"coaria sim bridge: FAILED: {bridge.failed}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
