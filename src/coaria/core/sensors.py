"""Sensor suites: the pre-defined sensors a machine feeds back to algorithms.

A suite lists each sensor's type, mount (logical link + pose, REP-103, quaternion xyzw), rate,
latency and noise. Simulated values are produced by `coaria.machine_io.sensors` from privileged
simulator taps; algorithms only ever see `SensorFrame`s (and on ROS the standard messages).

Small-sensor payloads (`SensorFrame`: shape (n,), dtype "float64", device "cpu", payload a
tuple of floats; stamp = ACQUISITION time, released after the declared latency):

| type          | encoding          | payload                                             |
|---------------|-------------------|-----------------------------------------------------|
| gnss          | coaria/gnss-0.1   | lat deg, lon deg, alt m, fix, cov_e, cov_n, cov_u (7) |
| imu           | coaria/imu-0.1    | qx, qy, qz, qw (all 0 = none), wx..wz, ax..az (10)  |
| joint_encoder | coaria/joint-0.1  | angle rad (1)                                       |
| wheel_speed   | coaria/speed-0.1  | surface speed m/s, forward + (1)                    |
| gnss_heading  | coaria/gnss-heading-0.1  | yaw rad, pitch rad, var_yaw, var_pitch (4)   |
| gnss_velocity | coaria/gnss-velocity-0.1 | v_e, v_n, v_u m/s, var_e, var_n, var_u (6)   |
| track_speed   | coaria/track-speed-0.1   | track surface speed m/s, forward + (1)       |

`gnss` gives one antenna position only (no heading, velocity or odometry). Heading and velocity
are OPTIONAL separate sensor types, produced only when a suite declares them:
- `gnss_heading` (dual antenna, moving-baseline RTK): the mount is the primary antenna,
  `params.secondary_xyz` the secondary antenna on the same link. The baseline primary ->
  secondary from the two (noisy) antenna positions gives the yaw (ENU, REP-103: 0 = east,
  counter-clockwise +, (-pi, pi]) and pitch (REP-103, rotation about y: secondary lower = +)
  of the sensor frame, whose x axis must point along the baseline (checked). Roll is not
  observable. `noise.std` / `noise.bias_rw` are per antenna and ENU axis (m).
- `gnss_velocity`: velocity of the antenna point in the map ENU axes (m/s), `noise.std` /
  `noise.bias_rw` per ENU axis (m/s).
`track_speed` (crawler site machines): surface speed of one track (`params.side`:
left | right) = track roller speed x roller radius (the drive's encoder; no slip information).
A suite names its machine kind (`SensorSuite.machine`, default "wheel_loader"); the logical
links / joints of each kind are in `coaria.machines.site_machine_io`.
IMU acceleration is specific force (+9.81 z at
rest). A dropout produces NO frame (counted), never a zero-filled one. strain / env / camera /
lidar may be declared; this contract does not produce them (counted as unsupported).

Every number in a suite is PROVISIONAL. Pure Python.
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from math import cos, isfinite
from typing import Any

PHYSICS_HZ = 100

SENSOR_TYPES = ("imu", "gnss", "joint_encoder", "wheel_speed", "strain", "env", "camera",
                "lidar", "gnss_heading", "gnss_velocity", "track_speed")
ENCODINGS = {"gnss": "coaria/gnss-0.1", "imu": "coaria/imu-0.1",
             "joint_encoder": "coaria/joint-0.1", "wheel_speed": "coaria/speed-0.1",
             "gnss_heading": "coaria/gnss-heading-0.1",
             "gnss_velocity": "coaria/gnss-velocity-0.1",
             "track_speed": "coaria/track-speed-0.1"}
UNSUPPORTED_ENCODING = "coaria/unsupported"
PAYLOAD_SIZE = {"gnss": 7, "imu": 10, "joint_encoder": 1, "wheel_speed": 1, "gnss_heading": 4,
                "gnss_velocity": 6, "track_speed": 1}
TRACK_SIDES = ("left", "right")  # track_speed params.side
MIN_HEADING_BASELINE_M = 0.1  # shortest dual-antenna baseline accepted
HEADING_AXIS_TOL_RAD = 1e-3  # mount x axis vs baseline (the model reads the baseline, not quat)
GNSS_FIX = {"none": 0, "single": 1, "rtk_float": 2, "rtk_fixed": 3}


@dataclass(frozen=True)
class MountPose:
    link: str  # logical link (e.g. rear_body, front_body, boom, bucket)
    xyz: tuple[float, float, float]
    quat_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)

    def __post_init__(self) -> None:
        if len(self.xyz) != 3 or len(self.quat_xyzw) != 4:
            raise ValueError("mount needs xyz[3] and quat_xyzw[4]")
        if not all(isfinite(v) for v in (*self.xyz, *self.quat_xyzw)):
            raise ValueError("mount values must be finite")
        n = sum(q * q for q in self.quat_xyzw) ** 0.5
        if abs(n - 1.0) > 1e-6:
            raise ValueError("mount quaternion must be normalised")


@dataclass(frozen=True)
class Noise:
    """Conventions: every `*_std` is the standard deviation of ONE sample at the sensor's rate
    (not a density; changing `rate_hz` keeps the per-sample std). `*_bias_rw` is a random walk
    in units / sqrt(s): per sample the bias moves by N(0, bias_rw * sqrt(1 / rate_hz))."""
    std: tuple[float, ...] = ()  # white noise per payload axis (gnss: e, n, u), per sample
    bias_rw: tuple[float, ...] = ()  # bias random walk, units / sqrt(s)
    quantum: float = 0.0  # output resolution (0 = none)
    dropout_p: float = 0.0  # probability of a missing sample
    outages_ns: tuple[tuple[int, int], ...] = ()  # [start, end) sim-time windows with no output
    scale_error: float = 0.0  # relative scale error (wheel speed)
    extra: tuple[tuple[str, float], ...] = ()  # imu: gyro_std, accel_std, *_bias_rw, ...

    def __post_init__(self) -> None:
        vals = (*self.std, *self.bias_rw, self.quantum, *(v for _, v in self.extra))
        if not all(isfinite(v) and v >= 0 for v in vals):
            raise ValueError("noise values must be finite and >= 0")
        if not 0.0 <= self.dropout_p < 1.0:
            raise ValueError("dropout_p must be in [0, 1)")
        if any(not (0 <= a < b) for a, b in self.outages_ns):
            raise ValueError("outage windows must be [start, end) with 0 <= start < end")

    def get(self, name: str, default: float = 0.0) -> float:
        return float(dict(self.extra).get(name, default))


@dataclass(frozen=True)
class SensorSpec:
    name: str
    type: str
    frame_id: str
    mount: MountPose
    rate_hz: int
    latency_ns: int
    noise: Noise
    mirrors: str = ""  # which real device it stands for
    encoding: str = ""
    params: tuple[tuple[str, object], ...] = ()

    def __post_init__(self) -> None:
        if self.type not in SENSOR_TYPES:
            raise ValueError(f"sensor {self.name}: type {self.type!r} not in {SENSOR_TYPES}")
        want = ENCODINGS.get(self.type, UNSUPPORTED_ENCODING)
        if self.encoding == "":
            object.__setattr__(self, "encoding", want)
        elif self.encoding != want:
            raise ValueError(f"sensor {self.name}: encoding {self.encoding!r} does not match "
                             f"type {self.type} ({want})")
        if type(self.rate_hz) is not int or self.rate_hz <= 0 or PHYSICS_HZ % self.rate_hz:
            raise ValueError(f"sensor {self.name}: rate_hz must divide {PHYSICS_HZ}, "
                             f"got {self.rate_hz}")
        if type(self.latency_ns) is not int or self.latency_ns < 0:
            raise ValueError(f"sensor {self.name}: latency must be >= 0")
        if self.type == "gnss" and self.param("fix", "rtk_fixed") not in GNSS_FIX:
            raise ValueError(f"sensor {self.name}: params.fix must be one of {list(GNSS_FIX)}")
        if self.type == "joint_encoder" and self.param("joint") is None:
            raise ValueError(f"sensor {self.name}: joint_encoder needs params.joint")
        if self.type == "track_speed" and self.param("side") not in TRACK_SIDES:
            raise ValueError(f"sensor {self.name}: track_speed needs params.side in "
                             f"{TRACK_SIDES}")
        if self.type == "gnss_heading":
            self._check_baseline()
        if self.frame_id == self.mount.link and (
                any(v != 0.0 for v in self.mount.xyz)
                or tuple(self.mount.quat_xyzw) != (0.0, 0.0, 0.0, 1.0)):
            # a frame cannot be offset from itself (tf2 refuses self transforms); speed sensors
            # reported in the link's own frame (frame_id == mount.link) have the identity mount
            raise ValueError(f"sensor {self.name}: frame_id {self.frame_id!r} equals the mount "
                             "link, so the mount must be the identity (xyz 0, no rotation)")

    def _check_baseline(self) -> None:
        sec = self.param("secondary_xyz")
        if (not isinstance(sec, tuple) or len(sec) != 3
                or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                           and isfinite(v) for v in sec)):
            raise ValueError(f"sensor {self.name}: gnss_heading needs params.secondary_xyz "
                             "(a tuple of 3 finite numbers, secondary antenna on the mount "
                             f"link), got {sec!r}")
        b = tuple(float(sec[i]) - self.mount.xyz[i] for i in range(3))
        length = sum(v * v for v in b) ** 0.5
        if length < MIN_HEADING_BASELINE_M:
            raise ValueError(f"sensor {self.name}: baseline {length:.3f} m shorter than "
                             f"{MIN_HEADING_BASELINE_M} m")
        x, y, z, w = self.mount.quat_xyzw  # sensor x axis in the link frame
        ax = (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z), 2.0 * (x * z - w * y))
        dot = sum(ax[i] * b[i] for i in range(3)) / length
        if dot < cos(HEADING_AXIS_TOL_RAD):  # surveyed offsets are rarely exactly collinear
            raise ValueError(f"sensor {self.name}: the mount's x axis must point from the "
                             "primary (mount.xyz) to the secondary antenna (secondary_xyz); "
                             f"set mount rpy_deg / quat_xyzw accordingly (within "
                             f"{HEADING_AXIS_TOL_RAD} rad)")

    @property
    def supported(self) -> bool:
        return self.type in ENCODINGS

    def param(self, name: str, default: object = None) -> object:
        return dict(self.params).get(name, default)


@dataclass(frozen=True)
class Datum:
    """Geodetic coordinates of the simulator's map origin (ENU)."""
    lat_deg: float
    lon_deg: float
    alt_m: float

    def __post_init__(self) -> None:
        if not (-90 < self.lat_deg < 90 and -180 <= self.lon_deg <= 180
                and isfinite(self.alt_m)):
            raise ValueError("invalid datum")


@dataclass(frozen=True)
class SensorSuite:
    id: str
    version: str
    datum: Datum
    seed: int
    sensors: tuple[SensorSpec, ...]
    provisional: bool = True
    doc: str = ""
    sha256: str = ""
    # machine kind whose logical links / joints the mounts name: "wheel_loader" or a
    # site machine of coaria.machines.site_machine_io (checked by the loader and the backends)
    machine: str = "wheel_loader"

    def __post_init__(self) -> None:
        if not isinstance(self.machine, str) or not self.machine:
            raise ValueError("suite machine must be a non-empty string")
        names = [s.name for s in self.sensors]
        if len(set(names)) != len(names):
            raise ValueError(f"suite {self.full_id}: duplicate sensor names")
        if type(self.seed) is not int or self.seed < 0:
            raise ValueError(f"suite {self.full_id}: seed must be a non-negative integer")

    @property
    def full_id(self) -> str:
        return f"{self.id}/{self.version}"

    def mount_frames(self) -> tuple[SensorSpec, ...]:
        """Sensors whose mount is a static transform `mount.link -> frame_id` (/tf_static): the
        produced (supported) types except joint encoders, one per frame_id (first wins), and
        none whose frame_id is its mount link (identity: tf2 refuses self transforms)."""
        out, seen = [], set()
        for s in self.sensors:
            if (not s.supported or s.type == "joint_encoder" or s.frame_id in seen
                    or s.frame_id == s.mount.link):
                continue
            seen.add(s.frame_id)
            out.append(s)
        return tuple(out)

    def sensor(self, name: str) -> SensorSpec:
        for s in self.sensors:
            if s.name == name:
                return s
        raise KeyError(f"suite {self.full_id}: no sensor {name!r}")


@dataclass(frozen=True)
class SensorSetup:
    """What a receiver has to know about the sensors of one machine: calibration and rates, no
    simulated state. `cameras` and `lidars` by name without the prefix of the frame name
    ("camera_ego" -> "ego"), each with its static mount: "parent" (a link of the machine) and "T"
    (4x4 pose of the optical / LiDAR frame in it); a camera also with "K" (3x3 pinhole) and "res"
    (width, height)."""
    suite: SensorSuite | None = None
    cameras: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    camera_hz: int = 0
    lidars: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    lidar_hz: int = 0
    depth_cameras: tuple[str, ...] = ()  # those of `cameras` with a depth image after each image

    def __bool__(self) -> bool:
        return bool(self.suite or self.cameras or self.lidars)


__all__ = ["ENCODINGS", "GNSS_FIX", "HEADING_AXIS_TOL_RAD", "MIN_HEADING_BASELINE_M", "PAYLOAD_SIZE", "SENSOR_TYPES", "TRACK_SIDES", "UNSUPPORTED_ENCODING",
           "Datum", "MountPose", "Noise", "SensorSetup", "SensorSpec", "SensorSuite"]
