"""Sensor models: privileged simulator taps -> sensor payloads (simulator side).

Inputs are `SensorTaps` (world-frame link states, joint values, wheel surface speed) produced
by a backend's `sensor_taps()`; outputs are payload tuples as documented in
`coaria.core.sensors`, or None for a dropped sample. Noise uses `random.Random` seeded per
sensor and epoch by the sampler, so streams are reproducible. Every noise value is
PROVISIONAL. Pure Python.
"""
from __future__ import annotations

import math
import random
from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass, field

from coaria.core.contracts import Stamp
from coaria.core.sensors import GNSS_FIX, Datum, SensorSpec
from coaria.machine_io.sensors.geodesy import LocalTangentPlane

G_WORLD = (0.0, 0.0, -9.81)  # gravity, map frame (z up)

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # x, y, z, w


@dataclass(frozen=True)
class LinkState:
    pos: Vec3  # world (map ENU), m
    quat_xyzw: Quat  # world orientation
    lin_vel: Vec3  # world, m/s (of the link origin)
    ang_vel: Vec3  # world, rad/s


@dataclass(frozen=True)
class SensorTaps:
    """PRIVILEGED simulator state for sensor models and evaluation only (never for
    algorithms)."""
    stamp: Stamp
    links: Mapping[str, LinkState]  # logical link names
    joint_q: Mapping[str, float]
    joint_dq: Mapping[str, float]
    wheel_surface_speed: float  # mean surface speed of all wheels / tracks, m/s
    # crawler site machines: surface speed per track side ("left" / "right"), m/s;
    # empty for machines without tracks
    track_surface_speed: Mapping[str, float] = field(default_factory=dict)


def quat_mul(a: Quat, b: Quat) -> Quat:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def quat_conj(q: Quat) -> Quat:
    return (-q[0], -q[1], -q[2], q[3])


def rotate(q: Quat, v: Vec3) -> Vec3:
    """v rotated by q (body -> world for a body orientation q)."""
    x, y, z, w = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz,
            v[2] + w * tz + x * ty - y * tx)


def cross(a: Vec3, b: Vec3) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def quat_from_yaw(yaw: float) -> Quat:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class _Model:
    def __init__(self, spec: SensorSpec, datum: Datum, rng: random.Random) -> None:
        self.spec, self.datum, self.rng = spec, datum, rng
        self.dt = 1.0 / spec.rate_hz

    def dropped(self, stamp: Stamp) -> bool:
        n = self.spec.noise
        drop = self.rng.random() < n.dropout_p if n.dropout_p > 0 else False
        return drop or any(a <= stamp.ns < b for a, b in n.outages_ns)

    def link(self, taps: SensorTaps) -> LinkState:
        try:
            return taps.links[self.spec.mount.link]
        except KeyError:
            raise ValueError(f"sensor {self.spec.name}: link {self.spec.mount.link!r} not "
                             "provided by the backend") from None

    def gauss(self, std: float) -> float:
        return self.rng.gauss(0.0, std) if std > 0 else 0.0

    def sample(self, taps: SensorTaps) -> tuple[float, ...] | None:
        raise NotImplementedError


class GnssModel(_Model):
    """Antenna position + white noise + bias random walk (per ENU axis). No heading."""

    def __init__(self, spec, datum, rng) -> None:
        super().__init__(spec, datum, rng)
        self.ltp = LocalTangentPlane(datum)
        n = spec.noise
        self.std = (tuple(n.std) + (0.0, 0.0, 0.0))[:3]
        self.brw = (tuple(n.bias_rw) + (0.0, 0.0, 0.0))[:3]
        self.bias = [0.0, 0.0, 0.0]
        self.fix = float(GNSS_FIX[str(spec.param("fix", "rtk_fixed"))])

    def sample(self, taps: SensorTaps) -> tuple[float, ...] | None:
        lk = self.link(taps)
        noise = [self.gauss(s) for s in self.std]  # drawn before the dropout decision so the
        dropped = self.dropped(taps.stamp)  # noise stream does not depend on dropouts
        for i in range(3):
            self.bias[i] += self.gauss(self.brw[i] * math.sqrt(self.dt))
        if dropped:
            return None
        off = rotate(lk.quat_xyzw, self.spec.mount.xyz)
        e, n, u = (lk.pos[i] + off[i] + self.bias[i] + noise[i] for i in range(3))
        lat, lon, alt = self.ltp.enu_to_lla(e, n, u)
        se, sn, su = self.std
        return (lat, lon, alt, self.fix, se * se, sn * sn, su * su)


class GnssHeadingModel(_Model):
    """Dual-antenna heading: both antenna positions on the mount link, each with
    white noise + bias random walk per ENU axis (relative, moving-baseline RTK); yaw / pitch
    of the measured baseline primary -> secondary (= the sensor frame's x axis). Variances from
    the per-antenna std and the measured baseline (first order); the bias random walk is not
    included (as in GnssModel)."""

    def __init__(self, spec, datum, rng) -> None:
        super().__init__(spec, datum, rng)
        n = spec.noise
        self.std = (tuple(n.std) + (0.0, 0.0, 0.0))[:3]
        self.brw = (tuple(n.bias_rw) + (0.0, 0.0, 0.0))[:3]
        self.bias = ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
        self.secondary = tuple(float(v) for v in spec.param("secondary_xyz"))

    def sample(self, taps: SensorTaps) -> tuple[float, ...] | None:
        lk = self.link(taps)
        noise = [[self.gauss(s) for s in self.std] for _ in range(2)]  # before the dropout
        dropped = self.dropped(taps.stamp)
        for a in range(2):
            for i in range(3):
                self.bias[a][i] += self.gauss(self.brw[i] * math.sqrt(self.dt))
        if dropped:
            return None
        r1 = rotate(lk.quat_xyzw, self.spec.mount.xyz)
        r2 = rotate(lk.quat_xyzw, self.secondary)
        b = [r2[i] + noise[1][i] + self.bias[1][i] - r1[i] - noise[0][i] - self.bias[0][i]
             for i in range(3)]
        lh = math.hypot(b[0], b[1])
        length = math.hypot(lh, b[2])
        yaw = math.atan2(b[1], b[0])
        pitch = -math.atan2(b[2], lh)  # REP-103: rotation about y, x axis down = +
        se2, sn2, su2 = (s * s for s in self.std)
        sy, cy = math.sin(yaw), math.cos(yaw)
        sp, cp = math.sin(pitch), math.cos(pitch)
        var_yaw = 2.0 * (se2 * sy * sy + sn2 * cy * cy) / max(lh, 1e-9) ** 2
        var_along = se2 * cy * cy + sn2 * sy * sy
        var_pitch = 2.0 * (su2 * cp * cp + var_along * sp * sp) / length ** 2
        return (yaw, pitch, var_yaw, var_pitch)


class GnssVelocityModel(_Model):
    """Velocity of the antenna point (link velocity + w x r) in the map ENU axes, white noise +
    bias random walk per axis. Instantaneous at the acquisition tick. Reported
    variances are std**2 only (bias random walk not included, as in GnssModel)."""

    def __init__(self, spec, datum, rng) -> None:
        super().__init__(spec, datum, rng)
        n = spec.noise
        self.std = (tuple(n.std) + (0.0, 0.0, 0.0))[:3]
        self.brw = (tuple(n.bias_rw) + (0.0, 0.0, 0.0))[:3]
        self.bias = [0.0, 0.0, 0.0]

    def sample(self, taps: SensorTaps) -> tuple[float, ...] | None:
        lk = self.link(taps)
        noise = [self.gauss(s) for s in self.std]
        dropped = self.dropped(taps.stamp)
        for i in range(3):
            self.bias[i] += self.gauss(self.brw[i] * math.sqrt(self.dt))
        if dropped:
            return None
        r = rotate(lk.quat_xyzw, self.spec.mount.xyz)
        wr = cross(lk.ang_vel, r)
        v = tuple(lk.lin_vel[i] + wr[i] + self.bias[i] + noise[i] for i in range(3))
        se, sn, su = self.std
        return (*v, se * se, sn * sn, su * su)


class ImuModel(_Model):
    """Gyro (rad/s) and specific force (m/s^2) in the sensor frame; orientation optional."""

    def __init__(self, spec, datum, rng) -> None:
        super().__init__(spec, datum, rng)
        n = spec.noise
        self.g_std, self.a_std = n.get("gyro_std"), n.get("accel_std")
        self.g_rw, self.a_rw = n.get("gyro_bias_rw"), n.get("accel_bias_rw")
        self.o_std = n.get("orientation_std")
        self.g_bias = [0.0, 0.0, 0.0]
        self.a_bias = [0.0, 0.0, 0.0]
        self.orientation = bool(spec.param("orientation", False))
        self.avg: deque[Vec3] = deque(maxlen=max(1, int(spec.param("accel_lowpass_samples", 1))))
        self.prev: tuple[int, Vec3] | None = None  # (stamp ns, mount-point velocity)

    def sample(self, taps: SensorTaps) -> tuple[float, ...] | None:
        lk = self.link(taps)
        r = rotate(lk.quat_xyzw, self.spec.mount.xyz)
        v_mount = tuple(lk.lin_vel[i] + cross(lk.ang_vel, r)[i] for i in range(3))
        if self.prev is None or taps.stamp.ns <= self.prev[0]:
            acc = (0.0, 0.0, 0.0)
        else:
            dt = (taps.stamp.ns - self.prev[0]) / 1e9
            acc = tuple((v_mount[i] - self.prev[1][i]) / dt for i in range(3))
        self.prev = (taps.stamp.ns, v_mount)
        f_world = tuple(acc[i] - G_WORLD[i] for i in range(3))
        q_s = quat_mul(lk.quat_xyzw, self.spec.mount.quat_xyzw)  # sensor -> world
        qi = quat_conj(q_s)
        gyro = rotate(qi, lk.ang_vel)
        f = rotate(qi, f_world)
        self.avg.append(f)
        f = tuple(sum(a[i] for a in self.avg) / len(self.avg) for i in range(3))
        gn = [self.gauss(self.g_std) for _ in range(3)]
        an = [self.gauss(self.a_std) for _ in range(3)]
        sq = math.sqrt(self.dt)
        for i in range(3):
            self.g_bias[i] += self.gauss(self.g_rw * sq)
            self.a_bias[i] += self.gauss(self.a_rw * sq)
        q = (0.0, 0.0, 0.0, 0.0)
        if self.orientation:
            q = q_s
            if self.o_std > 0:
                dq = (self.gauss(self.o_std) / 2, self.gauss(self.o_std) / 2,
                      self.gauss(self.o_std) / 2, 1.0)
                nq = math.sqrt(sum(c * c for c in dq))
                q = quat_mul(q, tuple(c / nq for c in dq))
        if self.dropped(taps.stamp):
            return None
        return (*q, *(gyro[i] + self.g_bias[i] + gn[i] for i in range(3)),
                *(f[i] + self.a_bias[i] + an[i] for i in range(3)))


class JointEncoderModel(_Model):
    def __init__(self, spec, datum, rng) -> None:
        super().__init__(spec, datum, rng)
        self.joint = str(spec.param("joint"))
        self.std = spec.noise.std[0] if spec.noise.std else 0.0
        self.q = spec.noise.quantum

    def sample(self, taps: SensorTaps) -> tuple[float, ...] | None:
        try:
            v = taps.joint_q[self.joint]
        except KeyError:
            raise ValueError(f"sensor {self.spec.name}: joint {self.joint!r} not provided by "
                             "the backend") from None
        v += self.gauss(self.std)
        if self.q > 0:
            v = round(v / self.q) * self.q
        if self.dropped(taps.stamp):
            return None
        return (v,)


class WheelSpeedModel(_Model):
    def __init__(self, spec, datum, rng) -> None:
        super().__init__(spec, datum, rng)
        self.std = spec.noise.std[0] if spec.noise.std else 0.0
        self.scale = 1.0 + spec.noise.scale_error
        self.q = spec.noise.quantum

    def sample(self, taps: SensorTaps) -> tuple[float, ...] | None:
        v = taps.wheel_surface_speed * self.scale + self.gauss(self.std)
        if self.q > 0:
            v = round(v / self.q) * self.q
        if self.dropped(taps.stamp):
            return None
        return (v,)


class TrackSpeedModel(_Model):
    """Surface speed of one track (`params.side`): as WheelSpeedModel (scale error,
    white noise, quantum) on `SensorTaps.track_surface_speed[side]`."""

    def __init__(self, spec, datum, rng) -> None:
        super().__init__(spec, datum, rng)
        self.side = str(spec.param("side"))
        self.std = spec.noise.std[0] if spec.noise.std else 0.0
        self.scale = 1.0 + spec.noise.scale_error
        self.q = spec.noise.quantum

    def sample(self, taps: SensorTaps) -> tuple[float, ...] | None:
        try:
            v = taps.track_surface_speed[self.side]
        except KeyError:
            raise ValueError(f"sensor {self.spec.name}: track side {self.side!r} not provided "
                             "by the backend") from None
        v = v * self.scale + self.gauss(self.std)
        if self.q > 0:
            v = round(v / self.q) * self.q
        if self.dropped(taps.stamp):
            return None
        return (v,)


MODELS = {"gnss": GnssModel, "imu": ImuModel, "joint_encoder": JointEncoderModel,
          "wheel_speed": WheelSpeedModel, "gnss_heading": GnssHeadingModel,
          "gnss_velocity": GnssVelocityModel, "track_speed": TrackSpeedModel}


__all__ = ["G_WORLD", "MODELS", "GnssHeadingModel", "GnssModel", "GnssVelocityModel", "ImuModel", "JointEncoderModel", "LinkState",
           "SensorTaps", "TrackSpeedModel", "WheelSpeedModel", "cross", "quat_conj", "quat_from_yaw", "quat_mul",
           "rotate"]
