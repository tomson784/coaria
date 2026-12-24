"""Algorithm-side sample: GNSS localisation + pure pursuit -> intent.

A REPLACEABLE example of "each user's own algorithm". It consumes only the contract:
`Observation.sensors` (two GNSS antennas, a yaw-rate IMU, the articulation encoder, a speed
source) and `Observation.machine` (RAW outputs), plus the published mounts / datum of the
sensor suite. No simulator internals, no ground truth.

Localisation: the rear-axle pose at each GNSS acquisition time is solved exactly from the two
antenna positions and the articulation angle (front antenna on the front body); between and
after fixes (GNSS latency) the pose is dead-reckoned with the IMU yaw rate and the measured
speed. The dead-reckoned state is carried forward step by step (bounded buffers, any outage
length); a new fix re-integrates only the samples after that fix's acquisition time (buffers
keep `HISTORY_S` of samples, more than the GNSS latency). Simplifications of the sample: the
IMU must be mounted on rear_body without rotation (its z = body z); the antenna heights are
ignored under pitch / roll (2-D solve). Pure Python; parameters are provisional.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from coaria.control.path_following import PathFollowerParams, Pose2D, PurePursuit, wrap_angle
from coaria.core.contracts import Observation
from coaria.core.machine import MachineCommand, MachineSchema
from coaria.core.sensors import Datum, SensorSuite
from coaria.machine_io.sensors.geodesy import LocalTangentPlane
from coaria.machines.wheel_loader_io import INTENT_SCHEMA, ArticulatedGeometry


@dataclass(frozen=True)
class GnssLocalizerConfig:
    datum: Datum
    rear_antenna: str
    front_antenna: str
    rear_mount_xy: tuple[float, float]  # rear-body frame (origin: rear axle)
    front_mount_xy: tuple[float, float]  # front-body frame (origin: hinge)
    articulation_sensor: str
    imu: str
    speed: str  # "sensor:<wheel speed sensor>" or "output:<raw output>"

    @classmethod
    def from_suite(cls, suite: SensorSuite, *, rear_antenna: str = "gnss_rear",
                   front_antenna: str = "gnss_front", imu: str = "imu_rear",
                   articulation_sensor: str = "articulation_encoder",
                   speed: str = "sensor:wheel_speed") -> GnssLocalizerConfig:
        r, f = suite.sensor(rear_antenna), suite.sensor(front_antenna)
        if r.mount.link != "rear_body" or f.mount.link != "front_body":
            raise ValueError("the sample expects the rear antenna on rear_body and the front "
                             "antenna on front_body")
        m = suite.sensor(imu).mount
        qx, qy, qz, qw = m.quat_xyzw
        if m.link != "rear_body" or max(abs(qx), abs(qy), abs(qz)) > 1e-9 or abs(qw) < 1.0 - 1e-9:
            raise ValueError(f"the sample uses IMU {imu} z as the rear-body yaw rate: it must be "
                             "on rear_body without rotation (write your own localizer otherwise)")
        return cls(suite.datum, rear_antenna, front_antenna, r.mount.xyz[:2], f.mount.xyz[:2],
                   articulation_sensor, imu, speed)


class GnssLocalizer:
    HISTORY_S = 2.0  # sample history for re-integration after a (late) fix

    def __init__(self, cfg: GnssLocalizerConfig, geometry: ArticulatedGeometry,
                 raw: MachineSchema | None = None) -> None:
        self.cfg, self.g, self.raw = cfg, geometry, raw
        self.ltp = LocalTangentPlane(cfg.datum)
        self.reset()

    def reset(self) -> None:
        self.epoch: int | None = None
        self.fixes: dict[int, dict[str, tuple[float, float]]] = {}
        self.art: deque[tuple[int, float]] = deque()
        self.rates: deque[tuple[int, float]] = deque()
        self.speeds: deque[tuple[int, float]] = deque()
        self.anchor: tuple[int, float, float, float] | None = None  # t, x, y, yaw (last fix)
        self.dr: tuple[int, float, float, float] | None = None  # dead-reckoned state

    @staticmethod
    def _at(buf, t: int, default: float = 0.0) -> float:
        best = default
        for ts, v in buf:
            if ts <= t:
                best = v
            else:
                break
        return best

    @staticmethod
    def _prune(buf: deque, cutoff: int) -> None:
        """Drop samples older than cutoff, keeping the newest one at or before it (the value
        in effect at the cutoff)."""
        while len(buf) >= 2 and buf[1][0] <= cutoff:
            buf.popleft()

    def update(self, obs: Observation) -> Pose2D | None:
        if obs.stamp.epoch != self.epoch:
            self.reset()
            self.epoch = obs.stamp.epoch
        c = self.cfg
        kind, _, ref = c.speed.partition(":")
        new: dict[str, list] = {"art": [], "rates": [], "speeds": []}
        for f in sorted(obs.sensors, key=lambda f: f.stamp.ns):
            if f.stamp.epoch != self.epoch:
                continue
            if f.name in (c.rear_antenna, c.front_antenna):
                if f.payload[3] <= 0:  # no fix
                    continue
                e, n, _ = self.ltp.lla_to_enu(f.payload[0], f.payload[1], f.payload[2])
                self.fixes.setdefault(f.stamp.ns, {})[f.name] = (e, n)
            elif f.name == c.articulation_sensor:
                new["art"].append((f.stamp.ns, f.payload[0]))
            elif f.name == c.imu:
                new["rates"].append((f.stamp.ns, f.payload[6]))  # wz (sensor z = body z)
            elif kind == "sensor" and f.name == ref:
                new["speeds"].append((f.stamp.ns, f.payload[0]))
        if kind == "output" and obs.machine is not None and self.raw is not None:
            v = obs.machine.values[self.raw.output_index(ref)]
            new["speeds"].append((obs.stamp.ns, float(v)))
        for key, items in new.items():
            buf = getattr(self, key)
            for ts, v in items:
                if not buf or ts >= buf[-1][0]:  # keep time order; late duplicates ignored
                    buf.append((ts, v))
        fixed = False
        for t in sorted(self.fixes):
            pair = self.fixes[t]
            if c.rear_antenna in pair and c.front_antenna in pair:
                self.anchor = (t, *self._solve(pair[c.rear_antenna], pair[c.front_antenna],
                                               self._at(self.art, t)))
                fixed = True
                for old in [k for k in self.fixes if k <= t]:
                    del self.fixes[old]
        t_now = obs.stamp.ns
        if fixed:  # re-integrate from the new fix over the buffered samples
            self.dr = self._integrate(self.anchor, t_now)
        elif self.dr is not None:
            self.dr = self._integrate(self.dr, t_now)
        cutoff = t_now - round(self.HISTORY_S * 1e9)
        for old in [k for k in self.fixes if k < cutoff]:  # single-antenna leftovers
            del self.fixes[old]
        for buf in (self.art, self.rates, self.speeds):
            self._prune(buf, cutoff)
        if self.dr is None:
            return None
        return Pose2D(self.dr[1], self.dr[2], wrap_angle(self.dr[3]))

    def _integrate(self, state: tuple[int, float, float, float], t_now: int
                   ) -> tuple[int, float, float, float]:
        t, x, y, yaw = state
        for ts, w in self.rates:
            if ts <= t:
                continue
            if ts > t_now:
                break
            dt = (ts - t) / 1e9
            v = self._at(self.speeds, ts)
            mid = yaw + 0.5 * w * dt
            x += v * math.cos(mid) * dt
            y += v * math.sin(mid) * dt
            yaw += w * dt
            t = ts
        return (t, x, y, yaw)

    def _solve(self, pr, pf, gamma: float) -> tuple[float, float, float]:
        (mrx, mry), (mfx, mfy) = self.cfg.rear_mount_xy, self.cfg.front_mount_xy
        cg, sg = math.cos(gamma), math.sin(gamma)
        bx = self.g.rear_axle_to_hinge_m - mrx + cg * mfx - sg * mfy
        by = -mry + sg * mfx + cg * mfy
        yaw = math.atan2(pf[1] - pr[1], pf[0] - pr[0]) - math.atan2(by, bx)
        cy, sy = math.cos(yaw), math.sin(yaw)
        x = pr[0] - (cy * mrx - sy * mry)
        y = pr[1] - (sy * mrx + cy * mry)
        return x, y, wrap_angle(yaw)

class GnssPathFollowerPolicy:
    """`IntentPolicy`: GnssLocalizer -> PurePursuit (articulated) -> wheel_loader_intent."""

    def __init__(self, waypoints, localizer: GnssLocalizer, command_period_ns: int,
                 ttl_periods: int = 3, params: PathFollowerParams | None = None) -> None:
        self.loc = localizer
        self.pp = PurePursuit(waypoints, params or PathFollowerParams.articulated_loader())
        self.period_ns, self.ttl_ns = command_period_ns, ttl_periods * command_period_ns
        self.reset()

    def reset(self) -> None:
        self.loc.reset()
        self.pp.reset()
        self.sequence = -1
        self.epoch: int | None = None
        self.last_pose: Pose2D | None = None
        self.last_cmd = None

    def act(self, obs: Observation) -> MachineCommand | None:
        if obs.stamp.epoch != self.epoch:
            self.epoch, self.sequence = obs.stamp.epoch, -1
            self.pp.reset()
        pose = self.loc.update(obs)
        self.last_pose = pose
        if pose is None:
            return None  # no localisation yet: the controller holds
        cmd = self.pp.update(pose, self.period_ns / 1e9)
        self.last_cmd = cmd
        v, w = (0.0, 0.0) if cmd.done else (cmd.linear, cmd.angular)
        self.sequence += 1
        return INTENT_SCHEMA.command(obs.stamp, obs.stamp.ns + self.ttl_ns, self.sequence,
                                     vehicle_velocity=v, yaw_rate=w)


__all__ = ["GnssLocalizer", "GnssLocalizerConfig", "GnssPathFollowerPolicy"]
