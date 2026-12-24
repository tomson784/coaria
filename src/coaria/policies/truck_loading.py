"""Scripted truck loading with a wheel loader (V-pattern): dig -> reverse turn -> drive to the
truck side -> raise -> dump over the bed -> back off -> reverse turn -> back to the pile.

Inputs are only the contract Observation (forward speed, articulation, boom, bucket angles),
the machine geometry (URDF) and the site layout known before the work starts (start pose,
dig line, truck pose and bed size), like an operator's site plan. The machine position is
dead-reckoned from speed and articulation with the articulated-vehicle kinematics (no GNSS,
no simulator ground truth). Parameters are provisional and scenario-specific.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from coaria.core.contracts import Action, Observation
from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD
from coaria.robots.dump_truck import CAD_TRUCK, DumpTruckSpec
from coaria.robots.kinematics import URDFKinematics
from coaria.robots.wheel_loader import WheelLoaderSpec
from coaria.robots.wheel_suspension import wheel_mount


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class LoaderGeometry:
    """Planar geometry of an articulated loader (from the URDF; rear axle = reference)."""
    base_to_rear_axle: float  # x of the rear axle in the rear-body (base) frame
    rear_axle_to_hitch: float  # Lr
    hitch_to_front_axle: float  # Lf
    tyre_radius: float
    edge_reach_dump: float  # horizontal distance front axle -> cutting edge in the dump pose
    bucket_bottom_dump: float  # lowest bucket point above ground in the dump pose
    edge_reach_low: float | None = None  # front axle -> edge with the boom and bucket at 0

    @staticmethod
    def from_spec(spec: WheelLoaderSpec, urdf: Path, dump_boom: float,
                  dump_rel: float) -> LoaderGeometry:
        k = URDFKinematics(urdf)
        hitch = k.joints[spec.steer_joint].origin[:3, 3]
        rear = wheel_mount(k, spec.wheel_joints[0])[:3, 3]
        front = wheel_mount(k, spec.wheel_joints[2])[:3, 3]  # in the front-body frame
        lo, hi = k.limits(spec.bucket_joint)
        q = {spec.boom_joint: dump_boom,
             spec.bucket_joint: float(np.clip(dump_rel - dump_boom, lo, hi))}
        base = np.eye(4)
        base[2, 3] = spec.wheel_radius
        T = k.link_transform(spec.bucket_link, q, base)
        b = spec.bucket
        e = T[:3, :3] @ np.array([b.edge_xz[0], 0.0, b.edge_xz[1]]) + T[:3, 3]
        prof = np.array([T[:3, :3] @ np.array([x, 0.0, z]) + T[:3, 3] for x, z in b.profile_xz])
        T0 = k.link_transform(spec.bucket_link, {spec.boom_joint: 0.0, spec.bucket_joint: 0.0},
                              base)
        e0 = T0[:3, :3] @ np.array([b.edge_xz[0], 0.0, b.edge_xz[1]]) + T0[:3, 3]
        return LoaderGeometry(float(rear[0]), float(hitch[0] - rear[0]), float(front[0]),
                              spec.wheel_radius, float(e[0] - hitch[0] - front[0]),
                              float(prof[:, 2].min()), float(e0[0] - hitch[0] - front[0]))


@dataclass
class LoadingParams:
    dig_boom: float = 0.04
    attack: float = 0.06
    approach_speed: float = 1.2
    dig_end_x: float = 6.0  # m, rear-axle x where crowding starts at the latest (pile layout)
    stall_speed: float = 0.25
    stall_time: float = 0.8
    crowd_speed: float = 0.8
    crowd_boom_rate: float = 0.12
    crowd_bucket_rate: float = 0.35
    crowd_max_time: float = 4.0
    curl_rel: float = 0.8
    carry_boom: float = 0.35
    turn_steer: float = 0.5  # rad articulation for the reversing legs of the V
    breakout: float = 1.0  # m reversed straight before articulating (bucket out of the pile)
    reverse_speed: float = -1.5
    turn_heading: float = math.radians(-50)  # rear-body heading that ends the first reverse leg
    return_heading: float = math.radians(-15)  # heading that ends the reverse leg after dumping
    drive_speed: float = 1.2
    lookahead: float = 2.5  # m, line following
    dump_boom: float = 1.45
    dump_rel: float = -0.9
    dump_time: float = 3.0
    side_gap: float = 0.35  # m, front tyre to the truck side at the dump stop
    bed_x_targets: tuple[float, ...] = (0.9, -0.9)  # truck-frame x of each pass
    backoff: float = 2.5
    dig_line_ys: tuple[float, ...] = (0.0, 1.2, -1.2)  # dig line of each pass (fresh face)
    dig_heading: float = 0.0
    start_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)  # rear axle x, y, yaw
    # dead-reckoning calibration: measured yaw change / kinematic model (tyre slip, understeer).
    # 0.94 from a crushed-stone run of an earlier wheel-loader model (2026-12-04, sim ground
    # truth; the per-turn values are not published)
    yaw_rate_scale: float = 0.94
    truck_pose: tuple[float, float, float] = (3.0, -8.5, 0.0)
    truck: DumpTruckSpec = CAD_TRUCK  # frozen: shared default is safe
    # safety net: every phase ends at the latest after this many seconds, not counting
    # the wait for the truck (`truck_ready`); about 3x the longest phase of today's runs
    # (to_truck, 10.8 s), so it does not change them. None: no timeout.
    phase_timeout: float | None = 30.0


class TruckLoadingPolicy:
    def __init__(self, period_ns: int, geom: LoaderGeometry, params: LoadingParams) -> None:
        self.period_ns = period_ns
        self.g = geom
        self.p = params
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        self.sequence = 0
        self.phase = "prepare"
        self.phase_t = 0.0
        self.odom = 0.0
        self.stall_t = 0.0
        self.pass_k = 0
        self.x, self.y, self.th = self.p.start_pose
        self._gamma_prev: float | None = None
        self._last_ns: int | None = None
        self.log: list[tuple[float, str]] = []
        self.timeouts: list[tuple[float, str]] = []  # (time, phase that timed out)
        self.wait_t = 0.0  # time of the current phase spent waiting for the truck
        self.goal = None
        # dispatch signal (truck parked at truck_pose, e.g. from a fleet coordinator): the
        # loader stops short of the truck until it is True
        self.truck_ready = True

    def _goto(self, phase: str, t: float) -> None:
        self.phase, self.phase_t = phase, 0.0
        self.odom = 0.0
        self.stall_t = 0.0
        self.wait_t = 0.0
        self.log.append((round(t, 2), phase))

    def _late(self, t: float) -> bool:
        """The current phase ran longer than `phase_timeout` (waits for the truck excluded;
        recorded when it fires)."""
        lim = self.p.phase_timeout
        if lim is None or self.phase_t - self.wait_t <= lim:
            return False
        self.timeouts.append((round(t, 2), self.phase))
        return True

    @staticmethod
    def _p(target: float, q: float, k: float = 2.0, lim: float = 1.0) -> float:
        return max(-lim, min(lim, k * (target - q)))

    def _odometry(self, v: float, gamma: float, dt: float) -> None:
        g = self.g
        gd = 0.0 if self._gamma_prev is None or dt <= 0 else (gamma - self._gamma_prev) / dt
        self._gamma_prev = gamma
        if dt <= 0:
            return
        w = (v * math.sin(gamma) - g.hitch_to_front_axle * gd) / \
            (g.rear_axle_to_hitch * math.cos(gamma) + g.hitch_to_front_axle)
        w *= self.p.yaw_rate_scale
        th_mid = self.th + 0.5 * w * dt
        self.x += v * math.cos(th_mid) * dt
        self.y += v * math.sin(th_mid) * dt
        self.th = _wrap(self.th + w * dt)

    def pose(self) -> tuple[float, float, float]:
        """Dead-reckoned rear-axle pose (x, y, yaw)."""
        return self.x, self.y, self.th

    def front_axle(self, gamma: float) -> np.ndarray:
        g = self.g
        h = np.array([self.x, self.y]) + g.rear_axle_to_hitch * np.array(
            [math.cos(self.th), math.sin(self.th)])
        return h + g.hitch_to_front_axle * np.array([math.cos(self.th + gamma),
                                                     math.sin(self.th + gamma)])

    # ------------------------------------------------------------------ geometry of the plan
    def dump_goal(self, k: int) -> tuple[np.ndarray, float]:
        """Rear-axle goal and heading for pass k: straight, perpendicular to the truck's left
        side, front tyre `side_gap` from the side, bucket over bed x target k."""
        p, g, tr = self.p, self.g, self.p.truck
        tx, ty, tyaw = p.truck_pose
        heading = _wrap(tyaw - math.pi / 2)
        d = np.array([math.cos(heading), math.sin(heading)])
        xt = p.bed_x_targets[k % len(p.bed_x_targets)]
        side = np.array([tx, ty]) + np.array([[math.cos(tyaw), -math.sin(tyaw)],
                                              [math.sin(tyaw), math.cos(tyaw)]]) @ np.array(
            [xt, tr.outer_half_width])
        front_axle = side - (p.side_gap + g.tyre_radius) * d
        rear = front_axle - (g.rear_axle_to_hitch + g.hitch_to_front_axle) * d
        return rear, heading

    def edge_target_in_bed(self, k: int) -> np.ndarray:
        """Truck-frame (x, y) where the edge is expected at the dump stop (for reporting)."""
        p, g = self.p, self.g
        y = p.truck.outer_half_width + p.side_gap + g.tyre_radius - g.edge_reach_dump
        return np.array([p.bed_x_targets[k % len(p.bed_x_targets)], y])

    def _follow(self, gamma: float, point: np.ndarray,
                heading: float) -> tuple[float, float, float]:
        """Forward line following (line through `point` along `heading`): returns the
        articulation command, the remaining distance of the rear axle to `point` and the
        lateral offset of the front axle from the line."""
        d = np.array([math.cos(heading), math.sin(heading)])
        n = np.array([-d[1], d[0]])
        f = self.front_axle(gamma)
        e_lat = float((f - point) @ n)
        th_des = heading - math.atan2(e_lat, self.p.lookahead)
        th_front = self.th + gamma
        steer = gamma + 1.2 * _wrap(th_des - th_front)
        s_rem = float((point - np.array([self.x, self.y])) @ d)
        return max(-ARTICULATION_LIMIT_RAD, min(ARTICULATION_LIMIT_RAD, steer)), s_rem, e_lat

    # ------------------------------------------------------------------ control
    def act(self, obs: Observation) -> Action:
        p = self.p
        s = obs.state
        t = obs.stamp.ns / 1e9
        dt = 0.0 if self._last_ns is None else (obs.stamp.ns - self._last_ns) / 1e9
        self._last_ns = obs.stamp.ns
        self.phase_t += dt
        self.odom += s.vehicle_velocity * dt
        self._odometry(s.vehicle_velocity, s.articulation_angle, dt)
        rel = s.boom_angle + s.bucket_angle
        v = 0.0
        steer = s.articulation_angle
        carry_bucket = self._p(p.curl_rel - s.boom_angle, s.bucket_angle, k=3.0)
        boom = self._p(p.carry_boom, s.boom_angle, lim=0.3)
        bucket = carry_bucket
        ph = self.phase
        dig_pt = np.array([0.0, p.dig_line_ys[self.pass_k % len(p.dig_line_ys)]])
        if ph == "prepare":
            steer = 0.0
            boom = self._p(p.dig_boom, s.boom_angle)
            bucket = self._p(-p.dig_boom - p.attack, s.bucket_angle)
            if (abs(s.boom_angle - p.dig_boom) < 0.02 and abs(rel + p.attack) < 0.03) \
                    or self._late(t):
                self._goto("approach", t)
        elif ph == "approach":
            steer, _, _ = self._follow(s.articulation_angle, dig_pt, p.dig_heading)
            low = abs(s.boom_angle - p.dig_boom) < 0.05
            v = p.approach_speed if low else 0.6
            boom = self._p(p.dig_boom, s.boom_angle)
            bucket = self._p(-p.attack - s.boom_angle, s.bucket_angle)
            moving_ok = s.vehicle_velocity > p.stall_speed or self.odom < 0.5
            self.stall_t = 0.0 if moving_ok else self.stall_t + dt
            if self.x >= p.dig_end_x or self.stall_t >= p.stall_time or self._late(t):
                self._goto("crowd", t)
        elif ph == "crowd":
            steer = 0.0
            v = p.crowd_speed
            boom = p.crowd_boom_rate
            bucket = p.crowd_bucket_rate
            if rel >= p.curl_rel * 0.7 or self.phase_t > p.crowd_max_time:
                self._goto("curl", t)
        elif ph == "curl":
            steer = 0.0
            if (rel >= p.curl_rel - 0.03 and s.boom_angle > p.carry_boom - 0.1) or self._late(t):
                self._goto("reverse_turn", t)
        elif ph == "reverse_turn":
            # back straight out of the pile first: articulating with the bucket held by the pile
            # swings the rear body (lateral slip; dead reckoning cannot see it)
            steer = p.turn_steer if -self.odom >= p.breakout else 0.0
            v = p.reverse_speed
            if self.th <= p.turn_heading or -self.odom > 9.0 or self._late(t):
                self._goto("to_truck", t)
                self.goal = self.dump_goal(self.pass_k)
        elif ph == "to_truck":
            point, heading = self.goal
            steer, s_rem, _ = self._follow(s.articulation_angle, point, heading)
            boom = self._p(p.dump_boom, s.boom_angle, lim=0.35)
            ready = s.boom_angle > p.dump_boom - 0.05
            v = min(p.drive_speed, 0.4 + 0.5 * max(s_rem, 0.0))
            if s_rem < 3.0 and not ready:
                v = 0.0  # wait for the boom before the bucket reaches the truck side
            if s_rem < 6.0 and not self.truck_ready:
                v = 0.0  # truck not in place yet
                self.wait_t += dt
            if s_rem <= 0.03 or self._late(t):
                self._goto("dump", t)
        elif ph == "dump":
            steer = 0.0
            boom = self._p(p.dump_boom, s.boom_angle)
            bucket = self._p(p.dump_rel - s.boom_angle, s.bucket_angle, k=1.5, lim=0.5)
            if self.phase_t > p.dump_time:
                self._goto("back_off", t)
        elif ph == "back_off":
            steer = 0.0
            v = -0.8
            # keep the boom up until the bucket is outside the truck side (longer-reach
            # machines need to back off further before lowering)
            g = self.g
            clear = max(1.5, g.edge_reach_dump - p.side_gap - g.tyre_radius + 0.5)
            low = g.edge_reach_dump if g.edge_reach_low is None else g.edge_reach_low
            boom = self._p(p.dump_boom, s.boom_angle) if -self.odom < clear else \
                self._p(p.carry_boom, s.boom_angle, lim=0.3)
            bucket = self._p(0.3 - s.boom_angle, s.bucket_angle, k=2.0, lim=0.6)
            last = self.pass_k + 1 >= len(p.bed_x_targets)
            need = max(p.backoff, clear + 0.5)
            if last:  # park lowers the bucket: end with the lowered edge 1 m outside the side
                need = max(need, low - p.side_gap - g.tyre_radius + 1.0)
            if -self.odom >= need or self._late(t):
                self.pass_k += 1
                self._goto("park" if last else "return_turn", t)
        elif ph == "return_turn":
            steer = -p.turn_steer
            v = p.reverse_speed if self.phase_t > 0.5 else 0.0
            if self.th >= p.return_heading or -self.odom > 9.0 or self._late(t):
                self._goto("prepare_dig", t)
        elif ph == "prepare_dig":
            # line up with the dig line with the bucket carried (a low bucket dragging on the
            # ground while articulating pins the front body and the machine skids sideways);
            # lower it only once straight on the line
            steer, _, e_lat = self._follow(s.articulation_angle, dig_pt, p.dig_heading)
            v = 1.0
            boom = self._p(p.carry_boom, s.boom_angle, lim=0.35)
            bucket = self._p(0.3 - s.boom_angle, s.bucket_angle)
            aligned = abs(_wrap(self.th - p.dig_heading)) < 0.06 and abs(e_lat) < 0.25 \
                and abs(s.articulation_angle) < 0.08
            if aligned or self.x >= p.dig_end_x - 3.0 or self._late(t):
                self._goto("approach", t)
        elif ph == "park":
            steer = 0.0
            boom = self._p(0.1, s.boom_angle, lim=0.3)
            bucket = self._p(0.0 - s.boom_angle, s.bucket_angle)
            if self.phase_t > 3.0:
                self._goto("done", t)
        else:
            steer = 0.0
            boom = self._p(0.1, s.boom_angle, lim=0.3)
            bucket = self._p(0.0 - s.boom_angle, s.bucket_angle)
        self.sequence += 1
        return Action(obs.stamp, obs.stamp.ns + self.period_ns + 1, self.sequence,
                      v, steer, boom, bucket)
