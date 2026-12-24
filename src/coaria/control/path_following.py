"""Path following: pure pursuit with a simple speed profile, output (v, yaw rate) = cmd_vel.

Used by the ext_topics sample nodes (coaria.adapters.ros2.ext_topics.samples) and testable without ROS.
Two vehicle types:

- crawler / skid steer (excavator, crawler dump): any curvature; the yaw rate is limited and,
  when the path point lies far to the side or behind, the vehicle turns in place first
  (`turn_in_place_angle`, with hysteresis).
- articulated (wheel loader): the curvature is limited by the minimum turning radius
  (`min_turn_radius` > 0) and the vehicle never turns in place. The machine side (bridge)
  turns (v, yaw rate) into an articulation angle; `articulation_for_curvature` gives the
  steady-state relation used by the kinematic test model.

Inputs are a pose (x, y, yaw) from the machine's localisation (external `global_pose` = GNSS
analogue, or `odom_pose`) and the time step. No ground truth is needed beyond what a real
machine reports. Parameters are provisional and not tuned on a real machine.

Pure Python (no NumPy, ROS, simulator): Core-safe.
"""
from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass


def wrap_angle(a: float) -> float:
    """Wrap to (-pi, pi]."""
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else min(v, hi)


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float  # rad, CCW positive (REP-103)


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


# ------------------------------------------------------------------ waypoints
def parse_waypoints(obj) -> list[tuple[float, float]]:
    """Waypoints from a CLI string "x,y;x,y", a list of [x, y] / {"x":, "y":}, or a mapping
    with a "waypoints" list (the YAML file layout of examples/ros2_ext_topics). At least two
    distinct points are needed."""
    if isinstance(obj, dict):
        obj = obj.get("waypoints")
    if isinstance(obj, str):
        obj = [p.split(",") for p in obj.replace(" ", "").split(";") if p]
    if not isinstance(obj, (list, tuple)):
        raise TypeError("waypoints must be a list or 'x,y;x,y'")
    pts: list[tuple[float, float]] = []
    for p in obj:
        if isinstance(p, dict):
            x, y = p["x"], p["y"]
        else:
            if len(p) < 2:
                raise ValueError(f"waypoint {p!r} needs x and y")
            x, y = p[0], p[1]
        pt = (float(x), float(y))
        if not all(math.isfinite(v) for v in pt):
            raise ValueError(f"waypoint {p!r} is not finite")
        if not pts or math.dist(pts[-1], pt) > 1e-6:  # drop repeated points
            pts.append(pt)
    if len(pts) < 2:
        raise ValueError("a path needs at least two distinct waypoints")
    return pts


def waypoints_from_start(points: Sequence[tuple[float, float]],
                         start: Pose2D) -> list[tuple[float, float]]:
    """Waypoints given in the machine frame at the start pose (x forward, y left) -> the
    frame of `start` (e.g. `global_pose` world). Lets one example file work for any start."""
    c, s = math.cos(start.yaw), math.sin(start.yaw)
    return [(start.x + c * x - s * y, start.y + s * x + c * y) for x, y in points]


class Path:
    """A polyline with cumulative arc length."""

    def __init__(self, points: Sequence[tuple[float, float]]) -> None:
        self.points = parse_waypoints(list(points))
        self.s = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.s.append(self.s[-1] + math.dist(a, b))

    @property
    def length(self) -> float:
        return self.s[-1]

    @property
    def goal(self) -> tuple[float, float]:
        return self.points[-1]

    def point_at(self, s: float) -> tuple[float, float]:
        s = clamp(s, 0.0, self.length)
        i = self.segment_at(s)
        (ax, ay), (bx, by) = self.points[i], self.points[i + 1]
        seg = self.s[i + 1] - self.s[i]
        t = 0.0 if seg <= 0 else (s - self.s[i]) / seg
        return ax + t * (bx - ax), ay + t * (by - ay)

    def segment_at(self, s: float) -> int:
        for i in range(len(self.points) - 1):
            if s <= self.s[i + 1]:
                return i
        return len(self.points) - 2

    def project(self, x: float, y: float, s_from: float = 0.0,
                s_window: float = math.inf) -> tuple[float, float]:
        """Closest point on the path within [s_from, s_from + s_window]: (arc length, signed
        lateral distance; left of the path positive)."""
        best = (math.inf, s_from, 0.0)
        for i in range(self.segment_at(s_from), len(self.points) - 1):
            if self.s[i] > s_from + s_window:
                break
            (ax, ay), (bx, by) = self.points[i], self.points[i + 1]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            t = clamp(((x - ax) * dx + (y - ay) * dy) / seg2, 0.0, 1.0)
            s = self.s[i] + t * math.sqrt(seg2)
            if s < s_from:  # never go back along the path
                t = (s_from - self.s[i]) / math.sqrt(seg2)
                s = s_from
            px, py = ax + t * dx, ay + t * dy
            d = math.hypot(x - px, y - py)
            if d < best[0]:
                lat = (dx * (y - ay) - dy * (x - ax)) / math.sqrt(seg2)
                best = (d, s, lat)
        return best[1], best[2]


# ------------------------------------------------------------------ parameters
@dataclass
class PathFollowerParams:
    cruise_speed: float = 1.0  # m/s
    min_speed: float = 0.15  # m/s; creep speed close to the goal (until reached)
    max_accel: float = 0.4  # m/s^2; ramp-up of the speed command
    max_decel: float = 0.3  # m/s^2; approach profile v = sqrt(2 a d) to the goal
    lookahead_base: float = 1.5  # m
    lookahead_gain: float = 1.0  # s; lookahead = base + gain * |v|
    lookahead_min: float = 1.0  # m
    lookahead_max: float = 5.0  # m
    max_yaw_rate: float = 0.35  # rad/s
    max_lateral_accel: float = 0.0  # m/s^2; 0 = off
    min_turn_radius: float = 0.0  # m; 0 = can turn in place (crawler), > 0 = articulated
    turn_in_place_angle: float = math.radians(60.0)  # crawler: start turning in place
    turn_in_place_exit: float = math.radians(15.0)  # crawler: resume driving
    heading_gain: float = 1.0  # 1/s; yaw rate per heading error while turning in place
    goal_tolerance: float = 0.5  # m

    def __post_init__(self) -> None:
        if self.cruise_speed <= 0 or self.max_accel <= 0 or self.max_decel <= 0:
            raise ValueError("cruise_speed, max_accel and max_decel must be positive")
        if not 0 <= self.min_speed <= self.cruise_speed:
            raise ValueError("min_speed must be in [0, cruise_speed]")
        if not 0 < self.lookahead_min <= self.lookahead_max:
            raise ValueError("need 0 < lookahead_min <= lookahead_max")
        if self.max_yaw_rate <= 0 or self.goal_tolerance <= 0 or self.min_turn_radius < 0:
            raise ValueError("max_yaw_rate and goal_tolerance must be positive, "
                             "min_turn_radius non-negative")

    @property
    def articulated(self) -> bool:
        return self.min_turn_radius > 0

    @classmethod
    def crawler(cls, **kw) -> PathFollowerParams:
        """Defaults for the site excavator (max 1.0 m/s, 0.4 rad/s in site_machines)."""
        base = {"cruise_speed": 0.8, "max_yaw_rate": 0.3, "min_turn_radius": 0.0}
        base.update(kw)
        return cls(**base)

    @classmethod
    def articulated_loader(cls, **kw) -> PathFollowerParams:
        """Defaults for an articulated loader (cad_wl): min radius 5 m (steady state 4.53 m at
        the rear axle for 40 deg articulation; margin added)."""
        base = {"cruise_speed": 1.5, "max_yaw_rate": 0.4, "min_turn_radius": 5.0,
                    "lookahead_base": 2.5, "lookahead_min": 2.0, "lookahead_max": 6.0,
                    "goal_tolerance": 0.8, "max_lateral_accel": 0.5}
        base.update(kw)
        return cls(**base)


@dataclass(frozen=True)
class PathCommand:
    linear: float  # m/s (cmd_vel linear.x)
    angular: float  # rad/s (cmd_vel angular.z, CCW positive)
    mode: str  # "track", "rotate", "done"
    curvature: float  # 1/m commanded
    target: tuple[float, float]  # lookahead point
    cross_track: float  # m, left of the path positive
    remaining: float  # m to the goal (along the path, at least the straight distance)
    # done only: False when the run ended past the end of the path outside goal_tolerance
    within_tolerance: bool = True

    @property
    def done(self) -> bool:
        return self.mode == "done"


# ------------------------------------------------------------------ pure pursuit
class PurePursuit:
    """Pure pursuit on a polyline. Call `update(pose, dt)` at a fixed rate (e.g. 10 Hz)."""

    def __init__(self, waypoints, params: PathFollowerParams | None = None) -> None:
        self.path = waypoints if isinstance(waypoints, Path) else Path(parse_waypoints(waypoints))
        self.p = params or PathFollowerParams()
        self.reset()

    def reset(self) -> None:
        self.s = 0.0  # progress along the path (monotonic)
        self.v = 0.0  # last speed command
        self.rotating = False
        self.finished = False
        self.within_tolerance = True  # of the finished run

    def lookahead(self) -> float:
        p = self.p
        return clamp(p.lookahead_base + p.lookahead_gain * abs(self.v), p.lookahead_min,
                     p.lookahead_max)

    def _stop(self, target, lat, remaining) -> PathCommand:
        self.v = 0.0
        return PathCommand(0.0, 0.0, "done", 0.0, target, lat, remaining,
                           self.within_tolerance)

    def update(self, pose: Pose2D, dt: float) -> PathCommand:
        p, path = self.p, self.path
        gx, gy = path.goal
        if self.finished:
            return self._stop((gx, gy), 0.0, math.hypot(gx - pose.x, gy - pose.y))
        ld = self.lookahead()
        self.s, lat = path.project(pose.x, pose.y, self.s, s_window=2.0 * p.lookahead_max)
        d_goal = math.hypot(gx - pose.x, gy - pose.y)
        remaining = max(path.length - self.s, d_goal)
        # done: inside the tolerance, or past the end of the last segment close by (it cannot
        # come back without turning around; reported as outside the tolerance)
        ax, ay = path.points[-2]
        past_end = (pose.x - gx) * (gx - ax) + (pose.y - gy) * (gy - ay) >= 0.0
        if d_goal <= p.goal_tolerance or (past_end and d_goal <= p.lookahead_min):
            self.finished = True
            self.within_tolerance = d_goal <= p.goal_tolerance
            return self._stop((gx, gy), lat, d_goal)
        s_t = self.s + ld
        tx, ty = (gx, gy) if s_t >= path.length else path.point_at(s_t)
        # lookahead point in the vehicle frame
        c, sn = math.cos(pose.yaw), math.sin(pose.yaw)
        dx, dy = tx - pose.x, ty - pose.y
        lx, ly = c * dx + sn * dy, -sn * dx + c * dy
        alpha = math.atan2(ly, lx)
        l2 = max(lx * lx + ly * ly, 1e-9)
        kappa = 2.0 * ly / l2
        if p.articulated:
            kmax = 1.0 / p.min_turn_radius
            kappa = clamp(kappa, -kmax, kmax)
        else:  # crawler: turn in place when the target is far to the side or behind
            if self.rotating and abs(alpha) < p.turn_in_place_exit:
                self.rotating = False
            elif not self.rotating and abs(alpha) > p.turn_in_place_angle:
                self.rotating = True
            if self.rotating:
                self.v = 0.0
                w = clamp(p.heading_gain * alpha, -p.max_yaw_rate, p.max_yaw_rate)
                return PathCommand(0.0, w, "rotate", 0.0, (tx, ty), lat, remaining)
        # speed profile: cruise, decelerate to the goal, respect yaw rate / lateral accel
        v_ref = min(p.cruise_speed,
                    math.sqrt(max(0.0, 2.0 * p.max_decel *
                                  max(0.0, remaining - 0.5 * p.goal_tolerance))))
        if abs(kappa) > 1e-9:
            v_ref = min(v_ref, p.max_yaw_rate / abs(kappa))
            if p.max_lateral_accel > 0:
                v_ref = min(v_ref, math.sqrt(p.max_lateral_accel / abs(kappa)))
        v_ref = max(v_ref, p.min_speed)
        self.v = min(v_ref, self.v + p.max_accel * max(dt, 0.0))  # ramp up; slow down at once
        w = clamp(self.v * kappa, -p.max_yaw_rate, p.max_yaw_rate)
        return PathCommand(self.v, w, "track", kappa, (tx, ty), lat, remaining)


# ------------------------------------------------------------------ articulated kinematics
def articulated_curvature(gamma: float, rear_to_hitch: float, hitch_to_front: float) -> float:
    """Steady-state path curvature of the rear axle for articulation angle `gamma` (left +):
    kappa = sin(gamma) / (Lr cos(gamma) + Lf)."""
    return math.sin(gamma) / (rear_to_hitch * math.cos(gamma) + hitch_to_front)


def articulation_for_curvature(kappa: float, rear_to_hitch: float, hitch_to_front: float,
                               gamma_max: float) -> float:
    """Inverse of `articulated_curvature`, clamped to +-gamma_max. From
    sin(g) - a cos(g) = b with a = kappa Lr, b = kappa Lf."""
    a, b = kappa * rear_to_hitch, kappa * hitch_to_front
    r = math.sqrt(1.0 + a * a)
    g = math.atan(a) + math.asin(clamp(b / r, -1.0, 1.0))
    return clamp(g, -gamma_max, gamma_max)


def twist_to_articulation(v: float, w: float, rear_to_hitch: float, hitch_to_front: float,
                          gamma_max: float, hold: float, v_eps: float = 0.05) -> float:
    """(v, yaw rate) -> articulation angle target (same rule as the external topic bridge mapping).
    Below `v_eps` the curvature w / v is undefined (an articulated machine cannot turn on the
    spot): keep `hold`."""
    if abs(v) < v_eps:
        return hold
    return articulation_for_curvature(w / v, rear_to_hitch, hitch_to_front, gamma_max)


def articulated_yaw_rate(v: float, gamma: float, gamma_rate: float, rear_to_hitch: float,
                         hitch_to_front: float) -> float:
    """Rear-body yaw rate for rear-axle speed v, articulation gamma (left +) and its rate (no
    side slip at either axle): (v sin g - Lf g_dot) / (Lf + Lr cos g)."""
    return (v * math.sin(gamma) - hitch_to_front * gamma_rate) / (
        hitch_to_front + rear_to_hitch * math.cos(gamma))


def articulated_min_turn_radius(rear_to_hitch: float, hitch_to_front: float,
                                gamma_max: float) -> float:
    return 1.0 / articulated_curvature(gamma_max, rear_to_hitch, hitch_to_front)


# ------------------------------------------------------------------ test models
class UnicycleModel:
    """Kinematic crawler for tests and offline checks (not the simulator): first-order speed
    and yaw-rate response with limits."""

    def __init__(self, pose: Pose2D, *, max_speed: float = 1.0, max_yaw_rate: float = 0.4,
                 tau: float = 0.2) -> None:
        self.x, self.y, self.yaw = pose.x, pose.y, pose.yaw
        self.v = self.w = 0.0
        self.max_speed, self.max_yaw_rate, self.tau = max_speed, max_yaw_rate, tau

    @property
    def pose(self) -> Pose2D:
        return Pose2D(self.x, self.y, self.yaw)

    def step(self, v_cmd: float, w_cmd: float, dt: float) -> None:
        k = min(1.0, dt / self.tau) if self.tau > 0 else 1.0
        self.v += k * (clamp(v_cmd, -self.max_speed, self.max_speed) - self.v)
        self.w += k * (clamp(w_cmd, -self.max_yaw_rate, self.max_yaw_rate) - self.w)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw = wrap_angle(self.yaw + self.w * dt)


class ArticulatedModel:
    """Kinematic articulated loader for tests (rear-axle pose). (v, yaw rate) commands are
    turned into an articulation target by the steady-state relation, as the bridge does; the
    articulation angle follows at a limited rate. Default geometry: cad_wl (Lr 1.65 m,
    Lf 1.65 m, 40 deg)."""

    def __init__(self, pose: Pose2D, *, rear_to_hitch: float = 1.65,
                 hitch_to_front: float = 1.65, gamma_max: float = math.radians(40.0),
                 gamma_rate: float = 0.5, max_speed: float = 3.0, tau: float = 0.3) -> None:
        self.x, self.y, self.yaw = pose.x, pose.y, pose.yaw
        self.gamma = self.v = 0.0
        self.lr, self.lf, self.gmax = rear_to_hitch, hitch_to_front, gamma_max
        self.gamma_rate, self.max_speed, self.tau = gamma_rate, max_speed, tau

    @property
    def pose(self) -> Pose2D:
        return Pose2D(self.x, self.y, self.yaw)

    def step(self, v_cmd: float, w_cmd: float, dt: float) -> None:
        k = min(1.0, dt / self.tau) if self.tau > 0 else 1.0
        self.v += k * (clamp(v_cmd, -self.max_speed, self.max_speed) - self.v)
        if abs(v_cmd) > 1e-3:  # standing still keeps the articulation
            g_t = articulation_for_curvature(w_cmd / v_cmd, self.lr, self.lf, self.gmax)
            dg = clamp(g_t - self.gamma, -self.gamma_rate * dt, self.gamma_rate * dt)
        else:
            dg = 0.0
        g = self.gamma  # rear-body yaw rate as in coaria.policies.truck_loading
        w = (self.v * math.sin(g) - self.lf * dg / dt) / (self.lr * math.cos(g) + self.lf) \
            if dt > 0 else 0.0
        self.gamma = g + dg
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw = wrap_angle(self.yaw + w * dt)


def path_cross_track_max(path: Path, poses: Iterable[Pose2D]) -> float:
    """Largest distance of the poses from the whole path (for tests / reports)."""
    return max(abs(path.project(q.x, q.y)[1]) for q in poses)
