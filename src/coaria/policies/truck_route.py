"""A dump truck on a straight route: in to its loading spot, and out again when it is sent off
(`RouteDriver`). It knows the pose of the truck and nothing else of the scene.

The route and its speeds are a sample, not part of the agreed contract."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from coaria.robots.site_commands import SiteJointCommand


@dataclass
class TruckRoute:
    """Straight approach to the loading spot (bed centre `park`, heading `yaw`), then straight on
    to leave. `approach` / `leave`: distances (m) before / after the spot. reverse_in: the truck
    backs in to the spot (it starts `approach` m ahead of it, on the side it leaves to), then
    drives off forward."""
    park: tuple[float, float]
    yaw: float
    approach: float = 30.0
    leave: float = 20.0  # inside the quarry pit (the scenery wall is beyond)
    reverse_in: bool = False
    max_speed: float = 4.0  # m/s (about 14 km/h on site)
    accel: float = 1.0  # m/s^2
    decel: float = 0.8  # m/s^2

    def start(self) -> tuple[float, float, float]:
        """x, y, yaw where the truck starts."""
        a = -self.approach if self.reverse_in else self.approach
        return (self.park[0] - a * math.cos(self.yaw), self.park[1] - a * math.sin(self.yaw),
                self.yaw)

    def coords(self, x: float, y: float, yaw: float) -> tuple[float, float, float]:
        """(s along the route from the loading spot, lateral offset, heading error) of a pose."""
        d = np.array([math.cos(self.yaw), math.sin(self.yaw)])
        rel = np.array([x, y]) - np.asarray(self.park)
        dyaw = (yaw - self.yaw + math.pi) % (2 * math.pi) - math.pi
        return float(rel @ d), float(d[0] * rel[1] - d[1] * rel[0]), dyaw


class RouteDriver:
    """phases: "approach" -> "parked" (until `depart()`) -> "leave" -> "gone" (stopped at the end of
    the route, or blocked: less than 0.5 m progress in `blocked_time` s, e.g. against a wall)."""

    blocked_time = 3.0

    def __init__(self, route: TruckRoute) -> None:
        self.route = route
        self.reset()

    def reset(self) -> None:
        self.v_cmd = 0.0
        self.phase = "approach"
        self.log: list[tuple[float, str]] = []
        self._stuck_ref = None  # (t, s) where the last 0.5 m of progress started

    @property
    def parked(self) -> bool:
        return self.phase == "parked"

    def depart(self, t: float) -> None:
        if self.phase == "parked":
            self._goto("leave", t)

    def _goto(self, phase: str, t: float) -> None:
        self.phase = phase
        self.log.append((round(t, 2), phase))

    def drive(self, x: float, y: float, yaw: float, dt: float, t: float) -> tuple[float, float]:
        """Travel speed [m/s] and yaw rate [rad/s] for the next `dt` seconds."""
        r = self.route
        s, lat, dyaw = r.coords(x, y, yaw)
        if self.phase == "approach" and r.reverse_in:
            v_t = -min(r.max_speed, math.sqrt(max(2 * r.decel * max(s, 0.0), 0.0)))
        elif self.phase == "approach":
            v_t = min(r.max_speed, math.sqrt(max(2 * r.decel * max(-s, 0.0), 0.0)))
        elif self.phase == "leave":
            v_t = r.max_speed
        else:
            v_t = 0.0
        if self.v_cmd < 0.0 or v_t < 0.0:  # backing in: accel / decel mirrored
            self.v_cmd += float(np.clip(v_t - self.v_cmd, -r.accel * dt, r.decel * dt * 1.5))
        else:
            self.v_cmd += float(np.clip(v_t - self.v_cmd, -r.decel * dt * 1.5, r.accel * dt))
        if self.phase == "approach" and (s <= 0.05 if r.reverse_in else s >= -0.05):
            self.v_cmd = 0.0
            self._goto("parked", t)
        elif self.phase == "leave":
            if s >= r.leave:
                self.v_cmd = 0.0
                self._goto("gone", t)
            elif self._blocked(s, t):
                self.v_cmd = 0.0
                self._goto("gone", t)
                self.log.append((round(t, 2), "blocked"))
        # hold the route line; the lateral term changes sign when backing (lat' = v sin(dyaw))
        sgn = -1.0 if self.v_cmd < 0.0 else 1.0
        w = -1.2 * dyaw - 0.6 * sgn * lat / max(abs(self.v_cmd), 1.0)
        w = float(np.clip(w, -0.3, 0.3)) if abs(self.v_cmd) > 0.05 else 0.0
        return self.v_cmd, w

    def _blocked(self, s: float, t: float) -> bool:
        """Against a wall or another obstacle: progress along the route over the last
        `blocked_time` s (robust to the chassis jitter of a truck pushing against a wall, unlike
        the speed)."""
        if self.v_cmd <= 1.0:
            self._stuck_ref = None
            return False
        if self._stuck_ref is None or s - self._stuck_ref[1] > 0.5:
            self._stuck_ref = (t, s)
        return t - self._stuck_ref[0] > self.blocked_time


def wheel_command(spec, v: float, w: float) -> SiteJointCommand:
    """Wheel speeds of a dump truck (`spec`: `robots.dump_truck.DumpTruckSpec`) that drives at `v`
    [m/s] and turns at `w` [rad/s] by a left / right speed difference; the bed stays down."""
    dv = w * spec.track / 2
    side = {"left": (v - dv) / spec.wheel_radius, "right": (v + dv) / spec.wheel_radius}
    return SiteJointCommand({f"wheel_{k}_{s}": o for k in range(len(spec.axles_x))
                             for s, o in side.items()})


__all__ = ["RouteDriver", "TruckRoute", "wheel_command"]
