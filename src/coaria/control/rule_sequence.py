"""A short rule-based sequence at the target level: approach -> raise -> lower -> back off.

Simpler than `WheelLoaderDigPolicy` (no pile needed): drive forward a dead-reckoned distance,
raise the boom to a height, lower it again, reverse a distance, stop. Uses only the
Observation state (speed, joint angles), which `observation_from_feedback` builds from machine
feedback. Parameters are provisional.
"""
from __future__ import annotations

from dataclasses import dataclass

from coaria.core.contracts import Action, Observation


@dataclass
class RaiseLowerParams:
    approach_speed: float = 1.5  # m/s
    approach_distance: float = 3.0  # m
    raise_boom: float = 0.6  # rad
    lower_boom: float = 0.0  # rad
    boom_rate: float = 0.3  # rad/s target while moving the boom
    reverse_speed: float = -1.0  # m/s
    reverse_distance: float = 2.0  # m
    angle_tol: float = 0.03  # rad
    stop_speed: float = 0.05  # m/s; "stopped" below this


class RaiseLowerPolicy:
    PHASES = ("approach", "stop", "raise", "lower", "reverse", "done")

    def __init__(self, period_ns: int, params: RaiseLowerParams | None = None) -> None:
        self.period_ns = period_ns
        self.p = params or RaiseLowerParams()
        self.reset()

    def reset(self) -> None:
        self.sequence = 0
        self.phase = "approach"
        self.odom = 0.0
        self._last_ns: int | None = None
        self.log: list[tuple[float, str]] = []

    def _goto(self, phase: str, t: float) -> None:
        self.phase = phase
        self.odom = 0.0
        self.log.append((t, phase))

    def act(self, obs: Observation) -> Action:
        p, s = self.p, obs.state
        t = obs.stamp.ns / 1e9
        dt = 0.0 if self._last_ns is None else (obs.stamp.ns - self._last_ns) / 1e9
        self._last_ns = obs.stamp.ns
        self.odom += s.vehicle_velocity * dt
        v = boom = 0.0
        ph = self.phase
        if ph == "approach":
            v = p.approach_speed
            if self.odom >= p.approach_distance:
                self._goto("stop", t)
        elif ph == "stop":
            if abs(s.vehicle_velocity) < p.stop_speed:
                self._goto("raise", t)
        elif ph == "raise":
            boom = p.boom_rate
            if s.boom_angle >= p.raise_boom - p.angle_tol:
                self._goto("lower", t)
        elif ph == "lower":
            boom = -p.boom_rate
            if s.boom_angle <= p.lower_boom + p.angle_tol:
                self._goto("reverse", t)
        elif ph == "reverse":
            v = p.reverse_speed
            if -self.odom >= p.reverse_distance:
                self._goto("done", t)
        self.sequence += 1
        return Action(obs.stamp, obs.stamp.ns + self.period_ns + 1, self.sequence, v, 0.0,
                      boom, 0.0)
