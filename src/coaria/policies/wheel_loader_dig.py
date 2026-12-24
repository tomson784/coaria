"""Scripted dig cycle for a wheel loader: prepare -> approach -> crowd -> curl -> reverse -> dump.

Uses only the contract Observation (joint angles, forward speed) and dead-reckoned travel
distance; no terrain ground truth. Parameters are provisional and scenario-specific.

Every phase ends at the latest after `phase_timeout` s (the safety net of the physical
and kinematic variants, a machine that cannot reach a target moves on instead of hanging); the
timeouts that fired are in `timeouts`. 30 s is about 5x the longest phase of today's runs, so it
does not change them (checked bit for bit).
"""
from __future__ import annotations

from dataclasses import dataclass

from coaria.core.contracts import Action, Observation


@dataclass
class DigParams:
    dig_boom: float = 0.04  # rad, lowest boom with front wheels loaded, bucket clear (per model)
    attack: float = 0.06  # rad, edge down tilt while approaching
    approach_speed: float = 1.5
    approach_distance: float = 4.0  # m travelled before crowding starts
    stall_speed: float = 0.25  # m/s; below this while pushing = stalled in the pile
    stall_time: float = 0.8  # s of stall before crowding starts anyway
    crowd_speed: float = 0.8
    crowd_boom_rate: float = 0.12
    crowd_bucket_rate: float = 0.35
    crowd_max_time: float = 4.0
    curl_rel: float = 0.8  # rad, boom+bucket at end of curl
    carry_boom: float = 0.35
    reverse_speed: float = -1.5
    reverse_distance: float = 4.0
    reverse_steer: float = 0.35  # rad articulation while reversing (V-shape loading pattern)
    dump: bool = True
    dump_boom: float = 0.9
    dump_bucket_rel: float = -0.7
    dump_time: float = 4.0
    phase_timeout: float | None = 30.0  # s; None: no timeout


class WheelLoaderDigPolicy:
    PHASES = ("prepare", "approach", "crowd", "curl", "reverse", "dump_raise", "dump", "done")

    def __init__(self, period_ns: int, params: DigParams | None = None) -> None:
        self.period_ns = period_ns
        self.p = params or DigParams()
        self.reset()

    def reset(self) -> None:
        self.sequence = 0
        self.phase = "prepare"
        self.phase_t = 0.0
        self.odom = 0.0
        self.stall_t = 0.0
        self._last_ns: int | None = None
        self.log: list[tuple[float, str]] = []
        self.timeouts: list[tuple[float, str]] = []  # (time, phase that timed out)

    def _goto(self, phase: str, t: float) -> None:
        self.phase, self.phase_t = phase, 0.0
        self.odom = 0.0
        self.stall_t = 0.0
        self.log.append((t, phase))

    def _late(self, t: float) -> bool:
        """The current phase ran longer than `phase_timeout` (recorded when it fires)."""
        lim = self.p.phase_timeout
        if lim is None or self.phase_t <= lim:
            return False
        self.timeouts.append((t, self.phase))
        return True

    @staticmethod
    def _p(target: float, q: float, k: float = 2.0, lim: float = 1.0) -> float:
        return max(-lim, min(lim, k * (target - q)))

    def act(self, obs: Observation) -> Action:
        p = self.p
        s = obs.state
        t = obs.stamp.ns / 1e9
        dt = 0.0 if self._last_ns is None else (obs.stamp.ns - self._last_ns) / 1e9
        self._last_ns = obs.stamp.ns
        self.phase_t += dt
        self.odom += s.vehicle_velocity * dt
        rel = s.boom_angle + s.bucket_angle  # bucket floor pitch relative to ground (+ curled)
        v = steer = boom = bucket = 0.0
        ph = self.phase
        if ph == "prepare":
            boom = self._p(p.dig_boom, s.boom_angle)
            bucket = self._p(-p.dig_boom - p.attack, s.bucket_angle)
            if (abs(s.boom_angle - p.dig_boom) < 0.02 and abs(rel + p.attack) < 0.03) \
                    or self._late(t):
                self._goto("approach", t)
        elif ph == "approach":
            v = p.approach_speed
            boom = self._p(p.dig_boom, s.boom_angle)
            bucket = self._p(-p.attack - s.boom_angle, s.bucket_angle)
            # stall = commanded forward but (observed) speed collapsed after having moved
            moving_ok = s.vehicle_velocity > p.stall_speed or self.odom < 1.0
            self.stall_t = 0.0 if moving_ok else self.stall_t + dt
            if self.odom >= p.approach_distance or self.stall_t >= p.stall_time \
                    or self._late(t):
                self._goto("crowd", t)
        elif ph == "crowd":
            v = p.crowd_speed
            boom = p.crowd_boom_rate
            bucket = p.crowd_bucket_rate
            if rel >= p.curl_rel * 0.7 or self.phase_t > p.crowd_max_time:
                self._goto("curl", t)
        elif ph == "curl":
            boom = self._p(p.carry_boom, s.boom_angle, lim=0.3)
            bucket = self._p(p.curl_rel - s.boom_angle, s.bucket_angle, k=3.0)
            if (rel >= p.curl_rel - 0.03 and s.boom_angle > p.carry_boom - 0.1) or self._late(t):
                self._goto("reverse", t)
        elif ph == "reverse":
            v = p.reverse_speed
            steer = p.reverse_steer
            boom = self._p(p.carry_boom, s.boom_angle, lim=0.3)
            bucket = self._p(p.curl_rel - s.boom_angle, s.bucket_angle, k=3.0)
            if -self.odom >= p.reverse_distance or self._late(t):
                self._goto("dump_raise" if p.dump else "done", t)
        elif ph == "dump_raise":
            steer = p.reverse_steer
            boom = self._p(p.dump_boom, s.boom_angle, lim=0.35)
            bucket = self._p(p.curl_rel - s.boom_angle, s.bucket_angle, k=3.0)
            if s.boom_angle > p.dump_boom - 0.05 or self._late(t):
                self._goto("dump", t)
        elif ph == "dump":
            steer = p.reverse_steer
            boom = self._p(p.dump_boom, s.boom_angle)
            bucket = self._p(p.dump_bucket_rel - s.boom_angle, s.bucket_angle, k=3.0)
            if self.phase_t > p.dump_time:
                self._goto("done", t)
        else:
            boom = self._p(p.carry_boom, s.boom_angle, lim=0.3)
            bucket = self._p(0.0 - s.boom_angle, s.bucket_angle)
        self.sequence += 1
        return Action(obs.stamp, obs.stamp.ns + self.period_ns + 1, self.sequence,
                      v, steer, boom, bucket)
