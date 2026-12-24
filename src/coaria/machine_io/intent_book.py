"""`IntentBook`: the convenience intent entries (ROS `TwistStamped` / `JointState`) as a strict
intent `MachineCommand` (docs/machine_io.md §6, §7). Pure Python, algorithm side.

Two independent parts with their own expiry:
- drive: vehicle speed (m/s) and rear-body yaw rate (rad/s);
- implement: boom / bucket joint rates (rad/s); either may be left unchanged.

Each entry is accepted only inside the stamp window of the profile's `IntentTiming`
(age <= max_age_s, not more than clock_skew_s in the future; stamp 0 only with
accept_unstamped, then the receipt time is used) and is valid for ttl_s after its stamp. Values
outside the intent schema ranges are rejected, never clamped. `resolve(now)` gives the intent
command valid until the earliest expiry of the valid parts; expired parts are 0 (= hold), and
None when no part is valid. `clear()` on an epoch change. Every refusal is counted in `stats`.
"""
from __future__ import annotations

from dataclasses import dataclass

from coaria.core.contracts import Stamp
from coaria.core.machine import MachineCommand, MachineSchema
from coaria.core.machine_io import IntentTiming

DRIVE = ("vehicle_velocity", "yaw_rate")
IMPLEMENT = ("boom_velocity", "bucket_velocity")


@dataclass
class _Part:
    values: dict[str, float]
    valid_until_ns: int


class IntentBook:
    def __init__(self, timing: IntentTiming, intent_schema: MachineSchema) -> None:
        names = {c.name for c in intent_schema.inputs}
        if not set(DRIVE + IMPLEMENT) <= names:
            raise ValueError(f"{intent_schema.id} lacks the wheel loader intent channels")
        self.timing, self.schema = timing, intent_schema
        self.ttl_ns = round(timing.ttl_s * 1e9)
        self.stats = {"accepted_drive": 0, "accepted_implement": 0, "rejected_unstamped": 0,
                      "rejected_old": 0, "rejected_future": 0, "rejected_range": 0,
                      "rejected_shape": 0, "expired_drive": 0, "expired_implement": 0}
        self.last_reject = ""
        self.clear()

    def clear(self) -> None:
        self._drive: _Part | None = None
        self._implement: _Part | None = None

    # ------------------------------------------------------------------ input
    def reject(self, kind: str, reason: str) -> bool:
        self.stats[f"rejected_{kind}"] += 1
        self.last_reject = reason
        return False

    def _window(self, stamp_ns: int | None, now_ns: int) -> int | None:
        if not stamp_ns:
            if not self.timing.accept_unstamped:
                self.reject("unstamped", "stamp 0 (accept_unstamped is false)")
                return None
            return now_ns
        age = now_ns - stamp_ns
        if age > round(self.timing.max_age_s * 1e9):
            self.reject("old", f"stamp {stamp_ns} is {age / 1e9:.3f} s old")
            return None
        if -age > round(self.timing.clock_skew_s * 1e9):
            self.reject("future", f"stamp {stamp_ns} is {-age / 1e9:.3f} s in the future")
            return None
        return stamp_ns

    def _check(self, values: dict[str, float]) -> bool:
        for name, v in values.items():
            c = self.schema.inputs[self.schema.input_index(name)]
            if not c.lo <= v <= c.hi:  # NaN fails too
                return self.reject("range", f"{name}={v} outside [{c.lo}, {c.hi}]")
        return True

    def put_drive(self, v: float, w: float, stamp_ns: int | None, now_ns: int) -> bool:
        values = {"vehicle_velocity": float(v), "yaw_rate": float(w)}
        if not self._check(values):
            return False
        t = self._window(stamp_ns, now_ns)
        if t is None:
            return False
        self._drive = _Part(values, t + self.ttl_ns)
        self.stats["accepted_drive"] += 1
        return True

    def put_implement(self, boom: float | None, bucket: float | None, stamp_ns: int | None,
                      now_ns: int) -> bool:
        if boom is None and bucket is None:
            return self.reject("shape", "implement entry names neither boom nor bucket")
        old = self._implement.values if self._implement is not None else {}
        values = {"boom_velocity": float(boom) if boom is not None
                  else old.get("boom_velocity", 0.0),
                  "bucket_velocity": float(bucket) if bucket is not None
                  else old.get("bucket_velocity", 0.0)}
        if not self._check(values):
            return False
        t = self._window(stamp_ns, now_ns)
        if t is None:
            return False
        self._implement = _Part(values, t + self.ttl_ns)
        self.stats["accepted_implement"] += 1
        return True

    # ------------------------------------------------------------------ output
    def _live(self, part: _Part | None, name: str, now_ns: int) -> _Part | None:
        if part is not None and part.valid_until_ns <= now_ns:
            self.stats[f"expired_{name}"] += 1
            return None
        return part

    def resolve(self, now: Stamp, sequence: int) -> MachineCommand | None:
        self._drive = self._live(self._drive, "drive", now.ns)
        self._implement = self._live(self._implement, "implement", now.ns)
        parts = [p for p in (self._drive, self._implement) if p is not None]
        if not parts:
            return None
        values = {n: 0.0 for n in DRIVE + IMPLEMENT}
        for p in parts:
            values.update(p.values)
        until = min(p.valid_until_ns for p in parts)
        return self.schema.command(now, until, sequence, **values)


__all__ = ["DRIVE", "IMPLEMENT", "IntentBook"]
