"""Per-tick timing of the realtime physics loop and the backend's own timers (ROS-free).

Measurement only (lane R3 A0 / A3, docs/ros2_internals.md §16.7.2): nothing here changes what the bridge
or the backend does.

- `backend_timing(backend)`: a function returning the backend's cumulative wall-clock timers
  [s] (`timing_snapshot()` when the backend has it, e.g. `SiteJointBackend` -> `SiteSimulator`:
  machine, terrain, physics, granular, grains, vis, render and "readback", the part of render
  spent reading back deferred images; else its `timing` dict, e.g. the Genesis wheel loader), or
  None. The keys are the backend's; nothing is renamed.
- `TickProfile`: the realtime loop calls `begin()` at the start of a tick and `end(...)` after
  the step and the deadline arithmetic. It keeps, for all ticks and for the overrun ticks (ended
  after their deadline): the wake-up delay (tick start - its scheduled start), the backend step,
  each backend timer's share, the rest of the step not covered by the timers ("step_other":
  wrapper, frame copies, converter) and the loop's own part outside the step ("bridge": command
  apply, frame / cloud hand-over, feedback slot). The lateness (end - deadline) of the overrun
  ticks is kept for the percentiles in a bounded uniform sample (reservoir, `keep` values,
  exact while there are at most `keep` overruns); on-time ticks count as 0. The maximum and
  the mean are exact (running).
- `snapshot()` copies the raw state (O(keep + number of timers), no sorting): the bridge takes
  it under its stats lock, which the physics thread takes every tick; `summarize(snapshot)`
  sorts and averages outside that lock. `summary()` = both.
- `lateness_ms(late_ms, n_ticks, q, n_late)`: the q-quantile of the per-tick lateness with
  on-time ticks as 0 (pure); `late_ms` may be a uniform sample of the `n_late` late values.

The bridge creates it only with `BridgeConfig.tick_profile` (`--tick-profile`, off by default).
The extra cost per tick is then two calls of the timing function (a dict copy) and a few
additions on the physics thread (not measured separately; well below the 10 ms tick).
"""
from __future__ import annotations

import random
from collections.abc import Callable

LATE_KEEP = 4096  # overrun lateness samples kept (a bench run has a few hundred)


def backend_timing(backend) -> Callable[[], dict[str, float]] | None:
    """Cumulative timers [s] of `backend` (see the module docstring), or None."""
    snap = getattr(backend, "timing_snapshot", None)
    if callable(snap):
        return lambda: {k: float(v) for k, v in snap().items()}
    tm = getattr(backend, "timing", None)
    if isinstance(tm, dict):
        return lambda: {k: float(v) for k, v in tm.items()}
    return None


def lateness_ms(late_ms: list[float], n_ticks: int, q: float,
                n_late: int | None = None) -> float:
    """q-quantile (nearest rank below, as the benches' other percentiles) of the lateness of
    `n_ticks` ticks of which `n_late` (default: len(late_ms)) were late (> 0 ms); the others
    count as 0. `late_ms`: all the late values, or a uniform sample of them (then the rank
    among the late ticks is scaled to the sample; exact when the sample is complete)."""
    if n_ticks <= 0:
        return 0.0
    if not 0.0 <= q <= 1.0:
        raise ValueError("q must be in [0, 1]")
    m = len(late_ms) if n_late is None else n_late
    if m < len(late_ms):
        raise ValueError("n_late must be >= len(late_ms)")
    n_ok = max(0, n_ticks - m)
    i = min(n_ticks - 1, int(q * n_ticks))
    if i < n_ok or not late_ms:
        return 0.0
    s = sorted(late_ms)
    j = i - n_ok if m == len(s) else (i - n_ok) * len(s) // m
    return float(s[min(len(s) - 1, j)])


def split_render(d: dict[str, float]) -> dict[str, float]:
    """`render` minus `readback` as "render_draw" when both are there (render includes the
    deferred read-back); the input is not changed."""
    if "render" in d and "readback" in d:
        d = dict(d)
        d["render_draw"] = d.pop("render") - d["readback"]
    return d


def breakdown_str(ms: dict[str, float]) -> str:
    """"k:v;k:v" with 3 decimals, keys in insertion order (CSV cell)."""
    return ";".join(f"{k}:{v:.3f}" for k, v in ms.items())


class TickProfile:
    """See the module docstring. Single writer (the physics thread); another thread takes
    `snapshot()` under the lock the writer's `end()` runs under (the bridge's stats lock) and
    calls `summarize()` after releasing it."""

    def __init__(self, timing: Callable[[], dict[str, float]] | None = None,
                 keep: int = LATE_KEEP) -> None:
        self._timing = timing
        self._keep = keep
        self.ticks = 0
        self.late = 0  # ticks that ended after their deadline (the bridge's overruns)
        self.late_own = 0  # ... whose own tick (start to end) took longer than the period
        self.late_render = 0  # ... in which the backend rendered (vis / render timers moved)
        self.late_ms: list[float] = []  # uniform sample (reservoir) of the overrun lateness
        self.late_ms_max = 0.0
        self.late_ms_sum = 0.0
        self.late_dropped = 0  # overruns not in the sample (beyond `keep`; still counted late)
        self._rng = random.Random(0)  # reservoir replacement (deterministic)
        self.sum_all: dict[str, float] = {}
        self.sum_late: dict[str, float] = {}
        self._t0 = 0.0
        self._tm0: dict[str, float] | None = None

    def begin(self, now: float) -> None:
        self._t0 = now
        self._tm0 = self._timing() if self._timing is not None else None

    def end(self, now: float, deadline: float, period: float, step_s: float) -> None:
        """`deadline`: the end of this tick's period (same clock as `now`); `step_s`: the backend
        step's wall time in this tick."""
        loop = now - self._t0
        start_late = max(0.0, self._t0 - (deadline - period))
        parts: dict[str, float] = {"wake": start_late, "step": step_s}
        covered = 0.0
        rendered = False
        if self._tm0 is not None:
            tm1 = self._timing()
            for k, v in tm1.items():
                dv = v - self._tm0.get(k, 0.0)
                parts[k] = dv
                if k != "readback":  # readback is inside render
                    covered += dv
                if k in ("vis", "render") and dv > 0.0:
                    rendered = True
            parts["step_other"] = step_s - covered
        parts["bridge"] = loop - step_s
        self.ticks += 1
        _add(self.sum_all, parts)
        late = now - deadline
        if late > 0.0:
            self.late += 1
            self.late_own += loop > period
            self.late_render += rendered
            ms = 1e3 * late
            self.late_ms_max = max(self.late_ms_max, ms)
            self.late_ms_sum += ms
            if len(self.late_ms) < self._keep:
                self.late_ms.append(ms)
            else:  # Algorithm R: each of the `late` values is in the sample with p = keep/late
                self.late_dropped += 1
                j = self._rng.randrange(self.late)
                if j < self._keep:
                    self.late_ms[j] = ms
            _add(self.sum_late, parts)

    def snapshot(self) -> dict:
        """The raw state as new objects: counters, the lateness sample (at most `keep` floats)
        and the part sums (one entry per part). No sorting or averaging: cheap enough to take
        under the lock the physics thread takes every tick."""
        return {"ticks": self.ticks, "late": self.late, "late_own": self.late_own,
                "late_render": self.late_render, "late_dropped": self.late_dropped,
                "late_ms": self.late_ms[:], "late_ms_max": self.late_ms_max,
                "late_ms_sum": self.late_ms_sum, "sum_all": dict(self.sum_all),
                "sum_late": dict(self.sum_late)}

    def summary(self) -> dict:
        """`summarize(self.snapshot())`."""
        return summarize(self.snapshot())


def summarize(snap: dict) -> dict:
    """From `TickProfile.snapshot()`: lateness percentiles [ms] over all ticks (on-time as 0;
    from the sample, scaled when overruns were dropped from it), the exact max and mean of the
    overruns, and the mean ms per tick of each part, for all ticks ("tick_ms") and for the
    overrun ticks ("overrun_ms"); render split into render_draw and readback when the backend
    reports the read-back. Sorts the sample: call it outside the bridge's stats lock."""
    n, m = snap["ticks"], snap["late"]
    late = snap["late_ms"]
    return {"profile_ticks": n, "late_ticks": m, "late_own": snap["late_own"],
            "late_render": snap["late_render"], "late_dropped": snap["late_dropped"],
            "late_ms_p50": round(lateness_ms(late, n, 0.5, m), 3),
            "late_ms_p99": round(lateness_ms(late, n, 0.99, m), 3),
            "late_ms_max": round(snap["late_ms_max"], 3),
            "late_ms_mean_overrun": round(snap["late_ms_sum"] / m, 3) if m else 0.0,
            "tick_ms": _means(snap["sum_all"], n), "overrun_ms": _means(snap["sum_late"], m)}


def _add(acc: dict[str, float], parts: dict[str, float]) -> None:
    for k, v in parts.items():
        acc[k] = acc.get(k, 0.0) + v


def _means(acc: dict[str, float], n: int) -> dict[str, float]:
    if n <= 0:
        return {}
    return {k: round(1e3 * v / n, 3) for k, v in split_render(acc).items()}


__all__ = ["LATE_KEEP", "TickProfile", "backend_timing", "breakdown_str", "lateness_ms",
           "split_render", "summarize"]
