"""Metrics of the external-topic end-to-end runs (ROS-free; used by ext_topics.e2e and its tests).

All inputs are plain lists. Times are simulation seconds (the bridge's header stamps / /clock).
"""
from __future__ import annotations

import itertools
import math
from collections.abc import Sequence

from coaria.control.path_following import Path


def point_segment_distance(px: float, py: float, a: Sequence[float], b: Sequence[float]) -> float:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + u * dx), py - (ay + u * dy))


def cross_track(points: Sequence[Sequence[float]], xy: Sequence[Sequence[float]]) -> list[float]:
    """Unsigned distance of every (x, y) to the polyline `points` (closest segment anywhere).
    Optimistic near corners and where the path passes itself; see `cross_track_progress`."""
    if len(points) < 2:
        raise ValueError("a path needs at least two points")
    segs = list(itertools.pairwise(points))
    return [min(point_segment_distance(x, y, a, b) for a, b in segs) for x, y in xy]


def cross_track_progress(points: Sequence[Sequence[float]], xy: Sequence[Sequence[float]],
                         s_window: float = 2.0) -> list[float]:
    """Unsigned distance of every (x, y) of a time-ordered track to the polyline, projected
    with monotonic arc-length progress (closest point within `s_window` m ahead of the last
    one; never back along the path). Samples must be dense (the 50 Hz pose stream)."""
    if len(points) < 2:
        raise ValueError("a path needs at least two points")
    path = Path([tuple(p) for p in points])
    s, out = 0.0, []
    for x, y in xy:
        s, _lat = path.project(x, y, s, s_window)
        px, py = path.point_at(s)
        out.append(math.hypot(x - px, y - py))
    return out


def rms(values: Sequence[float]) -> float:
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else float("nan")


def interp(ts: Sequence[float], vs: Sequence[float], t: float) -> float:
    """Linear interpolation in a sorted time series (clamped at the ends)."""
    if not ts:
        return float("nan")
    if t <= ts[0]:
        return vs[0]
    if t >= ts[-1]:
        return vs[-1]
    lo, hi = 0, len(ts) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if ts[mid] <= t:
            lo = mid
        else:
            hi = mid
    u = (t - ts[lo]) / (ts[hi] - ts[lo]) if ts[hi] > ts[lo] else 0.0
    return vs[lo] + u * (vs[hi] - vs[lo])


def first_time(ts: Sequence[float], flags: Sequence[bool], after: float) -> float | None:
    """First time >= `after` at which the flag is true."""
    for t, f in zip(ts, flags):
        if t >= after and f:
            return t
    return None


def settle_time(ts: Sequence[float], vs: Sequence[float], after: float, thresh: float) -> \
        float | None:
    """First time >= `after` from which |v| stays below `thresh` until the end."""
    out = None
    for t, v in zip(ts, vs):
        if t < after:
            continue
        if abs(v) < thresh:
            if out is None:
                out = t
        else:
            out = None
    return out
