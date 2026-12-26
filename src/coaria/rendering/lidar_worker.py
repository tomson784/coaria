"""Background LiDAR scans (pure NumPy + threading).

`LidarWorker` runs `scan_heightfield` on one daemon thread with at most one scan in flight, so
the physics thread only hands over a copy of the heights and the sensor pose:

- lockstep: `submit(job, wait=True)` blocks until the previous scan has finished (no scan is
  lost); realtime: `submit(job)` returns False when a scan is in flight and counts the job as
  skipped (the caller never waits).
- `poll()` returns the finished results (non-blocking); `flush()` first waits for the scan in
  flight. An exception raised by a scan is re-raised by the next `poll` / `flush`.
- `discard()` (at reset) drops the finished results not yet polled and the result of the scan in
  flight when it arrives; both are counted.

The job's arrays are owned by the worker once submitted (the caller must not modify them); the
result's `xyzi` is a new array that the worker never touches again.

`inline=True` (lockstep): no thread; `submit` runs the scan on the caller's
thread before it returns (never busy, so `wait` never blocks and nothing is skipped). Same
result, same counters, same `poll` / `flush` / `discard` / exception semantics: the result (or
the exception) is held until the next `poll` / `flush`, so the caller sees it one call later
than the scan itself, exactly as when a threaded scan finished before that call.

`turn`: a lock shared by several workers. Their scans then run one at a time: a scan consists of
many short NumPy calls, and several of them at once slow each other and the physics thread down
(they compete for the interpreter lock).

`scan_s` / `scans`: wall time of the scan function (`time.perf_counter()` around it, on the
thread that runs it) and the number of scans timed (errors included).
"""
from __future__ import annotations

import contextlib
import threading
import time
from collections.abc import Callable
from typing import Any, NamedTuple, Self

import numpy as np

from coaria.rendering.lidar_model import (
    DEFAULT_COARSE_STEP,
    HmaxCache,
    LidarPattern,
    scan_heightfield,
)


class LidarJob(NamedTuple):
    name: str  # mount name (e.g. "roof")
    epoch: int
    stamp_ns: int  # acquisition time (simulation clock)
    height: np.ndarray  # (nx, ny) copy of the display heights at acquisition
    x0: float
    y0: float
    cell: float
    sensor_T: np.ndarray  # 4x4 world pose of the LiDAR frame
    pattern: LidarPattern | str
    hmax_grid: np.ndarray | None = None  # dilate_max grid for `height` (built if None)
    t_capture: float = 0.0  # time.perf_counter() when the scan was requested
    hmax_key: Any = None  # if hmax_grid is None: cache key of the heights (e.g. revision)
    ground_z: float | None = None  # flat ground outside the grid (None: no return there)
    fields: str = "xyzi"  # "xyzirt": (M, 6) with ring and time
    scan_period_s: float | None = None  # 1 / lidar_hz (needed by fields "xyzirt")
    objects: Any = None  # LidarObjects snapshot of the tick (None: terrain)
    labels: bool = False  # debug: also the hit label per point (scan_heightfield return_labels)


class LidarResult(NamedTuple):
    name: str
    epoch: int
    stamp_ns: int
    xyzi: np.ndarray  # float32 (M, 4) in the sensor frame ((M, 6) for job.fields "xyzirt")
    t_capture: float
    labels: np.ndarray | None = None  # debug (job.labels): int32 (M,) hit label per point


class LidarWorker:
    """One scan thread, at most one scan in flight (see the module doc). Thread-safe."""

    def __init__(self, *, coarse_step: float = DEFAULT_COARSE_STEP, noise_std: float = 0.0,
                 rng: np.random.Generator | None = None,
                 scan_fn: Callable[[LidarJob], np.ndarray] | None = None,
                 name: str = "coaria-lidar", inline: bool = False,
                 turn: threading.Lock | None = None) -> None:
        if noise_std > 0 and rng is None and scan_fn is None:
            raise ValueError("noise_std > 0 needs an rng")
        self.coarse_step = float(coarse_step)
        self.noise_std = float(noise_std)
        self._rng = rng
        self._hmax = HmaxCache()  # used by the worker thread only
        self._scan_fn = scan_fn or self._scan
        self._cond = threading.Condition()
        self._job: LidarJob | None = None  # waiting to start
        self._busy = False  # a job is waiting or running
        self._token = 0  # increases per submitted job
        self._discard_token = -1  # result of this job token is dropped on arrival
        self._results: list[LidarResult] = []
        self._error: BaseException | None = None
        self._closing = False
        self.submitted = 0
        self.completed = 0
        self.skipped = 0
        self.discarded = 0
        self.errors = 0
        self.scan_s = 0.0
        self.scans = 0
        self.inline = bool(inline)
        self._turn = turn or contextlib.nullcontext()
        self._thread: threading.Thread | None = None
        if not self.inline:
            self._thread = threading.Thread(target=self._run, name=name, daemon=True)
            self._thread.start()

    # ------------------------------------------------------------------ caller side
    def submit(self, job: LidarJob, wait: bool = False, timeout: float | None = None) -> bool:
        """Start a scan. If one is in flight: wait=False counts the job as skipped and returns
        False; wait=True blocks until it has finished (False and skipped on timeout). inline:
        scans now, on this thread (always True)."""
        if self.inline:
            with self._cond:
                if self._closing:
                    raise RuntimeError("LidarWorker is closed")
                self._token += 1
                self.submitted += 1
                token = self._token
            self._finish(job, token)
            return True
        with self._cond:
            if self._closing:
                raise RuntimeError("LidarWorker is closed")
            if self._busy:
                if not wait or not self._cond.wait_for(lambda: not self._busy or self._closing,
                                                       timeout):
                    self.skipped += 1
                    return False
                if self._closing:
                    raise RuntimeError("LidarWorker is closed")
            self._token += 1
            self._job = job
            self._busy = True
            self.submitted += 1
            self._cond.notify_all()
            return True

    @property
    def busy(self) -> bool:
        with self._cond:
            return self._busy

    def poll(self) -> list[LidarResult]:
        """Finished results in submission order (non-blocking). Re-raises a scan's exception."""
        with self._cond:
            return self._take()

    def flush(self, timeout: float | None = None) -> list[LidarResult]:
        """Wait for the scan in flight (TimeoutError after `timeout` s), then `poll`."""
        with self._cond:
            if not self._cond.wait_for(lambda: not self._busy, timeout):
                raise TimeoutError("LiDAR scan still in flight")
            return self._take()

    def discard(self) -> int:
        """Drop the finished results not yet polled and the scan in flight (its result is
        dropped when it arrives). Returns how many results this drops; all are counted in
        `discarded` (the one in flight when it arrives)."""
        with self._cond:
            n = len(self._results)
            self._results.clear()
            self.discarded += n
            if self._busy:
                self._discard_token = self._token
                n += 1
            return n

    def stats(self) -> dict[str, int]:
        with self._cond:
            return {"submitted": self.submitted, "completed": self.completed,
                    "skipped": self.skipped, "discarded": self.discarded, "errors": self.errors}

    def scan_time(self) -> tuple[float, int]:
        """(seconds, scans): wall time of the scans so far and their number."""
        with self._cond:
            return self.scan_s, self.scans

    def close(self, timeout: float | None = 5.0) -> None:
        """Stop the thread (after the scan in flight). Idempotent."""
        with self._cond:
            self._closing = True
            self._cond.notify_all()
        t = self._thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout)

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def _take(self) -> list[LidarResult]:
        if self._error is not None:
            err, self._error = self._error, None
            raise err
        out, self._results = self._results, []
        return out

    # ------------------------------------------------------------------ worker side
    def _scan(self, job: LidarJob) -> np.ndarray:
        hmax = job.hmax_grid
        if hmax is None and job.hmax_key is not None:
            hmax = self._hmax.get(job.hmax_key, job.height, job.cell, self.coarse_step)
        return scan_heightfield(job.height, job.x0, job.y0, job.cell, job.sensor_T,
                                job.pattern, rng=self._rng, noise_std=self.noise_std,
                                hmax_grid=hmax, coarse_step=self.coarse_step,
                                ground_z=job.ground_z, fields=job.fields,
                                scan_period_s=job.scan_period_s, objects=job.objects,
                                return_labels=job.labels)

    def _finish(self, job: LidarJob, token: int) -> None:
        """Run the scan of `job` (this thread) and file its result or exception."""
        result = error = None
        t0 = time.perf_counter()
        try:
            res = self._scan_fn(job)
            lab = None
            if isinstance(res, tuple):  # (cloud, labels) of a debug-label job
                res, lab = res
            result = LidarResult(job.name, job.epoch, job.stamp_ns, res, job.t_capture, lab)
        except BaseException as e:  # surfaced by the next poll / flush
            if self.inline and not isinstance(e, Exception):
                raise  # inline (caller's thread): Ctrl+C / SystemExit propagate at once
            error = e
        dt = time.perf_counter() - t0
        with self._cond:
            self.scan_s += dt
            self.scans += 1
            if error is not None:
                self.errors += 1
                if self._error is None:
                    self._error = error
            elif token == self._discard_token:
                self.discarded += 1
            else:
                self._results.append(result)
                self.completed += 1
            self._busy = False
            self._cond.notify_all()

    def _run(self) -> None:
        while True:
            with self._cond:
                self._cond.wait_for(lambda: self._job is not None or self._closing)
                if self._job is None:  # closing and idle
                    return
                job, token = self._job, self._token
                self._job = None
            with self._turn:
                self._finish(job, token)

__all__ = ["LidarJob", "LidarResult", "LidarWorker"]
