"""LiDAR producer of a simulation backend (NumPy + threading; no Genesis).

Shared by `GenesisWheelLoaderBackend` and `SiteJointBackend`. The backend calls, on the physics
thread:

- `due(tick)` after each physics tick (tick counted after the tick: a scan is taken at the
  ticks where tick % (physics_hz // lidar_hz) == 0, never at t = 0 of an episode) and, when
  due, `capture(stamp, terrain_view, parent_T)`: the display heights are copied once (shared
  read-only by all LiDARs of the tick) and handed with the sensor's world pose to one
  `LidarWorker` per LiDAR. lockstep (`wait=True`): the scans run inline on the physics thread
  in `capture` (`LidarWorker(inline=True)`: no worker thread to wait for and
  no GIL contention with it; no scan lost), so the clouds of a LiDAR tick are handed over by
  the `poll` of that same tick; realtime: one worker thread per LiDAR, a LiDAR whose worker is
  still busy skips the tick (counted in `skipped`), the physics thread never waits and does not
  copy for it. Producers that get the same `turn` (a lock) scan one at a time.
  `inline=False` with `wait=True` restores the threaded lockstep (the previous
  scan is waited for before the next).
- `poll()` after each tick: finished scans of the current epoch go into the bounded drain as
  `SensorFrame("lidar_<n>", Stamp(acq_ns, SIM, epoch), "lidar_<n>", "xyzi_f32", (M, 4),
  "float32", "cpu", xyzi)` with the `time.perf_counter()` of the capture; results of another
  epoch are dropped and counted in `reset_dropped`. `fields="xyzirt"` (opt-in,
  provisional): encoding "xyzirt_f32", shape (M, 6), columns x y z intensity ring
  time (ring = channel index as float32, time = s from the scan start by azimuth over the scan
  period 1 / lidar_hz; one sensor pose per scan, motion skew not modelled).
- `reset(epoch)`: drops the clouds not handed over and the scans in flight (`reset_dropped`).

`stats()`: counters plus `capture_ms_mean` (physics thread per LiDAR tick: copy + pose + submit;
lockstep inline: including the scans, threaded: including the waits) and `scan_ms_mean` (wall
time of one scan on the thread that ran it).

The coarse max grid of the ray march (`hmax`) is cached in each worker thread, keyed on
(terrain generation, revision): the generation increases whenever the backend's terrain object
is replaced (a site reset builds a new one), and the last terrain is held by reference so that
neither its identity nor its revision can be confused with a new one.

Geometry: the backend snapshots the machine links / the parked
truck as their visual triangle meshes (`coaria.rendering.lidar_mesh`). With objects other than
"off" the ray-mesh kernel is checked once at construction (`lidar_mesh.check_kernel`: numba,
or NumPy with one warning per process) and `stats()["mesh_kernel"]` names it.
Rate: `lidar_hz` <= `MAX_LIDAR_HZ_3D` (10) with the preset patterns (owner requirement).

By default only the terrain is seen. `objects` "scene" / "all" (opt-in):
the backend passes `capture(..., objects=<snapshot callable>)`, called on
the physics thread at the LiDAR tick only (meshes of the machine links / a truck, spheres of
the rigid grains, the truck bed load: `coaria.rendering.lidar_objects`), and the scan takes the
nearest of terrain and objects. The poses are used to render the sensor only, never put into
an observation. `objects_ms_mean` / `objects_n`: snapshot time per LiDAR tick, object count.

Hit labels (debug, opt-in): after `enable_debug(maxlen)` every
scan also computes the hit label per point (`scan_heightfield(return_labels=True)`) and
`drain_debug()` returns one `LidarDebug` per cloud handed over (labels, object names, the world
pose of the sensor used for the scan). Ground truth for visualisation / tests only: never an
observation or a policy input. The published cloud (`drain`, SensorFrame) is unchanged.
"""
from __future__ import annotations

import threading
import time
from collections import deque
from collections.abc import Callable, Mapping
from typing import Any, NamedTuple

import numpy as np

from coaria.core.contracts import ClockDomain, SensorFrame, Stamp
from coaria.rendering.lidar_model import (
    DEFAULT_PATTERN,
    LIDAR_FIELDS,
    MAX_LIDAR_HZ_3D,
    PRESETS,
    LidarPattern,
    lidar_pattern,
    mount_T,
)
from coaria.rendering.lidar_objects import (
    LIDAR_OBJECTS,
    LidarObjects,
)
from coaria.rendering.lidar_worker import LidarJob, LidarWorker
from coaria.robots.lidar_mounts import LidarMount, lidar_mount
from coaria.terrain.raycast import warm_up

LIDAR_ENCODING = "xyzi_f32"
LIDAR_ENCODINGS = {"xyzi": "xyzi_f32", "xyzirt": "xyzirt_f32"}  # by `fields`
FLUSH_TIMEOUT_S = 60.0  # a scan takes tens of ms (generic16 / generic32 on the host CPU)


class LidarDebug(NamedTuple):
    """Debug record of one cloud (`LidarProducer.enable_debug`): ground truth for rendering /
    tests only, never an observation."""
    name: str  # "lidar_<n>" (as the SensorFrame)
    epoch: int
    stamp_ns: int  # acquisition time, = the SensorFrame stamp
    labels: np.ndarray  # int32 (M,) per point of the cloud (lidar_model LABEL_* or object index)
    object_names: tuple[str, ...]  # name of object index k (LidarObjects.object_names)
    sensor_T: np.ndarray  # 4x4 world pose of the LiDAR frame used for the scan


def lidar_name(mount_name: str) -> str:
    """Sensor / frame name of a LiDAR mount (`lidar_<name>`)."""
    return f"lidar_{mount_name}"


def validate_lidar_config(model: str, lidars, physics_hz: int, lidar_hz: int,
                          pattern: str | LidarPattern = DEFAULT_PATTERN,
                          fields: str = "xyzi", objects: str = "off") -> dict[str, LidarMount]:
    """The mounts of `lidars` on `model` (ValueError for an unknown name or model, a
    `lidar_hz` that does not divide `physics_hz` or is above `MAX_LIDAR_HZ_3D` with a preset
    pattern, an unknown preset, fields or objects mode, or a repeated name)."""
    names = tuple(lidars)
    if len(set(names)) != len(names):
        raise ValueError(f"lidars: repeated names in {names}")
    mounts = {n: lidar_mount(model, n) for n in names}
    if type(lidar_hz) is not int or lidar_hz < 1 or physics_hz % lidar_hz:
        raise ValueError(f"lidar_hz must be a positive integer dividing physics_hz "
                         f"{physics_hz}, got {lidar_hz!r}")
    if not isinstance(pattern, LidarPattern) and pattern not in PRESETS:
        raise ValueError(f"unknown lidar_pattern {pattern!r} (presets: {sorted(PRESETS)})")
    if not isinstance(pattern, LidarPattern) and lidar_hz > MAX_LIDAR_HZ_3D:
        raise ValueError(f"lidar_hz {lidar_hz} is above {MAX_LIDAR_HZ_3D} Hz, the scan rate cap "
                         f"of the 3D LiDAR presets")
    if fields not in LIDAR_FIELDS:
        raise ValueError(f"unknown lidar_fields {fields!r} (choose from {LIDAR_FIELDS})")
    if objects not in LIDAR_OBJECTS:
        raise ValueError(f"unknown lidar_objects {objects!r} (choose from {LIDAR_OBJECTS})")
    return mounts


class LidarProducer:
    """Scans, hand-over and counters of the LiDARs of one backend (see the module doc)."""

    def __init__(self, model: str, lidars, *, physics_hz: int, lidar_hz: int,
                 pattern: str | LidarPattern = DEFAULT_PATTERN, wait: bool = False,
                 inline: bool | None = None, fields: str = "xyzi", objects: str = "off",
                 worker_factory: Callable[[str], LidarWorker] | None = None,
                 turn: threading.Lock | None = None) -> None:
        self.mounts = validate_lidar_config(model, lidars, physics_hz, lidar_hz, pattern,
                                            fields, objects)
        self.objects = objects  # "off" | "scene" | "all": what the backend passes to capture
        # with objects: the ray-mesh kernel of the machine / truck meshes, checked once here
        # (numba, or NumPy with one warning; lidar_mesh.check_kernel), reported in stats()
        self.mesh_kernel = ""
        if objects != "off":
            from coaria.rendering.lidar_mesh import check_kernel
            self.mesh_kernel = check_kernel()
        self.names = tuple(self.mounts)
        self.every = physics_hz // lidar_hz
        self.fields = fields
        self.encoding = LIDAR_ENCODINGS[fields]
        self.scan_period_s = 1.0 / lidar_hz
        self.pattern = lidar_pattern(pattern)
        self.wait = bool(wait)
        # lockstep scans inline by default; realtime always keeps the worker threads
        self.inline = self.wait if inline is None else (bool(inline) and self.wait)
        self._factory = worker_factory or (
            lambda n: LidarWorker(name=f"coaria-{lidar_name(n)}", inline=self.inline, turn=turn))
        self._workers: dict[str, LidarWorker] = {}
        self._drain: deque | None = None
        self._debug: deque | None = None  # LidarDebug records (enable_debug)
        self._debug_meta: dict[tuple[str, int, int], tuple] = {}  # (name, epoch, ns) -> names, T
        self.epoch = 0
        self._terrain_ref: Any = None  # underlying terrain object of the last capture
        self._terrain_gen = 0
        # counters (read by the bridge from the backend: lidar_skipped / _drain_dropped /
        # _reset_dropped)
        self.submitted = 0
        self.skipped = 0  # realtime: worker busy, LiDAR tick skipped
        self.delivered = 0  # clouds put into the drain (or dropped there for lack of one)
        self.drain_dropped = 0  # drain full: oldest dropped
        self.reset_dropped = 0  # not handed over before a reset (drain, in flight, old epoch)
        self.capture_s = 0.0  # physics thread: copy + pose + submit (incl. inline scans / waits)
        self.captures = 0
        self.objects_s = 0.0  # physics thread: object snapshot (part of capture_s)
        self.objects_n = 0  # objects (boxes + spheres + fields + mesh instances), last snapshot
        self._scan_s_closed = 0.0  # scan time / count of the workers already closed
        self._scans_closed = 0

    # ------------------------------------------------------------------ physics thread
    def due(self, tick: int) -> bool:
        return tick > 0 and tick % self.every == 0

    def _worker(self, name: str) -> LidarWorker:
        w = self._workers.get(name)
        if w is None:
            w = self._workers[name] = self._factory(name)
        return w

    def capture(self, stamp: Stamp, terrain: Any,
                parent_T: Callable[[str], np.ndarray] | Mapping[str, np.ndarray],
                objects: Callable[[], LidarObjects | None] | LidarObjects | None = None
                ) -> int:
        """Start the scans of this LiDAR tick. `terrain`: the display terrain (heights,
        x0, y0, cell, revision; e.g. an OverlayTerrainView); `parent_T`: world pose (4x4) of a
        mount parent frame by name; `objects`: the bodies seen besides
        the terrain, or a callable that snapshots them (called once, on this thread, only when
        a scan starts). Returns the number of scans started."""
        t0 = time.perf_counter()
        workers = {n: self._worker(n) for n in self.names}
        todo = [n for n in self.names if self.wait or not workers[n].busy]
        self.skipped += len(self.names) - len(todo)
        started = 0
        if todo:
            base = getattr(terrain, "_t", terrain)
            if base is not self._terrain_ref:
                self._terrain_ref = base
                self._terrain_gen += 1
            h = np.array(terrain.height, copy=True)
            h.flags.writeable = False
            key = (self._terrain_gen, int(terrain.revision))
            x0, y0, cell = float(terrain.x0), float(terrain.y0), float(terrain.cell)
            # outside the grid: the flat ground at the terrain's floor (the drawn ground plane)
            ground_z = float(getattr(base, "base_mean", 0.0))
            get = parent_T.__getitem__ if isinstance(parent_T, Mapping) else parent_T
            objs = None
            if objects is not None:
                t1 = time.perf_counter()
                objs = objects() if callable(objects) else objects
                self.objects_s += time.perf_counter() - t1
                self.objects_n = 0 if objs is None else len(objs)
            poses: dict[str, np.ndarray] = {}
            for n in todo:
                m = self.mounts[n]
                if m.parent not in poses:
                    poses[m.parent] = np.asarray(get(m.parent), dtype=float).reshape(4, 4)
                T = poses[m.parent] @ mount_T(m)
                dbg = self._debug is not None
                if dbg:
                    self._debug_meta[(n, stamp.epoch, stamp.ns)] = (
                        () if objs is None else objs.object_names(), T.copy())
                job = LidarJob(n, stamp.epoch, stamp.ns, h, x0, y0, cell, T, self.pattern,
                               t_capture=t0, hmax_key=key, ground_z=ground_z,
                               fields=self.fields, scan_period_s=self.scan_period_s,
                               objects=objs, labels=dbg)
                if workers[n].submit(job, wait=self.wait):
                    started += 1
                else:  # cannot happen without a timeout; counted as the worker does
                    self.skipped += 1
                    self._debug_meta.pop((n, stamp.epoch, stamp.ns), None)
        self.submitted += started
        self.capture_s += time.perf_counter() - t0
        self.captures += 1
        return started

    def poll(self) -> int:
        """Hand over the finished scans (non-blocking). Returns the clouds handed over."""
        n = 0
        for w in self._workers.values():
            for r in w.poll():
                n += self._push(r)
        return n

    def flush(self, timeout: float | None = FLUSH_TIMEOUT_S) -> int:
        """Wait for the scans in flight and hand them over in their epoch. Returns the clouds
        handed over (also those finished earlier and not yet polled)."""
        n = 0
        for w in self._workers.values():
            for r in w.flush(timeout):
                n += self._push(r)
        return n

    def _push(self, r) -> int:
        meta = self._debug_meta.pop((r.name, r.epoch, r.stamp_ns), None)
        if r.epoch != self.epoch:
            self.reset_dropped += 1
            return 0
        lab = getattr(r, "labels", None)
        if self._debug is not None and meta is not None and lab is not None:
            self._debug.append(LidarDebug(lidar_name(r.name), r.epoch, int(r.stamp_ns), lab,
                                          meta[0], meta[1]))
        self.delivered += 1
        d = self._drain
        if d is None:
            return 0
        xyzi = r.xyzi
        xyzi.flags.writeable = False  # the worker never touches it again; consumers must not
        ln = lidar_name(r.name)
        if len(d) >= d.maxlen:
            self.drain_dropped += 1  # deque(maxlen) drops the oldest on append
        d.append((SensorFrame(ln, Stamp(int(r.stamp_ns), ClockDomain.SIM, r.epoch), ln,
                              self.encoding, tuple(xyzi.shape), "float32", "cpu", xyzi),
                  float(r.t_capture)))
        return 1

    def reset(self, epoch: int) -> None:
        """New episode `epoch`: drop the clouds not handed over and the scans in flight."""
        if self._drain is not None:
            self.reset_dropped += len(self._drain)
            self._drain.clear()
        for w in self._workers.values():
            self.reset_dropped += w.discard()
        self._debug_meta.clear()
        if self._debug is not None:
            self._debug.clear()
        self.epoch = int(epoch)

    # ------------------------------------------------------------------ hand-over
    def enable_drain(self, maxlen: int = 16) -> None:
        if maxlen < 1:
            raise ValueError("maxlen must be >= 1")
        self._drain = deque(maxlen=maxlen)
        warm_up()  # not at the first scan

    def enable_debug(self, maxlen: int = 16) -> None:
        """Debug hit labels from the next scan on (module doc); bounded (oldest dropped)."""
        if maxlen < 1:
            raise ValueError("maxlen must be >= 1")
        self._debug = deque(maxlen=maxlen)

    def drain_debug(self) -> list[LidarDebug]:
        d = self._debug
        if not d:
            return []
        out = list(d)
        d.clear()
        return out

    def drain(self) -> list[tuple[SensorFrame, float]]:
        d = self._drain
        if not d:
            return []
        out = list(d)
        d.clear()
        return out

    def extrinsics(self, parent_name: Callable[[str], str],
                   parent_offset: Callable[[str], np.ndarray] | None = None
                   ) -> dict[str, dict]:
        """{name: {"parent": parent_name(mount.parent), "T": 4x4 LiDAR frame in it}};
        `parent_offset(parent)`: optional 4x4 of the mount's parent frame in the published
        parent frame (e.g. the wheel loader's base link in rear_body)."""
        out = {}
        for n, m in self.mounts.items():
            T = mount_T(m)
            if parent_offset is not None:
                T = np.asarray(parent_offset(m.parent), dtype=float) @ T
            out[n] = {"parent": parent_name(m.parent), "T": T}
        return out

    def stats(self) -> dict[str, float]:
        scan_s, scans = self._scan_s_closed, self._scans_closed
        for w in list(self._workers.values()):  # may be read from another thread
            ws, wn = w.scan_time()
            scan_s += ws
            scans += wn
        return {"submitted": self.submitted, "skipped": self.skipped,
                "delivered": self.delivered, "drain_dropped": self.drain_dropped,
                "reset_dropped": self.reset_dropped, "captures": self.captures,
                "capture_ms_mean": (1e3 * self.capture_s / self.captures
                                    if self.captures else 0.0),
                "scans": scans, "scan_ms_mean": 1e3 * scan_s / scans if scans else 0.0,
                "inline": int(self.inline),
                "objects_ms_mean": (1e3 * self.objects_s / self.captures
                                    if self.captures else 0.0),
                "objects_n": self.objects_n,
                **({"mesh_kernel": self.mesh_kernel} if self.mesh_kernel else {})}

    def close(self) -> None:
        """Stop the worker threads (after the scans in flight); a later capture restarts
        them. Their unpolled results are dropped and counted in `reset_dropped`."""
        for w in self._workers.values():
            self.reset_dropped += w.discard()
            w.close()
            ws, wn = w.scan_time()
            self._scan_s_closed += ws
            self._scans_closed += wn
        self._workers.clear()
        self._debug_meta.clear()


__all__ = ["LIDAR_ENCODING", "LIDAR_ENCODINGS", "LIDAR_OBJECTS",
           "MAX_LIDAR_HZ_3D", "LidarDebug", "LidarProducer",
           "lidar_name",
           "validate_lidar_config"]
