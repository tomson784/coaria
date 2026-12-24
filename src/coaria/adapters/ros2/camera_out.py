"""Camera frames and LiDAR clouds between the physics thread and the ROS executor (ROS-free).

The physics thread hands every camera frame it takes from the backend (`drain_frames()`) to
`CameraOut.collect`; it never converts or publishes. The executor thread takes them with
`take()` and publishes.

- realtime: one `LatestSlot` per camera (latest wins; overwritten frames are counted). The
  physics thread never blocks on the executor.
- lockstep: one bounded FIFO for all cameras (acquisition order). Every frame collected
  during a step is published after that step (async rendering: one render late, see the
  bridge); if the FIFO is full the oldest is dropped and counted (`overflow`), which the bridge
  reports as an ERROR (lockstep promises no loss).

Each frame gets a per-camera `sequence` in its epoch at collection (acquisition order), so a
gap seen by a subscriber means a frame was lost after collection (overwritten in a realtime
slot, or lost in transport). Not a gap: a camera tick the renderer skipped (realtime: no frame
is produced), and a frame the backend's bounded drain dropped before collection (counted in
the backend's `drain_dropped`, bridge status `camera_drain_dropped`; lockstep: ERROR).
Ownership: the backend hands over arrays it never writes again; this class only passes the
references on.

Depth images (opt-in `depth`): the backend puts the depth frame of a camera
(`SensorFrame` of the same name and stamp, encoding "32FC1") right after its colour frame;
`collect` attaches it to that colour frame's item (`CameraItem.depth`), so both are published
together with the same header, sequence and frame_info. A depth frame that does not follow its
colour frame (the colour frame was dropped by the backend's bounded drain) is dropped and
counted (`depth_orphaned`); a colour frame of a depth camera without its depth is counted
(`depth_missing`) and published without depth.

`LidarOut` is the same hand-over for the LiDAR clouds of `drain_lidar()` (sensor
names `lidar_<name>`): a separate instance, so that neither drops the other's frames as
unknown. Its skipped scans (realtime: worker busy) are counted by the backend
(`lidar_skipped`), not here.
"""
from __future__ import annotations

import threading
from collections import deque
from dataclasses import dataclass

from coaria.core.contracts import SensorFrame
from coaria.rendering.depth_image import is_depth_frame

from .buffers import LatestSlot

CAMERA_PREFIX = "camera_"
LIDAR_PREFIX = "lidar_"


@dataclass(frozen=True, slots=True)
class CameraItem:
    cam: str  # sensor name without the prefix ("camera_" / "lidar_")
    frame: SensorFrame
    sequence: int  # per camera, per epoch, from 0
    t_capture: float  # time.perf_counter() of the capture start (physics process)
    depth: SensorFrame | None = None  # the depth frame of the same render


class CameraOut:
    def __init__(self, cameras: tuple[str, ...], *, lockstep: bool, fifo_max: int,
                 prefix: str = CAMERA_PREFIX, depth: tuple[str, ...] = ()) -> None:
        if fifo_max < 1:
            raise ValueError("fifo_max must be >= 1")
        self.prefix = prefix
        self.cameras = tuple(cameras)
        self.depth = frozenset(depth)
        if not self.depth <= set(self.cameras):
            raise ValueError(f"depth cameras {sorted(self.depth - set(self.cameras))} are not "
                             f"among {self.cameras}")
        self.depth_orphaned = 0  # depth frames without their colour frame (dropped)
        self.depth_missing = 0  # colour frames of a depth camera without depth
        self.lockstep = lockstep
        self.fifo_max = fifo_max
        self._slots: dict[str, LatestSlot[CameraItem]] = {c: LatestSlot() for c in cameras}
        self._fifo: deque[CameraItem] = deque()
        self._lock = threading.Lock()
        self._epoch: int | None = None
        self._next_seq = dict.fromkeys(self.cameras, 0)
        self.collected = 0
        self.overflow = 0  # lockstep: frames dropped because the FIFO was full
        self.unknown = 0  # frames of a camera that was not configured (ignored)
        self.cleared = 0  # frames dropped by a reset

    # ------------------------------------------------------------------ physics thread
    def collect(self, items) -> None:
        """`items`: (SensorFrame, t_capture) pairs from the backend's `drain_frames()`."""
        items = list(items)
        i = 0
        while i < len(items):
            frame, t_cap = items[i]
            i += 1
            name = frame.name
            if is_depth_frame(frame):
                self.depth_orphaned += 1  # not right after its colour frame
                continue
            depth = None
            if i < len(items):
                nxt = items[i][0]
                if is_depth_frame(nxt) and nxt.name == name and nxt.stamp == frame.stamp:
                    depth = nxt
                    i += 1
            if not name.startswith(self.prefix):
                self.unknown += 1
                continue
            cam = name.removeprefix(self.prefix)
            if cam not in self._slots:
                self.unknown += 1
                continue
            ep = frame.stamp.epoch
            if ep != self._epoch:
                self._epoch = ep
                self._next_seq = dict.fromkeys(self.cameras, 0)
            seq = self._next_seq[cam]
            self._next_seq[cam] = seq + 1
            if cam in self.depth:
                if depth is None:
                    self.depth_missing += 1
            else:
                if depth is not None:
                    self.unknown += 1  # depth of a camera not configured for depth: ignored
                depth = None
            item = CameraItem(cam, frame, seq, float(t_cap), depth)
            self.collected += 1
            if self.lockstep:
                with self._lock:
                    if len(self._fifo) >= self.fifo_max:
                        self._fifo.popleft()
                        self.overflow += 1
                    self._fifo.append(item)
            else:
                self._slots[cam].put(item)

    def clear(self) -> int:
        """Reset: drop every frame not yet taken. Returns how many."""
        n = 0
        with self._lock:
            n += len(self._fifo)
            self._fifo.clear()
        for s in self._slots.values():
            n += s.take() is not None
        self.cleared += n
        return n

    # ------------------------------------------------------------------ executor thread
    def take(self) -> list[CameraItem]:
        """Frames to publish now, in acquisition order."""
        if self.lockstep:
            with self._lock:
                out = list(self._fifo)
                self._fifo.clear()
            return out
        out = [it for it in (s.take() for s in self._slots.values()) if it is not None]
        out.sort(key=lambda it: it.frame.stamp.ns)
        return out

    @property
    def overwritten(self) -> int:
        """realtime: frames replaced in a slot before the executor took them."""
        return sum(s.overwritten for s in self._slots.values())

    def __len__(self) -> int:
        with self._lock:
            return len(self._fifo)


class LidarOut(CameraOut):
    """`CameraOut` for LiDAR clouds (`lidar_<name>` frames of `drain_lidar()`)."""

    def __init__(self, lidars: tuple[str, ...], *, lockstep: bool, fifo_max: int) -> None:
        super().__init__(lidars, lockstep=lockstep, fifo_max=fifo_max, prefix=LIDAR_PREFIX)

    @property
    def lidars(self) -> tuple[str, ...]:
        return self.cameras


LidarItem = CameraItem

__all__ = ["CAMERA_PREFIX", "LIDAR_PREFIX", "CameraItem", "CameraOut", "LidarItem", "LidarOut"]
