"""Sensor topics of one machine of the scene bridge (`scene_bridge`), under its name:

| sensor        | topics                                                              |
|---------------|---------------------------------------------------------------------|
| camera        | `/<name>/sensors/camera/ego/image_raw`, `camera_info`, `frame_info`; `depth` |
| LiDAR         | `/<name>/sensors/lidar/<mount>`, `.../frame_info`                   |
| suite         | `/<name>/sensors/<kind>/<sensor>`, `/<name>/machine_io/info`, `status` |
| lockstep only | `/<name>/machine_io/sensor_sync` with a suite, else `/<name>/sensors/sync` |

Messages as in `bridge` (`sensor_topics`); a header has the acquisition
time and the frame `<name>/<frame>`, so that machines with the same sensors stay apart.

lockstep: every frame of a step is published after its response, then the marker with the counts
of this epoch. realtime: the latest image and cloud win (the replaced ones are counted); suite
frames wait in a bounded queue (the dropped ones are counted). With a compressing transport the
images are encoded and published by a thread of their own (`publish_images`), so that the encoder
does not delay the feedback; in lockstep they go out with the other frames, before the marker."""
from __future__ import annotations

from collections import deque
from collections.abc import Mapping
from typing import NamedTuple

from coaria.core.contracts import SensorFrame, Stamp
from coaria.core.machine import MachineSchema
from coaria.core.sensors import SensorSetup
from coaria.rendering.depth_image import is_depth_frame

from . import sensor_convert as sc
from .buffers import LatestSlot
from .camera_out import CAMERA_PREFIX, LIDAR_PREFIX
from .qos import CAMERA_RT_QOS, camera_lockstep_qos
from .sensor_topics import CameraTopics, LidarTopics, SuiteTopics, SyncTopic

SENSOR_QUEUE_MAX = 2000  # suite frames of one machine that wait for the executor (realtime)


class Item(NamedTuple):
    frame: SensorFrame
    sequence: int  # of this sensor in its epoch, from 0
    depth: SensorFrame | None = None  # the depth image of the same state


class MachineSensorTopics:
    def __init__(self, name: str, setup: SensorSetup, schema: MachineSchema) -> None:
        from .machine_io import convert
        self.name, self.setup, self.schema, self.cv = name, setup, schema, convert
        self.specs = {s.name: s for s in convert.produced(setup.suite)} if setup.suite else {}
        self.names = [*self.specs, *(f"{CAMERA_PREFIX}{c}" for c in setup.cameras),
                      *(f"{LIDAR_PREFIX}{n}" for n in setup.lidars)]
        self._seq: dict[str, int] = {}
        self._seq_epoch: int | None = None
        self._slots = {n: LatestSlot() for n in self.names if n not in self.specs}
        self._queue: deque[Item] = deque(maxlen=SENSOR_QUEUE_MAX)
        self.dropped = 0
        self.apart = False  # the images have a thread of their own
        self._counts: dict[str, int] = {}
        self._epoch: int | None = None
        self._suite = self._cam = self._lidar = self._sync = None  # `advertise`

    def advertise(self, node, tick_ns: int, lockstep: bool, group, transport=None) -> None:
        """`transport`: `camera_encode.CameraTransport` of the images, None: raw."""
        def qos(hz):
            return camera_lockstep_qos(tick_ns, hz) if lockstep else CAMERA_RT_QOS
        ns, s, frames = f"/{self.name}", self.setup, f"{self.name}/"
        self._suite = (SuiteTopics(node, ns, s.suite, lockstep=lockstep, prefix=frames,
                                   group=group) if s.suite else None)
        self._cam = (CameraTopics(node, ns, s.cameras, s.camera_hz, qos(s.camera_hz),
                                  transport=transport, depth=s.depth_cameras, prefix=frames,
                                  group=group) if s.cameras else None)
        self.apart = not lockstep and self._cam is not None and not self._cam.transport.raw
        self._lidar = (LidarTopics(node, ns, s.lidars, qos(s.lidar_hz), prefix=frames,
                                   group=group) if s.lidars else None)
        if self._suite is not None:
            self._sync = self._suite.sync
        else:
            self._sync = SyncTopic(node, f"{ns}/sensors/sync", group) if lockstep else None

    def publish_info(self, stamp: Stamp, remaps: Mapping[str, str] | None = None) -> None:
        """`remaps`: the active topic remaps."""
        if self._suite is not None:
            self._suite.publish_info(stamp.ns, self.schema, topic_map=remaps)

    def publish_status(self, health: Mapping[str, Mapping[str, int]], failed: str | None,
                       commands: Mapping[str, int] | None = None, last_reject: str = "") -> None:
        """`machine_io/status` of a machine with a suite. `commands`, `last_reject`: of its joint
        converter."""
        if self._suite is not None:
            self._suite.publish_health(health, failed, overflow=self.dropped,
                                       queue_max=SENSOR_QUEUE_MAX, commands=commands,
                                       last_reject=last_reject)

    def close(self) -> None:
        if self._cam is not None:
            self._cam.close()

    def transforms(self) -> list:
        """The mounts for /tf_static, with the frames of this machine."""
        out = [*(self.cv.tf_static_for(self.setup.suite).transforms if self.setup.suite else ()),
               *sc.camera_tf_static(self.setup.cameras), *sc.lidar_tf_static(self.setup.lidars)]
        for t in out:
            t.header.frame_id = f"{self.name}/{t.header.frame_id}"
            t.child_frame_id = f"{self.name}/{t.child_frame_id}"
        return out

    # ----------------------------------------------------------------- stepping thread
    def number(self, frames: tuple[SensorFrame, ...]) -> list[Item]:
        """The frames of an observation with their sequence numbers."""
        out = []
        for f in frames:
            if f.stamp.epoch != self._seq_epoch:
                self._seq_epoch, self._seq = f.stamp.epoch, {}
            if is_depth_frame(f):  # right after its image
                out[-1] = out[-1]._replace(depth=f)
                continue
            k = self._seq[f.name] = self._seq.get(f.name, -1) + 1
            out.append(Item(f, k))
        return out

    def put(self, frames: tuple[SensorFrame, ...]) -> None:
        """realtime: for the next `take`."""
        for it in self.number(frames):
            slot = self._slots.get(it.frame.name)
            if slot is not None:
                slot.put(it)
                continue
            self.dropped += len(self._queue) == self._queue.maxlen
            self._queue.append(it)

    # ----------------------------------------------------------------- executor thread
    def take(self) -> list[Item]:
        out = []
        while self._queue:
            out.append(self._queue.popleft())
        return out + self._latest(lambda n: not (self.apart and n.startswith(CAMERA_PREFIX)))

    def _latest(self, wanted) -> list[Item]:
        return [it for n, s in self._slots.items() if wanted(n) and (it := s.take()) is not None]

    def publish_images(self, epoch: int) -> None:
        """realtime with a compressing transport, on the thread of the images: the latest ones.
        A reset during the encoding does not hold the image back; its frame_info has the epoch."""
        for f, sequence, depth in self._latest(lambda n: n.startswith(CAMERA_PREFIX)):
            if f.stamp.epoch == epoch:
                self._cam.publish_frame(f.name.removeprefix(CAMERA_PREFIX), f, sequence, depth)

    @property
    def published(self) -> int:
        """Frames published since the start."""
        return ((self._suite.published if self._suite is not None else 0)
                + sum(x.stats["published"] for x in (self._cam, self._lidar) if x is not None))

    def image_stats(self) -> dict | None:
        """The counters of a compressing transport (`sensor_topics.camera_counters`), else
        None."""
        return None if self._cam is None or self._cam.transport.raw else self._cam.stats

    @property
    def overwritten(self) -> int:
        return sum(s.overwritten for s in self._slots.values())

    def publish(self, items: list[Item], ns: int, epoch: int) -> None:
        """`items` of the epoch, then (lockstep) the marker of the step that ended at `ns`."""
        if epoch != self._epoch:
            self._epoch, self._counts = epoch, dict.fromkeys(self.names, 0)
        for it in items:
            if it.frame.stamp.epoch != epoch:
                continue  # taken before a reset
            self._publish_frame(*it)
            self._counts[it.frame.name] += 1
        if self._sync is not None:
            self._sync.publish(ns, epoch, self._counts)

    def _publish_frame(self, f: SensorFrame, sequence: int, depth: SensorFrame | None) -> None:
        if f.name in self.specs:
            self._suite.publish(f)
        elif f.name.startswith(CAMERA_PREFIX):
            self._cam.publish_frame(f.name.removeprefix(CAMERA_PREFIX), f, sequence, depth)
        else:
            self._lidar.publish_frame(f.name.removeprefix(LIDAR_PREFIX), f, sequence)


__all__ = ["Item", "MachineSensorTopics"]
