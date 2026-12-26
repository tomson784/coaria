"""Sensor topics of one machine of the scene bridge (`scene_bridge`), under its name:

| sensor        | topics                                                              |
|---------------|---------------------------------------------------------------------|
| camera        | `/<name>/sensors/camera/ego/image_raw`, `camera_info`, `frame_info` |
| LiDAR         | `/<name>/sensors/lidar/<mount>`, `.../frame_info`                   |
| suite         | `/<name>/sensors/<kind>/<sensor>`, `/<name>/machine_io/info`        |
| lockstep only | `/<name>/machine_io/sensor_sync` with a suite, else `/<name>/sensors/sync` |

Messages as in `bridge` (`sensor_convert`, `machine_io.convert`); a header has the acquisition
time and the frame `<name>/<frame>`, so that machines with the same sensors stay apart.

lockstep: every frame of a step is published after its response, then the marker with the counts
of this epoch. realtime: the latest image and cloud win (the replaced ones are counted); suite
frames wait in a bounded queue (the dropped ones are counted)."""
from __future__ import annotations

from collections import deque
from typing import NamedTuple

from coaria.core.contracts import INTERFACE_VERSION, SensorFrame, Stamp
from coaria.core.machine import MachineSchema
from coaria.core.sensors import SensorSetup

from . import sensor_convert as sc
from .bridge import (
    CAMERA_RT_QOS,
    INFO_QOS,
    MAX_IO_STEP_TICKS,
    SENSOR_QOS,
    SENSOR_QUEUE_MIN,
    SYNC_QOS,
    camera_lockstep_qos,
)
from .buffers import LatestSlot
from .camera_out import CAMERA_PREFIX, LIDAR_PREFIX


class Item(NamedTuple):
    frame: SensorFrame
    sequence: int  # of this sensor in its epoch, from 0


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
        self._queue: deque[Item] = deque(maxlen=SENSOR_QUEUE_MIN)
        self.dropped = self.published = 0
        self._counts: dict[str, int] = {}
        self._epoch: int | None = None

    def advertise(self, node, tick_ns: int, lockstep: bool, group) -> None:
        from coaria_io_msgs.msg import MachineIoInfo, SensorFrameInfo, SensorSync
        from sensor_msgs.msg import CameraInfo, Image, PointCloud2

        def pub(kind, topic, qos):
            return node.create_publisher(kind, topic, qos, callback_group=group)

        def qos(hz):
            return camera_lockstep_qos(tick_ns, hz) if lockstep else CAMERA_RT_QOS
        ns, s = f"/{self.name}", self.setup
        self._pub, self._info_pub, self._cam = {}, {}, {}
        for n, spec in self.specs.items():
            self._pub[n] = pub(self.cv.MSG_TYPES[spec.type], self.cv.sensor_topic(ns, spec),
                               SENSOR_QOS)
        for c, d in s.cameras.items():
            n, q = f"{CAMERA_PREFIX}{c}", qos(s.camera_hz)
            self._pub[n] = pub(Image, sc.camera_topic(ns, c, "image_raw"), q)
            self._info_pub[n] = pub(SensorFrameInfo, sc.camera_topic(ns, c, "frame_info"), q)
            self._cam[n] = (pub(CameraInfo, sc.camera_topic(ns, c, "camera_info"), q),
                            sc.camera_info_fields(d["K"], d["res"]))
        for x in s.lidars:
            n, q, topic = f"{LIDAR_PREFIX}{x}", qos(s.lidar_hz), sc.lidar_topic(ns, x)
            self._pub[n] = pub(PointCloud2, topic, q)
            self._info_pub[n] = pub(SensorFrameInfo, f"{topic}/frame_info", q)
        self._Sync = SensorSync
        self._sync_pub = pub(SensorSync, f"{ns}/machine_io/sensor_sync" if s.suite
                             else f"{ns}/sensors/sync", SYNC_QOS) if lockstep else None
        self._io_pub = pub(MachineIoInfo, f"{ns}/machine_io/info", INFO_QOS) if s.suite else None

    def publish_info(self, stamp: Stamp) -> None:
        if self._io_pub is not None:
            self._io_pub.publish(self.cv.info_msg(None, self.setup.suite, INTERFACE_VERSION,
                                                  f"/{self.name}", stamp.ns, schema=self.schema))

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
        return out + [it for s in self._slots.values() if (it := s.take()) is not None]

    @property
    def overwritten(self) -> int:
        return sum(s.overwritten for s in self._slots.values())

    def publish(self, items: list[Item], ns: int, epoch: int) -> None:
        """`items` of the epoch, then (lockstep) the marker of the step that ended at `ns`."""
        if epoch != self._epoch:
            self._epoch, self._counts = epoch, dict.fromkeys(self.names, 0)
        for f, sequence in items:
            if f.stamp.epoch != epoch:
                continue  # taken before a reset
            self._publish_frame(f, sequence)
            self._counts[f.name] += 1
            self.published += 1
        if self._sync_pub is not None:
            m = self._Sync()
            m.header.stamp = self.cv.ns_to_time(ns)
            m.stamp_ns, m.epoch = ns, epoch
            m.sensor_names, m.published = list(self._counts), list(self._counts.values())
            self._sync_pub.publish(m)

    def _publish_frame(self, f: SensorFrame, sequence: int) -> None:
        fid, ns = f"{self.name}/{f.frame_id}", f.stamp.ns
        spec = self.specs.get(f.name)
        if spec is not None:
            msg = self.cv.frame_to_msg(f, spec)
            msg.header.frame_id = fid
            self._pub[f.name].publish(msg)
            return
        if f.name in self._cam:
            pub, fields = self._cam[f.name]
            self._pub[f.name].publish(sc.image_msg(f.payload, ns, fid))
            pub.publish(sc.camera_info_msg(fields, ns, fid))
        else:
            self._pub[f.name].publish(sc.pointcloud2_from_payload(f.payload, f.encoding, ns, fid))
        self._info_pub[f.name].publish(sc.frame_info_msg(f.name, f.stamp.epoch, sequence, ns, fid))


__all__ = ["MAX_IO_STEP_TICKS", "Item", "MachineSensorTopics"]
