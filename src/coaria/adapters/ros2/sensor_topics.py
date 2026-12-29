"""The sensor topics of one machine, the same for both SIM bridges (`bridge`, `scene_bridge`):
cameras (`CameraTopics`), LiDARs (`LidarTopics`), the sensors of a suite (`SuiteTopics`) and the
lockstep marker (`SyncTopic`).

They convert a `SensorFrame` and publish it with what belongs to it. Which frame goes out when, the
sequence numbers and the counts per epoch are the bridge's. `prefix` is put before the frame names
(`<name>/` in a scene with several machines). Messages: `sensor_convert`, `machine_io.convert`.

An object is used by one thread at a time."""
from __future__ import annotations

import time
from collections import deque
from collections.abc import Iterable, Mapping
from typing import Any

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue

from coaria.core.contracts import INTERFACE_VERSION, SensorFrame

from . import sensor_convert as sc
from .camera_encode import CameraTransport, make_encoder
from .mapping import ns_to_time
from .qos import INFO_QOS, SENSOR_QOS, STATUS_QOS, SYNC_QOS

VIDEO = ("h264", "hevc")


def camera_counters(samples: int) -> dict[str, Any]:
    """The counters that `CameraTopics` adds to; times in seconds, `encode_ms`: the last
    `samples` encoding times."""
    return {"published": 0, "convert_s": 0.0, "publish_s": 0.0, "depth_published": 0,
            "depth_convert_s": 0.0, "depth_publish_s": 0.0, "encoded": 0, "encode_s": 0.0,
            "encode_ms": deque(maxlen=samples), "encoded_bytes": 0, "keyframes": 0,
            "packet_mismatch": 0}


class CameraTopics:
    """`<ns>/sensors/camera/<cam>/`: the image, `camera_info`, `frame_info` and `depth` of the
    cameras in `depth`. `cameras`: by name, with "K" and "res". An image goes out on the topic of
    the `transport` alone; one encoder per camera."""

    def __init__(self, node, ns: str, cameras: Mapping[str, Mapping[str, Any]], hz: int, qos, *,
                 transport: CameraTransport | None = None, depth: Iterable[str] = (),
                 prefix: str = "", group=None, stats: dict[str, Any] | None = None) -> None:
        from coaria_io_msgs.msg import SensorFrameInfo
        from sensor_msgs.msg import CameraInfo, Image
        self.transport = transport or CameraTransport()
        self.stats = camera_counters(1000) if stats is None else stats
        self.prefix = prefix
        if self.transport.raw:
            img_type = Image
        elif self.transport.transport in VIDEO:
            from ffmpeg_image_transport_msgs.msg import FFMPEGPacket as img_type
        else:
            from sensor_msgs.msg import CompressedImage as img_type

        def pub(kind, cam, leaf):
            return node.create_publisher(kind, sc.camera_topic(ns, cam, leaf), qos,
                                         callback_group=group)
        self.img = {c: pub(img_type, c, self.transport.topic_leaf) for c in cameras}
        self.info = {c: pub(CameraInfo, c, "camera_info") for c in cameras}
        self.meta = {c: pub(SensorFrameInfo, c, "frame_info") for c in cameras}
        self.depth = {c: pub(Image, c, "depth") for c in depth}
        self.info_fields = {c: sc.camera_info_fields(d["K"], d["res"]) for c, d in cameras.items()}
        self.enc = {} if self.transport.raw else {
            c: make_encoder(self.transport, *(int(v) for v in d["res"]), hz)
            for c, d in cameras.items()}
        self._enc_epoch: dict[str, int] = {}

    def publish_frame(self, cam: str, f: SensorFrame, sequence: int,
                      depth: SensorFrame | None = None) -> tuple[float, float]:
        """An image with its depth image, `camera_info` and `frame_info`, all with its
        acquisition time. Returns the `perf_counter` before and after the publishing of the
        image."""
        st, ns, fid = self.stats, f.stamp.ns, self.prefix + f.frame_id
        t0 = time.perf_counter()
        msgs = ([sc.image_msg(f.payload, ns, fid)] if self.transport.raw
                else self._encode(cam, f, fid))
        t1 = time.perf_counter()
        for msg in msgs:
            self.img[cam].publish(msg)
        t2 = time.perf_counter()
        if depth is not None and cam in self.depth:
            ta = time.perf_counter()
            dmsg = sc.depth_image_msg(depth.payload, ns, fid)
            tb = time.perf_counter()
            self.depth[cam].publish(dmsg)
            st["depth_convert_s"] += tb - ta
            st["depth_publish_s"] += time.perf_counter() - tb
            st["depth_published"] += 1
        self.info[cam].publish(sc.camera_info_msg(self.info_fields[cam], ns, fid))
        self.meta[cam].publish(sc.frame_info_msg(f.name, f.stamp.epoch, sequence, ns, fid))
        st["convert_s"] += t1 - t0
        st["publish_s"] += t2 - t1
        st["published"] += 1
        return t1, t2

    def _encode(self, cam: str, f: SensorFrame, fid: str) -> list:
        """The transport's messages of one frame. H.264 / HEVC: a keyframe
        first in every epoch (late joiners and a reset start decodable); the packet pts maps
        back to the frame (one packet per frame with the low-latency settings)."""
        st, enc = self.stats, self.enc[cam]
        video = self.transport.transport in VIDEO
        if video and self._enc_epoch.get(cam) != f.stamp.epoch:
            self._enc_epoch[cam] = f.stamp.epoch
            enc.force_keyframe()
        out = enc.encode(f.payload)
        msgs = []
        for e in out:
            st["encode_s"] += e.encode_s
            st["encode_ms"].append(1e3 * e.encode_s)
            st["encoded_bytes"] += len(e.data)
            st["encoded"] += 1
            if video:
                st["keyframes"] += e.keyframe
                msgs.append(sc.ffmpeg_packet_msg(e.data, e.format, e.width, e.height, e.pts,
                                                 e.flags, f.stamp.ns, fid))
            else:
                msgs.append(sc.compressed_image_msg(e.data, e.format, f.stamp.ns, fid))
        if video and len(out) != 1:
            st["packet_mismatch"] += 1  # not one packet for this frame (counted, published)
        return msgs

    def close(self) -> None:
        for e in self.enc.values():
            if hasattr(e, "close"):
                e.close()


class LidarTopics:
    """`<ns>/sensors/lidar/<name>` and its `frame_info`."""

    def __init__(self, node, ns: str, lidars: Iterable[str], qos, *, prefix: str = "",
                 group=None, stats: dict[str, Any] | None = None) -> None:
        from coaria_io_msgs.msg import SensorFrameInfo
        from sensor_msgs.msg import PointCloud2
        self.prefix = prefix
        self.stats = ({"published": 0, "convert_s": 0.0, "publish_s": 0.0} if stats is None
                      else stats)
        self.cloud, self.meta = {}, {}
        for n in lidars:
            topic = sc.lidar_topic(ns, n)
            self.cloud[n] = node.create_publisher(PointCloud2, topic, qos, callback_group=group)
            self.meta[n] = node.create_publisher(SensorFrameInfo, f"{topic}/frame_info", qos,
                                                 callback_group=group)

    def publish_frame(self, name: str, f: SensorFrame, sequence: int) -> None:
        st, ns, fid = self.stats, f.stamp.ns, self.prefix + f.frame_id
        t0 = time.perf_counter()
        msg = sc.pointcloud2_from_payload(f.payload, f.encoding, ns, fid)
        t1 = time.perf_counter()
        self.cloud[name].publish(msg)
        st["publish_s"] += time.perf_counter() - t1
        st["convert_s"] += t1 - t0
        self.meta[name].publish(sc.frame_info_msg(f.name, f.stamp.epoch, sequence, ns, fid))
        st["published"] += 1


class SyncTopic:
    """lockstep: how many frames of every sensor are out in this epoch, after those of a step."""

    def __init__(self, node, topic: str, group=None) -> None:
        from coaria_io_msgs.msg import SensorSync
        self._Msg = SensorSync
        self._pub = node.create_publisher(SensorSync, topic, SYNC_QOS, callback_group=group)

    def publish(self, ns: int, epoch: int, counts: Mapping[str, int]) -> None:
        m = self._Msg()
        m.header.stamp = ns_to_time(ns)
        m.stamp_ns, m.epoch = ns, epoch
        m.sensor_names, m.published = list(counts), list(counts.values())
        self._pub.publish(m)


class SuiteTopics:
    """The sensors of `suite` and `<ns>/machine_io/`: `info`, `status` and in lockstep
    `sensor_sync`."""

    def __init__(self, node, ns: str, suite, *, lockstep: bool, prefix: str = "", group=None,
                 status: bool = True) -> None:
        from coaria_io_msgs.msg import MachineIoInfo

        from .machine_io import convert
        self.cv, self.ns, self.suite, self.prefix = convert, ns, suite, prefix
        self.lockstep = lockstep
        self.specs = {s.name: s for s in convert.produced(suite)}
        self.pubs = {n: node.create_publisher(convert.MSG_TYPES[s.type],
                                              convert.sensor_topic(ns, s), SENSOR_QOS,
                                              callback_group=group)
                     for n, s in self.specs.items()}
        self.info_pub = node.create_publisher(MachineIoInfo, f"{ns}/machine_io/info", INFO_QOS,
                                              callback_group=group)
        self.status_pub = node.create_publisher(
            DiagnosticStatus, f"{ns}/machine_io/status", STATUS_QOS,
            callback_group=group) if status else None
        self.sync = (SyncTopic(node, f"{ns}/machine_io/sensor_sync", group) if lockstep
                     else None)
        self.published = 0

    def publish(self, f: SensorFrame) -> None:
        msg = self.cv.frame_to_msg(f, self.specs[f.name])
        if self.prefix:
            msg.header.frame_id = self.prefix + msg.header.frame_id
        self.pubs[f.name].publish(msg)
        self.published += 1

    def publish_info(self, ns: int, schema, profile=None,
                     topic_map: Mapping[str, str] | None = None) -> None:
        self.info_pub.publish(self.cv.info_msg(profile, self.suite, INTERFACE_VERSION, self.ns,
                                               ns, schema=schema, topic_map=dict(topic_map or {})))

    def publish_health(self, health: Mapping[str, Mapping[str, int]], failed: str | None, *,
                       overflow: int, queue_max: int, profile=None,
                       commands: Mapping[str, int] | None = None, last_reject: str = "",
                       eval_gt_published: int = 0, warning: str = "") -> None:
        """`machine_io/status`. `health`: the counters of every sensor; `overflow`: frames
        dropped before they were published; `commands` / `last_reject`: of the RAW commands."""
        cnt = commands or {}
        dropped = sum(h["dropped"] for h in health.values())
        values = {"profile": profile.schema_id if profile is not None else "",
                  "profile_sha256": profile.sha256 if profile is not None else "",
                  "suite": self.suite.full_id, "raw_accepted": cnt.get("accepted", 0),
                  "raw_rejected": cnt.get("rejected", 0), "raw_expired": cnt.get("expired", 0),
                  "raw_last_reject": last_reject,
                  "sensor_acquired": sum(h["acquired"] for h in health.values()),
                  "sensor_dropped": dropped, "sensor_published": self.published,
                  "sensor_queue_overflow": overflow, "eval_gt_published": eval_gt_published}
        for name, h in health.items():
            values[f"sensor.{name}"] = (f"acquired={h['acquired']} dropped={h['dropped']} "
                                        f"unsupported={h['unsupported']}")
        values["sensor_queue_max"] = queue_max
        if failed is not None:
            level, message = DiagnosticStatus.ERROR, f"bridge failed: {failed}"
        elif self.lockstep and overflow:  # lockstep promises every message of a step
            level, message = DiagnosticStatus.ERROR, (f"lockstep: {overflow} sensor frames "
                                                      "dropped (queue overflow)")
        elif warning:
            level, message = DiagnosticStatus.WARN, warning
        elif overflow or dropped:
            level, message = DiagnosticStatus.WARN, "sensor frames dropped"
        else:
            level, message = DiagnosticStatus.OK, "running"
        self.status_pub.publish(DiagnosticStatus(
            level=level, name=f"coaria_machine_io/{self.ns.removeprefix('/')}", message=message,
            hardware_id="simulation",
            values=[KeyValue(key=k, value=str(v)) for k, v in values.items()]))


__all__ = ["CameraTopics", "LidarTopics", "SuiteTopics", "SyncTopic", "camera_counters"]
