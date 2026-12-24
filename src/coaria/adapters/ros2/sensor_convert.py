"""Camera / LiDAR message conversions of the SIM bridge.

The layout helpers (`camera_info_fields`, `pack_xyzi`, `unpack_xyzi`, `XYZI_FIELDS`,
`pack_xyzirt`, `unpack_xyzirt`, `XYZIRT_FIELDS`) are
ROS-free and tested on the host; the message builders import the ROS message packages lazily
(sensor_msgs; coaria_io_msgs for `SensorFrameInfo`).

| sensor | topic                                   | message                           |
|--------|-----------------------------------------|-----------------------------------|
| camera | <ns>/sensors/camera/<cam>/image_raw     | sensor_msgs/Image (rgb8)          |
|        | .../image_raw/compressed, /zstd, /ffmpeg | CompressedImage / FFMPEGPacket (opt-in, --camera-transport) |
| camera | <ns>/sensors/camera/<cam>/camera_info   | sensor_msgs/CameraInfo            |
| camera | <ns>/sensors/camera/<cam>/frame_info    | coaria_io_msgs/SensorFrameInfo    |
| depth  | <ns>/sensors/camera/<cam>/depth         | sensor_msgs/Image (32FC1, opt-in) |
| lidar  | <ns>/sensors/lidar/<name>               | sensor_msgs/PointCloud2 (x y z i) |
| lidar  | <ns>/sensors/lidar/<name>/frame_info    | coaria_io_msgs/SensorFrameInfo    |

header.stamp = ACQUISITION time (simulation clock of the state the image shows), not publish
time; header.frame_id = `camera_<cam>_optical` (REP-103 optical frame: z forward, x right,
y down). Images carry no epoch: `frame_info` (same header) carries the epoch and the per-epoch
sequence. No ground truth passes here (only what a real camera would deliver).
Depth (opt-in per camera): 32FC1, metres along the optical axis (REP-118 z), +inf
where nothing was drawn up to the far plane; same header as the camera's image_raw.
LiDAR: unorganised cloud (height 1) in the LiDAR frame `lidar_<name>` (REP-103:
x forward, y left, z up), x y z intensity float32; header.stamp = acquisition time of the scan.
Opt-in (bridge `--lidar-fields xyzirt`, frame encoding "xyzirt_f32",
provisional until the real-machine integrator agrees): Velodyne-style x y z intensity (float32,
offsets 0 / 4 / 8 / 12) + ring (uint16, offset 16, the pattern channel index) + time (float32, offset 18, s
from the scan start = header.stamp; nominal, one sensor pose per scan, no motion skew),
packed point_step 22.

Copies (none is zero-copy): `image_msg` copies the frame's bytes once into the message's
`array.array` (`frombytes`); rclpy copies again when it serialises at `publish()`.
"""
from __future__ import annotations

import array
from collections.abc import Sequence

import numpy as np

# PointCloud2 field layout: (name, byte offset, sensor_msgs/PointField datatype, count).
# datatype 7 = FLOAT32 (sensor_msgs/PointField constants)
UINT16 = 4
FLOAT32 = 7
XYZI_FIELDS: tuple[tuple[str, int, int, int], ...] = (
    ("x", 0, FLOAT32, 1), ("y", 4, FLOAT32, 1), ("z", 8, FLOAT32, 1),
    ("intensity", 12, FLOAT32, 1))
XYZI_STEP = 16
XYZIRT_FIELDS: tuple[tuple[str, int, int, int], ...] = XYZI_FIELDS + (
    ("ring", 16, UINT16, 1), ("time", 18, FLOAT32, 1))
XYZIRT_STEP = 22  # packed (time unaligned at 18), as the Velodyne-style XYZIRT layout
XYZIRT_DTYPE = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "time"],
                         "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
                         "offsets": [0, 4, 8, 12, 16, 18], "itemsize": XYZIRT_STEP})
# layout by SensorFrame encoding: (fields, point_step)
LIDAR_LAYOUTS = {"xyzi_f32": (XYZI_FIELDS, XYZI_STEP), "xyzirt_f32": (XYZIRT_FIELDS, XYZIRT_STEP)}


def camera_topic(ns: str, cam: str, leaf: str) -> str:
    return f"{ns}/sensors/camera/{cam}/{leaf}"


def lidar_topic(ns: str, name: str) -> str:
    return f"{ns}/sensors/lidar/{name}"


def camera_frame_id(cam: str) -> str:
    return f"camera_{cam}_optical"


def lidar_frame_id(name: str) -> str:
    return f"lidar_{name}"


def camera_info_fields(K: Sequence[Sequence[float]], res: tuple[int, int]) -> dict:
    """CameraInfo fields of an undistorted pinhole camera: K (3x3), image `res` = (w, h).
    Distortion model plumb_bob with zero coefficients, R = identity, P = [K | 0]."""
    k = np.asarray(K, dtype=float).reshape(3, 3)
    p = np.zeros((3, 4))
    p[:, :3] = k
    return {"width": int(res[0]), "height": int(res[1]), "distortion_model": "plumb_bob",
            "d": [0.0] * 5, "k": [float(v) for v in k.ravel()],
            "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            "p": [float(v) for v in p.ravel()]}


def mount_xyz_quat(T: Sequence[Sequence[float]]) -> tuple[tuple[float, float, float],
                                                        tuple[float, float, float, float]]:
    """Translation and unit quaternion (x, y, z, w; w >= 0) of a 4x4 rigid transform."""
    from coaria.terrain.tool_plates import quat_wxyz
    T = np.asarray(T, dtype=float).reshape(4, 4)
    w, x, y, z = (float(v) for v in quat_wxyz(T[:3, :3]))
    return (float(T[0, 3]), float(T[1, 3]), float(T[2, 3])), (x, y, z, w)


def camera_tf_static(extrinsics: dict[str, dict]) -> list:
    """geometry_msgs/TransformStamped per body-fixed camera: parent frame -> its optical frame.
    `extrinsics`: {cam: {"parent": frame, "T": 4x4 optical frame in the parent frame}} (the
    backend's `camera_extrinsics()`: the static mount a real machine calibrates, not ground
    truth). Stamp 0 (static)."""
    return _mounts_tf_static(extrinsics, camera_frame_id)


def lidar_tf_static(extrinsics: dict[str, dict]) -> list:
    """geometry_msgs/TransformStamped per LiDAR: parent frame -> `lidar_<name>`. `extrinsics`:
    the backend's `lidar_extrinsics()` ({name: {"parent": frame, "T": 4x4 LiDAR frame in the
    parent frame}}, the static mount). Stamp 0 (static)."""
    return _mounts_tf_static(extrinsics, lidar_frame_id)


def _mounts_tf_static(extrinsics: dict[str, dict], child_id) -> list:
    from geometry_msgs.msg import TransformStamped
    out = []
    for name, e in extrinsics.items():
        xyz, q = mount_xyz_quat(e["T"])
        t = TransformStamped()
        t.header.frame_id = str(e["parent"])
        t.child_frame_id = child_id(name)
        tr, r = t.transform.translation, t.transform.rotation
        tr.x, tr.y, tr.z = xyz
        r.x, r.y, r.z, r.w = q
        out.append(t)
    return out


def pack_xyzi(points: np.ndarray, intensity: np.ndarray | None = None) -> bytes:
    """(N, 3) points and (N,) intensities -> little-endian float32 x y z i records."""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    n = len(pts)
    inten = (np.zeros(n, np.float32) if intensity is None
             else np.asarray(intensity, dtype=np.float32).reshape(n))
    rec = np.empty((n, 4), dtype="<f4")
    rec[:, :3] = pts
    rec[:, 3] = inten
    return rec.tobytes()


def unpack_xyzi(data: bytes | bytearray | memoryview | Sequence[int],
                n: int) -> tuple[np.ndarray, np.ndarray]:
    """Inverse of `pack_xyzi`: ((N, 3) float32 points, (N,) float32 intensities)."""
    buf = data if isinstance(data, (bytes, bytearray, memoryview)) else bytes(data)
    rec = np.frombuffer(buf, dtype="<f4", count=4 * n).reshape(n, 4)
    return rec[:, :3].copy(), rec[:, 3].copy()


def pack_xyzirt(xyzirt: np.ndarray) -> bytes:
    """(M, 6) x y z intensity ring time (a LiDAR frame's payload, encoding "xyzirt_f32") ->
    packed little-endian XYZIRT records (point_step 22; ring as uint16). One copy (the record
    layout differs from the payload's). ValueError for a ring that is not an integer in
    [0, 65535]."""
    a = np.asarray(xyzirt)
    if a.ndim != 2 or a.shape[1] != 6:
        raise ValueError(f"xyzirt cloud must be (M, 6), got {a.shape}")
    ring = a[:, 4]
    if len(a) and (np.any(ring < 0) or np.any(ring > 65535) or np.any(ring != np.rint(ring))):
        raise ValueError("ring must be integers in [0, 65535]")
    rec = np.empty(len(a), dtype=XYZIRT_DTYPE)
    for i, nm in enumerate(("x", "y", "z", "intensity")):
        rec[nm] = a[:, i]
    rec["ring"] = ring
    rec["time"] = a[:, 5]
    return rec.tobytes()


def unpack_xyzirt(data: bytes | bytearray | memoryview | Sequence[int], n: int
                  ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Inverse of `pack_xyzirt`: ((N, 3) float32 points, (N,) float32 intensities, (N,) uint16
    rings, (N,) float32 times)."""
    buf = data if isinstance(data, (bytes, bytearray, memoryview)) else bytes(data)
    rec = np.frombuffer(buf, dtype=XYZIRT_DTYPE, count=n)
    pts = np.stack([rec["x"], rec["y"], rec["z"]], axis=1).astype(np.float32)
    return (pts, rec["intensity"].astype(np.float32), rec["ring"].astype(np.uint16),
            rec["time"].astype(np.float32))


# ------------------------------------------------------------------ ROS messages
def _stamp(ns: int):
    from builtin_interfaces.msg import Time
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def image_msg(rgb: np.ndarray, stamp_ns: int, frame_id: str):
    """sensor_msgs/Image (rgb8) from an (h, w, 3) uint8 array. One copy into the message."""
    from sensor_msgs.msg import Image
    a = np.ascontiguousarray(rgb, dtype=np.uint8)
    if a.ndim != 3 or a.shape[2] != 3:
        raise ValueError(f"rgb8 image must be (h, w, 3), got {a.shape}")
    h, w, _ = a.shape
    m = Image()
    m.header.stamp = _stamp(stamp_ns)
    m.header.frame_id = frame_id
    m.height, m.width = h, w
    m.encoding = "rgb8"
    m.is_bigendian = 0
    m.step = 3 * w
    buf = array.array("B")
    buf.frombytes(memoryview(a).cast("B"))  # the one copy (array.array: no per-element check)
    m.data = buf
    return m


def compressed_image_msg(data: bytes, fmt: str, stamp_ns: int, frame_id: str):
    """sensor_msgs/CompressedImage (image_transport "compressed" / "zstd"). `fmt` as the plugins write it, e.g. "rgb8; jpeg compressed bgr8"."""
    from sensor_msgs.msg import CompressedImage
    m = CompressedImage()
    m.header.stamp = _stamp(stamp_ns)
    m.header.frame_id = frame_id
    m.format = fmt
    buf = array.array("B")
    buf.frombytes(data)
    m.data = buf
    return m


def ffmpeg_packet_msg(data: bytes, encoding: str, width: int, height: int, pts: int,
                      flags: int, stamp_ns: int, frame_id: str):
    """ffmpeg_image_transport_msgs/FFMPEGPacket (image_transport "ffmpeg"). `encoding`: "codec;av_source_pixel_format;cv_bridge_target_format;
    ros_encoding", e.g. "h264;yuv420p;rgb8;rgb8"; flags bit 0 = keyframe."""
    from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
    m = FFMPEGPacket()
    m.header.stamp = _stamp(stamp_ns)
    m.header.frame_id = frame_id
    m.width, m.height = int(width), int(height)
    m.encoding = encoding
    m.pts = int(pts)
    m.flags = int(flags)
    m.is_bigendian = False
    buf = array.array("B")
    buf.frombytes(data)
    m.data = buf
    return m


def depth_bytes(depth: np.ndarray) -> tuple[int, int, memoryview]:
    """(h, w, little-endian float32 bytes) of an (h, w) depth image (32FC1, is_bigendian 0).
    No copy when it is already C-contiguous little-endian float32 (the backends' payload)."""
    a = np.asarray(depth)
    if a.ndim != 2:
        raise ValueError(f"32FC1 depth image must be (h, w), got {a.shape}")
    a = np.ascontiguousarray(a, dtype="<f4")
    h, w = a.shape
    return h, w, memoryview(a.reshape(-1).view(np.uint8))


def depth_image_msg(depth: np.ndarray, stamp_ns: int, frame_id: str):
    """sensor_msgs/Image (32FC1, metres, +inf = no return) from an (h, w) float32 array. One
    copy into the message (rclpy copies again when it serialises at publish())."""
    from sensor_msgs.msg import Image
    h, w, data = depth_bytes(depth)
    m = Image()
    m.header.stamp = _stamp(stamp_ns)
    m.header.frame_id = frame_id
    m.height, m.width = h, w
    m.encoding = "32FC1"
    m.is_bigendian = 0
    m.step = 4 * w
    buf = array.array("B")
    buf.frombytes(data)
    m.data = buf
    return m


def depth_array(m) -> np.ndarray:
    """(h, w) float32 copy of a received 32FC1 Image (either byte order)."""
    if m.encoding != "32FC1":
        raise ValueError(f"expected 32FC1, got {m.encoding!r}")
    dt = ">f4" if m.is_bigendian else "<f4"
    rows = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(m.height, m.step)
    return rows[:, :4 * m.width].copy().view(dt).reshape(m.height, m.width).astype(np.float32)


def image_array(m) -> np.ndarray:
    """(h, w, 3) uint8 view of a received rgb8 Image (no copy of the message's buffer)."""
    if m.encoding != "rgb8":
        raise ValueError(f"expected rgb8, got {m.encoding!r}")
    a = np.frombuffer(m.data, dtype=np.uint8)
    rows = a.reshape(m.height, m.step)
    return rows[:, :3 * m.width].reshape(m.height, m.width, 3)


def camera_info_msg(fields: dict, stamp_ns: int, frame_id: str):
    from sensor_msgs.msg import CameraInfo
    m = CameraInfo()
    m.header.stamp = _stamp(stamp_ns)
    m.header.frame_id = frame_id
    m.width, m.height = fields["width"], fields["height"]
    m.distortion_model = fields["distortion_model"]
    m.d = list(fields["d"])
    m.k = list(fields["k"])
    m.r = list(fields["r"])
    m.p = list(fields["p"])
    return m


def frame_info_msg(sensor: str, epoch: int, sequence: int, stamp_ns: int, frame_id: str):
    from coaria_io_msgs.msg import SensorFrameInfo
    m = SensorFrameInfo()
    m.header.stamp = _stamp(stamp_ns)
    m.header.frame_id = frame_id
    m.sensor, m.epoch, m.sequence, m.stamp_ns = sensor, int(epoch), int(sequence), int(stamp_ns)
    return m


def pointcloud2_msg(points: np.ndarray, intensity: np.ndarray | None, stamp_ns: int,
                    frame_id: str):
    """sensor_msgs/PointCloud2 (unorganised, height 1, x y z intensity float32)."""
    return _pointcloud2(pack_xyzi(points, intensity), stamp_ns, frame_id)


def xyzi_view(xyzi: np.ndarray) -> memoryview:
    """Byte view of an (M, 4) x y z intensity cloud as little-endian float32 records (a LiDAR
    frame's payload, encoding "xyzi_f32"). No copy when it is already contiguous float32
    little-endian (the backends' payload); converted (one copy) otherwise."""
    a = np.asarray(xyzi)
    if a.ndim != 2 or a.shape[1] != 4:
        raise ValueError(f"xyzi cloud must be (M, 4), got {a.shape}")
    # flat uint8 view (memoryview.cast refuses a (0, 4) shape: an empty scan)
    return memoryview(np.ascontiguousarray(a, dtype="<f4").reshape(-1).view(np.uint8))


def pointcloud2_from_xyzi(xyzi: np.ndarray, stamp_ns: int, frame_id: str):
    """sensor_msgs/PointCloud2 from an (M, 4) float32 x y z intensity array (the payload of a
    LiDAR `SensorFrame`). One copy into the message (rclpy copies again when it
    serialises at publish())."""
    return _pointcloud2(xyzi_view(xyzi), stamp_ns, frame_id)


def pointcloud2_from_xyzirt(xyzirt: np.ndarray, stamp_ns: int, frame_id: str):
    """sensor_msgs/PointCloud2 (XYZIRT_FIELDS, point_step 22) from an (M, 6) x y z intensity
    ring time array (encoding "xyzirt_f32"). Two copies (packing, then into the message)."""
    return _pointcloud2(pack_xyzirt(xyzirt), stamp_ns, frame_id, XYZIRT_FIELDS, XYZIRT_STEP)


def pointcloud2_from_payload(payload: np.ndarray, encoding: str, stamp_ns: int, frame_id: str):
    """PointCloud2 of a LiDAR `SensorFrame` payload by its encoding ("xyzi_f32" |
    "xyzirt_f32"; ValueError otherwise)."""
    if encoding == "xyzi_f32":
        return pointcloud2_from_xyzi(payload, stamp_ns, frame_id)
    if encoding == "xyzirt_f32":
        return pointcloud2_from_xyzirt(payload, stamp_ns, frame_id)
    raise ValueError(f"unknown LiDAR encoding {encoding!r} (choose from {tuple(LIDAR_LAYOUTS)})")


def _pointcloud2(data, stamp_ns: int, frame_id: str, fields=XYZI_FIELDS, step: int = XYZI_STEP):
    from sensor_msgs.msg import PointCloud2, PointField
    n = len(data) // step
    m = PointCloud2()
    m.header.stamp = _stamp(stamp_ns)
    m.header.frame_id = frame_id
    m.height, m.width = 1, n
    m.fields = [PointField(name=nm, offset=off, datatype=dt, count=c)
                for nm, off, dt, c in fields]
    m.is_bigendian = False
    m.point_step = step
    m.row_step = step * n
    buf = array.array("B")
    buf.frombytes(data)
    m.data = buf
    m.is_dense = True
    return m


def _layout(m) -> str:
    """Encoding of a received cloud's layout ("xyzi_f32" | "xyzirt_f32"; ValueError else)."""
    got = tuple((f.name, f.offset, f.datatype, f.count) for f in m.fields)
    for enc, (fields, step) in LIDAR_LAYOUTS.items():
        if got == fields and m.point_step == step and not m.is_bigendian:
            return enc
    raise ValueError(f"unexpected PointCloud2 layout {got}, step {m.point_step}")


def pointcloud2_points(m) -> tuple[np.ndarray, np.ndarray]:
    """Inverse of `pointcloud2_msg`: (points, intensities) of either layout (checked)."""
    n = m.width * m.height
    if _layout(m) == "xyzi_f32":
        return unpack_xyzi(memoryview(m.data), n)
    return unpack_xyzirt(memoryview(m.data), n)[:2]


def pointcloud2_ring_time(m) -> tuple[np.ndarray, np.ndarray]:
    """(rings uint16, times float32) of a received XYZIRT cloud (ValueError for another
    layout)."""
    if _layout(m) != "xyzirt_f32":
        raise ValueError("PointCloud2 has no ring / time fields (layout xyzi)")
    return unpack_xyzirt(memoryview(m.data), m.width * m.height)[2:]


__all__ = ["LIDAR_LAYOUTS", "XYZIRT_DTYPE", "XYZIRT_FIELDS", "XYZIRT_STEP", "XYZI_FIELDS",
           "XYZI_STEP", "camera_frame_id", "camera_info_fields", "camera_info_msg",
           "camera_tf_static", "camera_topic", "depth_array", "depth_bytes", "depth_image_msg",
           "frame_info_msg", "image_array", "image_msg",
           "lidar_frame_id", "lidar_tf_static", "lidar_topic", "pack_xyzi", "pack_xyzirt",
           "pointcloud2_from_payload", "pointcloud2_from_xyzi", "pointcloud2_from_xyzirt",
           "pointcloud2_msg", "pointcloud2_points", "pointcloud2_ring_time", "unpack_xyzi",
           "unpack_xyzirt", "xyzi_view"]
