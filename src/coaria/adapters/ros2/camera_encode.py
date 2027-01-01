"""Camera image encoders for the ROS 2 SIM bridge (ROS-free).

Opt-in (`--camera-transport`, default ``raw`` = sensor_msgs/Image rgb8 as before). Each encoder
turns an (h, w, 3) uint8 RGB frame into the payload of one standard image_transport message:

| transport | topic (under .../image_raw)  | message                        | format / encoding              |
|-----------|------------------------------|--------------------------------|--------------------------------|
| jpeg      | ``image_raw/compressed``     | sensor_msgs/CompressedImage    | ``rgb8; jpeg compressed bgr8`` |
| png       | ``image_raw/compressed``     | sensor_msgs/CompressedImage    | ``rgb8; png compressed bgr8``  |
| zstd      | ``image_raw/zstd``           | sensor_msgs/CompressedImage    | ``zstd`` (gzip payload, below) |
| h264/hevc | ``image_raw/ffmpeg``         | ffmpeg_image_transport_msgs/FFMPEGPacket | ``h264;yuv420p;rgb8;rgb8`` |

The format strings are those of the Jazzy plugins (compressed_image_transport 4.0.7: input
encoding + "; jpeg compressed " + bgr8 for colour input; zstd_image_transport 4.0.7: "zstd" and a
17-byte little-endian header + the encoding before the compressed pixels, which that plugin
actually compresses with gzip, see `ZstdEncoder`; ffmpeg_encoder_decoder 3.0.x:
"codec;av_source_pixel_format;cv_bridge_target_format;ros_encoding"), so that
``ros2 run image_transport republish`` and the plugins' subscribers decode them (checked in
Docker, docs/ros2_sensors.md §15.8).

Libraries are imported lazily (OpenCV for jpeg/png, zlib for zstd, PyAV for h264/hevc);
nothing here imports ROS. An encoder is used by one thread at a time (the bridge's executor
thread); it is not thread-safe.

H.264 / HEVC (one FFMPEGPacket per frame): low-latency settings (x264/x265 ``tune=zerolatency``,
NVENC ``tune=ll`` + ``zerolatency``/``delay 0``), no B-frames, a keyframe every
``gop_s * fps`` frames; the SPS/PPS go in-band before every keyframe (no global header), so a
late joiner decodes from the next keyframe. A packet that a best-effort subscriber loses breaks
its decoding until the next keyframe (the encoder cannot know); `force_keyframe()` makes the next
frame a keyframe (the bridge calls it at an epoch change). Frames the bridge's latest-wins slot
drops before encoding do not break the stream (they are never encoded).
"""
from __future__ import annotations

import functools
import struct
import time
from dataclasses import dataclass
from fractions import Fraction

import numpy as np

TRANSPORTS = ("raw", "jpeg", "png", "zstd", "h264", "hevc")
# image_transport topic suffix of each transport (the leaf under image_raw)
TRANSPORT_TOPIC = {"raw": "", "jpeg": "compressed", "png": "compressed", "zstd": "zstd",
                   "h264": "ffmpeg", "hevc": "ffmpeg"}
# default quality knob: JPEG quality 1-100 / PNG level 0-9 / zlib level 1-9 ("zstd") /
# x264-x265 CRF or
# NVENC CQ (lower = better)
DEFAULT_QUALITY = {"jpeg": 75, "png": 1, "zstd": 1, "h264": 28, "hevc": 30}
SOFTWARE_ENCODER = {"h264": "libx264", "hevc": "libx265"}
NVENC_ENCODER = {"h264": "h264_nvenc", "hevc": "hevc_nvenc"}
AV_PKT_FLAG_KEY = 1  # libavcodec AVPacket.flags bit of a keyframe (FFMPEGPacket.flags)


@dataclass(frozen=True, slots=True)
class CameraTransport:
    """Encoding options of the camera images (one transport for every camera)."""
    transport: str = "raw"
    quality: int | None = None  # None = DEFAULT_QUALITY[transport]
    bitrate_kbps: int = 0  # h264/hevc: > 0 = target bitrate (CBR-like) instead of CRF/CQ
    encoder: str = "auto"  # h264/hevc: auto (NVENC if it opens, else software) | a libav name
    preset: str = ""  # h264/hevc: "" = ultrafast (x264/x265) / p1 (NVENC)
    gop_s: float = 1.0  # h264/hevc: seconds between keyframes

    def __post_init__(self) -> None:
        if self.transport not in TRANSPORTS:
            raise ValueError(f"camera_transport must be one of {TRANSPORTS}, "
                             f"got {self.transport!r}")
        q = self.quality
        if q is not None:
            lo, hi = {"raw": (0, 0), "jpeg": (1, 100), "png": (0, 9), "zstd": (1, 9),
                      "h264": (0, 51), "hevc": (0, 51)}[self.transport]
            if self.transport == "raw" or not lo <= q <= hi:
                raise ValueError(f"camera_quality {q} is not valid for {self.transport!r}"
                                 + ("" if self.transport == "raw" else f" ({lo}..{hi})"))
        video = self.transport in ("h264", "hevc")
        if not video and (self.bitrate_kbps or self.encoder != "auto" or self.preset
                          or self.gop_s != 1.0):
            raise ValueError("camera_bitrate_kbps / camera_encoder / camera_preset / "
                             "camera_gop_s are for camera_transport h264 / hevc")
        if self.bitrate_kbps < 0 or not self.gop_s > 0:
            raise ValueError("camera_bitrate_kbps must be >= 0 and camera_gop_s > 0")
        if video and self.encoder not in ("auto", SOFTWARE_ENCODER[self.transport],
                                          NVENC_ENCODER[self.transport]):
            raise ValueError(f"camera_encoder for {self.transport}: auto, "
                             f"{SOFTWARE_ENCODER[self.transport]} or "
                             f"{NVENC_ENCODER[self.transport]}")

    def check_size(self, res: tuple[int, int]) -> None:
        """ValueError for an image size (width, height) that the encoder cannot take."""
        if self.transport in ("h264", "hevc") and (res[0] % 2 or res[1] % 2):
            raise ValueError(f"camera_transport {self.transport} needs an even camera_res, got "
                             f"{res}")

    @property
    def raw(self) -> bool:
        return self.transport == "raw"

    @property
    def topic_leaf(self) -> str:
        """Leaf of the topic under the camera ("image_raw" or "image_raw/<suffix>")."""
        s = TRANSPORT_TOPIC[self.transport]
        return f"image_raw/{s}" if s else "image_raw"

    @property
    def effective_quality(self) -> int:
        return DEFAULT_QUALITY[self.transport] if self.quality is None else int(self.quality)


@dataclass(slots=True)
class Encoded:
    """One encoded frame: the fields of the message (header filled by the caller)."""
    data: bytes
    format: str  # CompressedImage.format or FFMPEGPacket.encoding
    width: int
    height: int
    pts: int = 0  # FFMPEGPacket.pts
    flags: int = 0  # FFMPEGPacket.flags (AV_PKT_FLAG_KEY)
    encode_s: float = 0.0  # wall time of the encode call (perf_counter)

    @property
    def keyframe(self) -> bool:
        return bool(self.flags & AV_PKT_FLAG_KEY)


class _Rgb:
    @staticmethod
    def check(rgb: np.ndarray) -> np.ndarray:
        a = np.ascontiguousarray(rgb, dtype=np.uint8)
        if a.ndim != 3 or a.shape[2] != 3:
            raise ValueError(f"rgb8 image must be (h, w, 3), got {a.shape}")
        return a


class JpegEncoder:
    """JPEG via OpenCV (libjpeg-turbo), 4:2:0 chroma subsampling."""

    def __init__(self, quality: int = DEFAULT_QUALITY["jpeg"]) -> None:
        import cv2
        self._cv2 = cv2
        self.params = [cv2.IMWRITE_JPEG_QUALITY, int(quality)]
        if hasattr(cv2, "IMWRITE_JPEG_SAMPLING_FACTOR"):  # OpenCV >= 4.5.5
            self.params += [cv2.IMWRITE_JPEG_SAMPLING_FACTOR,
                            cv2.IMWRITE_JPEG_SAMPLING_FACTOR_420]
        self.format = "rgb8; jpeg compressed bgr8"

    def encode(self, rgb: np.ndarray) -> list[Encoded]:
        a = _Rgb.check(rgb)
        t0 = time.perf_counter()
        # imencode takes BGR. cvtColor converts with the GIL released (a reversed view would be
        # copied by the binding while it holds the GIL)
        bgr = self._cv2.cvtColor(a, self._cv2.COLOR_RGB2BGR)
        ok, buf = self._cv2.imencode(".jpg", bgr, self.params)
        if not ok:
            raise RuntimeError("cv2.imencode(.jpg) failed")
        return [Encoded(buf.tobytes(), self.format, a.shape[1], a.shape[0],
                        encode_s=time.perf_counter() - t0)]


class PngEncoder:
    """PNG via OpenCV (lossless)."""

    def __init__(self, level: int = DEFAULT_QUALITY["png"]) -> None:
        import cv2
        self._cv2 = cv2
        self.params = [cv2.IMWRITE_PNG_COMPRESSION, int(level)]
        self.format = "rgb8; png compressed bgr8"

    def encode(self, rgb: np.ndarray) -> list[Encoded]:
        a = _Rgb.check(rgb)
        t0 = time.perf_counter()
        bgr = self._cv2.cvtColor(a, self._cv2.COLOR_RGB2BGR)  # GIL released (see JpegEncoder)
        ok, buf = self._cv2.imencode(".png", bgr, self.params)
        if not ok:
            raise RuntimeError("cv2.imencode(.png) failed")
        return [Encoded(buf.tobytes(), self.format, a.shape[1], a.shape[0],
                        encode_s=time.perf_counter() - t0)]


def zstd_header(height: int, width: int, step: int, encoding: str = "rgb8",
                is_bigendian: int = 0) -> bytes:
    """The uncompressed prefix of zstd_image_transport (4.0.7): height, width (uint32 LE),
    is_bigendian (uint8), step, len(encoding) (uint32 LE), encoding (no terminator)."""
    e = encoding.encode()
    return struct.pack("<IIBII", height, width, is_bigendian, step, len(e)) + e


def parse_zstd(data: bytes) -> tuple[int, int, int, str, bytes]:
    """(height, width, step, encoding, zstd frame) of a zstd_image_transport payload."""
    h, w, _be, step, n = struct.unpack_from("<IIBII", data, 0)
    return h, w, step, bytes(data[17:17 + n]).decode(), bytes(data[17 + n:])


class ZstdEncoder:
    """Lossless "zstd" transport, byte-compatible with zstd_image_transport 4.0.7 (Jazzy).

    Measured 2026-12-16 (docs/ros2_sensors.md §15.8): despite its name, that plugin's publisher writes a
    GZIP stream (magic 1f 8b; its zlib_cpp wrapper) after the 17-byte header, and its subscriber
    inflates it; a real zstd frame (28 b5 2f fd) is republished as an empty image. So this
    encoder writes gzip (Python's zlib, stdlib) in the same layout. `level`: zlib 1-9."""

    def __init__(self, level: int = DEFAULT_QUALITY["zstd"]) -> None:
        self.level = max(1, min(9, int(level)))
        self.format = "zstd"

    def encode(self, rgb: np.ndarray) -> list[Encoded]:
        import zlib
        a = _Rgb.check(rgb)
        h, w, _ = a.shape
        t0 = time.perf_counter()
        c = zlib.compressobj(self.level, zlib.DEFLATED, 31)  # wbits 31 = gzip wrapper
        body = c.compress(memoryview(a).cast("B")) + c.flush()
        data = zstd_header(h, w, 3 * w) + body
        return [Encoded(data, self.format, w, h, encode_s=time.perf_counter() - t0)]


@functools.cache
def nvenc_available(codec: str = "h264") -> bool:
    """True if the NVENC encoder of `codec` opens and encodes here (needs libnvidia-encode and
    a GPU; in Docker on WSL the overlay docker/compose.ros2-mio.wsl.yaml). Cached."""
    try:
        enc = VideoEncoder(codec, 256, 144, fps=20, encoder=NVENC_ENCODER[codec])
        enc.encode(np.zeros((144, 256, 3), np.uint8))
        enc.close()
        return True
    except Exception:  # noqa: BLE001 - any failure to open / encode = not available
        return False


class VideoEncoder:
    """H.264 / HEVC via PyAV (libavcodec), one packet per frame (low-latency settings)."""

    def __init__(self, codec: str, width: int, height: int, *, fps: int,
                 quality: int | None = None, bitrate_kbps: int = 0, encoder: str = "auto",
                 preset: str = "", gop_s: float = 1.0) -> None:
        import av
        self._av = av
        if codec not in SOFTWARE_ENCODER:
            raise ValueError(f"codec must be h264 or hevc, got {codec!r}")
        if width % 2 or height % 2:
            raise ValueError(f"yuv420p needs an even size, got {width}x{height}")
        self.codec, self.width, self.height = codec, width, height
        kw = {"fps": fps, "quality": quality, "bitrate_kbps": bitrate_kbps, "preset": preset,
              "gop_s": gop_s}
        if encoder == "auto":
            # NVENC if it opens at this size (e.g. not on a host without libnvidia-encode, or
            # below its minimum size), else the software encoder
            if nvenc_available(codec):
                try:
                    self._open(NVENC_ENCODER[codec], **kw)
                    return
                except Exception:  # noqa: BLE001, S110 - e.g. below NVENC's minimum size
                    pass
            encoder = SOFTWARE_ENCODER[codec]
        self._open(encoder, **kw)

    def _open(self, encoder: str, *, fps: int, quality: int | None, bitrate_kbps: int,
              preset: str, gop_s: float) -> None:
        av, codec, width, height = self._av, self.codec, self.width, self.height
        self.encoder = encoder
        self.nvenc = "nvenc" in encoder
        q = DEFAULT_QUALITY[codec] if quality is None else int(quality)
        self.gop = max(1, round(gop_s * fps))
        c = av.CodecContext.create(encoder, "w")
        c.width, c.height, c.pix_fmt = width, height, "yuv420p"
        c.time_base = Fraction(1, fps)
        c.framerate = Fraction(fps)
        c.gop_size = self.gop
        c.max_b_frames = 0
        opts: dict[str, str] = {}
        if self.nvenc:
            opts.update({"preset": preset or "p1", "tune": "ll", "zerolatency": "1",
                         "delay": "0", "rc-lookahead": "0", "forced-idr": "1", "bf": "0"})
            if bitrate_kbps:
                opts.update({"rc": "cbr"})
            else:
                opts.update({"rc": "vbr", "cq": str(q)})
                c.bit_rate = 0
        else:
            opts.update({"preset": preset or "ultrafast", "tune": "zerolatency",
                         "forced-idr": "1"})
            if not bitrate_kbps:
                opts["crf"] = str(q)
            if codec == "hevc":
                opts["x265-params"] = "log-level=error"
        if bitrate_kbps:
            c.bit_rate = int(bitrate_kbps) * 1000
        c.options = opts
        c.open()
        self._ctx = c
        self._pts = 0
        self._force_key = False
        self.format = f"{codec};yuv420p;rgb8;rgb8"
        self.keyframes = 0

    def force_keyframe(self) -> None:
        """The next frame is encoded as a keyframe (IDR, SPS/PPS in band)."""
        self._force_key = True

    def encode(self, rgb: np.ndarray) -> list[Encoded]:
        """Packets ready after this frame (one with the low-latency settings; their `pts`
        says which frame each belongs to: the caller maps it to the frame's stamp)."""
        a = _Rgb.check(rgb)
        if a.shape[:2] != (self.height, self.width):
            raise ValueError(f"frame {a.shape[1]}x{a.shape[0]} != encoder "
                             f"{self.width}x{self.height}")
        av = self._av
        t0 = time.perf_counter()
        f = av.VideoFrame.from_ndarray(a, format="rgb24").reformat(format="yuv420p")
        f.pts = self._pts
        if self._force_key:
            f.pict_type = av.video.frame.PictureType.I
            self._force_key = False
        self._pts += 1
        pkts = self._ctx.encode(f)
        dt = time.perf_counter() - t0
        return [self._packet(p, dt) for p in pkts]

    def _packet(self, p, dt: float) -> Encoded:
        flags = AV_PKT_FLAG_KEY if p.is_keyframe else 0
        self.keyframes += bool(flags)
        return Encoded(bytes(p), self.format, self.width, self.height,
                       pts=int(p.pts if p.pts is not None else 0), flags=flags, encode_s=dt)

    def flush(self) -> list[Encoded]:
        """Remaining packets (none with the low-latency settings)."""
        return [self._packet(p, 0.0) for p in self._ctx.encode(None)]

    def close(self) -> None:
        try:
            self._ctx.close()
        except Exception:  # noqa: BLE001, S110 - PyAV versions without close()
            pass


def make_encoder(t: CameraTransport, width: int, height: int, fps: int):
    """The encoder of `t` for one camera (None for raw)."""
    if t.transport == "raw":
        return None
    q = t.effective_quality
    if t.transport == "jpeg":
        return JpegEncoder(q)
    if t.transport == "png":
        return PngEncoder(q)
    if t.transport == "zstd":
        return ZstdEncoder(q)
    return VideoEncoder(t.transport, width, height, fps=fps, quality=t.quality,
                        bitrate_kbps=t.bitrate_kbps, encoder=t.encoder, preset=t.preset,
                        gop_s=t.gop_s)


# ------------------------------------------------------------------ decoding (checks, tools)
def decode_compressed(fmt: str, data: bytes) -> np.ndarray:
    """(h, w, 3) uint8 RGB of a CompressedImage payload (jpeg / png / zstd)."""
    if fmt == "zstd":
        import zlib
        h, w, step, enc, frame = parse_zstd(data)
        if enc != "rgb8":
            raise ValueError(f"zstd payload of {enc!r}, expected rgb8")
        if frame[:4] == b"\x28\xb5\x2f\xfd":  # a real zstd frame (not what the plugin writes)
            import zstandard
            raw = zstandard.ZstdDecompressor().decompress(frame, max_output_size=h * step)
        else:  # gzip / zlib (zstd_image_transport 4.0.7)
            raw = zlib.decompress(frame, 47)
        return np.frombuffer(raw, np.uint8).reshape(h, step)[:, :3 * w].reshape(h, w, 3)
    import cv2
    bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError(f"cannot decode CompressedImage ({fmt!r})")
    return np.ascontiguousarray(bgr[:, :, ::-1])


class VideoDecoder:
    """PyAV decoder of FFMPEGPacket payloads (codec = first token of the encoding)."""

    def __init__(self, encoding: str) -> None:
        import av
        self.codec = encoding.split(";", 1)[0]
        self._ctx = av.CodecContext.create(self.codec, "r")

    def decode(self, data: bytes) -> list[np.ndarray]:
        import av
        pkt = av.Packet(data)
        try:
            frames = self._ctx.decode(pkt)
        except av.error.InvalidDataError:
            return []
        return [f.to_ndarray(format="rgb24") for f in frames]


def psnr(a: np.ndarray, b: np.ndarray) -> float:
    d = np.mean((a.astype(np.float64) - b.astype(np.float64)) ** 2)
    return float("inf") if d == 0 else float(10 * np.log10(255.0 ** 2 / d))


def ssim(a: np.ndarray, b: np.ndarray) -> float:
    """Mean SSIM of the luma (BT.601), 8x8 block statistics (a fast approximation of the
    Gaussian-window SSIM; for comparing transports, not an absolute reference)."""
    def luma(x):
        x = x.astype(np.float64)
        return 0.299 * x[..., 0] + 0.587 * x[..., 1] + 0.114 * x[..., 2]
    x, y = luma(a), luma(b)
    h, w = (x.shape[0] // 8) * 8, (x.shape[1] // 8) * 8
    x = x[:h, :w].reshape(h // 8, 8, w // 8, 8)
    y = y[:h, :w].reshape(h // 8, 8, w // 8, 8)
    mx, my = x.mean((1, 3)), y.mean((1, 3))
    vx, vy = x.var((1, 3)), y.var((1, 3))
    cxy = ((x - mx[:, None, :, None]) * (y - my[:, None, :, None])).mean((1, 3))
    c1, c2 = (0.01 * 255) ** 2, (0.03 * 255) ** 2
    s = ((2 * mx * my + c1) * (2 * cxy + c2)) / ((mx ** 2 + my ** 2 + c1) * (vx + vy + c2))
    return float(s.mean())


__all__ = ["AV_PKT_FLAG_KEY", "DEFAULT_QUALITY", "TRANSPORTS", "TRANSPORT_TOPIC",
           "CameraTransport", "Encoded", "JpegEncoder", "PngEncoder", "VideoDecoder",
           "VideoEncoder", "ZstdEncoder", "decode_compressed", "make_encoder", "nvenc_available",
           "parse_zstd", "psnr", "ssim", "zstd_header"]
