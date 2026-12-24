"""Camera image encoders of the ROS 2 bridge, ROS-free (host).
Each part is skipped when its library (OpenCV, zstandard, PyAV) is missing."""
import importlib.util

import pytest

np = pytest.importorskip("numpy")

from coaria.adapters.ros2 import camera_encode as ce
from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping

HAS = {m: importlib.util.find_spec(m) is not None for m in ("cv2", "av")}
need = {m: pytest.mark.skipif(not ok, reason=f"{m} not installed") for m, ok in HAS.items()}


def scene(h=72, w=128, k=0) -> np.ndarray:
    """A smooth synthetic frame (gradient + a moving box), like a rendered image."""
    y, x = np.mgrid[0:h, 0:w]
    img = np.stack([(x * 255 // w), (y * 255 // h), np.full_like(x, 90)], -1).astype(np.uint8)
    img[20:40, 10 + 2 * k:40 + 2 * k] = (200, 40, 30)
    return img


def test_transport_options_validation():
    t = ce.CameraTransport()
    assert t.raw and t.topic_leaf == "image_raw"
    assert ce.CameraTransport("jpeg").topic_leaf == "image_raw/compressed"
    assert ce.CameraTransport("png").topic_leaf == "image_raw/compressed"
    assert ce.CameraTransport("zstd").topic_leaf == "image_raw/zstd"
    assert ce.CameraTransport("h264").topic_leaf == "image_raw/ffmpeg"
    assert ce.CameraTransport("jpeg").effective_quality == 75
    with pytest.raises(ValueError):
        ce.CameraTransport("webp")
    with pytest.raises(ValueError):
        ce.CameraTransport("jpeg", quality=101)
    with pytest.raises(ValueError):
        ce.CameraTransport("raw", quality=5)
    with pytest.raises(ValueError, match="h264 / hevc"):
        ce.CameraTransport("jpeg", bitrate_kbps=500)
    with pytest.raises(ValueError):
        ce.CameraTransport("h264", encoder="libx265")


def test_bridge_config_default_raw_and_options():
    c = BridgeConfig()
    assert (c.camera_transport, c.camera_quality, c.camera_timing_log) == ("raw", None, "")
    assert c.camera_transport_options().raw
    c = config_from_mapping({"cameras": "ego", "camera_transport": "h264",
                             "camera_quality": "23", "camera_gop_s": "2"})
    t = c.camera_transport_options()
    assert (t.transport, t.quality, t.gop_s) == ("h264", 23, 2.0)
    with pytest.raises(ValueError, match="need cameras"):
        BridgeConfig(camera_transport="jpeg")
    with pytest.raises(ValueError, match="even"):
        BridgeConfig(cameras=("ego",), camera_res=(641, 360), camera_transport="h264")
    with pytest.raises(ValueError):
        BridgeConfig(cameras=("ego",), camera_transport="gif")


def test_zstd_header_layout():
    hd = ce.zstd_header(24, 32, 96)
    assert len(hd) == 17 + 4 and hd[17:] == b"rgb8"
    assert hd[:4] == (24).to_bytes(4, "little") and hd[4:8] == (32).to_bytes(4, "little")
    assert hd[8] == 0 and hd[9:13] == (96).to_bytes(4, "little")
    assert hd[13:17] == (4).to_bytes(4, "little")


@need["cv2"]
def test_jpeg_png_roundtrip():
    img = scene()
    j = ce.JpegEncoder(75).encode(img)
    assert len(j) == 1 and j[0].format == "rgb8; jpeg compressed bgr8"
    assert j[0].data[:2] == b"\xff\xd8" and len(j[0].data) < img.nbytes / 5
    dec = ce.decode_compressed(j[0].format, j[0].data)
    assert dec.shape == img.shape and ce.psnr(dec, img) > 30 and ce.ssim(dec, img) > 0.9
    # channel order: the red box stays red (cv2 gets BGR, the format says bgr8)
    assert dec[30, 20, 0] > 150 and dec[30, 20, 2] < 100
    assert len(ce.JpegEncoder(50).encode(img)[0].data) < len(ce.JpegEncoder(95).encode(img)[0].data)
    p = ce.PngEncoder(1).encode(img)[0]
    assert p.format == "rgb8; png compressed bgr8" and p.data[:4] == b"\x89PNG"
    assert np.array_equal(ce.decode_compressed(p.format, p.data), img)


def test_zstd_transport_is_gzip_and_lossless():
    img = scene()
    z = ce.ZstdEncoder(1).encode(img)[0]
    assert z.format == "zstd"
    h, w, step, enc, _ = ce.parse_zstd(z.data)
    assert (h, w, step, enc) == (72, 128, 384, "rgb8")
    assert z.data[21:23] == b"\x1f\x8b"  # gzip, as zstd_image_transport 4.0.7 writes
    assert np.array_equal(ce.decode_compressed("zstd", z.data), img)


@need["av"]
@pytest.mark.parametrize("codec,encoder", [("h264", "libx264"), ("hevc", "libx265")])
def test_video_one_packet_per_frame_keyframes_and_decode(codec, encoder):
    enc = ce.VideoEncoder(codec, 128, 72, fps=20, encoder=encoder, gop_s=0.5)  # GOP 10
    assert enc.encoder == encoder and enc.format == f"{codec};yuv420p;rgb8;rgb8"
    pk = []
    for k in range(25):
        if k == 13:
            enc.force_keyframe()
        out = enc.encode(scene(k=k))
        assert len(out) == 1  # zerolatency, no B-frames: one packet per frame, in order
        pk += out
    assert [p.pts for p in pk] == list(range(25))
    keys = [i for i, p in enumerate(pk) if p.keyframe]
    assert keys[:2] == [0, 10] and 13 in keys
    assert pk[0].flags & ce.AV_PKT_FLAG_KEY
    assert enc.flush() == []
    dec = ce.VideoDecoder(pk[0].format)
    frames = [f for p in pk for f in dec.decode(p.data)]
    assert len(frames) == 25
    assert ce.psnr(frames[-1], scene(k=24)) > 30
    # a late joiner decodes from the next keyframe (SPS/PPS in band)
    late = ce.VideoDecoder(pk[0].format)
    got = [f for p in pk[keys[1]:] for f in late.decode(p.data)]
    assert len(got) == 25 - keys[1]
    enc.close()


@need["av"]
def test_video_auto_falls_back_to_software_on_small_frames():
    # 32x24 is below NVENC's minimum size: auto uses the software encoder (or NVENC if it opens)
    enc = ce.VideoEncoder("h264", 32, 24, fps=20)
    assert enc.encoder in ("libx264", "h264_nvenc")
    assert len(enc.encode(np.zeros((24, 32, 3), np.uint8))) == 1
    with pytest.raises(ValueError, match="even"):
        ce.VideoEncoder("h264", 33, 24, fps=20, encoder="libx264")


@need["av"]
def test_make_encoder_dispatch():
    assert ce.make_encoder(ce.CameraTransport(), 64, 48, 20) is None
    v = ce.make_encoder(ce.CameraTransport("h264", encoder="libx264", quality=30), 64, 48, 20)
    assert isinstance(v, ce.VideoEncoder) and v.gop == 20
