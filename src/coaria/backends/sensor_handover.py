"""What the wheel-loader backend (`genesis_wl`) and the joint-level backend of the other machines
(`site_joint`) share of their hand-over of images and LiDAR clouds: a bounded queue of every camera
frame, the camera intrinsics, and the calls of `lidar_producer.LidarProducer`."""
from __future__ import annotations

from collections import deque

import numpy as np

from coaria.core.contracts import SensorFrame, Stamp
from coaria.rendering.depth_image import depth_sensor_frame


class SensorHandover:
    """A backend sets `_drain` and `_lidar` to None and `drain_dropped` to 0 when it is made, and
    gives `_sensor_config` and `_camera_fov`."""

    _drain: deque | None
    _lidar: object | None  # LidarProducer
    drain_dropped: int  # drain full: oldest dropped

    def _sensor_config(self):
        """The configuration with `cameras`, `camera_res` and the render options."""
        raise NotImplementedError

    def _camera_fov(self, name: str) -> float:
        """Vertical field of view [deg]."""
        raise NotImplementedError

    # --- cameras ---------------------------------------------------------------------------
    def _push_drain(self, name: str, rgb: np.ndarray, stamp: Stamp, t_cap: float,
                    depth: np.ndarray | None = None) -> None:
        """Queue an image, its depth image right after it with the same stamp. The arrays are
        never written again."""
        frames = [SensorFrame(f"camera_{name}", stamp, f"camera_{name}_optical", "rgb8",
                              rgb.shape, "uint8", "cpu", rgb)]
        if depth is not None:
            frames.append(depth_sensor_frame(name, stamp, depth))
        d = self._drain
        for f in frames:
            if len(d) >= d.maxlen:
                self.drain_dropped += 1  # deque(maxlen) drops the oldest on append
            d.append((f, t_cap))

    def enable_frame_drain(self, maxlen: int = 64) -> None:
        """Keep every new camera frame from now on (also those of a multi-tick step, which
        `observe()` would overwrite) for `drain_frames()`. Bounded: when full the oldest is
        dropped and counted in `drain_dropped`. Callable before `connect()` (then the frame
        rendered by the reset is kept as well)."""
        if maxlen < 1:
            raise ValueError("maxlen must be >= 1")
        self._drain = deque(maxlen=maxlen)

    def drain_frames(self) -> list[tuple[SensorFrame, float]]:
        """Frames since the last call, in acquisition order, with the `time.perf_counter()` of
        their capture start (the start of the render or of the tick that rendered them, or the
        submit of the snapshot to a render worker). Ownership passes to the caller: the backend
        never writes these arrays again. Empty unless `enable_frame_drain` was called."""
        d = self._drain
        if not d:
            return []
        out = list(d)
        d.clear()
        return out

    def camera_intrinsics(self) -> dict[str, dict]:
        """Per configured camera: {"K": 3x3 pinhole intrinsics, "res": (w, h), "vfov_deg",
        "frame_id"}: an undistorted pinhole from the vertical field of view. Fail closed
        (`coaria.rendering.quality.pinhole_refusal`): raises ValueError with render_randomize
        (sensor model sampled per camera) or a render quality whose camera model distorts the
        geometry (quality "camera", either renderer: k1 / k2 / chromatic aberration, not
        describable as plumb_bob)."""
        from coaria.backends.render_setup import quality_of
        from coaria.rendering.ego_camera import pinhole_K
        from coaria.rendering.quality import pinhole_refusal
        c = self._sensor_config()
        q = quality_of(c)
        reason = pinhole_refusal(q)
        if reason is not None:  # fail closed: never describe warped images as a pinhole
            hint = "" if q.randomize else ", or the render_overrides camera_model=mild|none"
            raise ValueError(f"camera_intrinsics: {reason}{hint}")
        out = {}
        for name in c.cameras:
            vfov = float(self._camera_fov(name))
            out[name] = {"K": pinhole_K(vfov, c.camera_res), "res": tuple(c.camera_res),
                         "vfov_deg": vfov, "frame_id": f"camera_{name}_optical"}
        return out

    # --- LiDAR -----------------------------------------------------------------------------
    def _require_lidar(self):
        if self._lidar is None:
            raise ValueError(f"no LiDAR configured ({type(self._sensor_config()).__name__}"
                             ".lidars)")
        return self._lidar

    def enable_lidar_drain(self, maxlen: int = 16) -> None:
        """Keep every cloud from now on for `drain_lidar()`. Bounded: when full the oldest is
        dropped and counted in `lidar_drain_dropped`. Callable before `connect()`."""
        self._require_lidar().enable_drain(maxlen)

    def enable_lidar_debug(self, maxlen: int = 16) -> None:
        """Debug hit labels per point from the next scan on
        (`LidarProducer.enable_debug`): rendering / test ground truth, never an observation."""
        self._require_lidar().enable_debug(maxlen)

    def drain_lidar_debug(self) -> list:
        """`LidarDebug` records (labels, object names, sensor world pose) of the clouds handed
        over since the last call. Empty without LiDAR or before `enable_lidar_debug`."""
        return [] if self._lidar is None else self._lidar.drain_debug()

    def drain_lidar(self) -> list[tuple[SensorFrame, float]]:
        """Clouds finished since the last call, in acquisition order: (SensorFrame
        "lidar_<n>", xyzi float32 (M, 4) in the LiDAR frame, read-only; perf_counter of the
        capture). Empty without LiDAR or before `enable_lidar_drain`."""
        return [] if self._lidar is None else self._lidar.drain()

    def flush_lidar(self) -> int:
        """Wait for the scans in flight and hand them over in this epoch (before a reset or at
        the end of a run). Returns the clouds handed over (0 without LiDAR)."""
        return 0 if self._lidar is None else self._lidar.flush()

    @property
    def lidar_skipped(self) -> int:
        return 0 if self._lidar is None else self._lidar.skipped

    @property
    def lidar_drain_dropped(self) -> int:
        return 0 if self._lidar is None else self._lidar.drain_dropped

    @property
    def lidar_reset_dropped(self) -> int:
        return 0 if self._lidar is None else self._lidar.reset_dropped

    def lidar_stats(self) -> dict:
        """Producer counters (submitted, skipped, delivered, dropped, physics-thread
        capture time); {} without LiDAR."""
        return {} if self._lidar is None else self._lidar.stats()


__all__ = ["SensorHandover"]
