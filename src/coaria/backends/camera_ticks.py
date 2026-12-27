"""When the cameras of a scene draw and when their images are read, the same for every scene
(`CameraTicks`). No Genesis import.

render_mode "sync": each image is read in the step that draws it. "deferred": it is read at the
next camera tick (`render_setup.CameraFrames`), one render late. "split" (`split_render`): the
state goes into the renderer at the camera tick (`vis`), is drawn one step later (`draw`) and read
the step before the next camera tick (`readback`), so that no step carries all three. The stamp of
an image is always the time of the state it shows."""
from __future__ import annotations

import time
from collections.abc import Callable
from typing import Any, Protocol

import numpy as np

from coaria.backends import gl_context, split_render
from coaria.backends.render_setup import RENDER_MODES, CameraFrames

CAMERA_MODES = (*RENDER_MODES, "split")


class Picture(Protocol):
    """A Genesis scene that is drawn. The members are read when a picture is made, so the scene can
    be built later than its `CameraTicks`."""
    scene: Any
    cams: dict[str, Any]  # name -> Genesis camera
    pipe: Any  # render_setup.CameraPipeline
    quality: Any  # RenderQuality
    show_viewer: bool

    def pose_scene(self) -> None:
        """The state of now into the Genesis scene."""

    def pose_camera(self, name: str, cam: Any) -> None: ...


class CameraTicks:
    """`frames` / `stamps` / `depths`: the latest image of every camera, its acquisition time [ns]
    and the depth image of those in `depth_cameras`. `every`: ticks between two camera ticks.
    `timing`: "vis" and "render" get the wall times."""

    def __init__(self, picture: Picture, mode: str, cameras: tuple[str, ...], every: int,
                 timing: dict[str, float], depth_cameras: tuple[str, ...] = ()) -> None:
        if mode not in CAMERA_MODES:
            raise ValueError(f"render_mode must be one of {CAMERA_MODES}")
        self.picture, self.mode, self.cameras = picture, mode, tuple(cameras)
        self.every, self.timing, self.depth_cameras = every, timing, tuple(depth_cameras)
        self.frames: dict[str, np.ndarray] = {}
        self.stamps: dict[str, int] = {}
        self.depths: dict[str, np.ndarray] = {}
        self.io = CameraFrames(self.frames, self.stamps,
                               "deferred" if mode == "split" else mode, self.depths)
        # images dropped by a reset, or read but overwritten before they could be taken
        self.discarded = 0
        self.synced: int | None = None  # split: stamp of the state synced, not drawn yet
        self._drawn_tick = 0  # split: tick of the last draw

    def reset(self) -> None:
        """New episode: no image of the old one is left, nor one on its way."""
        self.discarded += self.io.discard()
        if self.synced is not None:
            self.discarded += len(self.cameras)
            self.synced = None
        self._drawn_tick = 0
        self.frames.clear()
        self.stamps.clear()
        self.depths.clear()

    # ------------------------------------------------------------------ at once
    def render(self, stamp: int) -> None:
        """Draw the current state, `stamp` [ns] is its acquisition time. Split: all three parts;
        an image finished here that nobody could take is counted in `discarded`."""
        if self.mode == "split":
            before = self.discarded
            self.discarded = before + self._finish()
            self.vis(stamp)
            self.draw(stamp)
            self.readback()
            return
        p, io = self.picture, self.io
        t0 = time.perf_counter()
        p.pose_scene()
        t1 = time.perf_counter()
        # one current GL context for all the cameras of the tick (gl_context)
        with gl_context.holding(p.cams.values()):
            io.begin(p.pipe)  # deferred: the images of the previous camera tick
            nyx = p.quality.renderer == "nyx"
            if nyx:  # draws all its cameras at the first read: all are posed before it
                for name, cam in p.cams.items():
                    p.pose_camera(name, cam)
            for k, (name, cam) in enumerate(p.cams.items()):
                if not nyx:
                    p.pose_camera(name, cam)
                # posed without scene.step(): the simulation step counter does not advance, so
                # the renderer is forced to read the poses again
                io.render(p.pipe, name, cam, stamp, force_render=k == 0)
            io.end(p.pipe)
        if p.show_viewer:
            p.scene.visualizer.update()
        self.timing["vis"] += t1 - t0
        self.timing["render"] += time.perf_counter() - t1

    def flush(self, take: Callable[[], None] | None = None) -> int:
        """Read the images still on their way (end of a run); the number read. `take`: as in
        `_finish`."""
        return self._finish(take) if self.mode == "split" else self.readback()

    # ------------------------------------------------------------------ split
    def split_step(self, tick: int, due: bool, stamp: int) -> None:
        """End of step `tick` in split mode: read the drawn images when due (always before
        drawing again; the depth half one step earlier), draw what was synced at the previous
        step, then, at a camera tick (`due`), sync this state."""
        delay, since = self.readback_delay(), tick - self._drawn_tick
        if self.io.has_pending() and (since >= delay or self.synced is not None):
            self.readback()
        elif self.io.has_pending() and self.depth_cameras and delay >= 2 and since == delay - 1:
            self._prefetch_depth()
        if self.synced is not None:
            self.draw(self.synced)
            self._drawn_tick = tick
        if due:
            self.vis(stamp)

    def readback_delay(self) -> int:
        """Steps from the draw to the read: the step before the next camera tick (20 Hz at 100
        Hz: vis k, draw k + 1, read k + 4), at least the step after the draw. Read right after
        the draw, the read waited longer for the GPU (WSL2 D3D12)."""
        return max(1, self.every - 2)

    def _prefetch_depth(self) -> None:
        """Read the depth images now and the colour at `readback`, so that the two reads of a
        camera do not land on one step."""
        t0 = time.perf_counter()
        with gl_context.holding(self.picture.cams.values()):
            self.io.prefetch_depth(self.picture.pipe)
        self.timing["render"] += time.perf_counter() - t0

    def _finish(self, take: Callable[[], None] | None = None) -> int:
        """Read every drawn image, then draw the synced state (if any) and read it; the number
        read. When both happen the second would overwrite the first: `take()` is called in
        between to hand them over, without it they are counted in `discarded`."""
        n = self.readback()
        if self.synced is None:
            return n
        if n:
            if take is not None:
                take()
            else:
                self.discarded += n
        self.draw(self.synced)
        return n + self.readback()

    def vis(self, stamp: int) -> None:
        """The state and the camera poses of now into the nodes of the renderer."""
        t0 = time.perf_counter()
        p = self.picture
        p.pose_scene()
        for name, cam in p.cams.items():
            p.pose_camera(name, cam)
        split_render.sync(p.scene)
        self.synced = stamp
        self.timing["vis"] += time.perf_counter() - t0

    def draw(self, stamp: int) -> None:
        """Every camera from the nodes synced at `vis`; reads that cannot wait are done now."""
        t0 = time.perf_counter()
        p = self.picture
        with gl_context.holding(p.cams.values()), split_render.frozen():
            for name, cam in p.cams.items():
                self.io.render(p.pipe, name, cam, stamp)
        self.synced = None
        self.timing["render"] += time.perf_counter() - t0

    def readback(self) -> int:
        """Read the drawn images; the number read."""
        if not self.io.has_pending():
            return 0
        t0 = time.perf_counter()
        with gl_context.holding(self.picture.cams.values()):
            n = self.io.flush(self.picture.pipe)
        self.timing["render"] += time.perf_counter() - t0
        return n


__all__ = ["CAMERA_MODES", "CameraTicks", "Picture"]
