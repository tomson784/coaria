"""Deferred colour readback of the Genesis rasterizer (render_mode "deferred").

Genesis 1.5.0 reads a camera image back right after drawing it (`ext/pyrender/renderer.
Renderer._read_main_framebuffer` -> `glReadPixels`). The read waits for the GPU to finish the
frame. On WSL2 (Mesa 23.2.1 D3D12, RTX 4060 Ti, cad_wl dig, 640x360) that wait was about 6.4 ms
of a frame and the copy about 1.3 ms. A pixel-pack buffer did not help: `glReadPixels` into a
PBO blocked for the same 6 ms there (measured 2026-12-11).

Here the read is issued later instead: while `deferring()` is active, an RGB read only flushes
the GL commands and marks the camera's renderer as pending; `collect(cam)` does the read (blit
and `glReadPixels`, the same Genesis code) after the caller has run the physics in between, when
the GPU is done. Each camera has its own pyrender renderer and framebuffers (`Rasterizer.
_camera_targets`), so the pending image stays until it is collected; drawing a camera again
before that raises. Segmentation and depth-only reads are never deferred. A colour read with
depth (`RET_DEPTH`, the opt-in depth image) is deferred as a whole: the depth blit
and `glReadPixels` run at `collect_all` from the same framebuffer, with the near / far planes
the renderer kept from the draw (`Renderer._latest_znear` / `_latest_zfar`, set by
`Renderer.render` in 1.5.0; the camera's planes never change).

`prefetch_depth(cam)` (site render_mode "split") splits that read in two:
the colour and depth blits and the depth `glReadPixels` now, the colour `glReadPixels` at the
`collect_all` (the colour already resolved into the same single-sample framebuffer, nothing draws
into it in between: the camera is never drawn again before its image was collected). On WSL2 the
two reads of one 640x360 camera took about 5-6 ms on one paced step (docs/ros2_measurements.md
§16.7.4).

Depends on Genesis 1.5.0 internals: `Renderer._read_main_framebuffer(scene, flags)` (the scene
is only read for depth), `Renderer.render`, `Camera._rasterizer` with `_offscreen`,
`_camera_targets[camera.uid]` and `_renderer` (the offscreen GL context); for `prefetch_depth`
also the body of `_read_main_framebuffer` in 1.5.0: `_main_fb_ms` / `_main_fb` /
`_main_fb_dims`, `jit.read_depth_buf` / `jit.read_color_buf` and `_resize_image`.
"""
from __future__ import annotations

import contextlib

_STATE = {"active": False}


def install() -> None:
    """Wrap the pyrender readback once (idempotent)."""
    import genesis.ext.pyrender.renderer as R
    from genesis.ext.pyrender.constants import RenderFlags
    if getattr(R.Renderer._read_main_framebuffer, "_coaria_deferred", False):
        return
    orig_read = R.Renderer._read_main_framebuffer
    orig_render = R.Renderer.render
    never = RenderFlags.SEG | RenderFlags.DEPTH_ONLY

    def _read_main_framebuffer(self, scene, flags):
        if _STATE["active"] and not flags & never:
            from OpenGL.GL import glFlush
            glFlush()  # the GPU starts on the frame now; the read comes at collect()
            self._coaria_pending = flags
            # as many placeholders as Genesis expects (colour, + depth with RET_DEPTH)
            return (None, None) if flags & RenderFlags.RET_DEPTH else (None,)
        return orig_read(self, scene, flags)

    def render(self, scene, flags, *a, **kw):
        if getattr(self, "_coaria_pending", None) is not None:
            raise RuntimeError("deferred readback: the previous image of this camera was not "
                               "collected before it was drawn again")
        return orig_render(self, scene, flags, *a, **kw)

    _read_main_framebuffer._coaria_deferred = True
    _read_main_framebuffer._coaria_orig = orig_read
    R.Renderer._read_main_framebuffer = _read_main_framebuffer
    R.Renderer.render = render


@contextlib.contextmanager
def deferring():
    """RGB reads of the cameras rendered inside are deferred (see the module docstring)."""
    install()
    _STATE["active"] = True
    try:
        yield
    finally:
        _STATE["active"] = False


def _target(cam):
    rast = cam._rasterizer
    if not rast._offscreen:
        raise RuntimeError("deferred readback needs offscreen cameras (no interactive viewer)")
    return rast, rast._camera_targets[cam.uid]


def pending(cam) -> bool:
    _, r = _target(cam)
    return getattr(r, "_coaria_pending", None) is not None


class _Planes:
    """The part of a pyrender scene `_read_main_framebuffer` reads for depth:
    `scene.main_camera_node.camera.znear / zfar`."""

    def __init__(self, znear, zfar) -> None:
        cam = type("_Cam", (), {"znear": znear, "zfar": zfar})()
        self.main_camera_node = type("_Node", (), {"camera": cam})()


# The blit/read sequence in `prefetch_depth` and `_read_colour_after_prefetch` follows Genesis 1.5.0
# genesis/ext/pyrender/renderer.py `_read_main_framebuffer` (Apache-2.0; pyrender originally MIT).
def prefetch_depth(cam) -> bool:
    """First half of the deferred read of a camera drawn with depth: resolve the colour and the
    depth of its multisampled framebuffer (the blits of Genesis 1.5.0 `_read_main_framebuffer`)
    and read the depth now; `collect_all` then reads only the colour. False (nothing done) when
    nothing is pending, the pending read has no depth, or the depth was read already. The GL
    context is made current here (a no-op inside `gl_context.holding`)."""
    from genesis.ext.pyrender.constants import RenderFlags
    from OpenGL.GL import (
        GL_COLOR_BUFFER_BIT,
        GL_DEPTH_BUFFER_BIT,
        GL_DRAW_FRAMEBUFFER,
        GL_LINEAR,
        GL_NEAREST,
        GL_READ_FRAMEBUFFER,
        glBindFramebuffer,
        glBlitFramebuffer,
    )
    rast, r = _target(cam)
    flags = getattr(r, "_coaria_pending", None)
    if flags is None or not flags & RenderFlags.RET_DEPTH \
            or getattr(r, "_coaria_depth", None) is not None:
        return False
    w, h = r._main_fb_dims
    rast._renderer.make_current()
    try:
        glBindFramebuffer(GL_READ_FRAMEBUFFER, r._main_fb_ms)
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, r._main_fb)
        glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_LINEAR)
        glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_DEPTH_BUFFER_BIT, GL_NEAREST)
        glBindFramebuffer(GL_READ_FRAMEBUFFER, r._main_fb)
        depth = r.jit.read_depth_buf(w, h, r._latest_znear, r._latest_zfar)
        r._coaria_depth = r._resize_image(depth, antialias=False)
    finally:
        rast._renderer.make_uncurrent()
    return True


def _read_colour_after_prefetch(r, flags):
    """Second half (after `prefetch_depth`): the colour read of Genesis 1.5.0
    `_read_main_framebuffer` from the framebuffer resolved at the prefetch."""
    from genesis.ext.pyrender.constants import RenderFlags
    from OpenGL.GL import GL_READ_FRAMEBUFFER, glBindFramebuffer
    w, h = r._main_fb_dims
    glBindFramebuffer(GL_READ_FRAMEBUFFER, r._main_fb)
    colour = r.jit.read_color_buf(w, h, flags & RenderFlags.RGBA)
    return r._resize_image(colour, antialias=True)


def collect_all(cam):
    """The deferred read of `cam` as (rgb, depth) (depth None unless it was rendered with
    depth=True), or None when nothing is pending. Depth as Genesis returns it (metres along
    the optical axis, the far plane where nothing was drawn)."""
    import genesis.ext.pyrender.renderer as R
    from genesis.ext.pyrender.constants import RenderFlags
    rast, r = _target(cam)
    flags = getattr(r, "_coaria_pending", None)
    if flags is None:
        return None
    orig_read = R.Renderer._read_main_framebuffer._coaria_orig
    scene = _Planes(r._latest_znear, r._latest_zfar) if flags & RenderFlags.RET_DEPTH else None
    depth = getattr(r, "_coaria_depth", None)
    rast._renderer.make_current()
    try:
        if depth is not None:  # depth read at prefetch_depth: the colour only
            out = (_read_colour_after_prefetch(r, flags), depth)
        else:
            out = orig_read(r, scene, flags)
    finally:
        r._coaria_pending = None
        r._coaria_depth = None
        rast._renderer.make_uncurrent()
    return (out[0], out[1] if len(out) > 1 else None)


def collect(cam):
    """The deferred RGB image of `cam` (as Genesis would have returned it), or None."""
    out = collect_all(cam)
    return None if out is None else out[0]


def discard(cam) -> bool:
    """Drop the pending image of `cam` (reset); True if there was one."""
    _, r = _target(cam)
    had = getattr(r, "_coaria_pending", None) is not None
    r._coaria_pending = None
    r._coaria_depth = None
    return had
