"""Keep the offscreen GL context of the Genesis rasterizer current over several camera renders.

Genesis 1.5.0 makes its offscreen EGL context current and releases it around every camera render
(`vis/rasterizer.Rasterizer.render_camera` -> `ext/pyrender/offscreen.OffscreenRenderer.
make_current / make_uncurrent`). On WSL2 (Mesa 23.2.1 D3D12) each `eglMakeCurrent(NO_CONTEXT)`
took about 0.7 ms, about 1.5 ms per camera with the deferred read (fleet, 4 cameras, measured
2026-12-11). `holding(cams)` makes the context current once for a block of renders; inside it
the per-render make_current / make_uncurrent of that context are no-ops.

Only the offscreen rasterizer is held (no interactive viewer: its window context is another
one). The context is released when the block ends, also on an exception.

Depends on Genesis 1.5.0 internals: `Camera._rasterizer` with `_offscreen` and `_renderer`
(the `OffscreenRenderer`), `OffscreenRenderer.make_current / make_uncurrent`.
"""
from __future__ import annotations

import contextlib

_HELD: set[int] = set()


def install() -> None:
    """Wrap OffscreenRenderer.make_current / make_uncurrent once (idempotent)."""
    from genesis.ext.pyrender.offscreen import OffscreenRenderer as O
    if getattr(O.make_current, "_coaria_held", False):
        return
    orig_cur, orig_uncur = O.make_current, O.make_uncurrent

    def make_current(self):
        if id(self) in _HELD:
            return None
        return orig_cur(self)

    def make_uncurrent(self):
        if id(self) in _HELD:
            return None
        return orig_uncur(self)

    make_current._coaria_held = True
    make_current._coaria_orig = orig_cur
    make_uncurrent._coaria_orig = orig_uncur
    O.make_current, O.make_uncurrent = make_current, make_uncurrent


def _offscreen_renderer(cams):
    for cam in cams:
        rast = getattr(cam, "_rasterizer", None)
        if rast is not None and getattr(rast, "_offscreen", False) and \
                getattr(rast, "_renderer", None) is not None:
            return rast._renderer
    return None


@contextlib.contextmanager
def holding(cams):
    """The offscreen GL context of `cams` stays current inside the block (no-op without one,
    e.g. with the interactive viewer or the ray tracer, or when already held)."""
    r = _offscreen_renderer(cams)
    if r is None or id(r) in _HELD:
        yield
        return
    install()
    from genesis.ext.pyrender.offscreen import OffscreenRenderer as O
    O.make_current._coaria_orig(r)
    _HELD.add(id(r))
    try:
        yield
    finally:
        _HELD.discard(id(r))
        O.make_uncurrent._coaria_orig(r)


def held(cams) -> bool:
    r = _offscreen_renderer(cams)
    return r is not None and id(r) in _HELD
