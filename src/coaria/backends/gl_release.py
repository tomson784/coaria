"""Release the GL contexts of unreachable Genesis scenes before a new scene is made.

A Genesis rasterizer scene with cameras owns one offscreen GL context (`pyrender.
OffscreenRenderer`, EGL on Linux). The scene, its visualizer and its entities reference each
other, so a scene the caller has dropped is freed only by Python's cyclic garbage collector;
until then its context stays alive (`Scene.__del__` -> `Visualizer.destroy` ->
`OffscreenRenderer.delete` -> `eglDestroyContext`). When that happens depends on the allocation
history of the whole process.

On the WSL2 GL stack used here (Mesa d3d12 over /dev/dxg, measured 2026-12-17) the 10th
simultaneously live EGL context corrupts the C heap: the first texture uploads of that context
abort the process ("malloc(): unsorted double linked list corrupted" / "double free or
corruption"); nine are fine (a bare EGL script creating contexts in a loop without destroying
them reproduces it). A process that makes scene after scene, such as the test suite, reached
that limit as soon as a few collections came later than before (the numba kernels' compilation
moved the collector's schedule: the full suite aborted in
tests/test_site_split_render.py with nine live contexts, none of them reachable).

`before_new_scene()` (called by `render_setup.scene_renderer`, i.e. at every rasterizer
`gs.Scene` of the backends) runs one full collection when an offscreen renderer was created
since the last collection and is still alive (possibly only as garbage). The contexts of dropped
scenes are then destroyed here, on the caller's thread, between scenes, and not at an arbitrary
later allocation; at most one collection per scene that had cameras, none in processes without
cameras. Scenes the caller still holds keep their contexts (the limit still applies to them).

Depends on Genesis 1.5.0 internals: `genesis.ext.pyrender.offscreen.OffscreenRenderer`
(`__init__` creates the context).
"""
from __future__ import annotations

import gc
import threading
import weakref

_LOCK = threading.Lock()
_STATE = {"installed": False, "made": 0, "made_at_collect": 0}
_LIVE: weakref.WeakSet = weakref.WeakSet()


def install() -> None:
    """Track the offscreen renderers Genesis creates (idempotent)."""
    with _LOCK:
        if _STATE["installed"]:
            return
        from genesis.ext.pyrender import offscreen
        R = offscreen.OffscreenRenderer
        orig = R.__init__

        def __init__(self, *a, **k):
            orig(self, *a, **k)
            with _LOCK:
                _LIVE.add(self)
                _STATE["made"] += 1

        __init__.__doc__ = orig.__doc__
        R.__init__ = __init__
        _STATE["installed"] = True


def before_new_scene() -> bool:
    """Collect garbage once if an offscreen renderer was created since the last collection
    and has not been freed yet. Returns whether it collected."""
    with _LOCK:
        if _STATE["made"] == _STATE["made_at_collect"] or not len(_LIVE):
            return False
        _STATE["made_at_collect"] = _STATE["made"]
    gc.collect()
    return True


def live_renderers() -> int:
    """Offscreen renderers not freed yet (reachable or garbage awaiting collection)."""
    return len(_LIVE)


__all__ = ["before_new_scene", "install", "live_renderers"]
