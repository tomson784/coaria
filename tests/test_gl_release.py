"""coaria.backends.gl_release: GL contexts of dropped Genesis scenes are released (one full
collection) before the next scene, only when an offscreen renderer was made since the last
collection and is not freed yet."""
import gc
import types
import weakref

import pytest

from coaria.backends import gl_release as gr


class _Renderer:
    """Stands in for pyrender.OffscreenRenderer: part of a reference cycle (like a scene)."""

    def __init__(self):
        self.me = self


@pytest.fixture
def fresh(monkeypatch):
    monkeypatch.setattr(gr, "_STATE", {"installed": True, "made": 0, "made_at_collect": 0})
    monkeypatch.setattr(gr, "_LIVE", weakref.WeakSet())
    calls = []
    # only gl_release's collections are counted (finalizers of other garbage may collect too)
    monkeypatch.setattr(gr, "gc", types.SimpleNamespace(
        collect=lambda: calls.append(1) or gc.collect()))
    return calls


def _made(r):
    gr._LIVE.add(r)
    gr._STATE["made"] += 1


def test_no_renderer_no_collection(fresh):
    assert not gr.before_new_scene()
    assert fresh == []


def test_dropped_renderer_is_collected_once(fresh):
    gc.disable()  # the cycle must wait for before_new_scene, not an automatic collection
    try:
        r = _Renderer()
        _made(r)
        del r
        assert gr.live_renderers() == 1  # garbage, not freed yet
        assert gr.before_new_scene()
        assert gr.live_renderers() == 0 and fresh == [1]
        assert not gr.before_new_scene()  # nothing new since: no second collection
        assert fresh == [1]
    finally:
        gc.enable()


def test_held_renderer_does_not_collect_again(fresh):
    r = _Renderer()
    _made(r)
    assert gr.before_new_scene()
    assert gr.live_renderers() == 1  # still referenced: kept
    assert not gr.before_new_scene()  # no renderer made since the last collection
    _made(_Renderer())
    assert gr.before_new_scene()
    assert fresh == [1, 1]
    del r


def test_install_tracks_genesis_offscreen_renderers():
    pytest.importorskip("genesis")
    from genesis.ext.pyrender import offscreen
    gr.install()
    gr.install()  # idempotent: wrapped once
    init = offscreen.OffscreenRenderer.__init__
    gr.install()
    assert offscreen.OffscreenRenderer.__init__ is init
    assert gr._STATE["installed"]
