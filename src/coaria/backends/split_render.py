"""Camera work spread over ticks (site render_mode "split", the bridge's realtime default for the site machines since 2026-12-13, SiteConfig's own default stays "sync").

In render_mode "deferred" the camera tick k carries three parts on one physics tick: the
visual update (poses and terrain meshes into the Genesis scene, "vis"), the draw, and the read
back of the images of the previous camera tick. "split" puts them on three different steps:

- step k (camera tick, the acquisition): vis, the camera poses, and the sync of the renderer's
  nodes with the scene (`sync`: `RasterizerContext.update(force_render=True)`, which in the
  other modes runs inside the first camera render);
- step k + 1: the draw of every camera (`frozen`: the node sync is skipped, so the draw shows
  the nodes as they were synced at step k, whatever physics did at step k + 1);
- the step before the next camera tick (k + 4 for 20 Hz at 100 Hz; at least k + 2): the read
  back (`deferred_readback.collect_all`); the images carry stamp k. Read at k + 2, the read
  waited longer for the GPU (WSL2 D3D12).

Genesis 1.5.0 copies the solver state into the pyrender nodes only in `RasterizerContext.
update` (`_sync_shapes` -> `_sync_shape_nodes`: host arrays written into the nodes), which
`Camera.render` -> `Rasterizer.update_scene` calls before drawing. It re-syncs when forced or
when the simulation step counter (`sim.cur_step_global`) moved, i.e. after a `scene.step()` of
physics (physical machines, grain pool, particles). The debug meshes of the terrain tiles and
the payload (`marker_inplace`), the grain visibility (`EntityVisibility`) and the camera nodes
(`Camera.set_pose` -> `Rasterizer.update_camera`) are written into the nodes directly, by the
vis part only. So while `frozen()` is active a draw shows the state of the last `sync`.

Depends on Genesis 1.5.0 internals: `genesis.vis.rasterizer_context.RasterizerContext.update`
and `Visualizer.context`.
"""
from __future__ import annotations

import contextlib

_STATE = {"frozen": False}


def install() -> None:
    """Wrap RasterizerContext.update once (idempotent)."""
    from genesis.vis.rasterizer_context import RasterizerContext as C
    if getattr(C.update, "_coaria_split", False):
        return
    orig = C.update

    def update(self, force_render: bool = False):
        if _STATE["frozen"]:
            return None
        return orig(self, force_render)

    update._coaria_split = True
    update._coaria_orig = orig
    C.update = update


def sync(scene) -> None:
    """Copy the scene's current state into the renderer's nodes now (the vis step)."""
    install()
    scene.visualizer.context.update(force_render=True)


@contextlib.contextmanager
def frozen():
    """Camera renders inside draw the nodes as the last `sync` left them."""
    install()
    _STATE["frozen"] = True
    try:
        yield
    finally:
        _STATE["frozen"] = False
