"""Skip the GL context bookkeeping of a render when no node was added or removed (Genesis rasterizer).

`JITRenderer.update_context` runs again each time the scene revision advanced. The revision also
advances when a mesh node moves or a vertex buffer update is queued, which happens on every camera
tick of the fleet and site demos. Each run rebuilds the set of the scene's meshes and the set of
their textures (some 140 meshes, about 1 ms per camera tick in the fleet demo, measured
2026-12-11), only to find nothing to add to or remove from the GL context.

`install()` counts the node additions and removals of every pyrender scene (`Scene.add_node`,
`Scene._remove_node`, `Scene.clear`). `update_context` then returns at once when the count and
the shadow flags are those it last ran for. The context holds exactly what it held: the mesh
set changes only by adding or removing nodes, textures are bound to their materials when the
mesh is made (Genesis writes the layers of batched textures in place), and the shadow textures
depend on the lights, which are nodes as well.

Depends on Genesis 1.5.0 internals: `pyrender.Scene.add_node / _remove_node / clear`,
`JITRenderer.update_context` and its `_context_revision` (reset to None by `delete`).
"""
from __future__ import annotations


def _counted(orig):
    """`orig` (a pyrender Scene method adding or removing nodes) counting its calls on the
    scene (`_coaria_nodes_rev`)."""
    def f(self, *a, **k):
        self.__dict__["_coaria_nodes_rev"] = self.__dict__.get("_coaria_nodes_rev", 0) + 1
        return orig(self, *a, **k)
    f.__name__, f.__doc__ = orig.__name__, orig.__doc__
    return f


def _skipping(orig, shadow_bits: int):
    """`JITRenderer.update_context` returning at once while the scene's node count and the
    shadow flags are those of its last run (see the module docstring)."""
    def update_context(self, scene, flags):
        key = (id(scene), scene.__dict__.get("_coaria_nodes_rev", 0), flags & shadow_bits)
        if self._context_revision is not None and self.__dict__.get("_coaria_ctx_key") == key:
            self._context_revision = (scene.revision, flags & shadow_bits)
            return None
        out = orig(self, scene, flags)
        self.__dict__["_coaria_ctx_key"] = key
        return out
    update_context._coaria_skip = True
    return update_context


def install() -> None:
    """Wrap the pyrender scene node changes and JITRenderer.update_context once (idempotent)."""
    import genesis.ext.pyrender.jit_render as jr
    import genesis.ext.pyrender.scene as ps
    from genesis.ext.pyrender.constants import RenderFlags
    J, S = jr.JITRenderer, ps.Scene
    if getattr(J.update_context, "_coaria_skip", False):
        return
    S.add_node = _counted(S.add_node)
    S._remove_node = _counted(S._remove_node)
    S.clear = _counted(S.clear)
    J.update_context = _skipping(J.update_context, int(
        RenderFlags.SHADOWS_DIRECTIONAL | RenderFlags.SHADOWS_POINT | RenderFlags.SHADOWS_SPOT))


def installed() -> bool:
    try:
        import genesis.ext.pyrender.jit_render as jr
    except ImportError:
        return False
    return getattr(jr.JITRenderer.update_context, "_coaria_skip", False)
