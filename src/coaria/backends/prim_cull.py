"""Hide drawn primitives without rebuilding the renderer's primitive table (Genesis rasterizer).

`EntityVisibility` (the parked pool rocks) used to hide a rock by `mesh.is_visible = False`.
pyrender only reads that flag when it rebuilds its table of drawn primitives
(`JITRenderer.set_primitive` after `Scene._meshes_updated`). A rock spawned or parked therefore
rebuilt the whole table: in the fleet demo (CAD, 4 cameras, 640x360, 15 s) that was 138 of the
158 rebuilds after the debug meshes were rewritten in place (`marker_inplace`, measured
2026-12-11).

`set_hidden(jit, primitives)` instead keeps every primitive in the table and sets the draw
count of the hidden ones to zero (`JITRenderer.n_indices`, the same switch Genesis uses for
the primitives of other environments, `_env_filtered_culling`). Nothing is drawn for them in the
colour, depth, segmentation and shadow passes. The scene bounds, which the directional shadow
map is fitted to, leave them out, as the rebuild did: hidden parked rocks lie far from the work
area. After a rebuild of the table (other causes), the hidden set is applied again.

Depends on Genesis 1.5.0 internals: `JITRenderer.set_primitive / update`, its arrays
`n_indices`, `render_flags`, `bounds_geom`, `translation_bounds(_grid)`, `pose`,
`scene_bounds`, `_primitive_index`, `primitive_list`, `_scene`, and the bounds block of
`JITRenderer.update` (repeated here with the hidden primitives left out).
"""
from __future__ import annotations

import numpy as np


def install() -> None:
    """Wrap JITRenderer.set_primitive and update once (idempotent)."""
    import genesis.ext.pyrender.jit_render as jr
    J = jr.JITRenderer
    if getattr(J.update, "_coaria_cull", False):
        return
    orig_set, orig_update = J.set_primitive, J.update

    def set_primitive(self, scene, node_list, primitive_list):
        out = orig_set(self, scene, node_list, primitive_list)
        self.__dict__["_coaria_mask"] = None  # a new table: its counts are all full
        if self.__dict__.get("_coaria_hidden"):
            _apply(self)
        return out

    def update(self, scene):
        rev = self._scene_revision
        out = orig_update(self, scene)
        mask = self.__dict__.get("_coaria_mask")
        if mask is not None and mask.any() and rev != self._scene_revision:
            _bounds_without(self, mask)
        return out

    set_primitive._coaria_cull = True
    update._coaria_cull = True
    J.set_primitive, J.update = set_primitive, update


def installed() -> bool:
    try:
        import genesis.ext.pyrender.jit_render as jr
    except ImportError:
        return False
    return getattr(jr.JITRenderer.update, "_coaria_cull", False)


def _full_count(prim) -> int:
    return prim.indices.size if prim.indices is not None else -len(prim.positions)


def _apply(jit) -> None:
    hidden = jit.__dict__.get("_coaria_hidden") or ()
    n = len(jit.primitive_list)
    mask = np.zeros(n, bool)
    for prim in hidden:
        i = jit._primitive_index.get(prim)
        if i is not None:
            mask[i] = True
    prev = jit.__dict__.get("_coaria_mask")
    if prev is not None and len(prev) == n:
        for i in np.flatnonzero(prev & ~mask):  # shown again
            jit.n_indices[i] = _full_count(jit.primitive_list[i])
    jit.n_indices[mask] = 0
    jit.__dict__["_coaria_mask"] = mask


def set_hidden(jit, primitives) -> None:
    """Draw nothing for `primitives` (an iterable of pyrender primitives of `jit`'s scene) and
    everything else again; the scene bounds are refreshed at the next render."""
    jit.__dict__["_coaria_hidden"] = set(primitives)
    _apply(jit)
    jit._scene.bump_revision()  # the next update refreshes the bounds (and the shadow fit)


def _bounds_without(jit, mask) -> None:
    """`JITRenderer.update`'s scene bounds (Genesis 1.5.0) with the hidden primitives left out."""
    from genesis.ext.pyrender.jit_render import CORNER_INDICES
    is_bounded = (jit.render_flags[:, 6] == 0) & ~mask
    if not is_bounded.any():
        return
    for is_grid, translation_bounds in ((False, jit.translation_bounds),
                                        (True, jit.translation_bounds_grid)):
        bounds = jit.bounds_geom + translation_bounds
        corners = bounds.reshape((-1, 6))[:, CORNER_INDICES]
        corners[jit.is_floor] = bounds[jit.is_floor].mean(axis=1)[:, np.newaxis]
        corners = np.einsum("nij,ncj->nci", jit.pose[:, :3, :3], corners) \
            + jit.pose[:, np.newaxis, :3, 3]
        corners = corners[is_bounded].reshape((-1, 3))
        jit.scene_bounds[is_grid] = np.stack((corners.min(axis=0), corners.max(axis=0)), axis=0)
