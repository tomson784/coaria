"""Rewrite the vertices of a drawn debug mesh in place (Genesis rasterizer).

A debug mesh (`scene.draw_debug_mesh`) is drawn as a flat-shaded pyrender primitive with
streamed positions. Replacing it (`clear_debug_object` + `draw_debug_mesh`) adds a new node. The renderer then rebuilds its whole
primitive table (`JITRenderer.set_primitive`, `Scene.sorted_mesh_nodes`) and uploads the new
mesh at the next render. In the fleet demo (CAD, 4 cameras, 640x360, measured 2026-12-11) that
happened on most camera ticks, because some terrain tile or payload changed.

`rewrite(scene, marker, mesh)` instead writes the new positions, normals and colours into the
primitive of the drawn marker and queues the upload of its vertex buffers
(`JITRenderer.update_buffer`, flushed at the next render while the GL context is current). This
works when the drawn primitive is flat shaded (not indexed), has streamed positions, vertex
colours and no textures or tangents, and has at least as many triangles as the new mesh. The
triangles left over are written as degenerate ones (all corners on one vertex, so no pixels and
a zero normal); the draw call of a non-indexed primitive only reads the vertex count, which
stays. Otherwise it returns False, and the caller replaces the mesh. A mesh replaced while drawn
(it outgrew its primitive) is drawn with spare degenerate triangles (`with_headroom`), so that
the terrain tiles, whose triangle count follows the masked cells, mostly fit in place after
that.

The Genesis-side geometry of the marker (`StaticMeshBatch.geometries`, read when nodes are made)
keeps the first mesh. Nodes are only remade when the set of views changes (e.g. a debug view
added later), and then they would show that first mesh. The fleet and site demos do not do
that. The ray tracer does not draw these markers (it has its own mirror).

Depends on Genesis 1.5.0 internals: `Visualizer.context` (`RasterizerContext`) with
`_shapes_nodes[marker].nodes` and `jit` (`JITRenderer`: `_primitive_index`, `update_buffer`,
`bounds_geom`, `centroid_geom`), and the pyrender `Primitive` attributes and the buffers of
`Primitive._add_to_context` ("pos", "normal", "vertex" with the colours alone).
"""
from __future__ import annotations

from collections import Counter

import numpy as np

# why `rewrite` returned what it did, counted (for tests and probes)
STATS: Counter = Counter()

# spare triangles of a mesh drawn again because it outgrew its drawn primitive (`replace`)
HEADROOM = 1.25
MIN_SPARE = 16


_last = {"reason": None}  # why the last `rewrite` returned False


def _no(reason: str) -> bool:
    STATS[reason] += 1
    _last["reason"] = reason
    return False


def _context(scene):
    vis = getattr(scene, "visualizer", None)
    ctx = getattr(vis, "context", None) if vis is not None else None
    if ctx is None or not hasattr(ctx, "_shapes_nodes") or not hasattr(ctx, "jit"):
        return None
    return ctx


def _drawn_primitive(ctx, marker):
    sn = ctx._shapes_nodes.get(marker)
    if sn is None or len(sn.nodes) != 1 or sn.nodes[0] is None:
        return None, None
    node = sn.nodes[0]
    if node.mesh is None or len(node.mesh.primitives) != 1:
        return None, None
    return node, node.mesh.primitives[0]


def rewrite(scene, marker, mesh) -> bool:
    """Write `mesh` (a trimesh with vertex colours) into the drawn primitive of `marker`; False
    (nothing changed) when that is not possible (see the module docstring)."""
    ctx = _context(scene)
    if ctx is None or marker is None or mesh is None:
        return _no("no context")
    node, prim = _drawn_primitive(ctx, marker)
    if prim is None:
        return _no("not drawn yet")  # its nodes are made at the next render
    # flat shaded (not indexed), streamed positions and normals, vertex colours alone in the
    # "vertex" buffer (the layout of a debug mesh)
    if (prim.indices is not None or prim.vertex_mapping is None or not prim.stream_positions
            or prim.tangents is not None or prim.texcoord_0 is not None
            or prim.texcoord_1 is not None or prim.color_0 is None or prim.normals is None):
        return _no("layout")
    faces = np.asarray(mesh.faces)
    if len(mesh.vertices) == 0:
        return _no("empty")
    cap = len(prim.positions) // 3
    if len(faces) > cap:
        return _no("triangle count")
    if len(faces) < cap:  # fewer triangles: the rest drawn as degenerate ones (no pixels)
        faces = _pad_faces(faces, cap)
    jit = ctx.jit
    i = jit._primitive_index.get(prim)
    if i is None:
        return _no("not in the renderer")
    vc = getattr(mesh.visual, "vertex_colors", None)
    if vc is None or len(vc) != len(mesh.vertices):
        return _no("colours")
    positions = np.asarray(mesh.vertices)[faces].reshape((-1, 3))
    prim.positions = positions
    prim.normals = prim.calc_vertex_normal()  # as Primitive._add_to_context uploads them
    prim.color_0 = np.asarray(vc)[faces].reshape((3 * len(faces), -1))
    prim.vertex_mapping = faces.reshape((-1,))
    # the buffers of Primitive._add_to_context with streamed positions: "pos", "normal", and
    # "vertex" holding the colours alone; "pos" also moves the bounds of the geometry
    jit.update_buffer([prim], "pos", (prim.positions,))
    jit.update_buffer([prim], "normal", (np.ascontiguousarray(prim.normals, np.float32),))
    jit.update_buffer([prim], "vertex", (np.ascontiguousarray(prim.color_0, np.float32),))
    if len(positions):
        jit.centroid_geom[i] = 0.5 * (jit.bounds_geom[i, 0] + jit.bounds_geom[i, 1])
    node.mesh._bounds = None
    STATS["rewritten"] += 1
    return True


def _pad_faces(faces: np.ndarray, n: int) -> np.ndarray:
    """`faces` followed by degenerate triangles (all three corners on vertex 0) up to `n`."""
    out = np.zeros((n, 3), dtype=faces.dtype if len(faces) else np.int64)
    out[:len(faces)] = faces
    return out


def with_headroom(mesh, headroom: float = HEADROOM):
    """`mesh` with degenerate triangles appended, so that later meshes with up to `headroom`
    times its triangle count (plus MIN_SPARE) can be written into its drawn primitive."""
    import trimesh
    faces = np.asarray(mesh.faces)
    n = len(faces)
    cap = max(int(np.ceil(n * headroom)), n + MIN_SPARE)
    vc = getattr(mesh.visual, "vertex_colors", None)
    return trimesh.Trimesh(np.asarray(mesh.vertices), _pad_faces(faces, cap),
                           vertex_colors=None if vc is None else np.asarray(vc), process=False)


def replace(scene, dbg: dict, poses: dict, key: str, mesh, T=None) -> str:
    """Draw `mesh` as debug mesh `key` (`dbg`: key -> marker; `poses`: key -> the transform it
    was drawn with, None for none), rewriting the drawn one in place when possible. Returns
    "rewritten", "drawn" or "removed" (mesh None)."""
    old = dbg.get(key)
    _last["reason"] = None
    if old is not None and mesh is not None and rewrite(scene, old, mesh):
        if T is not None:
            T = np.asarray(T, float)
            prev = poses.get(key)
            if prev is None or not np.array_equal(prev, T):
                scene.update_debug_objects([old], [T])
                poses[key] = T.copy()
        return "rewritten"
    dbg.pop(key, None)
    poses.pop(key, None)
    if old is not None:
        scene.clear_debug_object(old)
    if mesh is None:
        return "removed"
    if _last["reason"] == "triangle count":
        # it outgrew the drawn one: drawn with spare triangles, so that the next ones of this
        # key fit in place
        mesh = with_headroom(mesh)
    if T is not None:
        dbg[key] = scene.draw_debug_mesh(mesh, T=T)
        poses[key] = np.array(T, float, copy=True)
    else:
        dbg[key] = scene.draw_debug_mesh(mesh)
        poses[key] = None
    return "drawn"
