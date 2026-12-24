"""Ray-traced display (Genesis RayTracer = LuisaRender) of the COARIA display meshes.

The rasterizer draws the T0 terrain tiles, bucket payload, truck loads, rocks and scenery as
Genesis *debug* meshes with vertex colours. The ray tracer draws neither debug objects nor
vertex colours, so every such mesh is mirrored into LuisaRender as a deformable shape:

- one fixed palette texture per shape: every RGB colour quantized to `LEVELS` levels per
  channel has one texel (`palette_image`);
- each face gets the palette texel of its mean vertex colour; its three (unshared) vertices map
  to that texel's centre (`palette_mesh`);
- smooth vertex normals copied from the source mesh;
- updates only replace vertices / uvs (`update_deformable`): the surface and texture are
  created once per key. Re-adding a surface or shape under the same name crashed LuisaRender
  (segfault, measured with the 2026-12 build), so it is never done; a hidden mesh is parked as
  a degenerate triangle far below the ground.

Entities (robot URDFs, rigid rocks, the ground plane) are drawn by the ray tracer itself.
Genesis 1.5.0 internals used: `Raytracer.add_surface`, `add_deformable`, `update_deformable`
(public methods of genesis.vis.raytracer, not a documented extension API).
"""
from __future__ import annotations

import numpy as np

ROUGHNESS = 0.9  # Plastic roughness of the mirrored meshes (and of the particle surface)
LEVELS = 64  # per channel: 64^3 colours = a 512 x 512 palette (8 x 8 tiles of 64 x 64)
_TILES = 8   # red level r -> tile (r // 8, r % 8); inside a tile x = blue, y = green
SIZE = LEVELS * _TILES


def palette_image() -> np.ndarray:
    """(SIZE, SIZE, 3) uint8: texel (row, col) holds the colour of its palette index. Neighbour
    texels differ by one level of green or blue, so filtering between them stays close."""
    row, col = np.mgrid[0:SIZE, 0:SIZE]
    r = (row // LEVELS) * _TILES + col // LEVELS
    g, b = row % LEVELS, col % LEVELS
    lv = np.stack([r, g, b], -1).astype(np.float32)
    return np.round(lv * 255.0 / (LEVELS - 1)).astype(np.uint8)


def palette_uv(rgb: np.ndarray) -> np.ndarray:
    """(N,3) uint8 colours -> (N,2) uv of their palette texel centres. LuisaRender samples
    image row 0 at v = 0 (v down; checked by rendering, 2026-12-05)."""
    lv = np.rint(np.asarray(rgb, np.float32) * (LEVELS - 1) / 255.0).astype(np.int64)
    r, g, b = lv[:, 0], lv[:, 1], lv[:, 2]
    row = (r // _TILES) * LEVELS + g
    col = (r % _TILES) * LEVELS + b
    return np.column_stack([(col + 0.5) / SIZE, (row + 0.5) / SIZE])


def palette_mesh(mesh, T: np.ndarray | None = None):
    """(vertices (3F,3), faces (F,3), normals (3F,3), uvs (3F,2)) for the palette texture."""
    v = np.asarray(mesh.vertices, np.float64)
    f = np.asarray(mesh.faces, np.int64)
    nrm = np.asarray(mesh.vertex_normals, np.float64)
    vc = getattr(mesh.visual, "vertex_colors", None)
    if vc is None or len(vc) != len(v):
        col = np.full((len(f), 3), 160, np.uint8)
    else:
        col = np.asarray(vc)[:, :3].astype(np.float32)[f].mean(1).round().astype(np.uint8)
    if T is not None:
        v = v @ T[:3, :3].T + T[:3, 3]
        nrm = nrm @ T[:3, :3].T
    n = len(f)
    verts = v[f].reshape(-1, 3)
    normals = nrm[f].reshape(-1, 3)
    uvs = np.repeat(palette_uv(col), 3, axis=0)
    faces = np.arange(3 * n, dtype=np.int64).reshape(n, 3)
    return (verts.astype(np.float32), faces.astype(np.int32), normals.astype(np.float32),
            uvs.astype(np.float32))


_PARKED = (np.array([[0, 0, -5000.0], [0.01, 0, -5000.0], [0, 0.01, -5000.0]], np.float32),
           np.array([[0, 1, 2]], np.int32), np.tile(np.array([[0, 0, 1.0]], np.float32), (3, 1)),
           np.zeros((3, 2), np.float32))


class RayTraceMirror:
    """Keeps one LuisaRender deformable shape per display-mesh key of a built Genesis scene
    whose renderer is gs.renderers.RayTracer."""

    def __init__(self, scene, roughness: float = ROUGHNESS) -> None:
        self.rt = scene.visualizer.raytracer
        if self.rt is None:
            raise RuntimeError("the scene does not use the ray tracer")
        self.roughness = roughness
        self._shapes: set[str] = set()
        self._palette = palette_image()
        self.updates = 0

    @staticmethod
    def _name(key: str) -> str:
        return f"coaria_{key}"

    def _create(self, name: str) -> None:
        import genesis as gs
        surface = gs.surfaces.Plastic(
            roughness=self.roughness,
            diffuse_texture=gs.textures.ImageTexture(image_array=self._palette, encoding="srgb"))
        self.rt.add_surface(name, surface)
        self.rt.add_deformable(name)
        self._shapes.add(name)

    def set(self, key: str, mesh, T: np.ndarray | None = None) -> None:
        """Show `mesh` (trimesh with vertex colours, in world frame or posed by T) as `key`;
        None hides it."""
        name = self._name(key)
        if mesh is None or len(mesh.faces) == 0:
            if name in self._shapes:
                self.rt.update_deformable(name, *_PARKED)
            return
        if name not in self._shapes:
            self._create(name)
        self.rt.update_deformable(name, *palette_mesh(mesh, T))
        self.updates += 1


__all__ = ["RayTraceMirror", "palette_image", "palette_mesh", "palette_uv"]
