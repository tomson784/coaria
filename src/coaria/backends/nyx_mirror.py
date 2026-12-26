"""EXPERIMENTAL: COARIA display meshes in the Nyx renderer (gs-nyx-plugin 0.1.12 only).

Nyx does not draw Genesis debug meshes. It does have dynamic meshes whose vertices and triangles
may change every frame, which the plugin uses for reconstructed particle surfaces. `NyxMirror`
adds such instances without any particle solver: each key gets a slot with a fixed triangle
budget, and `set` (same interface as `RayTraceMirror.set`) replaces its content.

  mirror = NyxMirror({"terrain": 131072, "load": 4096})
  with mirror.building():      # the plugin classes are replaced only inside this block
      scene.build()
  mirror.set("terrain", mesh)  # shown by the next render after a scene step

Colours use the palette texture of `RayTraceMirror`, one colour per face (flat shading).
Not wired into the COARIA backends. Plugin internals used: `NyxSceneExporter`, `NyxPyRenderer`
(`_sph_recon_*`, `_update_recon_slot`, `_deformable_*_backend`), so the version is checked.
"""
from __future__ import annotations

from contextlib import contextmanager
from importlib.metadata import version
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from coaria.backends.raytrace_mirror import ROUGHNESS, palette_image, palette_uv

PLUGIN_VERSION = "0.1.12"


def face_soup(mesh, T: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """(vertices (3F,3), uvs (3F,2)) float32: unshared triangles with their palette texel."""
    v = np.asarray(mesh.vertices, np.float32)
    f = np.asarray(mesh.faces)
    if T is not None:
        T = np.asarray(T, np.float32)
        v = v @ T[:3, :3].T + T[:3, 3]
    vc = getattr(mesh.visual, "vertex_colors", None)
    if vc is None or len(vc) != len(v):
        col = np.full((len(f), 3), 160, np.float32)
    else:
        c = np.asarray(vc)[:, :3].astype(np.float32)
        col = np.rint((c[f[:, 0]] + c[f[:, 1]] + c[f[:, 2]]) / 3.0)
    uv = np.repeat(palette_uv(col), 3, axis=0).astype(np.float32)
    return v[f.reshape(-1)], uv


class _Slot:
    """Stands in for a Genesis entity in the exporter and the renderer."""

    def __init__(self, key: str, triangles: int, surface) -> None:
        self.key, self.triangles, self.surface = key, triangles, surface
        self.morph = SimpleNamespace(visualization=True)
        self.pending: tuple[np.ndarray, np.ndarray] | None = None
        self.shown = 0  # triangles in the buffer

    @property
    def budget(self) -> tuple[int, int]:
        return 3 * self.triangles, self.triangles


class NyxMirror:
    def __init__(self, budgets: dict[str, int], cache_dir: Path | str,
                 roughness: float = ROUGHNESS) -> None:
        """budgets: maximum number of triangles per key (GPU memory is reserved for it)."""
        if version("gs-nyx-plugin") != PLUGIN_VERSION:
            raise RuntimeError(f"NyxMirror needs gs-nyx-plugin {PLUGIN_VERSION}, "
                               f"found {version('gs-nyx-plugin')}")
        import genesis as gs
        from PIL import Image
        palette = Path(cache_dir).resolve() / "nyx_palette.png"
        palette.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(palette_image()).save(palette)
        self._slots = {k: _Slot(k, int(n), gs.surfaces.Rough(
            roughness=roughness, double_sided=True,
            diffuse_texture=gs.textures.ImageTexture(image_path=str(palette), encoding="srgb")))
            for k, n in budgets.items()}
        self.updates = 0

    def set(self, key: str, mesh, T: np.ndarray | None = None) -> None:
        """Show `mesh` (trimesh with vertex colours) as `key`; None hides it."""
        slot = self._slots[key]
        if mesh is None or len(mesh.faces) == 0:
            slot.pending = (np.zeros((0, 3), np.float32), np.zeros((0, 2), np.float32))
            return
        if len(mesh.faces) > slot.triangles:
            raise ValueError(f"{key}: {len(mesh.faces)} triangles exceed the budget "
                             f"{slot.triangles}")
        slot.pending = face_soup(mesh, T)
        self.updates += 1

    @contextmanager
    def building(self):
        """Replace the plugin's exporter / renderer classes while the scene is built."""
        from gs_nyx_plugin import nyx_camera_sensor as sensor
        from gs_nyx_plugin import nyx_entity_utils as entity_utils
        from gs_nyx_plugin import nyx_recon_utils as recon_utils
        slots = list(self._slots.values())

        class SceneView:
            """The scene with the slots appended to its entities."""

            def __init__(self, scene):
                self._scene = scene

            def __getattr__(self, name):
                return getattr(self._scene, name)

            @property
            def entities(self):
                return [*self._scene.entities, *slots]

        def exporter(scene, *a, **k):
            return saved[(sensor, "NyxSceneExporter")](SceneView(scene), *a, **k)

        class Renderer(sensor.NyxPyRenderer):
            @property
            def _sph_recon_entity_list(self):
                return [*super()._sph_recon_entity_list, *slots]

            @property
            def _sph_recon_verts_budget(self):
                return sum(recon_utils_budget(self._sph_solver, e)[0]
                           for e in self._sph_recon_entity_list)

            @property
            def _sph_recon_tris_budget(self):
                return sum(recon_utils_budget(self._sph_solver, e)[1]
                           for e in self._sph_recon_entity_list)

            def _update_recon_slot(self, rs, env_index):
                if not isinstance(rs.entity, _Slot):
                    return super()._update_recon_slot(rs, env_index)
                if env_index == 0 and rs.entity.pending is not None:
                    self._upload(rs)

            def _upload(self, rs):
                import torch
                s = rs.entity
                verts, uvs = s.pending
                s.pending = None
                n, a = len(verts), rs.vert_start
                if n:
                    self._deformable_verts_backend[:, a:a + n].copy_(torch.from_numpy(verts))
                    self._deformable_uvs_backend[a:a + n].copy_(torch.from_numpy(uvs))
                # unshared vertices: triangle i is (3i, 3i+1, 3i+2), the unused tail degenerate
                t = rs.tri_start * 3
                idx = self._deformable_indices_backend
                if n > 3 * s.shown:
                    idx[:, t + 3 * s.shown:t + n] = torch.arange(
                        a + 3 * s.shown, a + n, dtype=torch.int32, device=idx.device)
                elif n < 3 * s.shown:
                    idx[:, t + n:t + 3 * s.shown] = a
                s.shown = n // 3

        recon_utils_budget = _slot_first(recon_utils.budget, lambda _solver, e: e.budget, 1)
        new = {(sensor, "NyxSceneExporter"): exporter,
               (sensor, "NyxPyRenderer"): Renderer,
               (entity_utils, "is_exportable"):
                   _slot_first(entity_utils.is_exportable, lambda e: True, 0),
               (entity_utils, "is_sph_recon"):
                   _slot_first(entity_utils.is_sph_recon, lambda e: True, 0),
               (recon_utils, "budget"): recon_utils_budget}
        saved = {k: getattr(*k) for k in new}
        try:
            for (mod, name), obj in new.items():
                setattr(mod, name, obj)
            yield self
        finally:
            for (mod, name), obj in saved.items():
                setattr(mod, name, obj)


def _slot_first(original, for_slot, arg: int):
    """`for_slot` when positional argument `arg` is a slot, else the plugin's own function."""
    def f(*a):
        return for_slot(*a) if isinstance(a[arg], _Slot) else original(*a)
    return f


__all__ = ["NyxMirror", "face_soup"]
