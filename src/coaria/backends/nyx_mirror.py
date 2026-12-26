"""EXPERIMENTAL: COARIA scenes in the Nyx renderer (gs-nyx-plugin 0.1.12 only).

Nyx draws the rigid entities of a Genesis scene, but not its debug meshes, which COARIA uses for
terrain, loads and scenery. It does have dynamic meshes whose vertices and triangles may change
every frame; the plugin uses them for reconstructed particle surfaces. `NyxMirror` adds one such
instance without any particle solver. It has a fixed triangle budget that all display meshes
share (`TriangleArena`); `set` has the interface of `RayTraceMirror.set`.

  mirror = NyxMirror(200_000, "outputs/nyx")
  with mirror.building():      # the plugin is adapted only inside this block
      scene.build()
  mirror.set("terrain", mesh)  # shown by the next image of a stale camera

`building` also corrects how URDF entities are passed on: the plugin lets Nyx load the URDF and
addresses its parts by link name, so of a link with several visuals only one is drawn. Here every
visual geometry becomes an instance of its own; the physics scene is not touched. COARIA's
colours are sRGB values, Nyx takes linear ones: they are converted.

Machines that Genesis only draws (material Kinematic: the display machine of `--motion dynamic`,
those of the fleet) belong to another solver, which the plugin does not read; `_Solvers` shows
both as one. `hide` takes rigid entities out of the picture (parked grains).

Colours of the display meshes use the palette texture of `RayTraceMirror`, one colour per face
(flat shading). Plugin internals used: `NyxSceneExporter`, `NyxPyRenderer` (`_sph_recon_*`,
`_update_recon_slot`, `_deformable_*_backend`) and helper modules, so the version is checked.
"""
from __future__ import annotations

from contextlib import contextmanager
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from coaria.backends.raytrace_mirror import ROUGHNESS, palette_image, palette_uv
from coaria.robots.nyx_urdf import srgb_to_linear

PLUGIN_VERSION = "0.1.12"
HIDDEN_Z = -500.0  # m; hidden entities are drawn there, below every floor
SUN_SCALE = 10.0 / 3.0  # Nyx intensity per unit of the presets' sun (set by eye, provisional)


def check_plugin() -> None:
    try:
        found = version("gs-nyx-plugin")
    except PackageNotFoundError:
        found = None
    if found != PLUGIN_VERSION:
        raise RuntimeError(f"renderer 'nyx' needs gs-nyx-plugin {PLUGIN_VERSION} (found: {found}) "
                           "in an environment of its own: docs/architecture.md section 8.5")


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


class TriangleArena:
    """Ranges of a fixed triangle buffer, one per key. A mesh that outgrows its range moves to a
    larger one; when no free range is long enough, all are packed again. The changes since the
    last `take` are kept as ranges to clear (applied first) and meshes to write."""

    def __init__(self, triangles: int) -> None:
        self.triangles = int(triangles)
        self._free: list[tuple[int, int]] = [(0, self.triangles)]  # (start, size), sorted
        self._range: dict[str, tuple[int, int]] = {}  # key -> (start, capacity)
        self._shown: dict[str, int] = {}  # key -> triangles in use
        self._clear: list[tuple[int, int]] = []  # (start, end)
        self._write: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        self._data: dict[str, tuple[np.ndarray, np.ndarray]] = {}  # shown meshes, for packing

    @property
    def used(self) -> int:
        return sum(self._shown.values())

    def _allocate(self, key: str, n: int) -> None:
        for cap in (n + n // 4, n):  # room to grow, else the exact size
            for i, (a, size) in enumerate(self._free):
                if size >= cap:
                    self._free[i:i + 1] = [(a + cap, size - cap)] if size > cap else []
                    self._range[key] = (a, cap)
                    return
        if self.used + n <= self.triangles:
            self._pack()
            a = self._free[0][0]
            self._free = [(a + n, self._free[0][1] - n)] if self._free[0][1] > n else []
            self._range[key] = (a, n)
            return
        raise ValueError(f"Nyx display meshes: no room for {key!r} with {n} triangles "
                         f"({self.used} of {self.triangles} in use)")

    def _pack(self) -> None:
        """Move every shown mesh to the front without spare room; the free rest is one range."""
        self._clear = [(0, self.triangles)]
        a = 0
        for key, used in self._shown.items():
            self._range[key] = (a, used)
            a += used
        self._write = dict(self._data)
        self._free = [(a, self.triangles - a)]

    def _release(self, key: str) -> None:
        r = self._range.pop(key, None)
        if r is None:
            return
        merged: list[tuple[int, int]] = []
        for a, size in sorted([*self._free, r]):
            if merged and sum(merged[-1]) == a:
                merged[-1] = (merged[-1][0], merged[-1][1] + size)
            else:
                merged.append((a, size))
        self._free = merged

    def set(self, key: str, verts: np.ndarray, uvs: np.ndarray) -> None:
        """Triangles of `key`: (3n,3) vertices and (3n,2) uvs; n = 0 hides it."""
        n = len(verts) // 3
        a, cap = self._range.get(key, (0, 0))
        shown = self._shown.pop(key, 0)
        self._write.pop(key, None)
        self._data.pop(key, None)
        if n > cap or n == 0:
            if shown:
                self._clear.append((a, a + shown))
            self._release(key)
            if n == 0:
                return
            self._allocate(key, n)
        elif n < shown:
            self._clear.append((a + n, a + shown))
        self._shown[key] = n
        self._write[key] = self._data[key] = (verts, uvs)

    def take(self) -> tuple[list[tuple[int, int]], list[tuple[int, np.ndarray, np.ndarray]]]:
        """(ranges to clear, (start, vertices, uvs) to write) since the last call."""
        clear, self._clear = self._clear, []
        write = [(self._range[k][0], v, uv) for k, (v, uv) in self._write.items()]
        self._write = {}
        return clear, write


class _Slot:
    """Stands in for a Genesis entity in the exporter and the renderer."""

    def __init__(self, arena: TriangleArena, surface) -> None:
        self.arena, self.surface = arena, surface
        self.morph = SimpleNamespace(visualization=True)


class _Solvers:
    """The rigid and the kinematic solver as one, for the plugin's renderer: their visual
    geometries in a row. `hidden`: entities moved out of sight (all their geometries)."""

    def __init__(self, scene, mirror) -> None:
        self._solvers = [s for s in (scene.rigid_solver, scene.kinematic_solver) if s.n_vgeoms]
        self._mirror = mirror
        self._hidden_for, self._hidden = frozenset(), None  # entity ids, their positions in `vgeoms`
        self.vgeoms = [g for s in self._solvers for g in s.vgeoms]
        self.n_vgeoms = len(self.vgeoms)
        self.render_context = self

    @property
    def dynamic_textures(self):
        return self

    def get(self, vmesh):  # of `dynamic_textures`
        return [t for s in self._solvers for t in s.render_context.dynamic_textures.get(vmesh)]

    def get_shapes(self):
        import torch
        shapes = [s.render_context.get_shapes()[0] for s in self._solvers]
        pos = torch.cat([s.pos for s in shapes], dim=1)
        hidden = self._mirror.hidden
        if hidden != self._hidden_for:
            self._hidden = torch.tensor([i for i, g in enumerate(self.vgeoms)
                                         if id(g.entity) in hidden],
                                        dtype=torch.long, device=pos.device)
            self._hidden_for = hidden
        if hidden:
            pos[:, self._hidden, 2] = HIDDEN_Z
        return (SimpleNamespace(pos=pos, quat=torch.cat([s.quat for s in shapes], dim=1)),)


class NyxMirror:
    def __init__(self, triangles: int, cache_dir: Path | str,
                 roughness: float = ROUGHNESS) -> None:
        """triangles: budget of all display meshes together (every triangle of it costs GPU
        memory and render time, used or not)."""
        check_plugin()
        import genesis as gs
        from PIL import Image
        palette = Path(cache_dir).resolve() / "nyx_palette.png"
        palette.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(palette_image()).save(palette)
        self.arena = TriangleArena(triangles)
        self._slot = _Slot(self.arena, gs.surfaces.Rough(
            roughness=roughness, double_sided=True,
            diffuse_texture=gs.textures.ImageTexture(image_path=str(palette), encoding="srgb")))
        self.hidden: frozenset[int] = frozenset()  # ids of the entities not to draw (`hide`)
        self.updates = 0

    def set(self, key: str, mesh, T: np.ndarray | None = None) -> None:
        """Show `mesh` (trimesh with vertex colours) as `key`; None hides it."""
        if mesh is None or len(mesh.faces) == 0:
            self.arena.set(key, np.zeros((0, 3), np.float32), np.zeros((0, 2), np.float32))
            return
        self.arena.set(key, *face_soup(mesh, T))
        self.updates += 1

    def hide(self, entities) -> None:
        """Do not draw these entities of the scene; the others are shown again."""
        self.hidden = frozenset(id(e) for e in entities)

    @contextmanager
    def building(self):
        """Adapt the plugin while the scene is built."""
        import genesis as gs
        from gs_nyx_plugin import nyx_camera_sensor as sensor
        from gs_nyx_plugin import nyx_entity_utils as entity_utils
        from gs_nyx_plugin import nyx_material_utils as material_utils
        from gs_nyx_plugin import nyx_recon_utils as recon_utils
        from gs_nyx_plugin import nyx_scene_utils as scene_utils
        mirror, slot = self, self._slot
        budget = _slot_first(recon_utils.budget, lambda _solver, e: (
            3 * e.arena.triangles, e.arena.triangles), 1)
        build_override = material_utils.build_override
        node_name = scene_utils.node_name
        exported_from_memory = scene_utils.is_mesh_exported_from_memory
        at_geom_level = entity_utils.should_export_at_geom_level

        def is_urdf(entity) -> bool:
            return isinstance(entity.morph, gs.morphs.URDF)

        is_rigid = entity_utils.is_rigid

        def is_posed(entity) -> bool:  # rigid, or only drawn
            return is_rigid(entity) or isinstance(entity, gs.engine.entities.KinematicEntity)

        def urdf_node(vgeom) -> str:
            return f"{vgeom.link.name}_{vgeom.link.vgeoms.index(vgeom)}"

        def linear_override(*a, **k):
            mat = build_override(*a, **k)
            c = mat.albedoColor
            mat.albedoColor = type(c)(*(srgb_to_linear(x) for x in (c.x, c.y, c.z)), c.w)
            return mat

        class SceneView:
            """The scene with the slot appended to its entities."""

            def __init__(self, scene):
                self._scene = scene
                self.rigid_solver = scene.rigid_solver  # of the entity being exported

            def __getattr__(self, name):
                return getattr(self._scene, name)

            @property
            def entities(self):
                return [*self._scene.entities, slot]

        class Exporter(sensor.NyxSceneExporter):
            def __init__(self, scene, *a, **k):
                super().__init__(SceneView(scene), *a, **k)

            def _build_vgeom_instances(self, entity, instance_idx):
                self._scene.rigid_solver = entity.solver
                end = super()._build_vgeom_instances(entity, instance_idx)
                if is_urdf(entity):
                    for i, vgeom in enumerate(entity.vgeoms):
                        inst = self._scene_asset.get_instance(instance_idx + i)
                        inst.name = urdf_node(vgeom)
                        self._scene_asset.set_instance(instance_idx + i, inst)
                return end

        class Renderer(sensor.NyxPyRenderer):
            def __init__(self, *a, **k):
                super().__init__(*a, **k)
                self._rigid_solver = _Solvers(self._scene, mirror)

            @property
            def _sph_recon_entity_list(self):
                return [*super()._sph_recon_entity_list, slot]

            @property
            def _sph_recon_verts_budget(self):
                return sum(budget(self._sph_solver, e)[0] for e in self._sph_recon_entity_list)

            @property
            def _sph_recon_tris_budget(self):
                return sum(budget(self._sph_solver, e)[1] for e in self._sph_recon_entity_list)

            def _update_recon_slot(self, rs, env_index):
                if not isinstance(rs.entity, _Slot):
                    return super()._update_recon_slot(rs, env_index)
                if env_index == 0:
                    self._upload(rs)

            def _upload(self, rs):
                import torch
                clear, write = rs.entity.arena.take()
                idx, t0, v0 = self._deformable_indices_backend, 3 * rs.tri_start, rs.vert_start
                for a, b in clear:  # degenerate triangles
                    idx[:, t0 + 3 * a:t0 + 3 * b] = v0
                for a, verts, uvs in write:  # unshared: triangle i is (3i, 3i+1, 3i+2)
                    v, n = v0 + 3 * a, len(verts)
                    self._deformable_verts_backend[:, v:v + n].copy_(torch.from_numpy(verts))
                    self._deformable_uvs_backend[v:v + n].copy_(torch.from_numpy(uvs))
                    idx[:, t0 + 3 * a:t0 + 3 * a + n] = torch.arange(
                        v, v + n, dtype=torch.int32, device=idx.device)

        new = {
            (sensor, "NyxSceneExporter"): Exporter,
            (sensor, "NyxPyRenderer"): Renderer,
            (recon_utils, "budget"): budget,
            (entity_utils, "is_exportable"):
                _slot_first(entity_utils.is_exportable, lambda e: True, 0),
            (entity_utils, "is_rigid"): is_posed,
            (entity_utils, "is_sph_recon"):
                _slot_first(entity_utils.is_sph_recon, lambda e: True, 0),
            (entity_utils, "should_export_at_geom_level"):
                lambda e: not isinstance(e, _Slot) and (is_urdf(e) or at_geom_level(e)),
            (scene_utils, "node_name"):
                lambda g: urdf_node(g) if is_urdf(g.entity) else node_name(g),
            (scene_utils, "is_mesh_exported_from_memory"):
                lambda g: is_urdf(g.entity) or exported_from_memory(g),
            (material_utils, "build_override"): linear_override}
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


class NyxCamera:
    """A Nyx camera sensor with the part of the gs.Camera interface that COARIA uses. Nyx draws
    all cameras of the scene at the first read after a pose change."""

    def __init__(self, sensor) -> None:
        self.sensor = sensor

    def set_pose(self, pos, lookat, up=(0.0, 0.0, 1.0)) -> None:
        self.sensor.update_camera_pose(*(tuple(float(x) for x in v) for v in (pos, lookat, up)))

    def render(self, rgb: bool = True, depth: bool = False, force_render: bool = False) -> tuple:
        if depth:
            raise ValueError("Nyx gives no depth image")
        if force_render:
            self.sensor._stale = True
        img = self.sensor.read().rgb
        return ((img[0] if img.ndim == 4 else img).cpu().numpy(),)


def add_nyx_camera(scene, q, res: tuple[int, int], fov: float, far: float) -> NyxCamera:
    """Camera with the sun and sky of the RenderQuality `q`; before scene.build()."""
    check_plugin()
    import gs_nyx.nyx_py_renderer as npr
    import gs_nyx.nyx_py_sdk as nps
    from gs_nyx_plugin.nyx_camera_options import NyxCameraOptions
    # lights and environment belong to the scene: only the first camera brings them
    first = not getattr(scene, "_coaria_nyx_lit", False)
    scene._coaria_nyx_lit = True
    lights, env = [], ()
    if first:
        sky = nps.EnvironmentMapAsset()
        sky.tint = nps.float3(*(float(c * q.sky_intensity) for c in q.sky_rgb))
        env = (sky,)
        if q.sun is not None:
            lights = [{"type": "directional", "dir": tuple(float(x) for x in q.sun.direction()),
                       "color": tuple(q.sun.color), "intensity": SUN_SCALE * q.sun.intensity}]
    return NyxCamera(scene.add_sensor(NyxCameraOptions(
        res=tuple(res), pos=(0.0, -15.0, 5.0), lookat=(6.0, 0.0, 1.0), fov=float(fov), far=far,
        spp=q.spp, denoise=q.denoise, render_mode=npr.ERenderMode.FastPathTracer,
        lights=lights, env_maps=env)))


__all__ = ["NyxCamera", "NyxMirror", "TriangleArena", "add_nyx_camera", "check_plugin",
           "face_soup"]
