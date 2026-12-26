"""Genesis side of the render quality presets (`coaria.rendering.quality`): scene lights,
camera resolution (supersampling) and the per-camera image post-processing. Genesis is imported lazily.
"""
from __future__ import annotations

import numpy as np

from coaria.rendering.camera_model import CameraModel, make_camera_models
from coaria.rendering.quality import RenderQuality, parse_overrides, render_quality


def quality_of(cfg) -> RenderQuality:
    """RenderQuality from a backend config (`renderer` and `render_quality`;
    `render_randomize`, `render_overrides` ('supersample=1,sky_haze=0', see `parse_overrides`;
    a raw `renderer=` override there replaces the field after the preset, as before), and
    the older `shadow` flag, which still switches the shadow pass off)."""
    ov = parse_overrides(getattr(cfg, "render_overrides", "") or "")
    raw_renderer = ov.pop("renderer", None)
    q = render_quality(getattr(cfg, "render_quality", "fast"),
                       renderer=getattr(cfg, "renderer", None),
                       randomize=getattr(cfg, "render_randomize", None), **ov)
    if raw_renderer is not None:
        q = q.with_overrides(renderer=raw_renderer)
    if not getattr(cfg, "shadow", True):
        q = q.with_overrides(shadow=False)
    return q


def vis_options(q: RenderQuality, **kw):
    """gs.options.VisOptions with the preset's lights, ambient, background and shadow."""
    import genesis as gs
    opts = {"show_world_frame": False, "background_color": q.background,
                "ambient_light": q.ambient, "shadow": q.shadow}
    if q.sun is not None:
        opts["lights"] = [gs.options.vis.DirectionalLight(
            dir=q.sun.direction(), color=q.sun.color, intensity=q.sun.intensity)]
    opts.update(kw)
    return gs.options.VisOptions(**opts)


OPTIX_DIR_ENV = "COARIA_OPTIX_DIR"


def preload_optix() -> str | None:
    """Load OptiX from the directory in $COARIA_OPTIX_DIR (if set) before LuisaRender asks for
    it. For WSL2, whose driver has no Linux OptiX: the directory holds libnvoptix.so.1,
    libnvidia-rtcore.so.<ver> and libnvidia-gpucomp.so.<ver> (and nvoptix.bin) taken from the
    NVIDIA Linux driver package of the same branch (docs/manual.md 5.5). Loaded by
    absolute path with RTLD_GLOBAL, so the later dlopen("libnvoptix.so.1") by name (and its own
    dlopen of rtcore / gpucomp) resolve to the already loaded libraries; no LD_LIBRARY_PATH."""
    import ctypes
    import glob
    import os
    d = os.environ.get(OPTIX_DIR_ENV)
    if not d:
        return None
    if not os.path.isfile(os.path.join(d, "libnvoptix.so.1")):
        raise RuntimeError(f"${OPTIX_DIR_ENV}={d} has no libnvoptix.so.1")
    for pat in ("libnvidia-gpucomp.so.*", "libnvidia-rtcore.so.*", "libnvoptix.so.1"):
        for f in sorted(glob.glob(os.path.join(d, pat))):
            ctypes.CDLL(f, mode=ctypes.RTLD_GLOBAL)
    return d


def optix_available() -> bool:
    """OptiX entry point loadable: LuisaRender's CUDA backend dlopens `libnvoptix.so.1` and
    looks up `optixQueryFunctionTable`; if that fails it crashes the process (segfault, seen with
    the WSL2 driver, whose /usr/lib/wsl/lib/libnvoptix.so.1 is only a dxcore loader shim and
    whose driver store has nvoptix.bin but no Linux libnvoptix). Probe it with ctypes first,
    after `preload_optix`."""
    import ctypes
    try:
        preload_optix()
        lib = ctypes.CDLL("libnvoptix.so.1")
    except OSError:
        return False
    return hasattr(lib, "optixQueryFunctionTable")


def raytracer_available() -> bool:
    """LuisaRender importable the way Genesis 1.5.0 imports it (genesis/ext/LuisaRender/build/bin)
    and OptiX usable by its CUDA backend (`optix_available`)."""
    import importlib.util
    import os
    import sys
    try:
        import genesis
    except ImportError:
        return False
    path = os.path.join(os.path.dirname(genesis.__file__), "ext", "LuisaRender", "build", "bin")
    if path not in sys.path and os.path.isdir(path):
        sys.path.append(path)
    return importlib.util.find_spec("LuisaRenderPy") is not None and optix_available()


def _luisa_on_cuda() -> None:
    """Genesis 1.5.0 starts LuisaRender on the backend of the physics (`gs.backend.name`), so CPU
    physics asks for a Luisa 'cpu' backend that our build does not have (CUDA only). The tracer
    only receives NumPy arrays (poses, vertices), so it can run on CUDA while the physics stays
    on the CPU: map 'cpu' to 'cuda' at its init (docs/rendering_basics.md §6.3).
    Depends on genesis.vis.raytracer calling `LuisaRenderPy.init(backend=...)` (1.5.0)."""
    import genesis.vis.raytracer as rt
    lr = rt.LuisaRenderPy
    if getattr(lr.init, "_coaria_cuda", False):
        return
    orig = lr.init

    def init(*a, **kw):
        if kw.get("backend") == "cpu":
            kw["backend"] = "cuda"
        return orig(*a, **kw)

    init._coaria_cuda = True
    lr.init = init


# Vertices of the triangle an empty particle surface is replaced with under the ray tracer: far
# below the ground and degenerate, as a hidden RayTraceMirror mesh (`raytrace_mirror._PARKED`)
PARKED_SURFACE = np.array([[0.0, 0.0, -5000.0], [0.01, 0.0, -5000.0], [0.0, 0.01, -5000.0]])


def _park_empty_particle_surfaces() -> None:
    """Under the ray tracer the particles are drawn as the surface Genesis reconstructs from
    them each frame (`genesis_granular.vis_for_renderer`). With no active particle that surface
    is an empty mesh, which Genesis 1.5.0 hands to LuisaRender as a deformable shape with 0
    vertices. In the fleet scene the frame after that in which the surface became non-empty
    again hung in `LuisaRender`'s scene update (`raytracer.py` line 645, `self._scene.
    update_scene`, one CPU thread busy in the kernel, GPU idle; measured 2026-12-10, 3 times;
    not reproduced in the minimal scene of scripts/granular_probe/raytrace_particles_probe.py).
    Replacing the empty mesh with one degenerate triangle far below the ground (as
    `RayTraceMirror` hides a mesh) removed the hang. Wraps `genesis.utils.particle.
    particles_to_mesh`, which `ParticleScopedRenderContext.reconstruct` calls through the module
    (Genesis 1.5.0); a non-empty mesh is returned as it is."""
    import genesis.utils.particle as pu
    if getattr(pu.particles_to_mesh, "_coaria_parked", False):
        return
    orig = pu.particles_to_mesh

    def particles_to_mesh(*a, **kw):
        mesh = orig(*a, **kw)
        if len(mesh.faces) == 0:
            import trimesh
            mesh = trimesh.Trimesh(PARKED_SURFACE.copy(), np.array([[0, 1, 2]]), process=False)
        return mesh

    particles_to_mesh._coaria_parked = True
    pu.particles_to_mesh = particles_to_mesh


class _BoundsCachedPositions(np.ndarray):
    """Vertex positions of a pyrender primitive whose per-axis min / max (axis 0) are computed
    once (see `_cache_primitive_bounds`)."""

    def min(self, axis=None, *a, **kw):
        if axis == 0 and not a and not kw:
            c = self.__dict__.setdefault("_coaria_lo", None)
            if c is None:
                c = self.__dict__["_coaria_lo"] = np.asarray(self).min(axis=0)
            return c
        return np.asarray(self).min(axis, *a, **kw)

    def max(self, axis=None, *a, **kw):
        if axis == 0 and not a and not kw:
            c = self.__dict__.setdefault("_coaria_hi", None)
            if c is None:
                c = self.__dict__["_coaria_hi"] = np.asarray(self).max(axis=0)
            return c
        return np.asarray(self).max(axis, *a, **kw)


def _cache_primitive_bounds() -> None:
    """Genesis 1.5.0's rasterizer (`ext/pyrender/jit_render.JITRenderer.set_primitive`) rebuilds
    its table of every drawn primitive whenever a mesh node is added or removed, and reduces the
    vertices of each primitive to its bounds (`positions.min(axis=0)` / `max`) again. Our
    display meshes (terrain tiles, payload, truck load: `wl_visuals`, `draw_debug_mesh`) are
    replaced most frames, so the reductions over the unchanged CAD meshes took about 17 ms of
    the 43 ms of a 640x360 frame of the cad_wl dig (cProfile, 2026-12-11). A primitive's
    vertices are never changed in place (a new array goes through `Primitive.positions`' setter,
    also in `marker_inplace`; a deformable shape gets new nodes), so its bounds are computed once: before each rebuild the
    vertex arrays are viewed as `_BoundsCachedPositions`. The values are the same."""
    import genesis.ext.pyrender.jit_render as jr
    if getattr(jr.JITRenderer.set_primitive, "_coaria_bounds", False):
        return
    orig = jr.JITRenderer.set_primitive

    def set_primitive(self, scene, node_list, primitive_list):
        for prim in primitive_list:
            pos = prim.__dict__.get("_positions")
            if isinstance(pos, np.ndarray) and not isinstance(pos, _BoundsCachedPositions):
                prim.__dict__["_positions"] = pos.view(_BoundsCachedPositions)
        return orig(self, scene, node_list, primitive_list)

    set_primitive._coaria_bounds = True
    jr.JITRenderer.set_primitive = set_primitive


def scene_renderer(q: RenderQuality, nyx: bool = False):
    """`renderer=` for gs.Scene: None (rasterizer, Genesis default) or gs.renderers.RayTracer
    with the preset's sun (distant sphere light) and sky (emissive environment sphere).
    `nyx`: the backend can draw with Nyx (its cameras are sensors, the scene itself keeps the
    default renderer); refused otherwise.
    Called before every gs.Scene of the backends: first destroys the GL contexts of the scenes
    dropped since (`gl_release`; the WSL2 GL stack corrupts the heap at its 10th live one)."""
    if q.renderer == "nyx" and not nyx:
        raise ValueError("renderer 'nyx' is not offered by this backend "
                         "(docs/architecture.md section 8.5); use the rasterizer")
    from coaria.backends import gl_release
    gl_release.install()
    gl_release.before_new_scene()
    if q.renderer != "raytracer":
        _cache_primitive_bounds()
        from coaria.backends import prim_cull
        prim_cull.install()  # hidden pool rocks without table rebuilds (EntityVisibility)
        from coaria.backends import context_sync
        context_sync.install()  # no GL context bookkeeping while no node was added or removed
        return None
    if not raytracer_available():
        raise RuntimeError(
            "renderer 'raytracer' needs LuisaRender (LuisaRenderPy) built for Genesis "
            "1.5.0 and a loadable OptiX (libnvoptix.so.1 with optixQueryFunctionTable; on WSL2 "
            "set COARIA_OPTIX_DIR): see docs/manual.md, section 5.5")
    import genesis as gs
    _luisa_on_cuda()
    _park_empty_particle_surfaces()
    sun = q.sun
    lights = []
    if sun is not None:
        d = -np.asarray(sun.direction())  # towards the sun
        dist = 800.0
        # a sphere of radius r at distance D lights like a sun of the same angular size; the
        # intensity scale keeps the irradiance in the range of the rasterizer preset (provisional)
        lights.append(gs.renderers.SphereLight(
            pos=tuple((d * dist).tolist()), color=sun.color,
            intensity=sun.intensity * 60.0, radius=40.0))
    env = gs.surfaces.Emission(color=tuple(c * q.sky_intensity for c in q.sky_rgb))
    return gs.renderers.RayTracer(lights=lights, env_surface=env, env_radius=1500.0,
                                  tracing_depth=8)


def refuse_with_nyx(q: RenderQuality, options: dict[str, bool]) -> None:
    """renderer 'nyx' (experimental): the options in use (name: on) it is not wired for raise."""
    bad = [name for name, on in options.items() if on]
    if q.renderer == "nyx" and bad:
        raise ValueError(f"renderer 'nyx' is experimental and not offered with {', '.join(bad)} "
                         "(docs/architecture.md section 8.5); use the rasterizer")


def scene_kwargs(q: RenderQuality, nyx: bool = False) -> dict:
    """{'renderer': RayTracer} for the ray-traced preset, else {} (Genesis default rasterizer)."""
    r = scene_renderer(q, nyx)
    return {} if r is None else {"renderer": r}


def make_mirror(scene, q: RenderQuality):
    """RayTraceMirror for a built ray-traced scene, else None (display meshes go to
    scene.draw_debug_mesh as before)."""
    if q.renderer != "raytracer":
        return None
    from coaria.backends.raytrace_mirror import RayTraceMirror
    return RayTraceMirror(scene)


def camera_kwargs(q: RenderQuality) -> dict:
    """Extra gs.Scene.add_camera arguments: ray-traced cameras are not debug cameras (a debug
    camera is always rasterized) and take spp / denoise."""
    if q.renderer == "raytracer":
        return {"debug": False, "spp": q.spp, "denoise": q.denoise}
    return {"debug": True}


def render_res(q: RenderQuality, res: tuple[int, int]) -> tuple[int, int]:
    return (res[0] * q.supersample, res[1] * q.supersample)


class CameraPipeline:
    """Render + sensor model for a set of Genesis cameras (one CameraModel each).

    `depth` (opt-in): cameras whose depth image is read with the colour image (same
    draw, `coaria.rendering.depth_image`). The depth image of the last read of such a camera is
    kept in `depth_out[name]` (a new float32 array per read, +inf for no return; never passed
    through the sensor model); callers take it with `take_depth` right after the colour image.
    `far`: the cameras' far plane (m). `res`: the cameras' output resolution (W, H) (the
    backend's `camera_res`); when given, the sensor models' numba kernels are compiled / loaded
    from numba's cache and their per-size maps built here, at setup, not at the first frame
    (`CameraModel.warm_up`; a no-op for identity models and with the NumPy kernel)."""

    def __init__(self, q: RenderQuality, names, seed: int = 0, depth=(),
                 far: float = 600.0, res: tuple[int, int] | None = None) -> None:
        from coaria.rendering.depth_image import depth_refusal, validate_depth_cameras
        self.q = q
        self.models: dict[str, CameraModel] = make_camera_models(q, list(names), seed)
        self.post_ms = 0.0  # cumulative post-processing time
        self.depth = frozenset(validate_depth_cameras(depth, list(names)))
        if self.depth:
            reason = depth_refusal(q)
            if reason is not None:
                raise ValueError(f"depth cameras {sorted(self.depth)}: {reason}")
        self.far = float(far)
        self.depth_out: dict[str, np.ndarray] = {}
        if res is not None:
            w, h = render_res(q, res)
            for m in self.models.values():
                m.warm_up(h, w)

    def render(self, name: str, cam, force_render: bool = False) -> np.ndarray:
        m = self.models[name]
        want_d = name in self.depth
        need_d = m.needs_depth or want_d
        out = cam.render(rgb=True, depth=need_d, force_render=force_render)
        if want_d:
            self._keep_depth(name, out[1])
        return self._post(name, out[0], out[1] if m.needs_depth else None)

    def _keep_depth(self, name: str, raw) -> None:
        from coaria.rendering.depth_image import depth_from_render
        self.depth_out[name] = depth_from_render(raw, self.far)

    def take_depth(self, name: str) -> np.ndarray | None:
        """The depth image of the last read of `name` (None if none is waiting); handed over
        once (ownership passes to the caller)."""
        return self.depth_out.pop(name, None)

    def _post(self, name: str, rgb, depth) -> np.ndarray:
        import time
        m = self.models[name]
        rgb = np.asarray(rgb)
        if m.identity:
            return np.ascontiguousarray(rgb)
        t = time.perf_counter()
        img = m.process(rgb, None if depth is None else np.asarray(depth))
        self.post_ms += 1e3 * (time.perf_counter() - t)
        return np.ascontiguousarray(img)

    def deferrable(self, name: str) -> bool:
        """The colour read of this camera can be deferred (`deferred_readback`): rasterizer,
        no depth for the sensor model (an opt-in depth image is deferred with the colour)."""
        return self.q.renderer == "rasterizer" and not self.models[name].needs_depth

    def submit(self, name: str, cam, force_render: bool = False) -> np.ndarray | None:
        """Draw `name`; its image comes from `collect` (deferred read), or is returned now when
        the read cannot be deferred (`deferrable`)."""
        if not self.deferrable(name):
            return self.render(name, cam, force_render)
        from coaria.backends.deferred_readback import deferring
        with deferring():
            cam.render(rgb=True, depth=name in self.depth, force_render=force_render)
        return None

    def collect(self, name: str, cam) -> np.ndarray | None:
        """The image of the last `submit` of `name` whose read was deferred, or None (its
        depth image, if any, goes to `depth_out`)."""
        if self.q.renderer == "nyx":  # read at once, nothing is ever pending
            return None
        from coaria.backends.deferred_readback import collect_all
        out = collect_all(cam)
        if out is None:
            return None
        rgb, depth = out
        if name in self.depth and depth is not None:
            self._keep_depth(name, depth)
        return self._post(name, rgb, None)

    def params(self) -> dict:
        return {n: (m.p.as_dict() if m.p is not None else None) for n, m in self.models.items()}


RENDER_MODES = ("sync", "deferred")


class CameraFrames:
    """Hand-over of the camera images of a backend that keeps the latest image of each camera
    in `frames` with its acquisition time in `stamps` (ns) (genesis_site, genesis_fleet).

    mode "sync": `render` reads each image at once. "deferred" (`deferred_readback`): the
    images are drawn at once but read back at the start of the next camera tick (`begin`), so
    they arrive one render late with their acquisition stamp, as genesis_wl's
    render_mode "deferred"; the first render of a camera is read at once (`end`), so the first
    frame is there after the first render; `flush` reads what is still pending (end of a run),
    `discard` drops it (reset). Cameras whose read cannot be deferred (depth for the sensor
    model, ray tracer) are read at once in both modes."""

    def __init__(self, frames: dict, stamps: dict, mode: str = "sync",
                 depths: dict | None = None) -> None:
        if mode not in RENDER_MODES:
            raise ValueError(f"render_mode must be one of {RENDER_MODES}")
        self.frames, self.stamps, self.mode = frames, stamps, mode
        # depth images of the pipeline's depth cameras, set with frames / stamps
        self.depths = depths
        self._pending: list[tuple[str, object, int]] = []  # (name, cam, stamp ns)
        # wall time [s] of the deferred reads (`flush`: waiting for the GPU + glReadPixels +
        # post-processing), cumulative; measurement only (0 in sync mode: the read is in render)
        self.readback_s = 0.0

    def has_pending(self) -> bool:
        """Images drawn whose read is still to come (deferred)."""
        return bool(self._pending)

    def begin(self, pipe) -> int:
        """Start of a camera tick: read the images of the previous one (deferred)."""
        return self.flush(pipe)

    def render(self, pipe, name: str, cam, stamp_ns: int, force_render: bool = False) -> None:
        if self.mode == "deferred":
            img = pipe.submit(name, cam, force_render=force_render)
            if img is None:
                self._pending.append((name, cam, stamp_ns))
                return
        else:
            img = pipe.render(name, cam, force_render=force_render)
        self._put(pipe, name, img, stamp_ns)

    def _put(self, pipe, name: str, img, stamp_ns: int) -> None:
        self.frames[name] = img
        self.stamps[name] = stamp_ns
        if self.depths is not None and name in getattr(pipe, "depth", ()):
            d = pipe.take_depth(name)
            if d is None:
                self.depths.pop(name, None)  # never pair an old depth with a new image
            else:
                self.depths[name] = d

    def end(self, pipe) -> None:
        """End of a camera tick: a camera without any frame yet is read at once."""
        if any(n not in self.frames for n, _, _ in self._pending):
            self.flush(pipe)

    def flush(self, pipe) -> int:
        """Read the pending images (deferred) into frames / stamps; the number read."""
        if not self._pending:
            return 0
        import time
        t0 = time.perf_counter()
        n = 0
        for name, cam, st in self._pending:
            img = pipe.collect(name, cam)
            if img is not None:
                self._put(pipe, name, img, st)
                n += 1
        self._pending = []
        self.readback_s += time.perf_counter() - t0
        return n

    def prefetch_depth(self, pipe) -> int:
        """Read the depth half of the pending images of the pipeline's depth cameras now
        (`deferred_readback.prefetch_depth`; their colour is read at `flush`); the number
        prefetched. Its wall time counts in `readback_s`."""
        if not self._pending or not getattr(pipe, "depth", ()):
            return 0
        import time

        from coaria.backends.deferred_readback import prefetch_depth
        t0 = time.perf_counter()
        n = sum(prefetch_depth(cam) for name, cam, _ in self._pending if name in pipe.depth)
        self.readback_s += time.perf_counter() - t0
        return n

    def discard(self) -> int:
        """Drop the pending images (reset); the number dropped."""
        from coaria.backends.deferred_readback import discard
        n = sum(discard(cam) for _, cam, _ in self._pending)
        self._pending = []
        return n


__all__ = ["RENDER_MODES", "CameraFrames", "CameraPipeline", "camera_kwargs", "make_mirror", "quality_of", "raytracer_available",
           "render_res", "scene_kwargs", "scene_renderer", "vis_options"]
