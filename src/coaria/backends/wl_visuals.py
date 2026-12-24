"""Display of the wheel-loader scene: terrain tiles, payload, rocks, dump-truck load and cameras.

One implementation for both render modes:
- "sync": drawn into the physics scene and rendered inside the physics step (as before).
- "async": drawn into a visual-only scene in the render worker process
  (`coaria.backends.wl_render_worker`), from a state snapshot sent by the physics process.

Genesis objects are passed in (scene); scene_assets is imported lazily.
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np

from coaria.backends import marker_inplace
from coaria.robots.camera_mounts import EGO_CAMERA, ego_mount
from coaria.terrain.heightfield import BucketPose, polygon_area

# "cab" looks at the bucket (operator-view demo); "ego" is the body-fixed forward-facing camera
# (coaria.robots.camera_mounts; policy camera, does not track the tool)
CAMERA_PRESETS = ("side", "front", "chase", "closeup", "overview", "cab", EGO_CAMERA)
DEFAULT_FOV = 55.0  # vertical, deg (presets other than ego)


def camera_fov(cfg, name: str) -> float:
    """Vertical field of view of camera `name` (ego: from its mount)."""
    if name == EGO_CAMERA and name not in cfg.camera_fixed:
        return ego_mount(cfg.model, getattr(cfg, "ego_mount", None)).vfov_deg
    return DEFAULT_FOV


def camera_poses(cfg, base: np.ndarray, R: np.ndarray,
                 bucket_origin: np.ndarray) -> dict[str, tuple[np.ndarray, ...]]:
    """(position, look-at[, up]) of every configured camera from the rear-body pose (base,
    rotation R) and bucket origin. Only ego carries its own up (body-fixed, rolls with the
    machine); the others use the world up."""
    fwd = np.array([R[0, 0], R[1, 0], 0.0])
    fwd /= max(np.linalg.norm(fwd), 1e-6)
    left = np.array([-fwd[1], fwd[0], 0.0])
    bk = bucket_origin
    mid = 0.5 * (base + bk)
    poses = {
        "side": (np.array([7.0, -17.0, 5.0]), np.array([8.0, 0.0, 1.2])),
        "front": (np.array([21.0, -10.0, 7.5]), mid + np.array([0, 0, 0.5])),
        "chase": (base - 9.0 * fwd - 5.0 * left + np.array([0, 0, 4.5]), mid + np.array([0, 0, 0.8])),
        "closeup": (bk + 1.2 * fwd - 4.8 * left + np.array([0, 0, 1.6]), bk + 0.6 * fwd),
        "overview": (np.array([-30.0, -42.0, 30.0]), np.array([8.0, 0.0, 0.0])),
        "cab": (base + 0.6 * fwd + np.array([0, 0, 3.2]), bk + 1.5 * fwd),
    }
    if EGO_CAMERA in cfg.cameras and EGO_CAMERA not in cfg.camera_fixed:
        from coaria.rendering.ego_camera import ego_pose
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = base
        poses[EGO_CAMERA] = ego_pose(T, ego_mount(cfg.model, getattr(cfg, "ego_mount", None)))
    for name, (p, look) in cfg.camera_fixed.items():
        poses[name] = (np.asarray(p, float), np.asarray(look, float))
    return {name: poses[name] for name in cfg.cameras}


def payload_noise_amp(material) -> float:
    """Roughness (m, std) of the drawn payload surface: a third of the largest rock for rocky
    material, a few cm for soil / crushed stone (display only; payload_heap caps it at 5 % of
    the bucket width for small buckets)."""
    if material.display_stone_diameter is not None:
        return 0.35 * float(material.display_stone_diameter[1])
    return 0.03


def payload_heap(terrain, geom, pose: BucketPose, volume: float, half_w: float,
                 seed: int = 0, shrink: float = 0.96):
    """`HeapSurface` of ``volume`` in the bucket (bucket frame) or None: the fill polygon of
    the ledger drawn as a heap (coaria.rendering.payload_heap), not as an extruded prism.
    Shared by the wheel-loader, fleet and site displays."""
    from coaria.rendering.payload_heap import heap_surface
    if volume < 0.005:
        return None
    # drawn inside the plates (ledger unchanged): the inner outline, else the visible shell
    if geom.inner_profile_xz is not None:
        # the same fill fraction as the ledger: its outline (outer envelope) holds more than
        # the inside of the plates, and the full volume drawn in there stood as a tall pointed
        # heap (2026-12-09). Display only.
        a_led = abs(polygon_area(np.asarray(geom.profile_xz, float)))
        a_in = abs(polygon_area(np.asarray(geom.inner_profile_xz, float)))
        if a_led > 1e-9:
            volume *= min(a_in / a_led, 1.0)
        from coaria.robots.bucket_outline import opening_corners
        e, lip = opening_corners(geom.inner_profile_xz, geom.edge_xz, geom.lip_xz)
        geom = replace(geom, profile_xz=geom.inner_profile_xz, edge_xz=e, lip_xz=lip)
    elif geom.shell_profile_xz is not None:
        geom = replace(geom, profile_xz=geom.shell_profile_xz)
    poly = terrain.fill_polygon(geom, pose, volume)
    m = terrain.material
    # crown across the width (zero mean, the free top 2 x crown higher in the middle than at
    # the side plates): a tenth of the repose rise over the half width, at most 0.12 m. With
    # the old 0.04 m the confined repose plane read as one flat tilted face (2026-12-08).
    crown = min(0.12, 0.1 * np.tan(np.radians(m.repose_angle_deg)) * half_w)
    return heap_surface(poly, geom.profile_xz, (geom.edge_xz, geom.lip_xz), half_w,
                        pose.rotation[2, [0, 2]], m.repose_angle_deg,
                        noise_amp=min(payload_noise_amp(m), 0.05 * geom.width),
                        crown=crown, seed=seed, shrink=shrink)


# A drawn payload heap is kept (only moved with the bucket) while its volume is within this
# relative change (or PAYLOAD_REBUILD_ABS_M3) and the world up in the bucket frame within this
# angle of those it was built with: its shape depends on these two alone (`payload_heap`).
# Display only; the ledger is unaffected.
PAYLOAD_REBUILD_REL = 0.01
PAYLOAD_REBUILD_ABS_M3 = 0.002
PAYLOAD_REBUILD_DEG = 1.0


def payload_same(sig, volume: float, up) -> bool:
    """Whether a heap built for `sig` = (volume, world up in the bucket frame) still stands for
    `volume` and `up` (see PAYLOAD_REBUILD_*)."""
    v0, up0 = sig
    if abs(volume - v0) > max(PAYLOAD_REBUILD_REL * v0, PAYLOAD_REBUILD_ABS_M3):
        return False
    u0, u = np.asarray(up0, float), np.asarray(up, float)
    c = float(u0 @ u) / max(float(np.linalg.norm(u0) * np.linalg.norm(u)), 1e-12)
    return c >= np.cos(np.radians(PAYLOAD_REBUILD_DEG))


def payload_rock_select(surf, a: np.ndarray, s: np.ndarray, r: np.ndarray,
                        density: float = 30.0, max_n: int = 300):
    """Display rocks on the visible top of the payload heap: candidates at fractional surface
    coordinates (a in [0, 1] along the columns, s in [-1, 1] across), kept where the top is a
    free surface (not against a wall) with at least a rock radius of material under it, at
    most ``density`` per m^2 of free top (candidates in their fixed random order, so the
    rocks shown change little from frame to frame). Returns (index, centre positions in the
    bucket frame, sunk by 0.3 r into the surface)."""
    from coaria.rendering.payload_heap import surface_points
    if surf is None:
        return np.zeros(0, int), np.zeros((0, 3))
    p, free, thick = surface_points(surf, a, s)
    ok = (free > 0.5) & (thick > r)
    top = surf.top
    e1, e2 = top[1:, :-1] - top[:-1, :-1], top[:-1, 1:] - top[:-1, :-1]
    area = float((np.linalg.norm(np.cross(e1, e2), axis=-1)
                  * (0.5 * (surf.free[1:] + surf.free[:-1]))[:, None]).sum())
    n = min(max_n, int(density * area))
    idx = np.flatnonzero(ok)[:n]
    return idx, p[idx] - 0.3 * r[idx, None] * surf.up


class WLVisuals:
    """Debug-mesh display (no scene rebuild) and offscreen cameras of one Genesis scene."""

    def __init__(self, scene, cfg, spec, material, truck_T: np.ndarray) -> None:
        self.scene = scene
        self.cfg = cfg
        self.spec = spec
        self.material = material
        self.rocky = material.display_stone_diameter is not None
        self.truck_T = truck_T
        self.cams: dict[str, object] = {}
        from coaria.backends.render_setup import quality_of
        self.quality = quality_of(cfg)
        self.pipe = None  # CameraPipeline, with the cameras
        self.mirror = None  # RayTraceMirror (ray-traced preset), after build
        self._fnoise = None
        self._dbg: dict[str, object] = {}
        self._dbg_T: dict = {}  # key -> transform each debug mesh was drawn with (marker_inplace)
        self._tiles = None  # TerrainTiles, created at the first draw
        self.invalidate()

    def invalidate(self) -> None:
        """Redraw everything at the next draw (after a reset)."""
        self.drawn_revision = -1
        self._truck_drawn_rev = -1
        self._last_rock_draw = -1.0
        self._rocks_revision = -1  # terrain revision the surface rocks were placed on
        self._h0 = None  # terrain height at the first draw (disturbed-ground colour)

    def add_cameras(self) -> None:
        """Before scene.build()."""
        from coaria.backends.render_setup import CameraPipeline, camera_kwargs, render_res
        res = render_res(self.quality, self.cfg.camera_res)
        for name in self.cfg.cameras:
            self.cams[name] = self.scene.add_camera(res=res, pos=(0, -15, 5),
                                                    lookat=(6, 0, 1),
                                                    fov=camera_fov(self.cfg, name), far=600,
                                                    **camera_kwargs(self.quality))
        self.pipe = CameraPipeline(self.quality, self.cfg.cameras, self.cfg.seed,
                                   depth=getattr(self.cfg, "depth_cameras", ()), far=600.0,
                                   res=self.cfg.camera_res)

    def setup(self) -> None:
        """After scene.build(): static scenery and the random display data (seeded)."""
        from coaria.backends import scene_assets as A
        cfg = self.cfg
        rng = np.random.default_rng(cfg.seed + 3)
        from coaria.backends.render_setup import make_mirror
        from coaria.rendering.payload_heap import warm_up as warm_up_payload_heap
        warm_up_payload_heap()  # numba kernels of the payload heap: now, not at the first draw
        self.mirror = make_mirror(self.scene, self.quality)
        if cfg.scenery:
            piles = [((-14.0, 22.0), 8.0, 4.5, (0.55, 0.53, 0.50)),
                     ((28.0, 24.0), 7.0, 4.0, (0.66, 0.55, 0.42)),
                     ((-20.0, -22.0), 9.0, 5.0, (0.48, 0.47, 0.46))]
            plant = "cad" if getattr(cfg, "plant", "field") == "cad" else True
            for i, m in enumerate(A.field_scenery(getattr(cfg, "scenery_field", "pit"), (8.0, 0.0),
                                                  cfg.seed, piles, plant=plant)):
                self._replace(f"scenery_{i}", m)
        if cfg.truck is not None:
            self._replace("truck_body", A.truck_mesh(cfg.truck), self.truck_T)
        nx = round(cfg.terrain_size[0] / cfg.cell)
        ny = round(cfg.terrain_size[1] / cfg.cell)
        self._color_noise = rng.normal(0, 1, (nx, ny))
        if self.quality.terrain_detail:
            from coaria.rendering.shading import fractal_noise
            self._fnoise = fractal_noise((nx + 1, ny + 1), np.random.default_rng(cfg.seed + 11))
        if self.rocky:
            self.instancer = A.RockInstancer(seed=cfg.seed + 50)
            sp = 0.2
            gx = np.arange(cfg.terrain_origin[0] + sp / 2,
                           cfg.terrain_origin[0] + cfg.terrain_size[0], sp)
            gy = np.arange(cfg.terrain_origin[1] + sp / 2,
                           cfg.terrain_origin[1] + cfg.terrain_size[1], sp)
            X, Y = np.meshgrid(gx, gy, indexing="ij")
            n = X.size
            d0, d1 = self.material.display_stone_diameter
            self._surf = {
                "xy": np.column_stack([X.ravel() + rng.uniform(-sp / 3, sp / 3, n),
                                       Y.ravel() + rng.uniform(-sp / 3, sp / 3, n)]),
                "r": rng.uniform(d0 / 2, d1 / 2, n), "shape": rng.integers(0, 6, n),
                "yaw": rng.uniform(0, 2 * np.pi, n),
                "rgb": np.clip(np.asarray(self.material.color)[None]
                               * rng.uniform(0.7, 1.15, (n, 1)), 0, 1)}
            # candidate rocks on the payload top (fractional surface coordinates, see
            # payload_rock_select)
            m = 1500
            self._pay = {"a": rng.uniform(0.03, 0.97, m), "s": rng.uniform(-0.9, 0.9, m),
                         "r": rng.uniform(d0 / 2, d1 / 2, m),
                         "shape": rng.integers(0, 6, m), "yaw": rng.uniform(0, 2 * np.pi, m),
                         "rgb": np.clip(np.asarray(self.material.color)[None]
                                        * rng.uniform(0.7, 1.15, (m, 1)), 0, 1)}

    # ------------------------------------------------------------------ meshes
    def _replace(self, key: str, mesh, T=None) -> None:
        if self.mirror is not None:  # ray tracer: LuisaRender shapes instead of debug meshes
            self.mirror.set(key, mesh, T)
            return
        # the drawn mesh is rewritten in place when it can be (marker_inplace): no new
        # renderer node, so no rebuild of the renderer's primitive table
        marker_inplace.replace(self.scene, self._dbg, self._dbg_T, key, mesh, T)

    def draw(self, terrain, pose: BucketPose, truck_load, now: float, force: bool = False) -> None:
        """Update the display meshes from the terrain / payload / truck-load state."""
        t = terrain
        if force or t.revision != self.drawn_revision:
            for key, mesh in self._terrain_meshes(t):  # only changed tiles are re-uploaded
                self._replace(key, mesh)
            self.drawn_revision = t.revision
        if self.rocky and self._rocks_due(t.revision, now, force):
            self._replace("terrain_rocks", self._terrain_rocks(t))
            self._last_rock_draw = now
            self._rocks_revision = t.revision
        self._draw_payload(t, pose)
        vl = truck_load
        if vl is not None and vl.hf.revision != self._truck_drawn_rev:
            from coaria.backends.scene_assets import vessel_load_mesh
            h = vl.hf
            dh = h.height - h.base
            col = np.asarray(self.material.color)[None, None] * (
                0.82 + 0.25 * np.clip(dh / 1.2, 0, 1)[..., None]
                + 0.04 * self._color_noise[:h.nx, :h.ny, None])
            self._replace("truck_load", vessel_load_mesh(vl, col), self.truck_T)
            self._truck_drawn_rev = h.revision

    def _rocks_due(self, revision: int, now: float, force: bool = False) -> bool:
        """Re-place the surface rocks (display only) at most every 0.2 s, and always once the
        terrain has settled: a cut inside the 0.2 s window is drawn at the next draw after it
        rather than waiting for the next terrain change."""
        return force or (revision != self._rocks_revision and now - self._last_rock_draw >= 0.2)

    def _terrain_meshes(self, t):
        from coaria.backends.scene_assets import TerrainTiles, grid_mesh, terrain_tile_arrays
        if self._tiles is None:
            self._tiles = TerrainTiles(t.height.shape)
        from coaria.rendering.shading import terrain_tile_colors
        if self._h0 is None:
            self._h0 = t.height.copy()
        nx, ny = t.height.shape
        dirty = self._tiles.dirty(t.height)  # only the changed tiles are coloured
        cols = terrain_tile_colors(
            t.height, t.base, t.cell, self.material.color, [sl for _, sl in dirty],
            noise=self._color_noise[:nx, :ny], noise_amp=0.09 if self.rocky else 0.04,
            pile_height=self.cfg.pile_height, detail=self.quality.terrain_detail, h0=self._h0,
            fnoise=None if self._fnoise is None else self._fnoise[:nx, :ny])
        out = []
        for (key, sl), col in zip(dirty, cols, strict=True):
            # +2 cm visual offset avoids z-fighting with the floor (display only)
            X, Y, Z, m = terrain_tile_arrays(t, sl, z_offset=0.02, min_depth=0.005)
            out.append((key, grid_mesh(X, Y, Z, col, mask=m)))
        return out

    def _terrain_rocks(self, t):
        s = self._surf
        h = t.heights_at(s["xy"][:, 0], s["xy"][:, 1])
        sel = h - t.base_mean > 0.06
        if not sel.any():
            return None
        pos = np.column_stack([s["xy"][sel], h[sel] - 0.25 * s["r"][sel] + 0.02])
        return self.instancer.build(pos, s["r"][sel], s["shape"][sel], s["yaw"][sel],
                                    s["rgb"][sel])

    def _draw_payload(self, t, pose: BucketPose) -> None:
        from coaria.backends.scene_assets import heap_mesh
        b = self.spec.bucket
        T = np.eye(4)
        T[:3, :3] = pose.rotation
        T[:3, 3] = pose.origin
        surf = payload_heap(t, b, pose, t.payload_volume, b.width / 2 - 0.08,
                            seed=self.cfg.seed + 21) if t.payload_volume >= 0.01 else None
        if surf is None:
            self._replace("payload", None)
            self._replace("payload_rocks", None)
            return
        self._replace("payload", heap_mesh(surf, self.material.color,
                                           color_amp=0.09 if self.rocky else 0.05), T)
        if self.rocky:
            q = self._pay
            idx, pos = payload_rock_select(surf, q["a"], q["s"], q["r"])
            m = self.instancer.build(pos, q["r"][idx], q["shape"][idx], q["yaw"][idx],
                                     q["rgb"][idx]) if len(idx) else None
            # always replaced: a mesh left from an earlier frame would stay at its old pose
            self._replace("payload_rocks", m, T)

    # ------------------------------------------------------------------ cameras
    def render_submit(self, poses: dict, sync_scene: bool = False) -> dict[str, np.ndarray]:
        """Draw every camera with its colour read deferred (`deferred_readback`); the images
        come from `render_collect`. Cameras whose read cannot be deferred (depth for the
        sensor model, ray tracer) are returned now."""
        now = {}
        for k, (name, cam) in enumerate(self.cams.items()):
            pos, look, *up = poses[name]
            cam.set_pose(pos=pos, lookat=look, up=tuple(up[0]) if up else (0.0, 0.0, 1.0))
            img = self.pipe.submit(name, cam, force_render=sync_scene and k == 0)
            if img is not None:
                now[name] = img
        return now

    def render_collect(self) -> dict[str, np.ndarray]:
        """The deferred images of the last `render_submit` (empty if none is pending)."""
        out = {}
        for name, cam in self.cams.items():
            img = self.pipe.collect(name, cam)
            if img is not None:
                out[name] = img
        return out

    def render_discard(self) -> int:
        """Drop the deferred images not collected (reset); the number dropped."""
        from coaria.backends.deferred_readback import discard
        return sum(discard(cam) for cam in self.cams.values())

    def render(self, poses: dict, sync_scene: bool = False) -> dict[str, np.ndarray]:
        """RGB of every camera. sync_scene: force the renderer to re-read the entity poses
        (a visual-only scene is never stepped, so Genesis would keep the cached poses)."""
        out = {}
        for k, (name, cam) in enumerate(self.cams.items()):
            pos, look, *up = poses[name]
            # explicit up: without it Genesis reuses the previous camera y axis, so the roll
            # depended on the history of poses (and differed between sync and async scenes)
            cam.set_pose(pos=pos, lookat=look, up=tuple(up[0]) if up else (0.0, 0.0, 1.0))
            out[name] = self.pipe.render(name, cam, force_render=sync_scene and k == 0)
        return out
