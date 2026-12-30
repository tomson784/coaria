"""Display meshes of a Genesis scene, the same steps for every scene: draw or replace a mesh, move
a kept one, pose the drawn entities, the changed terrain tiles, the payload heap in a bucket and
the load of a truck bed or vessel.

What differs between the scenes (colours, thresholds, when to redraw) is an argument or stays in
the scene. Display only: nothing here changes the volume ledger or the contacts. The mesh
builders (`scene_assets`) are imported when used."""
from __future__ import annotations

from collections.abc import Iterator
from dataclasses import replace

import numpy as np

from coaria.backends import marker_inplace
from coaria.backends.parts.util import _R_to_quat
from coaria.rendering.shading import terrain_tile_colors
from coaria.terrain.heightfield import BucketPose, polygon_area


def draw_mesh(scene, mirror, drawn: dict, poses: dict, key: str, mesh, T=None) -> None:
    """Show `mesh` (trimesh) at `T` as `key` in place of the one shown before; None removes it.
    `drawn` / `poses`: markers and transforms by key (`marker_inplace.replace`). With a ray
    tracer (`mirror`, a RayTraceMirror) its shapes are set instead of debug meshes."""
    if mirror is not None:
        mirror.set(key, mesh, T)
        return
    # the drawn mesh is rewritten in place when it can be: no new renderer node, so no rebuild
    # of the renderer's primitive table
    marker_inplace.replace(scene, drawn, poses, key, mesh, T)


def place_mesh(scene, mirror, drawn: dict, poses: dict, sigs: dict, key: str, same, build,
               T: np.ndarray, replace) -> None:
    """Draw the debug mesh `key` at `T`, keeping the drawn mesh when `same(signature)` holds for
    the signature it was built with: then only its pose is updated
    (`scene.update_debug_objects`), without a new mesh upload and renderer node. `build()`
    returns (mesh, signature); the mesh None removes it. `sigs`: key -> (signature, T);
    `replace(key, mesh, T)` draws the new mesh and drops the entry of `key` in `sigs`."""
    held = sigs.get(key)
    if mirror is None and held is not None and key in drawn and same(held[0]):
        if not np.array_equal(held[1], T):
            scene.update_debug_objects([drawn[key]], [T])
            poses[key] = np.array(T, float, copy=True)
            sigs[key] = (held[0], np.array(T, copy=True))
        return
    mesh, sig = build()
    replace(key, mesh, T)
    if mesh is not None and mirror is None:
        sigs[key] = (sig, np.array(T, copy=True))


def pose_entities(poses) -> None:
    """Pose the drawn kinematic entities: (entity, dof values, local dof indices, T) each.
    One solver call each for the dofs, the base positions and the base orientations of all
    of them (instead of three calls per entity), per solver."""
    by_solver: dict = {}
    for ent, q, idx, T in poses:
        by_solver.setdefault(id(ent._solver), (ent._solver, []))[1].append((ent, q, idx, T))
    for solver, items in by_solver.values():
        dofs = np.concatenate([ent._dof_start + np.asarray(idx, int)
                               for ent, _, idx, _ in items])
        solver.set_dofs_position(np.concatenate([np.asarray(q, float)
                                                 for _, q, _, _ in items]), dofs)
        links = [ent.base_link_idx for ent, *_ in items]
        solver.set_base_links_pos(np.stack([T[:3, 3] for *_, T in items]), links,
                                  relative=True)
        solver.set_base_links_quat(np.stack([_R_to_quat(T[:3, :3]) for *_, T in items]),
                                   links, relative=True)


# ---------------------------------------------------------------- terrain
def _colour_base(t) -> np.ndarray:
    """The level that `rendering.shading` takes for the ground without material: `base`, and
    where the ground can be dug one that gives dug cells and the cells beside them (the upper edge
    of a wall) the colour of the soil and the others that of the floor."""
    if t.diggable is None:
        return t.base
    from coaria.backends.scene_assets import _spread
    h, level = t.height, t.ground_level
    dug = level - (np.minimum(h, t.firm) if t.ground_wall else h)
    dug = _spread(dug)
    return np.where(t.diggable, h - np.maximum(h - level, np.minimum(dug, 0.06)), t.base)


def terrain_tile_meshes(terrain, tiles, rgb, *, noise: np.ndarray, noise_amp: float,
                        pile_height: float, shade: tuple[float, float], detail: bool,
                        h0: np.ndarray, fnoise: np.ndarray | None,
                        floor: np.ndarray | None = None) -> Iterator[tuple]:
    """(key, mesh) of every tile of `tiles` (TerrainTiles) that changed since the last call;
    only these are coloured. mesh None: no material in the tile. `pile_height`: height above
    the ground at which the height shade is full; the other colour arguments as in
    `rendering.shading.terrain_colors`. The meshes lie 2 cm above the terrain, so that they do
    not flicker with the floor. `floor`: colours of the floor at the cells, for ground that can
    be dug and is not dug yet (None: one colour)."""
    from coaria.backends.scene_assets import grid_mesh, terrain_tile_arrays
    t = terrain
    dirty = tiles.dirty(t.height, beside=t.diggable is not None)
    own = {} if floor is None else {"floor_rgb": floor}
    cols = terrain_tile_colors(t.height, _colour_base(t), t.cell, rgb, [sl for _, sl in dirty],
                               noise=noise, noise_amp=noise_amp, pile_height=pile_height,
                               shade=shade, detail=detail, h0=h0, fnoise=fnoise, **own)
    for (key, sl), col in zip(dirty, cols, strict=True):
        X, Y, Z, m = terrain_tile_arrays(t, sl, z_offset=0.02, min_depth=0.005)
        yield key, grid_mesh(X, Y, Z, col, mask=m)


# ---------------------------------------------------------------- payload in a bucket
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
    the ledger drawn as a heap (coaria.rendering.payload_heap), not as an extruded prism."""
    from coaria.rendering.payload_heap import heap_surface
    if volume < 0.005:
        return None
    # drawn inside the plates (ledger unchanged): the inner outline, else the visible shell
    if geom.inner_profile_xz is not None:
        # the same fill fraction as the ledger: its outline (outer envelope) holds more than
        # the inside of the plates, and the full volume in there would stand as a tall pointed
        # heap. Display only.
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
    # the side plates): a tenth of the repose rise over the half width, at most 0.12 m. With a
    # much smaller one the confined repose plane reads as one flat tilted face.
    crown = min(0.12, 0.1 * np.tan(np.radians(m.repose_angle_deg)) * half_w)
    return heap_surface(poly, geom.profile_xz, (geom.edge_xz, geom.lip_xz), half_w,
                        pose.rotation[2, [0, 2]], m.repose_angle_deg,
                        noise_amp=min(payload_noise_amp(m), 0.05 * geom.width),
                        crown=crown, seed=seed, shrink=shrink)


def payload_mesh(terrain, geom, pose: BucketPose, volume: float, rgb, *, side_gap: float,
                 shrink: float):
    """Mesh (bucket frame) of `volume` as a heap of colour `rgb` in the bucket (`payload_heap`),
    or None. `side_gap`: free width [m] at each side plate."""
    from coaria.backends.scene_assets import heap_mesh
    return heap_mesh(payload_heap(terrain, geom, pose, volume, geom.width / 2 - side_gap,
                                  shrink=shrink), rgb)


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


# ---------------------------------------------------------------- load of a truck bed / vessel
def bed_load_mesh(vessel, rgb, *, shade: tuple[float, float], full_depth: float,
                  speckle: np.ndarray | None = None):
    """Mesh (vessel frame) of the load of a VesselLoad, or None while it is thinner than drawn
    (`scene_assets.vessel_load_mesh`). Colour: `rgb` times shade[0], up to shade[0] + shade[1]
    where the load is `full_depth` deep; `speckle` (nx, ny) is added to that factor."""
    from coaria.backends.scene_assets import vessel_load_mesh
    h = vessel.hf
    factor = shade[0] + shade[1] * np.clip((h.height - h.base) / full_depth, 0, 1)[..., None]
    if speckle is not None:
        factor = factor + speckle[..., None]
    return vessel_load_mesh(vessel, np.asarray(rgb)[None, None] * factor)
