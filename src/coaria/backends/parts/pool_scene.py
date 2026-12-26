"""Rigid grain pool and tool proxies in a Genesis scene, the same steps for every scene: add
them, compile the contact kernels, attach the pool to a terrain, drive and check the proxies.

What differs between the scenes is an argument: the sinks, where the warm-up grains fall, what a
tool pose jump carries along. Genesis is imported only by the pool and proxy constructors."""
from __future__ import annotations

from collections.abc import Callable, Iterable
from functools import partial
from pathlib import Path

import numpy as np

from coaria.backends.genesis_tool_proxy import PROXY_MASK, ToolProxy
from coaria.backends.parts.grain_pool import GrainPool
from coaria.robots.registry import DOZER
from coaria.terrain.heightfield import BucketGeometry, HeightfieldTerrain
from coaria.terrain.tool_plates import ToolPlates

WARMUP_GRAINS = 8  # grains dropped on the ground during the warm-up (at most)
WARMUP_STEPS = 40
PROXY_ERR_LOGGED = 0.05  # m, tracking errors above this are listed in the log ...
PROXY_JUMPS_MAX = 20  # ... the first ones only


def proxy_plates(kind: str, geom: BucketGeometry) -> ToolPlates:
    """Plates of the proxy of a bucket, or of the blade of a dozer (tool link frame)."""
    from coaria.terrain import tool_plates as TP
    if kind != DOZER:
        return TP.bucket_plates(geom)
    if geom.blade_face_xz:  # moldboard plates on the drawn face, end plates within it
        return TP.blade_face_plates(geom.blade_face_xz, geom.width, 0.05)
    # no mesh face (trimesh missing): 2 chords bowed back by 6 cm, 30 cm end plates
    return TP.blade_plates(geom.edge_xz, geom.lip_xz, geom.width, 0.05, n_chord=2, sagitta=0.06,
                           end_depth=0.3)


def add_tool_proxy(scene, plates: ToolPlates, name: str, out_dir: Path) -> ToolProxy:
    """Invisible proxy `name` of a tool's plates (tool frame), for a scene with rigid contacts:
    a MeshSet body, which only the grains and the particles touch."""
    return ToolProxy(scene, plates, name, out_dir, visible=False, body="meshset")


def add_proxy_grain_pool(host, n: int, generic_opening: bool) -> GrainPool:
    """Pool of `n` grains that hit the tool proxies: Genesis default contact mask plus the proxy
    bit (MeshSet proxies: contype PROXY_MASK, conaffinity 0), so the ground and the other bodies
    too. `generic_opening`: GrainPool.generic_opening (buckets that open along any axis)."""
    pool = GrainPool(host, n, conaffinity=0xFFFF | PROXY_MASK)
    pool.generic_opening = generic_opening
    return pool


def place_warmup_grains(pool: GrainPool, x: float, y: float) -> None:
    """Put a few grains above the ground at (x, y), to fall on it during the warm-up steps."""
    k = min(WARMUP_GRAINS, pool.n)
    idx = np.arange(k)
    pos = np.column_stack([np.full(k, x) + 0.05 * idx, np.full(k, y), 0.3 + 0.25 * idx])
    pool._set(idx, pos, np.zeros((k, 3)))


def clear_drives(proxy: ToolProxy) -> None:
    """Forget the drives so far: those of a warm-up are not part of the run statistics."""
    proxy.stats.update(drives=0, drive_ms=0.0)
    proxy._cmd_next = None


def warm_up_pool(scene, proxies: Iterable[ToolProxy], pool: GrainPool, x: float,
                 y: float) -> None:
    """After scene.build(): finish the proxies and the pool, compile the grain contact kernels
    now (a first contact otherwise stalls a step) with grains falling at (x, y), reset the
    scene. The pool still has to be attached (`attach_pool`)."""
    proxies = list(proxies)
    for px in proxies:
        px.post_build()
    pool.post_build()
    place_warmup_grains(pool, x, y)
    for _ in range(WARMUP_STEPS):
        scene.step()
    scene.reset()
    for px in proxies:
        clear_drives(px)


def attach_pool(pool: GrainPool, terrain: HeightfieldTerrain, *, cut_sink: Callable | None,
                spill_sink: Callable | None, vessel_sink: Callable | None,
                payload_sink: Callable | None) -> None:
    """Reset the pool and set the hooks between it and `terrain`: `cut_sink` / `spill_sink` of
    the terrain, `vessel_sink` (grains over a truck bed) / `payload_sink` (grains settled in a
    bucket; None: the terrain's payload) of the pool."""
    pool.reset()
    terrain.cut_sink = cut_sink
    terrain.spill_sink = spill_sink
    pool.vessel_sink = vessel_sink
    pool.payload_sink = payload_sink


def drive_proxy(proxy: ToolProxy, T_a: np.ndarray, T_b: np.ndarray, dt: float, *,
                jump_speed: float, carry: Callable | None) -> None:
    """Drive a proxy from tool pose T_a to T_b over the coming step. A pose jump (faster than
    `jump_speed`) puts it at T_b without velocity instead, and `carry(T_a, T_b)` moves what the
    tool holds along. carry None: every motion is driven, jumps too."""
    if carry is not None and np.linalg.norm(T_b[:3, 3] - T_a[:3, 3]) > jump_speed * dt:
        carry(T_a, T_b)
        T_a = T_b
    proxy.drive(T_a, T_b, dt)


def drive_proxies(proxies: dict[str, ToolProxy], T_prev: dict, T_now: dict, dt: float, *,
                  jump_speed: float, carry: Callable | None) -> None:
    """`drive_proxy` for every proxy, tool poses by proxy name; `carry(name, T_a, T_b)`."""
    for name, px in proxies.items():
        drive_proxy(px, T_prev[name], T_now[name], dt, jump_speed=jump_speed,
                    carry=None if carry is None else partial(carry, name))


def check_proxies(proxies: dict[str, ToolProxy], log: dict, t: float) -> None:
    """Tracking error of every proxy after a step, at time `t`: the largest in
    log["proxy_err_max_m"], the first large ones in log["proxy_jumps"]."""
    for name, px in proxies.items():
        e_p, e_a = px.check()
        log["proxy_err_max_m"] = max(log["proxy_err_max_m"], e_p)
        if e_p > PROXY_ERR_LOGGED and len(log["proxy_jumps"]) < PROXY_JUMPS_MAX:
            log["proxy_jumps"].append((round(t, 2), name, round(e_p, 4), round(e_a, 2)))
