"""Grains that a dozer blade and a tipped truck bed give to a rigid grain pool
(`grain_pool.GrainPool`), the same rules for every scene. A bucket uses `GrainPool.cut_sink` and
`GrainPool.spill_sink`. Every grain is taken from the volume of its source. No Genesis import."""
from __future__ import annotations

import numpy as np

from coaria.terrain.heightfield import BucketGeometry, BucketPose


def _grains_due(pool, cap: int) -> int:
    """Grains due this tick at the spawn rate of the host (the pool keeps the remainder), at most
    `cap`."""
    c = pool.be.cfg
    pool._rate_acc += c.grain_spawn_rate / c.physics_hz
    n = int(pool._rate_acc)
    pool._rate_acc -= n
    return min(n, cap)


def blade_grains(pool, dv: float, geom: BucketGeometry, pose: BucketPose) -> float:
    """Part of what a blade cuts (<= grain_cut_fraction of `dv`) as grains in front of the
    moldboard: on its upper part (30-90 % of edge -> top), 0.1 m + radius ahead of the face
    (blade +x), lifted above the T0 surface there, with the blade's velocity plus 0.6 m/s forward.
    Returns the volume taken; the terrain pushes the rest ahead (no double counting)."""
    n = _grains_due(pool, 2)
    if n <= 0:
        return 0.0
    rng = np.random.default_rng(pool.be._tick + 13)
    e, lip = np.asarray(geom.edge_xz, float), np.asarray(geom.lip_xz, float)
    R, o = pose.rotation, pose.origin
    t = pool.be.terrain
    fwd = R @ np.array([1.0, 0.0, 0.0])
    fwd_h = np.array([fwd[0], fwd[1], 0.0]) / max(float(np.hypot(fwd[0], fwd[1])), 1e-9)

    def positions(idx):
        m = len(idx)
        r = pool.radius[idx]
        a = rng.uniform(0.3, 0.9, m)
        pxz = e + a[:, None] * (lip - e)
        pb = np.column_stack([pxz[:, 0] + 0.1 + r,
                              rng.uniform(-1, 1, m) * (geom.width / 2 - 0.3), pxz[:, 1]])
        pw = pb @ R.T + o
        h = t.heights_at(pw[:, 0], pw[:, 1])
        pw[:, 2] = np.maximum(pw[:, 2], h + r + 0.02)
        return pw, pose.velocity[None] + 0.6 * fwd_h[None]
    return pool._spawn(dv * pool.be.cfg.grain_cut_fraction, n, positions)


def pour_grains(pool, out: float, Rv: np.ndarray, lip: np.ndarray, v_lip: np.ndarray,
                y: tuple[float, float]) -> float:
    """Part of the pour of a tipped bed (<= grain_cut_fraction of `out`) as grains behind the
    rear edge: 0.15 m + radius behind it, across the bed width `y`, above the T0 surface, with
    the velocity `v_lip` of the edge plus 0.8 m/s backwards (bed -x, horizontal). `Rv`: rotation
    of the bed, `lip`: the edge in the world. Returns the volume taken."""
    n = _grains_due(pool, 4)
    if n <= 0 or out <= 0:
        return 0.0
    rng = np.random.default_rng(pool.be._tick + 17)
    y0, y1 = y
    back = Rv @ np.array([-1.0, 0.0, 0.0])
    back_h = np.array([back[0], back[1], 0.0]) / max(float(np.hypot(back[0], back[1])), 1e-9)
    side = Rv @ np.array([0.0, 1.0, 0.0])
    t = pool.be.terrain

    def positions(idx):
        m = len(idx)
        r = pool.radius[idx]
        across = rng.uniform(y0 + 0.25, y1 - 0.25, m)
        pw = lip[None] + (0.15 + r)[:, None] * back_h[None] + across[:, None] * side[None]
        h = t.heights_at(pw[:, 0], pw[:, 1])
        pw[:, 2] = np.maximum(pw[:, 2], h + r + 0.02)
        return pw, v_lip[None] + 0.8 * back_h[None]
    return pool._spawn(out * pool.be.cfg.grain_cut_fraction, n, positions)


__all__ = ["blade_grains", "pour_grains"]
