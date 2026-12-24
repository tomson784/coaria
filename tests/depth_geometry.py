"""Test helper: the depth (metres along the optical axis) a pinhole camera would see
of the T0 height field alone, by ray casting (`coaria.terrain.raycast`). Pure NumPy. The test
reads the camera's world pose and the terrain from the simulator (test-side check only; never
a policy input)."""
from __future__ import annotations

import numpy as np

from coaria.terrain.raycast import raycast_heightfield


def optical_R(pos, look, up) -> np.ndarray:
    """Columns: x right, y down, z forward (REP-103 optical frame) of a camera at `pos`
    looking at `look` with `up` (as Genesis' set_pose)."""
    z = np.asarray(look, float) - np.asarray(pos, float)
    z /= np.linalg.norm(z)
    x = np.cross(z, np.asarray(up, float))
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.stack([x, y, z], axis=1)


def terrain_depth(pos, look, up, K, res, terrain, rmax: float = 150.0) -> np.ndarray:
    """(h, w) z-depth of the terrain surface per pixel centre; inf where the ray leaves the grid
    or exceeds `rmax`."""
    w, h = int(res[0]), int(res[1])
    K = np.asarray(K, float)
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    d_opt = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1)
    d_opt = d_opt.reshape(-1, 3)
    n = np.linalg.norm(d_opt, axis=1)
    dirs = (optical_R(pos, look, up) @ (d_opt / n[:, None]).T).T
    r = raycast_heightfield(np.asarray(terrain.height, float), terrain.x0, terrain.y0,
                            terrain.cell, np.asarray(pos, float), dirs, 0.0, rmax,
                            fine_step=0.5 * terrain.cell)
    return (r / n).reshape(h, w)


def compare(depth: np.ndarray, expected: np.ndarray, abs_tol: float = 0.15,
            rel_tol: float = 0.03) -> dict:
    """Fractions over the pixels whose ray hits the terrain (finite `expected`): `match`
    (within abs_tol + rel_tol * expected), `behind` (farther than that: something would be
    seen through the terrain), `nearer` (an occluder in front: machine, rocks, truck)."""
    ok = np.isfinite(expected)
    e, d = expected[ok], depth[ok]
    tol = abs_tol + rel_tol * e
    n = max(int(ok.sum()), 1)
    return {"terrain_px": int(ok.sum()), "match": float(np.sum(np.abs(d - e) <= tol) / n),
            "behind": float(np.sum(d > e + tol) / n), "nearer": float(np.sum(d < e - tol) / n),
            "nan": int(np.isnan(depth).sum())}
