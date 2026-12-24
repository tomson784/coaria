"""LiDAR sensor model on the T0 height field (pure NumPy).

`scan` casts the beams of a `LidarPattern` from a sensor pose against the terrain surface
(coaria.terrain.raycast) and returns an unordered point cloud x y z intensity (float32) in the
**sensor frame** (REP-103: x forward, y left, z up). Beams that do not hit, or hit closer than
`rmin`, give no point.

- Pattern: channels (an elevation table) x `n_azimuth` beams over 360 degrees. Azimuth 0 is +x,
  counter-clockwise (toward +y) seen from above. Beam k of channel c is row
  c * n_azimuth + k of `directions()`. Preset names are generic (no product names).
- Intensity: clip(cos(incidence), 0, 1) * min(1, (10 m / r)^2) in [0, 1], from the bilinear
  surface normal and the range only (no material label, no terrain revision: no ground truth).
- Noise: none by default (deterministic); `noise_std` > 0 with an `rng` adds normal range noise
  along the beam.
- Point fields (provisional): `fields="xyzi"` (default) returns (M, 4);
  `fields="xyzirt"` returns (M, 6) float32 x y z intensity ring time: ring = the channel index
  c of the beam (row c of the elevation table, exact as float32), time = k / n_azimuth *
  `scan_period_s` (s from the scan start, k = the beam's azimuth index: the pattern is taken
  to sweep counter-clockwise from +x over one period). The whole scan still uses ONE sensor
  pose: motion during the sweep (skew) is not modelled, the time field is nominal.

Only the terrain inside the grid is seen, plus (with `ground_z`) the flat ground plane outside
it, plus (opt-in, `objects`) boxes / spheres / frame height fields of
`coaria.rendering.lidar_objects` (the machine's links, a truck and its bed load, rigid grains).
Without `objects`: not the machine itself, other machines, truck beds and loads, rigid rocks,
overhangs, or any other scenery outside the grid (known limits).

Hit labels (debug, opt-in): `scan_heightfield(...,
return_labels=True)` also returns an int32 label per point: `LABEL_TERRAIN` (-1, the height
field inside the grid), `LABEL_GROUND_PLANE` (-2, the flat plane outside it) or the index of
the object hit (>= 0, name `objects.object_names()[label]`). This is ground truth for
visualisation and tests only (never a policy input); the cloud itself is bit for bit the same
with or without it.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
from typing import Any

import numpy as np

from coaria.rendering.lidar_objects import LidarObjects
from coaria.rendering.lidar_objects import intersect as intersect_objects
from coaria.robots.kinematics import rpy_matrix
from coaria.robots.lidar_mounts import LidarMount
from coaria.terrain.raycast import (
    coarse_radius_cells,
    dilate_max,
    heightfield_normals,
    raycast_heightfield,
)

INTENSITY_REF_RANGE = 10.0  # m: intensity falls off as (ref / r)^2 beyond this range
DEFAULT_COARSE_STEP = 1.0  # m: coarse step of the ray march (and of the hmax grid)
LIDAR_FIELDS = ("xyzi", "xyzirt")  # point layouts of a scan
LABEL_TERRAIN = -1  # hit label: the terrain height field (inside the grid)
LABEL_GROUND_PLANE = -2  # hit label: the flat ground plane outside the grid


@dataclass(frozen=True)
class LidarPattern:
    name: str
    elevations_deg: tuple[float, ...]  # channel elevations, deg (positive = up)
    n_azimuth: int  # beams per channel over 360 deg
    rmin: float = 0.5  # m
    rmax: float = 100.0  # m

    def __post_init__(self) -> None:
        if not self.elevations_deg:
            raise ValueError("LidarPattern: empty elevation table")
        if any(not -90.0 <= float(e) <= 90.0 for e in self.elevations_deg):
            raise ValueError("LidarPattern: elevations must be in [-90, 90] deg")
        if int(self.n_azimuth) < 1:
            raise ValueError("LidarPattern: n_azimuth must be >= 1")
        if not 0.0 <= float(self.rmin) < float(self.rmax):
            raise ValueError("LidarPattern: need 0 <= rmin < rmax")

    @property
    def channels(self) -> int:
        return len(self.elevations_deg)

    @property
    def n_beams(self) -> int:
        return self.channels * int(self.n_azimuth)

    @cached_property
    def _dirs(self) -> np.ndarray:
        el = np.radians(np.asarray(self.elevations_deg, dtype=float))[:, None]
        az = (2.0 * np.pi / int(self.n_azimuth)) * np.arange(int(self.n_azimuth))[None]
        shape = (el.shape[0], az.shape[1])
        d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az),
                      np.broadcast_to(np.sin(el), shape)], axis=-1).reshape(-1, 3)
        d.flags.writeable = False
        return d

    def directions(self) -> np.ndarray:
        """(channels * n_azimuth, 3) unit beam directions in the sensor frame (read-only)."""
        return self._dirs


def _even(lo: float, hi: float, n: int) -> tuple[float, ...]:
    return tuple(float(v) for v in np.round(np.linspace(lo, hi, n), 6))


PRESETS: dict[str, LidarPattern] = {
    # 16 channels -15..+15 deg in 2 deg steps (the default)
    "generic16": LidarPattern("generic16", _even(-15.0, 15.0, 16), 1024, 0.5, 100.0),
    # 32 channels evenly over -22.5..+22.5 deg
    "generic32": LidarPattern("generic32", _even(-22.5, 22.5, 32), 1024, 0.5, 100.0),
}
DEFAULT_PATTERN = "generic16"
# scan rate cap of the rotating 3D LiDAR presets (owner requirement 2026-12-16: "the 3D LiDAR
# scans at 10 Hz at most"). Checked by every backend that takes a preset
# name (Genesis / site via validate_lidar_config, the Mock, the bridge config); a custom
# `LidarPattern` is not capped.
MAX_LIDAR_HZ_3D = 10


def lidar_pattern(name: str | LidarPattern = DEFAULT_PATTERN) -> LidarPattern:
    """Preset by name (a LidarPattern is returned unchanged)."""
    if isinstance(name, LidarPattern):
        return name
    try:
        return PRESETS[name]
    except KeyError:
        raise ValueError(f"unknown LiDAR pattern {name!r} (presets: {sorted(PRESETS)})") from None


def mount_T(mount: LidarMount) -> np.ndarray:
    """4x4 LiDAR frame in its parent frame. rpy_deg uses the URDF convention of
    `rpy_matrix` (as the camera mounts): R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*np.radians(np.asarray(mount.rpy_deg, dtype=float)))
    T[:3, 3] = np.asarray(mount.xyz, dtype=float)
    return T


def make_sensor_T(world_T_parent: np.ndarray, mount: LidarMount) -> np.ndarray:
    """4x4 world pose of the LiDAR frame from the world pose of its parent frame."""
    return np.asarray(world_T_parent, dtype=float).reshape(4, 4) @ mount_T(mount)


def scan_heightfield(height: np.ndarray, x0: float, y0: float, cell: float,
                     sensor_T: np.ndarray, pattern: LidarPattern | str, *,
                     rng: np.random.Generator | None = None, noise_std: float = 0.0,
                     hmax_grid: np.ndarray | None = None,
                     coarse_step: float = DEFAULT_COARSE_STEP,
                     ground_z: float | None = None, fields: str = "xyzi",
                     scan_period_s: float | None = None,
                     objects: LidarObjects | None = None,
                     return_labels: bool = False):
    """`scan` on explicit arrays: `height` (nx, ny) with cell [i, j] centred at
    (x0 + (i + .5) cell, y0 + (j + .5) cell). Returns float32 (M, 4) x y z intensity in the
    sensor frame. `hmax_grid`: see `raycast_heightfield` (e.g. from `HmaxCache`).
    `ground_z`: if given, a ray that leaves the grid without a hit returns from the flat ground
    z = `ground_z` outside the grid (the drawn ground plane around the site); None: no return
    outside the grid. `fields` / `scan_period_s`: see the module doc ("xyzirt" needs the scan
    period, 1 / lidar_hz). `objects`: meshes / spheres / frame height fields / boxes seen besides the
    terrain (`coaria.rendering.lidar_objects`); None (default): the
    terrain only, bit for bit the scan without objects. `return_labels` (debug, opt-in):
    returns (cloud, labels int32 (M,)) with the hit label of each point (module doc)."""
    pat = lidar_pattern(pattern)
    period = _check_fields(fields, scan_period_s)
    if noise_std < 0:
        raise ValueError("noise_std must be >= 0")
    if noise_std > 0 and rng is None:
        raise ValueError("noise_std > 0 needs an rng (the default scan is deterministic)")
    T = np.asarray(sensor_T, dtype=float).reshape(4, 4)
    d_s = pat.directions()
    d_w = d_s @ T[:3, :3].T
    o = T[:3, 3]
    h = np.asarray(height, dtype=float)
    # March from 0 and apply rmin last, so that a beam blocked inside rmin stays blocked (no
    # return) instead of looking like a beam that left the grid.
    r = raycast_heightfield(h, x0, y0, cell, o, d_w, 0.0, pat.rmax,
                            coarse_step=coarse_step, hmax_grid=hmax_grid)
    on_plane = np.zeros(len(r), dtype=bool)
    if ground_z is not None:
        down = d_w[:, 2] < -1e-9
        t = np.full(len(r), np.inf)
        t[down] = (float(ground_z) - o[2]) / d_w[down, 2]
        ok = down & (t >= 0.0) & (t <= pat.rmax)
        tt = np.where(ok, t, 0.0)
        px = o[0] + tt * d_w[:, 0]
        py = o[1] + tt * d_w[:, 1]
        nx, ny = h.shape
        inside = ((px >= x0) & (px <= x0 + nx * cell) & (py >= y0) & (py <= y0 + ny * cell))
        # Outside the grid the plane answers when the ray reaches it before any terrain hit
        # (also for a sensor outside the grid, whose ray may meet the plane before the grid's
        # side); inside the grid the height field answers.
        ok &= ~inside & (t < r)
        r = np.where(ok, t, r)
        on_plane = ok
    obj_n = None
    obj_k = None
    if objects is not None and len(objects):
        # before rmin: an object closer than rmin blocks the beam (no return), as the terrain
        if return_labels:
            t_o, n_o, obj_k = intersect_objects(objects, o, d_w, pat.rmax, return_index=True)
        else:
            t_o, n_o = intersect_objects(objects, o, d_w, pat.rmax)
        on_obj = t_o < r
        r = np.where(on_obj, t_o, r)
        on_plane &= ~on_obj
        obj_n = (on_obj, n_o)
    r[r < pat.rmin] = np.inf
    hit = np.flatnonzero(np.isfinite(r))
    r = r[hit]
    dw = d_w[hit]
    p = o + r[:, None] * dw
    n = heightfield_normals(h, x0, y0, cell, p[:, 0], p[:, 1])
    n[on_plane[hit]] = (0.0, 0.0, 1.0)
    if obj_n is not None:
        sel = obj_n[0][hit]
        n[sel] = obj_n[1][hit][sel]
    cos_inc = np.clip(-np.einsum("ij,ij->i", dw, n), 0.0, 1.0)
    if noise_std > 0:
        r = r + rng.normal(0.0, noise_std, size=r.shape)
    keep = (r >= pat.rmin) & (r <= pat.rmax)
    r, cos_inc, ds = r[keep], cos_inc[keep], d_s[hit][keep]
    inten = cos_inc * np.minimum(1.0, (INTENSITY_REF_RANGE / np.maximum(r, 1e-9)) ** 2)
    out = np.empty((len(r), 4 if period is None else 6), dtype=np.float32)
    out[:, :3] = r[:, None] * ds
    out[:, 3] = inten
    if period is not None:
        out[:, 4:] = ring_time(pat, hit[keep], period)
    if return_labels:
        lab = np.full(len(d_w), LABEL_TERRAIN, dtype=np.int32)
        lab[on_plane] = LABEL_GROUND_PLANE
        if obj_n is not None:
            lab[obj_n[0]] = obj_k[obj_n[0]]
        return out, lab[hit][keep]
    return out


def _check_fields(fields: str, scan_period_s: float | None) -> float | None:
    """None for "xyzi", the scan period (s) for "xyzirt" (ValueError otherwise)."""
    if fields == "xyzi":
        return None
    if fields != "xyzirt":
        raise ValueError(f"unknown LiDAR fields {fields!r} (choose from {LIDAR_FIELDS})")
    if scan_period_s is None or not float(scan_period_s) > 0:
        raise ValueError("fields 'xyzirt' needs scan_period_s > 0 (1 / lidar_hz)")
    return float(scan_period_s)


def ring_time(pattern: LidarPattern | str, beam: np.ndarray, scan_period_s: float
              ) -> np.ndarray:
    """(N, 2) float64 ring (channel index) and time (s from the scan start) of beam rows
    `beam` of `pattern.directions()`: ring = beam // n_azimuth, time = (beam % n_azimuth) /
    n_azimuth * scan_period_s (nominal: one sensor pose per scan, no motion skew)."""
    pat = lidar_pattern(pattern)
    n_az = int(pat.n_azimuth)
    b = np.asarray(beam, dtype=np.int64).reshape(-1)
    out = np.empty((len(b), 2))
    out[:, 0] = b // n_az
    out[:, 1] = (b % n_az) * (float(scan_period_s) / n_az)
    return out


def scan(height_view: Any, sensor_T: np.ndarray, pattern: LidarPattern | str, *,
         rng: np.random.Generator | None = None, noise_std: float = 0.0,
         hmax_grid: np.ndarray | None = None,
         coarse_step: float = DEFAULT_COARSE_STEP,
         ground_z: float | None = None, fields: str = "xyzi",
         scan_period_s: float | None = None,
         objects: LidarObjects | None = None) -> np.ndarray:
    """Point cloud float32 (M, 4) x y z intensity in the sensor frame (fields "xyzirt": (M, 6)
    with ring and time), from the sensor's world pose `sensor_T` (4x4). `height_view` is any
    object with `height`, `x0`, `y0`, `cell` (HeightfieldTerrain, OverlayTerrainView).
    `ground_z`, `fields`, `scan_period_s`, `objects`: see `scan_heightfield`."""
    return scan_heightfield(height_view.height, height_view.x0, height_view.y0,
                            height_view.cell, sensor_T, pattern, rng=rng, noise_std=noise_std,
                            hmax_grid=hmax_grid, coarse_step=coarse_step, ground_z=ground_z,
                            fields=fields, scan_period_s=scan_period_s, objects=objects)


class HmaxCache:
    """Single-entry cache of the `dilate_max` grid that `raycast_heightfield` needs, rebuilt
    when the key, the grid shape, the cell or the coarse step change. Not thread-safe (use it
    from one thread; the returned array is read-only and may be handed to another)."""

    def __init__(self) -> None:
        self._key: tuple | None = None
        self._ref: Any = None
        self._grid: np.ndarray | None = None
        self.builds = 0

    def get(self, key: Any, height: np.ndarray, cell: float,
            coarse_step: float = DEFAULT_COARSE_STEP) -> np.ndarray:
        """Grid for `height`; `key` must change whenever the heights do (e.g. a revision)."""
        h = np.asarray(height)
        full = (key, h.shape, float(cell), float(coarse_step))
        if self._grid is None or full != self._key:
            g = dilate_max(h, coarse_radius_cells(float(cell), float(coarse_step)))
            g.flags.writeable = False
            self._key, self._grid = full, g
            self.builds += 1
        return self._grid

    def for_terrain(self, terrain: Any, coarse_step: float = DEFAULT_COARSE_STEP) -> np.ndarray:
        """Grid for a terrain (or an OverlayTerrainView), keyed on (terrain identity,
        revision). The identity is that of the underlying terrain of a view (a view is created
        per display call); the terrain object is kept referenced so its id cannot be reused."""
        base = getattr(terrain, "_t", terrain)
        if self._ref is not base:
            self._ref = base
            self._grid = None
        return self.get(("terrain", id(base), int(terrain.revision)), terrain.height,
                        terrain.cell, coarse_step)

    def clear(self) -> None:
        self._key = self._ref = self._grid = None


__all__ = ["DEFAULT_COARSE_STEP", "DEFAULT_PATTERN", "INTENSITY_REF_RANGE", "LABEL_GROUND_PLANE",
           "LABEL_TERRAIN", "LIDAR_FIELDS", "MAX_LIDAR_HZ_3D",
           "PRESETS", "HmaxCache", "LidarPattern", "lidar_pattern", "make_sensor_T", "mount_T",
           "ring_time", "scan", "scan_heightfield"]
