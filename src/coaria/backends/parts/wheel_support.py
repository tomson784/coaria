"""Wheel support boxes on the T0 heightfield (`wheel_support_poses`), used by every wheeled
machine; numba kernel with a NumPy fallback.

numba is imported only inside `_wheel_support_nb`; no Genesis.
"""
from __future__ import annotations

import os

import numpy as np

from coaria.terrain.heightfield import HeightfieldTerrain
from coaria.terrain.pit_entry import floor_open, support_lines

_WS_NB: dict = {}
OPEN_MARGIN = 1.2  # m around ground without a floor (`floor_open`) in which the boxes are out
_WS_S_DEFAULT = np.linspace(-0.9, 0.9, 9)
_WS_S_DEFAULT.flags.writeable = False


def wheel_support_kernel_name() -> str:
    """"numba" or "numpy": the kernel `wheel_support_poses` uses for a `HeightfieldTerrain`.

    numba (njit, cache=True; numba==0.68.1 in the `sim` extra, imported lazily, only here) when
    it can be imported, else NumPy. `COARIA_WHEEL_SUPPORT_KERNEL=numpy` forces NumPy. Other
    terrains (another `heights_at`) always take the NumPy path."""
    if os.environ.get("COARIA_WHEEL_SUPPORT_KERNEL", "").lower() == "numpy":
        return "numpy"
    return "numba" if _wheel_support_nb() is not None else "numpy"


def _wheel_support_nb():
    if "k" in _WS_NB:
        return _WS_NB["k"]
    try:
        from numba import njit
    except ImportError:  # optional: NumPy path
        _WS_NB["k"] = None
        return None

    # error_model="numpy": a zero division gives inf / nan as in NumPy (one sample along s ->
    # slope nan), not ZeroDivisionError; the maxima below propagate NaN like ndarray.max
    from coaria.numba_cache import cache_ok
    cache = cache_ok(wheel_support_kernel_name, __name__)  # False: no writable cache dir

    @njit(cache=cache, nogil=True, error_model="numpy")
    def kernel(height, x0, y0, cell, ground, floor, pos, quat, s_, lat,
               active, a_out, center, q_out):  # pragma: no cover - compiled
        n = pos.shape[0]
        m = s_.shape[0]
        nl = lat.shape[0]
        nx, ny = height.shape
        smean = s_.sum() / m
        sm = np.empty(m)
        smm = 0.0
        for k in range(m):
            sm[k] = s_[k] - smean
            smm += sm[k] * sm[k]
        hs = np.empty(m)
        for w in range(n):
            # axle (link z) x / y in the quaternion's dtype, as NumPy (2 t == t + t exactly)
            qw, qx, qy, qz = quat[w, 0], quat[w, 1], quat[w, 2], quat[w, 3]
            t0 = qx * qz + qy * qw
            t1 = qy * qz - qx * qw
            f0 = float(t1 + t1)
            f1 = -float(t0 + t0)
            nrm = max(np.sqrt(f0 * f0 + f1 * f1 + 0.0), 1e-9)
            f0 /= nrm
            f1 /= nrm
            l0, l1 = -f1, f0
            p0, p1 = float(pos[w, 0]), float(pos[w, 1])
            hmax = -np.inf
            for k in range(m):
                bx = p0 + s_[k] * f0
                by = p1 + s_[k] * f1
                hk = -np.inf
                for j in range(nl):
                    # range check on the floats before int(): NaN / inf / huge -> outside the
                    # grid (base), no undefined float->int conversion (NumPy: INT_MIN -> base)
                    fi = np.floor((bx + lat[j] * l0 - x0) / cell)
                    fj = np.floor((by + lat[j] * l1 - y0) / cell)
                    if 0.0 <= fi < nx and 0.0 <= fj < ny:
                        h = height[int(fi), int(fj)]
                    else:
                        h = ground
                    if h < floor:  # noqa: PLR1730 - keeps NaN
                        h = floor
                    if h > hk or h != h:  # noqa: PLR0124 - NaN-propagating max (sticks once NaN)
                        hk = h
                hs[k] = hk
                if hk > hmax or hk != hk:  # noqa: PLR0124
                    hmax = hk
            hm = hs.sum() / m
            num = 0.0
            for k in range(m):
                num += (hs[k] - hm) * sm[k]
            slope = num / smm
            r = -np.inf
            for k in range(m):
                d = hs[k] - (hm + slope * sm[k])
                if d > r or d != d:  # noqa: PLR0124
                    r = d
            a = hm + r
            a_out[w] = a
            act = hmax > ground + 0.03
            active[w] = act
            if not act:
                continue  # centre: the parking spot (set by the caller); q stays (1, 0, 0, 0)
            th = np.arctan(min(max(slope, -0.9), 0.9))
            yaw = np.arctan2(f1, f0)
            cy, sy, ct, st = np.cos(yaw), np.sin(yaw), np.cos(th), np.sin(th)
            center[w, 0] = p0 - 0.5 * (-cy * st)
            center[w, 1] = p1 - 0.5 * (-sy * st)
            center[w, 2] = a - 0.5 * ct
            hy, ht = yaw / 2, -th / 2
            q_out[w, 0] = np.cos(hy) * np.cos(ht)
            q_out[w, 1] = -np.sin(hy) * np.sin(ht)
            q_out[w, 2] = np.cos(hy) * np.sin(ht)
            q_out[w, 3] = np.sin(hy) * np.cos(ht)

    _WS_NB["k"] = kernel
    return kernel


def warm_up_wheel_support(dtype=np.float32) -> None:
    """Compile / load the wheel-support kernel for wheel poses of `dtype` (the solver's) now, so
    the first physics tick does not pay for it (a no-op with the NumPy path)."""
    if wheel_support_kernel_name() == "numba":
        t = HeightfieldTerrain(1.0, 1.0, 0.5)
        wheel_support_poses(t, np.zeros((1, 3), dtype), np.array([[1.0, 0, 0, 0]], dtype))


def wheel_support_poses(t: HeightfieldTerrain, pos: np.ndarray, quat: np.ndarray,
                        s_: np.ndarray | None = None, lat=(-0.25, 0.0, 0.25),
                        park=lambda k: (-120.0 - 3 * k, 30.0, -2.0), kernel: str | None = None):
    """Wheel support boxes: for wheels at `pos` with link quaternions `quat` (wxyz,
    wheel axle = link z axis), the heightfield line under each wheel (samples `s_` along the
    travel direction, `lat` across), raised to its highest column. Returns (active, top height,
    box centre, box quaternion) of boxes 1 m thick whose top face is that line; inactive wheels
    (surface within 3 cm of the ground) get their parking spot `park(k)`. Where machines go down
    into pits (`HeightfieldTerrain.enter_pits`) no wheel is inactive: there is no other floor.

    `kernel`: "numba" / "numpy" / None (`wheel_support_kernel_name()`). The numba kernel is used
    only for a `HeightfieldTerrain` that overrides neither `heights_at` nor `support_heights_at`
    and without `enter_pits`;
    same `active` and sampled heights, the floats agree to rounding (tests/test_numba_wheel_support.py)."""
    n = len(pos)
    if s_ is None:
        s_ = _WS_S_DEFAULT
    kern = wheel_support_kernel_name() if kernel is None else kernel
    pits = getattr(t, "pit_box", None) is not None
    if pits:
        kern = "numpy"
    if kern == "numba" and type(t).heights_at is HeightfieldTerrain.heights_at \
            and type(t).support_heights_at is HeightfieldTerrain.support_heights_at:
        nb = _wheel_support_nb()
        if nb is None:
            raise RuntimeError("numba kernel requested but numba cannot be imported")
        if len(s_) == 0 or len(lat) == 0:  # as the NumPy path (max of an empty sample set)
            raise ValueError("wheel_support_poses: s_ and lat must not be empty")
        active = np.empty(n, dtype=np.bool_)
        a = np.empty(n)
        center = np.empty((n, 3))
        q = np.zeros((n, 4))
        q[:, 0] = 1.0
        nb(t.height, t.x0, t.y0, t.cell, t.ground_level, t.support_floor, np.ascontiguousarray(pos),
           np.ascontiguousarray(quat), np.asarray(s_, dtype=np.float64),
           np.asarray(lat, dtype=np.float64), active, a, center, q)
        for k in np.flatnonzero(~active):
            center[k] = park(int(k))
        return active, a, center, q
    # wheel axle = link z axis; forward = axle x up
    w, x, y, z = quat.T
    axle = np.stack([2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)], 1)
    fwd = np.stack([axle[:, 1], -axle[:, 0], np.zeros(n)], 1)
    fwd /= np.maximum(np.linalg.norm(fwd, axis=1, keepdims=True), 1e-9)
    if pits:
        slope, a, high = support_lines(t, pos[:, 0], pos[:, 1], fwd[:, 0], fwd[:, 1], s_, lat)
        active = (high > t.ground_level + 0.03) | floor_open(t, pos[:, 0], pos[:, 1], OPEN_MARGIN)
    else:
        lat_ = np.stack([-fwd[:, 1], fwd[:, 0]], 1)
        X = pos[:, None, None, 0] + s_[None, :, None] * fwd[:, None, None, 0] \
            + np.array(lat)[None, None, :] * lat_[:, None, None, 0]
        Y = pos[:, None, None, 1] + s_[None, :, None] * fwd[:, None, None, 1] \
            + np.array(lat)[None, None, :] * lat_[:, None, None, 1]
        hs = t.support_heights_at(X, Y).max(axis=2)  # (n, len(s_))
        # least-squares line along s, raised to cover the highest column
        sm = s_ - s_.mean()
        slope = (hs - hs.mean(1, keepdims=True)) @ sm / (sm @ sm)
        a = hs.mean(1) + np.max(hs - (hs.mean(1, keepdims=True) + slope[:, None] * sm), axis=1)
        active = hs.max(1) > t.ground_level + 0.03
    th = np.arctan(np.clip(slope, -0.9, 0.9))
    yaw = np.arctan2(fwd[:, 1], fwd[:, 0])
    cy, sy, ct, st = np.cos(yaw), np.sin(yaw), np.cos(th), np.sin(th)
    # R = Rz(yaw) @ Ry(-th): columns ex=(cy ct, sy ct, st), ez=(-cy st, -sy st, ct)
    ez = np.stack([-cy * st, -sy * st, ct], 1)
    top = np.column_stack([pos[:, 0], pos[:, 1], a])
    center = top - 0.5 * ez
    parked = np.array([park(k) for k in range(n)])
    center = np.where(active[:, None], center, parked)
    # quaternion of Rz(yaw) Ry(-th): q = qz(yaw) * qy(-th)
    hy, ht = yaw / 2, -th / 2
    q = np.stack([np.cos(hy) * np.cos(ht), -np.sin(hy) * np.sin(ht),
                  np.cos(hy) * np.sin(ht), np.sin(hy) * np.cos(ht)], 1)
    q = np.where(active[:, None], q, np.array([1.0, 0, 0, 0]))
    return active, a, center, q
