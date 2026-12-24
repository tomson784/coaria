"""Minimal URDF forward kinematics for serial / tree chains (NumPy, no ROS, no simulator).

Used by scripted policies to turn observed joint angles into tool positions (what a machine
controller can compute from its own joint sensors) and by small numeric IK helpers.

Kernel: `link_transform`, `link_transforms` and `link_twist` run one compiled numba kernel per
call (`@njit(cache=True)`, the whole chain in one call: the per-op NumPy dispatch on 3x3 / 4x4
arrays dominated) when numba can be imported (optional; numba==0.68.1 is in the `sim` extra,
imported lazily on the first call). Without numba, or with `COARIA_KINEMATICS_KERNEL=numpy`, the
NumPy reference path runs (the results agree to about 1e-15 relative: BLAS vs explicit loop
summation order and libm vs NumPy sin/cos; tests/test_numba_kinematics_fk.py; the kernel takes
joint values as float64, so np.float32 values differ by float32 rounding of sin/cos). The joints
are treated as immutable after construction (the per-link chain arrays are cached).
"""
from __future__ import annotations

import os
import threading
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis: np.ndarray, a: float) -> np.ndarray:
    k = axis / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


@dataclass(frozen=True)
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray  # 4x4
    axis: np.ndarray
    lower: float
    upper: float


_KIND = {"revolute": 1, "continuous": 1, "prismatic": 2}  # anything else: fixed (0)
_NB: dict = {}
_NB_LOCK = threading.Lock()


def kernel_name() -> str:
    """"numba" or "numpy": the kernel the forward kinematics use."""
    if os.environ.get("COARIA_KINEMATICS_KERNEL", "").lower() == "numpy":
        return "numpy"
    return "numba" if _numba_kernels() is not None else "numpy"


def _numba_kernels():
    if "k" in _NB:
        return _NB["k"]
    with _NB_LOCK:
        if "k" in _NB:
            return _NB["k"]
        try:
            import numba  # noqa: F401
        except ImportError:  # optional: NumPy path
            _NB["k"] = None
            return None
        k = _build_kernels()
        _warm_up(k)
        _NB["k"] = k
        return k


def _warm_up(k) -> None:
    """Compile / load both kernels at the first use (usually model setup), so a later first
    link_twist call in a control loop does not pay for it."""
    e = np.eye(4)
    k["fk_tree"](e, np.zeros(1, np.int64), e[None], np.ones((1, 3)), np.ones(1, np.int64),
                 np.zeros(1), np.empty((2, 4, 4)))
    k["twist_chain"](e, e[None], np.ones((1, 3)), np.ones(1, np.int64), np.zeros(1),
                     np.zeros(1), np.zeros(3), np.zeros(3), np.empty((4, 4)), np.empty(3),
                     np.empty(3))


def _build_kernels():
    # Each kernel is self-contained (no calls to other jitted closures): a closure that refers
    # to another dispatcher gets a new cache entry in every process, i.e. recompiles.
    from numba import njit

    from coaria.numba_cache import cache_ok
    cache = cache_ok(kernel_name, __name__)  # False: no writable cache dir (compile per process)

    @njit(cache=cache, nogil=True)
    def fk_tree(base, parent, origin, unit, kind, val, out):  # pragma: no cover - compiled
        """out[0] = base; out[i + 1] = out[parent[i]] @ origin[i] @ motion(i), parents first
        (parent[i] indexes out, so a serial chain has parent[i] = i). motion: revolute /
        continuous (kind 1) R = I + sin K + (1 - cos) K K (as axis_angle), prismatic (kind 2)
        translation unit * value, else identity."""
        out[0] = base
        A = np.empty((4, 4))
        R = np.empty((3, 3))
        for i in range(parent.shape[0]):
            P = out[parent[i]]
            O = origin[i]
            for r in range(4):
                for c in range(4):
                    A[r, c] = P[r, 0] * O[0, c] + P[r, 1] * O[1, c] + P[r, 2] * O[2, c] \
                        + P[r, 3] * O[3, c]
            k = kind[i]
            if k == 1:
                x, y, z = unit[i, 0], unit[i, 1], unit[i, 2]
                s = np.sin(val[i])
                c1 = 1.0 - np.cos(val[i])
                # K = [[0, -z, y], [z, 0, -x], [-y, x, 0]]; KK = K @ K
                R[0, 0] = 1.0 + c1 * (-z * z - y * y)
                R[0, 1] = -s * z + c1 * (y * x)
                R[0, 2] = s * y + c1 * (z * x)
                R[1, 0] = s * z + c1 * (x * y)
                R[1, 1] = 1.0 + c1 * (-z * z - x * x)
                R[1, 2] = -s * x + c1 * (z * y)
                R[2, 0] = -s * y + c1 * (x * z)
                R[2, 1] = s * x + c1 * (y * z)
                R[2, 2] = 1.0 + c1 * (-y * y - x * x)
                for r in range(4):
                    for c in range(3):
                        out[i + 1, r, c] = A[r, 0] * R[0, c] + A[r, 1] * R[1, c] \
                            + A[r, 2] * R[2, c]
                    out[i + 1, r, 3] = A[r, 3]
            elif k == 2:
                v = val[i]
                for r in range(4):
                    for c in range(3):
                        out[i + 1, r, c] = A[r, c]
                    out[i + 1, r, 3] = A[r, 0] * (unit[i, 0] * v) + A[r, 1] * (unit[i, 1] * v) \
                        + A[r, 2] * (unit[i, 2] * v) + A[r, 3]
            else:
                out[i + 1] = A

    @njit(cache=cache, nogil=True)
    def twist_chain(base, origin, unit, kind, val, rate, v0, w0, T, v, w):
        # pragma: no cover - compiled
        """link_twist along a serial chain (same operation order as the NumPy path; the joint
        motion as in fk_tree)."""
        A = np.empty((4, 4))
        R = np.empty((3, 3))
        T[:] = base
        p0, p1, p2 = T[0, 3], T[1, 3], T[2, 3]  # p_ref
        v[:] = v0
        w[:] = w0
        for i in range(kind.shape[0]):
            O = origin[i]
            for r in range(4):
                for c in range(4):
                    A[r, c] = T[r, 0] * O[0, c] + T[r, 1] * O[1, c] + T[r, 2] * O[2, c] \
                        + T[r, 3] * O[3, c]
            T[:] = A
            k = kind[i]
            if k == 0:
                continue
            x, y, z = unit[i, 0], unit[i, 1], unit[i, 2]
            a0 = T[0, 0] * x + T[0, 1] * y + T[0, 2] * z
            a1 = T[1, 0] * x + T[1, 1] * y + T[1, 2] * z
            a2 = T[2, 0] * x + T[2, 1] * y + T[2, 2] * z
            if k == 1:
                d0, d1, d2 = T[0, 3] - p0, T[1, 3] - p1, T[2, 3] - p2
                v[0] += w[1] * d2 - w[2] * d1
                v[1] += w[2] * d0 - w[0] * d2
                v[2] += w[0] * d1 - w[1] * d0
                p0, p1, p2 = T[0, 3], T[1, 3], T[2, 3]
                w[0] += a0 * rate[i]
                w[1] += a1 * rate[i]
                w[2] += a2 * rate[i]
                s = np.sin(val[i])
                c1 = 1.0 - np.cos(val[i])
                R[0, 0] = 1.0 + c1 * (-z * z - y * y)
                R[0, 1] = -s * z + c1 * (y * x)
                R[0, 2] = s * y + c1 * (z * x)
                R[1, 0] = s * z + c1 * (x * y)
                R[1, 1] = 1.0 + c1 * (-z * z - x * x)
                R[1, 2] = -s * x + c1 * (z * y)
                R[2, 0] = -s * y + c1 * (x * z)
                R[2, 1] = s * x + c1 * (y * z)
                R[2, 2] = 1.0 + c1 * (-y * y - x * x)
                for r in range(4):
                    for c in range(3):
                        A[r, c] = T[r, 0] * R[0, c] + T[r, 1] * R[1, c] + T[r, 2] * R[2, c]
                    A[r, 3] = T[r, 3]
                T[:] = A
            else:
                vv = val[i]
                for r in range(4):
                    T[r, 3] = T[r, 0] * (x * vv) + T[r, 1] * (y * vv) + T[r, 2] * (z * vv) \
                        + T[r, 3]
                d0, d1, d2 = T[0, 3] - p0, T[1, 3] - p1, T[2, 3] - p2
                v[0] += (w[1] * d2 - w[2] * d1) + a0 * rate[i]
                v[1] += (w[2] * d0 - w[0] * d2) + a1 * rate[i]
                v[2] += (w[0] * d1 - w[1] * d0) + a2 * rate[i]
                p0, p1, p2 = T[0, 3], T[1, 3], T[2, 3]
        d0, d1, d2 = T[0, 3] - p0, T[1, 3] - p1, T[2, 3] - p2
        v[0] += w[1] * d2 - w[2] * d1
        v[1] += w[2] * d0 - w[0] * d2
        v[2] += w[0] * d1 - w[1] * d0

    return {"fk_tree": fk_tree, "twist_chain": twist_chain}


class _Tree:
    """Flat joint arrays of the union of the chains to some links, parents first."""
    __slots__ = ("index", "kind", "names", "origin", "parent", "unit")

    def __init__(self, kin: URDFKinematics, links: tuple[str, ...]) -> None:
        order: list[str] = []
        pos: dict[str, int] = {}  # joint name -> index in order
        parent: list[int] = []
        index = []
        for link in links:
            chain = []
            cur = link
            while cur in kin.parent_joint and kin.parent_joint[cur] not in pos:
                chain.append(kin.parent_joint[cur])
                cur = kin.joints[kin.parent_joint[cur]].parent
            for jn in reversed(chain):
                pj = kin.parent_joint.get(kin.joints[jn].parent)
                parent.append(0 if pj is None else pos[pj] + 1)
                pos[jn] = len(order)
                order.append(jn)
            pj = kin.parent_joint.get(link)
            index.append(0 if pj is None else pos[pj] + 1)
        js = [kin.joints[n] for n in order]
        self.names = tuple(order)
        self.parent = np.array(parent, dtype=np.int64)
        self.origin = np.ascontiguousarray(np.array([j.origin for j in js], float)
                                           .reshape(len(js), 4, 4))
        with np.errstate(invalid="ignore", divide="ignore"):
            self.unit = np.array([j.axis / np.linalg.norm(j.axis) for j in js], float) \
                .reshape(len(js), 3)
        self.kind = np.array([_KIND.get(j.type, 0) for j in js], dtype=np.int64)
        self.index = np.array(index, dtype=np.int64)


def _vals(names: tuple[str, ...], q: dict) -> np.ndarray:
    """Joint values of `names` (missing = 0) as a flat float64 array. Also takes 1-element
    arrays as values, as the NumPy path does (instead of a 2-D or ragged array numba cannot
    type)."""
    g = q.get
    try:
        return np.array([g(n, 0.0) for n in names], dtype=float).reshape(len(names))
    except ValueError:  # ragged (scalars mixed with 1-element arrays)
        return np.array([np.asarray(g(n, 0.0), float).reshape(()) for n in names],
                        dtype=float).reshape(len(names))


def _base4(base) -> np.ndarray:
    return np.eye(4) if base is None else np.ascontiguousarray(base, dtype=float)


class URDFKinematics:
    def __init__(self, urdf: str | Path) -> None:
        text = str(urdf) if str(urdf).lstrip().startswith("<") else Path(urdf).read_text()
        root = ET.fromstring(text)
        self.joints: dict[str, Joint] = {}
        self.parent_joint: dict[str, str] = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None
                                               else "0 0 0").split()])
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None
                                      else "0 0 0").split()]
            T = np.eye(4)
            T[:3, :3] = rpy_matrix(*rpy)
            T[:3, 3] = xyz
            ax = j.find("axis")
            axis = np.array([float(v) for v in (ax.get("xyz") if ax is not None
                                                else "1 0 0").split()])
            lim = j.find("limit")
            lo = float(lim.get("lower", "-inf")) if lim is not None else -np.inf
            hi = float(lim.get("upper", "inf")) if lim is not None else np.inf
            if j.get("type") == "continuous":
                lo, hi = -np.inf, np.inf
            jt = Joint(j.get("name"), j.get("type"), j.find("parent").get("link"),
                       j.find("child").get("link"), T, axis, lo, hi)
            self.joints[jt.name] = jt
            self.parent_joint[jt.child] = jt.name
        self._trees: dict[tuple[str, ...], _Tree] = {}

    def _tree(self, links: tuple[str, ...]) -> _Tree:
        t = self._trees.get(links)
        if t is None:
            t = self._trees[links] = _Tree(self, links)
        return t

    def link_transforms(self, links, q: dict[str, float],
                        base: np.ndarray | None = None) -> np.ndarray:
        """(len(links), 4, 4) poses of `links` (as link_transform each, one kernel call)."""
        links = tuple(links)
        nb = _numba_kernels() if kernel_name() == "numba" else None
        if nb is None:
            return np.array([self._link_transform_np(lk, q, base) for lk in links],
                            float).reshape(len(links), 4, 4)
        t = self._tree(links)
        val = _vals(t.names, q)
        out = np.empty((len(t.names) + 1, 4, 4))
        nb["fk_tree"](_base4(base), t.parent, t.origin, t.unit, t.kind, val, out)
        return out[t.index]

    def link_transform(self, link: str, q: dict[str, float],
                       base: np.ndarray | None = None) -> np.ndarray:
        """4x4 pose of `link` for joint values q (missing joints = 0) and base pose."""
        nb = _numba_kernels() if kernel_name() == "numba" else None
        if nb is None:
            return self._link_transform_np(link, q, base)
        t = self._tree((link,))
        val = _vals(t.names, q)
        out = np.empty((len(t.names) + 1, 4, 4))
        nb["fk_tree"](_base4(base), t.parent, t.origin, t.unit, t.kind, val, out)
        return out[-1]

    def _link_transform_np(self, link: str, q: dict[str, float],
                           base: np.ndarray | None = None) -> np.ndarray:
        """NumPy reference path of link_transform."""
        chain = []
        cur = link
        while cur in self.parent_joint:
            j = self.joints[self.parent_joint[cur]]
            chain.append(j)
            cur = j.parent
        T = np.eye(4) if base is None else base.copy()
        for j in reversed(chain):
            T = T @ j.origin
            v = q.get(j.name, 0.0)
            if j.type in ("revolute", "continuous"):
                M = np.eye(4)
                M[:3, :3] = axis_angle(j.axis, v)
                T = T @ M
            elif j.type == "prismatic":
                M = np.eye(4)
                M[:3, 3] = j.axis / np.linalg.norm(j.axis) * v
                T = T @ M
        return T

    def link_twist(self, link: str, q: dict[str, float], qd: dict[str, float],
                   base: np.ndarray, v_base: np.ndarray, w_base: np.ndarray
                   ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(4x4 pose, linear velocity of the link origin, angular velocity), world frame, of
        `link` for joint values q, joint rates qd (missing = 0), base pose and base twist
        (`v_base`: velocity of the base frame origin, `w_base`: base angular velocity).
        Rigid-body propagation along the chain (revolute: w += axis qd; prismatic: v += axis
        qd)."""
        nb = _numba_kernels() if kernel_name() == "numba" else None
        if nb is None:
            return self._link_twist_np(link, q, qd, base, v_base, w_base)
        t = self._tree((link,))
        val, rate = _vals(t.names, q), _vals(t.names, qd)
        T, v, w = np.empty((4, 4)), np.empty(3), np.empty(3)
        nb["twist_chain"](_base4(base), t.origin, t.unit, t.kind, val, rate,
                          np.ascontiguousarray(v_base, dtype=float).reshape(3),
                          np.ascontiguousarray(w_base, dtype=float).reshape(3), T, v, w)
        return T, v, w

    def _link_twist_np(self, link: str, q: dict[str, float], qd: dict[str, float],
                       base: np.ndarray, v_base: np.ndarray, w_base: np.ndarray
                       ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """NumPy reference path of link_twist."""
        chain = []
        cur = link
        while cur in self.parent_joint:
            j = self.joints[self.parent_joint[cur]]
            chain.append(j)
            cur = j.parent
        T = base.copy()
        p_ref = T[:3, 3].copy()  # a point of the current body and its velocity
        v = np.asarray(v_base, float).copy()
        w = np.asarray(w_base, float).copy()
        for j in reversed(chain):
            T = T @ j.origin
            val, rate = q.get(j.name, 0.0), qd.get(j.name, 0.0)
            if j.type in ("revolute", "continuous"):
                a = T[:3, :3] @ (j.axis / np.linalg.norm(j.axis))
                pj = T[:3, 3].copy()
                v = v + np.cross(w, pj - p_ref)
                p_ref = pj
                w = w + a * rate
                M = np.eye(4)
                M[:3, :3] = axis_angle(j.axis, val)
                T = T @ M
            elif j.type == "prismatic":
                u = j.axis / np.linalg.norm(j.axis)
                a = T[:3, :3] @ u
                M = np.eye(4)
                M[:3, 3] = u * val
                T = T @ M
                c = T[:3, 3].copy()
                v = v + np.cross(w, c - p_ref) + a * rate
                p_ref = c
        v = v + np.cross(w, T[:3, 3] - p_ref)
        return T, v, w

    def limits(self, name: str) -> tuple[float, float]:
        j = self.joints[name]
        return j.lower, j.upper
