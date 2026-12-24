"""Triangle meshes seen by the LiDAR: the machine's links and a parked
truck.

The rays are cast against the **visual** triangle meshes that the renderer draws (the links
without collision geometry, e.g. hydraulic cylinders, included; a bucket stays hollow, a wheel
round).

- `MeshBank`: static triangle meshes, each in its own frame (a link frame), each with a
  bounding-volume hierarchy built once (e.g. at connect): the triangles sorted by the Morton
  code of their centroid, chunks of `LEAF` triangles as leaves, a complete binary tree over the
  chunks with bounding boxes bottom up (a linear BVH; heap layout, node i has children 2i+1,
  2i+2).
- `MeshGroup`: instances of bank meshes with a world pose each (a `LidarObjects` snapshot
  holds them in `meshes`); `intersect_group` casts rays from one origin: the rays are moved into
  each instance frame, the tree is walked, Moller-Trumbore (two-sided: the inside of a hollow
  part is seen; a barycentric tolerance of `_BARY_EPS` so that a ray through a shared edge does
  not slip between the two triangles) tests the leaf triangles, the nearest hit wins. The normal returned faces the
  ray.
- `LinkMeshes`: the visual meshes of a URDF (one mesh per link, all its `<visual>` elements
  merged; `<mesh>` STL / OBJ, `<box>`, `<cylinder>`, `<sphere>`), posed from
  joint values and the root pose or from the world pose of each link. Continuous joints are
  taken at q = 0 unless given (a round wheel looks the same).

Kernel: numba (`@njit(parallel=True)`) when it can be imported (numba==0.68.1 is declared in
the `sim` extra since 2026-12-17; imported lazily, only here), otherwise a NumPy wavefront walk
of the same trees with the same tests (slower; same hits up to float rounding). `COARIA_LIDAR_
MESH_KERNEL=numpy` forces NumPy. `check_kernel()` (called once when a LiDAR with objects is set
up) warns once per process when the NumPy kernel is used: it cannot reach 10 Hz.
`COARIA_LIDAR_MESH_THREADS` (default min(8, CPUs this process may use)) sets the numba threads of
a scan. Calls of the parallel kernel are serialised by this module's lock (one scan kernel at a time
per process, as before: bounds the CPU threads of several LiDAR workers), and also against the camera model's
parallel kernels when numba runs its workqueue threading layer, which does not support
concurrent launches (`coaria.rendering.numba_threads`; omp / tbb are thread safe).

Not modelled: beam divergence (a ray is a line), multiple echoes, material
reflectivity (intensity from the incidence angle and range only), motion during a sweep.
"""
from __future__ import annotations

import os
import threading
import xml.etree.ElementTree as ET
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from coaria.rendering.numba_threads import kernel_lock

LEAF = 4  # triangles per BVH leaf
_DET_EPS = 1e-18  # |det| below: the ray is parallel to the triangle (or it is degenerate)
_INV_EPS = 1e-12  # as lidar_objects._EPS: direction components below are taken as this
# barycentric tolerance: a ray through a shared edge or vertex hits both neighbours instead of
# slipping between them through rounding and returning the surface behind (Moller-Trumbore is
# not watertight; dimensionless, so about 1e-9 of the triangle's size)
_BARY_EPS = 1e-9
_STACK = 64  # traversal stack of the numba kernel (depth <= 2 * log2(leaves) + 1)


# ---------------------------------------------------------------------------- BVH bank
def _morton(c: np.ndarray) -> np.ndarray:
    """30-bit Morton code of points in [0, 1]^3."""
    q = np.clip((c * 1023.0).astype(np.int64), 0, 1023).astype(np.uint64)

    def spread(x):
        x = (x | (x << np.uint64(16))) & np.uint64(0x030000FF)
        x = (x | (x << np.uint64(8))) & np.uint64(0x0300F00F)
        x = (x | (x << np.uint64(4))) & np.uint64(0x030C30C3)
        x = (x | (x << np.uint64(2))) & np.uint64(0x09249249)
        return x

    return (spread(q[:, 0]) << np.uint64(2)) | (spread(q[:, 1]) << np.uint64(1)) \
        | spread(q[:, 2])


def _build_tree(tri: np.ndarray):
    """(sorted padded triangles (npad * LEAF, 3, 3), node lo (2 npad - 1, 3), node hi, npad,
    order of the input triangles). Empty nodes have lo = +inf > hi = -inf."""
    F = len(tri)
    nleaf = max(1, -(-F // LEAF))
    npad = 1 << int(np.ceil(np.log2(nleaf))) if nleaf > 1 else 1
    if F:
        c = tri.mean(axis=1)
        lo, hi = c.min(axis=0), c.max(axis=0)
        order = np.argsort(_morton((c - lo) / np.maximum(hi - lo, 1e-12)), kind="stable")
    else:
        order = np.zeros(0, dtype=np.int64)
    pad = np.zeros((npad * LEAF, 3, 3))
    pad[:F] = tri[order]
    tlo = pad.min(axis=1)
    thi = pad.max(axis=1)
    tlo[F:] = np.inf
    thi[F:] = -np.inf
    lo = np.empty((2 * npad - 1, 3))
    hi = np.empty((2 * npad - 1, 3))
    lo[npad - 1:] = tlo.reshape(npad, LEAF, 3).min(axis=1)
    hi[npad - 1:] = thi.reshape(npad, LEAF, 3).max(axis=1)
    level = npad // 2
    while level >= 1:
        i = np.arange(level - 1, 2 * level - 1)
        lo[i] = np.minimum(lo[2 * i + 1], lo[2 * i + 2])
        hi[i] = np.maximum(hi[2 * i + 1], hi[2 * i + 2])
        level //= 2
    return pad, lo, hi, npad, order


class MeshBank:
    """Static triangle meshes (each (F, 3, 3) in its own frame) with one BVH each, packed into
    shared arrays (see the module doc). `faces[m]`: triangle count of mesh m."""

    def __init__(self, meshes: Sequence[np.ndarray]) -> None:
        los, his, v0s, e1s, e2s = [], [], [], [], []
        node0, npads, tri0, depth, faces = [], [], [], [], []
        n_nodes = n_tris = 0
        for t in meshes:
            t = np.asarray(t, dtype=float).reshape(-1, 3, 3)
            pad, lo, hi, npad, _ = _build_tree(t)
            node0.append(n_nodes)
            tri0.append(n_tris)
            npads.append(npad)
            depth.append(int(np.log2(npad)))
            faces.append(len(t))
            los.append(lo)
            his.append(hi)
            v0s.append(pad[:, 0])
            e1s.append(pad[:, 1] - pad[:, 0])
            e2s.append(pad[:, 2] - pad[:, 0])
            n_nodes += len(lo)
            n_tris += len(pad)
        cat = (lambda a, s: np.ascontiguousarray(np.concatenate(a)) if a
               else np.zeros(s))
        self.lo, self.hi = cat(los, (0, 3)), cat(his, (0, 3))
        self.v0, self.e1, self.e2 = cat(v0s, (0, 3)), cat(e1s, (0, 3)), cat(e2s, (0, 3))
        self.node0 = np.asarray(node0, dtype=np.int64)
        self.npad = np.asarray(npads, dtype=np.int64)
        self.tri0 = np.asarray(tri0, dtype=np.int64)
        self.depth = np.asarray(depth, dtype=np.int64)
        self.faces = tuple(faces)

    def __len__(self) -> int:
        return len(self.faces)

    @property
    def n_faces(self) -> int:
        return int(sum(self.faces))

    def normals(self, tri: np.ndarray) -> np.ndarray:
        """(N, 3) unit normals (cross(e1, e2), in the mesh frame) of packed triangles `tri`."""
        n = np.cross(self.e1[tri], self.e2[tri])
        return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-300)

    def warm_up(self) -> None:
        """Compile / load the numba kernel now (a no-op with the NumPy kernel), so the first
        scan does not pay for it."""
        if len(self):
            g = MeshGroup(self, np.zeros(1, dtype=np.int64), np.eye(4)[None], ("warm",))
            intersect_group(g, np.zeros(3), np.array([[1.0, 0.0, 0.0]]), 1.0)


@dataclass(frozen=True, eq=False)
class MeshGroup:
    """Instances of `bank` meshes: mesh index (n,), world pose (n, 4, 4), debug name each."""
    bank: MeshBank
    mesh: np.ndarray
    T: np.ndarray
    names: tuple[str, ...] = ()

    def __len__(self) -> int:
        return len(self.mesh)

    def object_names(self) -> tuple[str, ...]:
        return tuple(self.names) if len(self.names) == len(self) else ("mesh",) * len(self)


# ---------------------------------------------------------------------------- kernels
_KERNEL_LOCK = threading.Lock()
_NB: dict = {}


def kernel_name() -> str:
    """"numba" or "numpy": the kernel `intersect_group` uses by default."""
    if os.environ.get("COARIA_LIDAR_MESH_KERNEL", "").lower() == "numpy":
        return "numpy"
    return "numba" if _numba_kernel() is not None else "numpy"


_WARNED: set[str] = set()  # one warning per process and cause ("missing" / "forced")


def check_kernel() -> str:
    """The kernel the LiDAR's mesh casts will use, checked once when a LiDAR with objects is
    set up (the 10 Hz budget): "numba", or "numpy" with one
    RuntimeWarning per process: when numba cannot be imported (install the `sim` extra,
    numba==0.68.1) and when NumPy is forced with `COARIA_LIDAR_MESH_KERNEL=numpy`. The NumPy
    kernel takes about 85-485 ms per scan (measured in docs/lidar_viz.md), so the scans are slow
    and 10 Hz is not reachable."""
    k = kernel_name()
    if k == "numba":
        return k
    forced = os.environ.get("COARIA_LIDAR_MESH_KERNEL", "").lower() == "numpy"
    cause = "forced" if forced else "missing"
    if cause not in _WARNED:
        _WARNED.add(cause)
        import warnings
        why = ("COARIA_LIDAR_MESH_KERNEL=numpy" if forced else
               "numba cannot be imported; install the sim extra (pip install -e '.[sim]', "
               "numba==0.68.1)")
        warnings.warn(f"LiDAR mesh kernel: NumPy ({why}). Scans of the machine and truck "
                      "meshes will be slow (about 85-485 ms per scan), 10 Hz is not reachable",
                      RuntimeWarning, stacklevel=2)
    return k


def _cpus() -> int:
    """CPUs this process may run on (affinity / container cpuset), else the host's count."""
    try:
        return len(os.sched_getaffinity(0)) or 1
    except (AttributeError, OSError):
        return os.cpu_count() or 1


def _threads() -> int:
    v = os.environ.get("COARIA_LIDAR_MESH_THREADS")
    return max(1, int(v)) if v else min(8, _cpus())


def _numba_kernel():
    if "k" in _NB:
        return _NB["k"]
    try:
        import numba
    except ImportError:  # optional: NumPy kernel
        _NB["k"] = None
        return None
    from numba import njit, prange

    from coaria.rendering.numba_threads import quiet_tbb_warning
    quiet_tbb_warning()  # the one 'TBB too old' NumbaWarning (numba then uses omp)
    from coaria.numba_cache import cache_ok
    cache = cache_ok(check_kernel, __name__)  # False: no writable cache dir (compile per process)

    @njit(cache=cache, parallel=True, nogil=True)
    def cast(d, ol, Rt, node0, npad, tri0, lo, hi, v0, e1, e2, rmax, chunk,
             out_t, out_k, out_f):  # pragma: no cover - compiled
        n = d.shape[0]
        K = ol.shape[0]
        nch = (n + chunk - 1) // chunk
        for c in prange(nch):
            stack = np.empty(_STACK, np.int64)
            for i in range(c * chunk, min(n, (c + 1) * chunk)):
                best = rmax
                bk = -1
                bf = -1
                for k in range(K):
                    dx = Rt[k, 0, 0] * d[i, 0] + Rt[k, 0, 1] * d[i, 1] + Rt[k, 0, 2] * d[i, 2]
                    dy = Rt[k, 1, 0] * d[i, 0] + Rt[k, 1, 1] * d[i, 1] + Rt[k, 1, 2] * d[i, 2]
                    dz = Rt[k, 2, 0] * d[i, 0] + Rt[k, 2, 1] * d[i, 1] + Rt[k, 2, 2] * d[i, 2]
                    ox = ol[k, 0]
                    oy = ol[k, 1]
                    oz = ol[k, 2]
                    ix = 1.0 / (dx if abs(dx) >= _INV_EPS else _INV_EPS)
                    iy = 1.0 / (dy if abs(dy) >= _INV_EPS else _INV_EPS)
                    iz = 1.0 / (dz if abs(dz) >= _INV_EPS else _INV_EPS)
                    b0 = node0[k]
                    np_ = npad[k]
                    t0 = tri0[k]
                    sp = 1
                    stack[0] = 0
                    while sp > 0:
                        sp -= 1
                        nd = stack[sp]
                        g = b0 + nd
                        if lo[g, 0] > hi[g, 0]:
                            continue
                        a1 = (lo[g, 0] - ox) * ix
                        a2 = (hi[g, 0] - ox) * ix
                        tmin = min(a1, a2)
                        tmax = max(a1, a2)
                        a1 = (lo[g, 1] - oy) * iy
                        a2 = (hi[g, 1] - oy) * iy
                        tmin = max(tmin, min(a1, a2))
                        tmax = min(tmax, max(a1, a2))
                        a1 = (lo[g, 2] - oz) * iz
                        a2 = (hi[g, 2] - oz) * iz
                        tmin = max(tmin, min(a1, a2))
                        tmax = min(tmax, max(a1, a2))
                        if tmax < tmin or tmax < 0.0 or tmin > best:
                            continue
                        if nd >= np_ - 1:
                            f0 = t0 + (nd - (np_ - 1)) * LEAF
                            for f in range(f0, f0 + LEAF):
                                ex = e1[f, 0]
                                ey = e1[f, 1]
                                ez = e1[f, 2]
                                fx = e2[f, 0]
                                fy = e2[f, 1]
                                fz = e2[f, 2]
                                px = dy * fz - dz * fy
                                py = dz * fx - dx * fz
                                pz = dx * fy - dy * fx
                                det = ex * px + ey * py + ez * pz
                                if abs(det) < _DET_EPS:
                                    continue
                                inv = 1.0 / det
                                sx = ox - v0[f, 0]
                                sy = oy - v0[f, 1]
                                sz = oz - v0[f, 2]
                                u = (sx * px + sy * py + sz * pz) * inv
                                if u < -_BARY_EPS or u > 1.0 + _BARY_EPS:
                                    continue
                                qx = sy * ez - sz * ey
                                qy = sz * ex - sx * ez
                                qz = sx * ey - sy * ex
                                v = (dx * qx + dy * qy + dz * qz) * inv
                                if v < -_BARY_EPS or u + v > 1.0 + _BARY_EPS:
                                    continue
                                t = (fx * qx + fy * qy + fz * qz) * inv
                                if t >= 0.0 and t < best:
                                    best = t
                                    bk = k
                                    bf = f
                        else:
                            stack[sp] = 2 * nd + 2
                            stack[sp + 1] = 2 * nd + 1
                            sp += 2
                out_t[i] = best if bk >= 0 else np.inf
                out_k[i] = bk
                out_f[i] = bf

    _NB["k"] = (cast, numba)
    return _NB["k"]


def _mt(o, d, v0, e1, e2):
    """Two-sided Moller-Trumbore, vectorised: t (inf where no hit, or behind the origin)."""
    p = np.cross(d, e2)
    det = np.einsum("ij,ij->i", e1, p)
    ok = np.abs(det) >= _DET_EPS
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    s = o - v0
    u = np.einsum("ij,ij->i", s, p) * inv
    q = np.cross(s, e1)
    v = np.einsum("ij,ij->i", d, q) * inv
    t = np.einsum("ij,ij->i", e2, q) * inv
    ok &= (u >= -_BARY_EPS) & (u <= 1.0 + _BARY_EPS) & (v >= -_BARY_EPS) \
        & (u + v <= 1.0 + _BARY_EPS) & (t >= 0.0)
    return np.where(ok, t, np.inf)


def _cast_numpy(bank, d, ol, Rt, meshes, rmax):
    """Wavefront walk of the trees (same tests as the numba kernel)."""
    n = len(d)
    best = np.full(n, float(rmax))
    bk = np.full(n, -1, dtype=np.int64)
    bf = np.full(n, -1, dtype=np.int64)
    for k in range(len(ol)):
        m = int(meshes[k])
        b0, npad, t0 = int(bank.node0[m]), int(bank.npad[m]), int(bank.tri0[m])
        dl = d @ Rt[k].T
        inv = 1.0 / np.where(np.abs(dl) >= _INV_EPS, dl, _INV_EPS)
        o = ol[k]
        rays = np.arange(n)
        nodes = np.zeros(n, dtype=np.int64)
        for _ in range(int(bank.depth[m]) + 1):
            g = b0 + nodes
            lo, hi = bank.lo[g], bank.hi[g]
            a1 = (lo - o) * inv[rays]
            a2 = (hi - o) * inv[rays]
            tmin = np.minimum(a1, a2).max(axis=1)
            tmax = np.maximum(a1, a2).min(axis=1)
            keep = (lo[:, 0] <= hi[:, 0]) & (tmax >= tmin) & (tmax >= 0.0) \
                & (tmin <= best[rays])
            rays, nodes = rays[keep], nodes[keep]
            if len(rays) == 0:
                break
            if nodes[0] >= npad - 1:  # all at the leaf level (complete tree)
                break
            rays = np.repeat(rays, 2)
            nodes = (2 * np.repeat(nodes, 2) + 1) + np.tile([0, 1], len(nodes))
        if len(rays) == 0:
            continue
        f = (t0 + (nodes - (npad - 1)) * LEAF)[:, None] + np.arange(LEAF)[None]
        rr = np.repeat(rays, LEAF)
        f = f.reshape(-1)
        t = _mt(o, dl[rr], bank.v0[f], bank.e1[f], bank.e2[f])
        hit = t < best[rr]
        rr, f, t = rr[hit], f[hit], t[hit]
        if len(rr) == 0:
            continue
        tb = best.copy()
        np.minimum.at(tb, rr, t)
        win = t == tb[rr]
        rr, f = rr[win], f[win]
        # ties (an edge shared by two triangles): the lowest triangle index
        o2 = np.lexsort((f, rr))
        rr, f = rr[o2], f[o2]
        first = np.r_[True, rr[1:] != rr[:-1]]
        rr, f = rr[first], f[first]
        best = tb
        bk[rr] = k
        bf[rr] = f
    t = np.where(bk >= 0, best, np.inf)
    return t, bk, bf


def intersect_group(group: MeshGroup, origin, dirs, rmax: float, *, kernel: str | None = None):
    """(N,) distance to the nearest triangle of the group's instances along the unit world
    `dirs` (N, 3) from `origin` (inf: none within rmax), (N, 3) unit world normal there facing
    the ray (zero where none), (N,) int64 instance index (-1: none). `kernel`: "numba" /
    "numpy" (default: `kernel_name()`)."""
    o = np.asarray(origin, dtype=float).reshape(3)
    d = np.ascontiguousarray(np.asarray(dirs, dtype=float).reshape(-1, 3))
    n = len(d)
    bank = group.bank
    T = np.asarray(group.T, dtype=float).reshape(-1, 4, 4)
    meshes = np.asarray(group.mesh, dtype=np.int64).reshape(-1)
    if n == 0 or len(meshes) == 0:
        return np.full(n, np.inf), np.zeros((n, 3)), np.full(n, -1, dtype=np.int64)
    Rt = np.ascontiguousarray(np.transpose(T[:, :3, :3], (0, 2, 1)))
    ol = np.ascontiguousarray(np.einsum("kij,kj->ki", Rt, o[None] - T[:, :3, 3]))
    kern = kernel or kernel_name()
    nb = _numba_kernel() if kern == "numba" else None
    if kern == "numba" and nb is None:
        raise RuntimeError("numba kernel requested but numba cannot be imported")
    if nb is not None:
        cast, numba = nb
        out_t = np.empty(n)
        out_k = np.empty(n, dtype=np.int64)
        out_f = np.empty(n, dtype=np.int64)
        with kernel_lock(_KERNEL_LOCK):  # see coaria.rendering.numba_threads
            numba.set_num_threads(min(_threads(), numba.config.NUMBA_NUM_THREADS))
            cast(d, ol, Rt, np.ascontiguousarray(bank.node0[meshes]),
                 np.ascontiguousarray(bank.npad[meshes]), np.ascontiguousarray(bank.tri0[meshes]),
                 bank.lo, bank.hi, bank.v0, bank.e1, bank.e2, float(rmax), 64,
                 out_t, out_k, out_f)
        t, k, f = out_t, out_k, out_f
    else:
        t, k, f = _cast_numpy(bank, d, ol, Rt, meshes, rmax)
    nrm = np.zeros((n, 3))
    hit = np.flatnonzero(k >= 0)
    if len(hit):
        nl = bank.normals(f[hit])
        nw = np.einsum("pij,pj->pi", T[k[hit], :3, :3], nl)
        s = np.sign(np.einsum("ij,ij->i", nw, d[hit]))
        nrm[hit] = -np.where(s == 0, 1.0, s)[:, None] * nw  # facing the ray
    return t, nrm, k


# ---------------------------------------------------------------------------- URDF visuals
def box_triangles(size) -> np.ndarray:
    """(12, 3, 3) triangles of a box of full `size` centred at the origin."""
    h = np.asarray(size, dtype=float) / 2
    v = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * h
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
         (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return v[np.array(f)]


def cylinder_triangles(radius: float, length: float, sections: int = 32) -> np.ndarray:
    """Triangles of a closed cylinder along z centred at the origin."""
    a = 2 * np.pi * np.arange(sections) / sections
    ring = np.stack([radius * np.cos(a), radius * np.sin(a)], axis=1)
    b = np.c_[ring, np.full(sections, -length / 2)]
    t = np.c_[ring, np.full(sections, length / 2)]
    j = np.roll(np.arange(sections), -1)
    i = np.arange(sections)
    cb, ct = np.array([0, 0, -length / 2]), np.array([0, 0, length / 2])
    side = np.concatenate([np.stack([b[i], b[j], t[j]], 1), np.stack([b[i], t[j], t[i]], 1)])
    caps = np.concatenate([np.stack([np.broadcast_to(cb, b.shape), b[j], b[i]], 1),
                           np.stack([np.broadcast_to(ct, t.shape), t[i], t[j]], 1)])
    return np.concatenate([side, caps])


def sphere_triangles(radius: float, n_lat: int = 12, n_lon: int = 24) -> np.ndarray:
    """Triangles of a UV sphere centred at the origin."""
    th = np.linspace(0, np.pi, n_lat + 1)
    ph = 2 * np.pi * np.arange(n_lon) / n_lon
    P = radius * np.stack([np.sin(th)[:, None] * np.cos(ph)[None],
                           np.sin(th)[:, None] * np.sin(ph)[None],
                           np.broadcast_to(np.cos(th)[:, None], (n_lat + 1, n_lon))], axis=-1)
    out = []
    for a in range(n_lat):
        for b in range(n_lon):
            c = (b + 1) % n_lon
            out += [(P[a, b], P[a + 1, b], P[a + 1, c]), (P[a, b], P[a + 1, c], P[a, c])]
    t = np.asarray(out)
    area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
    return t[area > 1e-12]


class LinkMeshes:
    """The visual meshes of the links of a URDF (module doc) and their world poses. `prefix`:
    debug name prefix ("link:" for the own machine, e.g. "truck:" for a parked truck).
    `triangles`: triangle count per link; `skipped`: (link, reason) of unreadable meshes."""

    def __init__(self, urdf: str | Path, *, links: tuple[str, ...] | None = None,
                 exclude: tuple[str, ...] = (), prefix: str = "link:",
                 mesh_dir: Path | None = None, warm_up: bool = True) -> None:
        from coaria.rendering.lidar_objects import _origin_T, _read_mesh_triangles, urdf_joints
        is_text = str(urdf).lstrip().startswith("<")
        text = str(urdf) if is_text else Path(urdf).read_text()
        base = Path(mesh_dir) if mesh_dir is not None else (
            Path.cwd() if is_text else Path(urdf).resolve().parent)
        root = ET.fromstring(text)
        self.joints, self.parent_joint = urdf_joints(root)
        self.skipped: list[tuple[str, str]] = []
        names, tris = [], []
        for lk in root.findall("link"):
            name = lk.get("name")
            if (links is not None and name not in links) or name in exclude:
                continue
            parts = []
            for vis in lk.findall("visual"):
                g = vis.find("geometry")
                if g is None or len(g) == 0:
                    continue
                Tv = _origin_T(vis)
                geo = g[0]
                if geo.tag == "box":
                    t = box_triangles([float(v) for v in geo.get("size").split()])
                elif geo.tag == "cylinder":
                    t = cylinder_triangles(float(geo.get("radius")), float(geo.get("length")))
                elif geo.tag == "sphere":
                    t = sphere_triangles(float(geo.get("radius")))
                elif geo.tag == "mesh":
                    fn = geo.get("filename", "")
                    if fn.startswith("package://"):
                        self.skipped.append((name, f"unresolved {fn}"))
                        continue
                    p = Path(fn.removeprefix("file://"))
                    if not p.is_absolute():
                        p = base / p
                    try:
                        t = _read_mesh_triangles(p)
                    except (OSError, ValueError) as e:
                        self.skipped.append((name, f"{type(e).__name__}: {e}"))
                        continue
                    t = t * np.array([float(v) for v in geo.get("scale", "1 1 1").split()])
                else:
                    continue
                parts.append(t @ Tv[:3, :3].T + Tv[:3, 3])
            if parts:
                names.append(name)
                tris.append(np.concatenate(parts))
        self.links = tuple(names)
        self.triangles = {n: len(t) for n, t in zip(names, tris, strict=True)}
        self.bank = MeshBank(tris)
        self.names = tuple(f"{prefix}{n}" for n in names)
        self._mesh = np.arange(len(names), dtype=np.int64)
        if warm_up:
            self.bank.warm_up()

    def __len__(self) -> int:
        return len(self.links)

    @property
    def n_triangles(self) -> int:
        return self.bank.n_faces

    def link_poses(self, q: Mapping[str, float], base_T: np.ndarray) -> dict[str, np.ndarray]:
        from coaria.rendering.lidar_objects import urdf_link_poses
        return urdf_link_poses(self.joints, self.parent_joint, self.links, q, base_T,
                               continuous=True)

    def world(self, q: Mapping[str, float] | None = None, base_T: np.ndarray | None = None,
              *, link_T: Callable[[str], np.ndarray] | Mapping[str, np.ndarray] | None = None
              ) -> MeshGroup:
        """The link meshes in the world: from joint values `q` and the root pose `base_T`, or
        from the world pose of each link (`link_T`, by link name)."""
        if link_T is None:
            poses = self.link_poses(q or {}, np.eye(4) if base_T is None else base_T)
        else:
            get = link_T.__getitem__ if isinstance(link_T, Mapping) else link_T
            poses = {lk: np.asarray(get(lk), dtype=float).reshape(4, 4) for lk in self.links}
        T = np.array([poses[lk] for lk in self.links]).reshape(-1, 4, 4)
        return MeshGroup(self.bank, self._mesh, T, self.names)


def static_mesh(triangles: np.ndarray, T: np.ndarray | None = None, name: str = "mesh",
                warm_up: bool = True) -> MeshGroup:
    """One mesh (F, 3, 3) in a frame of world pose `T` (None: world), e.g. a parked truck's
    display mesh."""
    bank = MeshBank([np.asarray(triangles, dtype=float)])
    if warm_up:
        bank.warm_up()
    T = np.eye(4) if T is None else np.asarray(T, dtype=float).reshape(4, 4)
    return MeshGroup(bank, np.zeros(1, dtype=np.int64), T[None].copy(), (name,))


__all__ = [
    "LEAF",
    "LinkMeshes",
    "MeshBank",
    "MeshGroup",
    "box_triangles",
    "check_kernel",
    "cylinder_triangles",
    "intersect_group",
    "kernel_name",
    "sphere_triangles",
    "static_mesh",
]
