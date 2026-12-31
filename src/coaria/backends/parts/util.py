"""Small helpers shared by the backend modules: Genesis tensor to NumPy, rotations (Genesis
quaternion order wxyz), atomic file writes and the debug-marker display workaround.

Genesis is imported only inside `_disable_marker_xray`.
"""
from __future__ import annotations

import os
from functools import lru_cache
from pathlib import Path

import numpy as np


def _quat_to_R(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)  # Genesis quaternion order: wxyz
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _R_to_quat(R: np.ndarray) -> np.ndarray:
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    return np.asarray(q)


def _rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _np(t) -> np.ndarray:
    return t.detach().cpu().numpy() if hasattr(t, "detach") else np.asarray(t)


@lru_cache(maxsize=1024)
def _dof_range(idx: tuple[int, ...]) -> tuple[slice | list[int], list[int] | None]:
    """The dofs `idx` as a slice (evenly spaced dofs, in any order), and the order that sorts the
    values to it (None: as they are). Other dofs stay a list."""
    order = sorted(range(len(idx)), key=idx.__getitem__)
    s = [idx[k] for k in order]
    step = s[1] - s[0] if len(s) > 1 else 1
    if not s or step < 1 or s != list(range(s[0], s[0] + step * len(s), step)):
        return list(idx), None
    return slice(s[0], s[-1] + 1, step), None if order == list(range(len(s))) else order


def write_dofs(write, idx, *values) -> None:
    """`write(*values, idx)` for a dof setter of a Genesis entity (`control_dofs_velocity`, ...),
    `values`: one array per argument in the order of `idx`. The dofs are handed over as a slice
    where they are evenly spaced: Genesis writes a slice several times faster than a list, and
    the values are the same."""
    where, order = _dof_range(tuple(int(i) for i in idx))
    if order is not None:
        values = [np.asarray(v)[order] for v in values]
    write(*values, where)


def place_fixed_links(solver, links, pos, quat) -> None:
    """World poses of the few fixed base links `links` (support boxes): `pos` (n, 3), `quat`
    (n, 4) wxyz. One link at a time: for a single link Genesis writes its buffers in place, for
    an array of links it launches a kernel, which takes longer for a few links."""
    for i, p, q in zip(links, pos, quat, strict=True):
        solver.set_base_links_pos(p, int(i))
        solver.set_base_links_quat(q, int(i))


def _disable_marker_xray() -> None:
    """Display workaround (verified on genesis-world 1.5.0): debug cameras draw debug meshes that
    are hidden behind real geometry as translucent "x-ray" ghosts, which made the terrain appear
    on top of the vehicle. Terrain/payload/scenery are debug meshes here, so the ghost pass is
    disabled. Rendering only; physics unaffected."""
    try:
        from genesis.ext.pyrender import renderer as _r
        _r.Renderer._marker_xray_pass = lambda *a, **k: None
    except (ImportError, AttributeError):  # other Genesis versions: keep default behaviour
        pass


def _write_atomic(path: Path, text: str) -> None:
    """Write `text` to `path` unless it already holds it; via a temporary file and rename, so
    concurrent readers see either the old or the new file, never a partial one."""
    if path.exists() and path.read_text(encoding="utf-8") == text:
        return
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)
