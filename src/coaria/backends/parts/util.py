"""Small helpers shared by the backend modules: Genesis tensor to NumPy, rotations (Genesis
quaternion order wxyz), atomic file writes and the debug-marker display workaround.

Genesis is imported only inside `_disable_marker_xray`.
"""
from __future__ import annotations

import os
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
