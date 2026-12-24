"""Pose and intrinsics of a body-fixed camera (robot "ego" camera; pure NumPy).

`ego_pose` turns the parent-frame pose and the static mount (coaria.robots.camera_mounts)
into (position, look-at, up) for a renderer. The up vector is the camera's own up, so the
image rolls and pitches with the machine body (unlike the world-up presets). Using pos /
look-at / up avoids depending on a renderer's camera-transform convention.

Optical frame (REP-103 `*_optical`): z forward, x right, y down. `R_BODY_OPTICAL` maps
optical coordinates to the camera body frame (x forward, y left, z up).
"""
from __future__ import annotations

import numpy as np

from coaria.robots.camera_mounts import CameraMount
from coaria.robots.kinematics import rpy_matrix

R_BODY_OPTICAL = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]])


def mount_T(m: CameraMount) -> np.ndarray:
    """4x4 camera body frame (x forward, y left, z up) in the parent frame."""
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*np.radians(np.asarray(m.rpy_deg, float)))
    T[:3, 3] = np.asarray(m.xyz, float)
    return T


def optical_T(m: CameraMount) -> np.ndarray:
    """4x4 optical frame (`camera_ego_optical`: z forward, x right, y down) in the parent
    frame: the static extrinsic a real machine would calibrate."""
    T = mount_T(m)
    T[:3, :3] = T[:3, :3] @ R_BODY_OPTICAL
    return T


def ego_pose(T_parent: np.ndarray, m: CameraMount) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(position, look-at, up) in the world from the parent-frame world pose (4x4)."""
    T = np.asarray(T_parent, float) @ mount_T(m)
    pos = T[:3, 3].copy()
    return pos, pos + T[:3, 0], T[:3, 2].copy()


def pinhole_K(vfov_deg: float, res: tuple[int, int]) -> np.ndarray:
    """3x3 pinhole intrinsics of an undistorted image `res` = (width, height) with vertical
    field of view `vfov_deg` (square pixels, principal point at the image centre)."""
    w, h = int(res[0]), int(res[1])
    f = 0.5 * h / np.tan(0.5 * np.radians(vfov_deg))
    return np.array([[f, 0.0, 0.5 * w], [0.0, f, 0.5 * h], [0.0, 0.0, 1.0]])
