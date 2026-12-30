"""How well wheels and tracks grip the ground (`ground_grip` of the simulator configurations):
"fixed" is one friction value per machine; "soil" takes it from the soil under each wheel
(`GripValues` of the material: firm ground and loose soil)."""
from __future__ import annotations

from typing import Any

import numpy as np

from coaria.core.naming import check_ground_grip
from coaria.terrain.heightfield import MATERIALS, GripValues, HeightfieldTerrain, Material

LOOSE_LAYER = 0.03  # m: thinner loose soil on firm ground does not count
PATCH = 0.15  # m, half the side of the square under a wheel or roller that is looked at


def scene_grip(material: Material, ground_grip: str) -> GripValues | None:
    """The values of a scene with `ground_grip`, None with "fixed". ValueError if the material has
    none."""
    check_ground_grip(ground_grip)
    if ground_grip == "fixed":
        return None
    if material.grip is None:
        have = ", ".join(n for n, m in MATERIALS.items() if m.grip is not None)
        raise ValueError(f"material {material.name!r} has no grip values for ground_grip 'soil' "
                         f"(materials with them: {have})")
    return material.grip


def loose_share(t: HeightfieldTerrain, x: np.ndarray, y: np.ndarray, half: float = PATCH
                ) -> np.ndarray:
    """Share (0 to 1) of the ground around each point (x, y) that is loose soil: 3 x 3 samples of a
    square with the half side `half`. Outside the terrain the ground is firm."""
    d = np.array([-half, 0.0, half])
    X = np.asarray(x, float)[:, None, None] + d[None, :, None]
    Y = np.asarray(y, float)[:, None, None] + d[None, None, :]
    i = np.floor((X - t.x0) / t.cell).astype(int)
    j = np.floor((Y - t.y0) / t.cell).astype(int)
    i, j = np.broadcast_arrays(i, j)
    ok = (i >= 0) & (i < t.nx) & (j >= 0) & (j < t.ny)
    i, j = np.where(ok, i, 0), np.where(ok, j, 0)
    under = t.base if t.firm is None else t.firm
    return (ok & (t.height[i, j] - under[i, j] > LOOSE_LAYER)).mean(axis=(1, 2))


def grip_report(values: GripValues | None, slip: dict[str, dict[str, float]]
                ) -> dict[str, Any] | None:
    """What a run records about the grip, None with "fixed". `slip`: by machine name."""
    if values is None:
        return None
    return {"tire": {"firm": values.tire_firm, "loose": values.tire_loose},
            "track": {"firm": values.track_firm, "loose": values.track_loose}, "machines": slip}


__all__ = ["LOOSE_LAYER", "PATCH", "grip_report", "loose_share", "scene_grip"]
