"""What a scene host may expect of the object that owns ONE machine (typing only).

A unit owns the pose, the joints, the command targets, the simulated body and the tool pose of its
machine. The host owns the rest: terrain, relax schedule, grain pool, particle patch, bed load,
sensors, `scene.step` and the clock. A unit gets the terrain as an argument and never keeps it.

`MachineUnit` is the shape of every unit class; `ToolUnit`, `BodyUnit` and `SyncedUnit` add to it.
A class has the methods of the protocols it meets and no other method of this module. It may have
attributes of a protocol it does not meet. Both are listed per class in tests/test_machine_unit.py.
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Any, Protocol

import numpy as np

if TYPE_CHECKING:
    from coaria.terrain.heightfield import HeightfieldTerrain, StepReport


class MachineUnit(Protocol):
    """Every unit class."""

    spec: Any  # machine description
    kin: Any  # URDFKinematics
    tool_geometry: Any  # None: no tool (dump truck)

    def reset(self, terrain: HeightfieldTerrain) -> None:
        """Commands, targets and pose of a new episode."""

    def base_T(self) -> np.ndarray:
        """4x4 world pose of the base link."""

    def link_T(self, link: str) -> np.ndarray:
        """4x4 world pose of a link."""

    def tool_T(self) -> np.ndarray | None:
        """4x4 world pose of the tool link, None without a tool."""


class ToolUnit(MachineUnit, Protocol):
    """Runs its own tool on the terrain."""

    q: dict[str, float]  # joints by URDF name
    v: float  # travel speed
    edge: np.ndarray  # cutting edge (world) of the last tracked tool pose
    last: StepReport | None  # last terrain interaction

    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Command -> motion or actuator targets, and the tool on the terrain."""


class BodyUnit(MachineUnit, Protocol):
    """Has a simulated body in the scene."""

    def post_build(self) -> None:
        """Bind the built entities."""

    def support(self, terrain: HeightfieldTerrain) -> None:
        """Move the wheel boxes / track plates onto the terrain."""


class SyncedUnit(ToolUnit, BodyUnit, Protocol):
    """Keeps the state read after the scene step."""

    def sync(self) -> None:
        """Read the body after `scene.step`."""

    def summary(self) -> dict:
        """Body statistics for the run report."""
