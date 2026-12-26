"""One tool on the T0 terrain, the same step for every machine: cutting edge, pose and edge
velocity of the tool (`tool_edge`, `tool_pose`), its terrain interaction (`tool_step`) and its
state on a terrain shared by several tools (`_ToolSlot`). No Genesis import.

The caller keeps the edge of its last tracked pose (`prev_edge`) and decides when it restarts
from None, and it applies the reaction in the returned StepReport itself."""
from __future__ import annotations

import numpy as np

from coaria.terrain.heightfield import BucketGeometry, BucketPose, HeightfieldTerrain, StepReport

LOCAL_RELAX_HALF = 3.0  # m, half width of the window relaxed around the edge after a change


class _ToolSlot:
    """Per-tool interaction state of a shared HeightfieldTerrain (payload, filters, blocking)."""

    def __init__(self) -> None:
        self.payload_volume = 0.0
        self.depth_filtered = 0.0
        self.surcharge_filtered = 0.0
        self.blocked = None
        self.sweep_dir = None  # HeightfieldTerrain.sweep_dir (the bucket's last motion)
        self.blade_v = None  # HeightfieldTerrain.blade_v (a blade's low-passed velocity)
        self.shove_hold = False  # HeightfieldTerrain.shove_hold
        self.shove_blocked = None  # HeightfieldTerrain.shove_blocked
        self.resistance_state = None  # HeightfieldTerrain.resistance_state (of its model)
        self.last_resistance = None  # HeightfieldTerrain.last_resistance (logs)

    def swap_in(self, t: HeightfieldTerrain) -> None:
        t.payload_volume = self.payload_volume
        t.depth_filtered = self.depth_filtered
        t.surcharge_filtered = self.surcharge_filtered
        t.blocked = self.blocked
        t.sweep_dir = self.sweep_dir
        t.blade_v = self.blade_v
        t.shove_hold = self.shove_hold
        t.shove_blocked = self.shove_blocked
        t.resistance_state = self.resistance_state
        t.last_resistance = self.last_resistance

    def swap_out(self, t: HeightfieldTerrain) -> None:
        self.payload_volume = t.payload_volume
        self.depth_filtered = t.depth_filtered
        self.surcharge_filtered = t.surcharge_filtered
        self.blocked = t.blocked
        self.sweep_dir = getattr(t, "sweep_dir", None)
        self.blade_v = getattr(t, "blade_v", None)
        self.shove_hold = getattr(t, "shove_hold", False)
        self.shove_blocked = getattr(t, "shove_blocked", None)
        self.resistance_state = getattr(t, "resistance_state", None)
        self.last_resistance = getattr(t, "last_resistance", None)
        t.payload_volume = 0.0
        t.blocked = None
        t.sweep_dir = None
        t.blade_v = None
        t.shove_hold = False
        t.shove_blocked = None
        t.resistance_state = None  # last_resistance stays readable until the next tool


def tool_edge(geom: BucketGeometry, origin: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    """Middle of the cutting edge (world) of a tool link at `origin` / `rotation`."""
    return origin + rotation @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])


def tool_pose(geom: BucketGeometry, origin: np.ndarray, rotation: np.ndarray,
              prev_edge: np.ndarray | None, dt: float) -> tuple[BucketPose, np.ndarray]:
    """(pose, edge) of a tool link at `origin` / `rotation` (world; link axes = columns).

    `edge` is the middle of the cutting edge; the pose's velocity is its change since
    `prev_edge` over `dt`, 0 without one (`prev_edge` None)."""
    edge = tool_edge(geom, origin, rotation)
    vel = np.zeros(3) if prev_edge is None else (edge - prev_edge) / dt
    return BucketPose(origin, rotation, vel), edge


def tool_step(terrain: HeightfieldTerrain, geom: BucketGeometry, pose: BucketPose,
              edge: np.ndarray, dt: float, slot: _ToolSlot | None = None) -> StepReport:
    """One tick of a tool on the terrain: cut / fill / spill, then, if that moved material, the
    slopes around `edge` back to the angle of repose.

    `slot`: this tool's state on a shared terrain, swapped in for the call only. None: the
    terrain already holds this tool's state (its only tool, or the caller swapped it in)."""
    if slot is not None:
        slot.swap_in(terrain)
    rep = terrain.interact(geom, pose, dt)
    if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
        terrain.relax_local(edge, half=LOCAL_RELAX_HALF)
    if slot is not None:
        slot.swap_out(terrain)
    return rep


def lift_tool(terrain: HeightfieldTerrain) -> None:
    """A tick without T0 interaction of the tool whose state the terrain holds: it occupies no
    cells for the relaxation, and a blade's velocity low-pass and the state of the resistance model
    restart when it is back. Its payload, `depth_filtered`, `surcharge_filtered` and last sweep
    direction stay."""
    terrain.blocked, terrain.shove_blocked, terrain.shove_hold = None, None, False
    terrain.blade_v = None
    terrain.resistance_state, terrain.last_resistance = None, None
