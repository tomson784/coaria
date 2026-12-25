"""Per-tool interaction state on a terrain shared by several tools. No Genesis import."""
from __future__ import annotations

from coaria.terrain.heightfield import HeightfieldTerrain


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

    def swap_in(self, t: HeightfieldTerrain) -> None:
        t.payload_volume = self.payload_volume
        t.depth_filtered = self.depth_filtered
        t.surcharge_filtered = self.surcharge_filtered
        t.blocked = self.blocked
        t.sweep_dir = self.sweep_dir
        t.blade_v = self.blade_v
        t.shove_hold = self.shove_hold
        t.shove_blocked = self.shove_blocked

    def swap_out(self, t: HeightfieldTerrain) -> None:
        self.payload_volume = t.payload_volume
        self.depth_filtered = t.depth_filtered
        self.surcharge_filtered = t.surcharge_filtered
        self.blocked = t.blocked
        self.sweep_dir = getattr(t, "sweep_dir", None)
        self.blade_v = getattr(t, "blade_v", None)
        self.shove_hold = getattr(t, "shove_hold", False)
        self.shove_blocked = getattr(t, "shove_blocked", None)
        t.payload_volume = 0.0
        t.blocked = None
        t.sweep_dir = None
        t.blade_v = None
        t.shove_hold = False
        t.shove_blocked = None
