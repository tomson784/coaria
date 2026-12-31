"""Provisional command and state types of the site scene (`run_site.py`, `run_fleet.py`).

- `SiteDriveCommand`: travel speed, yaw rate and work-joint rates by role.
- `SiteJointCommand`: joint-level values by joint name (`coaria.backends.site_joint`).
- `SiteState`: what the site scripts read.

These types are NOT the agreed Action/Observation contract, and they are not the machine-level
`coaria.core.machine.MachineCommand` either. `coaria.backends.genesis_site` takes and returns them;
the site policies build them without importing a backend.

Pure Python, stdlib only (no NumPy, simulator or ROS imports): the core CI job imports it.
"""
from __future__ import annotations

from dataclasses import dataclass, field

__all__ = ["SiteDriveCommand", "SiteJointCommand", "SiteState"]


@dataclass
class SiteDriveCommand:
    """Provisional site-machine command (not the agreed contract)."""
    v: float = 0.0  # m/s, forward positive
    yaw_rate: float = 0.0  # rad/s, left positive
    joint_rates: dict = field(default_factory=dict)  # role -> rad/s
    conveyor_on: bool = False


@dataclass
class SiteJointCommand:
    """Joint-level site command (provisional): angular velocity (rad/s) per
    joint name of `coaria.backends.site_joint.site_joint_schema` (the work joints by their URDF
    names, the wheels / track drives). Missing names are 0. A custom machine: the
    value of each work joint is read by its drive mode (position rad / m, velocity rad/s,
    torque N m; `rates` keeps its name). The physical machine takes the wheel
    / track speeds as they are (no yaw-rate feedback); the kinematic machine turns them into
    travel speed and yaw rate (skid steering, `site_joint.drive_layout`) under its own limits
    and ramps."""
    rates: dict = field(default_factory=dict)  # joint name -> rad/s
    conveyor_on: bool = False  # not a joint (the site conveyor scenes); off by default
    # no valid command (expired / none yet). Position and torque joints of a custom
    # machine hold where they are (velocity joints: their rate 0 in `rates` is the hold)
    hold: bool = False
    # position and torque joints to hold although the command is valid: it does not act on them
    # yet (`coaria.core.joint_response`)
    held: frozenset[str] = frozenset()


@dataclass
class SiteState:
    """Machine-level state for the site scripts: time, base pose (without roll), travel speed, joint angles.
    All IDEAL simulator values (privileged, sim-only): the pose is the exact base
    pose, not a GNSS fix (no noise, latency or antenna offset), and the speed and joint angles
    are exact. No terrain / payload ground truth."""
    t: float
    x: float
    y: float
    yaw: float
    v: float
    joints: dict
    conveyor_on: bool = False
    z: float = 0.0  # m, of the base
    pitch: float = 0.0  # rad, nose up
