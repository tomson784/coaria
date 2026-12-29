"""Joint-level commands for a simulated machine (provisional).

The simulator side takes one angular velocity per driven joint, wheels included
(`coaria.core.machine.joint_rate_schema`, e.g. `cad_wl_joints/0.1`). What arrives over ROS 2
is the developer's own signal: the final command of their machine's embedded system (ECU
signals, CAN values, digital levels, or the joint commands themselves). A converter turns that
signal into the joint command, on the simulator side, before Genesis:

    ROS 2 topic (developer's signal, `converter.schema`)
        -> JointCommandConverter.convert   <- the part a developer replaces
        -> joint command (`converter.joint_schema`) -> Genesis (wheels, articulation, boom, ...)

`ConvertingBackend` hosts a converter in front of a backend in control mode "joint",
`ConvertingScene` in front of machines of a scene; the ROS 2 SIM bridges build them with
`--joint-converter`. Samples: `IdentityConverter` (the topic
carries the joint command itself) and `samples.wheel_loader_drive.WheelLoaderDriveSample`
(vehicle speed and joint rates -> wheel spin and joint rates).

Pure Python: no simulator, ROS or NumPy import.
"""
from __future__ import annotations

from .converter import (
    CONVERTERS,
    ConvertingBackend,
    ConvertingScene,
    IdentityConverter,
    JointCommandConverter,
    MachineInfo,
    load_converter,
    wheel_loader_info,
)

__all__ = ["CONVERTERS", "ConvertingBackend", "ConvertingScene", "IdentityConverter",
           "JointCommandConverter", "MachineInfo", "load_converter", "wheel_loader_info"]
