"""Standard-message teleop sample, ROS-free part (docs/ros2.md §19).

`simple_teleop.py` (rclpy) relays two standard topics to the SIM bridge's `MachineCommand`:

- `cmd_vel` (geometry_msgs/Twist): `linear.x` travel speed (m/s, forward positive) and
  `angular.z` (rad/s, left positive): the yaw rate of a skid-steered machine (crawlers, the
  6-wheel truck), the articulation rate of the articulated wheel loader (its steering joint; a
  yaw-rate loop around it is the developer's controller, not this sample's).
- `joint_cmd` (sensor_msgs/JointState): `name` + `velocity` (rad/s) of work joints, by URDF
  joint name (e.g. `boom_joint`) or by the converter's channel name (e.g. `boom_rate`).

This module holds what does not need ROS: the converter the bridge runs for a model (so the
relay knows the channel names and ranges the bridge accepts), the mapping of Twist /
JointState onto those channels, per-channel timeouts and clamping. The bridge rejects
out-of-range commands (it never clamps); this sample clamps instead, so that a too-large
`ros2 topic pub` value still moves the machine at its limit, and reports what it clamped.

Pure Python (+ the machine descriptions the converters read); no rclpy, no Genesis.
"""
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field

from coaria.core.machine import MachineSchema
from coaria.joint_io import JointCommandConverter, MachineInfo, load_converter

# the bridge's joint converter per model (all CAD machines as peers)
DEFAULT_CONVERTERS = {
    "cad_wl": "sample_wl_drive",
    "cad_backhoe": "sample_skid_drive",
    "cad_backhoe20": "sample_skid_drive",
    "cad_dozer": "sample_skid_drive",
    "cad_truck": "sample_skid_drive",
}
# topic namespace per model (`--machine` of the bridge; as in docs/ros2.md §16.6)
DEFAULT_NAMESPACES = {
    "cad_wl": "wheel_loader",
    "cad_backhoe": "backhoe",
    "cad_backhoe20": "backhoe",
    "cad_dozer": "dozer",
    "cad_truck": "truck",
}
MODELS = tuple(DEFAULT_CONVERTERS)
# sample_wl_drive names its work-joint channels by role, in MachineInfo.work_joints order
WL_SAMPLE_JOINT_CHANNELS = ("articulation_rate", "boom_rate", "bucket_rate")


def _is_package(model: str) -> bool:
    from coaria.machines.package import find
    return model not in MODELS and find(model) is not None


def default_converter(model: str) -> str:
    """The bridge's converter for `model`: `DEFAULT_CONVERTERS`; a machine package: "package"
    (the converter of its manifest, identity without one)."""
    if model in DEFAULT_CONVERTERS:
        return DEFAULT_CONVERTERS[model]
    if _is_package(model):  # as scripts/ros2_simple_teleop.sh starts the bridge
        return "package"
    raise ValueError(f"unknown model {model!r} (choose from {', '.join(MODELS)}, or a machine "
                     "package on COARIA_MACHINE_PATH)")


def default_namespace(model: str) -> str:
    """Topic namespace: `DEFAULT_NAMESPACES`; a machine package: its name."""
    if model in DEFAULT_NAMESPACES:
        return DEFAULT_NAMESPACES[model]
    default_converter(model)  # raises for an unknown model
    return model


def machine_info(model: str) -> MachineInfo:
    """The `MachineInfo` the bridge gives the converter for `model`, built from the machine
    descriptions alone (no simulator): same joint schema, joint names, wheel radius, sides."""
    from coaria.machines.package import kind_of
    if model == "cad_wl" or (model not in MODELS and kind_of(model) == "wheel_loader"):
        from coaria.backends.genesis_wl import GenesisWLConfig, joint_schema, model_config
        from coaria.robots.wheel_loader import MODELS as WL_MODELS
        spec = WL_MODELS[model]
        return MachineInfo(model, joint_schema(spec, model_config(GenesisWLConfig(model=model))),
                           (spec.steer_joint, spec.boom_joint, spec.bucket_joint),
                           tuple(spec.wheel_joints), float(spec.wheel_radius))
    if model in MODELS or _is_package(model):
        from coaria.backends.site_joint import machine_info_of
        return machine_info_of(model)
    raise ValueError(f"unknown model {model!r} (choose from {', '.join(MODELS)}, or a machine "
                     "package on COARIA_MACHINE_PATH)")


def teleop_converter(model: str, converter: str = "") -> tuple[JointCommandConverter,
                                                                MachineInfo]:
    """The converter the bridge runs with `--joint-converter <converter>` (default: the
    model's sample) and the MachineInfo it was built from."""
    info = machine_info(model)
    return load_converter(converter or default_converter(model), info), info


@dataclass(frozen=True)
class ChannelMap:
    """Where the standard inputs go in the converter schema (channel names)."""
    linear: str | None  # Twist linear.x
    angular: str | None  # Twist angular.z
    joints: dict[str, str] = field(default_factory=dict)  # JointState name -> channel


def channel_map(schema: MachineSchema, info: MachineInfo) -> ChannelMap:
    """Read the mapping from the schema: `vehicle_speed` <- linear.x; `yaw_rate` (or, without
    one, `articulation_rate`) <- angular.z; per joint `<joint>_rate` or the joint name itself
    (`identity`) <- JointState velocity. Every channel name is accepted in JointState too."""
    names = [c.name for c in schema.inputs]
    linear = "vehicle_speed" if "vehicle_speed" in names else None
    angular = next((n for n in ("yaw_rate", "articulation_rate") if n in names), None)
    joints: dict[str, str] = {}
    for j in (*info.work_joints, *info.wheel_joints):
        for cand in (f"{j}_rate", j):
            if cand in names:
                joints[j] = cand
                break
    if schema.machine == "sample_wl_drive" and len(info.work_joints) == 3:
        joints.update(zip(info.work_joints, WL_SAMPLE_JOINT_CHANNELS, strict=True))
    for n in names:
        joints.setdefault(n, n)
    return ChannelMap(linear, angular, joints)


@dataclass(frozen=True)
class Update:
    """What an input message did: channels set, names not known, values not usable."""
    channels: tuple[str, ...] = ()
    unknown: tuple[str, ...] = ()
    invalid: tuple[str, ...] = ()


class TeleopMixer:
    """Latest value per channel with its receive time (monotonic seconds, the caller's clock).

    `values(now)` gives the full command in schema input order: a channel not refreshed for
    `timeout_s` takes its neutral value (0: wheels stopped, joints held), so stopping
    `ros2 topic pub` stops the machine. Values outside a channel's range are clamped to it and
    reported (`clamped`)."""

    def __init__(self, schema: MachineSchema, cmap: ChannelMap, timeout_s: float = 0.5) -> None:
        if not (timeout_s > 0 and math.isfinite(timeout_s)):
            raise ValueError("timeout_s must be positive")
        self.schema, self.cmap, self.timeout_s = schema, cmap, float(timeout_s)
        self._spec = {c.name: c for c in schema.inputs}
        self._latest: dict[str, tuple[float, float]] = {}  # channel -> (value, receive time)

    def _set(self, channel: str, value: float, now: float) -> bool:
        if not math.isfinite(value):
            return False
        self._latest[channel] = (float(value), float(now))
        return True

    def on_twist(self, linear_x: float, angular_z: float, now: float) -> Update:
        set_, invalid, unknown = [], [], []
        for ch, v, label in ((self.cmap.linear, linear_x, "linear.x"),
                             (self.cmap.angular, angular_z, "angular.z")):
            if ch is None:
                if v != 0.0:
                    unknown.append(label)  # this schema has no such channel
            elif self._set(ch, v, now):
                set_.append(ch)
            else:
                invalid.append(label)
        return Update(tuple(set_), tuple(unknown), tuple(invalid))

    def on_joint_state(self, names: Sequence[str], velocities: Sequence[float],
                       now: float) -> Update:
        if len(velocities) != len(names):
            # JointState without velocity (or a length mismatch): nothing is applied
            return Update(invalid=tuple(names))
        set_, unknown, invalid = [], [], []
        for n, v in zip(names, velocities, strict=True):
            ch = self.cmap.joints.get(n)
            if ch is None:
                unknown.append(n)
            elif self._set(ch, v, now):
                set_.append(ch)
            else:
                invalid.append(n)
        return Update(tuple(set_), tuple(unknown), tuple(invalid))

    def active(self, now: float) -> tuple[str, ...]:
        """Channels with a fresh (not timed-out) value."""
        return tuple(ch for ch, (_, t) in self._latest.items() if now - t < self.timeout_s)

    def values(self, now: float) -> tuple[tuple[float, ...], tuple[str, ...]]:
        """(values in schema input order, names of the channels clamped to their range)."""
        out, clamped = [], []
        for c in self.schema.inputs:
            v, t = self._latest.get(c.name, (c.neutral, -math.inf))
            if now - t >= self.timeout_s:
                v = c.neutral
            if c.discrete is not None:  # nearest allowed value (none in the shipped samples)
                v2 = min(c.discrete, key=lambda d: abs(d - v))
            else:
                v2 = min(c.hi, max(c.lo, v))
            if v2 != v:
                clamped.append(c.name)
            out.append(float(v2))
        return tuple(out), tuple(clamped)


def next_sequence(own_last: int, feedback_last: int) -> int:
    """Strictly above both this relay's last sequence and the bridge's last accepted one (the
    bridge may already have accepted higher sequences, e.g. from an earlier relay run)."""
    return max(own_last, feedback_last) + 1


__all__ = ["DEFAULT_CONVERTERS", "DEFAULT_NAMESPACES", "MODELS", "ChannelMap", "TeleopMixer",
           "Update", "channel_map", "default_converter", "default_namespace", "machine_info", "next_sequence", "teleop_converter"]
