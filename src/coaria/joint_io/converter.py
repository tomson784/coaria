"""Converter from the developer's command signal to the joint-level command.

A converter has two schemas and one function:

- `schema`: what the ROS 2 topic carries (`coaria_msgs/MachineCommand`, schema_id = its id).
  The developer defines it: channel names, units, ranges, neutral values, fallback. Inputs out
  of range are rejected (not clamped), as for every `MachineSchema`.
- `joint_schema`: what the simulated machine takes (one angular velocity per driven joint,
  wheels included; `coaria.core.machine.joint_rate_schema`). A custom machine
  takes a value per joint by its drive mode (`coaria.core.machine.joint_command_schema`:
  position rad / m, velocity rad/s / m/s, torque N m / N; `MachineInfo.joint_modes`), so a
  converter's output may carry joint torques for the torque-mode joints.
- `convert(values) -> joint values`: from `schema` input order to `joint_schema` input order.
  A result outside the joint limits is rejected (the command is refused), so a converter that
  can exceed them should limit its output itself.

`schema.outputs` must equal `joint_schema.outputs`: the feedback (joint and wheel encoder
values) is passed through unchanged, under the converter schema's id.

The conversion runs once per accepted command (stamp, expiry, epoch and sequence are those of
the received command). A converter that needs per-tick dynamics (filters, ramps, dead time)
belongs in the actuator model of a machine I/O profile instead.

Pure Python (no simulator, ROS or NumPy import).
"""
from __future__ import annotations

import importlib
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Protocol, runtime_checkable

from coaria.core.contracts import Observation
from coaria.core.machine import CommandState, MachineCommand, MachineSchema


@dataclass(frozen=True)
class MachineInfo:
    """What a converter may know about the simulated machine (from the backend's model)."""
    model: str  # e.g. "cad_wl"
    joint_schema: MachineSchema
    work_joints: tuple[str, ...]  # joint names in joint_schema order (wheel loader:
    # articulation, boom, bucket)
    wheel_joints: tuple[str, ...]  # wheel joint names in joint_schema order
    wheel_radius: float  # m (site crawlers: track roller radius)
    # "left" | "right" per wheel joint (skid-steered machines; empty: not known)
    wheel_sides: tuple[str, ...] = ()
    track: float = 0.0  # m between the left and right contact lines (0: not known)
    # drive mode per work joint ("position" | "velocity" | "torque"), in
    # work_joints order; empty: every joint is a velocity joint (all built-in machines)
    joint_modes: tuple[str, ...] = ()

    def mode_of(self, joint: str) -> str:
        """Drive mode of a work joint ("velocity" unless `joint_modes` says otherwise)."""
        if not self.joint_modes:
            return "velocity"
        return self.joint_modes[self.work_joints.index(joint)]


def wheel_loader_info(backend) -> MachineInfo:
    """MachineInfo of a wheel-loader backend (GenesisWheelLoaderBackend: `cfg.model`, `spec`,
    `joint_schema`)."""
    sp = backend.spec
    return MachineInfo(backend.cfg.model, backend.joint_schema,
                       (sp.steer_joint, sp.boom_joint, sp.bucket_joint), tuple(sp.wheel_joints),
                       float(sp.wheel_radius))


@runtime_checkable
class JointCommandConverter(Protocol):
    schema: MachineSchema  # the developer's signal (what the topic carries)
    joint_schema: MachineSchema  # the simulator's joint command

    def convert(self, values: tuple[float, ...]) -> tuple[float, ...]: ...


class IdentityConverter:
    """The topic carries the joint command itself (`<model>_joints/0.1`)."""

    def __init__(self, info: MachineInfo) -> None:
        self.joint_schema = info.joint_schema
        self.schema = info.joint_schema

    def convert(self, values: tuple[float, ...]) -> tuple[float, ...]:
        return tuple(values)


def _sample_wl_drive(info: MachineInfo) -> JointCommandConverter:
    from .samples.wheel_loader_drive import WheelLoaderDriveSample
    return WheelLoaderDriveSample(info)


def _sample_skid_drive(info: MachineInfo) -> JointCommandConverter:
    from .samples.skid_steer_drive import SkidSteerDriveSample
    return SkidSteerDriveSample(info)


# built-in converters by name; a developer's own converter is given as "module:attribute"
CONVERTERS: dict[str, Callable[[MachineInfo], JointCommandConverter]] = {
    "identity": IdentityConverter,
    "sample_wl_drive": _sample_wl_drive,
    "sample_skid_drive": _sample_skid_drive,
}


PACKAGE = "package"  # the converter of the machine package of `info.model`


def _from_file(path: str, attr: str):
    """`attr` of a Python file (a machine package's converter), imported under its own name."""
    import hashlib
    import importlib.util
    import sys
    p = Path(path).expanduser().resolve()
    if not p.is_file():
        raise ValueError(f"joint converter file {p} not found")
    name = f"coaria_converter_{hashlib.sha1(str(p).encode()).hexdigest()[:10]}"
    mod = sys.modules.get(name)
    if mod is None:
        spec = importlib.util.spec_from_file_location(name, p)
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        try:
            spec.loader.exec_module(mod)
        except Exception:
            del sys.modules[name]
            raise
    return getattr(mod, attr)


def package_converter_spec(model: str) -> str:
    """The [control] converter of the machine package `model` ("<path>.py:<factory>"), "" for
    a package without one; ValueError for a model that is not a package."""
    from coaria.machines.package import find
    pkg = find(model)
    if pkg is None:
        raise ValueError(f"joint converter {PACKAGE!r}: {model!r} is not a machine package "
                         "($COARIA_MACHINE_PATH)")
    return pkg.converter


def load_converter(spec: str, info: MachineInfo) -> JointCommandConverter:
    """A built-in name (`CONVERTERS`), "package.module:Factory", "path/to/file.py:Factory"
    (called with `info`), or "package": the converter that the machine package of
    `info.model` names in its manifest ([control] converter; without one: identity)."""
    if spec == PACKAGE:
        spec = package_converter_spec(info.model) or "identity"
    if spec in CONVERTERS:
        conv = CONVERTERS[spec](info)
    elif ":" in spec:
        mod, _, attr = spec.rpartition(":")
        try:
            if mod.endswith(".py"):
                factory = _from_file(mod, attr)
            else:
                factory = getattr(importlib.import_module(mod), attr)
        except (ImportError, AttributeError, SyntaxError) as e:
            raise ValueError(f"joint converter {spec!r}: {e}") from None
        conv = factory(info)
    else:
        raise ValueError(f"unknown joint converter {spec!r} (built in: {sorted(CONVERTERS)}, "
                         "'package.module:Factory', 'file.py:Factory' or 'package')")
    try:
        check_converter(conv, info)
    except TypeError as e:
        raise ValueError(f"joint converter {spec!r}: {e}") from None
    return conv


def check_converter(conv, info: MachineInfo) -> None:
    """Raise TypeError / ValueError unless `conv` fits the machine (schemas, neutral and
    fallback)."""
    if not isinstance(conv, JointCommandConverter):
        raise TypeError("a joint converter needs `schema`, `joint_schema` and `convert`")
    if conv.joint_schema.id != info.joint_schema.id or conv.joint_schema != info.joint_schema:
        raise ValueError(f"converter for {conv.joint_schema.id}, the machine takes "
                         f"{info.joint_schema.id}")
    if conv.schema.outputs != conv.joint_schema.outputs:
        raise ValueError(f"converter schema {conv.schema.id}: its outputs must be the joint "
                         "schema's outputs (the feedback is passed through)")
    for name, values in (("neutral", conv.schema.neutral_inputs()),
                         ("fallback", conv.schema.fallback_inputs())):
        out = tuple(conv.convert(values))
        conv.joint_schema.check_inputs(out)
        if name == "fallback" and out != conv.joint_schema.fallback_inputs():
            # the simulator applies the joint fallback on expiry (all 0 for rates;
            # position / torque joints are held, their neutral value is what is reported); a
            # converter whose own fallback means something else would report one thing and do
            # another
            raise ValueError(f"converter {conv.schema.id}: its fallback inputs must convert to "
                             "the joint fallback (the joint schema's fallback values: 0 for "
                             "rates, wheels stopped, joints held)")


class ConvertingBackend:
    """A backend in control mode "joint" behind a converter: `schema` is the converter's,
    `send_command` converts and forwards (same stamp, expiry, sequence), `observe` / `step` /
    `reset` report the inner feedback under the converter schema's id. The inner backend
    checks clock, epoch, expiry and sequence; expiry applies the joint fallback (all 0).
    Other attributes (cameras, prepare_next_tick, cfg, ...) are the inner backend's."""

    def __init__(self, inner, converter: JointCommandConverter) -> None:
        if inner.schema != converter.joint_schema:
            raise ValueError(f"inner backend takes {inner.schema.id}, the converter produces "
                             f"{converter.joint_schema.id} (control_mode 'joint'?)")
        self.inner, self.converter = inner, converter
        self.schema: MachineSchema = converter.schema
        self.tick_ns = inner.tick_ns
        self._sequence = -1  # sequence of the last forwarded command
        self._values: tuple[float, ...] = converter.schema.fallback_inputs()
        self.counters = {"accepted": 0, "rejected": 0}
        self.last_reject = ""

    def __getattr__(self, name: str):
        if name == "inner":  # not set yet (during __init__)
            raise AttributeError(name)
        return getattr(self.inner, name)

    # ------------------------------------------------------------------ lifecycle
    def connect(self) -> None:
        self.inner.connect()
        self._sequence = -1

    def disconnect(self) -> None:
        self.inner.disconnect()

    def reset(self, *, seed: int = 0) -> Observation:
        obs = self.inner.reset(seed=seed)
        self._sequence = -1
        return self._wrap(obs)

    # ------------------------------------------------------------------ commands
    def send_command(self, cmd: MachineCommand) -> None:
        try:
            if cmd.schema_id != self.schema.id:
                raise ValueError(f"command for {cmd.schema_id}, machine expects {self.schema.id}")
            self.schema.check_inputs(cmd.values)
            joint = tuple(float(v) for v in self.converter.convert(cmd.values))
            js = self.converter.joint_schema
            self.inner.send_command(MachineCommand(cmd.stamp, cmd.valid_until_ns, cmd.sequence,
                                                   js.id, joint, js))
        except ValueError as e:
            self.counters["rejected"] += 1
            self.last_reject = str(e)
            raise
        self.counters["accepted"] += 1
        self._sequence = cmd.sequence
        self._values = tuple(cmd.values)

    def send_action(self, action) -> None:
        raise TypeError("ConvertingBackend takes the converter's commands: use send_command")

    # ------------------------------------------------------------------ stepping
    def _wrap(self, obs: Observation) -> Observation:
        fb = obs.machine
        if fb is None:
            return obs
        active = fb.command_state is CommandState.ACTIVE and fb.last_sequence == self._sequence
        applied = self._values if active else self.schema.fallback_inputs()
        return replace(obs, machine=replace(fb, schema_id=self.schema.id,
                                            applied_inputs=tuple(applied)))

    def step(self, ticks: int = 1) -> Observation:
        return self._wrap(self.inner.step(ticks))

    def observe(self) -> Observation:
        return self._wrap(self.inner.observe())


__all__ = ["CONVERTERS", "PACKAGE", "ConvertingBackend", "IdentityConverter",
           "JointCommandConverter", "MachineInfo", "check_converter", "load_converter",
           "package_converter_spec", "wheel_loader_info"]
