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
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Protocol, runtime_checkable

from coaria.core.contracts import Observation, Stamp
from coaria.core.machine import CommandState, MachineCommand, MachineFeedback, MachineSchema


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
            conv = factory(info)
        except (ImportError, AttributeError, SyntaxError, ValueError) as e:
            raise ValueError(f"joint converter {spec!r}: {e}") from e
        except Exception as e:  # the developer's code
            raise ValueError(f"joint converter {spec!r}: {type(e).__name__}: {e}") from e
    else:
        raise ValueError(f"unknown joint converter {spec!r} (built in: {sorted(CONVERTERS)}, "
                         "'package.module:Factory', 'file.py:Factory' or 'package')")
    try:
        check_converter(conv, info)
    except ValueError:
        raise
    except Exception as e:
        raise ValueError(f"joint converter {spec!r}: {type(e).__name__}: {e}") from e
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


class CommandConversion:
    """The commands and the feedback of one machine through a converter: `send` converts and
    forwards (same stamp, expiry, sequence), `feedback` reports the machine's feedback under the
    converter schema's id. The machine checks clock, epoch, expiry and sequence; on expiry it
    applies the joint fallback. An exception of the converter refuses the command."""

    def __init__(self, converter: JointCommandConverter) -> None:
        self.converter = converter
        self.schema: MachineSchema = converter.schema
        self.counters = {"accepted": 0, "rejected": 0}
        self.last_reject = ""
        self.reset()

    def reset(self) -> None:
        """New episode: the sequence starts again."""
        self._sequence = -1  # of the last forwarded command
        self._values = self._applied = self.schema.fallback_inputs()

    def send(self, cmd: MachineCommand, forward: Callable[[MachineCommand], None]) -> None:
        """`cmd` as a joint command to `forward`; ValueError if it is refused here or there."""
        try:
            if cmd.schema_id != self.schema.id:
                raise ValueError(f"command for {cmd.schema_id}, machine expects {self.schema.id}")
            self.schema.check_inputs(cmd.values)
            joint = self._convert(cmd.values)
            js = self.converter.joint_schema
            forward(MachineCommand(cmd.stamp, cmd.valid_until_ns, cmd.sequence, js.id, joint, js))
        except (ValueError, RuntimeError) as e:
            self.counters["rejected"] += 1
            self.last_reject = str(e)
            raise
        self.counters["accepted"] += 1
        self._sequence = cmd.sequence
        self._values = tuple(cmd.values)

    def _convert(self, values: tuple[float, ...]) -> tuple[float, ...]:
        try:
            return tuple(float(v) for v in self.converter.convert(values))
        except ValueError:
            raise
        except Exception as e:  # the developer's code
            raise ValueError(f"converter {self.schema.id}: {type(e).__name__}: {e}") from e

    def feedback(self, obs: Observation, *, stepped: bool = False) -> Observation:
        """`stepped`: `obs` ends a step, which took the last forwarded command."""
        fb: MachineFeedback | None = obs.machine
        if fb is None:
            return obs
        active = fb.command_state is CommandState.ACTIVE
        if stepped and fb.last_sequence == self._sequence:
            self._applied = self._values
        applied = self._applied if active else self.schema.fallback_inputs()
        return replace(obs, machine=replace(fb, schema_id=self.schema.id,
                                            applied_inputs=tuple(applied)))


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
        self.conversion = CommandConversion(converter)
        self.schema: MachineSchema = converter.schema
        self.tick_ns = inner.tick_ns
        self.counters = self.conversion.counters

    def __getattr__(self, name: str):
        if name == "inner":  # not set yet (during __init__)
            raise AttributeError(name)
        return getattr(self.inner, name)

    @property
    def last_reject(self) -> str:
        return self.conversion.last_reject

    # ------------------------------------------------------------------ lifecycle
    def connect(self) -> None:
        self.inner.connect()
        self.conversion.reset()

    def disconnect(self) -> None:
        self.inner.disconnect()

    def reset(self, *, seed: int = 0) -> Observation:
        obs = self.inner.reset(seed=seed)
        self.conversion.reset()
        return self.conversion.feedback(obs)

    # ------------------------------------------------------------------ commands
    def send_command(self, cmd: MachineCommand) -> None:
        self.conversion.send(cmd, self.inner.send_command)

    def send_action(self, action) -> None:
        raise TypeError("ConvertingBackend takes the converter's commands: use send_command")

    # ------------------------------------------------------------------ stepping
    def step(self, ticks: int = 1) -> Observation:
        return self.conversion.feedback(self.inner.step(ticks), stepped=True)

    def observe(self) -> Observation:
        return self.conversion.feedback(self.inner.observe())


class ConvertedMachine:
    """A machine of a `ConvertingScene` (`core.interfaces.MachinePort`): takes the commands of its
    converter. Other attributes are those of the machine."""

    def __init__(self, inner, converter: JointCommandConverter) -> None:
        if inner.schema != converter.joint_schema:
            raise ValueError(f"machine {inner.name!r} takes {inner.schema.id}, the converter "
                             f"produces {converter.joint_schema.id}")
        self.inner, self.conversion = inner, CommandConversion(converter)
        self.name, self.model = inner.name, inner.model
        self.schema: MachineSchema = converter.schema

    def __getattr__(self, name: str):
        if name == "inner":  # not set yet (during __init__)
            raise AttributeError(name)
        return getattr(self.inner, name)

    def send_command(self, cmd: MachineCommand) -> None:
        self.conversion.send(cmd, self.inner.send_command)


class ConvertingScene:
    """A `core.interfaces.SceneBackend` with converters in front of some of its machines
    (`converters`: spec of `load_converter` by machine name). The other machines and every other
    attribute are those of the scene. ValueError for an unknown name, for a converter that does
    not fit and for a scene that does not describe its machines (`machine_info`)."""

    def __init__(self, inner, converters: Mapping[str, str]) -> None:
        if unknown := sorted(set(converters) - set(inner.machines)):
            raise ValueError(f"joint converter for unknown machine {', '.join(unknown)} (choose "
                             f"from {', '.join(inner.machines)})")
        self.inner, self.tick_ns = inner, inner.tick_ns
        self._converted: dict[str, ConvertedMachine] = {}
        for n, spec in converters.items():
            m = inner.machines[n]
            if not callable(getattr(m, "machine_info", None)):
                raise ValueError(  # noqa: TRY004 - a setting, not a type
                    f"machine {n!r}: a joint converter needs the Genesis backend")
            try:
                self._converted[n] = ConvertedMachine(m, load_converter(spec, m.machine_info()))
            except ValueError as e:
                raise ValueError(f"machine {n!r}: {e}") from None
        self.machines = {n: self._converted.get(n, m) for n, m in inner.machines.items()}

    def __getattr__(self, name: str):
        if name == "inner":  # not set yet (during __init__)
            raise AttributeError(name)
        return getattr(self.inner, name)

    def _feedback(self, obs: Mapping[str, Observation], *, stepped: bool = False
                  ) -> dict[str, Observation]:
        return {n: self._converted[n].conversion.feedback(o, stepped=stepped)
                if n in self._converted else o for n, o in obs.items()}

    def _restart(self) -> None:
        for m in self._converted.values():
            m.conversion.reset()

    def connect(self) -> None:
        self.inner.connect()
        self._restart()

    def disconnect(self) -> None:
        self.inner.disconnect()

    def stamp(self) -> Stamp:
        return self.inner.stamp()

    def reset(self, *, seed: int = 0) -> dict[str, Observation]:
        obs = self.inner.reset(seed=seed)
        self._restart()
        return self._feedback(obs)

    def step(self, ticks: int = 1) -> dict[str, Observation]:
        return self._feedback(self.inner.step(ticks), stepped=True)

    def observe(self) -> dict[str, Observation]:
        return self._feedback(self.inner.observe())


__all__ = ["CONVERTERS", "PACKAGE", "CommandConversion", "ConvertedMachine", "ConvertingBackend",
           "ConvertingScene", "IdentityConverter",
           "JointCommandConverter", "MachineInfo", "check_converter", "load_converter",
           "package_converter_spec", "wheel_loader_info"]
