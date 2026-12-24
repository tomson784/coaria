"""Machine-level command contract: operator / ECU inputs and machine feedback.

Provisional until agreed with the real-machine integrator. No simulator, ROS,
NumPy or Torch imports.

A `MachineSchema` lists a machine's input channels (pedals, levers, switches; normalised) and
output channels (quantities the real machine can report). A `MachineCommand` carries the input
values in schema order with the same time rules as `Action` (stamp, exclusive expiry, strictly
increasing sequence). Out-of-range, non-finite or non-allowed discrete values are rejected, not
clamped. On expiry a simulator applies the schema's `fallback` inputs (released inputs plus
service brake) and reports `CommandState.EXPIRED`; this is a simulation convention.
"""
from __future__ import annotations

from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from enum import Enum
from math import isfinite, pi

from .contracts import Stamp


class SchemaRole(str, Enum):
    """What a schema's inputs mean. All roles travel as `MachineCommand`."""
    INTENT = "intent"  # motion intent of an algorithm (speeds, yaw rate, joint rates)
    TARGET = "target"  # tracking targets (the `Action` as a schema)
    CANONICAL = "canonical"  # simulator-internal normalised machine inputs (levers, pedals)
    RAW = "raw"  # the machine's own input format (duty, volts, rad/s, lever stroke)
    JOINT = "joint"  # joint-level actuator commands of a simulated machine


# Closed unit vocabulary for channels ("1" = dimensionless fraction).
UNITS: frozenset[str] = frozenset({"1", "permille", "percent", "V", "mA", "rad", "rad/s",
                                   "m/s", "1/m", "deg", "mm", "bool", "enum", "rpm", "bar",
                                   "m", "N m", "N"})


@dataclass(frozen=True, slots=True)
class ChannelSpec:
    name: str
    unit: str
    lo: float
    hi: float
    neutral: float = 0.0  # released / no operation (inputs); nominal value (outputs)
    discrete: tuple[float, ...] | None = None  # allowed values, if not continuous
    doc: str = ""

    def __post_init__(self) -> None:
        if self.unit not in UNITS:
            raise ValueError(f"channel {self.name}: unknown unit {self.unit!r} "
                             f"(choose from {sorted(UNITS)})")
        if not (isfinite(self.lo) and isfinite(self.hi) and self.lo <= self.hi):
            raise ValueError(f"channel {self.name}: invalid range")
        if self.discrete is not None and self.neutral not in self.discrete:
            raise ValueError(f"channel {self.name}: neutral not among discrete values")
        if not self.lo <= self.neutral <= self.hi:
            raise ValueError(f"channel {self.name}: neutral outside range")

    def check(self, value: float) -> None:
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not isfinite(value):
            raise ValueError(f"{self.name}: value must be a finite number, got {value!r}")
        if self.discrete is not None:
            if value not in self.discrete:
                raise ValueError(f"{self.name}: {value} not in {self.discrete}")
        elif not self.lo <= value <= self.hi:
            raise ValueError(f"{self.name}: {value} outside [{self.lo}, {self.hi}]")


@dataclass(frozen=True, slots=True)
class MachineSchema:
    machine: str  # machine type, e.g. "wheel_loader"
    version: str  # schema version, e.g. "0.1"
    inputs: tuple[ChannelSpec, ...]
    outputs: tuple[ChannelSpec, ...]
    fallback: tuple[tuple[str, float], ...] = ()  # overrides of `neutral` applied on expiry
    role: SchemaRole = SchemaRole.CANONICAL  # does not change the schema id
    _in_index: dict[str, int] = field(init=False, repr=False, compare=False)
    _out_index: dict[str, int] = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        for kind, chans in (("input", self.inputs), ("output", self.outputs)):
            names = [c.name for c in chans]
            if len(set(names)) != len(names):
                raise ValueError(f"duplicate {kind} channel names in {self.machine}")
        object.__setattr__(self, "_in_index", {c.name: i for i, c in enumerate(self.inputs)})
        object.__setattr__(self, "_out_index", {c.name: i for i, c in enumerate(self.outputs)})
        for name, value in self.fallback:
            self.inputs[self.input_index(name)].check(value)

    @property
    def id(self) -> str:
        return f"{self.machine}/{self.version}"

    def input_index(self, name: str) -> int:
        try:
            return self._in_index[name]
        except KeyError:
            raise KeyError(f"{self.id}: no input channel {name!r}") from None

    def output_index(self, name: str) -> int:
        try:
            return self._out_index[name]
        except KeyError:
            raise KeyError(f"{self.id}: no output channel {name!r}") from None

    def neutral_inputs(self) -> tuple[float, ...]:
        return tuple(float(c.neutral) for c in self.inputs)

    def fallback_inputs(self) -> tuple[float, ...]:
        v = list(self.neutral_inputs())
        for name, value in self.fallback:
            v[self.input_index(name)] = float(value)
        return tuple(v)

    def check_inputs(self, values: tuple[float, ...]) -> None:
        if len(values) != len(self.inputs):
            raise ValueError(f"{self.id}: expected {len(self.inputs)} inputs, got {len(values)}")
        for spec, v in zip(self.inputs, values, strict=True):
            spec.check(v)

    def command(self, stamp: Stamp, valid_until_ns: int, sequence: int,
                **values: float) -> MachineCommand:
        """Command from named inputs; channels not given take their released (neutral) value."""
        v = list(self.neutral_inputs())
        for name, value in values.items():
            v[self.input_index(name)] = value
        return MachineCommand(stamp, valid_until_ns, sequence, self.id, tuple(v), self)

    def named(self, values: tuple[float, ...], outputs: bool = False) -> dict[str, float]:
        chans = self.outputs if outputs else self.inputs
        return {c.name: v for c, v in zip(chans, values, strict=True)}


@dataclass(frozen=True, slots=True)
class MachineCommand:
    stamp: Stamp  # observation clock, not host wall time
    valid_until_ns: int  # exclusive
    sequence: int
    schema_id: str  # "<machine>/<version>"
    values: tuple[float, ...]  # in schema input order
    schema: MachineSchema | None = field(default=None, repr=False, compare=False)

    def __post_init__(self) -> None:
        if (type(self.sequence) is not int or type(self.valid_until_ns) is not int
                or self.sequence < 0 or self.valid_until_ns <= self.stamp.ns):
            raise ValueError("invalid command sequence or expiration")
        if not all(isinstance(x, (int, float)) and isfinite(x) for x in self.values):
            raise ValueError("command values must be finite numbers")
        if self.schema is not None:
            if self.schema.id != self.schema_id:
                raise ValueError(f"schema id {self.schema_id} does not match {self.schema.id}")
            self.schema.check_inputs(self.values)

    def valid_at(self, now: Stamp) -> bool:
        return self.stamp.same_clock(now) and self.stamp.ns <= now.ns < self.valid_until_ns

    def value(self, name: str) -> float:
        if self.schema is None:
            raise ValueError("command has no schema attached")
        return self.values[self.schema.input_index(name)]


class CommandState(str, Enum):
    NO_COMMAND = "no_command"  # nothing received since reset
    ACTIVE = "active"  # a valid command is being applied
    EXPIRED = "expired"  # the last command expired: fallback inputs are applied


@dataclass(frozen=True, slots=True)
class MachineFeedback:
    stamp: Stamp
    schema_id: str
    values: tuple[float, ...]  # in schema output order
    command_state: CommandState
    last_sequence: int = -1  # sequence of the last accepted command (-1: none)
    applied_inputs: tuple[float, ...] = ()  # inputs in effect (command or fallback), schema order


def validate_command(cmd: MachineCommand, schema: MachineSchema, now: Stamp,
                     last_sequence: int) -> None:
    """Checks a receiver applies before accepting a command (raises ValueError)."""
    if cmd.schema_id != schema.id:
        raise ValueError(f"command for {cmd.schema_id}, machine expects {schema.id}")
    schema.check_inputs(cmd.values)
    if not cmd.valid_at(now):
        raise ValueError("command expired, future-dated or from a different clock/epoch")
    if cmd.sequence <= last_sequence:
        raise ValueError("command sequence must increase")


def _c(name, unit, lo, hi, neutral=0.0, discrete=None, doc=""):
    return ChannelSpec(name, unit, lo, hi, neutral, discrete, doc)


WHEEL_LOADER_SCHEMA = MachineSchema(
    machine="wheel_loader", version="0.1",
    inputs=(
        _c("accelerator", "1", 0.0, 1.0, doc="accelerator pedal; engine speed demand"),
        _c("service_brake", "1", 0.0, 1.0, doc="service brake pedal"),
        _c("parking_brake", "bool", 0.0, 1.0, discrete=(0.0, 1.0), doc="1 = applied"),
        _c("direction", "enum", -1.0, 1.0, discrete=(-1.0, 0.0, 1.0),
           doc="forward / neutral / reverse lever"),
        _c("steering", "1", -1.0, 1.0, doc="steering valve; articulation RATE, left positive"),
        _c("boom_lever", "1", -1.0, 1.0, doc="raise positive"),
        _c("bucket_lever", "1", -1.0, 1.0, doc="tilt back (curl) positive"),
    ),
    outputs=(
        _c("engine_speed", "rpm", 0.0, 3000.0),
        _c("vehicle_speed", "m/s", -20.0, 20.0, doc="forward positive"),
        _c("articulation_angle", "rad", -1.0, 1.0, doc="left positive"),
        _c("boom_angle", "rad", -2.0, 2.0, doc="raise positive"),
        _c("bucket_angle", "rad", -3.2, 3.2, doc="curl positive"),
        _c("pump_pressure", "bar", 0.0, 400.0, doc="pump delivery pressure (estimate)"),
        _c("direction_state", "enum", -1.0, 1.0, discrete=(-1.0, 0.0, 1.0)),
        _c("parking_brake_state", "bool", 0.0, 1.0, discrete=(0.0, 1.0)),
    ),
    fallback=(("service_brake", 1.0), ("direction", 0.0)),
)

class SchemaRegistry(Mapping[str, MachineSchema]):
    """Immutable id -> schema mapping. `with_` returns a new registry; registering a different
    schema under an existing id is an error (an id names exactly one contract)."""

    __slots__ = ("_d",)

    def __init__(self, *schemas: MachineSchema) -> None:
        d: dict[str, MachineSchema] = {}
        for s in schemas:
            old = d.get(s.id)
            if old is not None and old != s:
                raise ValueError(f"schema id {s.id} registered twice with different contents")
            d[s.id] = s
        self._d = d

    def __getitem__(self, key: str) -> MachineSchema:
        return self._d[key]

    def __iter__(self) -> Iterator[str]:
        return iter(self._d)

    def __len__(self) -> int:
        return len(self._d)

    def __repr__(self) -> str:
        return f"SchemaRegistry({', '.join(self._d)})"

    def with_(self, *schemas: MachineSchema) -> SchemaRegistry:
        return SchemaRegistry(*self._d.values(), *schemas)


SCHEMAS: Mapping[str, MachineSchema] = SchemaRegistry(WHEEL_LOADER_SCHEMA)


def joint_rate_schema(machine: str, joints: Sequence[tuple[str, float]],
                      wheels: Sequence[tuple[str, float]] = (), version: str = "0.1",
                      position_range: float = 2 * pi) -> MachineSchema:
    """Joint-level command schema (provisional): one input per driven joint, its
    angular velocity in rad/s within +-limit (`joints`: work joints such as articulation /
    boom / bucket; `wheels`: wheel spin joints, forward roll positive). Neutral and fallback
    are 0 for every input: on expiry the simulator stops the wheels and holds the work joints
    (a simulation convention).

    Outputs: `<joint>_position` (rad, work joints only; reported, not range-checked beyond
    +-`position_range`) and `<joint>_velocity` (rad/s, every driven joint): what joint and
    wheel encoders of a real machine report. The input and output names are the joint names
    of the simulated model (URDF), so a schema belongs to one model; the id is
    `<machine>/<version>` (e.g. "cad_wl_joints/0.1")."""
    names = [n for n, _ in joints] + [n for n, _ in wheels]
    if len(set(names)) != len(names) or not names:
        raise ValueError("joint_rate_schema needs distinct joint names")
    for n, lim in list(joints) + list(wheels):
        if not (isfinite(lim) and lim > 0):
            raise ValueError(f"joint {n}: the rate limit must be positive and finite")
    inputs = tuple(_c(n, "rad/s", -lim, lim, doc="joint angular velocity demand")
                   for n, lim in joints)
    inputs += tuple(_c(n, "rad/s", -lim, lim, doc="wheel spin demand, forward roll positive")
                    for n, lim in wheels)
    outputs = tuple(_c(f"{n}_position", "rad", -position_range, position_range)
                    for n, _ in joints)
    outputs += tuple(_c(f"{n}_velocity", "rad/s", -10 * lim, 10 * lim)
                     for n, lim in list(joints) + list(wheels))
    return MachineSchema(machine=machine, version=version, inputs=inputs, outputs=outputs,
                         role=SchemaRole.JOINT)


# joint drive modes of a joint-level command: what one input channel carries
JOINT_MODES = ("position", "velocity", "torque")
_MODE_UNIT = {("position", False): "rad", ("position", True): "m",
              ("velocity", False): "rad/s", ("velocity", True): "m/s",
              ("torque", False): "N m", ("torque", True): "N"}


@dataclass(frozen=True, slots=True)
class JointDrive:
    """One driven joint of `joint_command_schema`."""
    name: str  # joint name of the simulated model (URDF)
    mode: str  # "position" | "velocity" | "torque"
    speed: float  # |rate| limit (rad/s, m/s prismatic): velocity range; position: approach
    effort: float  # |torque| limit (N m, N prismatic): torque range; actuator limit
    lower: float = -pi  # joint limits (rad, m): the position range
    upper: float = pi
    prismatic: bool = False

    def unit(self) -> str:
        return _MODE_UNIT[(self.mode, self.prismatic)]


def joint_command_schema(machine: str, joints: Sequence[JointDrive],
                         wheels: Sequence[tuple[str, float]] = (), version: str = "0.2",
                         position_range: float = 2 * pi) -> MachineSchema:
    """Joint-level command schema with a drive mode per joint (provisional; the
    all-velocity case is `joint_rate_schema`). Inputs, one per driven joint then per wheel /
    track drive:

    - position: target joint value in [lower, upper] (rad, m), neutral the value nearest 0;
    - velocity: joint rate in +-speed (rad/s, m/s), neutral 0;
    - torque: joint torque in +-effort (N m; N for a prismatic joint), neutral 0. A torque is a
      joint-level actuator command: no ground truth goes into it or comes out of it.

    The fallback values are the neutral values; on expiry the simulator does not apply them to
    position and torque channels but holds those joints where they are (with the effort limit;
    a simulation convention, not a safety function), wheels / tracks stop and velocity joints
    get rate 0 (also a hold).

    Outputs as `joint_rate_schema`: `<joint>_position` (rad / m) and `<joint>_velocity` of
    every driven joint, then `<wheel>_velocity`."""
    names = [j.name for j in joints] + [n for n, _ in wheels]
    if len(set(names)) != len(names) or not joints:
        raise ValueError("joint_command_schema needs distinct joint names")
    inputs = []
    for j in joints:
        if j.mode not in JOINT_MODES:
            raise ValueError(f"joint {j.name}: mode must be one of {JOINT_MODES}")
        for what, v in (("speed", j.speed), ("effort", j.effort)):
            if not (isfinite(v) and v > 0):
                raise ValueError(f"joint {j.name}: the {what} limit must be positive and finite")
        u = j.unit()
        if j.mode == "position":
            if not (isfinite(j.lower) and isfinite(j.upper) and j.lower < j.upper):
                raise ValueError(f"joint {j.name}: a position-mode joint needs finite limits")
            inputs.append(_c(j.name, u, j.lower, j.upper, min(max(0.0, j.lower), j.upper),
                             doc="joint position target"))
        elif j.mode == "velocity":
            inputs.append(_c(j.name, u, -j.speed, j.speed, doc="joint velocity demand"))
        else:
            inputs.append(_c(j.name, u, -j.effort, j.effort,
                             doc="joint torque demand (clamped to the effort limit)"))
    for n, lim in wheels:
        if not (isfinite(lim) and lim > 0):
            raise ValueError(f"drive {n}: the rate limit must be positive and finite")
        inputs.append(_c(n, "rad/s", -lim, lim, doc="wheel / track spin demand, forward positive"))
    outputs = tuple(_c(f"{j.name}_position", "m" if j.prismatic else "rad", -position_range,
                       position_range) for j in joints)
    outputs += tuple(_c(f"{j.name}_velocity", "m/s" if j.prismatic else "rad/s",
                        -10 * j.speed, 10 * j.speed) for j in joints)
    outputs += tuple(_c(f"{n}_velocity", "rad/s", -10 * lim, 10 * lim) for n, lim in wheels)
    return MachineSchema(machine=machine, version=version, inputs=tuple(inputs),
                         outputs=outputs, role=SchemaRole.JOINT)


def joint_modes(schema: MachineSchema) -> dict[str, str]:
    """Drive mode of each input channel of a joint-level schema, from its unit:
    rad / m -> position, rad/s / m/s -> velocity, N m / N -> torque."""
    by_unit = {"rad": "position", "m": "position", "rad/s": "velocity", "m/s": "velocity",
               "N m": "torque", "N": "torque"}
    return {c.name: by_unit.get(c.unit, "velocity") for c in schema.inputs}
