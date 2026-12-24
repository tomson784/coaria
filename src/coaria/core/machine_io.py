"""Machine I/O profiles (docs/machine_io.md): data model and Protocols.

The information exchange between algorithms and a machine is fixed by two things per machine:
the RAW schema of an `ActuationProfile` (the machine's own input format: PWM duty, voltage,
joint rate, cab lever stroke, ...) and a sensor suite (`coaria.core.sensors`). Every layer
(INTENT, RAW, CANONICAL) travels as `MachineCommand` with the same time rules.

Profile kinds:
- `ecu`: electrical inputs to the vehicle ECU; calibration curves RAW <-> canonical, the
  simulator applies deadtime / lag / rate limits.
- `joint_rate`: the machine accepts joint / travel rates (it has its own low-level
  controller, modelled on the simulator side).
- `cab_lever`: mechanical retrofit moving the cab levers / pedals (linkage with backlash).
- `canonical`: identity profile; RAW == the canonical schema (today's behaviour).

Everything here is PROVISIONAL and pure Python (no YAML, NumPy, simulator or ROS imports).
The fallback applied on expiry is a simulation convention.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from itertools import pairwise
from math import isfinite
from typing import Protocol

from .contracts import SensorFrame, Stamp
from .machine import (
    CommandState,
    MachineCommand,
    MachineFeedback,
    MachineSchema,
    SchemaRole,
)
from .naming import module_aliases, renamed_fields

PHYSICS_HZ = 100  # verified physics rate; command rates must divide it


class ProfileKind(str, Enum):
    ECU = "ecu"
    JOINT_RATE = "joint_rate"
    CAB_LEVER = "cab_lever"
    CANONICAL = "canonical"


# ---------------------------------------------------------------------------- calibration
@dataclass(frozen=True)
class Curve:
    """Monotone piecewise-linear map raw -> fraction (canonical value).

    raw strictly increasing, fraction monotone (increasing or decreasing). A flat segment is a
    dead band; the inverse returns the midpoint of the flat run. Outside the table the forward
    map holds the end fractions; a fraction outside the curve's range maps to the raw of the
    nearest end."""
    points: tuple[tuple[float, float], ...]

    def __post_init__(self) -> None:
        pts = tuple((float(r), float(f)) for r, f in self.points)
        object.__setattr__(self, "points", pts)
        if len(pts) < 2:
            raise ValueError("curve needs at least two points")
        if not all(isfinite(r) and isfinite(f) for r, f in pts):
            raise ValueError("curve points must be finite")
        if any(b[0] <= a[0] for a, b in pairwise(pts)):
            raise ValueError("curve raw values must be strictly increasing")
        d = [b[1] - a[1] for a, b in pairwise(pts)]
        if any(x < 0 for x in d) and any(x > 0 for x in d):
            raise ValueError("curve fractions must be monotone")
        if all(x == 0 for x in d):
            raise ValueError("curve must not be flat everywhere")

    @property
    def frac_range(self) -> tuple[float, float]:
        fs = [f for _, f in self.points]
        return min(fs), max(fs)

    @property
    def increasing(self) -> bool:
        return self.points[-1][1] > self.points[0][1]

    def forward(self, raw: float) -> float:
        pts = self.points
        if raw <= pts[0][0]:
            return pts[0][1]
        if raw >= pts[-1][0]:
            return pts[-1][1]
        for (r0, f0), (r1, f1) in pairwise(pts):
            if raw <= r1:
                return f0 + (f1 - f0) * (raw - r0) / (r1 - r0)
        return pts[-1][1]  # pragma: no cover

    def inverse(self, frac: float) -> float:
        pts = self.points
        lo, hi = self.frac_range
        if frac <= lo or frac >= hi:  # at or beyond an end: the end raw (or its flat run)
            frac = lo if frac <= lo else hi
        # flat runs containing frac -> midpoint of the run
        i = 0
        while i < len(pts) - 1:
            j = i
            while j < len(pts) - 1 and pts[j + 1][1] == pts[i][1]:
                j += 1
            if j > i and pts[i][1] == frac:
                return 0.5 * (pts[i][0] + pts[j][0])
            i = j + 1 if j > i else i + 1
        for (r0, f0), (r1, f1) in pairwise(pts):
            if f0 != f1 and min(f0, f1) <= frac <= max(f0, f1):
                return r0 + (r1 - r0) * (frac - f0) / (f1 - f0)
        # frac equals an end fraction of a single point (no flat run there)
        for r, f in pts:
            if f == frac:
                return r
        raise AssertionError("unreachable")  # pragma: no cover


@dataclass(frozen=True)
class ChannelCalibration:
    """One RAW input -> one canonical input, by a curve (continuous) or a table (discrete)."""
    channel: str
    maps_to: str
    curve: Curve | None = None
    table: tuple[tuple[float, float], ...] | None = None  # raw code -> canonical value

    def __post_init__(self) -> None:
        if (self.curve is None) == (self.table is None):
            raise ValueError(f"calibration {self.channel}: give exactly one of curve / table")
        if self.table is not None:
            keys = [k for k, _ in self.table]
            if len(set(keys)) != len(keys):
                raise ValueError(f"calibration {self.channel}: duplicate table keys")

    def to_canonical(self, raw: float) -> float:
        if self.curve is not None:
            return self.curve.forward(raw)
        for k, v in self.table:  # exact codes (RAW was validated against `discrete`)
            if k == raw:
                return float(v)
        # nearest code (only reachable for unvalidated values inside the simulator)
        return float(min(self.table, key=lambda kv: abs(kv[0] - raw))[1])

    def to_raw(self, canonical: float) -> float:
        if self.curve is not None:
            return self.curve.inverse(canonical)
        return float(min(self.table, key=lambda kv: abs(kv[1] - canonical))[0])


ACTUATOR_TYPES = ("identity", "deadtime", "deadtime_lag", "servo_rate", "retrofit_linkage")


@dataclass(frozen=True)
class ActuatorSpec:
    """Simulated response of one channel (or the default for all)."""
    type: str
    deadtime_s: float = 0.0
    tau_s: float = 0.0
    rate_limit_per_s: float | None = None  # canonical units/s (ecu); RAW units/s (retrofit)
    backlash: float = 0.0  # play band width, RAW units (retrofit_linkage only)
    params: tuple[tuple[str, object], ...] = ()  # servo_rate: ff, kp, ki, speed_loop

    def __post_init__(self) -> None:
        if self.type not in ACTUATOR_TYPES:
            raise ValueError(f"actuator type {self.type!r} not in {ACTUATOR_TYPES}")
        if not (self.deadtime_s >= 0 and self.tau_s >= 0 and self.backlash >= 0):
            raise ValueError("actuator deadtime_s, tau_s and backlash must be >= 0")
        if self.rate_limit_per_s is not None and not self.rate_limit_per_s > 0:
            raise ValueError("actuator rate_limit_per_s must be > 0 or None")
        if self.backlash > 0 and self.type != "retrofit_linkage":
            raise ValueError("backlash is only modelled for retrofit_linkage")
        # the type decides which dynamics apply; reject parameters the type does not model
        if self.type == "identity" and (self.deadtime_s or self.tau_s
                                        or self.rate_limit_per_s is not None):
            raise ValueError("identity actuators take no deadtime_s / tau_s / rate_limit_per_s")
        if self.type == "deadtime" and (self.tau_s or self.rate_limit_per_s is not None):
            raise ValueError("deadtime actuators take no tau_s / rate_limit_per_s "
                             "(use deadtime_lag)")

    def param(self, name: str, default: object = None) -> object:
        return dict(self.params).get(name, default)


CONTROLLER_TYPES = ("tracker_calibrated", "rate_passthrough")
# canonical outputs TargetTracker reads (coaria.control.target_tracking)
TRACKER_FEEDBACK = ("vehicle_speed", "articulation_angle", "boom_angle", "bucket_angle")
RATE_FEEDBACK = ("articulation_angle",)


@dataclass(frozen=True)
class ControllerSpec:
    """Algorithm-side low-level controller INTENT -> RAW (reference implementation). Called
    "encoder" before contract 0.4.0; "encoder" alone now means a sensor."""
    type: str
    tracker: tuple[tuple[str, float], ...] = ()  # TrackerParams overrides
    feedback: tuple[tuple[str, str], ...] = ()  # canonical output -> "output:<raw>"|"sensor:<n>"
    saturation: tuple[tuple[str, float, float], ...] = ()  # raw channel -> [lo, hi] emitted
    resolution: tuple[tuple[str, float], ...] = ()  # raw channel -> quantum
    params: tuple[tuple[str, object], ...] = ()  # articulation_kp, sensor_timeout_s

    def __post_init__(self) -> None:
        if self.type not in CONTROLLER_TYPES:
            raise ValueError(f"controller type {self.type!r} not in {CONTROLLER_TYPES}")
        for name, src in self.feedback:
            kind, _, ref = src.partition(":")
            if kind not in ("output", "sensor") or not ref:
                raise ValueError(f"controller.feedback.{name}: source must be 'output:<name>' or "
                                 f"'sensor:<name>', got {src!r}")
        for name, q in self.resolution:
            if not q > 0:
                raise ValueError(f"controller.resolution.{name}: must be > 0")

    def param(self, name: str, default: object = None) -> object:
        return dict(self.params).get(name, default)

    def sources(self) -> dict[str, tuple[str, str]]:
        return {k: tuple(v.split(":", 1)) for k, v in self.feedback}  # type: ignore[misc]


@dataclass(frozen=True)
class OutputModel:
    """How the machine reports one RAW output (simulator side). The simulator's value is the
    plant state; a machine reports it through its own sensor / ECU: delayed by `latency_s`,
    with Gaussian noise `noise_std` (per report, same unit) and quantised to `quantum`. All
    zero = idealised report (documented as such)."""
    noise_std: float = 0.0
    quantum: float = 0.0
    latency_s: float = 0.0

    def __post_init__(self) -> None:
        if not all(isfinite(v) and v >= 0 for v in (self.noise_std, self.quantum,
                                                    self.latency_s)):
            raise ValueError("raw output noise_std / quantum / latency_s must be >= 0")
        if self.latency_s > 1.0:
            raise ValueError("raw output latency_s must be <= 1 s")

    @property
    def idealised(self) -> bool:
        return self.noise_std == 0 and self.quantum == 0 and self.latency_s == 0


@dataclass(frozen=True)
class IntentTiming:
    ttl_s: float = 0.3  # convenience entries (ROS Twist / JointState): validity after stamp
    max_age_s: float = 0.2  # accepted stamp window (age)
    clock_skew_s: float = 0.01  # accepted stamp window (future)
    accept_unstamped: bool = False
    v_eps: float = 0.05  # m/s; below: keep the articulation target
    implement_position_kp: float = 2.0  # 1/s; JointState position -> rate

    def __post_init__(self) -> None:
        if not (self.ttl_s > 0 and self.max_age_s >= 0 and self.clock_skew_s >= 0
                and self.v_eps >= 0 and self.implement_position_kp > 0):
            raise ValueError("invalid intent timing")


# ---------------------------------------------------------------------------- profile
@renamed_fields(encoder=("controller", None))
@dataclass(frozen=True)
class ActuationProfile:
    id: str
    version: str
    kind: ProfileKind
    doc: str
    provisional: bool
    raw: MachineSchema  # role RAW (== canonical for kind canonical)
    raw_output_from: tuple[tuple[str, str], ...]  # raw output name -> canonical output name
    canonical: MachineSchema
    intent: MachineSchema
    calibration: tuple[ChannelCalibration, ...]
    constants: tuple[tuple[str, float], ...]
    controller: ControllerSpec
    actuators: tuple[tuple[str, ActuatorSpec], ...]  # "default" and per RAW channel
    command_hz: int
    ttl_periods: int
    intent_timing: IntentTiming
    geometry: tuple[tuple[str, object], ...]  # (("from_model", "cad_wl"),) or the two lengths
    sensor_suite: str  # "<id>/<version>"
    can: object | None = None  # CanSpec (coaria.machine_io.can_codec) or None
    identified_path: str | None = None
    sha256: str = ""  # filled by the loader
    raw_output_models: tuple[tuple[str, OutputModel], ...] = ()  # raw output -> report model

    @property
    def schema_id(self) -> str:
        return self.raw.id

    @property
    def command_period_ns(self) -> int:
        return 1_000_000_000 // self.command_hz

    @property
    def ttl_ns(self) -> int:
        return self.ttl_periods * self.command_period_ns

    def actuator(self, channel: str) -> ActuatorSpec:
        d = dict(self.actuators)
        return d.get(channel) or d.get("default") or ActuatorSpec("identity")

    def calibration_for(self, raw_channel: str) -> ChannelCalibration | None:
        for c in self.calibration:
            if c.channel == raw_channel:
                return c
        return None

    def __post_init__(self) -> None:
        def err(msg: str) -> ValueError:
            return ValueError(f"profile {self.id}/{self.version}: {msg}")

        if not isinstance(self.kind, ProfileKind):
            raise err(f"kind {self.kind!r} invalid")
        if (type(self.command_hz) is not int or self.command_hz <= 0
                or PHYSICS_HZ % self.command_hz):
            raise err(f"timing.command_hz must divide {PHYSICS_HZ}, got {self.command_hz}")
        if type(self.ttl_periods) is not int or not 1 <= self.ttl_periods <= 5:
            raise err(f"timing.ttl_periods must be 1..5, got {self.ttl_periods}")
        if self.canonical.role != SchemaRole.CANONICAL:
            raise err("canonical schema must have role canonical")
        if self.intent.role != SchemaRole.INTENT:
            raise err("intent schema must have role intent")
        if self.kind == ProfileKind.CANONICAL:
            if self.raw != self.canonical:
                raise err("kind canonical: raw must be the canonical schema")
        elif self.raw.role != SchemaRole.RAW:
            raise err("raw schema must have role raw")
        elif self.raw.id in (self.canonical.id, self.intent.id):
            raise err("raw schema id must differ from the canonical / intent ids")
        if self.raw.machine != self.id and self.kind != ProfileKind.CANONICAL:
            raise err(f"raw schema machine {self.raw.machine!r} must equal the profile id")
        raw_in = {c.name: c for c in self.raw.inputs}
        can_in = {c.name: c for c in self.canonical.inputs}
        can_out = {c.name: c for c in self.canonical.outputs}
        raw_out = {c.name for c in self.raw.outputs}
        # outputs: copies of canonical outputs
        if {n for n, _ in self.raw_output_from} != raw_out:
            raise err("raw_output_from must name every raw output exactly once")
        for name, src in self.raw_output_from:
            if src not in can_out:
                raise err(f"raw.outputs.{name}: 'from' {src!r} is not a canonical output")
            a, b = self.raw.outputs[self.raw.output_index(name)], can_out[src]
            if (a.unit, a.lo, a.hi, a.discrete) != (b.unit, b.lo, b.hi, b.discrete):
                raise err(f"raw.outputs.{name}: unit / range must equal canonical {src}")
        for name, om in self.raw_output_models:
            if name not in raw_out:
                raise err(f"raw.outputs.{name}: output model for an unknown output")
            spec = self.raw.outputs[self.raw.output_index(name)]
            if spec.discrete is not None and (om.noise_std or om.quantum):
                raise err(f"raw.outputs.{name}: discrete outputs take latency_s only")
        # calibration coverage
        covered: dict[str, str] = {}
        for c in self.calibration:
            if c.channel not in raw_in:
                raise err(f"calibration.{c.channel}: not a raw input")
            if c.maps_to not in can_in:
                raise err(f"calibration.{c.channel}: maps_to {c.maps_to!r} is not a canonical "
                          "input")
            if c.maps_to in covered:
                raise err(f"calibration.{c.channel}: canonical {c.maps_to} already covered by "
                          f"{covered[c.maps_to]}")
            covered[c.maps_to] = c.channel
            rs, cs = raw_in[c.channel], can_in[c.maps_to]
            if c.curve is not None:
                if rs.discrete is not None or cs.discrete is not None:
                    raise err(f"calibration.{c.channel}: discrete channels need a table")
                lo, hi = c.curve.frac_range
                if lo < cs.lo or hi > cs.hi:
                    raise err(f"calibration.{c.channel}: curve fractions [{lo}, {hi}] outside "
                              f"canonical {cs.name} [{cs.lo}, {cs.hi}]")
            else:
                if rs.discrete is None or cs.discrete is None:
                    raise err(f"calibration.{c.channel}: tables need discrete channels")
                if {float(k) for k, _ in c.table} != {float(x) for x in rs.discrete}:
                    raise err(f"calibration.{c.channel}: table keys must equal the raw "
                              f"discrete set {rs.discrete}")
                if any(float(v) not in cs.discrete for _, v in c.table):
                    raise err(f"calibration.{c.channel}: table values must be in the canonical "
                              f"discrete set {cs.discrete}")
        for name, value in self.constants:
            if name not in can_in:
                raise err(f"constants.{name}: not a canonical input")
            if name in covered:
                raise err(f"constants.{name}: already covered by calibration {covered[name]}")
            try:
                can_in[name].check(float(value))
            except ValueError as e:
                raise err(f"constants.{name}: {e}") from None
            covered[name] = "constants"
        if self.kind in (ProfileKind.ECU, ProfileKind.CAB_LEVER):
            missing = set(can_in) - set(covered)
            if missing:
                raise err(f"canonical inputs not covered by calibration / constants: "
                          f"{sorted(missing)}")
            uncal = set(raw_in) - {c.channel for c in self.calibration}
            if uncal:
                raise err(f"raw inputs without calibration: {sorted(uncal)}")
            fb = self.raw.fallback_inputs()
            for c in self.calibration:
                v = c.to_canonical(fb[self.raw.input_index(c.channel)])
                try:
                    can_in[c.maps_to].check(v)
                except ValueError as e:
                    raise err(f"raw fallback of {c.channel} -> {e}") from None
        elif self.calibration:
            raise err(f"kind {self.kind.value}: calibration must be empty")
        # actuators
        for name, spec in self.actuators:
            if name != "default" and name not in raw_in:
                raise err(f"actuators.{name}: not a raw input")
            if self.kind == ProfileKind.JOINT_RATE and spec.type != "servo_rate":
                raise err("kind joint_rate needs servo_rate actuators")
            if self.kind != ProfileKind.JOINT_RATE and spec.type == "servo_rate":
                raise err("servo_rate is only for kind joint_rate")
            if self.kind == ProfileKind.CANONICAL and spec.type != "identity":
                raise err("kind canonical needs identity actuators")
            if spec.type == "retrofit_linkage" and self.kind != ProfileKind.CAB_LEVER:
                raise err("retrofit_linkage is only for kind cab_lever")
        if self.kind == ProfileKind.JOINT_RATE and [n for n, _ in self.actuators] != ["default"]:
            raise err("kind joint_rate: give exactly one actuator, named 'default' (the "
                      "machine's low-level controller; per-channel entries are not modelled)")
        # controller
        enc = self.controller
        if self.kind == ProfileKind.JOINT_RATE:
            if enc.type != "rate_passthrough":
                raise err("kind joint_rate needs controller type rate_passthrough")
            needed = RATE_FEEDBACK
        else:
            if enc.type != "tracker_calibrated":
                raise err(f"kind {self.kind.value} needs controller type tracker_calibrated")
            needed = TRACKER_FEEDBACK
        srcs = enc.sources()
        for name in srcs:
            if name not in needed:
                raise err(f"controller.feedback.{name}: not read by the {enc.type} controller "
                          f"(reads {needed})")
        missing = [n for n in needed if n not in srcs]
        if missing:
            raise err(f"controller.feedback: no source for {missing}")
        for name, (kind, ref) in srcs.items():
            if kind == "output" and ref not in raw_out:
                raise err(f"controller.feedback.{name}: {ref!r} is not a raw output")
        for name, lo, hi in enc.saturation:
            if name not in raw_in:
                raise err(f"controller.saturation.{name}: not a raw input")
            s = raw_in[name]
            if not (s.lo <= lo <= hi <= s.hi):
                raise err(f"controller.saturation.{name}: [{lo}, {hi}] outside raw [{s.lo}, {s.hi}]")
            if not lo <= s.neutral <= hi:
                raise err(f"controller.saturation.{name}: neutral {s.neutral} outside [{lo}, {hi}]")
        for name, _ in enc.resolution:
            if name not in raw_in:
                raise err(f"controller.resolution.{name}: not a raw input")
        # geometry
        g = dict(self.geometry)
        lim = g.pop("articulation_limit_deg", None)
        if lim is not None and not (isinstance(lim, (int, float)) and 0 < lim < 90):
            raise err("geometry.articulation_limit_deg must be in (0, 90)")
        if set(g) not in ({"from_model"}, {"rear_axle_to_hinge_m", "hinge_to_front_axle_m"}):
            raise err("geometry needs from_model, or rear_axle_to_hinge_m and "
                      "hinge_to_front_axle_m (plus optional articulation_limit_deg)")
        if "/" not in self.sensor_suite:
            raise err(f"sensor_suite must be '<id>/<version>', got {self.sensor_suite!r}")


# ---------------------------------------------------------------------------- Protocols
@dataclass(frozen=True)
class EncodeInfo:
    canonical: tuple[float, ...]  # canonical inputs the controller aimed for (before calibration)
    saturated: tuple[str, ...]  # RAW channels clamped by saturation / range
    source: str  # "intent" | "hold" | "fallback"


class CommandController(Protocol):
    """Low-level controller INTENT -> RAW (algorithm side). The method keeps its name `encode`
    (and `EncodeInfo`): renaming a Protocol method would silently break implementations
    outside COARIA."""

    def init(self) -> object: ...

    def encode(self, state: object, intent: MachineCommand | None,
               fb: MachineFeedback | None, sensors: tuple[SensorFrame, ...] = (),
               now: Stamp | None = None) -> tuple[object, MachineCommand, EncodeInfo]: ...


@dataclass(frozen=True)
class PlantView:
    """Simulator-internal state, ONLY for models of the machine's own low-level controller
    (servo_rate). Never exposed to algorithms."""
    vehicle_speed: float
    joint_q: tuple[float, float, float]  # articulation, boom, bucket
    joint_dq: tuple[float, float, float]


class ActuatorModel(Protocol):
    def init(self) -> object: ...

    def step(self, state: object, raw: tuple[float, ...], raw_state: CommandState,
             dt_ns: int, plant: PlantView) -> tuple[object, tuple[float, ...]]: ...


class RawCommandSink(Protocol):
    """Interface of a real-machine driver (documented, NOT implemented in COARIA): takes RAW
    commands and turns them into the machine's electrical / CAN / lever signals. It must have
    its own host-monotonic link supervision."""
    schema: MachineSchema

    def write(self, cmd: MachineCommand) -> None: ...


__all__ = ["ACTUATOR_TYPES", "CONTROLLER_TYPES", "PHYSICS_HZ", "RATE_FEEDBACK", "TRACKER_FEEDBACK",
           "ActuationProfile", "ActuatorModel", "ActuatorSpec", "ChannelCalibration",
           "CommandController", "ControllerSpec", "Curve", "EncodeInfo", "IntentTiming", "OutputModel",
           "PlantView",
           "ProfileKind", "RawCommandSink"]

# Deprecated names (the INTENT -> RAW "encoder" is the controller).
__getattr__ = module_aliases(globals(), {"ENCODER_TYPES": "CONTROLLER_TYPES",
                                         "EncoderSpec": "ControllerSpec",
                                         "CommandEncoder": "CommandController"})
