"""Simulated actuator models RAW -> canonical (simulator side). Pure Python.

Per tick the `MachineIoBackend` hands the RAW inputs in effect (the command, or the RAW
fallback after expiry) to an `ActuatorModel`, which returns the canonical inputs for the drive
model. Every response parameter is PROVISIONAL (not identified on a machine).

- `CalibratedActuator` (kind ecu): forward calibration per RAW channel, then per-channel
  dynamics on the CANONICAL value: deadtime -> first-order lag (exact discretisation) -> rate
  limit (canonical units/s). Discrete channels (FNR, parking) get the deadtime only.
- `CalibratedActuator` (kind cab_lever, actuator type retrofit_linkage): the retrofit actuator
  moves the lever, so deadtime / lag / rate limit (RAW units/s, e.g. deg/s) / backlash act on
  the RAW stroke BEFORE the calibration (lever -> valve).
- `ServoRateActuator` (kind joint_rate): model of the machine's OWN low-level controller that
  accepts joint / travel rates. It reads `PlantView` (simulator-internal joint rates and speed,
  standing in for the machine's own sensors); that view never reaches algorithms.
- `IdentityActuator` (kind canonical): canonical = RAW.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from math import exp

from coaria.core.contracts import Action, ClockDomain, Stamp
from coaria.core.machine import CommandState, MachineFeedback
from coaria.core.machine_io import ActuationProfile, ActuatorSpec, PlantView, ProfileKind


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (min(x, hi))


class DelayLine:
    """Pure delay of n ticks (n = round(deadtime / tick))."""

    def __init__(self, n: int, init: float) -> None:
        if n < 0:
            raise ValueError("delay must be >= 0 ticks")
        self.n = n
        self.buf: deque[float] = deque([init] * n, maxlen=n) if n else deque()

    def push(self, x: float) -> float:
        if self.n == 0:
            return x
        y = self.buf[0]
        self.buf.append(x)  # maxlen drops the oldest (= y)
        return y


class ChannelDynamics:
    """deadtime -> first-order lag -> rate limit -> backlash (play band)."""

    def __init__(self, spec: ActuatorSpec, tick_ns: int, init: float,
                 discrete: bool = False) -> None:
        dt = tick_ns / 1e9
        self.delay = DelayLine(round(spec.deadtime_s * 1e9 / tick_ns), init)
        self.discrete = discrete
        self.a = exp(-dt / spec.tau_s) if spec.tau_s > 0 and not discrete else 0.0
        self.max_step = (None if spec.rate_limit_per_s is None or discrete
                         else spec.rate_limit_per_s * dt)
        self.half_play = 0.0 if discrete else spec.backlash / 2.0
        self.lag = self.rl = self.out = init

    def step(self, x: float) -> float:
        d = self.delay.push(x)
        if self.discrete:
            self.out = d
            return d
        self.lag = self.a * self.lag + (1.0 - self.a) * d
        y = self.lag
        if self.max_step is not None:
            y = self.rl + _clamp(y - self.rl, -self.max_step, self.max_step)
        self.rl = y
        if self.half_play > 0:  # output follows only once the input leaves the play band
            if y > self.out + self.half_play:
                self.out = y - self.half_play
            elif y < self.out - self.half_play:
                self.out = y + self.half_play
        else:
            self.out = y
        return self.out


class IdentityActuator:
    def __init__(self, p: ActuationProfile, tick_ns: int) -> None:
        self.p = p

    def init(self) -> object:
        return None

    def step(self, state, raw, raw_state, dt_ns, plant):
        return state, tuple(float(v) for v in raw)


@dataclass
class _CalState:
    dyn: list[ChannelDynamics]  # one per RAW channel


class CalibratedActuator:
    """ecu (dynamics on the canonical value) and cab_lever (dynamics on the RAW stroke)."""

    def __init__(self, p: ActuationProfile, tick_ns: int) -> None:
        if p.kind not in (ProfileKind.ECU, ProfileKind.CAB_LEVER):
            raise ValueError("CalibratedActuator needs an ecu or cab_lever profile")
        self.p, self.tick_ns = p, tick_ns
        self.cal = [p.calibration_for(c.name) for c in p.raw.inputs]
        self.on_raw = [p.actuator(c.name).type == "retrofit_linkage" for c in p.raw.inputs]
        self.out_idx = [p.canonical.input_index(c.maps_to) for c in self.cal]
        self.base = list(p.canonical.neutral_inputs())
        for name, value in p.constants:
            self.base[p.canonical.input_index(name)] = float(value)

    def init(self) -> _CalState:
        fb = self.p.raw.fallback_inputs()
        dyn = []
        for i, spec in enumerate(self.p.raw.inputs):
            a = self.p.actuator(spec.name)
            init = fb[i] if self.on_raw[i] else self.cal[i].to_canonical(fb[i])
            disc = spec.discrete is not None
            dyn.append(ChannelDynamics(a, self.tick_ns, init, discrete=disc))
        return _CalState(dyn)

    def step(self, state: _CalState, raw, raw_state, dt_ns, plant):
        out = list(self.base)
        for i, v in enumerate(raw):
            cal, d = self.cal[i], state.dyn[i]
            if self.on_raw[i]:
                y = cal.to_canonical(d.step(float(v)))
            else:
                y = d.step(cal.to_canonical(float(v)))
            spec = self.p.canonical.inputs[self.out_idx[i]]
            if spec.discrete is not None:
                y = min(spec.discrete, key=lambda c, y=y: abs(c - y))
            out[self.out_idx[i]] = _clamp(float(y), spec.lo, spec.hi)  # internal physics clamp
        return state, tuple(out)


@dataclass
class _ServoState:
    tracker: object
    dyn: dict[str, ChannelDynamics]
    integ: dict[str, float] = field(default_factory=dict)
    ticks: int = 0


class ServoRateActuator:
    """Machine-side low-level controller for joint_rate profiles (provisional model).

    Joints: lever = valve-inverse feedforward(rate_cmd) + kp (rate_cmd - dq) + ki integral.
    Travel: the TargetTracker speed loop (accelerator / service brake / direction) with a
    feedback built from `PlantView`. RAW brake adds to the tracker brake (max)."""

    JOINTS = (("articulation_rate", "steering", 0), ("boom_rate", "boom", 1),
              ("bucket_rate", "bucket", 2))
    REQUIRED = ("articulation_rate", "boom_rate", "bucket_rate", "travel_speed", "brake",
                "parking")

    def __init__(self, p: ActuationProfile, tick_ns: int) -> None:
        if p.kind != ProfileKind.JOINT_RATE:
            raise ValueError("ServoRateActuator needs a joint_rate profile")
        names = {c.name for c in p.raw.inputs}
        missing = [n for n in self.REQUIRED if n not in names]
        if missing:
            raise ValueError(f"joint_rate profile {p.schema_id}: raw inputs {missing} missing "
                             f"(servo_rate expects {self.REQUIRED})")
        self.p, self.tick_ns = p, tick_ns
        self.spec = p.actuator("default")
        self.kp = float(self.spec.param("kp", 0.5))
        self.ki = float(self.spec.param("ki", 0.0))
        self.ff = self.spec.param("ff", "valve_inverse") == "valve_inverse"

    def init(self) -> _ServoState:
        from coaria.control.target_tracking import TargetTracker
        dyn = {c.name: ChannelDynamics(self.spec, self.tick_ns, v,
                                       discrete=c.discrete is not None)
               for c, v in zip(self.p.canonical.inputs, self.p.canonical.fallback_inputs(),
                               strict=True)}
        return _ServoState(TargetTracker(), dyn, {j: 0.0 for _, j, _ in self.JOINTS})

    def step(self, state: _ServoState, raw, raw_state, dt_ns, plant: PlantView):
        r = self.p.raw.named(tuple(raw))
        tr = state.tracker
        m = tr.model
        dt = dt_ns / 1e9
        canon: dict[str, float] = {}
        fracs = {}
        for rname, joint, k in self.JOINTS:
            rate = r[rname]
            if rate == 0.0:
                state.integ[joint] = 0.0
                canon[joint if joint == "steering" else f"{joint}_lever"] = 0.0
                fracs[joint] = 0.0
                continue
            ff, frac = tr.lever_for_rate(joint, rate) if self.ff else (0.0, 0.0)
            err = rate - plant.joint_dq[k]
            state.integ[joint] = _clamp(state.integ[joint] + self.ki * err * dt, -0.3, 0.3)
            lever = _clamp(ff + self.kp * err + state.integ[joint], -1.0, 1.0)
            canon[joint if joint == "steering" else f"{joint}_lever"] = lever
            fracs[joint] = frac
        # travel: the tracker's speed loop on a feedback made from the plant view
        S = self.p.canonical
        st = Stamp(state.ticks * self.tick_ns, ClockDomain.SIM, 0)
        vals = [float(c.neutral) for c in S.outputs]
        q = dict(zip(("articulation_angle", "boom_angle", "bucket_angle"), plant.joint_q,
                     strict=True))
        for name, v in (("vehicle_speed", plant.vehicle_speed), *q.items()):
            vals[S.output_index(name)] = float(v)
        fb = MachineFeedback(st, S.id, tuple(vals), CommandState.ACTIVE)
        act = Action(st, st.ns + 10 * self.tick_ns, state.ticks, r["travel_speed"],
                     plant.joint_q[0], 0.0, 0.0)
        t = tr.inputs(fb, act)
        state.ticks += 1
        q_req = sum(fracs[c] * m.full_flow[c] for c in fracs) * tr.p.flow_margin
        acc_hyd = _clamp((q_req / m.pump_disp - m.idle_rpm) / (m.max_rpm - m.idle_rpm), 0.0, 1.0)
        canon["accelerator"] = _clamp(max(t["accelerator"], acc_hyd), 0.0, 1.0)
        canon["service_brake"] = _clamp(max(t["service_brake"], r["brake"]), 0.0, 1.0)
        canon["direction"] = t["direction"]
        canon["parking_brake"] = 1.0 if r["parking"] >= 0.5 else 0.0
        out = []
        for c in S.inputs:
            y = state.dyn[c.name].step(canon[c.name])
            out.append(_clamp(y, c.lo, c.hi))
        return state, tuple(out)


def make_actuator(p: ActuationProfile, tick_ns: int):
    if p.kind == ProfileKind.CANONICAL:
        return IdentityActuator(p, tick_ns)
    if p.kind == ProfileKind.JOINT_RATE:
        return ServoRateActuator(p, tick_ns)
    return CalibratedActuator(p, tick_ns)


__all__ = ["CalibratedActuator", "ChannelDynamics", "DelayLine", "IdentityActuator",
           "ServoRateActuator", "make_actuator"]
