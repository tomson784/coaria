"""Implement (front) sequences: excavator dig-and-dump and wheel loader lift/tilt cycles.

A sequence is a list of steps; each step sets joint targets (a subset; the other joints keep
their last target). For every step the controller builds an S-curve reference (smoothstep)
from the measured angles at the step start to the targets, with a duration set by the joint
rate limits. Two output modes, as external `front_cmd` (com3_msgs/JointCmd) offers:

- position: the reference angle is sent every tick (external sample style: 10 Hz position
  commands, a step is reached when every moved joint is within the tolerance, 0.1 rad).
- velocity: rate = reference rate + kp * (reference - measured), limited per joint (P control
  on the measured joint angles).

A step ends when the reference has arrived and every moved joint is within its tolerance, then
waits `dwell` seconds. A step that does not reach its targets within its timeout fails the
sequence: position mode then holds the last reference, velocity mode sends zero rates. This is
a sample convention.

Joint names and signs follow the external topics (`swing_joint`, `boom_joint`, `arm_joint`,
`bucket_joint` for the excavator; COARIA's provisional `lift_joint`, `tilt_joint` for the
wheel loader). The default angles are provisional sample values, chosen inside the joint
ranges the COARIA external topic bridge reports (see docs); they are not tuned on a real machine.
Inputs are measured joint angles only (`joint_states`), no ground truth.

Pure Python (no NumPy, ROS, simulator): Core-safe.
"""
from __future__ import annotations

import dataclasses
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

from .path_following import clamp as _clamp
from .path_following import wrap_angle

POSITION = "position"
VELOCITY = "velocity"
MODES = (POSITION, VELOCITY)


@dataclass(frozen=True)
class JointSpec:
    max_rate: float  # rad/s used by the reference (and the velocity limit)
    lower: float = -math.inf  # rad; targets are clamped to the range
    upper: float = math.inf
    continuous: bool = False  # swing: errors are wrapped to (-pi, pi]


@dataclass(frozen=True)
class SequenceStep:
    name: str
    targets: Mapping[str, float]  # joint -> angle [rad]
    tolerance: float | None = None  # rad; None = FrontSequenceParams.tolerance
    dwell: float = 0.0  # s to wait after the step is reached
    timeout: float | None = None  # s after the reference arrives; None = params.timeout


@dataclass
class FrontSequenceParams:
    mode: str = POSITION
    tolerance: float = 0.1  # rad (external stack's sample state machine)
    rate_scale: float = 0.8  # fraction of max_rate for the reference peak rate
    kp: float = 1.5  # 1/s, velocity mode
    timeout: float = 15.0  # s after the reference arrives
    min_duration: float = 0.5  # s, shortest reference

    def __post_init__(self) -> None:
        if self.mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}")
        if self.tolerance <= 0 or not 0 < self.rate_scale <= 1 or self.kp < 0 \
                or self.timeout <= 0 or self.min_duration <= 0:
            raise ValueError("invalid front sequence parameters")


@dataclass(frozen=True)
class FrontCommand:
    names: tuple[str, ...]
    values: tuple[float, ...]  # positions [rad] or rates [rad/s] by `mode`
    mode: str
    phase: str  # current step name, "done" or "failed:<step>"

    def as_dict(self) -> dict[str, float]:
        return dict(zip(self.names, self.values))

    @property
    def done(self) -> bool:
        return self.phase == "done"

    @property
    def failed(self) -> bool:
        return self.phase.startswith("failed")


def _smoothstep(u: float) -> tuple[float, float]:
    """s(u) = 3u^2 - 2u^3 on [0, 1] and ds/du; peak ds/du = 1.5."""
    u = _clamp(u, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u), 6.0 * u * (1.0 - u)


class FrontSequencer:
    """Runs `steps` on `joints`. Call `update(t, positions)` at the command rate."""

    def __init__(self, joints: Mapping[str, JointSpec], steps: Sequence[SequenceStep],
                 params: FrontSequenceParams | None = None, *, loops: int = 1) -> None:
        if not steps:
            raise ValueError("a sequence needs at least one step")
        for st in steps:
            unknown = set(st.targets) - set(joints)
            if unknown:
                raise ValueError(f"step {st.name!r}: unknown joints {sorted(unknown)}")
        if loops < 1:
            raise ValueError("loops must be >= 1")
        self.joints = dict(joints)
        self.names = tuple(self.joints)
        self.steps = list(steps)
        self.p = params or FrontSequenceParams()
        self.loops = loops
        self.reset()

    def reset(self) -> None:
        self.index = 0
        self.loop = 0
        self.phase = self.steps[0].name
        self.log: list[tuple[float, str]] = []
        self._target: dict[str, float] | None = None  # last step targets (held joints)
        self._start: dict[str, float] = {}
        self._t0: float | None = None
        self._duration = 0.0
        self._reached_at: float | None = None
        self._ref: dict[str, float] = {}

    @property
    def done(self) -> bool:
        return self.phase == "done"

    @property
    def failed(self) -> bool:
        return self.phase.startswith("failed")

    @property
    def reference(self) -> dict[str, float]:
        """Joint angle references of the latest update (empty before the first)."""
        return dict(self._ref)

    def _err(self, j: str, target: float, q: float) -> float:
        e = target - q
        return wrap_angle(e) if self.joints[j].continuous else e

    def _begin(self, t: float, q: Mapping[str, float]) -> None:
        st = self.steps[self.index]
        if self._target is None:
            self._target = {j: q[j] for j in self.names}
        for j, v in st.targets.items():
            spec = self.joints[j]
            v = wrap_angle(v) if spec.continuous else _clamp(v, spec.lower, spec.upper)
            self._target[j] = v
        self._start = {j: q[j] for j in self.names}
        dur = self.p.min_duration
        for j in st.targets:
            rate = self.p.rate_scale * self.joints[j].max_rate
            dur = max(dur, 1.5 * abs(self._err(j, self._target[j], q[j])) / rate)
        self._t0, self._duration, self._reached_at = t, dur, None
        self.phase = st.name
        self.log.append((t, st.name))

    def _reference(self, t: float) -> tuple[dict[str, float], dict[str, float]]:
        st = self.steps[self.index]
        s, ds = _smoothstep((t - self._t0) / self._duration)
        ref, rate = {}, {}
        for j in self.names:
            if j in st.targets:
                d = self._err(j, self._target[j], self._start[j])
                r = self._start[j] + s * d
                ref[j] = wrap_angle(r) if self.joints[j].continuous else r
                rate[j] = ds * d / self._duration
            else:  # held joints: their last target
                ref[j], rate[j] = self._target[j], 0.0
        return ref, rate

    def _hold(self, q: Mapping[str, float]) -> FrontCommand:
        if self.p.mode == POSITION:
            vals = tuple(self._ref.get(j, q[j]) for j in self.names)
        else:
            vals = (0.0,) * len(self.names)
        return FrontCommand(self.names, vals, self.p.mode, self.phase)

    def update(self, t: float, positions: Mapping[str, float]) -> FrontCommand:
        """`t` in seconds (any monotonic clock), `positions` = measured joint angles (all
        joints of the sequencer). Returns the command for this tick."""
        missing = [j for j in self.names if j not in positions]
        if missing:
            raise KeyError(f"joint positions missing: {missing}")
        q = {j: float(positions[j]) for j in self.names}
        if self.done or self.failed:
            return self._hold(q)
        if self._t0 is None:
            self._begin(t, q)
        st = self.steps[self.index]
        ref, rate = self._reference(t)
        self._ref = ref
        arrived = t - self._t0 >= self._duration
        if arrived:
            tol = self.p.tolerance if st.tolerance is None else st.tolerance
            ok = all(abs(self._err(j, self._target[j], q[j])) <= tol for j in st.targets)
            if ok and self._reached_at is None:
                self._reached_at = t
            if self._reached_at is not None and t - self._reached_at >= st.dwell:
                return self._next(t, q)
            timeout = self.p.timeout if st.timeout is None else st.timeout
            if self._reached_at is None and t - self._t0 - self._duration > timeout:
                self.phase = f"failed:{st.name}"
                self.log.append((t, self.phase))
                return self._hold(q)
        return self._command(q, ref, rate)

    def _next(self, t: float, q: Mapping[str, float]) -> FrontCommand:
        self.index += 1
        if self.index >= len(self.steps):
            self.loop += 1
            if self.loop >= self.loops:
                self.phase = "done"
                self.log.append((t, "done"))
                self._ref = dict(self._target)
                return self._hold(q)
            self.index = 0
        self._begin(t, q)
        ref, rate = self._reference(t)
        self._ref = ref
        return self._command(q, ref, rate)

    def _command(self, q, ref, rate) -> FrontCommand:
        if self.p.mode == POSITION:
            return FrontCommand(self.names, tuple(ref[j] for j in self.names), POSITION,
                                self.phase)
        out = []
        for j in self.names:
            vmax = self.joints[j].max_rate
            out.append(_clamp(rate[j] + self.p.kp * self._err(j, ref[j], q[j]), -vmax, vmax))
        return FrontCommand(self.names, tuple(out), VELOCITY, self.phase)


# ------------------------------------------------------------------ machines
# External excavator joints. Ranges: the external-side limits the COARIA external topic bridge derives for
# cad_backhoe (boom + = down, arm + = crowd with a 1.0 rad offset; see docs/ext_topics_bridge.md),
# intersected with the reference excavator ranges (boom -1.137..1.0, arm 0.594..2.687, bucket
# -0.622..2.372) so a sample never asks either machine for an angle outside its range.
# Swing: the COARIA bridge's swing is limited to +-pi (not continuous), so the sample treats
# it as a limited joint too: a target is reached the same way the bridge moves (no wrap
# across +-pi). Rates: below the cad_backhoe joint speeds (0.7, 0.4, 0.5, 0.8 rad/s).
# Provisional.
EXCAVATOR_JOINTS: dict[str, JointSpec] = {
    "swing_joint": JointSpec(0.5, -math.pi, math.pi),
    "boom_joint": JointSpec(0.35, -0.61, 0.69),
    "arm_joint": JointSpec(0.45, 0.60, 2.30),
    "bucket_joint": JointSpec(0.7, -0.62, 1.65),
}

# COARIA wheel loader (provisional, not in the external topic set): lift + = up, tilt + = curl (rack back).
# Ranges: boom -20..87 deg, bucket -100..50 deg (set for the generated loader removed 2026-12-19;
# wider than the cad_wl stops, boom 0..85 / bucket -100..40 deg, which still limit the joints);
# rates below the nominal valve
# rates at full flow (boom 0.35 / 0.45, bucket 0.8 / 0.9 rad/s). Provisional.
WHEEL_LOADER_JOINTS: dict[str, JointSpec] = {
    "lift_joint": JointSpec(0.3, math.radians(-20.0), math.radians(87.0)),
    "tilt_joint": JointSpec(0.6, math.radians(-100.0), math.radians(50.0)),
}


@dataclass
class ExcavatorCycle:
    """Dig-and-dump cycle angles (external convention: swing + CCW, boom + lowers, arm + crowds,
    bucket + curls). Provisional sample values."""
    pile_swing: float = 0.0  # rad, swing angle facing the pile
    dump_swing: float = math.radians(90.0)  # rad, swing angle facing the dump point
    reach: dict = field(default_factory=lambda: {
        "boom_joint": -0.3, "arm_joint": 0.8, "bucket_joint": -0.3})  # arm out, bucket open
    lower: dict = field(default_factory=lambda: {"boom_joint": 0.4})
    crowd: dict = field(default_factory=lambda: {"arm_joint": 1.8})
    curl: dict = field(default_factory=lambda: {"bucket_joint": 1.4})
    lift: dict = field(default_factory=lambda: {"boom_joint": -0.5})
    dump: dict = field(default_factory=lambda: {"arm_joint": 1.0, "bucket_joint": -0.4})

    def steps(self) -> list[SequenceStep]:
        return [
            SequenceStep("swing_to_pile", {"swing_joint": self.pile_swing}),
            SequenceStep("reach", dict(self.reach)),
            SequenceStep("lower_boom", dict(self.lower)),
            SequenceStep("crowd_arm", dict(self.crowd)),
            SequenceStep("curl_bucket", dict(self.curl)),
            SequenceStep("raise_boom", dict(self.lift)),
            SequenceStep("swing_to_dump", {"swing_joint": self.dump_swing}),
            SequenceStep("dump", dict(self.dump), dwell=0.5),
            SequenceStep("swing_back", {"swing_joint": self.pile_swing}),
        ]


@dataclass
class WheelLoaderCycle:
    """Lift / tilt cycle (COARIA wheel loader convention: lift + up, tilt + curl)."""
    carry: dict = field(default_factory=lambda: {"lift_joint": 0.0, "tilt_joint": 0.3})
    raise_: dict = field(default_factory=lambda: {"lift_joint": 1.0})
    rack_back: dict = field(default_factory=lambda: {"tilt_joint": 0.6})
    dump: dict = field(default_factory=lambda: {"tilt_joint": -0.6})
    level: dict = field(default_factory=lambda: {"tilt_joint": 0.0})
    lower: dict = field(default_factory=lambda: {"lift_joint": 0.0})

    def steps(self) -> list[SequenceStep]:
        return [
            SequenceStep("carry", dict(self.carry)),
            SequenceStep("rack_back", dict(self.rack_back)),
            SequenceStep("raise", dict(self.raise_)),
            SequenceStep("dump", dict(self.dump), dwell=0.5),
            SequenceStep("level", dict(self.level)),
            SequenceStep("lower", dict(self.lower)),
        ]


def steps_from_obj(obj) -> list[SequenceStep]:
    """Steps from a list of {"name":, "targets": {joint: rad}, "tolerance":, "dwell":,
    "timeout":} (or a mapping with a "steps" list; the YAML layout of examples/ros2_ext_topics)."""
    if isinstance(obj, dict):
        obj = obj.get("steps")
    if not isinstance(obj, (list, tuple)) or not obj:
        raise ValueError("steps must be a non-empty list")
    out = []
    for i, s in enumerate(obj):
        targets = {str(k): float(v) for k, v in dict(s["targets"]).items()}
        if not all(math.isfinite(v) for v in targets.values()):
            raise ValueError(f"step {i}: targets must be finite")
        out.append(SequenceStep(str(s.get("name", f"step{i}")), targets,
                                None if s.get("tolerance") is None else float(s["tolerance"]),
                                float(s.get("dwell", 0.0)),
                                None if s.get("timeout") is None else float(s["timeout"])))
    return out


MACHINES = {
    "excavator": (EXCAVATOR_JOINTS, lambda: ExcavatorCycle().steps()),
    "wheel_loader": (WHEEL_LOADER_JOINTS, lambda: WheelLoaderCycle().steps()),
}


def make_sequencer(kind: str, *, mode: str = POSITION, steps=None, loops: int = 1,
                   params: FrontSequenceParams | None = None) -> FrontSequencer:
    if kind not in MACHINES:
        raise ValueError(f"kind must be one of {sorted(MACHINES)}")
    joints, default_steps = MACHINES[kind]
    if params is None:
        p = FrontSequenceParams(mode=mode)
    else:  # a copy: the caller's params stay as they were
        p = dataclasses.replace(params, mode=mode)
    return FrontSequencer(joints, steps if steps is not None else default_steps(), p,
                          loops=loops)


class JointModel:
    """First-order joint response for tests (not the simulator): position mode moves toward
    the command at the joint rate limit; velocity mode integrates the (limited) rate."""

    def __init__(self, joints: Mapping[str, JointSpec], q0: Mapping[str, float],
                 lag: float = 0.1) -> None:
        self.joints = dict(joints)
        self.q = {j: float(q0[j]) for j in joints}
        self.lag = lag

    def step(self, cmd: FrontCommand, dt: float) -> None:
        for j, v in cmd.as_dict().items():
            spec = self.joints[j]
            if cmd.mode == POSITION:
                e = v - self.q[j]
                if spec.continuous:
                    e = wrap_angle(e)
                rate = _clamp(e / max(self.lag, dt), -spec.max_rate * 1.3, spec.max_rate * 1.3)
            else:
                rate = _clamp(v, -spec.max_rate * 1.3, spec.max_rate * 1.3)
            q = self.q[j] + rate * dt
            self.q[j] = wrap_angle(q) if spec.continuous else _clamp(q, spec.lower, spec.upper)
