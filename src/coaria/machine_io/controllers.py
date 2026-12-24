"""Reference low-level controllers INTENT -> RAW (algorithm side). Pure Python.

A controller turns a motion intent (`wheel_loader_intent/0.1`: speed, yaw rate, boom / bucket
rates) into the machine's RAW command, using ONLY what the machine reports: the RAW outputs of
`MachineFeedback` and the sensor frames of the suite named in `controller.feedback`. It never
sees simulator internals or ground truth (checked by tests/test_gt_isolation.py). Before
contract 0.4.0 this component was called the "encoder" (module `coaria.machine_io.encoders`,
now a deprecated shim). "Encoder" alone means a sensor (joint_encoder).

- `TrackerCalibratedController` (kinds ecu, cab_lever, canonical): intent -> articulation
  target (articulated kinematics, geometry articulation limit, default +-40 deg) ->
  `TargetTracker` -> canonical inputs -> inverse calibration -> resolution / saturation -> RAW.
- `RatePassthroughController` (kind joint_rate): articulation rate = kp (target - measured);
  boom / bucket rates and travel speed pass through; brake when the speed intent is ~0.

The method is still called `encode()` (and returns `EncodeInfo`), see `CommandController`.

Intent missing or expired -> "hold" (stop with brake, articulation and implement held).
Feedback missing or older than `sensor_timeout_s` (default 2 command periods) -> the RAW
fallback ("fallback"). Both are controller / simulation conventions.
"""
from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass, field

from coaria.control.path_following import twist_to_articulation
from coaria.control.target_tracking import TargetTracker, TrackerParams
from coaria.core.contracts import Action, SensorFrame, Stamp
from coaria.core.machine import CommandState, MachineCommand, MachineFeedback
from coaria.core.machine_io import ActuationProfile, EncodeInfo, ProfileKind
from coaria.core.naming import module_aliases
from coaria.core.sensors import SensorSuite
from coaria.machine_io.calibration import canonical_to_raw, quantise
from coaria.machines.wheel_loader_io import ArticulatedGeometry, geometry_from_mapping


class FeedbackView:
    """Canonical-schema `MachineFeedback` for the tracker, assembled from the declared
    sources (RAW outputs and sensor frames). Outputs the tracker does not read stay neutral."""

    def __init__(self, p: ActuationProfile) -> None:
        self.p = p
        self.sources = p.controller.sources()
        self.reset()

    def reset(self) -> None:
        self.values: dict[str, tuple[float, int]] = {}  # canonical output -> (value, stamp ns)
        self.epoch: int | None = None
        self.state = CommandState.NO_COMMAND

    def update(self, fb: MachineFeedback | None, sensors: Iterable[SensorFrame] = (),
               epoch: int | None = None) -> None:
        if epoch is not None and epoch != self.epoch:
            self.reset()
            self.epoch = epoch
        if fb is not None and fb.schema_id == self.p.raw.id and (
                self.epoch is None or fb.stamp.epoch == self.epoch):
            named = self.p.raw.named(fb.values, outputs=True)
            self.state = fb.command_state
            for out, (kind, ref) in self.sources.items():
                if kind == "output":
                    self.values[out] = (float(named[ref]), fb.stamp.ns)
        by_sensor = {ref: out for out, (kind, ref) in self.sources.items() if kind == "sensor"}
        for f in sensors:
            out = by_sensor.get(f.name)
            if out is None or (self.epoch is not None and f.stamp.epoch != self.epoch):
                continue
            prev = self.values.get(out)
            if prev is None or f.stamp.ns >= prev[1]:
                self.values[out] = (float(f.payload[0]), f.stamp.ns)

    def age_ns(self, now: Stamp) -> int:
        if len(self.values) < len(self.sources):
            return 1 << 62
        return now.ns - min(ns for _, ns in self.values.values())

    def feedback(self, now: Stamp) -> MachineFeedback | None:
        if len(self.values) < len(self.sources):
            return None
        S = self.p.canonical
        vals = [float(c.neutral) for c in S.outputs]
        for out, (v, _) in self.values.items():
            vals[S.output_index(out)] = v
        return MachineFeedback(now, S.id, tuple(vals), self.state)


@dataclass
class ControllerState:
    tracker: TargetTracker | None
    view: FeedbackView
    art_target: float | None = None
    sequence: int = -1
    epoch: int | None = None
    counts: dict[str, int] = field(default_factory=lambda: {
        "intent": 0, "hold": 0, "fallback": 0, "saturated": 0, "intent_rejected": 0})


class _ControllerBase:
    def __init__(self, p: ActuationProfile, geometry: ArticulatedGeometry) -> None:
        self.p, self.g = p, geometry
        self.timeout_ns = round(float(p.controller.param("sensor_timeout_s",
                                                      2.0 / p.command_hz)) * 1e9)

    def _intent(self, st: ControllerState, intent: MachineCommand | None,
                now: Stamp) -> dict[str, float] | None:
        if intent is None:
            return None
        try:
            if intent.schema_id != self.p.intent.id:
                raise ValueError(f"intent for {intent.schema_id}, expected {self.p.intent.id}")
            self.p.intent.check_inputs(intent.values)
        except ValueError:
            st.counts["intent_rejected"] += 1
            return None
        if not intent.valid_at(now):
            return None
        return self.p.intent.named(intent.values)

    def _begin(self, st: ControllerState, fb: MachineFeedback | None, sensors, now: Stamp | None
               ) -> Stamp:
        if now is None:
            if fb is None:
                raise ValueError("encode needs `now` when there is no feedback")
            now = fb.stamp
        if st.epoch != now.epoch:  # new episode: restart everything
            st.epoch, st.sequence, st.art_target = now.epoch, -1, None
            if st.tracker is not None:
                st.tracker.reset()
            st.view.reset()
        st.view.update(fb, sensors, now.epoch)
        return now

    def _emit(self, st: ControllerState, raw: tuple[float, ...], now: Stamp) -> MachineCommand:
        st.sequence += 1
        return MachineCommand(now, now.ns + self.p.ttl_ns, st.sequence, self.p.raw.id, raw,
                              self.p.raw)

    def _fallback(self, st: ControllerState, now: Stamp):
        st.counts["fallback"] += 1
        if st.tracker is not None:
            st.tracker.reset()
        raw = self.p.raw.fallback_inputs()
        return st, self._emit(st, raw, now), EncodeInfo(self.p.canonical.fallback_inputs(), (),
                                                        "fallback")


class TrackerCalibratedController(_ControllerBase):
    def __init__(self, p: ActuationProfile, geometry: ArticulatedGeometry) -> None:
        if p.kind == ProfileKind.JOINT_RATE:
            raise ValueError("joint_rate profiles use RatePassthroughController")
        super().__init__(p, geometry)
        self.params = TrackerParams(**dict(p.controller.tracker))

    def init(self) -> ControllerState:
        return ControllerState(TargetTracker(self.params), FeedbackView(self.p))

    def encode(self, state: ControllerState, intent: MachineCommand | None,
               fb: MachineFeedback | None, sensors: tuple[SensorFrame, ...] = (),
               now: Stamp | None = None) -> tuple[ControllerState, MachineCommand, EncodeInfo]:
        st = state
        now = self._begin(st, fb, sensors, now)
        cfb = st.view.feedback(now)
        if cfb is None or st.view.age_ns(now) > self.timeout_ns:
            return self._fallback(st, now)
        o = self.p.canonical.named(cfb.values, outputs=True)
        it = self._intent(st, intent, now)
        if it is None:
            st.art_target = None
            target, source = None, "hold"
        else:
            hold = o["articulation_angle"] if st.art_target is None else st.art_target
            st.art_target = twist_to_articulation(
                it["vehicle_velocity"], it["yaw_rate"], self.g.rear_axle_to_hinge_m,
                self.g.hinge_to_front_axle_m, self.g.articulation_limit_rad, hold,
                self.p.intent_timing.v_eps)
            target = Action(now, intent.valid_until_ns, max(0, intent.sequence),
                            it["vehicle_velocity"], st.art_target, it["boom_velocity"],
                            it["bucket_velocity"])
            source = "intent"
        canon_d = st.tracker.inputs(cfb, target)
        canon = tuple(float(canon_d[c.name]) for c in self.p.canonical.inputs)
        raw, sat = canonical_to_raw(self.p, canon)
        st.counts[source] += 1
        st.counts["saturated"] += bool(sat)
        return st, self._emit(st, raw, now), EncodeInfo(canon, sat, source)


class RatePassthroughController(_ControllerBase):
    REQUIRED = ("articulation_rate", "boom_rate", "bucket_rate", "travel_speed", "brake",
                "parking")

    def __init__(self, p: ActuationProfile, geometry: ArticulatedGeometry) -> None:
        if p.kind != ProfileKind.JOINT_RATE:
            raise ValueError("RatePassthroughController needs a joint_rate profile")
        names = {c.name for c in p.raw.inputs}
        missing = [n for n in self.REQUIRED if n not in names]
        if missing:
            raise ValueError(f"{p.schema_id}: raw inputs {missing} missing")
        super().__init__(p, geometry)
        self.kp = float(p.controller.param("articulation_kp", 2.0))

    def init(self) -> ControllerState:
        return ControllerState(None, FeedbackView(self.p))

    def encode(self, state: ControllerState, intent: MachineCommand | None,
               fb: MachineFeedback | None, sensors: tuple[SensorFrame, ...] = (),
               now: Stamp | None = None) -> tuple[ControllerState, MachineCommand, EncodeInfo]:
        st = state
        now = self._begin(st, fb, sensors, now)
        cfb = st.view.feedback(now)
        if cfb is None or st.view.age_ns(now) > self.timeout_ns:
            return self._fallback(st, now)
        art = self.p.canonical.named(cfb.values, outputs=True)["articulation_angle"]
        it = self._intent(st, intent, now)
        r = dict.fromkeys(self.REQUIRED, 0.0)
        if it is None:
            st.art_target, source = None, "hold"
            r["brake"] = 1.0
        else:
            hold = art if st.art_target is None else st.art_target
            st.art_target = twist_to_articulation(
                it["vehicle_velocity"], it["yaw_rate"], self.g.rear_axle_to_hinge_m,
                self.g.hinge_to_front_axle_m, self.g.articulation_limit_rad, hold,
                self.p.intent_timing.v_eps)
            v = it["vehicle_velocity"]
            r.update(articulation_rate=self.kp * (st.art_target - art),
                     boom_rate=it["boom_velocity"], bucket_rate=it["bucket_velocity"],
                     travel_speed=v,
                     brake=1.0 if abs(v) < self.p.intent_timing.v_eps else 0.0)
            source = "intent"
        vals = list(self.p.raw.neutral_inputs())
        for k, v in r.items():
            vals[self.p.raw.input_index(k)] = v
        raw, sat = quantise(self.p, vals)
        st.counts[source] += 1
        st.counts["saturated"] += bool(sat)
        return st, self._emit(st, raw, now), EncodeInfo((), sat, source)


def make_controller(p: ActuationProfile, suite: SensorSuite | None = None,
                 geometry: ArticulatedGeometry | None = None):
    """Reference controller for a profile (checks the suite binding when a suite is given)."""
    if suite is not None:
        from coaria.machine_io.files import bind
        bind(p, suite)
    g = geometry or geometry_from_mapping(dict(p.geometry))
    if p.kind == ProfileKind.JOINT_RATE:
        return RatePassthroughController(p, g)
    return TrackerCalibratedController(p, g)


__all__ = ["ControllerState", "FeedbackView", "RatePassthroughController",
           "TrackerCalibratedController", "make_controller"]

# Deprecated names.
LEGACY_NAMES = {"EncoderState": "ControllerState",
                "TrackerCalibratedEncoder": "TrackerCalibratedController",
                "RatePassthroughEncoder": "RatePassthroughController",
                "_EncoderBase": "_ControllerBase",
                "make_encoder": "make_controller"}
__getattr__ = module_aliases(globals(), LEGACY_NAMES)
