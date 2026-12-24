"""Target tracking: 4-value `Action` targets -> `wheel_loader/0.1` machine-level inputs.

The reference implementation of the tracking layer (docs/interface_contract.md, machine-level commands: planner / rules -> targets ->
tracking -> MachineCommand -> machine). It reads `MachineFeedback` only (quantities a real
machine reports; no ground truth) and produces pedal / lever inputs:

- travel: signed PI on the vehicle speed error gives a demanded tractive force (fraction of the
  nominal stall force, plus rolling resistance). The accelerator is the pedal that would give
  that force at steady engine speed; the service brake takes away whatever the engine is
  expected to deliver beyond it. The expected force comes from an internal first-order model
  of the engine speed driven by the tracker's own accelerator commands (the engine lags the
  pedal, and the accelerator may be raised for hydraulic flow): without this the engine kept
  pushing after the speed was reached and the speed overshot (0.8 m/s -> 1.19 m/s on Genesis
  with an earlier generated wheel loader, since removed, with the boom raising, 2026-12-07). The
  direction lever follows the sign of the target speed; reversing while still moving the other way goes through neutral with the brake
  applied first. A target speed of ~0 selects neutral and holds the machine with the brake.
- articulation: the steering valve commands an articulation RATE, so the angle target is
  turned into a rate demand (P control, limited) and then into a lever value.
- boom / bucket: rate targets. Feedforward through the inverse of the nominal valve map
  (dead band, progressive gain, rate at full flow) plus a bounded integral correction from the
  measured rate (finite difference of the reported angles). Zero target -> lever released.
- engine: hydraulic flow comes from the engine speed, so the accelerator is raised to the
  speed the nominal pump needs for the demanded flow (max with the travel demand).

The feedforward uses NOMINAL drive parameters (`WheelLoaderDriveParams` by default): this is
the controller's model of the machine, not ground truth, and it is as provisional as those
parameters. Targets come with the `Action` time rules; an expired or missing target makes the
tracker hold (speed 0 with brake, articulation and implement held). That is a simulation /
controller convention.

Pure Python (no NumPy, ROS, simulator): Core-safe.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import copysign, exp

from coaria.core.contracts import Action, Observation, RobotState
from coaria.core.machine import (
    WHEEL_LOADER_SCHEMA,
    ChannelSpec,
    MachineCommand,
    MachineFeedback,
    MachineSchema,
    SchemaRole,
)
from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD, WheelLoaderDriveParams

# Targets as a schema so that they travel with the same header (stamp, epoch, sequence,
# expiry) and validation as machine commands (e.g. over the generic ROS 2 MachineCommand
# message on /<machine>/target). Ranges are PROVISIONAL and generous: they reject nonsense,
# they are not machine limits.
TARGET_SCHEMA = MachineSchema(
    machine="wheel_loader_target", version="0.1",
    inputs=(
        ChannelSpec("target_vehicle_velocity", "m/s", -15.0, 15.0, doc="forward positive"),
        ChannelSpec("target_articulation_angle", "rad", -1.0, 1.0, doc="left positive"),
        ChannelSpec("target_boom_velocity", "rad/s", -2.0, 2.0, doc="raise positive"),
        ChannelSpec("target_bucket_velocity", "rad/s", -3.0, 3.0, doc="curl positive"),
    ),
    outputs=(),
    role=SchemaRole.TARGET,
)


def action_to_target_command(action: Action) -> MachineCommand:
    """Action -> target command (same stamp / expiry / sequence). Raises ValueError when a
    value is outside the provisional target ranges."""
    return MachineCommand(action.stamp, action.valid_until_ns, action.sequence,
                          TARGET_SCHEMA.id, tuple(float(v) for v in action.values),
                          TARGET_SCHEMA)


def target_command_to_action(cmd: MachineCommand) -> Action:
    if cmd.schema_id != TARGET_SCHEMA.id:
        raise ValueError(f"expected a {TARGET_SCHEMA.id} command, got {cmd.schema_id}")
    TARGET_SCHEMA.check_inputs(cmd.values)
    return Action(cmd.stamp, cmd.valid_until_ns, cmd.sequence, *cmd.values)


def observation_from_feedback(fb: MachineFeedback,
                              schema: MachineSchema = WHEEL_LOADER_SCHEMA) -> Observation:
    """An `Observation` built from machine feedback only (for target-level policies such as
    `WheelLoaderDigPolicy` running on the ROS 2 side)."""
    if fb.schema_id != schema.id:
        raise ValueError(f"feedback for {fb.schema_id}, expected {schema.id}")
    o = schema.named(fb.values, outputs=True)
    state = RobotState(o["vehicle_speed"], o["articulation_angle"], o["boom_angle"],
                       o["bucket_angle"])
    return Observation(fb.stamp, state, machine=fb)


@dataclass(frozen=True)
class TrackerParams:
    """Controller gains (PROVISIONAL; tuned on the mock, checked on Genesis with an
    earlier generated wheel loader, since removed; on cad_wl only by the host test
    tests/test_target_tracking.py::test_tracker_on_genesis_cad_wl, which passes)."""
    command_valid_ns: int = 100_000_000  # expiry of the produced commands (100 ms)
    # travel
    v_eps: float = 0.05  # m/s; |target| below this selects neutral + brake
    kp_v: float = 1.5  # demanded force (fraction of the nominal stall force) per m/s
    ki_v: float = 1.5  # same, per m
    shift_speed: float = 0.2  # m/s; moving the other way faster than this: brake in neutral
    shift_brake: float = 0.6
    stop_brake: float = 0.3  # brake while holding at ~0 speed target
    stop_brake_gain: float = 0.5  # extra brake per m/s while stopping
    # articulation (angle target -> rate demand)
    k_art: float = 3.0  # 1/s
    art_tol: float = 0.005  # rad; inside: lever released
    # boom / bucket rate
    rate_eps: float = 0.005  # rad/s; |target| below this releases the lever
    ki_rate: float = 1.0  # lever per rad of accumulated rate error
    i_rate_lim: float = 0.3  # bound of the integral lever correction
    rate_tau: float = 0.05  # s; low-pass of the measured joint rates
    # engine for hydraulics
    flow_margin: float = 1.2


def _clamp(x: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, x))


class TargetTracker:
    """Stateful tracker; call `command` (or `inputs`) once per control period with the latest
    feedback and the latest target `Action` (None if there is none)."""

    def __init__(self, params: TrackerParams | None = None,
                 model: WheelLoaderDriveParams | None = None,
                 schema: MachineSchema = WHEEL_LOADER_SCHEMA, first_sequence: int = 0) -> None:
        if schema.id != WHEEL_LOADER_SCHEMA.id:
            raise ValueError(f"TargetTracker supports {WHEEL_LOADER_SCHEMA.id}, not {schema.id}")
        self.p = params or TrackerParams()
        self.model = model or WheelLoaderDriveParams()
        self.schema = schema
        self.sequence = first_sequence - 1  # last sequence produced
        self.reset()

    def reset(self) -> None:
        self._clock: tuple | None = None  # (domain, epoch) of the feedback being tracked
        self._last_ns: int | None = None
        self._q_prev: dict[str, float] = {}
        self._rate: dict[str, float] = {"boom": 0.0, "bucket": 0.0}
        self._i_v = 0.0
        self._i_rate: dict[str, float] = {"boom": 0.0, "bucket": 0.0}
        self._rpm_hat = self.model.idle_rpm  # internal engine-speed model (not feedback)
        self._acc_prev = 0.0  # accelerator of the previous command (drives the model)
        self.target_state = "none"  # "none" | "active" | "expired"
        self.last: dict[str, float] = {}

    # ------------------------------------------------------------------ helpers
    def lever_for_rate(self, channel: str, rate: float) -> tuple[float, float]:
        """Nominal lever for a joint rate and the fraction of full flow it demands."""
        m = self.model
        if rate == 0.0:
            return 0.0, 0.0
        up, down = m.rate_at_full_flow[channel]
        frac = min(1.0, abs(rate) / (up if rate > 0 else down))
        lever = m.dead_band + (1.0 - m.dead_band) * frac ** (1.0 / m.gain_exp)
        return copysign(min(1.0, lever), rate), frac

    _lever_for = lever_for_rate  # former private name

    def _estimate(self, fb: MachineFeedback, o: dict[str, float]) -> float:
        """Update the joint-rate estimates; returns dt (s) since the previous feedback."""
        clock = (fb.stamp.domain, fb.stamp.epoch)
        if clock != self._clock:  # first feedback or new episode: restart the estimator
            self.reset()
            self._clock = clock
        dt = 0.0 if self._last_ns is None else (fb.stamp.ns - self._last_ns) / 1e9
        if dt < 0:
            raise ValueError("feedback stamp went backwards within an epoch")
        if dt > 0:
            k = 1.0 - exp(-dt / self.p.rate_tau)
            for j in ("boom", "bucket"):
                raw = (o[f"{j}_angle"] - self._q_prev[j]) / dt
                self._rate[j] += (raw - self._rate[j]) * k
        self._last_ns = fb.stamp.ns
        self._q_prev = {"boom": o["boom_angle"], "bucket": o["bucket_angle"]}
        return dt

    # ------------------------------------------------------------------ control law
    def inputs(self, fb: MachineFeedback, target: Action | None) -> dict[str, float]:
        """Machine inputs (by channel name) for this control period."""
        if fb.schema_id != self.schema.id:
            raise ValueError(f"feedback for {fb.schema_id}, tracker expects {self.schema.id}")
        p, m = self.p, self.model
        o = self.schema.named(fb.values, outputs=True)
        dt = self._estimate(fb, o)
        v = o["vehicle_speed"]
        if dt > 0:  # engine speed under the previous accelerator command (nominal lag)
            n_t = m.idle_rpm + self._acc_prev * (m.max_rpm - m.idle_rpm)
            self._rpm_hat += (n_t - self._rpm_hat) * (1.0 - exp(-dt / m.engine_tau))
        if target is not None and target.valid_at(fb.stamp):
            self.target_state = "active"
            v_t, art_t, boom_t, bucket_t = target.values
            # angle limit on commanded targets only (the hold below keeps the measured angle)
            art_t = _clamp(art_t, -ARTICULATION_LIMIT_RAD, ARTICULATION_LIMIT_RAD)
        else:
            if target is not None or self.target_state == "active":
                self.target_state = "expired"
            v_t, art_t, boom_t, bucket_t = 0.0, o["articulation_angle"], 0.0, 0.0

        # travel ---------------------------------------------------------------------------
        want = 1.0 if v_t > p.v_eps else (-1.0 if v_t < -p.v_eps else 0.0)
        acc_travel = brake = 0.0
        if want == 0.0:
            direction = 0.0
            brake = min(1.0, p.stop_brake + p.stop_brake_gain * abs(v))
            self._i_v = 0.0
        elif want * v < -p.shift_speed:  # still moving the other way: stop in neutral first
            direction = 0.0
            brake = p.shift_brake
            self._i_v = 0.0
        else:
            direction = want
            e = want * (v_t - v)  # speed error along the selected direction
            u = p.kp_v * e + self._i_v
            if -1.0 < u < 1.0 or (u >= 1.0 and e < 0) or (u <= -1.0 and e > 0):
                self._i_v = _clamp(self._i_v + p.ki_v * e * dt, -1.0, 1.0)  # anti-windup
                u = p.kp_v * e + self._i_v
            u = _clamp(u, -1.0, 1.0)
            acc_travel, brake = self._travel(u, want * v)

        # articulation (angle -> rate demand -> lever) --------------------------------------
        art_err = art_t - o["articulation_angle"]
        up = m.rate_at_full_flow["steering"][0]
        art_rate = 0.0 if abs(art_err) < p.art_tol else _clamp(p.k_art * art_err, -up, up)
        steering, f_steer = self._lever_for("steering", art_rate)

        # boom / bucket (rate feedforward + bounded integral) -------------------------------
        levers, fracs = {}, {"steering": f_steer}
        for j, r_t in (("boom", boom_t), ("bucket", bucket_t)):
            if abs(r_t) < p.rate_eps:
                levers[j], fracs[j] = 0.0, 0.0
                self._i_rate[j] = 0.0
                continue
            ff, fracs[j] = self._lever_for(j, r_t)
            err = r_t - self._rate[j]
            if abs(ff + self._i_rate[j]) < 1.0 or (ff + self._i_rate[j]) * err < 0:  # anti-windup
                self._i_rate[j] = _clamp(self._i_rate[j] + p.ki_rate * err * dt,
                                         -p.i_rate_lim, p.i_rate_lim)
            lever = ff + self._i_rate[j]
            if lever * r_t <= 0:  # never push the spool the wrong way through the dead band
                lever = 0.0
            levers[j] = _clamp(lever, -1.0, 1.0)

        # engine speed for the demanded hydraulic flow --------------------------------------
        q_req = sum(fracs[c] * m.full_flow[c] for c in fracs) * p.flow_margin
        rpm_req = q_req / m.pump_disp
        acc_hyd = _clamp((rpm_req - m.idle_rpm) / (m.max_rpm - m.idle_rpm), 0.0, 1.0)

        acc = _clamp(max(acc_travel, acc_hyd), 0.0, 1.0)
        self._acc_prev = acc
        out = {"accelerator": acc,
               "service_brake": _clamp(brake, 0.0, 1.0), "parking_brake": 0.0,
               "direction": direction, "steering": _clamp(steering, -1.0, 1.0),
               "boom_lever": levers["boom"], "bucket_lever": levers["bucket"]}
        self.last = {**out, "acc_travel": acc_travel, "acc_hyd": acc_hyd,
                     "rpm_model": self._rpm_hat, "boom_rate_est": self._rate["boom"],
                     "bucket_rate_est": self._rate["bucket"],
                     "target_vehicle_velocity": v_t, "target_articulation_angle": art_t,
                     "target_boom_velocity": boom_t, "target_bucket_velocity": bucket_t}
        return out

    def _travel(self, u: float, v_dir: float) -> tuple[float, float]:
        """(accelerator, service brake) for a demanded force `u` (fraction of the nominal stall
        force, along the selected direction) at speed `v_dir` along that direction. The pedal
        gives the demand at steady engine speed; the brake removes the force the modelled
        engine speed (lagging the pedal, possibly raised for hydraulics) is expected to give
        beyond the demand. Rolling resistance is part of the demand."""
        m = self.model
        sf = _clamp(1.0 - v_dir / m.top_speed, 0.0, 1.2)  # same shape as the nominal model
        rolling = m.rolling_coeff * m.mass * 9.81
        f_req = u * m.stall_force + (rolling if v_dir >= 0.0 else -rolling)
        if sf <= 0.0:  # at/above the nominal top speed the drive gives no force; still brake
            return 0.0, _clamp(-f_req / m.brake_force, 0.0, 1.0)
        level = f_req / (m.stall_force * sf)
        acc_travel = _clamp((level - m.creep_fraction) / (1.0 - m.creep_fraction), 0.0, 1.0)
        throttle = _clamp((self._rpm_hat - m.idle_rpm) / (m.max_rpm - m.idle_rpm), 0.0, 1.0)
        f_drv = m.stall_force * (m.creep_fraction + (1.0 - m.creep_fraction) * throttle) * sf
        return acc_travel, _clamp((f_drv - f_req) / m.brake_force, 0.0, 1.0)

    def command(self, fb: MachineFeedback, target: Action | None) -> MachineCommand:
        """A `MachineCommand` stamped with the feedback time, valid for `command_valid_ns`,
        with the next sequence number."""
        values = self.inputs(fb, target)
        self.sequence += 1
        return self.schema.command(fb.stamp, fb.stamp.ns + self.p.command_valid_ns,
                                   self.sequence, **values)


__all__ = ["TARGET_SCHEMA", "TargetTracker", "TrackerParams", "action_to_target_command",
           "observation_from_feedback", "target_command_to_action"]
