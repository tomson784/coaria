"""Wheel loader drive model: machine-level inputs -> actuator demands.

Maps the `wheel_loader/0.1` inputs (accelerator, brakes, direction, steering, boom and bucket
levers) to what a physics backend applies: a tractive force at the wheels, a brake force,
and joint rate demands with effort limits for articulation, boom and bucket.

Structure (first-order, deliberately simple; every value is PROVISIONAL, not machine data):
- engine: speed follows idle + accelerator * (max - idle) with a lag, droops under pump load;
- hydraulics: one pump (flow = displacement * engine speed); spools with dead band, progressive
  gain and a lag; steering has priority (priority valve); boom and bucket share what remains
  in proportion to demand; joint rate = channel flow / full flow * rate at full flow;
  pump pressure is estimated from the joint loads the backend reports (relief caps it);
- travel: torque-converter-like tractive force falling with speed, scaled by the engine speed
  above idle (plus creep), signed by the direction lever; service / parking brake force.
Pure Python (no NumPy): usable from the Core-free mock and from physics backends alike.
Calibrate against real-machine data (roadmap P8) before trusting responses.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import copysign, exp, radians

from coaria.core.machine import WHEEL_LOADER_SCHEMA, MachineSchema

# Articulation (steering) ANGLE limit, left +, symmetric: +/-40 deg. One shared value for the
# command clamps in COARIA (Mock backends, TargetTracker, policies, Genesis action mode); the
# cad_wl URDF stop is the same +/-40 deg. A loaded URDF with a narrower stop still limits the joint.
# Steering RATE limits are separate (`rate_at_full_flow["steering"]`, backend `steer_rate`).
ARTICULATION_LIMIT_DEG = 40.0
ARTICULATION_LIMIT_RAD = radians(ARTICULATION_LIMIT_DEG)


@dataclass(frozen=True)
class WheelLoaderDriveParams:
    """Provisional parameters of a generic 20 t class loader (all public loaders use them,
    cad_wl included). NOT machine data."""
    mass: float = 21900.0  # kg (provisional 20 t class value)
    # engine
    idle_rpm: float = 800.0
    max_rpm: float = 2100.0
    engine_tau: float = 0.5  # s, speed lag
    droop_rpm: float = 250.0  # rpm lost at full hydraulic load
    # hydraulics
    pump_disp: float = 0.11  # L/rev -> 231 L/min at 2100 rpm
    valve_tau: float = 0.08  # s, spool lag
    dead_band: float = 0.08  # lever fraction with no flow
    gain_exp: float = 1.5  # progressive spool gain
    full_flow: dict = field(default_factory=lambda: {  # L/min for full rate per channel
        "steering": 60.0, "boom": 180.0, "bucket": 140.0})
    rate_at_full_flow: dict = field(default_factory=lambda: {  # rad/s (pos / neg direction)
        "steering": (0.5, 0.5), "boom": (0.35, 0.45), "bucket": (0.8, 0.9)})
    standby_bar: float = 25.0
    relief_bar: float = 280.0
    effort_limit: dict = field(default_factory=lambda: {  # N m at relief pressure (provisional)
        "steering": 4.0e5, "boom": 1.0e6, "bucket": 4.0e5})
    # travel
    stall_force: float = 160e3  # N, tractive force at stall, full throttle
    creep_fraction: float = 0.12  # of stall force at idle in gear
    top_speed: float = 10.0  # m/s where the tractive force reaches zero (auto shift lumped)
    brake_force: float = 180e3  # N, full service brake
    parking_force: float = 120e3  # N
    rolling_coeff: float = 0.03


@dataclass(frozen=True)
class DriveOutput:
    """Actuator demands for one control step (SI units)."""
    engine_speed: float  # rpm
    tractive_force: float  # N along the machine heading (forward +), before brakes
    brake_force: float  # N magnitude, opposes motion (holds the machine near standstill)
    rolling_force: float  # N magnitude of rolling resistance (opposes motion)
    articulation_rate: float  # rad/s demand (left +)
    boom_rate: float  # rad/s demand (raise +)
    bucket_rate: float  # rad/s demand (curl +)
    effort_limits: dict  # channel -> N m available (relief pressure)
    pump_flow: float  # L/min delivered
    pump_pressure: float  # bar (estimate)
    flows: dict  # channel -> L/min
    direction: float  # -1, 0, 1 in effect
    parking_brake: float  # 0 / 1 in effect


class WheelLoaderDrive:
    """Stateful drive model; call `update` once per control step."""

    channels = ("steering", "boom", "bucket")

    def __init__(self, params: WheelLoaderDriveParams | None = None,
                 schema: MachineSchema = WHEEL_LOADER_SCHEMA) -> None:
        self.p = params or WheelLoaderDriveParams()
        self.schema = schema
        self._idx = {n: schema.input_index(n) for n in
                     ("accelerator", "service_brake", "parking_brake", "direction",
                      "steering", "boom_lever", "bucket_lever")}
        self.reset()

    def reset(self) -> None:
        self.engine_rpm = self.p.idle_rpm
        self.spool = {c: 0.0 for c in self.channels}
        self.last: DriveOutput | None = None

    def _spool_flow(self, u: float) -> float:
        """Fraction of full flow demanded by a spool at position u (signed)."""
        a = abs(u)
        if a <= self.p.dead_band:
            return 0.0
        f = ((a - self.p.dead_band) / (1.0 - self.p.dead_band)) ** self.p.gain_exp
        return copysign(f, u)

    def update(self, inputs: tuple[float, ...], dt: float, vehicle_speed: float = 0.0,
               loads: dict | None = None) -> DriveOutput:
        """`inputs`: schema-ordered values (validated upstream). `vehicle_speed`: m/s forward +.
        `loads`: channel -> |joint effort| / effort limit in [0, 1] from the physics (pressure
        estimate and engine droop); missing channels count as unloaded."""
        p = self.p
        g = {n: inputs[i] for n, i in self._idx.items()}
        loads = loads or {}
        # spools (first-order lag toward the lever positions)
        k_v = 1.0 - exp(-dt / p.valve_tau)
        lever = {"steering": g["steering"], "boom": g["boom_lever"], "bucket": g["bucket_lever"]}
        for c in self.channels:
            self.spool[c] += (lever[c] - self.spool[c]) * k_v
        # pump flow from the engine speed; steering priority, then proportional sharing
        q_pump = p.pump_disp * self.engine_rpm
        demand = {c: self._spool_flow(self.spool[c]) * p.full_flow[c] for c in self.channels}
        flows = {}
        q_left = q_pump
        q_steer = min(abs(demand["steering"]), q_left)
        flows["steering"] = copysign(q_steer, demand["steering"])
        q_left -= q_steer
        work = abs(demand["boom"]) + abs(demand["bucket"])
        share = min(1.0, q_left / work) if work > 0 else 0.0
        for c in ("boom", "bucket"):
            flows[c] = demand[c] * share
        rates = {}
        for c in self.channels:
            up, down = p.rate_at_full_flow[c]
            rates[c] = flows[c] / p.full_flow[c] * (up if flows[c] >= 0 else down)
        # pressure estimate from the loaded channels that receive flow (relief caps it)
        active = [min(1.0, max(0.0, loads.get(c, 0.0))) for c in self.channels if flows[c] != 0]
        load = max(active) if active else 0.0
        pressure = p.standby_bar + (p.relief_bar - p.standby_bar) * load
        hyd_frac = min(1.0, sum(abs(f) for f in flows.values()) / max(q_pump, 1e-6)) * load
        # engine speed (lag toward the pedal demand, droop with hydraulic load)
        target = p.idle_rpm + g["accelerator"] * (p.max_rpm - p.idle_rpm) - p.droop_rpm * hyd_frac
        self.engine_rpm += (target - self.engine_rpm) * (1.0 - exp(-dt / p.engine_tau))
        # travel
        direction = g["direction"]
        parking = g["parking_brake"]
        throttle = (self.engine_rpm - p.idle_rpm) / (p.max_rpm - p.idle_rpm)
        if direction == 0.0 or parking >= 1.0:
            traction = 0.0
        else:
            speed_factor = min(1.2, max(0.0, 1.0 - direction * vehicle_speed / p.top_speed))
            level = p.creep_fraction + (1.0 - p.creep_fraction) * max(0.0, throttle)
            traction = direction * p.stall_force * level * speed_factor
        brake = g["service_brake"] * p.brake_force + (p.parking_force if parking >= 1.0 else 0.0)
        out = DriveOutput(
            engine_speed=self.engine_rpm, tractive_force=traction, brake_force=brake,
            rolling_force=p.rolling_coeff * p.mass * 9.81,
            articulation_rate=rates["steering"], boom_rate=rates["boom"],
            bucket_rate=rates["bucket"],
            effort_limits={c: p.effort_limit[c] for c in self.channels},
            pump_flow=q_pump, pump_pressure=pressure, flows=flows,
            direction=direction, parking_brake=parking)
        self.last = out
        return out


def longitudinal_step(v: float, out: DriveOutput, mass: float, dt: float) -> float:
    """Point-mass speed update along the heading (for the mock and tests, not Genesis):
    traction, then brake and rolling resistance oppose motion and can hold the machine still."""
    v1 = v + out.tractive_force / mass * dt
    resist = (out.brake_force + out.rolling_force) / mass * dt
    if abs(v1) <= resist:
        return 0.0
    return v1 - copysign(resist, v1)


__all__ = ["DriveOutput", "WheelLoaderDrive", "WheelLoaderDriveParams", "longitudinal_step"]
