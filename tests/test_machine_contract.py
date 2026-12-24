"""Machine-level command contract, the wheel loader drive model and the mock
machine backend. Pure Python: no simulator."""
import math

import pytest

from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine import (
    WHEEL_LOADER_SCHEMA as S,
)
from coaria.core.machine import (
    CommandState,
    MachineCommand,
    validate_command,
)
from coaria.machines.wheel_loader import WheelLoaderDrive, longitudinal_step

T0 = Stamp(0, ClockDomain.SIM, 1)


def test_schema_command_defaults_and_lookup():
    c = S.command(T0, 100, 0, accelerator=0.4, direction=1.0)
    assert c.schema_id == "wheel_loader/0.1"
    assert c.value("accelerator") == 0.4 and c.value("direction") == 1.0
    assert c.value("service_brake") == 0.0 and c.value("boom_lever") == 0.0  # released
    fb = S.named(S.fallback_inputs())
    assert fb["service_brake"] == 1.0 and fb["direction"] == 0.0 and fb["accelerator"] == 0.0
    with pytest.raises(KeyError):
        S.command(T0, 100, 0, throttle=1.0)


@pytest.mark.parametrize("name,value", [
    ("accelerator", 1.5), ("accelerator", -0.1), ("steering", 1.01), ("direction", 0.5),
    ("parking_brake", 0.3), ("boom_lever", math.nan), ("bucket_lever", math.inf)])
def test_out_of_range_inputs_are_rejected_not_clamped(name, value):
    with pytest.raises(ValueError):
        S.command(T0, 100, 0, **{name: value})


def test_command_header_rules():
    with pytest.raises(ValueError):  # expiry must be after the stamp
        S.command(T0, 0, 0)
    with pytest.raises(ValueError):
        S.command(T0, 100, -1)
    c = S.command(T0, 100, 3)
    validate_command(c, S, Stamp(50, ClockDomain.SIM, 1), last_sequence=2)
    for now, last in ((Stamp(100, ClockDomain.SIM, 1), 2),  # expired (exclusive)
                      (Stamp(50, ClockDomain.SIM, 2), 2),  # other epoch
                      (Stamp(50, ClockDomain.ROS, 1), 2),  # other clock
                      (Stamp(50, ClockDomain.SIM, 1), 3)):  # sequence not increasing
        with pytest.raises(ValueError):
            validate_command(c, S, now, last)
    other = MachineCommand(T0, 100, 4, "backhoe/0.1", S.neutral_inputs())
    with pytest.raises(ValueError):
        validate_command(other, S, Stamp(50, ClockDomain.SIM, 1), 3)


# ------------------------------------------------------------------ drive model
def inputs(**kw):
    return S.command(T0, 100, 0, **kw).values


def run(drive, n, dt=0.01, v=0.0, **kw):
    out = None
    for _ in range(n):
        out = drive.update(inputs(**kw), dt, v)
    return out


def test_dead_band_and_full_lever_rates():
    d = WheelLoaderDrive()
    out = run(d, 100, boom_lever=0.05, bucket_lever=-0.05, steering=0.07)
    assert out.boom_rate == 0 and out.bucket_rate == 0 and out.articulation_rate == 0
    d = WheelLoaderDrive()
    out = run(d, 300, accelerator=1.0, boom_lever=1.0)  # engine up, spool settled
    assert out.boom_rate == pytest.approx(d.p.rate_at_full_flow["boom"][0], rel=1e-3)
    out = run(d, 300, accelerator=1.0, boom_lever=-1.0)
    assert out.boom_rate == pytest.approx(-d.p.rate_at_full_flow["boom"][1], rel=1e-3)


def test_flow_sharing_with_steering_priority_at_idle():
    d = WheelLoaderDrive()
    out = run(d, 200, steering=1.0, boom_lever=1.0, bucket_lever=1.0)  # idle: 88 L/min
    p = d.p
    assert out.pump_flow == pytest.approx(p.pump_disp * p.idle_rpm, rel=1e-3)
    assert out.flows["steering"] == pytest.approx(p.full_flow["steering"], rel=1e-3)
    assert sum(abs(f) for f in out.flows.values()) == pytest.approx(out.pump_flow, rel=1e-6)
    # boom and bucket share the rest in proportion to their demand
    assert out.flows["boom"] / out.flows["bucket"] == pytest.approx(
        p.full_flow["boom"] / p.full_flow["bucket"], rel=1e-6)
    assert out.boom_rate < p.rate_at_full_flow["boom"][0] * 0.5  # slowed by the shared pump


def test_engine_lag_and_pressure_from_load():
    d = WheelLoaderDrive()
    out = run(d, 10, accelerator=1.0)  # 0.1 s: far from max rpm
    assert d.p.idle_rpm < out.engine_speed < d.p.idle_rpm + 0.3 * (d.p.max_rpm - d.p.idle_rpm)
    out = run(d, 600, accelerator=1.0)  # 6 s = 12 time constants
    assert out.engine_speed == pytest.approx(d.p.max_rpm, rel=1e-3)
    assert out.pump_pressure == d.p.standby_bar
    out = d.update(inputs(accelerator=1.0, boom_lever=1.0), 0.01, 0.0, loads={"boom": 2.0})
    assert out.pump_pressure == d.p.relief_bar  # capped at relief
    for _ in range(300):  # sustained full load droops the engine
        out = d.update(inputs(accelerator=1.0, boom_lever=1.0), 0.01, 0.0, loads={"boom": 1.0})
    assert out.engine_speed < d.p.max_rpm - 0.5 * d.p.droop_rpm


def test_pressure_ignores_held_joint_load_and_limits_stay_at_relief():
    """A joint held by the check valve (no flow) does not raise the pump pressure estimate,
    and the effort limits handed to the physics do not depend on the load (relief values).
    Seen in scripts/measure_dig_stall.py: bucket held in the pile at 0.66 load, 25 bar."""
    d = WheelLoaderDrive()
    run(d, 100, accelerator=1.0)
    out = d.update(inputs(accelerator=1.0), 0.01, 0.0, loads={"bucket": 1.0})
    assert out.flows["bucket"] == 0.0
    assert out.pump_pressure == d.p.standby_bar
    run(d, 20, accelerator=1.0, bucket_lever=1.0)  # spool open
    out = d.update(inputs(accelerator=1.0, bucket_lever=1.0), 0.01, 0.0, loads={"bucket": 1.0})
    assert out.flows["bucket"] > 0.0
    assert out.pump_pressure == d.p.relief_bar
    assert out.effort_limits == d.p.effort_limit


def simulate(cmds, seconds, v0=0.0, dt=0.01):
    d = WheelLoaderDrive()
    v = v0
    for _ in range(round(seconds / dt)):
        out = d.update(inputs(**cmds), dt, v)
        v = longitudinal_step(v, out, d.p.mass, dt)
    return v, out


def test_travel_direction_neutral_brakes():
    v, _ = simulate({"accelerator": 1.0, "direction": 1.0}, 3.0)
    assert v > 3.0
    v, _ = simulate({"accelerator": 1.0, "direction": -1.0}, 3.0)
    assert v < -3.0
    v, out = simulate({"accelerator": 1.0, "direction": 0.0}, 3.0)
    assert v == 0.0 and out.tractive_force == 0.0
    v, _ = simulate({"accelerator": 1.0, "direction": 1.0, "parking_brake": 1.0}, 3.0)
    assert v == 0.0
    # creep in gear at idle, held by a light service brake
    v, _ = simulate({"direction": 1.0}, 3.0)
    assert v > 0.3
    v, _ = simulate({"direction": 1.0, "service_brake": 0.3}, 3.0)
    assert v == 0.0
    # full brake from 5 m/s stops within about 1 s
    v, _ = simulate({"service_brake": 1.0}, 1.0, v0=5.0)
    assert v == 0.0


# ------------------------------------------------------------------ mock machine backend
def test_mock_machine_loop_expiry_and_feedback():
    b = MockMachineBackend()
    with pytest.raises(RuntimeError):
        b.observe()
    b.connect()
    obs = b.observe()
    assert obs.machine.command_state == CommandState.NO_COMMAND
    seq = 0
    for _ in range(200):  # 2 s: forward, boom up, steer left
        seq += 1
        b.send_command(S.command(obs.stamp, obs.stamp.ns + 50_000_000, seq, accelerator=0.8,
                                 direction=1.0, boom_lever=1.0, steering=1.0))
        obs = b.step()
    fb = S.named(obs.machine.values, outputs=True)
    assert obs.machine.command_state == CommandState.ACTIVE and obs.machine.last_sequence == seq
    assert fb["vehicle_speed"] > 1.0 and fb["boom_angle"] > 0.1 and fb["articulation_angle"] > 0.1
    assert fb["engine_speed"] > 1200 and fb["direction_state"] == 1.0
    assert obs.state.vehicle_velocity == fb["vehicle_speed"]
    # no new commands: the last one expires after 50 ms, fallback brakes to a stop
    obs = b.step(10)
    assert obs.machine.command_state == CommandState.EXPIRED
    assert S.named(obs.machine.applied_inputs)["service_brake"] == 1.0
    obs = b.step(300)
    assert S.named(obs.machine.values, outputs=True)["vehicle_speed"] == 0.0
    # stale and repeated commands are refused; reset bumps the epoch
    old = S.command(obs.stamp, obs.stamp.ns + 10, seq)
    with pytest.raises(ValueError):
        b.send_command(old)
    obs2 = b.reset()
    assert obs2.stamp.epoch != obs.stamp.epoch
    with pytest.raises(ValueError):
        b.send_command(S.command(obs.stamp, obs.stamp.ns + 10, seq + 1))
    with pytest.raises(TypeError):
        b.send_action(None)
    b.disconnect()


def test_core_and_drive_model_import_no_heavy_frameworks():
    """Core contract, drive model and the mock machine stay free of NumPy / simulators / ROS."""
    import os
    import subprocess
    import sys
    from pathlib import Path
    src = Path(__file__).resolve().parents[1] / "src"
    code = ("import sys, coaria.core.machine, coaria.machines.wheel_loader, "
            "coaria.backends.mock_machine; "
            "bad = [m for m in ('numpy', 'genesis', 'torch', 'rclpy', 'lerobot') "
            "if m in sys.modules]; print(','.join(bad))")
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    env["PYTHONPATH"] = str(src)
    out = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True,
                         check=True).stdout.strip()
    assert out == ""
