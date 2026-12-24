"""Simulated actuator models (values are provisional; the tests check the
model mechanics, not machine behaviour)."""
import math

import pytest

from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.machine import CommandState
from coaria.core.machine_io import ActuatorSpec, PlantView
from coaria.machine_io.actuators import ChannelDynamics, DelayLine, make_actuator
from coaria.machine_io.backend import MachineIoBackend

pytest.importorskip("yaml")
from coaria.machine_io.files import load_bound

TICK = 10_000_000
PLANT = PlantView(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))


def test_delay_line_exact_ticks():
    d = DelayLine(3, 0.0)
    assert [d.push(x) for x in (1, 2, 3, 4, 5)] == [0.0, 0.0, 0.0, 1, 2]
    assert DelayLine(0, 0.0).push(7) == 7


def test_deadtime_step_after_n_ticks():
    dyn = ChannelDynamics(ActuatorSpec("deadtime", deadtime_s=0.06), TICK, 0.0)
    out = [dyn.step(1.0) for _ in range(10)]
    assert out[:6] == [0.0] * 6 and out[6:] == [1.0] * 4


def test_first_order_lag_63_percent_at_tau():
    tau = 0.1
    dyn = ChannelDynamics(ActuatorSpec("deadtime_lag", tau_s=tau), TICK, 0.0)
    out = [dyn.step(1.0) for _ in range(30)]
    k = round(tau * 1e9 / TICK)  # tick index at t = tau (after k steps)
    assert out[k - 1] == pytest.approx(1 - math.exp(-1), abs=1e-9)
    assert abs(out[k - 2] - 0.632) < 0.1 and abs(out[k] - 0.632) < 0.1


def test_rate_limit_slope():
    dyn = ChannelDynamics(ActuatorSpec("deadtime_lag", rate_limit_per_s=60.0), TICK, 0.0)
    out = [dyn.step(20.0) for _ in range(40)]
    assert out[0] == pytest.approx(0.6) and out[9] == pytest.approx(6.0)
    assert out[-1] == 20.0


def test_backlash_band():
    dyn = ChannelDynamics(ActuatorSpec("retrofit_linkage", backlash=1.0), TICK, 0.0)
    assert dyn.step(2.0) == pytest.approx(1.5)  # leaves the play band: follows with an offset
    assert dyn.step(1.6) == pytest.approx(1.5)  # inside the band: no motion
    assert dyn.step(0.5) == pytest.approx(1.0)  # reversal takes up the play first
    assert dyn.step(0.8) == pytest.approx(1.0)


def test_discrete_channel_deadtime_only():
    dyn = ChannelDynamics(ActuatorSpec("deadtime_lag", deadtime_s=0.02, tau_s=0.5), TICK, 0.0,
                          discrete=True)
    assert [dyn.step(1.0) for _ in range(4)] == [0.0, 0.0, 1.0, 1.0]


def test_cab_lever_dynamics_act_on_raw_stroke():
    p, _ = load_bound("wl_cab_lever_example")
    act = make_actuator(p, TICK)
    st = act.init()
    raw = list(p.raw.neutral_inputs())
    raw[p.raw.input_index("steer_lever")] = 20.0  # full left stroke
    raw[p.raw.input_index("brake_pedal")] = 0.0
    steer = []
    for _ in range(100):
        st, canon = act.step(st, tuple(raw), CommandState.ACTIVE, TICK, PLANT)
        steer.append(canon[p.canonical.input_index("steering")])
    # deadtime 0.05 s: nothing for 5 ticks; then lag + 60 deg/s rate limit on the stroke
    assert steer[:5] == [0.0] * 5
    assert 0.0 <= steer[20] < 0.8
    assert steer[-1] == pytest.approx(1.0, abs=0.05)


def _ecu_backend():
    p, _s = load_bound("wl_ecu_example")
    b = MachineIoBackend(MockMachineBackend(), p, None)
    b.connect()
    b.reset()
    return p, b


def _cmd(p, b, seq, **kw):
    now = b.now
    return p.raw.command(now, now.ns + p.ttl_ns, seq, **kw)


def test_expired_converges_to_fallback():
    p, b = _ecu_backend()
    b.send_command(_cmd(p, b, 0, accel_pedal_pct=50.0, brake_pct=0.0, fnr=1.0))
    obs = b.step(10)
    assert obs.machine.command_state == CommandState.ACTIVE
    inner = b.inner.observe().machine.applied_inputs
    # brake released through deadtime 0.04 s (4 ticks) then lag tau 0.05 s (6 ticks)
    assert inner[p.canonical.input_index("service_brake")] == pytest.approx(math.exp(-0.06 / 0.05))
    obs = b.step(50)
    assert obs.machine.command_state == CommandState.EXPIRED
    assert obs.machine.applied_inputs == p.raw.fallback_inputs()
    inner = b.inner.observe().machine.applied_inputs
    assert inner[p.canonical.input_index("service_brake")] == pytest.approx(1.0, abs=1e-3)
    assert inner[p.canonical.input_index("direction")] == 0.0
    assert inner[p.canonical.input_index("accelerator")] == pytest.approx(0.0, abs=1e-3)


def test_reset_reinitialises_actuators():
    p, b = _ecu_backend()
    b.send_command(_cmd(p, b, 0, accel_pedal_pct=100.0, brake_pct=0.0, fnr=1.0))
    b.step(5)
    b.reset()
    b.step(1)
    inner = b.inner.observe().machine.applied_inputs
    assert inner == pytest.approx(p.canonical.fallback_inputs())


def test_servo_rate_reaches_boom_rate_on_mock():
    p, s = load_bound("wl_joint_rate_example")
    b = MachineIoBackend(MockMachineBackend(), p, s)
    b.connect()
    b.reset()
    rate, q = 0.2, []
    for seq in range(20):  # 1 s at 20 Hz
        b.send_command(_cmd(p, b, seq, boom_rate=rate))
        b.step(b.ticks_per_command)
        q.append(b.inner.observe().machine.values[p.canonical.output_index("boom_angle")])
    measured = (q[-1] - q[-5]) / (4 * p.command_period_ns / 1e9)  # last 0.2 s
    assert measured == pytest.approx(rate, rel=0.2)


def test_identity_actuator():
    p, _ = load_bound("cad_wl_canonical")
    act = make_actuator(p, TICK)
    v = (0.2, 0.0, 0.0, 1.0, 0.1, -0.3, 0.4)
    assert act.step(act.init(), v, CommandState.ACTIVE, TICK, PLANT)[1] == v
