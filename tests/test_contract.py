import math

import pytest

from coaria.backends.mock import MockBackend
from coaria.core.config import RunConfig, load_config
from coaria.core.contracts import Action, ClockDomain, Stamp
from coaria.core.runtime import run_episode
from coaria.policies.scripted import ScriptedPolicy


def action(obs, seq=1, duration=10_000_000, **kw):
    return Action(obs.stamp, obs.stamp.ns + duration, seq, **kw)


def test_mock_lifecycle_and_ticks():
    b = MockBackend()
    with pytest.raises(RuntimeError):
        b.observe()
    b.connect()
    obs = b.reset()
    b.send_action(action(obs, duration=50_000_000, target_vehicle_velocity=1))
    obs = b.step(5)
    assert obs.stamp.ns == 50_000_000
    assert obs.state.vehicle_velocity == 1
    assert b.step().state.vehicle_velocity == 0
    b.disconnect()
    with pytest.raises(RuntimeError):
        b.step()


def test_sequence_and_clock_guards():
    b = MockBackend()
    b.connect()
    obs = b.observe()
    a = action(obs)
    b.send_action(a)
    with pytest.raises(ValueError):
        b.send_action(a)
    b.step()
    with pytest.raises(ValueError):
        b.send_action(action(obs, seq=2))
    obs2 = b.reset()
    assert obs2.stamp.epoch != obs.stamp.epoch
    with pytest.raises(ValueError):
        b.send_action(a)
    wrong = Stamp(0, ClockDomain.ROS, obs2.stamp.epoch)
    with pytest.raises(ValueError):
        b.send_action(Action(wrong, 100, 1))
    future = Stamp(1, ClockDomain.SIM, obs2.stamp.epoch)
    with pytest.raises(ValueError):
        b.send_action(Action(future, 100, 1))
    b.disconnect()


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_nonfinite_action_rejected(bad):
    with pytest.raises(ValueError):
        Action(Stamp(0, ClockDomain.SIM, 0), 1, 0, target_vehicle_velocity=bad)


def test_run_deterministic():
    cfg = RunConfig(steps=10)
    result = run_episode(MockBackend(cfg.tick_ns), ScriptedPolicy(50_000_000), cfg)
    other = run_episode(MockBackend(cfg.tick_ns), ScriptedPolicy(50_000_000), cfg)
    assert result.final == other.final
    assert result.sim_ns == 500_000_000
    assert result.final.state.boom_angle == pytest.approx(0.025)


@pytest.mark.parametrize("kw", [{"control_hz": 30}, {"steps": 0}, {"backend": "real_ros2"},
                                {"backend": "genesis"}, {"physics_hz": 3}])
def test_invalid_config(kw):
    with pytest.raises(ValueError):
        RunConfig(**kw)


def test_config_example():
    assert load_config("configs/mock.toml") == RunConfig()


def test_reset_does_not_reuse_commands():
    b = MockBackend()
    b.connect()
    b.send_action(action(b.observe(), duration=1_000_000_000, target_vehicle_velocity=1))
    b.step()
    b.reset()
    assert b.step().state.vehicle_velocity == 0


def test_capabilities_state_source():
    """Where Observation.state / .machine values come from."""
    from coaria.backends.mock_machine import MockMachineBackend
    from coaria.core.contracts import STATE_SOURCES, Capabilities
    assert STATE_SOURCES == ("ideal", "measured")
    c = Capabilities("x", simulation=True, can_step=True, can_reset=True)
    assert c.state_source == "ideal"  # default: ideal simulator values
    with pytest.raises(ValueError):
        Capabilities("x", simulation=True, can_step=True, can_reset=True, state_source="gnss")
    assert MockBackend().capabilities.state_source == "ideal"
    assert MockMachineBackend().capabilities.state_source == "ideal"
    assert MockMachineBackend(cameras=("ego",)).capabilities.state_source == "ideal"


def test_capabilities_state_source_old_name():
    """The pre-0.4 value "privileged" is still accepted and maps to "ideal"."""
    from coaria.core.contracts import Capabilities
    with pytest.warns(DeprecationWarning, match="privileged"):
        c = Capabilities("x", simulation=True, can_step=True, can_reset=True,
                         state_source="privileged")
    assert c.state_source == "ideal"
