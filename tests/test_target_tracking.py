"""Target tracking (Action targets -> wheel_loader/0.1 MachineCommand) on the mock machine.

Thresholds are loose sanity bounds for provisional gains on the mock's simple dynamics, not
performance figures. The Genesis case at the end is skipped without Genesis.
"""
import os
import subprocess
import sys
from pathlib import Path

import pytest

import coaria
from coaria.backends.mock_machine import MockMachineBackend
from coaria.control import (
    TARGET_SCHEMA,
    RaiseLowerPolicy,
    TargetTracker,
    action_to_target_command,
    observation_from_feedback,
    target_command_to_action,
)
from coaria.core.contracts import Action, ClockDomain, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
from coaria.core.machine import MachineFeedback
from coaria.policies.wheel_loader_dig import WheelLoaderDigPolicy

PERIOD_NS = 20_000_000  # control period (50 Hz)


class Loop:
    """Direct path: feedback -> tracker -> command -> mock, every 20 ms of sim time."""

    def __init__(self, backend=None):
        self.be = backend or MockMachineBackend()
        if backend is None:
            self.be.connect()
        self.obs = self.be.observe()
        self.tr = TargetTracker()
        self.n = 0
        self.ticks = PERIOD_NS // self.be.tick_ns

    def out(self):
        return S.named(self.obs.machine.values, outputs=True)

    def run(self, seconds, target=None, valid_s=1.0, record=None):
        """`target`: 4-tuple held constant, or a callable(obs) -> Action, or None."""
        for _ in range(round(seconds * 1e9 / PERIOD_NS)):
            st = self.obs.stamp
            if callable(target):
                a = target(observation_from_feedback(self.obs.machine))
            elif target is not None:
                self.n += 1
                a = Action(st, st.ns + int(valid_s * 1e9), self.n, *target)
            else:
                a = None
            cmd = self.tr.command(self.obs.machine, a)
            self.be.send_command(cmd)  # accepted: valid stamp, range, increasing sequence
            self.obs = self.be.step(self.ticks)
            if record is not None:
                record.append(self.out())
        return self.out()


def test_speed_tracking_forward_reverse_and_stop():
    lp = Loop()
    rec = []
    o = lp.run(6.0, (1.5, 0.0, 0.0, 0.0), record=rec)
    assert abs(o["vehicle_speed"] - 1.5) < 0.05
    assert max(r["vehicle_speed"] for r in rec) < 2.0  # bounded overshoot
    rec = []
    o = lp.run(6.0, (-1.0, 0.0, 0.0, 0.0), record=rec)
    assert abs(o["vehicle_speed"] + 1.0) < 0.05
    # reversing went through neutral: no forward drive while still rolling forward
    assert o["direction_state"] == -1.0
    o = lp.run(3.0, (0.0, 0.0, 0.0, 0.0))
    assert o["vehicle_speed"] == 0.0 and o["direction_state"] == 0.0
    assert lp.tr.last["service_brake"] > 0.0  # holds with the brake


def test_speed_step_with_boom_flow_does_not_overshoot_far():
    """Engine raised for boom flow while driving slowly: the brake takes away the extra
    traction (before the fix: 0.8 m/s -> 1.15 m/s here, 1.19 m/s on Genesis with the generated
    loader, since removed)."""
    for boom in (0.0, 0.35):
        lp = Loop()
        lp.run(0.5, (0.0, 0.0, 0.0, 0.0))
        rec = []
        lp.run(4.0, (0.8, 0.0, boom, 0.0), record=rec)
        v = [r["vehicle_speed"] for r in rec]
        assert max(v) < 0.95, (boom, max(v))
        assert min(v[75:]) > 0.75 and abs(v[-1] - 0.8) < 0.02, boom  # after 1.5 s


def test_travel_brakes_at_and_above_nominal_top_speed():
    """Downhill or a machine faster than the nominal model: a negative force demand must
    still give the service brake at/above `top_speed` (the drive gives no force there)."""
    tr = TargetTracker()
    top = tr.model.top_speed
    below = tr._travel(-1.0, 0.95 * top)
    for v in (top, 1.1 * top):
        acc, brake = tr._travel(-1.0, v)
        assert acc == 0.0 and brake > 0.5 and abs(brake - below[1]) < 0.05, (v, acc, brake)
    assert tr._travel(0.5, 1.1 * top) == (0.0, 0.0)  # positive demand: no brake


def test_articulation_angle_and_implement_rates():
    lp = Loop()
    b0 = lp.out()["boom_angle"]
    lp.run(1.0, (0.0, 0.3, 0.2, -0.3))
    b1, k1 = lp.out()["boom_angle"], lp.out()["bucket_angle"]
    o = lp.run(1.0, (0.0, 0.3, 0.2, -0.3))
    assert abs(o["articulation_angle"] - 0.3) < 0.01
    assert o["boom_angle"] - b1 == pytest.approx(0.2, rel=0.15)  # rad over 1 s
    assert o["bucket_angle"] - k1 == pytest.approx(-0.3, rel=0.15)
    assert o["boom_angle"] > b0
    o = lp.run(2.0, (0.0, -0.2, 0.0, 0.0))  # zero rate targets: levers released, joints hold
    assert abs(o["articulation_angle"] + 0.2) < 0.01
    held = lp.run(1.0, (0.0, -0.2, 0.0, 0.0))
    assert held["boom_angle"] == o["boom_angle"] and held["bucket_angle"] == o["bucket_angle"]
    assert lp.tr.last["boom_lever"] == 0.0 and lp.tr.last["bucket_lever"] == 0.0


def test_hydraulic_demand_raises_engine_speed_in_neutral():
    lp = Loop()
    o = lp.run(2.0, (0.0, 0.0, 0.3, 0.0))
    assert o["engine_speed"] > 1500.0  # pump flow for the boom needs engine speed
    assert o["vehicle_speed"] == 0.0 and lp.tr.last["direction"] == 0.0


def test_expired_target_holds_machine():
    lp = Loop()
    lp.run(4.0, (1.5, 0.2, 0.1, 0.0))
    assert lp.tr.target_state == "active"
    st = lp.obs.stamp
    stale = Action(st, st.ns + 1, 10**6, 1.5, 0.2, 0.3, 0.3)  # expires before the next period
    lp.be.send_command(lp.tr.command(lp.obs.machine, stale))
    lp.obs = lp.be.step(lp.ticks)
    q = lp.out()
    o = lp.run(3.0, lambda obs, a=stale: a)  # keeps offering the expired target
    assert lp.tr.target_state == "expired"
    assert o["vehicle_speed"] == 0.0
    assert abs(o["boom_angle"] - q["boom_angle"]) < 0.01  # implement held, not driven
    assert abs(o["articulation_angle"] - q["articulation_angle"]) < 0.01
    # no target at all behaves the same; the produced commands stay valid and accepted
    o = lp.run(0.5, None)
    assert o["vehicle_speed"] == 0.0 and lp.obs.machine.command_state.value == "active"


def test_commands_follow_feedback_time_and_sequence():
    lp = Loop()
    fb = lp.obs.machine
    a = Action(fb.stamp, fb.stamp.ns + 10**8, 1, 1.0)
    c1 = lp.tr.command(fb, a)
    c2 = lp.tr.command(fb, a)
    assert c1.stamp == fb.stamp and c1.valid_until_ns == fb.stamp.ns + 100_000_000
    assert c2.sequence == c1.sequence + 1 and c1.schema is S
    other = MachineFeedback(fb.stamp, "backhoe/0.1", fb.values, fb.command_state)
    with pytest.raises(ValueError):
        lp.tr.command(other, a)
    with pytest.raises(ValueError):
        TargetTracker(schema=TARGET_SCHEMA)


def test_new_epoch_restarts_estimator():
    lp = Loop()
    lp.run(1.0, (1.0, 0.0, 0.2, 0.0))
    obs = lp.be.reset()  # new epoch: old stamps must not be differenced against new ones
    lp.obs = obs
    lp.tr.command(obs.machine, None)
    assert lp.tr.last["boom_rate_est"] == 0.0 and lp.tr.target_state == "none"
    late = MachineFeedback(Stamp(0, ClockDomain.SIM, obs.stamp.epoch), S.id, obs.machine.values,
                           obs.machine.command_state)
    lp.tr._last_ns = 10**9
    with pytest.raises(ValueError):  # time going backwards within an epoch
        lp.tr.command(late, None)


def test_target_schema_round_trip_and_ranges():
    st = Stamp(10**9, ClockDomain.SIM, 2)
    a = Action(st, st.ns + 10**8, 4, 1.5, -0.2, 0.3, -0.5)
    c = action_to_target_command(a)
    assert c.schema_id == "wheel_loader_target/0.1" and c.sequence == 4
    assert target_command_to_action(c) == a
    with pytest.raises(ValueError):
        action_to_target_command(Action(st, st.ns + 1, 0, 40.0))  # not clamped
    with pytest.raises(ValueError):
        target_command_to_action(S.command(st, st.ns + 1, 0))


def test_dig_policy_completes_on_feedback_only():
    lp = Loop()
    pol = WheelLoaderDigPolicy(PERIOD_NS)
    for _ in range(60):
        lp.run(0.5, pol.act)
        if pol.phase == "done":
            break
    phases = [ph for _, ph in pol.log]
    assert phases == ["approach", "crowd", "curl", "reverse", "dump_raise", "dump", "done"]


def test_raise_lower_sequence_completes():
    lp = Loop()
    pol = RaiseLowerPolicy(PERIOD_NS)
    rec = []
    for _ in range(60):
        lp.run(0.5, pol.act, record=rec)  # every control period (0.5 s samples can miss it)
        if pol.phase == "done":
            break
    assert [ph for _, ph in pol.log] == ["stop", "raise", "lower", "reverse", "done"]
    peak = max(r["boom_angle"] for r in rec)
    assert peak >= pol.p.raise_boom - pol.p.angle_tol
    assert lp.out()["boom_angle"] <= pol.p.lower_boom + 0.05


def test_control_package_is_core_safe():
    code = ("import sys, coaria.control; "
            "bad = [m for m in ('torch', 'genesis', 'rclpy', 'numpy', 'lerobot') "
            "if m in sys.modules]; print(bad); sys.exit(1 if bad else 0)")
    src = str(Path(coaria.__file__).resolve().parents[1])
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                       env={**os.environ, "PYTHONPATH": src}, check=False)
    assert r.returncode == 0, r.stdout + r.stderr


# ------------------------------------------------------------------ Genesis (direct, no ROS)
def test_tracker_on_genesis_cad_wl():
    pytest.importorskip("genesis")
    pytest.importorskip("torch")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig

    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", control_mode="machine",
                                                   pile_center=(100.0, 0.0), grain_pool=0))
    be.connect()
    try:
        be.reset()
        lp = Loop(be)
        lp.run(1.0, (0.0, 0.0, 0.0, 0.0))  # settle
        o = lp.run(6.0, (1.5, 0.0, 0.0, 0.0))
        assert abs(o["vehicle_speed"] - 1.5) < 0.2
        b0 = lp.run(0.5, (0.0, 0.0, 0.0, 0.0))["boom_angle"]
        o = lp.run(2.0, (0.0, 0.0, 0.2, 0.0))
        assert o["boom_angle"] - b0 == pytest.approx(0.2 * 2.0, rel=0.3)
        assert abs(o["vehicle_speed"]) < 0.05
        # slow travel while the boom takes full flow (engine raised): bounded overshoot
        rec = []
        lp.run(3.0, (0.8, 0.0, 0.35, 0.0), record=rec)
        v = [r["vehicle_speed"] for r in rec]
        assert max(v) < 1.0 and abs(v[-1] - 0.8) < 0.1, (max(v), v[-1])
    finally:
        be.disconnect()
