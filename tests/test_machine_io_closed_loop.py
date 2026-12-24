"""Closed loop on the Mock: GNSS sample localiser + pure pursuit -> intent ->
wl_ecu_example controller -> RAW valve duty / pedal percent -> MachineIoBackend.

Bounds were set after measuring (Mock, 2026-12-07, seed 0, L path (0,0)-(20,0)-(20,20), 60 s):
cross-track max 3.92 m (corner cut by the 5 m minimum turning radius of the follower), sample
localisation error max 0.133 m, final distance to the goal 1.03 m (the follower stops past
the end of the path). The bounds below add margin; they are regression guards for this Mock
setup, not performance claims for Genesis or a machine.
"""
import math

import pytest

pytest.importorskip("yaml")

from coaria.backends.mock_machine import MockMachineBackend
from coaria.control.path_following import Path
from coaria.core.machine import CommandState
from coaria.machine_io import MachineIoBackend, load_bound, make_controller
from coaria.machine_io.episode import ProfiledRunConfig, run_profiled_episode
from coaria.machine_io.samples import (
    GnssLocalizer,
    GnssLocalizerConfig,
    GnssPathFollowerPolicy,
)
from coaria.machines.wheel_loader_io import geometry_from_mapping

WAYPOINTS = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0)]


def make_loop(name="wl_ecu_example"):
    p, s = load_bound(name)
    b = MachineIoBackend(MockMachineBackend(), p, s)
    b.connect()
    g = geometry_from_mapping(dict(p.geometry))
    loc = GnssLocalizer(GnssLocalizerConfig.from_suite(s), g, p.raw)
    pol = GnssPathFollowerPolicy(WAYPOINTS, loc, p.command_period_ns, p.ttl_periods)
    return p, s, b, pol, make_controller(p, s)


def test_path_following_closed_loop():
    p, _s, b, pol, enc = make_loop()
    gts, loc_err = [], []

    def record(step):
        gt = b.eval_ground_truth()  # evaluation only
        gts.append(gt)
        if pol.last_pose is not None:
            loc_err.append(math.hypot(pol.last_pose.x - gt["x"], pol.last_pose.y - gt["y"]))

    out = run_profiled_episode(b, pol, enc, ProfiledRunConfig(steps=20 * 60), record)
    path = Path(WAYPOINTS)
    xt = max(abs(path.project(g["x"], g["y"])[1]) for g in gts)
    assert pol.pp.finished
    assert xt < 5.0
    assert max(loc_err[10:]) < 0.3
    assert math.hypot(gts[-1]["x"] - 20.0, gts[-1]["y"] - 20.0) < 1.5
    assert abs(gts[-1]["v"]) < 0.05
    src = [r.info.source for r in out]
    assert src.count("intent") > 0.99 * len(src)
    assert b.counters["rejected"] == 0 and b.counters["expired"] == 0
    raw_names = {c.name for c in p.raw.inputs}
    assert raw_names == {"steer_valve", "boom_valve", "bucket_valve", "accel_pedal_pct",
                         "brake_pct", "fnr", "parking"}


def test_intent_stop_holds_within_ttl_and_raw_stop_expires():
    p, _s, b, _pol, enc = make_loop()
    obs = b.reset()
    state = enc.init()
    from coaria.machines.wheel_loader_io import INTENT_SCHEMA
    for k in range(40):  # drive forward 2 s
        it = INTENT_SCHEMA.command(obs.stamp, obs.stamp.ns + 150_000_000, k,
                                   vehicle_velocity=1.5)
        state, raw, info = enc.encode(state, it, obs.machine, obs.sensors, obs.stamp)
        b.send_command(raw)
        obs = b.step(b.ticks_per_command)
    assert b.eval_ground_truth()["v"] > 0.5
    sources = []
    for _ in range(10):  # intent stops: the controller keeps sending RAW, now "hold"
        state, raw, info = enc.encode(state, None, obs.machine, obs.sensors, obs.stamp)
        sources.append(info.source)
        b.send_command(raw)
        obs = b.step(b.ticks_per_command)
    assert sources[0] == "hold"  # None intent -> immediately hold (ttl bounds a stale one)
    r = p.raw.named(raw.values)
    assert r["brake_pct"] > 0 and r["fnr"] == 0.0 and r["accel_pedal_pct"] == 0.0
    # RAW stops (last one sent 5 ticks ago): RAW fallback once its ttl (150 ms) has passed
    obs = b.step(10)
    assert obs.machine.command_state == CommandState.ACTIVE
    obs = b.step(1)
    assert obs.machine.command_state == CommandState.EXPIRED
    assert obs.machine.applied_inputs == p.raw.fallback_inputs()
    obs = b.step(300)
    assert abs(b.eval_ground_truth()["v"]) < 0.01


def test_stale_intent_expires_into_hold():
    _p, _s, b, _pol, enc = make_loop()
    obs = b.reset()
    state = enc.init()
    from coaria.machines.wheel_loader_io import INTENT_SCHEMA
    it = INTENT_SCHEMA.command(obs.stamp, obs.stamp.ns + 150_000_000, 0, vehicle_velocity=1.0)
    srcs = []
    for _ in range(6):  # the same intent is re-used: valid for 3 periods, then hold
        state, raw, info = enc.encode(state, it, obs.machine, obs.sensors, obs.stamp)
        srcs.append(info.source)
        b.send_command(raw)
        obs = b.step(b.ticks_per_command)
    assert srcs == ["fallback", "intent", "intent", "hold", "hold", "hold"]


@pytest.mark.parametrize("outage_s", [(10.0, 16.0), (10.0, 25.0)])
def test_gnss_outage_dead_reckoning(outage_s):
    """Review fix: dead reckoning carried forward step by step, bounded buffers. Measured on
    the Mock (2026-12-07, seed 0): max error 0.150 m for a 6 s outage at 10 s, 0.201 m for
    15 s (before the fix 0.45 m for 6 s, with a jump when the buffer ran out)."""
    from coaria.machine_io.files import _read_yaml, bind, find_suite, suite_from_mapping
    p, _ = load_bound("wl_ecu_example")
    d = _read_yaml(find_suite("wl_full_example"))
    for x in d["sensors"]:
        if x["type"] == "gnss":
            x.setdefault("noise", {})["outages_s"] = [list(outage_s)]
    s = suite_from_mapping(d)
    bind(p, s, allow_other_suite=True)
    b = MachineIoBackend(MockMachineBackend(), p, s)
    b.connect()
    loc = GnssLocalizer(GnssLocalizerConfig.from_suite(s), geometry_from_mapping(dict(p.geometry)),
                        p.raw)
    pol = GnssPathFollowerPolicy(WAYPOINTS, loc, p.command_period_ns, p.ttl_periods)
    err, sizes = [], []

    def record(step):
        gt = b.eval_ground_truth()
        sizes.append(len(loc.rates) + len(loc.speeds) + len(loc.art) + len(loc.fixes))
        if pol.last_pose is not None:
            err.append(math.hypot(pol.last_pose.x - gt["x"], pol.last_pose.y - gt["y"]))

    run_profiled_episode(b, pol, make_controller(p, s), ProfiledRunConfig(steps=20 * 60), record)
    assert max(err[10:]) < 0.4
    assert max(abs(a - c) for a, c in zip(err[1:], err[:-1], strict=False)) < 0.2  # no jumps
    hist = GnssLocalizer.HISTORY_S
    assert max(sizes) < 3 * (hist * 100 + 10)  # bounded by the history window


def test_localizer_rejects_rotated_imu():
    from coaria.machine_io.files import _read_yaml, find_suite, suite_from_mapping
    d = _read_yaml(find_suite("wl_full_example"))
    imu = next(x for x in d["sensors"] if x["name"] == "imu_rear")
    imu["mount"]["rpy_deg"] = [0, 0, 90]
    with pytest.raises(ValueError, match="without rotation"):
        GnssLocalizerConfig.from_suite(suite_from_mapping(d))
