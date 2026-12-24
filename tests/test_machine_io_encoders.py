"""Reference low-level controllers INTENT -> RAW (called encoders before
contract 0.4.0; the file name is kept)."""
import random

import pytest

pytest.importorskip("yaml")

from coaria.control.target_tracking import TargetTracker
from coaria.core.contracts import Action, ClockDomain, SensorFrame, Stamp
from coaria.core.machine import CommandState, MachineFeedback
from coaria.machine_io.controllers import make_controller
from coaria.machine_io.files import load_bound
from coaria.machines.wheel_loader_io import INTENT_SCHEMA

PROFILES = ["cad_wl_canonical", "wl_ecu_example", "wl_joint_rate_example", "wl_cab_lever_example"]
PERIOD = 50_000_000


def st(ns, epoch=1):
    return Stamp(ns, ClockDomain.SIM, epoch)


def feedback(p, now, **vals):
    """RAW feedback with the given outputs (others neutral)."""
    v = [float(c.neutral) for c in p.raw.outputs]
    for k, x in vals.items():
        if k in {c.name for c in p.raw.outputs}:
            v[p.raw.output_index(k)] = x
    return MachineFeedback(now, p.raw.id, tuple(v), CommandState.ACTIVE)


def frames(s, now, art=0.0, boom=0.0, bucket=0.0, speed=0.0):
    out = []
    names = {x.name for x in s.sensors}
    for name, v in (("articulation_encoder", art), ("boom_encoder", boom),
                    ("bucket_encoder", bucket), ("wheel_speed", speed)):
        if name in names:
            out.append(SensorFrame(name, now, name, "x", (1,), "float64", "cpu", (v,)))
    return tuple(out)


def intent(now, seq, v=0.0, w=0.0, boom=0.0, bucket=0.0, ttl=150_000_000):
    return INTENT_SCHEMA.command(now, now.ns + ttl, seq, vehicle_velocity=v, yaw_rate=w,
                                 boom_velocity=boom, bucket_velocity=bucket)


def run(p, s, enc, state, now, it, **meas):
    return enc.encode(state, it, feedback(p, now, vehicle_speed=meas.get("speed", 0.0),
                                          articulation_angle=meas.get("art", 0.0)),
                      frames(s, now, **meas), now)


@pytest.mark.parametrize("name", PROFILES)
def test_hold_when_intent_expires(name):
    p, s = load_bound(name)
    enc = make_controller(p, s)
    state = enc.init()
    state, raw, info = run(p, s, enc, state, st(0), intent(st(0), 0, v=2.0, w=0.1),
                           speed=1.0)
    assert info.source == "intent"
    now = st(400_000_000)  # intent (ttl 150 ms) long expired; feedback fresh
    state, raw, info = run(p, s, enc, state, now, intent(st(0), 0, v=2.0, w=0.1), speed=1.0)
    assert info.source == "hold"
    r = p.raw.named(raw.values)
    if name == "wl_joint_rate_example":
        assert r["brake"] == 1.0 and r["travel_speed"] == 0.0 and r["articulation_rate"] == 0
    else:
        c = p.canonical.named(info.canonical)
        assert c["accelerator"] == 0.0 and c["service_brake"] > 0 and c["direction"] == 0.0
        brake = {"cad_wl_canonical": "service_brake", "wl_ecu_example": "brake_pct",
                 "wl_cab_lever_example": "brake_pedal"}[name]
        assert r[brake] > p.raw.inputs[p.raw.input_index(brake)].neutral


@pytest.mark.parametrize("name", PROFILES)
def test_fallback_when_feedback_missing_or_stale(name):
    p, s = load_bound(name)
    enc = make_controller(p, s)
    state = enc.init()
    state, raw, info = enc.encode(state, intent(st(0), 0, v=1.0), None, (), st(0))
    assert info.source == "fallback" and raw.values == p.raw.fallback_inputs()
    state, raw, info = run(p, s, enc, state, st(PERIOD), intent(st(PERIOD), 1, v=1.0))
    assert info.source == "intent"
    late = st(PERIOD + 500_000_000)  # no new feedback / sensors for 0.5 s
    state, raw, info = enc.encode(state, intent(late, 2, v=1.0), None, (), late)
    assert info.source == "fallback" and raw.values == p.raw.fallback_inputs()


@pytest.mark.parametrize("name", PROFILES)
def test_random_sweep_never_out_of_range(name):
    p, s = load_bound(name)
    enc = make_controller(p, s)
    state = enc.init()
    rng = random.Random(1234)
    last_seq = -1
    for k in range(2000):
        now = st(k * PERIOD)
        it = intent(now, k, v=rng.uniform(-15, 15), w=rng.uniform(-2, 2),
                    boom=rng.uniform(-1.5, 1.5), bucket=rng.uniform(-2, 2),
                    ttl=rng.choice([PERIOD, 150_000_000]))
        meas = {"speed": rng.uniform(-5, 5), "art": rng.uniform(-0.7, 0.7),
                    "boom": rng.uniform(-0.9, 1.0), "bucket": rng.uniform(-1.0, 0.8)}
        state, raw, _info = run(p, s, enc, state, now, it if rng.random() > 0.1 else None,
                               **meas)
        p.raw.check_inputs(raw.values)  # the receiver would accept it
        assert raw.schema_id == p.raw.id and raw.sequence > last_seq
        assert raw.valid_until_ns == now.ns + p.ttl_ns
        last_seq = raw.sequence


def test_epoch_change_resets_sequence_and_tracker():
    p, s = load_bound("wl_ecu_example")
    enc = make_controller(p, s)
    state = enc.init()
    for k in range(5):
        state, raw, _ = run(p, s, enc, state, st(k * PERIOD), intent(st(k * PERIOD), k, v=1.0))
    assert raw.sequence == 4
    state, raw, info = run(p, s, enc, state, st(0, epoch=2), intent(st(0, 2), 0, v=1.0))
    assert raw.sequence == 0 and raw.stamp.epoch == 2 and info.source == "intent"


def test_wrong_intent_schema_counted_and_held():
    p, s = load_bound("wl_ecu_example")
    enc = make_controller(p, s)
    state = enc.init()
    from coaria.core.machine import WHEEL_LOADER_SCHEMA
    bad = WHEEL_LOADER_SCHEMA.command(st(0), PERIOD, 0)
    state, _raw, info = run(p, s, enc, state, st(0), bad)
    assert info.source == "hold" and state.counts["intent_rejected"] == 1


def test_canonical_controller_equals_target_tracker():
    """Golden: the cad_wl_canonical controller produces exactly TargetTracker's command values."""
    p, s = load_bound("cad_wl_canonical")
    enc = make_controller(p, s)
    state = enc.init()
    tr = TargetTracker()
    g = enc.g
    from coaria.control.path_following import twist_to_articulation
    from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD
    rng = random.Random(7)
    art_t = None
    for k in range(300):
        now = st(k * PERIOD)
        v, w = rng.uniform(-3, 3), rng.uniform(-0.5, 0.5)
        boom, bucket = rng.uniform(-0.3, 0.3), rng.uniform(-0.5, 0.5)
        meas = {"speed": rng.uniform(-2, 2), "art": rng.uniform(-0.5, 0.5),
                    "boom": rng.uniform(-0.5, 0.5), "bucket": rng.uniform(-0.5, 0.5)}
        it = intent(now, k, v, w, boom, bucket)
        # canonical feedback carrying the four tracked values (the controller's FeedbackView)
        fb = feedback(p, now, vehicle_speed=meas["speed"], articulation_angle=meas["art"],
                      boom_angle=meas["boom"], bucket_angle=meas["bucket"])
        state, raw, _info = enc.encode(state, it, fb, (), now)
        hold = meas["art"] if art_t is None else art_t
        art_t = twist_to_articulation(v, w, g.rear_axle_to_hinge_m, g.hinge_to_front_axle_m,
                                      ARTICULATION_LIMIT_RAD, hold, 0.05)
        ref = tr.inputs(fb, Action(now, it.valid_until_ns, k, v, art_t, boom, bucket))
        assert raw.values == tuple(ref[c.name] for c in p.raw.inputs)


def test_joint_rate_articulation_p_control():
    p, s = load_bound("wl_joint_rate_example")
    enc = make_controller(p, s)
    state = enc.init()
    state, raw, info = run(p, s, enc, state, st(0), intent(st(0), 0, v=1.0, w=0.2, boom=0.3),
                           art=0.0)
    r = p.raw.named(raw.values)
    assert r["articulation_rate"] > 0  # turn left
    assert r["boom_rate"] == pytest.approx(0.3) and r["travel_speed"] == pytest.approx(1.0)
    assert r["brake"] == 0.0
    state, raw, info = run(p, s, enc, state, st(PERIOD), intent(st(PERIOD), 1, v=9.0))
    assert p.raw.named(raw.values)["travel_speed"] == 4.0 and "travel_speed" in info.saturated


def test_controller_class_names():
    from coaria.machine_io.controllers import (
        ControllerState,
        RatePassthroughController,
        TrackerCalibratedController,
    )
    p, s = load_bound("wl_ecu_example")
    c = make_controller(p, s)
    assert isinstance(c, TrackerCalibratedController) and isinstance(c.init(), ControllerState)
    p, s = load_bound("wl_joint_rate_example")
    assert isinstance(make_controller(p, s), RatePassthroughController)


def test_old_encoder_names_still_import():
    """Contract 0.4.0: the encoder names are deprecated aliases of the controller names."""
    import importlib
    import sys

    from coaria.core import machine_io as core_mio
    from coaria.machine_io import controllers
    sys.modules.pop("coaria.machine_io.encoders", None)
    with pytest.warns(DeprecationWarning, match="coaria.machine_io.controllers"):
        old = importlib.import_module("coaria.machine_io.encoders")
    for name, new in (("TrackerCalibratedEncoder", "TrackerCalibratedController"),
                      ("RatePassthroughEncoder", "RatePassthroughController"),
                      ("EncoderState", "ControllerState"), ("make_encoder", "make_controller")):
        with pytest.warns(DeprecationWarning, match=new):
            assert getattr(old, name) is getattr(controllers, new)
        with pytest.warns(DeprecationWarning, match=new):
            assert getattr(controllers, name) is getattr(controllers, new)
    with pytest.warns(DeprecationWarning, match="make_controller"):
        from coaria.machine_io import make_encoder
    assert make_encoder is make_controller
    for name, new in (("EncoderSpec", "ControllerSpec"), ("CommandEncoder", "CommandController"),
                      ("ENCODER_TYPES", "CONTROLLER_TYPES")):
        with pytest.warns(DeprecationWarning, match=new):
            assert getattr(core_mio, name) is getattr(core_mio, new)


def test_profile_encoder_property_and_keyword_warn():
    from dataclasses import fields

    from coaria.core.machine_io import ActuationProfile
    p, _ = load_bound("wl_ecu_example")
    with pytest.warns(DeprecationWarning, match="controller"):
        assert p.encoder is p.controller
    kw = {f.name: getattr(p, f.name) for f in fields(p) if f.name != "controller"}
    with pytest.warns(DeprecationWarning, match="controller"):
        q = ActuationProfile(**kw, encoder=p.controller)
    assert q == p
    with pytest.raises(TypeError, match="both"):
        ActuationProfile(**kw, encoder=p.controller, controller=p.controller)


def test_run_profiled_episode_old_keyword():
    from coaria.machine_io.episode import run_profiled_episode
    with pytest.raises(TypeError, match="both"):
        run_profiled_episode(None, None, object(), None, encoder=object())
