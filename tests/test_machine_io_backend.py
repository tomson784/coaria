"""MachineIoBackend on the Mock (no physics engine)."""
import dataclasses

import pytest

pytest.importorskip("yaml")

from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.contracts import ClockDomain, RobotState, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA, CommandState
from coaria.machine_io.backend import MachineIoBackend
from coaria.machine_io.files import load_bound


def make(name, suite=True):
    p, s = load_bound(name)
    b = MachineIoBackend(MockMachineBackend(), p, s if suite else None)
    b.connect()
    b.reset()
    return p, s, b


def cmd(p, b, seq, ttl=None, **kw):
    now = b.now
    return p.raw.command(now, now.ns + (ttl or p.ttl_ns), seq, **kw)


def test_raw_round_trip_and_states():
    p, _s, b = make("wl_ecu_example")
    obs = b.observe()
    assert obs.machine.schema_id == "wl_ecu_example/0.2"
    assert obs.machine.command_state == CommandState.NO_COMMAND
    c = cmd(p, b, 0, accel_pedal_pct=62.5, brake_pct=0.0, fnr=1.0, steer_valve=62.5)
    b.send_command(c)
    obs = b.step(5)
    assert obs.machine.command_state == CommandState.ACTIVE
    assert obs.machine.applied_inputs == c.values and obs.machine.last_sequence == 0
    obs = b.step(15)  # ttl 150 ms after the stamp
    assert obs.machine.command_state == CommandState.EXPIRED
    assert obs.machine.applied_inputs == p.raw.fallback_inputs()
    assert b.counters["expired"] == 1


def test_expiry_exactly_at_ttl():
    p, _s, b = make("wl_ecu_example", suite=False)
    b.send_command(cmd(p, b, 0, brake_pct=0.0))
    # the tick starting at stamp + 140 ms still applies it; the one at + 150 ms does not
    assert b.step(15).machine.command_state == CommandState.ACTIVE
    assert b.step(1).machine.command_state == CommandState.EXPIRED


@pytest.mark.parametrize("mutate,msg", [
    (lambda p, b: p.raw.command(b.now, b.now.ns + 10, 0, steer_valve=120.0), "outside"),
    (lambda p, b: WHEEL_LOADER_SCHEMA.command(b.now, b.now.ns + 10, 0), "machine expects"),
    (lambda p, b: p.raw.command(Stamp(b.now.ns, ClockDomain.SIM, b.now.epoch - 1),
                                b.now.ns + 10, 0), "expired"),
])
def test_rejects(mutate, msg):
    p, _s, b = make("wl_ecu_example", suite=False)
    try:
        c = mutate(p, b)
    except ValueError:  # out of range is already refused when building with the schema
        c = dataclasses.replace(p.raw.command(b.now, b.now.ns + 10, 0), schema=None,
                                values=(120.0, 50, 50, 0, 0, 0, 0))
    with pytest.raises(ValueError, match=msg):
        b.send_command(c)
    assert b.counters["rejected"] == 1 and b.last_reject


def test_sequence_must_increase():
    p, _s, b = make("wl_ecu_example", suite=False)
    b.send_command(cmd(p, b, 5))
    with pytest.raises(ValueError, match="sequence"):
        b.send_command(cmd(p, b, 5))


def test_raw_outputs_only():
    _, _, b = make("wl_ecu_example")
    obs = b.step(10)
    assert len(obs.machine.values) == 5  # engine, speed, pressure, fnr, parking
    _p, _s, b = make("wl_cab_lever_example")
    assert b.step(10).machine.values == ()  # retrofit: no ECU outputs


def test_observation_carries_no_truth():
    p, s, b = make("wl_ecu_example")
    b.send_command(cmd(p, b, 0, accel_pedal_pct=87.5, brake_pct=0.0, fnr=1.0))
    obs = b.step(10)
    assert obs.state == RobotState()
    assert [f.name for f in dataclasses.fields(obs)] == ["stamp", "state", "sensors", "machine"]
    assert all(type(f.payload) is tuple for f in obs.sensors)
    assert {f.name for f in obs.sensors} <= {x.name for x in s.sensors}


def test_sensor_frames_drained_and_counted():
    _p, _s, b = make("wl_ecu_example")
    obs = b.step(100)  # 1 s
    names = [f.name for f in obs.sensors]
    assert names.count("imu_rear") == 100 and names.count("wheel_speed") == 50
    assert names.count("gnss_front") == 9  # 10 Hz, 100 ms latency
    assert b.observe().sensors == ()  # drained
    h = b.sensor_health()
    assert h["strain_boom"]["unsupported"] == 10 and h["env_cab"]["unsupported"] == 1


def test_determinism():
    def run():
        p, _s, b = make("wl_ecu_example")
        out = []
        for k in range(40):
            b.send_command(cmd(p, b, k, accel_pedal_pct=37.5, brake_pct=0.0, fnr=1.0,
                               steer_valve=59.4))
            o = b.step(5)
            out.append((o.machine.values, tuple(f.payload for f in o.sensors)))
        return out
    assert run() == run()


def make_idealised(name):
    """Profile with its output report models removed (plant values reported as they are)."""
    p, s = load_bound(name)
    p = dataclasses.replace(p, raw_output_models=())
    b = MachineIoBackend(MockMachineBackend(), p, s)
    b.connect()
    b.reset()
    return p, s, b


def test_canonical_profile_equals_bare_mock():
    """Golden: cad_wl_canonical (report models removed) through the wrapper == bare
    MockMachineBackend feedback."""
    p, _s, b = make_idealised("cad_wl_canonical")
    bare = MockMachineBackend()
    bare.connect()
    bare.reset()
    seq = 0
    for k in range(60):
        vals = {"accelerator": 0.6, "service_brake": 0.0, "direction": 1.0, "steering": 0.3,
                    "boom_lever": 0.5} if k < 40 else {}
        if vals:
            b.send_command(cmd(p, b, seq, **vals))
            bare.send_command(WHEEL_LOADER_SCHEMA.command(bare.observe().stamp,
                                                          bare.observe().stamp.ns + p.ttl_ns,
                                                          seq, **vals))
            seq += 1
        o1, o2 = b.step(5), bare.step(5)
        assert o1.machine.values == o2.machine.values
        assert o1.machine.command_state == o2.machine.command_state


def test_eval_ground_truth_is_separate():
    _p, _s, b = make("wl_ecu_example")
    gt = b.eval_ground_truth()
    assert set(gt) >= {"x", "y", "yaw"}


def test_inner_without_taps_is_refused():
    p, s = load_bound("wl_ecu_example")
    with pytest.raises(ValueError, match="sensor_taps"):
        MachineIoBackend(_Plain(), p, s).connect()


class _Plain:
    """A canonical backend without sensor taps (e.g. a backend not yet extended)."""
    schema = WHEEL_LOADER_SCHEMA
    tick_ns = 10_000_000

    def __init__(self):
        self.m = MockMachineBackend()

    def connect(self):
        self.m.connect()

    def disconnect(self):
        self.m.disconnect()

    def observe(self):
        return self.m.observe()


def test_tick_must_be_10ms():
    p, s = load_bound("wl_ecu_example")
    with pytest.raises(ValueError, match="tick"):
        MachineIoBackend(MockMachineBackend(tick_ns=5_000_000), p, s)


def test_raw_outputs_are_not_truth():
    """Review fix: RAW outputs pass through the output models (latency, noise, quantum)."""
    p, _s, b = make("wl_joint_rate_example")
    _pi, _si, ideal = make_idealised("wl_joint_rate_example")
    kw = {"travel_speed": 1.0, "articulation_rate": 0.2, "boom_rate": 0.1}
    diffs = []
    for seq in range(40):
        for bb in (b, ideal):
            bb.send_command(cmd(p, bb, seq, **kw))
        o, oi = b.step(5), ideal.step(5)
        for v, t, (_name, om) in zip(o.machine.values, oi.machine.values,
                                     p.raw_output_models, strict=True):
            assert abs(round(v / om.quantum) * om.quantum - v) < 1e-9  # quantised
            diffs.append(v - t)
    assert any(abs(d) > 1e-6 for d in diffs)

    def stream():  # same seed / epoch -> same stream
        p2, _s2, b2 = make("wl_joint_rate_example")
        out = []
        for seq in range(5):
            b2.send_command(cmd(p2, b2, seq, **kw))
            out.append(b2.step(5).machine.values)
        return out
    assert stream() == stream()


def test_raw_output_latency_delays_report():
    from coaria.core.machine_io import OutputModel
    p, s = load_bound("wl_joint_rate_example")
    p = dataclasses.replace(p, raw_output_models=(("vehicle_speed", OutputModel(latency_s=0.1)),))
    b = MachineIoBackend(MockMachineBackend(), p, s)
    b.connect()
    b.reset()
    _pi, _si, ideal = make_idealised("wl_joint_rate_example")
    i = p.raw.output_index("vehicle_speed")
    rep, tru = [], []
    for seq in range(60):
        for bb in (b, ideal):
            bb.send_command(cmd(p, bb, seq, travel_speed=1.5))
        rep.append(b.step(1).machine.values[i])
        tru.append(ideal.step(1).machine.values[i])
    assert rep[20:] == pytest.approx(tru[10:-10], abs=1e-12)  # 10 ticks = 0.1 s late


def test_measured_state_comes_only_from_feedback():
    """MachineIoBackend is the "measured" backend. While the inner (privileged)
    machine moves, `obs.state` stays the default RobotState() and `obs.machine.values` are
    exactly the inner feedback channels named by the profile (here with the report models
    removed, so no noise / latency / quantum in between)."""
    p, _s, b = make_idealised("wl_ecu_example")
    assert b.capabilities.state_source == "measured"
    assert b.inner.capabilities.state_source == "ideal"
    moved = False
    for seq in range(30):
        b.send_command(cmd(p, b, seq, accel_pedal_pct=87.5, brake_pct=0.0, fnr=1.0,
                           steer_valve=62.5))
        obs = b.step(5)
        inner = b.inner.observe()
        assert obs.state == RobotState()
        assert obs.stamp == inner.stamp
        S = b.inner.schema
        want = tuple(min(max(float(inner.machine.values[S.output_index(src)]), c.lo), c.hi)
                     for (_, src), c in zip(p.raw_output_from, p.raw.outputs, strict=True))
        assert obs.machine.values == want
        moved |= inner.state != RobotState()
    assert moved  # the inner state did change: it is just not passed on


def test_gnss_heading_and_velocity_on_mock():
    """On the Mock: the optional heading tracks the true rear-body yaw and the
    velocity the antenna velocity (privileged truth read by the test only)."""
    import math

    from coaria.machine_io.sensors.models import cross, rotate
    p, s = load_bound("cad_wl_canonical", "cad_wl_gnss_heading/0.1")
    with pytest.raises(ValueError, match="expects sensor suite"):  # not the profile's own
        MachineIoBackend(MockMachineBackend(), p, s)
    b = MachineIoBackend(MockMachineBackend(), p, s, check_binding=False)  # bound above
    b.connect()
    b.reset()
    truth, frames = {}, []
    for k in range(300):
        if k % 10 == 0:
            b.send_command(cmd(p, b, k // 10, accelerator=0.5, direction=1.0, steering=0.4))
        obs = b.step(1)
        truth[obs.stamp.ns] = (b.eval_ground_truth(), b.inner.sensor_taps())
        frames += [(obs.stamp.ns, f) for f in obs.sensors
                   if f.name in ("gnss_heading", "gnss_velocity")]
    heads = [(r, f) for r, f in frames if f.name == "gnss_heading"]
    vels = [(r, f) for r, f in frames if f.name == "gnss_velocity"]
    assert len(heads) == len(vels) == 29  # 10 Hz, 0.1 s latency, 3 s
    for released, f in heads + vels:
        assert released - f.stamp.ns == 100_000_000
    yaw_err = [abs(math.remainder(f.payload[0] - truth[f.stamp.ns][0]["yaw"], 2 * math.pi))
               for _, f in heads]
    spec = s.sensor("gnss_velocity")
    vel_err = []
    for _, f in vels:
        lk = truth[f.stamp.ns][1].links["rear_body"]
        r = rotate(lk.quat_xyzw, spec.mount.xyz)
        want = [lk.lin_vel[i] + cross(lk.ang_vel, r)[i] for i in range(3)]
        vel_err.append(max(abs(f.payload[i] - want[i]) for i in range(3)))
    sd_yaw = math.sqrt(heads[0][1].payload[2])
    print(f"\nMEASURED mock gnss_heading |yaw err| max {max(yaw_err):.4f} rad (reported sd "
          f"{sd_yaw:.4f}); gnss_velocity |err| max {max(vel_err):.3f} m/s (std 0.03/0.03/0.05)")
    assert max(yaw_err) < 5 * sd_yaw and max(vel_err) < 5 * 0.05
    yaws = [truth[f.stamp.ns][0]["yaw"] for _, f in heads]
    assert max(yaws) - min(yaws) > 0.3  # the machine turned


# ---------------------------------------------------------------------------- SensorSuiteBackend
# a suite without a profile (site machines on joint-level commands); on the Mock wheel
# loader the canonical command passes through unchanged.
def _suite_backend(name="cad_wl_basic"):
    from coaria.machine_io import SensorSuiteBackend, find_suite, load_suite
    b = SensorSuiteBackend(MockMachineBackend(), load_suite(find_suite(name)))
    b.connect()
    b.reset()
    return b


def test_suite_backend_passes_commands_and_adds_frames():
    b = _suite_backend()
    bare = MockMachineBackend()
    bare.connect()
    bare.reset()
    for k in range(20):
        for be in (b, bare):
            st = be.observe().stamp
            be.send_command(WHEEL_LOADER_SCHEMA.command(st, st.ns + 100_000_000, k,
                                                        accelerator=0.6, direction=1.0,
                                                        steering=0.3))
        o1, o2 = b.step(5), bare.step(5)
        assert o1.machine == o2.machine  # same plant, same feedback (commands unchanged)
        assert o1.state == RobotState()  # no truth
    obs = b.step(100)
    names = [f.name for f in obs.sensors]
    assert names.count("imu_rear") == 100 and names.count("wheel_speed") == 50
    assert b.observe().sensors == ()  # drained
    assert b.sensor_health()["imu_rear"]["acquired"] == 200


def test_suite_backend_reset_reseeds_and_is_deterministic():
    def run():
        b = _suite_backend()
        a = [f.payload for f in b.step(50).sensors]
        b.reset()
        c = [f.payload for f in b.step(50).sensors]
        return a, c, b.observe().stamp.epoch
    r1, r2 = run(), run()
    assert r1 == r2
    assert r1[0] != r1[1]  # another epoch, other noise


def test_suite_backend_refusals():
    from coaria.machine_io import SensorSuiteBackend, find_suite, load_suite
    with pytest.raises(ValueError, match="is for cad_backhoe"):
        SensorSuiteBackend(MockMachineBackend(), load_suite(find_suite("cad_backhoe_basic")))
    with pytest.raises(ValueError, match="sensor_taps"):
        SensorSuiteBackend(_Plain(), load_suite(find_suite("cad_wl_basic")))
    with pytest.raises(ValueError, match="tick"):
        SensorSuiteBackend(MockMachineBackend(tick_ns=5_000_000),
                           load_suite(find_suite("cad_wl_basic")))

    class _NoBoom(MockMachineBackend):  # taps without a mounted link
        def sensor_taps(self):
            t = super().sensor_taps()
            return dataclasses.replace(t, links={k: v for k, v in t.links.items()
                                                 if k != "front_body"})
    b = SensorSuiteBackend(_NoBoom(), load_suite(find_suite("cad_wl_basic")))
    with pytest.raises(ValueError, match="front_body"):
        b.connect()
