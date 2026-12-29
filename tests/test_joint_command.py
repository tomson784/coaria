"""Joint-level commands: schema, converters, ConvertingBackend (no simulator)."""
from __future__ import annotations

import sys
import types

import pytest

from coaria.adapters.ros2.config import BridgeConfig
from coaria.core.contracts import ClockDomain, Observation, RobotState, Stamp
from coaria.core.machine import (
    ChannelSpec,
    CommandState,
    MachineCommand,
    MachineFeedback,
    MachineSchema,
    SchemaRole,
    joint_rate_schema,
)
from coaria.joint_io import (
    ConvertingBackend,
    IdentityConverter,
    MachineInfo,
    load_converter,
)
from coaria.joint_io.converter import check_converter
from coaria.joint_io.samples.wheel_loader_drive import WheelLoaderDriveSample

WHEELS = ("w_rl", "w_rr", "w_fl", "w_fr")
WORK = ("art", "boom", "bucket")
JS = joint_rate_schema("toy_joints", tuple(zip(WORK, (0.5, 0.35, 0.8), strict=True)),
                       tuple((w, 3.75) for w in WHEELS))
INFO = MachineInfo("toy", JS, WORK, WHEELS, 0.8)
TICK = 10_000_000


def test_joint_rate_schema():
    assert JS.id == "toy_joints/0.1" and JS.role is SchemaRole.JOINT
    assert [c.name for c in JS.inputs] == list(WORK + WHEELS)
    assert all(c.unit == "rad/s" and c.neutral == 0.0 for c in JS.inputs)
    assert JS.fallback_inputs() == (0.0,) * 7
    assert [c.name for c in JS.outputs][:3] == [f"{n}_position" for n in WORK]
    assert {c.name for c in JS.outputs[3:]} == {f"{n}_velocity" for n in WORK + WHEELS}
    JS.check_inputs((0.5, -0.35, 0.8, 3.75, -3.75, 0.0, 1.0))
    with pytest.raises(ValueError):  # rejected, not clamped
        JS.check_inputs((0.6, 0, 0, 0, 0, 0, 0))
    with pytest.raises(ValueError):
        joint_rate_schema("x", (("a", 1.0),), (("a", 1.0),))  # duplicate names
    with pytest.raises(ValueError):
        joint_rate_schema("x", (("a", 0.0),))  # limit must be positive


def test_sample_converts_speed_to_wheel_spin():
    conv = WheelLoaderDriveSample(INFO)
    check_converter(conv, INFO)
    assert conv.schema.id == "sample_wl_drive/0.1"
    assert conv.schema.outputs == JS.outputs
    out = conv.convert((2.0, 0.1, -0.2, 0.3))
    assert out[:3] == (0.1, -0.2, 0.3)
    assert out[3:] == pytest.approx((2.0 / 0.8,) * 4)
    vmax = conv.schema.inputs[0].hi
    JS.check_inputs(conv.convert((vmax, 0, 0, 0)))  # full speed stays inside the joint limit
    JS.check_inputs(conv.convert((-vmax, 0, 0, 0)))


def test_identity_and_loading():
    conv = load_converter("identity", INFO)
    assert isinstance(conv, IdentityConverter) and conv.schema is JS
    assert isinstance(load_converter("sample_wl_drive", INFO), WheelLoaderDriveSample)
    with pytest.raises(ValueError, match="unknown joint converter"):
        load_converter("nope", INFO)
    with pytest.raises(ValueError):
        load_converter("no_such_module_xyz:Conv", INFO)


class _BadFallback:
    def __init__(self, info):
        self.joint_schema = info.joint_schema
        self.schema = MachineSchema("bad", "0.1", (ChannelSpec("speed", "m/s", -1, 1),),
                                    info.joint_schema.outputs, fallback=(("speed", 0.5),))

    def convert(self, values):
        return (0.0, 0.0, 0.0) + (values[0],) * 4


def test_user_converter_by_module_path_and_checks(monkeypatch):
    mod = types.ModuleType("my_conv_mod")
    mod.Good = WheelLoaderDriveSample
    mod.Bad = _BadFallback
    mod.NotAConverter = lambda info: object()
    monkeypatch.setitem(sys.modules, "my_conv_mod", mod)
    assert isinstance(load_converter("my_conv_mod:Good", INFO), WheelLoaderDriveSample)
    with pytest.raises(ValueError, match="fallback"):
        load_converter("my_conv_mod:Bad", INFO)
    with pytest.raises(ValueError, match="needs `schema`"):
        load_converter("my_conv_mod:NotAConverter", INFO)
    other = MachineInfo("other", joint_rate_schema("other_joints", (("a", 1.0),)), ("a",), (),
                        1.0)
    with pytest.raises(ValueError, match="the machine takes"):
        check_converter(WheelLoaderDriveSample(INFO), other)


class FakeJointBackend:
    """Minimal backend in control mode "joint": records commands, reports their values."""

    def __init__(self, schema):
        self.schema, self.tick_ns, self.cfg = schema, TICK, types.SimpleNamespace(model="toy")
        self.received: list[MachineCommand] = []
        self.tick, self.epoch, self.cmd = 0, 1, None
        self.extra = "inner attribute"

    def _stamp(self):
        return Stamp(self.tick * TICK, ClockDomain.SIM, self.epoch)

    def connect(self):
        pass

    def disconnect(self):
        pass

    def reset(self, *, seed=0):
        self.tick, self.cmd = 0, None
        self.epoch += 1
        return self.observe()

    def send_command(self, cmd):
        if cmd.schema_id != self.schema.id or not cmd.valid_at(self._stamp()):
            raise ValueError("rejected by the inner backend")
        self.received.append(cmd)
        self.cmd = cmd

    def step(self, ticks=1):
        self.tick += ticks
        return self.observe()

    def observe(self):
        c = self.cmd
        active = c is not None and c.valid_at(self._stamp())
        st = CommandState.ACTIVE if active else (
            CommandState.EXPIRED if c is not None else CommandState.NO_COMMAND)
        applied = c.values if active else self.schema.fallback_inputs()
        fb = MachineFeedback(self._stamp(), self.schema.id, (0.0,) * len(self.schema.outputs),
                             st, c.sequence if c else -1, tuple(applied))
        return Observation(self._stamp(), RobotState(), machine=fb)


def test_converting_backend_forwards_and_reports():
    inner = FakeJointBackend(JS)
    be = ConvertingBackend(inner, WheelLoaderDriveSample(INFO))
    be.connect()
    assert be.schema.id == "sample_wl_drive/0.1" and be.tick_ns == TICK
    assert be.extra == "inner attribute"  # pass-through (cameras, prepare_next_tick, ...)
    now = be.observe().stamp
    cmd = be.schema.command(now, now.ns + 5 * TICK, 7, vehicle_speed=1.6, boom_rate=0.2)
    be.send_command(cmd)
    j = inner.received[-1]
    assert (j.schema_id, j.stamp, j.valid_until_ns, j.sequence) == (
        JS.id, cmd.stamp, cmd.valid_until_ns, 7)
    assert j.values[1] == 0.2 and j.values[3:] == pytest.approx((2.0,) * 4)
    fb = be.step(1).machine
    assert fb.schema_id == "sample_wl_drive/0.1" and fb.command_state is CommandState.ACTIVE
    assert fb.applied_inputs == cmd.values  # in the developer's units
    fb = be.step(10).machine  # expired: the joint fallback runs, the converter's is reported
    assert fb.command_state is CommandState.EXPIRED
    assert fb.applied_inputs == be.schema.fallback_inputs()
    with pytest.raises(ValueError, match="machine expects"):
        be.send_command(JS.command(be.observe().stamp, be.observe().stamp.ns + TICK, 8))
    with pytest.raises(ValueError):  # out of the converter schema's range: rejected
        s = be.observe().stamp
        be.send_command(MachineCommand(s, s.ns + TICK, 9, be.schema.id, (99.0, 0, 0, 0)))
    assert be.counters == {"accepted": 1, "rejected": 2}
    with pytest.raises(ValueError, match="control_mode 'joint'"):
        ConvertingBackend(FakeJointBackend(joint_rate_schema("x", (("a", 1.0),))),
                          WheelLoaderDriveSample(INFO))


def test_applied_inputs_change_with_the_step():
    be = ConvertingBackend(FakeJointBackend(JS), WheelLoaderDriveSample(INFO))
    be.connect()

    def send(seq, rate):
        now = be.inner._stamp()
        be.send_command(be.schema.command(now, now.ns + 5 * TICK, seq, boom_rate=rate))
        return be.observe().machine.applied_inputs
    send(1, 0.1)
    first = be.step(1).machine.applied_inputs
    assert 0.1 in first
    assert send(2, 0.2) == first  # sent, not taken by a step yet
    assert 0.2 in be.step(1).machine.applied_inputs
    assert 0.2 in be.observe().machine.applied_inputs


class Dividing(WheelLoaderDriveSample):
    def convert(self, values):
        if values[1] > 0.25:
            raise ZeroDivisionError("boom")
        return super().convert(values)


def test_an_exception_of_the_converter_refuses_the_command(monkeypatch):
    inner = FakeJointBackend(JS)
    be = ConvertingBackend(inner, Dividing(INFO))
    be.connect()
    now = be.observe().stamp
    i = [c.name for c in be.schema.inputs]
    with pytest.raises(ValueError, match="ZeroDivisionError: boom"):
        be.send_command(be.schema.command(now, now.ns + TICK, 1, **{i[1]: 0.3}))
    assert be.counters == {"accepted": 0, "rejected": 1} and not inner.received
    assert "ZeroDivisionError" in be.last_reject

    def factory(info):
        raise KeyError("no_such_joint")
    mod = types.ModuleType("my_failing_mod")
    mod.F = factory
    monkeypatch.setitem(sys.modules, "my_failing_mod", mod)
    with pytest.raises(ValueError, match="my_failing_mod:F.*KeyError.*no_such_joint"):
        load_converter("my_failing_mod:F", INFO)


def test_bridge_config_joint_converter():
    BridgeConfig(backend="genesis", joint_converter="sample_wl_drive")
    with pytest.raises(ValueError, match="Genesis backend"):
        BridgeConfig(backend="mock", joint_converter="identity")
    with pytest.raises(ValueError, match="exclusive"):
        BridgeConfig(backend="genesis", joint_converter="identity",
                     machine_io_profile="wl_ecu_example")
