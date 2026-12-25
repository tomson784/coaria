"""`CommandSimBackend` conformance: the same checks for every machine that takes `MachineCommand`s.

The Mock and the kinematic site machines run without Genesis. The wheel loader (machine-level and
joint-level commands) and a dynamic site machine need a Genesis scene (host CPU) and are skipped
without Genesis. The kinematic wheel loader takes the 4-value Action only and is not a case here.
"""
import os
import subprocess
import sys

import pytest

pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.contracts import ClockDomain, Observation, Stamp
from coaria.core.interfaces import CommandSimBackend
from coaria.core.machine import CommandState, MachineCommand, MachineSchema
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.registry import SITE_KINDS, list_machines


def _mock(out_dir):
    return MockMachineBackend()


def _wheel_loader(control_mode):
    def make(out_dir):
        pytest.importorskip("genesis")
        pytest.importorskip("torch")
        from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig

        # pile moved out of the way: flat ground in front of the machine
        return GenesisWheelLoaderBackend(GenesisWLConfig(
            model="cad_wl", control_mode=control_mode, pile_center=(100.0, 0.0), grain_pool=0))
    return make


def _site(machine, motion):
    def make(out_dir):
        if motion == "dynamic":
            pytest.importorskip("genesis")
            pytest.importorskip("torch")
        from coaria.backends.genesis_site import SiteSimulator
        from coaria.backends.site_joint import SiteJointBackend
        from coaria.backends.site_scenarios import build_scenario

        cfg, _ = build_scenario(machine, motion=motion, grain_pool=0, out_dir=str(out_dir))
        return SiteJointBackend(SiteSimulator(cfg))
    return make


# case id -> (CAD model it needs or None, factory)
CASES = {
    "mock": (None, _mock),
    "cad_wl-dynamic-machine": ("cad_wl", _wheel_loader("machine")),
    "cad_wl-dynamic-joint": ("cad_wl", _wheel_loader("joint")),
    **{f"{m}-kinematic-joint": (m, _site(m, "kinematic")) for m in list_machines(SITE_KINDS)},
    "cad_backhoe-dynamic-joint": ("cad_backhoe", _site("cad_backhoe", "dynamic")),
}


@pytest.fixture(scope="module", params=CASES)
def built(request, tmp_path_factory):
    """One backend per case for the whole module: a Genesis scene is built once."""
    model, make = CASES[request.param]
    if model is not None and not CAD_MODELS[model].available():
        pytest.skip(f"assets/models ({model}) not present")
    return make(tmp_path_factory.mktemp("backend"))


@pytest.fixture
def be(built):
    built.connect()  # starts a new episode
    yield built
    built.disconnect()


def _values(schema):
    """Small non-neutral inputs within the ranges (discrete channels stay neutral)."""
    return tuple(c.neutral if c.discrete is not None else 0.1 * c.hi for c in schema.inputs)


def _cmd(be, sequence, *, ticks=10, stamp=None, schema_id=None, values=None):
    """A command valid for `ticks` ticks. No schema attached: the backend has to check it."""
    st = stamp or be.observe().stamp
    return MachineCommand(st, st.ns + ticks * be.tick_ns, sequence, schema_id or be.schema.id,
                          _values(be.schema) if values is None else values)


def test_members_and_schema(be):
    assert isinstance(be, CommandSimBackend)
    assert isinstance(be.schema, MachineSchema) and be.schema.inputs and be.schema.outputs
    assert type(be.tick_ns) is int and be.tick_ns > 0
    be.schema.check_inputs(be.schema.fallback_inputs())
    assert _values(be.schema) != be.schema.fallback_inputs()  # the checks below can tell them


def test_connect_starts_an_episode_without_a_command(be):
    obs = be.observe()
    assert isinstance(obs, Observation)
    assert obs.stamp.ns == 0 and obs.stamp.domain is ClockDomain.SIM
    fb = obs.machine
    assert fb.stamp == obs.stamp and fb.schema_id == be.schema.id
    assert len(fb.values) == len(be.schema.outputs)
    assert fb.command_state is CommandState.NO_COMMAND and fb.last_sequence == -1
    assert fb.applied_inputs == be.schema.fallback_inputs()


def test_reconnect_starts_a_new_epoch(be):
    be.send_command(_cmd(be, 7))
    old = be.step(2).stamp
    be.disconnect()
    be.connect()
    obs = be.observe()
    assert obs.stamp.ns == 0 and obs.stamp.epoch > old.epoch
    assert obs.machine.command_state is CommandState.NO_COMMAND
    with pytest.raises(ValueError, match="epoch"):
        be.send_command(_cmd(be, 8, stamp=Stamp(0, ClockDomain.SIM, old.epoch)))
    be.send_command(_cmd(be, 0))  # the sequence starts again


def test_step_advances_the_clock_and_observe_does_not(be):
    epoch = be.observe().stamp.epoch
    assert be.step().stamp == Stamp(be.tick_ns, ClockDomain.SIM, epoch)
    obs = be.step(3)
    assert obs.stamp == Stamp(4 * be.tick_ns, ClockDomain.SIM, epoch)
    assert obs.machine.stamp == obs.stamp
    assert obs.machine.command_state is CommandState.NO_COMMAND
    assert be.observe().stamp == be.observe().stamp == obs.stamp
    for ticks in (0, -1, 1.0):
        with pytest.raises(ValueError, match="positive integer"):
            be.step(ticks)
    assert be.observe().stamp == obs.stamp


def test_accepted_command_is_applied(be):
    be.send_command(_cmd(be, 3))
    fb = be.step(2).machine
    assert fb.command_state is CommandState.ACTIVE and fb.last_sequence == 3
    assert fb.applied_inputs == _values(be.schema)


def test_commands_and_their_expiry_change_the_motion(be):
    """Judged from the measured outputs, not from the inputs the backend reports as applied."""
    def outputs(valid_ticks):
        """The outputs 20 ticks into a new episode with a command valid for `valid_ticks`."""
        be.disconnect()
        be.connect()
        if valid_ticks:
            be.send_command(_cmd(be, 0, ticks=valid_ticks))
        return be.step(20).machine.values

    def difference(a, b):
        return max(abs(x - y) for x, y in zip(a, b, strict=True))

    idle, driven, expired = outputs(0), outputs(100), outputs(3)
    assert difference(driven, idle) > 1e-2
    assert difference(driven, expired) > 1e-2  # an expired command drives no further


def test_rejected_commands_change_nothing(be):
    be.step(5)
    be.send_command(_cmd(be, 5, ticks=100))
    now, good = be.step().stamp, _values(be.schema)
    t = be.tick_ns
    too_high = (be.schema.inputs[0].hi * 2, *good[1:])
    rejected = [
        ("machine expects", _cmd(be, 6, schema_id="no_such_machine/0.1")),
        ("inputs, got", _cmd(be, 6, values=good[:-1])),
        ("outside", _cmd(be, 6, values=too_high)),
        ("clock/epoch", _cmd(be, 6, stamp=Stamp(now.ns, ClockDomain.ROS, now.epoch))),
        ("clock/epoch", _cmd(be, 6, stamp=Stamp(now.ns, ClockDomain.SIM, now.epoch + 1))),
        ("future-dated", _cmd(be, 6, stamp=Stamp(now.ns + t, ClockDomain.SIM, now.epoch))),
        # valid_until_ns is exclusive: a command that ends now is expired
        ("expired", _cmd(be, 6, ticks=1, stamp=Stamp(now.ns - t, ClockDomain.SIM, now.epoch))),
        ("sequence must increase", _cmd(be, 5)),
        ("sequence must increase", _cmd(be, 4)),
    ]
    for match, cmd in rejected:
        with pytest.raises(ValueError, match=match):
            be.send_command(cmd)
    fb = be.step().machine  # the accepted command stays in effect
    assert fb.command_state is CommandState.ACTIVE and fb.last_sequence == 5
    assert fb.applied_inputs == good
    be.send_command(_cmd(be, 6))  # a rejected command does not use up its sequence number


def test_expiry_applies_the_fallback_until_a_new_command(be):
    be.send_command(_cmd(be, 0, ticks=3))
    fb = be.step(3).machine  # ticks 0, 1, 2 are inside the validity
    assert fb.command_state is CommandState.ACTIVE
    fb = be.step().machine
    assert fb.command_state is CommandState.EXPIRED and fb.last_sequence == 0
    assert fb.applied_inputs == be.schema.fallback_inputs()
    assert be.step(2).machine.command_state is CommandState.EXPIRED
    with pytest.raises(ValueError, match="sequence must increase"):
        be.send_command(_cmd(be, 0))
    be.send_command(_cmd(be, 1))
    fb = be.step().machine
    assert fb.command_state is CommandState.ACTIVE and fb.applied_inputs == _values(be.schema)


def test_protocol_import_paths():
    """The protocol comes from Core without third-party packages or adapters, and the ROS 2
    adapter module gives the same class without a warning."""
    code = ("import sys\nfrom coaria.core.interfaces import CommandSimBackend as core\n"
            "heavy = ('numpy', 'torch', 'numba', 'genesis', 'rclpy')\n"
            "bad = [k for k in sys.modules if k.split('.')[0] in heavy\n"
            "       or k.startswith(('coaria.adapters', 'coaria.backends'))]\n"
            "assert not bad, bad\n"
            "from coaria.adapters.ros2.backend import CommandSimBackend as adapter\n"
            "assert adapter is core\n")
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    r = subprocess.run([sys.executable, "-W", "error::DeprecationWarning", "-c", code], env=env,
                       capture_output=True, text=True, check=False)
    assert r.returncode == 0, r.stderr
