"""`SceneBackend` conformance: the same checks for the mock scene (standard library only) and the
scene of the machine models (NumPy; skipped without it)."""
import os
import subprocess
import sys

import pytest

from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.interfaces import MachinePort, SceneBackend
from coaria.core.machine import CommandState
from coaria.core.scene import SimClock


def _mock(tmp_path):
    from coaria.backends.mock_scene import MockScene
    return MockScene((("a", "m1"), ("b", "m2"), ("c", "m1")))


def _models(tmp_path):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    from coaria.robots.cad_models import CAD_MODELS
    if not all(CAD_MODELS[m].available() for m in ("cad_wl", "cad_backhoe")):
        pytest.skip("assets/models not present")
    return MachineScene(MachineSceneConfig(machines=(
        MachineEntry("a", "cad_wl", motion="kinematic"),
        MachineEntry("b", "cad_backhoe", (0.0, 8.0, 0.0), motion="kinematic"),
        MachineEntry("c", "cad_wl", (0.0, -8.0, 0.0), motion="kinematic")), out_dir=str(tmp_path)))


@pytest.fixture(params=[_mock, _models], ids=["mock", "models"])
def scene(request, tmp_path):
    s = request.param(tmp_path)
    s.connect()
    yield s
    s.disconnect()


def _cmd(scene, name, sequence=0, ticks=10, frac=0.2, stamp=None):
    m, st = scene.machines[name], stamp or scene.stamp()
    return m.schema.command(st, st.ns + ticks * scene.tick_ns, sequence,
                            **{c.name: frac * c.hi for c in m.schema.inputs})


def _moved(obs):
    return max(abs(v) for v in obs.machine.values)


def test_members(scene):
    assert isinstance(scene, SceneBackend)
    assert list(scene.machines) == ["a", "b", "c"]
    for name, m in scene.machines.items():
        assert isinstance(m, MachinePort) and m.name == name
    a, b, c = scene.machines.values()
    assert a.schema.id == c.schema.id != b.schema.id  # two machines of one model


def test_one_clock_for_every_machine(scene):
    obs = scene.reset()
    epoch = scene.stamp().epoch
    assert {o.stamp for o in obs.values()} == {Stamp(0, ClockDomain.SIM, epoch)}
    obs = scene.step(3)
    assert {o.stamp for o in obs.values()} == {Stamp(3 * scene.tick_ns, ClockDomain.SIM, epoch)}
    assert all(o.machine.stamp == o.stamp for o in obs.values())
    assert obs["a"].machine.command_state is CommandState.NO_COMMAND
    for ticks in (0, 1.0):
        with pytest.raises(ValueError, match="positive integer"):
            scene.step(ticks)


def test_a_command_moves_its_machine_alone_and_expires_alone(scene):
    idle = {n: o.machine.values for n, o in scene.step(1).items()}
    scene.machines["a"].send_command(_cmd(scene, "a", ticks=2, frac=0.5))
    scene.machines["b"].send_command(_cmd(scene, "b", 7, ticks=100, frac=0.5))
    obs = scene.step(2)
    assert _moved(obs["a"]) > 1e-3 and _moved(obs["b"]) > 1e-3
    assert obs["c"].machine.values == idle["c"]
    assert [o.machine.command_state for o in obs.values()] == [
        CommandState.ACTIVE, CommandState.ACTIVE, CommandState.NO_COMMAND]
    obs = scene.step(1)
    a, b = obs["a"].machine, obs["b"].machine
    assert a.command_state is CommandState.EXPIRED and set(a.applied_inputs) == {0.0}
    assert b.command_state is CommandState.ACTIVE and b.last_sequence == 7


def test_reset_starts_a_new_epoch_and_drops_the_commands(scene):
    old = scene.stamp()
    first = {n: o.machine.values for n, o in scene.observe().items()}
    for n in scene.machines:
        scene.machines[n].send_command(_cmd(scene, n, 3, ticks=100))
    scene.step(5)
    obs = scene.reset()
    assert scene.stamp().epoch == old.epoch + 1
    for n, o in obs.items():
        assert o.machine.command_state is CommandState.NO_COMMAND
        assert o.machine.values == first[n]
        with pytest.raises(ValueError, match="epoch"):
            scene.machines[n].send_command(_cmd(scene, n, 4, stamp=old))
        scene.machines[n].send_command(_cmd(scene, n, 0))  # the sequence starts again


def test_disconnected_scene_refuses_to_step(scene):
    scene.disconnect()
    for call in (scene.step, scene.reset):
        with pytest.raises(RuntimeError, match="disconnected"):
            call()
    scene.connect()


def test_clock_checks_its_tick():
    with pytest.raises(ValueError, match="positive integer"):
        SimClock(0)


def test_light_imports():
    code = ("import sys, coaria.core.scene, coaria.core.interfaces, coaria.backends.mock_scene\n"
            "bad = [k for k in sys.modules if k.split('.')[0] in\n"
            "       ('numpy', 'torch', 'numba', 'genesis', 'rclpy')]\n"
            "assert not bad, bad\n")
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    r = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True,
                       check=False)
    assert r.returncode == 0, r.stderr


def test_sample_policy_addresses_every_machine_and_returns_to_the_start():
    from coaria.backends.mock_scene import MockScene
    from coaria.policies.scene_sample import PERIOD_S, SceneSample
    scene = MockScene((("a", "cad_wl"), ("b", "cad_backhoe"), ("c", "cad_backhoe")))
    scene.connect()
    obs = scene.reset()
    policy = SceneSample({n: m.schema for n, m in scene.machines.items()})
    total, steps = {}, round(PERIOD_S * 20)
    for _ in range(steps):
        cmds = policy.act(obs)
        assert set(cmds) == set(scene.machines)
        for n, cmd in cmds.items():
            scene.machines[n].send_command(cmd)
            for c, v in zip(scene.machines[n].schema.inputs, cmd.values, strict=True):
                assert c.lo < v < c.hi
                lo_hi = total.setdefault((n, c.name), [0.0, 0.0])
                lo_hi[v > 0] += v
        obs = scene.step(round(1e9 / 20 / scene.tick_ns))
    assert all(hi > 0.5 and abs(lo + hi) < 1e-9 for lo, hi in total.values())
    still = SceneSample({"a": scene.machines["a"].schema}, fraction=0.0).act(obs)["a"]
    assert set(still.values) == {0.0}
