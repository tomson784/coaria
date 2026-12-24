"""Genesis wheel loader driven by joint-level commands. Skipped without Genesis.

Loose sanity bounds on provisional simulation values, not real-machine data.
"""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")
pytest.importorskip("torch")

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.core.contracts import Action
from coaria.core.machine import CommandState
from coaria.joint_io import ConvertingBackend, load_converter, wheel_loader_info


@pytest.fixture(scope="module")
def be():
    # pile moved out of the way: flat ground in front of the machine
    b = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", control_mode="joint",
                                                  pile_center=(100.0, 0.0), grain_pool=0))
    b.connect()
    yield b
    b.disconnect()


def run(be, obs, seq, seconds, **joints):
    """A 100 ms joint command every 20 ms for `seconds` (channels not given: 0)."""
    S = be.schema
    for _ in range(round(seconds * 50)):
        seq += 1
        st = obs.stamp
        be.send_command(S.command(st, st.ns + 100_000_000, seq, **joints))
        obs = be.step(2)
    return obs, seq


def test_schema_names_the_model_joints(be):
    sp, S = be.spec, be.schema
    assert S.id == "cad_wl_joints/0.1" and S is be.joint_schema
    assert [c.name for c in S.inputs] == [sp.steer_joint, sp.boom_joint, sp.bucket_joint,
                                          *sp.wheel_joints]
    w = S.inputs[3].hi
    assert w == pytest.approx(be.cfg.max_speed / sp.wheel_radius)


def test_wheel_spin_drives_forward_and_expiry_stops(be):
    obs, sp, S = be.reset(), be.spec, be.schema
    x0 = be.ground_truth().base_pos[0]
    omega = 2.0  # rad/s on every wheel
    obs, seq = run(be, obs, 0, 3.0, **{n: omega for n in sp.wheel_joints})
    fb = S.named(obs.machine.values, outputs=True)
    assert obs.machine.command_state is CommandState.ACTIVE
    spins = [fb[f"{n}_velocity"] for n in sp.wheel_joints]
    assert np.allclose(spins, omega, atol=0.15)  # the wheels follow the demand
    assert be.ground_truth().base_pos[0] - x0 > 0.8 * omega * sp.wheel_radius * 2.0
    obs = be.step(300)  # no command: expiry -> wheels to 0, joints held
    fb = S.named(obs.machine.values, outputs=True)
    assert obs.machine.command_state is CommandState.EXPIRED
    assert max(abs(fb[f"{n}_velocity"]) for n in sp.wheel_joints) < 0.05
    with pytest.raises(RuntimeError, match="send_command"):
        st = obs.stamp
        be.send_action(Action(st, st.ns + 100_000_000, seq + 1))


def test_boom_rate_raises_and_holds(be):
    obs, sp, S = be.reset(), be.spec, be.schema
    b0 = S.named(obs.machine.values, outputs=True)[f"{sp.boom_joint}_position"]
    obs, seq = run(be, obs, 0, 2.0, **{sp.boom_joint: 0.3})
    b1 = S.named(obs.machine.values, outputs=True)[f"{sp.boom_joint}_position"]
    assert b1 > b0 + 0.4
    obs, _ = run(be, obs, seq, 1.0)  # rate 0: held (no sag)
    b2 = S.named(obs.machine.values, outputs=True)[f"{sp.boom_joint}_position"]
    assert abs(b2 - b1) < 0.03


def test_sample_converter_drives_at_the_speed(be):
    cb = ConvertingBackend(be, load_converter("sample_wl_drive", wheel_loader_info(be)))
    obs = cb.reset()
    x0 = be.ground_truth().base_pos[0]
    for seq in range(1, 151):  # 3 s
        st = obs.stamp
        cb.send_command(cb.schema.command(st, st.ns + 100_000_000, seq, vehicle_speed=1.5))
        obs = cb.step(2)
    assert obs.machine.schema_id == "sample_wl_drive/0.1"
    assert obs.machine.applied_inputs[0] == 1.5
    assert abs(obs.state.vehicle_velocity - 1.5) < 0.3
    assert be.ground_truth().base_pos[0] - x0 > 3.0
