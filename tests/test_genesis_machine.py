"""Genesis wheel loader driven by machine-level commands. Skipped without Genesis.

Sim-time responses of provisional drive parameters; the thresholds are loose sanity bounds,
not real-machine data.
"""
import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("genesis")
pytest.importorskip("torch")

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.core.contracts import Action
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
from coaria.core.machine import CommandState


@pytest.fixture(scope="module")
def be():
    # pile moved out of the way: flat ground in front of the machine
    b = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", control_mode="machine",
                                                  pile_center=(100.0, 0.0), grain_pool=0))
    b.connect()
    yield b
    b.disconnect()


class Driver:
    def __init__(self, be):
        self.be, self.obs, self.seq = be, be.reset(), 0

    def run(self, seconds, **inputs):
        """Send a 100 ms command every 20 ms for `seconds`."""
        for _ in range(round(seconds * 50)):
            self.seq += 1
            st = self.obs.stamp
            self.be.send_command(S.command(st, st.ns + 100_000_000, self.seq, **inputs))
            self.obs = self.be.step(2)
        return S.named(self.obs.machine.values, outputs=True)


def test_accelerate_forward_then_brake_to_stop(be):
    d = Driver(be)
    fb = d.run(3.0, accelerator=1.0, direction=1.0)
    assert d.obs.machine.command_state is CommandState.ACTIVE
    assert fb["vehicle_speed"] > 3.0 and fb["engine_speed"] > 1800.0
    assert be.ground_truth().base_pos[0] > 3.0  # moved forward
    fb = d.run(4.0, service_brake=1.0)
    assert abs(fb["vehicle_speed"]) < 0.05 and fb["direction_state"] == 0.0


def test_boom_lever_raises_boom_and_holds(be):
    d = Driver(be)
    b0 = d.run(0.2)["boom_angle"]
    fb = d.run(2.0, accelerator=1.0, boom_lever=1.0)
    assert fb["boom_angle"] > b0 + 0.3
    assert fb["pump_pressure"] > be.drive.p.standby_bar  # boom carries its weight
    b1 = fb["boom_angle"]
    fb = d.run(1.0)  # lever released: the boom holds (no sag)
    assert abs(fb["boom_angle"] - b1) < 0.03
    assert abs(fb["vehicle_speed"]) < 0.05


def test_expiry_falls_back_to_brake_and_action_path_is_rejected(be):
    d = Driver(be)
    d.run(2.0, accelerator=1.0, direction=1.0)
    v = S.named(d.obs.machine.values, outputs=True)["vehicle_speed"]
    assert v > 2.0
    obs = be.step(300)  # no new command: expires after 100 ms
    fb = S.named(obs.machine.values, outputs=True)
    assert obs.machine.command_state is CommandState.EXPIRED
    assert obs.machine.applied_inputs == S.fallback_inputs()
    assert abs(fb["vehicle_speed"]) < 0.05
    with pytest.raises(RuntimeError):
        be.send_action(Action(obs.stamp, obs.stamp.ns + 1, 10**6))
    with pytest.raises(ValueError):  # sequence must increase
        be.send_command(S.command(obs.stamp, obs.stamp.ns + 1, d.seq))


def _dig(be, prepare: bool):
    """Dig into the pile with the tracker + dig policy every 20 ms (as the lockstep bridge
    does); with `prepare`, the command-independent part of each next tick runs between the
    steps (prepare_next_tick). Returns the commands, the feedback and the terrain
    ground truth."""
    from coaria.control import TargetTracker, observation_from_feedback
    from coaria.policies.wheel_loader_dig import WheelLoaderDigPolicy
    obs = be.reset()
    tr, pol = TargetTracker(), WheelLoaderDigPolicy(20_000_000)
    cmds, fbs, gts, payload = [], [], [], 0.0
    while pol.phase != "done" and len(cmds) < 5000:
        cmd = tr.command(obs.machine, pol.act(observation_from_feedback(obs.machine)))
        cmds.append((cmd.stamp.ns, cmd.sequence, cmd.values))
        be.send_command(cmd)
        obs = be.step(2)
        fbs.append(obs.machine.values)
        # terrain ground truth of every step, read before the next tick's part is prepared
        gt = be.ground_truth()
        gts.append((gt.payload_volume, gt.ground_volume, gt.terrain_revision))
        payload = max(payload, gt.payload_volume)
        if prepare:
            assert be.prepare_next_tick() and be.prepare_next_tick()  # idempotent
    return cmds, fbs, payload, gts


def test_prepare_next_tick_gives_the_same_dig(be):
    """prepare_next_tick only moves the terrain part of the next tick (not the wheel support)
    ahead of its command: the dig on the pile is bit for bit the same (commands, feedback,
    terrain after every step)."""
    center = be.cfg.pile_center
    be.cfg.pile_center = (13.0, 0.0)  # the pile in front (reset rebuilds the terrain)
    try:
        plain = _dig(be, prepare=False)
        prepared = _dig(be, prepare=True)
        obs = be.reset()
        assert be.prepare_next_tick()
        assert be.observe().machine == obs.machine  # observe() is not changed by it
        be.reset()  # drops the prepared tick
        assert not be._prepared
    finally:
        be.cfg.pile_center = center
        be.reset()
    assert plain[2] > 0.5  # the bucket did fill: the terrain interaction ran
    assert prepared[0] == plain[0]
    assert prepared[1] == plain[1]
    assert prepared[2] == plain[2]
    assert prepared[3] == plain[3]


def test_dig_against_the_wedge_resistance(be):
    """The resistance of the soil wedge acts on the machine: the bucket fills, the force
    does not drop out and does not tip it, and a prepared tick changes nothing."""
    import numpy as np
    center, resist = be.cfg.pile_center, be.unit.resist
    forces, tilt = [], []

    def log(*a):
        resist(*a)
        forces.append(be.unit.resist_last)
        tilt.append(be.base_pose()[1][2, 2])  # cosine to the vertical

    be.cfg.pile_center, be.cfg.resistance, be.unit.resist = (13.0, 0.0), "wedge", log
    try:
        plain = _dig(be, prepare=False)
        ran = np.array(forces)
        forces.clear()
        prepared = _dig(be, prepare=True)
    finally:
        be.cfg.pile_center, be.cfg.resistance = center, "simple"
        del be.unit.resist
        be.reset()
    assert plain[2] > 0.5
    assert 1e5 < ran.max() <= be.cfg.max_terrain_force
    assert np.diff(ran).min() > -5e4  # N in one tick
    assert np.degrees(np.arccos(min(tilt))) < 6.0
    assert prepared == plain and forces[:len(ran)] == ran.tolist()


def test_action_mode_updates_the_wheel_speed_tap(be):
    """Action mode: the wheel speed (mean wheel spin x tyre radius, the source of
    `sensor_taps().wheel_surface_speed`) is computed every tick as in the machine mode, so it
    is not stuck at 0; on flat ground it follows the body speed. `obs.state` stays the rigid
    body speed (privileged) and carries no machine feedback."""
    assert be.capabilities.state_source == "ideal"  # all modes
    be.set_control_mode("action")
    try:
        obs = be.reset()
        assert be.sensor_taps().wheel_surface_speed == 0.0
        for seq in range(1, 151):  # 3 s at 20 ms per action, 2.0 m/s target
            be.send_action(Action(obs.stamp, obs.stamp.ns + 100_000_000, seq,
                                  target_vehicle_velocity=2.0))
            obs = be.step(2)
        ws = be.sensor_taps().wheel_surface_speed
        v = obs.state.vehicle_velocity
        assert obs.machine is None
        assert v > 1.5
        assert ws > 1.5
        assert ws == pytest.approx(v, abs=0.15)
    finally:
        be.set_control_mode("machine")
        be.reset()


def test_the_bucket_reaction_reaches_the_simulation_with_the_prepared_tick(monkeypatch):
    """Payload and cutting resistance are handed to Genesis by the terrain part, once per tick,
    also when it runs ahead of the command."""
    b = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", control_mode="machine",
                                                  pile_center=(4.5, 0.0), grain_pool=0))
    b.connect()
    try:
        b.reset()
        solver, calls = b.scene.sim.rigid_solver, []
        apply = solver.apply_links_external_wrench
        monkeypatch.setattr(solver, "apply_links_external_wrench",
                            lambda **k: (calls.append(np.array(k["force"])), apply(**k))[1])
        assert b.prepare_next_tick()
        force = b.gt.last.force
        assert np.linalg.norm(force) > 0.0
        assert len(calls) == 1
        np.testing.assert_allclose(calls[0][b.unit.d.bucket_link_idx], force)
        assert np.count_nonzero(np.abs(calls[0]).sum(1)) == 1
        b.step(1)  # with the prepared part
        assert len(calls) == 1
    finally:
        b.disconnect()
