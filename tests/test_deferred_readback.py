"""Deferred readback (render_mode "deferred", coaria.backends.deferred_readback): the images
of sync rendering, one render late, with their acquisition stamps; physics unchanged; the last
frame comes back at flush_render; a reset drops the frame of the old episode. Skipped without
Genesis."""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy


def _run(mode: str, seconds: float = 2.0, reset_twice: bool = False):
    cfg = GenesisWLConfig(model="cad_wl", material="soil", cameras=("chase", "ego"),
                          camera_res=(160, 96), render_mode=mode, scenery=False, grain_pool=0)
    be = GenesisWheelLoaderBackend(cfg)
    pol = WheelLoaderDigPolicy(5 * be.tick_ns, DigParams(dig_boom=0.02, approach_distance=5.2))
    be.connect()
    seq = []
    try:
        obs = be.reset()
        if reset_twice:  # a frame in flight at the reset belongs to the old episode
            be.send_action(pol.act(obs))
            be.step(5)
            obs = be.reset()
        pol.reset()
        seq.append({sf.name: (sf.payload.copy(), sf.stamp) for sf in obs.sensors})
        for _ in range(int(20 * seconds)):
            be.send_action(pol.act(obs))
            obs = be.step(5)
            for sf in obs.sensors:
                assert sf.stamp.epoch == obs.stamp.epoch
                assert sf.stamp.ns <= obs.stamp.ns
            seq.append({sf.name: (sf.payload.copy(), sf.stamp) for sf in obs.sensors})
        flushed = be.flush_render()
        last = {sf.name: (sf.payload.copy(), sf.stamp) for sf in be.observe().sensors}
        g = be.ground_truth()
    finally:
        be.disconnect()
    return seq, flushed, last, g


def test_deferred_frames_are_the_sync_frames_one_render_late():
    S, fs, _, gs_ = _run("sync")
    D, fd, last, gd = _run("deferred")
    assert fs == 0 and fd == 2  # sync: nothing in flight; deferred: the last frame of 2 cameras
    for i in range(len(S)):
        j = max(i - 1, 0)  # deferred step i shows the frame of step i - 1 (the reset frame at 0)
        for c in S[i]:
            assert np.array_equal(S[j][c][0], D[i][c][0]), (i, c)
            assert S[j][c][1] == D[i][c][1]
    for c in S[-1]:  # the frame still pending at the end comes back at flush_render
        assert np.array_equal(S[-1][c][0], last[c][0]) and S[-1][c][1] == last[c][1]
    assert gd.payload_mass == gs_.payload_mass  # rendering does not touch the physics
    assert np.array_equal(gd.base_pos, gs_.base_pos)


def test_deferred_reset_drops_the_frame_of_the_old_episode():
    D, _, _, _ = _run("deferred", seconds=0.5, reset_twice=True)
    first = D[0]
    assert set(first) == {"camera_chase", "camera_ego"}  # the first observation after reset carries images
    assert all(st.ns == 0 and st.epoch == D[-1]["camera_chase"][1].epoch for _, st in first.values())


def test_deferred_config_checks():
    with pytest.raises(ValueError, match="deferred"):
        GenesisWheelLoaderBackend(GenesisWLConfig(render_mode="deferred", show_viewer=True))
    with pytest.raises(ValueError, match="render_mode"):
        GenesisWheelLoaderBackend(GenesisWLConfig(render_mode="later"))
