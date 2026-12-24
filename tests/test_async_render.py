"""Asynchronous rendering (render worker process): same images as sync rendering at the same
acquisition stamp, frames stamped with their acquisition time (never newer than the observation),
physics unchanged, worker shut down on disconnect. Skipped without Genesis."""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy


def _run(mode: str, wait: bool = True, seconds: float = 3.0):
    cfg = GenesisWLConfig(model="cad_wl", material="soil", cameras=("chase", "closeup", "ego"),
                          camera_res=(160, 96), render_mode=mode, render_wait=wait,
                          scenery=False, grain_pool=0)  # subject: rendering (no grain pool)
    be = GenesisWheelLoaderBackend(cfg)
    pol = WheelLoaderDigPolicy(5 * be.tick_ns, DigParams(dig_boom=0.02, approach_distance=5.2))
    be.connect()
    frames, ages = {}, []
    try:
        obs = be.reset()
        pol.reset()
        for _ in range(int(20 * seconds)):
            be.send_action(pol.act(obs))
            obs = be.step(5)
            for sf in obs.sensors:
                assert sf.stamp.epoch == obs.stamp.epoch
                ages.append(obs.stamp.ns - sf.stamp.ns)
                frames[(sf.name, sf.stamp.ns)] = sf.payload
        g = be.ground_truth()
        proc = getattr(be._renderer, "_proc", None)
    finally:
        be.disconnect()
    return frames, ages, g, be.render_stats(), proc


def test_async_frames_match_sync_and_are_stamped_at_acquisition():
    fs, ages_s, gs_, _, _ = _run("sync")
    fa, ages_a, ga, stats, proc = _run("async")
    common = sorted(set(fs) & set(fa))
    assert len(common) >= 0.95 * len(fs)
    assert all(np.array_equal(fs[k], fa[k]) for k in common)  # pixel-identical
    assert max(ages_s) == 0  # sync: rendered in the step
    assert min(ages_a) >= 0 and max(ages_a) == 50_000_000  # async: one camera period old
    assert ga.payload_mass == gs_.payload_mass  # rendering does not touch the physics
    assert np.array_equal(ga.base_pos, gs_.base_pos)
    assert stats["skipped"] == 0 and stats["delivered"] >= 59
    assert proc is not None and proc.poll() is not None  # worker exited on disconnect


def test_async_without_waiting_skips_camera_ticks_instead_of_blocking():
    _, ages, _, stats, _ = _run("async", wait=False, seconds=2.0)
    assert stats["submitted"] - stats["delivered"] in (0, 1)  # at most one frame in flight
    # connect() and reset() each render one frame, then 40 camera ticks: each is sent or skipped
    assert stats["skipped"] + stats["submitted"] == 42
    assert min(ages) >= 0
