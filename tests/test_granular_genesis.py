"""Genesis particle patch (experimental): short activation / release round trip.

Skipped without Genesis + CUDA. Run one Genesis GPU process at a time
(do not run other GPU jobs in parallel),
with LD_LIBRARY_PATH=/usr/lib/wsl/lib on WSL2:
  env -u PYTHONPATH PYTHONPATH=src LD_LIBRARY_PATH=/usr/lib/wsl/lib \\
      .venv/bin/python -m pytest -q tests/test_granular_genesis.py
"""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")
torch = pytest.importorskip("torch")
if not torch.cuda.is_available():
    pytest.skip("CUDA not available (mpm needs the GPU backend)", allow_module_level=True)

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.core.contracts import Action
from coaria.terrain.protocol import ledger_errors


def test_mpm_small_pile_activation_release_round_trip():
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                   wheel_support=False, scenery=False))
    be.connect()
    try:
        be.reset()
        t, pt = be.terrain, be.patch
        v0 = be.initial_volume
        assert pt.state == "active" and pt.n_active > 20000
        assert t.dynamic_volume == pytest.approx(pt.n_active * 0.05 ** 3, rel=1e-12)
        ticks = be.cfg.physics_hz // 20
        for k in range(20):  # 1 s, machine at rest: the pile settles
            st = be._stamp()
            be.send_action(Action(st, st.ns + 2 * ticks * be.tick_ns, k, 0.0, 0.0, 0.0, 0.0))
            be.step(ticks)
            assert ledger_errors(t, v0) == [] and be.granular_check() == []
        gt = be.ground_truth()
        assert gt.patch_state == "active" and gt.particles_lost == 0
        pos = pt.read_positions()
        assert np.isfinite(pos).all()
        parts = be._host.particles
        rel = pt.release(t, parts._hold(parts.tools[0], parts.tools[0].targets()))
        assert rel.count == gt.particles_active and rel.n_outside == 0
        assert pt.state == "idle" and t.dynamic_volume == 0.0
        assert ledger_errors(t, v0) == []
        act = pt.entity.get_particles_active().cpu().numpy()
        assert int(np.asarray(act).astype(bool).sum()) == 0
    finally:
        be.disconnect()
