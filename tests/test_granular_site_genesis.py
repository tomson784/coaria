"""Site machines' particle mode on Genesis: cad_dozer
small_windrow, short push. Skipped without Genesis + CUDA or the assets/models machines.

Run one Genesis GPU process at a time (do not run other GPU jobs in parallel), with
LD_LIBRARY_PATH=/usr/lib/wsl/lib on WSL2:
  env -u PYTHONPATH PYTHONPATH=src LD_LIBRARY_PATH=/usr/lib/wsl/lib \\
      .venv/bin/python -m pytest -q tests/test_granular_site_genesis.py
"""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")
pytest.importorskip("trimesh")
torch = pytest.importorskip("torch")
if not torch.cuda.is_available():
    pytest.skip("CUDA not available (mpm needs the GPU backend)", allow_module_level=True)

from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.site_scenarios import build_scenario
from coaria.robots.cad_models import CAD_MODELS
from coaria.terrain.protocol import ledger_errors

pytestmark = pytest.mark.skipif(not CAD_MODELS["cad_dozer"].available(),
                                reason="assets/models cad_dozer not present")


def test_dozer_windrow_push_and_release(tmp_path):
    cfg, pol = build_scenario("cad_dozer", granular="mpm", device="gpu", scenery=False,
                              out_dir=str(tmp_path), motion="kinematic")
    sim = SiteSimulator(cfg)
    sim._build()
    t, pt = sim.terrain, sim.patch
    v0 = sim.v0
    assert pt.state == "active" and pt.n_active > 15000
    assert t.dynamic_volume == pytest.approx(pt.n_active * 0.05 ** 3, rel=1e-12)
    x_start = pt.read_positions()[:, 0].mean()
    st = sim.state()
    for _ in range(120):  # 6 s: lower, then push
        sim.send(pol.act(st))
        st = sim.step(5)
        assert ledger_errors(t, v0) == [] and sim.granular_check() == []
    assert pol.phase == "push"
    pos = pt.read_positions()
    assert np.isfinite(pos).all()
    assert pos[:, 0].mean() > x_start + 0.3  # the blade moved the windrow forward
    px = sim.proxies["blade_proxy"].summary()
    assert px["checks"] > 0 and px["pos_err_max_m"] < 0.005
    sim.release_patch()
    assert pt.state == "idle" and t.dynamic_volume == 0.0
    assert ledger_errors(t, v0) == []
    assert sim.granular_log["ledger_errors"] == 0
