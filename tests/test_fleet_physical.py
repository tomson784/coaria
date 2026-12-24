"""Dynamic fleet: `run_fleet.py --models cad --motion dynamic`.

No Genesis: the option checks (motion value, CAD excavator, no particles) and the CLI exit
codes. The last test runs a full fleet episode in Genesis (host CPU backend; skipped without
Genesis): finite state, no phase timeouts, both trucks loaded and gone, ledger without errors,
joint torques within the limits.
"""
import subprocess
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator

ROOT = Path(__file__).resolve().parents[1]
CAD = {"excavator": "cad_backhoe", "loader": "cad_wl", "truck": "cad_truck", "plant": "cad"}


def test_motion_value_is_checked():
    with pytest.raises(ValueError, match="unknown motion model"):
        FleetSimulator(FleetConfig(motion="rigid", **CAD))


def test_physical_needs_the_cad_excavator():
    with pytest.raises(ValueError, match="dynamic excavator"):
        # not a dynamic crawler (refused before the model is looked up)
        FleetSimulator(FleetConfig(motion="dynamic", excavator="no_such_excavator"))


@pytest.mark.parametrize("name", ["fleet_loader_cut", "fleet_region", "fleet_cut_0.1"])
def test_physical_accepts_particles(name):
    """Dynamic x particles passes the motion check (the fleet builds its scene
    in the constructor, so only the validation is run here, without Genesis / a GPU)."""
    from coaria.terrain.granular_profile import load_profile
    prof = load_profile(str(ROOT / f"configs/granular/{name}.yaml"))
    sim = FleetSimulator.__new__(FleetSimulator)
    sim.cfg = FleetConfig(motion="dynamic", granular=prof, device="gpu", **CAD)
    sim._init_motion()
    assert sim.physical


def test_cli_rejects_the_removed_legacy_set(tmp_path):
    """The fleet "legacy" machine set was removed (2026-12-17): only `--models cad`."""
    r = subprocess.run([sys.executable, "scripts/run_fleet.py", "--models", "legacy",
                        "--out", str(tmp_path)], check=False, cwd=ROOT,
                       capture_output=True, text=True)
    assert r.returncode == 2 and "invalid choice" in r.stderr, r.stderr[-400:]


# ---------------------------------------------------------------- Genesis (CPU)
def test_physical_fleet_episode_loads_both_trucks_and_keeps_the_ledger(tmp_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.terrain.protocol import ledger_errors
    sim = FleetSimulator(FleetConfig(motion="dynamic", out_dir=str(tmp_path), **CAD))
    v0 = sim.total_volume()
    xs, errors = [], 0
    while sim.t < 180 and not sim.finished():
        sim.step()
        lo, ex = sim.loader, sim.exc
        xs.append((ex.x, ex.y, ex.yaw, ex.gt.base_z, ex.gt.pitch, ex.gt.roll, *ex.q.values(),
                   *lo.base_T()[:3, 3], lo.v, *lo.q.values(),
                   *(c for tr in sim.trucks for c in tr.T[:3, 3])))
        tot = sim.total_volume()
        errors += bool(ledger_errors(sim.terrain, v0,
                                     extra_volume=tot - sim.terrain.total_volume()))
        ta, tb = sim.trucks
        # dispatch: nobody dumps while its truck is still on the way
        if ta.phase == "approach":
            assert sim.exc_policy.phase not in ("swing_dump", "dump")
        if tb.phase == "approach":
            assert sim.loader_policy.phase != "dump"
    xs = np.array(xs)
    assert np.isfinite(xs).all()
    assert sim.finished(), [tr.log for tr in sim.trucks]  # both trucks loaded and gone
    assert not sim.exc_policy.timeouts and not sim.loader_policy.timeouts
    assert errors == 0
    assert sim.total_volume() == pytest.approx(v0, rel=1e-9)
    ta, tb = sim.trucks
    # m3 (demo expectation). Truck A: since the truck clearance (2026-12-16, docs/contacts.md)
    # the bucket is lifted above the rim at the pile before it swings, and what it sheds while
    # lifting falls back on the pile instead of into the bed (one run: 0.32 m3, before 0.44)
    assert ta.load.volume > 0.25 and tb.load.volume > 4.0
    mc = sim.machine_contacts()
    assert mc["contact_ticks"] == 0, mc  # no work link inside a truck part (clash monitor)
    assert mc["physics"]["ticks"] == 0, mc["physics"]  # no physics contact on the work links
    ph = sim.dynamic_summary()
    # the standing excavator slides / yaws a little under the swing reaction (one run of
    # 2026-12-16: 0.18 m, 2.5 deg); its planner follows its own base pose, the bound only
    # catches a machine that wanders off
    assert ph["excavator"]["base_drift_max_m"] < 0.4, ph["excavator"]["base_drift_max_m"]
    assert ph["excavator"]["base_yaw_drift_max_deg"] < 6.0
    for m in ("excavator", "loader"):
        lim = ph[m]["joint_torque_limit_Nm"]
        for r, v in ph[m]["joint_torque_max_Nm"].items():
            assert 0 < v <= lim[r] * 1.0001, (m, r, v)
        assert ph[m]["reaction_max_N"] > 0  # the tool reactions were fed back
    assert abs(xs[:, 4]).max() < 0.35 and abs(xs[:, 5]).max() < 0.35  # excavator upright
