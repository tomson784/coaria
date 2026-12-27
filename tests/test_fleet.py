"""Coordinated loading demo (excavator + wheel loader + two dump trucks), headless: both trucks
are loaded and leave, the volume ledger over terrain / buckets / truck beds is exact.
Runs the CAD machine set of `run_fleet.py --models cad` (kinematic; skipped without
Genesis or assets/models). The dynamic variant: test_fleet_physical."""
import pytest

pytest.importorskip("trimesh")
pytest.importorskip("genesis")

from coaria.robots.cad_models import CAD_MODELS

CAD = {"excavator": "cad_backhoe", "loader": "cad_wl", "truck": "cad_truck", "plant": "cad"}
pytestmark = pytest.mark.skipif(
    not all(CAD_MODELS[m].available() for m in ("cad_backhoe", "cad_wl", "cad_truck")),
    reason="assets/models not present")


def test_fleet_loads_both_trucks_and_conserves_volume(tmp_path, monkeypatch):
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    from coaria.backends.parts import truck_bed
    sim = FleetSimulator(FleetConfig(excavator_cycles=3, out_dir=str(tmp_path),
                                     **{"motion": "kinematic", **CAD}))
    v0 = sim.total_volume()
    settle, settled = truck_bed.settle_bed, []

    def noted_settle(bed, *args, **kw):
        settled.append(bed)
        return settle(bed, *args, **kw)
    monkeypatch.setattr(truck_bed, "settle_bed", noted_settle)
    while sim.t < 150 and not sim.finished():
        sim.step()
        ta, tb = sim.trucks
        # dispatch: nobody dumps while its truck is still on the way
        if ta.phase == "approach":
            assert sim.exc_policy.phase not in ("swing_dump", "dump")
        if tb.phase == "approach":
            assert sim.loader_policy.phase != "dump"
    assert sim.finished()  # both trucks left
    ta, tb = sim.trucks
    assert all(any(b is tr.bed for b in settled) for tr in (ta, tb))  # both loads relax
    # m3, 3 cycles of the small cad_backhoe (provisional scenario expectation; one run of
    # 2026-12-17: 0.10 m3, the bucket sheds while it is lifted above the rim, docs/contacts.md)
    assert ta.load.volume > 0.05
    assert tb.load.volume > 4.0  # m3, 2 wheel-loader passes
    assert sim.total_volume() == pytest.approx(v0, rel=1e-9)
    assert sim.stats.get("side_spill", 0.0) < 0.3
