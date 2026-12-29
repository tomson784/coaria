import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import demo_checks as dc


def test_clean_report_has_no_findings():
    r = {"volume_rel_error": 1e-16, "ledger_errors": [], "outside_m3": 0.0,
         "rock_stats": {"lost_fell": 0, "lost_age": 0}}
    assert dc.check_report(r) == []
    assert dc.summary([]) == ""


def test_ng_and_warnings():
    r = {"volume_rel_error": 1e-3, "rock_stats": {"lost_fell": 2, "lost_age": 1},
         "truck_load_m3": 6.0, "rim_overflow_m3": 3.0, "side_spill_m3": 0.5,
         "min_bucket_clearance_over_bed_m": -0.1,
         "particle_mode": {"ledger_errors": 1, "nonfinite_max": 3,
                           "events": [["release", 1.0, 2.0, {"outside_m3": 0.2}]]}}
    f = dc.check_report(r)
    levels = [lv for lv, _ in f]
    assert levels.count("NG") == 5 and levels.count("注意") == 4
    assert dc.summary(f).startswith("❗ NG 5")


def test_particles_that_left_the_terrain_are_reported_once():
    """`patch.to_outside_m3` counts them all, also those that no release (`events`) had."""
    events = [["release", 1.0, 2.0, {"outside_m3": 0.2}]]
    one = [("注意", "粒子が領域の外へ 0.300 m³")]
    for ev in ([], events):
        assert dc.check_report({"particle_mode": {"patch": {"to_outside_m3": 0.3},
                                                  "events": ev}}) == one
    assert dc.check_report({"particle_mode": {"patch": {"to_outside_m3": 0.0}, "events": []}}) == []


def test_fleet_fields_and_limits():
    r = {"truck_a": {"load_m3": 0.5, "rim_overflow_m3": 0.0},
         "truck_b": {"load_m3": 8.0, "rim_overflow_m3": 2.0},
         "grain_pool": {"stats": {"lost_fell": 0, "lost_age": 0}},
         "ledger": {"errors": 0}, "truck_side_spill_m3": 0.01}
    f = dc.check_report(r)
    assert f == [("注意", "truck_b: 壁を越えてこぼれた量 2.00 m³（積んだ量の 20%）")]
    assert dc.check_report(r, {"rim_overflow_share": 0.5}) == []


def test_phase_timeouts_are_flagged():
    """A demo-policy phase that ended by its timeout is worth a look."""
    assert dc.check_report({"phase_timeouts": []}) == []
    f = dc.check_report({"phase_timeouts": [[31.2, "to_truck"]]})
    assert f == [("注意", "フェーズのタイムアウト 1 件（to_truck）")]
    fleet = {"phase_timeouts": {"excavator": [["swing_dump", 70.1]], "loader": []}}
    assert dc.check_report(fleet) == [("注意", "excavator: フェーズのタイムアウト 1 件（swing_dump）")]


def test_grain_stats_and_old_rock_stats_alike():
    """run_dig / run_truck_loading write grain_stats (rock_stats before)."""
    st = {"lost_fell": 2, "lost_age": 1}
    assert dc.check_report({"grain_stats": st}) == dc.check_report({"rock_stats": st})
    assert len(dc.check_report({"grain_stats": st})) == 2


def test_the_site_truck_reports_what_went_over_its_boards():
    r = {"max_vessel_m3": 3.0, "rim_overflow_m3": 1.0}
    (level, text), = dc.check_report(r)
    assert level == "注意" and "1.00 m³" in text and "25%" in text
    assert dc.check_report({**r, "rim_overflow_m3": 0.1}) == []
