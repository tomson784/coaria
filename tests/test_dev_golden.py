"""scripts/dev_golden.py: a NumPy-only site scenario captures bit for bit twice, and the diff
reports a changed field."""
import copy
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import dev_golden as dg

NAME = "site_cad_backhoe_kinematic"  # kinematic, no grain pool / cameras: no Genesis scene


@pytest.fixture
def two_runs(tmp_path, monkeypatch):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")  # the CAD machines load meshes
    monkeypatch.setattr(dg, "GOLDEN", tmp_path)  # work files under tmp, not outputs/
    return dg.run_scenario(NAME, ticks=12), dg.run_scenario(NAME, ticks=12)


def test_numpy_scenario_needs_no_genesis():
    assert dg.SCENARIOS[NAME][3] is False


def test_two_captures_are_identical(two_runs):
    a, b = two_runs
    assert a["status"] == "captured", a.get("reason")
    assert a["needs_scene"] is False and len(a["ticks"]) == 12
    assert dg.diff_scenario(a, b) is None


def test_diff_reports_the_changed_field(two_runs):
    a, _ = two_runs
    b = copy.deepcopy(a)
    b["ticks"][7]["state"]["joints"]["boom"] += 1e-12
    r = dg.diff_scenario(a, b)
    assert r is not None and r["where"] == "ticks" and r["tick"] == 7
    assert [f[0] for f in r["fields"]] == ["state.joints.boom"]
    assert r["n_ticks_differ"] == 1
    assert dg.diff_scenario(a, b, atol=1e-9) is None  # within the tolerance


def test_diff_labels_on_disk(two_runs, tmp_path):
    a, b = two_runs
    for label, d in (("x", a), ("y", b)):
        dg.write_json(tmp_path / label / f"{NAME}.json", d)
    assert dg.diff_labels("x", "y", root=tmp_path, quiet=True) == {NAME: None}
    b = copy.deepcopy(b)
    b["ticks"][3]["terrain"]["height_sha256"] = "0" * 64
    dg.write_json(tmp_path / "y" / f"{NAME}.json", b)
    r = dg.diff_labels("x", "y", root=tmp_path, quiet=True)[NAME]
    assert r["tick"] == 3 and r["fields"][0][0] == "terrain.height_sha256"


def test_config_change_still_compares_the_steps(two_runs):
    a, _ = two_runs
    b = copy.deepcopy(a)
    b["config"]["_added_field"] = 1
    b["ticks"][5]["state"]["joints"]["boom"] += 1e-12
    r = dg.diff_scenario(a, b)
    assert r["where"] == "config" and set(r["parts"]) == {"config", "ticks"}
    assert r["parts"]["ticks"]["tick"] == 5
    assert dg.diff_scenario(a, b, ignore=("config.*",))["where"] == "ticks"


def test_exact_compare_sees_type_and_zero_sign():
    assert not dg._same(1, 1.0, 0.0) and not dg._same(-0.0, 0.0, 0.0)
    assert dg._same(float("nan"), float("nan"), 0.0)
    assert dg._same(float("inf"), float("inf"), 1e-9) and dg._same(1, 1.0, 1e-9)


def test_labels_missing_partial_and_skipped(tmp_path):
    rec = {"scenario": "s", "status": "captured", "config": {}, "init": {}, "ticks": [{"x": 1}]}
    skip = {"scenario": "k", "status": "skipped", "reason": "no genesis"}
    with pytest.raises(FileNotFoundError):
        dg.diff_labels("nope1", "nope2", root=tmp_path, quiet=True)
    dg.write_json(tmp_path / "a" / "s.json", rec)
    dg.write_json(tmp_path / "a" / "t.json", rec)
    dg.write_json(tmp_path / "a" / "k.json", skip)
    dg.write_json(tmp_path / "b" / "s.json", rec)
    dg.write_json(tmp_path / "b" / "k.json", skip)
    res = dg.diff_labels("a", "b", root=tmp_path, quiet=True)
    assert res["t"]["where"] == "missing" and res["s"] is None and res["k"] is None
    assert dg.exit_code("a", "b", res, root=tmp_path) == 1
    assert dg.exit_code("a", "b", res, allow_missing=True, root=tmp_path) == 3
    assert dg.exit_code("a", "b", res, allow_missing=True, allow_skipped=True,
                        root=tmp_path) == 0
    only = dg.diff_labels("a", "b", root=tmp_path, quiet=True, only=["s"])
    assert only == {"s": None} and dg.exit_code("a", "b", only, root=tmp_path) == 0


def test_summary_reports_phases_and_loads(tmp_path, capsys):
    def tick(phase, bed, active, spawned):
        return {"phase": phase, "terrain": {"payload_volume": 0.5},
                "truck_load": {"volume": bed},
                "grains": {"active": active, "stats": {"spawned": spawned}}}
    dg.write_json(tmp_path / "a" / "s.json", {
        "scenario": "s", "status": "captured",
        "ticks": [tick("dig", 0.0, 3, 5), tick("dump", 4.0, 0, 9), tick("dump", 3.5, 0, 9)]})
    r = dg.summary("a", root=tmp_path)["s"]
    assert r["phases"] == ["dig", "dump"] and r["steps"] == 3
    assert r["max"] == {"payload": 0.5, "bed": 4.0, "grains": 3, "spawned": 9}
    assert r["end"]["bed"] == 3.5
    assert "bed 4/3.5" in capsys.readouterr().out


def test_summary_lists_only_drawn_meshes(tmp_path):
    draw = {"meshes": {"payload": [["m", "T"]], "payload_rocks": [None], "truck_load": [None],
                       "tile_0": [["m", None]]}, "frames": {"side": "f"}}
    later = {"meshes": {"truck_load": [None, ["m", "T"]]}, "frames": {"side": "g"}}
    ticks = [{"phase": "dig", "terrain": {"payload_volume": 0.0}, "draw": d}
             for d in (draw, later)]
    dg.write_json(tmp_path / "a" / "s.json", {"status": "captured", "ticks": ticks,
                                              "gl": {"renderer": "llvmpipe"}})
    assert dg.summary("a", root=tmp_path)["s"]["drawn"] == ["payload", "truck_load"]


def test_summary_of_an_unknown_scenario(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(dg, "GOLDEN", tmp_path)
    dg.write_json(tmp_path / "a" / "s.json", {"status": "captured", "ticks": []})
    assert dg.main(["summary", "a", "--only", "s,nope"]) == 2
    assert "nope" in capsys.readouterr().err


def test_site_joint_scenario_covers_expiry(tmp_path, monkeypatch):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    monkeypatch.setattr(dg, "GOLDEN", tmp_path)
    name = "site_cad_backhoe_kinematic_joint"
    a, b = dg.run_scenario(name, ticks=112), dg.run_scenario(name, ticks=112)
    assert a["status"] == "captured", a.get("reason")
    assert a["needs_scene"] is False and dg.diff_scenario(a, b) is None
    holds = [t["cmd"]["hold"] for t in a["ticks"]]
    assert holds[0] and not holds[5] and not holds[89] and holds[100] and not holds[111]
    states = [t["obs"]["machine"]["command_state"] for t in a["ticks"]]
    assert len({states[0], states[5], states[100]}) == 3  # none yet, active, expired


def test_capture_refuses_an_existing_label(tmp_path):
    dg.write_json(tmp_path / "old" / "x.json", {"status": "captured"})
    with pytest.raises(SystemExit):
        dg.capture("old", ["site_cad_backhoe_kinematic"], 1, root=tmp_path)
