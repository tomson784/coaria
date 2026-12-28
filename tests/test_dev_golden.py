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


@pytest.fixture
def fake_replace(monkeypatch):
    """`marker_inplace.replace` without a scene (DrawLog wraps it; restored after the test)."""
    pytest.importorskip("numpy")
    from coaria.backends import marker_inplace
    monkeypatch.setattr(marker_inplace, "replace", lambda scene, dbg, poses, key, mesh, T=None:
                        "removed" if mesh is None else "drawn")
    return marker_inplace


def test_draw_log_without_trace_keeps_the_record_format(fake_replace):
    import numpy as np
    log = dg.DrawLog()
    assert fake_replace.replace(None, {}, {}, "payload", None) == "removed"
    img = np.zeros((2, 2, 3), np.uint8)
    assert log.take({"side": img}) == {"meshes": {"payload": [None]},
                                       "frames": {"side": dg.sha_array(img)}}
    assert log.take({}) == {"meshes": {}, "frames": {}}


def test_draw_log_trace_records_order_moves_and_stamps(fake_replace, monkeypatch):
    gs = pytest.importorskip("genesis")
    trimesh = pytest.importorskip("trimesh")
    import numpy as np
    moved = []
    monkeypatch.setattr(gs.Scene, "update_debug_objects",
                        lambda scene, objs, poses: moved.append(objs))
    log = dg.DrawLog(trace=True)
    box, T = trimesh.creation.box(), np.eye(4)
    fake_replace.replace(None, {}, {}, "b", box, T)
    gs.Scene.update_debug_objects(None, ["m"], [T])
    fake_replace.replace(None, {}, {}, "a", None)
    r = log.take({}, {"side": np.int64(5)})
    assert r["order"] == ["b drawn", f"move {dg.sha_array(T[None])}", "a removed"]
    assert r["meshes"] == {"b": [[dg.mesh_sha(box), dg.sha_array(T)]], "a": [None]}
    assert r["stamps"] == {"side": 5} and moved == [["m"]]
    assert log.take({})["order"] == []


def test_drawing_scenarios_cover_machines_motions_and_render_modes():
    draws = {n: kw for n, (_, kw, _, _) in dg.SCENARIOS.items() if n.startswith("draw_")}
    assert all(kw["cameras"] for kw in draws.values())
    seen = {(kw.get("machine", fn), kw["motion"]) for n, kw in draws.items()
            for fn in [dg.SCENARIOS[n][0].__name__]}
    assert {("cad_dozer", "kinematic"), ("cad_backhoe20", "kinematic"),
            ("cad_backhoe", "dynamic"), ("cad_truck", "dynamic"), ("run_wl", "kinematic"),
            ("run_wl", "dynamic"), ("run_fleet", "dynamic")} <= seen
    modes = {(dg.SCENARIOS[n][0].__name__, kw.get("render", "sync")) for n, kw in draws.items()}
    assert {("run_site", "deferred"), ("run_site", "split"), ("run_wl", "deferred"),
            ("run_wl", "async"), ("run_fleet", "deferred"),
            ("run_scene", "deferred")} <= modes


def test_reset_scenario_runs_two_episodes(tmp_path, monkeypatch, capsys):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    monkeypatch.setattr(dg, "GOLDEN", tmp_path)
    name = "site_cad_dozer_kinematic_reset"
    a, b = dg.run_scenario(name, ticks=8), dg.run_scenario(name, ticks=8)
    assert a["status"] == "captured", a.get("reason")
    assert dg.diff_scenario(a, b) is None
    assert [(t["episode"], t["k"]) for t in a["ticks"]] == [(e, k) for e in (0, 1)
                                                            for k in range(8)]
    (r,) = a["resets"]
    last = {k: v for k, v in a["ticks"][7].items() if k in r["before"]}
    assert dg.diff_record(last, r["before"]) == []
    assert r["before"]["state"]["t"] > 0.0 and r["after"]["state"]["t"] == 0.0
    assert r["after"]["q"] == a["init"]["q"] and r["after"]["terrain"] == a["init"]["terrain"]
    b = copy.deepcopy(a)
    b["resets"][0]["after"]["state"]["x"] += 1e-12  # the reset record is compared
    assert dg.diff_scenario(a, b)["where"] == "final"
    dg.write_json(tmp_path / "x" / f"{name}.json", a)
    assert len(dg.summary("x", root=tmp_path)[name]["resets"]) == 1
    assert "reset 1 at: payload" in capsys.readouterr().out


def test_single_episode_scenarios_keep_their_record_format(two_runs):
    a, _ = two_runs
    assert "resets" not in a and set(a["final"]) == {"pool", "dynamic"}
    assert set(a["ticks"][0]) == {"k", "phase", "state", "gt", "q", "base_T", "terrain",
                                  "vessel", "total_volume", "cmd"}


def test_custom_machine_kinematic_joint_scenario(tmp_path, monkeypatch):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.machines.package import ENV_VAR
    monkeypatch.setattr(dg, "GOLDEN", tmp_path)
    monkeypatch.delenv(ENV_VAR, raising=False)
    a = dg.run_scenario("site_pkg_sample_mucking_loader_kinematic_joint", ticks=112)
    assert a["status"] == "captured", a.get("reason")
    assert dg.os.environ.get(ENV_VAR) is None  # the temporary package is off the path again
    q = [t["q"] for t in a["ticks"]]
    for j in ("articulation_joint", "side_dump_joint"):  # position joints: move, then hold
        assert q[30][j] > q[4][j]
        assert q[99][j] == q[105][j]
    assert [a["ticks"][k]["cmd"]["hold"] for k in (30, 105)] == [False, True]


def test_joint_taps_scenario_records_the_links(tmp_path, monkeypatch):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    monkeypatch.setattr(dg, "GOLDEN", tmp_path)
    a = dg.run_scenario("site_cad_backhoe_kinematic_joint_taps", ticks=8)
    assert a["status"] == "captured", a.get("reason")
    assert a["init"]["taps"]["links"] and "taps" not in dg.run_scenario(
        "site_cad_backhoe_kinematic_joint", ticks=1)["ticks"][0]
    assert a["ticks"][7]["taps"] != a["ticks"][6]["taps"]


def test_an_unknown_record_is_refused():
    r = dg.RECORDS
    dg._check_record(r, r)
    with pytest.raises(ValueError, match="nope"):
        dg._check_record(("nope",), r)


def test_mode_switch_inputs_cover_every_mode_with_a_pause():
    got = [dg._mode_switch_inputs(k, 35) for k in range(140)]
    first = {}
    for k, (seg, mode, _) in enumerate(got):
        first.setdefault((seg, mode), k)
    assert first == {(0, "machine"): 0, (1, "joint"): 35, (2, "action"): 70, (3, "machine"): 105}
    assert [k for k, (_, _, u) in enumerate(got) if u is None] == [35, 36, 37, 70, 71, 72,
                                                                   105, 106, 107]


def test_telemetry_wall_columns_are_left_out():
    pytest.importorskip("numpy")
    from coaria.backends.fleet_telemetry import COLUMNS
    left = {c for c in COLUMNS if dg._wall_column(c)}
    assert left == {"wall_step_s", "dt_physics_s", "dt_trucks_s", "dt_exc_terrain_s",
                    "dt_vis_s", "dt_render_s", "telemetry_tick_s", "telemetry_s", "encode_s",
                    "rtf_step", "rtf_1s", "rtf_cum", "rtf_physics_only"}
    assert dg.ser({"ms_per_tick": 1.0, "ticks": 2}) == {"ticks": 2}


def test_new_scenarios_cover_the_states_added_for():
    S = {n: kw for n, (_, kw, _, _) in dg.SCENARIOS.items()}
    resets = {n for n, kw in S.items() if kw.get("episodes", 1) > 1}
    # the joint command backend, each with a second episode
    joint = {n for n in S if "_joint_" in n and not n.endswith("_taps")}
    assert len(joint) == 6
    assert resets - joint == {n for n in S if n.endswith("_reset") or "_backhoe_depth_" in n}
    assert joint <= resets and len(resets) == 26
    assert [n for n, kw in S.items() if kw.get("prepare")] == ["wl_dynamic_machine_prepared"]
    assert {n for n in S if "taps" in S[n].get("record", ())} == {
        n for n in S if n.endswith("_taps")} | {n for n in joint if n.startswith("draw_")}
    assert S["fleet_dynamic_no_pool"]["grains"] == 0
