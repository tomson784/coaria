"""scripts/rtf_sweep.py (RTF re-measurement sweep; plan: maintainer's local record, not in git): run list, A = previous sweep, collector."""
import csv
import importlib.util
import json
import shlex
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
PREV = ROOT / "docs" / "bench" / "rtf_matrix_2026-12-09.csv"
PREV_CONTROLS = ROOT / "docs" / "bench" / "rtf_matrix_controls_rocks0_2026-12-09.csv"


def _load():
    spec = importlib.util.spec_from_file_location("rtf_sweep", ROOT / "scripts" / "rtf_sweep.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["rtf_sweep"] = mod
    spec.loader.exec_module(mod)
    return mod


sw = _load()
RUNS = sw.build_runs()


def test_counts_per_priority_and_group():
    req = [r for r in RUNS if r.priority == "required"]
    rec = [r for r in RUNS if r.priority == "recommended"]
    opt = [r for r in RUNS if r.priority == "optional"]
    assert len(req) == 135 and len(rec) == 86 and len(opt) == 58 and len(RUNS) == 279
    by = {}
    for r in RUNS:
        by[r.group] = by.get(r.group, 0) + 1
    assert by == {"A-dig": 50, "A-site": 25, "A-fleet": 4, "A-rep": 12, "A-rocks0": 5,
                  "B1": 7, "B2": 6, "B3": 4, "B4": 2, "B5": 2, "B6": 3, "C0": 8, "C7a": 7,
                  "C1": 6, "C2": 15, "C3": 13, "C4": 2, "C5a": 8, "C5b": 14, "C6": 11,
                  "C7b": 2, "C9": 7, "R2": 6, "R2-mpm": 2,
                  "C1x": 1, "C2x": 2, "C3x": 5, "C4x": 6, "C5x": 15, "C6x": 3, "C7x": 15,
                  "C8": 8, "C10": 3}


def test_ids_unique_and_order():
    ids = [r.id for r in RUNS]
    assert len(set(ids)) == len(ids)
    groups = [r.group for r in RUNS]
    assert groups[0] == "A-dig"
    first_mpm = min(i for i, r in enumerate(RUNS) if r.mpm)
    assert all(r.mpm for r in RUNS[first_mpm:])  # MPM groups last (plan §4.6)
    last_req = max(i for i, r in enumerate(RUNS) if r.priority == "required")
    assert all(r.priority == "required" for r in RUNS[:last_req + 1])


def test_public_models_only():
    for r in RUNS:
        line = " ".join(r.argv)
        assert "local_" not in line and "configs/local" not in line
        assert "COARIA_ALLOW_PRIVATE_MODELS" not in r.env
        assert "--viewer" not in r.argv
        # --realtime only in the async-drop run that measures it (C7x)
        assert ("--realtime" in r.argv) == (r.id == "C7x-dig-c1-640-fast-async-drop-realtime")


ALLOWED_MACHINES = {"cad_wl", "cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck"}


def test_optional_groups():
    opt = [r for r in RUNS if r.priority == "optional"]
    assert {r.group for r in opt} == sw.OPTIONAL_GROUPS
    ids = [r.id for r in opt]
    assert len(set(ids)) == len(ids) == 58
    # no exact duplicate of a required / recommended condition
    key = lambda r: (r.script, sorted(sw.argv_options(r.argv, r.script).items()),
                     sorted(r.env.items()))
    others = [key(r) for r in RUNS if r.priority != "optional"]
    assert not any(key(r) in others for r in opt)
    assert len({str(key(r)) for r in opt}) == 58
    for r in opt:
        o = sw.argv_options(r.argv, r.script)
        # past-version reproductions are not generated (OPTIONAL_DROPPED)
        assert "--no-truck-walls" not in o and o.get("--plant", "cad") == "cad", r.id
        # current CAD machines only
        # the machine: --machine in every run script (run_dig's --model is the old spelling)
        assert "--model" not in o, r.id
        assert o.get("--machine", "cad_wl") in ALLOWED_MACHINES, r.id
        assert o.get("--models", "cad") == "cad" and o.get("--truck", "cad_truck") == "cad_truck"
        if r.kind == "fleet":
            assert o["--models"] == "cad"
        assert not r.env
        assert sw.estimate_s(r) > 0 and r.est_s == sw.estimate_s(r)
    assert {r.group for r in opt if r.mpm} == {"C5x", "C6x"}
    assert set(sw.OPTIONAL_DROPPED) == {"C10 tl --no-truck-walls", "C8 dig --plant field"}


def test_priority_selection():
    # default: the 221 runs of the 2026-12-17 sweep, unchanged
    assert [r.id for r in sw.select(RUNS)] == [r.id for r in RUNS if r.priority != "optional"]
    assert len(sw.select(RUNS)) == 221
    assert len(sw.select(RUNS, "optional")) == 58 and len(sw.select(RUNS, "all")) == 279
    assert len(sw.select(RUNS, "required")) == 135 and len(sw.select(RUNS, "recommended")) == 86
    # an optional group named in --group is selected without --priority
    assert len(sw.select(RUNS, groups="C8")) == 8
    assert len(sw.select(RUNS, ids="C5*")) == 24  # C5a, C5b, R2-mpm; C5x needs optional / all
    assert len(sw.select(RUNS, "all", ids="C5*")) == 39


def _opts(cmd: str) -> dict:
    toks = shlex.split(cmd.replace("--cameras  ", "--cameras '' "))
    # recorded commands use the old spellings (--rocks): compare in the current ones
    o = sw.argv_options(toks[1:], toks[0])  # and run_dig --model -> --machine
    o.pop("--out", None)
    return toks[0], o


def _pinned(script: str, o: dict, ncam: int) -> dict:
    """The previous command + the plan §4.2 pins."""
    o = dict(o)
    o.setdefault("--render", "sync")  # previous default (now deferred)
    if script.endswith("run_site.py"):
        o["--grains"] = "0"  # previous site: no pool
    if script.endswith("run_fleet.py"):
        o["--cell"] = "0.1"  # previous fleet default
    # the script defaults of then, now given
    o.setdefault("--motion", "kinematic" if "run_site" in script or "run_fleet" in script
                 else "dynamic")
    return o


def test_a_matches_previous_conditions():
    with open(PREV) as fh:
        prev = list(csv.DictReader(fh))
    main = {r["cell_id"]: r for r in prev if r["run_kind"] == "main"}
    assert len(main) == 79
    a = {r.prev_cell_id: r for r in RUNS if r.group in ("A-dig", "A-site", "A-fleet")}
    assert set(a) == set(main)
    for cid, row in main.items():
        script, o = _opts(row["cmd"])
        r = a[cid]
        assert r.script == script
        assert sw.argv_options(r.argv, r.script) == _pinned(script, o, int(row["ncam"])), cid
    # repeats: the same 6 conditions x 2
    reps = sorted((r["cell_id"], r["run_kind"]) for r in prev if r["run_kind"] != "main")
    mine = sorted((r.prev_cell_id, r.run_kind) for r in RUNS if r.group == "A-rep")
    assert reps == mine and len(mine) == 12
    for r in RUNS:
        if r.group == "A-rep":
            assert r.argv == a[r.prev_cell_id[:-3]].argv
    # --grains 0 (formerly --rocks 0) controls
    with open(PREV_CONTROLS) as fh:
        ctl = {r["cell_id"]: r for r in csv.DictReader(fh)}  # cell_id ends in _rocks0
    mine = {r.prev_cell_id: r for r in RUNS if r.group == "A-rocks0"}
    assert set(ctl) == set(mine) and len(mine) == 5
    for cid, row in ctl.items():
        script, o = _opts(row["cmd"])
        assert sw.argv_options(mine[cid].argv, mine[cid].script) == _pinned(
            script, o, int(row["ncam"])), cid
    # numba stays on in A
    assert not any(r.env for r in RUNS if r.group.startswith("A-"))


def test_numba_off_runs_set_all_five_env_vars():
    off = [r for r in RUNS if r.env]
    assert {r.group for r in off} == {"B1", "B6", "C9"}
    assert len([r for r in off if r.group == "B6"]) == 2
    assert len(off) == 7 + 2 + 7
    for r in off:
        assert r.env == {k: "numpy" for k in sw.NUMBA_ENV_VARS}
        assert sw.axes(r)["numba"] == "numpy"
    assert set(sw.NUMBA_ENV_VARS) == {"COARIA_TERRAIN_KERNEL", "COARIA_WHEEL_SUPPORT_KERNEL",
                                      "COARIA_KINEMATICS_KERNEL", "COARIA_CAMERA_KERNEL",
                                      "COARIA_PAYLOAD_HEAP_KERNEL"}
    # B1 = A-rep's 6 conditions + the photo one, same commands as A
    a = {r.id: r for r in RUNS if r.group.startswith("A-")}
    for r in RUNS:
        if r.group == "B1":
            assert r.argv == a["A" + r.id[2:].removesuffix("-numpy")].argv
    env = sw.run_env({})
    assert not any(k in env for k in sw.NUMBA_ENV_VARS)


def test_plan_pins():
    for r in RUNS:
        o = sw.argv_options(r.argv, r.script)
        if r.cam is not None:
            want = "deferred" if r.group in ("C7a", "C7b") else None
            if want:
                assert o["--render"] == want
            elif r.priority == "optional":
                assert o["--render"] == r.cam.render, r.id
            elif not r.group.startswith("A-") and r.group != "B1":
                assert o["--render"] == "sync", r.id  # B / C: sync explicitly (§4.1)
        if r.mpm or sw.axes(r)["granular"] != "t0":
            assert o.get("--device") == "gpu"
            assert o.get("--grains") in (None, "0")
        if r.kind == "fleet":
            assert "--camera-hz" not in o
    assert sw.axes(next(r for r in RUNS if r.id == "C2-dig-soil_dry-c0"))["material"] == "soil_dry"


def test_seconds_scale_off_by_default(tmp_path, capsys):
    r = next(x for x in RUNS if x.id == "B4-tl-c0")
    assert sw.scaled_argv(r.argv, 1.0) == r.argv
    assert sw.argv_options(sw.scaled_argv(r.argv, 0.5))["--seconds"] == "15"
    assert sw.main(["run", "--dry-run", "--ids", "B4-tl-c0", "--out-root", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "B4-tl-c0 scripts/run_truck_loading.py --seconds 30" in out
    assert "seconds-scale" not in out


def _fake_run(tmp: Path, r, n=40, pool=60, legacy=False):
    """A finished dig run; `legacy`: report / log keys written before contract 0.4.0"""
    d = tmp / r.id
    out = d / "cad_wl_soil"
    out.mkdir(parents=True)
    rows = []
    for k in range(n):
        rows.append({"t": k * 0.05, "wall_step_s": 0.02 if k % 10 else 0.06,
                     "physics_s": 0.004, "support_s": 0.001,
                     ("rocks_s" if legacy else "grains_s"): 0.002,
                     "terrain_s": 0.003, "vis_s": 0.0, "render_s": 0.0, "granular_s": 0.0,
                     "active_rocks": pool if k >= 30 else k})
    with open(out / "log.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    rep = {"sim_s": n * 0.05, "wall_s": 1.0, "build_s": 9.5,
           ("rock_pool" if legacy else "grain_pool_size"): pool, "cell": 0.1,
           ("dynamics" if legacy else "motion"): ("physical" if legacy else "dynamic"),
           "material": "soil", "field": "pit",
           ("rock_stats" if legacy else "grain_stats"): {"spawned": 12, "settled": 10},
           "provenance": {"git_commit": "abc1234", "git_dirty": False}}
    (out / "report.json").write_text(json.dumps(rep))
    mon = {"id": r.id, "status": "ok", "rc": 0, "lock_wait_s": 1.5, "run_wall_s": 20.0,
           "run_local": "2026-12-17T10:00:00+09:00", "peak_rss_mb": 1400,
           "gpu_mem_base_mb": 700, "gpu_mem_peak_mb": 900, "cpu_overlap": "clean",
           "seconds_scale": 1.0, "git_sha": "abc1234", "env": r.env, "log_tail": ""}
    (d / "monitor.json").write_text(json.dumps(mon))
    return d


def test_collector_on_fake_run(tmp_path):
    r = next(x for x in RUNS if x.id == "A-dig-c0")
    d = _fake_run(tmp_path, r)
    row = sw.collect_row(r, d)
    assert row["status"] == "ok" and row["rtf"] == 2.0 and row["sim_s"] == 2.0
    assert row["overrun_pct"] == 10.0  # 4 of 40 steps at 60 ms > 50 ms
    assert row["step_max_ms"] == 60.0 and row["step_p50_ms"] == 20.0
    assert row["phys_ms"] == 7.0 and row["grains_ms"] == 2.0 and row["terrain_ms"] == 3.0
    assert row["grains"] == 60 and row["active_max"] == 60
    assert row["active_mean"] == round((sum(range(30)) + 10 * 60) / 40, 2)
    assert row["cap_hit_pct"] == 25.0
    assert json.loads(row["grain_stats"]) == {"spawned": 12, "settled": 10}
    assert row["material"] == "soil" and row["cell"] == 0.1 and row["motion"] == "dynamic"
    assert row["numba"] == "numba" and row["env"] == "" and row["granular"] == "t0"
    assert row["commit"] == "abc1234" and row["gpu_mem_delta_mb"] == 200
    assert row["prev_cell_id"] == "cad_wl_c0_-_-_-_cpu_20hz_15s"
    assert row["cmd"].startswith("scripts/run_dig.py") and "OUT/A-dig-c0" in row["cmd"]
    assert set(row) == set(sw.COLUMNS)
    # a run recorded before contract 0.4.0 (rock_pool / rock_stats / rocks_s, dynamics
    # "physical") gives the same row
    old = sw.collect_row(r, _fake_run(tmp_path / "legacy", r, legacy=True))
    assert old == row
    # numba-off: env and numba columns
    r2 = next(x for x in RUNS if x.id == "B1-dig-c0-numpy")
    row2 = sw.collect_row(r2, _fake_run(tmp_path, r2, pool=0))
    assert row2["numba"] == "numpy" and "COARIA_CAMERA_KERNEL=numpy" in row2["env"]
    assert row2["cap_hit_pct"] == ""  # no cap without a pool
    # failed run: a row with the status, no metrics
    r3 = next(x for x in RUNS if x.id == "C4-dig-rocks30-c0")
    d3 = tmp_path / r3.id
    d3.mkdir()
    (d3 / "monitor.json").write_text(json.dumps({"status": "fail rc=1", "log_tail": "boom"}))
    row3 = sw.collect_row(r3, d3)
    assert row3["status"] == "fail rc=1" and row3["rtf"] == "" and row3["log_tail"] == "boom"
    # resumable: only ok ids are done
    res = tmp_path / "results.csv"
    for x in (row, row3):
        sw.append_csv(res, x)
    assert sw.done_ids(res) == {"A-dig-c0"}


def _validate(snippet: str) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-c", snippet], cwd=ROOT, capture_output=True,
                          text=True, check=False, env={**sw.run_env({}), "PYTHONPATH": str(ROOT / "src")})


@pytest.mark.skipif(importlib.util.find_spec("trimesh") is None, reason="needs the test extra")
def test_every_run_passes_argparse_and_config_validation():
    """argparse + backend config (no Genesis scene) of all 279 runs, in a child process (the
    validator patches the backends), and an invalid run is reported."""
    p = _validate(
        "import sys; sys.argv=['x']; import importlib.util as u\n"
        "s=u.spec_from_file_location('rtf_sweep','scripts/rtf_sweep.py'); m=u.module_from_spec(s)\n"
        "sys.modules['rtf_sweep']=m; s.loader.exec_module(m)\n"
        "runs=m.build_runs()\n"
        "bad=[m.Run('bad-mpm-cpu','C5a','recommended','main','dig',['--granular','mpm','--device','cpu']),\n"
        "     m.Run('bad-site-pool-mpm','C5b','recommended','main','cad_backhoe',['--granular','mpm',"
        "'--device','gpu','--grains','60']),\n"
        "     m.Run('bad-arg','C0','required','main','fleet',['--camera-hz','20'])]\n"
        "errs=m.validate_inprocess(runs+bad)\n"
        "print('ERRS', sorted(e[0] for e in errs))\n")
    assert p.returncode == 0, p.stderr[-3000:]
    assert "ERRS ['bad-arg', 'bad-mpm-cpu', 'bad-site-pool-mpm']" in p.stdout, p.stdout[-3000:]


def test_site_phys_ms_includes_scene_step_and_pool(tmp_path):
    r = next(x for x in RUNS if x.id == "C0-cad_backhoe-c0")
    d = tmp_path / r.id / "cad_backhoe"
    d.mkdir(parents=True)
    rows = [{"t": k * 0.05, "wall_step_s": 0.02, "machine_s": 0.002, "terrain_s": 0.001,
             "vis_s": 0.0, "render_s": 0.0, "granular_s": 0.0, "physics_s": 0.005,
             "grains_s": 0.001, "grains_active": 3} for k in range(10)]
    with open(d / "log.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (d / "report.json").write_text(json.dumps(
        {"sim_s": 0.5, "wall_s": 0.25, "build_s": 3.0, "grain_pool_size": 60,
         "grain_pool": {"stats": {"spawned": 3}}}))
    (tmp_path / r.id / "monitor.json").write_text(json.dumps({"status": "ok"}))
    row = sw.collect_row(r, tmp_path / r.id)
    assert row["phys_ms"] == 8.0 and row["grains_ms"] == 1.0  # machine + physics + grains
    assert row["active_mean"] == 3.0 and row["cap_hit_pct"] == 0.0 and row["grains"] == 60
    assert json.loads(row["grain_stats"]) == {"spawned": 3}


FAKE_PY = r'''
import json, sys, pathlib
out = pathlib.Path(sys.argv[sys.argv.index("--out") + 1])
if "rocks30" in out.name:
    print("boom: deliberate failure"); sys.exit(3)
d = out / "x"; d.mkdir(parents=True)
(d / "log.csv").write_text("t,wall_step_s,physics_s,support_s,rocks_s,terrain_s,vis_s,render_s,active_rocks\n"
                           "0,0.01,0.001,0,0,0,0,0,1\n0.05,0.01,0.001,0,0,0,0,0,2\n")
(d / "report.json").write_text(json.dumps({"sim_s": 0.1, "wall_s": 0.02, "build_s": 1.0, "rock_pool": 60}))
'''


def test_driver_failure_continues_and_resumes(tmp_path):
    fake = tmp_path / "fake_python"
    fake.write_text(f"#!/bin/bash\nexec {sys.executable} {tmp_path}/fake.py \"$@\"\n")
    fake.chmod(0o755)
    (tmp_path / "fake.py").write_text(FAKE_PY)
    gpu = tmp_path / "gpu_run.sh"
    gpu.write_text('#!/bin/bash\nexec "$@"\n')
    gpu.chmod(0o755)
    root = tmp_path / "out"
    base = ["run", "--ids", "C4-dig-rocks30-c0,C4-dig-rocks120-c0", "--out-root", str(root),
            "--python", str(fake), "--gpu-run", str(gpu), "--no-validate", "--no-gpu-mem",
            "--no-cpu-monitor"]
    assert sw.main(base) == 0
    with open(root / "results.csv") as fh:
        st = {r["run_id"]: r["status"] for r in csv.DictReader(fh)}
    assert st == {"C4-dig-rocks30-c0": "fail rc=3", "C4-dig-rocks120-c0": "ok"}
    mon = json.loads((root / "C4-dig-rocks30-c0" / "monitor.json").read_text())
    assert "deliberate failure" in mon["log_tail"]
    for f in ("console.txt", "cmd.txt", "monitor.json"):
        assert (root / "C4-dig-rocks120-c0" / f).exists()
    # resume: only the failed id runs again
    assert sw.main(base) == 0
    with open(root / "results.csv") as fh:
        ids = [r["run_id"] for r in csv.DictReader(fh)]
    assert ids == ["C4-dig-rocks30-c0", "C4-dig-rocks120-c0", "C4-dig-rocks30-c0"]


def test_driver_runs_directly_without_gpu_wrapper(tmp_path):
    fake = tmp_path / "fake_python"
    fake.write_text(f"#!/bin/bash\nexec {sys.executable} {tmp_path}/fake.py \"$@\"\n")
    fake.chmod(0o755)
    (tmp_path / "fake.py").write_text(FAKE_PY)
    root = tmp_path / "out"
    rid = "C4-dig-rocks120-c0"
    assert sw.main(["run", "--ids", rid, "--out-root", str(root), "--python", str(fake),
                    "--gpu-run", "", "--no-validate", "--no-gpu-mem", "--no-cpu-monitor"]) == 0
    with open(root / "results.csv") as fh:
        assert [r["status"] for r in csv.DictReader(fh)] == ["ok"]
    cmd = (root / rid / "cmd.txt").read_text()
    assert cmd.startswith(str(fake)) and "bash" not in cmd.split()[0]


@pytest.mark.skipif(importlib.util.find_spec("trimesh") is None, reason="needs the test extra")
def test_validate_cli_checks_optional_ids():
    """validate / run validate the selected ids themselves: the default priority filter of the
    child must not drop an optional run (it reported 'validated 0 runs' and passed)."""
    ids = ["C8-dig-river-c0", "C10-dig-no-wheel-support-c0"]
    assert sw.validate_subprocess(sys.executable, ids) == []
    p = subprocess.run([sys.executable, "scripts/rtf_sweep.py", "_validate", "--ids", ids[0]],
                       cwd=ROOT, env=sw.run_env({}), capture_output=True, text=True, check=False)
    assert p.returncode == 1 and "not selected" in p.stdout  # default priority: not a silent pass
    errs = sw.validate_subprocess(sys.executable, [ids[0], "no-such-id"])
    assert [e[0] for e in errs] == ["no-such-id", "*"]
    assert sw.validate_subprocess(sys.executable, []) == []


def test_flags_column_and_collect_includes_optional(tmp_path, capsys):
    base = next(x for x in RUNS if x.id == "A-dig-c0")
    assert sw.axes(base)["flags"] == ""  # --no-plots is ignored
    assert sw.switch_flags(["--cameras", "", "--res", "640x360"]) == ""
    r = next(x for x in RUNS if x.id == "C7x-dig-c1-640-fast-async-drop-realtime")
    row = sw.collect_row(r, _fake_run(tmp_path, r))
    assert row["flags"] == "--realtime" and row["priority"] == "optional"
    r2 = next(x for x in RUNS if x.id == "C8-dig-no-shadow-c1-640-fast-sync")
    _fake_run(tmp_path, r2)
    assert sw.axes(r2)["flags"] == "--no-shadow"
    _fake_run(tmp_path, base)
    out = tmp_path / "c.csv"
    # default collect: every finished run, optional included
    assert sw.main(["collect", "--out-root", str(tmp_path), "--csv", str(out)]) == 0
    with open(out) as fh:
        got = {x["run_id"]: x["flags"] for x in csv.DictReader(fh)}
    assert got == {"A-dig-c0": "", r.id: "--realtime", r2.id: "--no-shadow"}
    capsys.readouterr()
    # a narrower filter says what it left out
    assert sw.main(["collect", "--priority", "required", "--out-root", str(tmp_path),
                    "--csv", str(out)]) == 0
    assert "note: 2 finished runs" in capsys.readouterr().out


def test_append_csv_upgrades_old_header(tmp_path):
    res = tmp_path / "results.csv"
    old_cols = [c for c in sw.COLUMNS if c != "flags"]
    with open(res, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=old_cols)
        w.writeheader()
        w.writerow({**{c: "" for c in old_cols}, "run_id": "A-dig-c0", "status": "ok"})
    sw.append_csv(res, {**{c: "" for c in sw.COLUMNS}, "run_id": "C8-dig-river-c0",
                        "status": "ok", "flags": ""})
    with open(res) as fh:
        rd = csv.DictReader(fh)
        assert rd.fieldnames == sw.COLUMNS and len(list(rd)) == 2
    assert sw.done_ids(res) == {"A-dig-c0", "C8-dig-river-c0"}


def test_legacy_column_names_are_read_and_mapped(tmp_path):
    """CSVs written before contract 0.4.0 (rocks, rocks_req, rocks_ms, rock_stats) are read
    through LEGACY_COLUMNS; append_csv rewrites such a file once with the new header."""
    old_of = {v: k for k, v in sw.LEGACY_COLUMNS.items()}
    legacy = [old_of.get(c, c)
              for c in sw.COLUMNS]
    assert "rocks_ms" in legacy and "grains_ms" not in legacy
    res = tmp_path / "results.csv"
    with open(res, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=legacy)
        w.writeheader()
        w.writerow({**{c: "" for c in legacy}, "run_id": "A-dig-c0", "status": "ok",
                    "rocks": "60", "rocks_ms": "2.0", "rock_stats": "{}"})
    rows = sw.read_rows(res)
    assert rows[0]["grains"] == "60" and rows[0]["grains_ms"] == "2.0"
    assert rows[0]["grain_stats"] == "{}" and "rocks" not in rows[0]
    assert sw.done_ids(res) == {"A-dig-c0"}
    sw.append_csv(res, {**{c: "" for c in sw.COLUMNS}, "run_id": "C8-dig-river-c0",
                        "status": "ok"})
    with open(res) as fh:
        rd = csv.DictReader(fh)
        got = list(rd)
        assert rd.fieldnames == sw.COLUMNS
    assert got[0]["grains"] == "60" and got[0]["grains_ms"] == "2.0"


def test_s4_legacy_motion_column_and_values(tmp_path):
    """A row with the old column `dynamics` = physical reads as motion = dynamic;
    the run argv use --motion, the old flag still parses to the same axis."""
    assert sw.legacy_row({"dynamics": "physical"}) == {"motion": "dynamic"}
    assert sw.legacy_row({"dynamics": "kinematic"}) == {"motion": "kinematic"}
    assert sw.legacy_row({"motion": "dynamic"}) == {"motion": "dynamic"}
    res = tmp_path / "old.csv"
    with open(res, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=["run_id", "dynamics", "physics"])
        w.writeheader()
        w.writerow({"run_id": "B5-fleet-phys-c0", "dynamics": "physical",
                    "physics": "genesis_fleet_physical"})
    row = sw.read_rows(res)[0]
    assert row["motion"] == "dynamic" and row["physics"] == "genesis_fleet_physical"
    assert "dynamics" not in sw.COLUMNS and "motion" in sw.COLUMNS
    for r in RUNS:
        assert "--dynamics" not in r.argv, r.id
    assert sw.argv_options(["--dynamics", "physical"]) == {"--motion": "dynamic"}
    # the physics labels keep their spelling (keys of the comparison with the 2026-12-09 CSV)
    assert sw.physics_label("fleet", "dynamic", 0, 0, "t0") == "genesis_fleet_physical"
    assert sw.physics_label("dig", "physical", 0, 0, "t0") == "genesis_rigid"
    assert sw.physics_label("site", "dynamic", 0, 0, "t0") == "genesis_rigid_site"
    # a kinematic wheel loader has a Genesis scene only for pictures, grains or particles
    assert sw.physics_label("dig", "kinematic", 0, 0, "t0") == "kinematic_numpy"
    for ncam, pool, layer in ((1, 0, "t0"), (0, 60, "t0"), (0, 0, "mpm")):
        assert sw.physics_label("tl", "kinematic", ncam, pool, layer) == "genesis_kinematic"


def test_append_csv_refuses_to_rewrite_evidence():
    """A recorded CSV under docs/bench/ with an older header is evidence: not rewritten."""
    ev = sw.REPO / "docs" / "bench" / "rtf_matrix.csv"
    before = ev.read_bytes()
    with pytest.raises(SystemExit, match="write to a new CSV"):
        sw.append_csv(ev, {c: "" for c in sw.COLUMNS})
    assert ev.read_bytes() == before


def test_argv_options_canonicalise_per_script():
    """argv_options(argv, script): a flag renamed in one script (cli_compat.SCRIPT_RENAMED_FLAGS:
    run_dig --model -> --machine) is mapped for that script's runs only; the ROS bench scripts
    keep their --model."""
    argv = ["--model", "cad_wl", "--rocks", "0"]
    assert sw.argv_options(argv, "scripts/run_dig.py") == {"--machine": "cad_wl", "--grains": "0"}
    assert sw.argv_options(argv, "scripts/bench_ros2_bridge.py") == {"--model": "cad_wl",
                                                                       "--grains": "0"}
    assert sw.argv_options(argv) == {"--model": "cad_wl", "--grains": "0"}
    # the runs are built with --machine: the same options with or without the script table
    assert all(sw.argv_options(r.argv, r.script) == sw.argv_options(r.argv) for r in RUNS)
    assert not any("--model" in r.argv for r in RUNS)
    # a recorded dig run with the old --model is the same condition as the run built now
    dig = next(r for r in RUNS if r.script.endswith("run_dig.py"))
    old = ["--model" if a == "--machine" else a for a in dig.argv]
    assert old != list(dig.argv)
    assert sw.argv_options(old, dig.script) == sw.argv_options(dig.argv, dig.script)
    # the optional runs are still built the same (58, none dropped as a duplicate)
    assert len([r for r in sw.build_runs() if r.priority == "optional"]) == 58
