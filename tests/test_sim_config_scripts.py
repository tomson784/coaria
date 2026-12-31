"""Configuration files and the four run scripts: the real parsers and simulator configurations,
without a Genesis scene. Each script runs up to its option parse or to the constructor of its
simulator, in this process."""
from __future__ import annotations

import csv
import json
import os
import runpy
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

from coaria import sim_config as S
from coaria.machines import package as P

ROOT = Path(__file__).resolve().parents[1]
SHIPPED = sorted((ROOT / "configs" / "sim").glob("*.toml"))
# the machines of a scene script
DEMO_FILES = [p for p in SHIPPED
              if p.stem not in ("free_scene", "trench_loading", "pit_entry", "loader_cut")]
FREE = ROOT / "configs" / "sim" / "free_scene.toml"
SAMPLES = ROOT / "examples" / "machine_package"


class _Stop(BaseException):
    pass


@pytest.fixture(autouse=True)
def _setup(monkeypatch):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    monkeypatch.setenv(P.ENV_VAR, "")  # also restores what a test registers
    monkeypatch.chdir(ROOT)


def _parser(monkeypatch, script: str):
    """The option parser of a run script."""
    def stop(ap, name, argv=None):
        assert name == script
        e = _Stop()
        e.parser = ap
        raise e

    with monkeypatch.context() as m:
        m.setattr(S, "parse_with_config", stop)
        with pytest.raises(_Stop) as e:
            runpy.run_path(str(ROOT / "scripts" / script), run_name="__main__")
    return e.value.parser


def _run(monkeypatch, tmp_path, script: str, *argv: str) -> dict:
    """Options (after the script derived its defaults) and simulator configuration of a run. It
    stops when the script has made its simulator (not at one that the fleet makes inside)."""
    from coaria.backends.genesis_fleet import FleetSimulator
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
    from coaria.backends.machine_scene import MachineScene
    path = str(ROOT / "scripts" / script)
    with monkeypatch.context() as m:
        for cls in (FleetSimulator, SiteSimulator, GenesisWheelLoaderBackend, MachineScene):
            def init(self, *a, _init=cls.__init__, **k):
                _init(self, *a, **k)
                if sys._getframe(1).f_code.co_filename != path:
                    return
                e = _Stop()
                e.cfg = repr(self.cfg)
                raise e
            m.setattr(cls, "__init__", init)
        m.setattr(sys, "argv", [path, *argv, "--out", str(tmp_path)])
        with pytest.raises(_Stop) as e:
            runpy.run_path(path, run_name="__main__")
    tb = e.value.__traceback__
    while tb.tb_frame.f_code.co_filename != path:
        tb = tb.tb_next
    args = dict(vars(tb.tb_frame.f_globals["args"]))
    args.pop("config")
    return {"args": args, "cfg": e.value.cfg}


def _as_arguments(path: Path) -> tuple[str, list[str], set[str]]:
    """The script, the arguments equal to a shipped file and their dests."""
    sim = S.read(str(path))
    script, _ = S.script_for(str(path), [])
    items = [*sim.values.items(), *(kv for m in sim.machines for kv in m["demo"].items())]
    argv, dests = [], set()
    for key, v in items:
        assert key.type != "paths" and (key.type != "boolean" or v), key  # none in the shipped files
        argv += [key.option, *([] if key.type == "boolean" else
                               map(str, v if key.type == "area" else [v]))]
        dests.add(key.dest)
    if sim.layout == "single_machine":
        argv += ["--machine", sim.machines[0]["model"]]
        dests.add("machine")
    return script, argv, dests


@pytest.mark.parametrize("path", DEMO_FILES, ids=lambda p: p.stem)
def test_shipped_file_equals_the_same_arguments(monkeypatch, tmp_path, path):
    script, argv, dests = _as_arguments(path)
    if script == S.FLEET:
        pytest.importorskip("genesis")  # the fleet builds its scene in the constructor
    got = _run(monkeypatch, tmp_path, script, "--config", str(path))
    assert got == _run(monkeypatch, tmp_path, script, *argv)
    plain = _run(monkeypatch, tmp_path, script)
    assert {k for k, v in got["args"].items() if v != plain["args"][k]} <= dests


def test_every_key_is_an_option_of_its_scripts_only(monkeypatch):
    for script in S.ALL:
        ap = _parser(monkeypatch, script)
        options = {o: a for a in ap._actions for o in a.option_strings}
        for key in S.KEYS:
            assert (key.option in options) == (script in key.scripts), (script, key.label)
            if script in key.scripts:
                assert options[key.option].dest == key.dest, key.label
                kind = {"integer": int, "number": float, "area": float}.get(key.type)
                assert options[key.option].type is kind, (script, key.label)
                if key.type == "area":
                    assert options[key.option].nargs == 5, key.label
        for dest in S._PROFILE_OPTIONS:
            opt = "--" + dest.replace("_", "-")
            assert (opt in options) == (script in (S.DIG, S.SITE)), (script, opt)


def test_no_file_gives_the_plain_parse_for_every_manifest_cell(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import demo_manifest as dm
    parsers = {s: _parser(monkeypatch, s) for s in S.ALL}
    seen = set()
    for c in dm.cells():
        script = Path(c.argv[0]).name
        seen.add(script)
        ap = parsers[script]
        assert vars(S.parse_with_config(ap, script, list(c.argv[1:]))) == {
            **vars(ap.parse_args(list(c.argv[1:]))), "config": ""}, c.id
    assert seen == set(S.DEMOS)


def _file(tmp_path, layout: str, models: dict, rest: str = "", top: str = "") -> str:
    p = tmp_path / "a.toml"
    machines = "".join(f'[[machines]]\nname = "{n}"\nmodel = "{m}"\n' for n, m in models.items())
    p.write_text(f'format = "{S.FORMAT}"\n{top}\n[world]\nlayout = "{layout}"\n{machines}{rest}\n')
    return str(p)


def _exit(monkeypatch, tmp_path, capsys, path: str, *argv: str) -> str:
    """The error line of a run that must end before the Genesis scene is built."""
    from coaria.backends.genesis_site import SiteSimulator

    def build(self):
        raise _Stop

    script, args = S.script_for(path, argv)
    script = str(ROOT / "scripts" / script)
    monkeypatch.setattr(SiteSimulator, "_build", build)
    monkeypatch.setattr(sys, "argv", [script, *args, "--out", str(tmp_path / "out")])
    with pytest.raises(SystemExit) as e:
        runpy.run_path(script, run_name="__main__")
    err = capsys.readouterr().err
    front = f"{path} (with the typed arguments): "  # --out is one
    assert e.value.code == 2 and err.startswith(front) and err.count("\n") == 1, err
    return err[len(front):]


LAYOUTS = {"single_machine": {"a": "cad_wl"}, "truck_loading": {"a": "cad_wl", "b": "cad_truck"},
           "fleet": S.FLEET_MACHINES}


@pytest.mark.parametrize("layout, models", [*LAYOUTS.items(),
                                            ("single_machine", {"a": "cad_dozer"})])
def test_unknown_camera_is_one_line_with_the_file(monkeypatch, tmp_path, capsys, layout, models):
    path = _file(tmp_path, layout, models, '[render]\ncameras = ["nope"]')
    err = _exit(monkeypatch, tmp_path, capsys, path)
    assert err.startswith("unknown camera") and "nope" in err and "ego" in err  # the valid names


@pytest.mark.parametrize("model", ["cad_wl", "cad_backhoe"])
def test_conflict_found_by_the_simulator(monkeypatch, tmp_path, capsys, model):
    rest = '[method]\ngrains = 60\n[run]\ndevice = "gpu"'
    path = _file(tmp_path, "single_machine", {"a": model}, rest, 'args = ["--granular", "mpm"]')
    assert "cannot be combined with a particle patch" in _exit(monkeypatch, tmp_path, capsys, path)


def _save(monkeypatch, out: Path, script: str, *argv: str) -> tuple[dict, str, dict]:
    """(options, simulator configuration, report entry) of a run that ends when it has written
    its settings into a folder below `out`."""
    write = S.save_config
    path = str(ROOT / "scripts" / script)

    def save(ap, args, folder):
        e = _Stop()
        e.entry = write(ap, args, folder)
        assert folder.is_relative_to(out) and S.read(str(folder / S.CONFIG_NAME))
        raise e

    with monkeypatch.context() as m:
        m.setattr(S, "save_config", save)
        m.setattr(sys, "argv", [path, *argv, "--out", str(out)])
        with pytest.raises(_Stop) as e:
            runpy.run_path(path, run_name="__main__")
    tb = e.value.__traceback__
    while tb.tb_frame.f_code.co_filename != path:
        tb = tb.tb_next
    g = tb.tb_frame.f_globals
    args = {k: v for k, v in vars(g["args"]).items() if k not in ("config", "out", "tag")}
    return args, repr(g["cfg"]).replace(str(out), "OUT"), e.value.entry


def _repeat(monkeypatch, out: Path, *argv: str) -> tuple[dict, str, dict]:
    """The run that the settings below `out` start."""
    path, = out.rglob(S.CONFIG_NAME)
    script, args = S.script_for(str(path), argv)
    return _save(monkeypatch, out.with_name(out.name + "_again"), script, *args)


@pytest.mark.parametrize("path", SHIPPED, ids=lambda p: p.stem)
def test_written_settings_repeat_a_shipped_file(monkeypatch, tmp_path, path):
    script, _ = S.script_for(str(path), [])
    args, cfg, entry = _save(monkeypatch, tmp_path / "a", script, "--config", str(path))
    assert entry["settings"] == tomllib.loads(path.read_text())
    assert _repeat(monkeypatch, tmp_path / "a")[:2] == (args, cfg)
    idle = _repeat(monkeypatch, tmp_path / "a", "--policy", "idle")[0]
    assert (idle["policy"], idle["seconds"]) == ("idle", 30.0)
    if script != S.FLEET:
        viewer = _repeat(monkeypatch, tmp_path / "a", "--viewer")[0]
        assert (viewer["viewer"], viewer["render"]) == (True, "sync")


def test_written_settings_repeat_every_manifest_cell(monkeypatch, tmp_path):
    pytest.importorskip("yaml")
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import demo_manifest as dm
    cells = [c for c in dm.cells() if not dm.quality_unsupported(c.machine, c.method, c.quality)]
    for i, c in enumerate(cells):
        out = tmp_path / str(i)
        args, cfg, entry = _save(monkeypatch, out, Path(c.argv[0]).name, *c.argv[1:])
        got = _repeat(monkeypatch, out)
        if not args.get("granular_config"):  # a profile overrides options, they are not written
            assert got[0] == args, c.id
        assert got[1] == cfg, c.id
        assert got[2]["settings"] == entry["settings"], c.id


def test_written_settings_of_typed_machines_and_demo_keys(monkeypatch, tmp_path):
    fleet = {"excavator": {"cycles": 4}, "loader": {"passes": 1}}
    for i, (script, argv, demo) in enumerate((
            (S.SITE, ["--cycles", "4"], {"backhoe": {"cycles": 4}}),
            (S.SITE, ["--machine", "cad_dozer", "--cycles", "4"], {}),  # not used by a dozer
            (S.TRUCK, ["--passes", "1"], {"wheel_loader": {"passes": 1}}),
            (S.FLEET, ["--cycles", "4", "--passes", "1"], fleet))):
        out = tmp_path / str(i)
        args, cfg, entry = _save(monkeypatch, out, script, *argv)
        got = {m["name"]: m["demo"] for m in entry["settings"]["machines"] if "demo" in m}
        assert got == demo
        again = _repeat(monkeypatch, out)
        assert again[1] == cfg and (again[0] == args or not demo)
    path = _file(tmp_path, "truck_loading", {"t": "cad_truck", "w": "cad_wl"})
    entry = _save(monkeypatch, tmp_path / "t", S.TRUCK, "--config", path, "--passes", "3")[2]
    assert entry["settings"]["machines"] == [
        {"name": "t", "model": "cad_truck"},
        {"name": "w", "model": "cad_wl", "demo": {"passes": 3}}]
    path = _file(tmp_path, "single_machine", {"digger": "cad_backhoe"})
    script, argv = S.script_for(path, ["--machine", "cad_dozer"])
    entry = _save(monkeypatch, tmp_path / "m", script, *argv)[2]
    assert entry["settings"]["machines"] == [{"name": "digger", "model": "cad_dozer"}]


def test_written_settings_with_a_value_that_starts_with_minus(monkeypatch, tmp_path):
    args, cfg, _ = _save(monkeypatch, tmp_path / "a", S.DIG, "--granular-region=-1,-2,3,4",
                         "--quality-set", "", "--grain-cohesion", "1e-05", "--no-dump")
    assert _repeat(monkeypatch, tmp_path / "a")[:2] == (args, cfg)


def test_written_settings_name_the_used_machine_packages(monkeypatch, tmp_path):
    def manifest(name: str) -> str:
        return str(SAMPLES / name / P.MANIFEST)

    monkeypatch.setenv(P.ENV_VAR, str(SAMPLES))  # all samples
    _, cfg, entry = _save(monkeypatch, tmp_path / "a", S.SITE, "--machine",
                          "sample_excavator")
    assert entry["settings"]["machine_files"] == [manifest("sample_excavator")]
    assert entry["settings"]["machines"][0]["name"] == "sample_excavator"
    assert _repeat(monkeypatch, tmp_path / "a")[1] == cfg  # the package is there twice
    monkeypatch.setenv(P.ENV_VAR, "")
    again = _repeat(monkeypatch, tmp_path / "a")
    assert again[1:] == (cfg, {**entry, "file": again[2]["file"], "sha256": again[2]["sha256"]})
    assert "machine_files" not in _save(monkeypatch, tmp_path / "b", S.SITE)[2]["settings"]
    monkeypatch.setenv(P.ENV_VAR, "")
    monkeypatch.chdir(SAMPLES)
    entry = _save(monkeypatch, tmp_path / "c", S.TRUCK, "--machine-file", "sample_wheel_loader",
                  "--machine", "sample_wheel_loader")[2]
    assert entry["settings"]["machine_files"] == [manifest("sample_wheel_loader")]
    monkeypatch.setenv(P.ENV_VAR, "")
    monkeypatch.chdir(ROOT)
    assert _repeat(monkeypatch, tmp_path / "c")[2]["settings"] == entry["settings"]


def test_report_holds_the_settings_and_a_repeat_gives_the_same_log(tmp_path):
    pytest.importorskip("genesis")
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_backhoe"].available():
        pytest.skip("assets/models not present")

    def run(script: str, *argv: str) -> tuple[dict, list[dict]]:
        out = tmp_path / str(len(list(tmp_path.iterdir())))
        r = subprocess.run([sys.executable, str(ROOT / "scripts" / script), *argv, "--out",
                            str(out)], capture_output=True, text=True, check=False, cwd=ROOT,
                           timeout=900)
        assert r.returncode == 0, r.stderr[-3000:]
        folder = out / "cad_backhoe"
        with open(folder / "log.csv", newline="") as f:
            rows = list(csv.DictReader(f))
        entry = json.loads((folder / "report.json").read_text())["config"]
        assert entry["settings"] == tomllib.loads((folder / S.CONFIG_NAME).read_text())
        return {**entry, "path": str(folder / S.CONFIG_NAME)}, rows

    first, log = run(S.SITE, "--motion", "kinematic", "--grains", "0", "--seconds", "1",
                     "--no-scenery")
    assert first["file"] is first["sha256"] is first["particles_sha256"] is None
    again, log2 = run("simulate.py", first["path"])
    assert again["file"] == first["path"] and again["settings"] == first["settings"]
    same = [k for k in log[0] if not k.endswith("_s")]  # the others are run times
    assert len(log) > 10 and "q_boom" in same
    assert [[r[k] for k in same] for r in log] == [[r[k] for k in same] for r in log2]


@pytest.mark.parametrize("script", S.ALL)
def test_script_puts_the_entry_into_its_report(script):
    code = (ROOT / "scripts" / script).read_text(encoding="utf-8")
    entry, write = 'report["config"] = run_config', '(out / "report.json").write_text('
    assert code.count("run_config = save_config(ap, args, out)") == 1
    assert code.index("run_config = ") < code.index(entry) < code.index(write)


def test_a_local_model_is_written_by_its_name_only(monkeypatch, tmp_path):
    from coaria.robots.wheel_loader import MODELS
    monkeypatch.setitem(MODELS, "local_x", MODELS["cad_wl"])
    entry = _save(monkeypatch, tmp_path / "a", S.DIG, "--machine", "local_x")[2]
    assert entry["settings"]["machines"] == [{"name": "wheel_loader", "model": "local_x"}]
    assert set(entry["settings"]) == {"format", "world", "machines", "method"}
    monkeypatch.delitem(MODELS, "local_x")  # not available: as for any unknown model
    with pytest.raises(S.ConfigError, match="'local_x': unknown machine"):
        _repeat(monkeypatch, tmp_path / "a")


@pytest.mark.parametrize("path", [p for p in SHIPPED if p.stem not in ("dozer", "dump_truck")],
                         ids=lambda p: p.stem)
def test_repeat_into_the_folder_of_the_input_file(monkeypatch, tmp_path, capsys, path):
    script, _ = S.script_for(str(path), [])
    _save(monkeypatch, tmp_path, script, "--config", str(path))
    file, = tmp_path.rglob(S.CONFIG_NAME)
    before = {p: p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()}
    e = _build_error(monkeypatch, tmp_path, script, "--config", str(file))
    assert isinstance(e, SystemExit) and e.code == 2
    err = capsys.readouterr().err
    assert err.startswith(f"{file}: this file is in the output folder ") and err.count("\n") == 1
    assert {p: p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()} == before
    e = _build_error(monkeypatch, tmp_path, script, "--config", str(file), "--tag", "b")
    assert "no scene" in capsys.readouterr().err  # it goes on to the scene


def _build_error(monkeypatch, tmp_path, script: str, *argv: str) -> BaseException:
    """What a run ends with when the scene cannot be built."""
    from coaria.backends.genesis_fleet import FleetSimulator
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
    from coaria.backends.machine_scene import MachineScene

    def build(self, *a, **k):
        raise RuntimeError("no scene")

    monkeypatch.setattr(SiteSimulator, "_build", build)
    monkeypatch.setattr(FleetSimulator, "_build", build)
    monkeypatch.setattr(GenesisWheelLoaderBackend, "connect", build)
    monkeypatch.setattr(MachineScene, "connect", build)
    path = str(ROOT / "scripts" / script)
    monkeypatch.setattr(sys, "argv", [path, *argv, "--out", str(tmp_path)])
    with pytest.raises((SystemExit, RuntimeError)) as e:
        runpy.run_path(path, run_name="__main__")
    return e.value


@pytest.mark.parametrize("path", [p for p in SHIPPED if p.stem not in ("dozer", "dump_truck")],
                         ids=lambda p: p.stem)
def test_error_of_the_scene_build(monkeypatch, tmp_path, capsys, path):
    script, _ = S.script_for(str(path), [])
    e = _build_error(monkeypatch, tmp_path, script, "--config", str(path))
    assert isinstance(e, SystemExit) and e.code == 2
    assert capsys.readouterr().err == f"{path} (with the typed arguments): no scene\n"
    if script == S.SCENE:  # it needs a file
        return
    e = _build_error(monkeypatch, tmp_path, script, "--cameras", "ego_loader"
                     if script == S.FLEET else "ego")
    assert isinstance(e, RuntimeError)  # without a file as before


@pytest.mark.parametrize("old, new, message", [
    ("x = 3.0, y = 2.5", "x = 0.0, y = -7.0", "machines 'loader_1' and 'digger_1' overlap"),
    ("x = 3.0, y = 2.5", "x = 6.5, y = -7.0", "machine 'digger_1': starts with a wheel or track"),
    ("x = 3.0, y = 2.5", "x = 60.0, y = 2.5", "machine 'digger_1': starts outside the terrain"),
    ("[40.0, 30.0]", "[80.0, 60.0]", "the terrain of 80 x 60 m does not fit on the floor"),
    ('"overview"]', '"side"]', "unknown cameras ['side'] (choose from overview, top, follow_"),
    ("x          = 6.5", "x = 650", "the pile at (650, -7) reaches outside the terrain"),
    ('["overview"]', '["overview"]\ncamera_hz = 50', "camera_hz must divide 20"),
    ('name  = "dozer_1"', 'name  = "1_dozer"', "machine name '1_dozer': use letters"),
])
def test_free_scene_that_cannot_start(monkeypatch, tmp_path, capsys, old, new, message):
    content = FREE.read_text()
    assert content.count(old) == 1
    path = tmp_path / "free.toml"
    path.write_text(content.replace(old, new))
    assert _exit(monkeypatch, tmp_path, capsys, str(path)).startswith(message)
    assert not list((tmp_path / "out").rglob(S.CONFIG_NAME))  # results of an earlier run stay


def test_free_scene_reaches_the_simulator_as_written(monkeypatch, tmp_path):
    from coaria.backends.genesis_site import Pile
    from coaria.backends.machine_scene import MachineEntry
    cfg = _run(monkeypatch, tmp_path, S.SCENE, "--config", str(FREE))["cfg"]
    for part in (MachineEntry("digger_2", "cad_backhoe", (11.0, 2.5, 3.141592653589793),
                              "dynamic"),
                 Pile((6.5, -7.0), 2.0, 1.1, 0.5), "terrain_size=(40.0, 30.0)",
                 "cameras=('overview',)", "render_mode='deferred'"):
        assert (part if isinstance(part, str) else repr(part)) in cfg


def test_free_scene_run_and_repeat(tmp_path):
    from coaria.robots.cad_models import CAD_MODELS
    if not all(m.available() for m in CAD_MODELS.values()):
        pytest.skip("assets/models not present")

    def run(file: str, *argv: str) -> tuple[dict, list]:
        out = tmp_path / str(len(list(tmp_path.iterdir())))
        r = subprocess.run([sys.executable, str(ROOT / "scripts" / "simulate.py"), file,
                            "--out", str(out), *argv], capture_output=True, text=True,
                           check=False, cwd=ROOT, timeout=300)
        assert r.returncode == 0, r.stderr[-3000:]
        with open(out / "log.csv", newline="") as f:
            rows = [{k: v for k, v in row.items() if k != "wall_step_s"}
                    for row in csv.DictReader(f)]
        return json.loads((out / "report.json").read_text()), rows

    typed = ("--cameras", "", "--seconds", "8", "--material", "soil", "--motion", "kinematic")
    report, log = run(str(FREE), *typed)
    names = ["loader_1", "digger_1", "digger_2", "dozer_1"]
    assert list(report["machines"]) == names and len(log) == 160
    for m in report["machines"].values():  # one period of the sample: to and fro
        assert m["command_state"] == "active" and m["travel_m"] > 1.0
        assert abs(m["pose_end"][0] - m["pose_start"][0]) < 0.2
    assert report["volume_error_max_m3"] < 1e-9 and report["machine_contacts"] == {}
    assert report["config"]["settings"]["world"]["material"] == "soil"
    again, log2 = run(str(tmp_path / "0" / S.CONFIG_NAME))
    assert log2 == log and again["config"]["settings"] == report["config"]["settings"]
    idle, still = run(str(FREE), *typed, "--policy", "idle")
    assert {m["travel_m"] for m in idle["machines"].values()} == {0.0}
    assert all(row["loader_1_x"] == still[0]["loader_1_x"] for row in still)


def test_free_scene_moves_simulated_machines_by_default(tmp_path):
    pytest.importorskip("genesis")
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "simulate.py"), str(FREE),
                        "--out", str(tmp_path), "--cameras", "", "--seconds", "3"],
                       capture_output=True, text=True, check=False, cwd=ROOT, timeout=300)
    assert r.returncode == 0, r.stderr[-3000:]
    report = json.loads((tmp_path / "report.json").read_text())
    assert report["motion"] == "dynamic" and report["timing_s"]["physics"] > 0
    assert {m["motion"] for m in report["machines"].values()} == {"dynamic"}
    assert all(m["travel_m"] > 0.1 for m in report["machines"].values())
    assert report["volume_error_max_m3"] < 1e-9


def test_granular_region_that_is_no_number(monkeypatch, tmp_path, capsys):
    path = _file(tmp_path, "single_machine", {"a": "cad_wl"},
                 top='args = ["--granular-region", "abc"]')
    assert _exit(monkeypatch, tmp_path, capsys, path).startswith("--granular-region: ")


def test_deferred_default_and_viewer(monkeypatch, tmp_path):
    path = str(ROOT / "configs" / "sim" / "wheel_loader.toml")
    for argv, mode, seconds in ([], "deferred", 40.0), (["--viewer", "--policy", "idle"], "sync",
                                                        30.0):
        got = _run(monkeypatch, tmp_path, S.DIG, "--config", path, *argv)["args"]
        assert (got["render"], got["seconds"]) == (mode, seconds)


def test_particle_profile_of_a_file(monkeypatch, tmp_path):
    pytest.importorskip("yaml")
    rel = os.path.relpath(ROOT / "configs" / "granular" / "dozer_cut.yaml", tmp_path)
    path = _file(tmp_path, "single_machine", {"a": "cad_dozer"},
                 f'[method]\nparticles = "{rel}"\n[run]\ndevice = "gpu"')
    assert "granular='mpm'" in _run(monkeypatch, tmp_path, S.SITE, "--config", path)["cfg"]


def test_machine_packages_of_the_file_and_typed_add_up(monkeypatch, tmp_path):
    rel = os.path.relpath(SAMPLES / "sample_excavator", tmp_path)
    path = _file(tmp_path, "single_machine", {"a": "sample_excavator"},
                 top=f'machine_files = ["{rel}"]')
    got = _run(monkeypatch, tmp_path, S.SITE, "--config", path)["args"]
    assert (got["machine"], len(got["machine_file"])) == ("sample_excavator", 1)
    typed = ["--machine-file", str(SAMPLES / "sample_wheel_loader"), "--machine",
             "sample_wheel_loader"]
    script, args = S.script_for(path, typed)
    assert script == S.DIG
    got = _run(monkeypatch, tmp_path, script, *args)["args"]
    assert (got["machine"], len(got["machine_file"])) == ("sample_wheel_loader", 2)


def test_simulate_hands_over_to_the_script():
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "simulate.py"),
                        "configs/sim/dozer.toml", "--help"], capture_output=True, text=True,
                       check=False, cwd=ROOT, env={**os.environ, "PYTHONPATH": "src"})
    assert r.returncode == 0, r.stderr
    assert r.stdout.startswith("usage: run_site.py") and "--scenery" in r.stdout
    assert "--config FILE" not in r.stdout  # internal


@pytest.mark.parametrize("script", S.ALL)
@pytest.mark.parametrize("value", ["640", "640x", "axb", "1x2x3"])
def test_unreadable_resolution_is_a_usage_error(monkeypatch, tmp_path, capsys, script, value):
    path = str(ROOT / "scripts" / script)
    monkeypatch.setattr(sys, "argv", [path, "--res", value, "--out", str(tmp_path / "out")])
    with pytest.raises(SystemExit) as e:
        runpy.run_path(path, run_name="__main__")
    err = capsys.readouterr().err
    assert e.value.code == 2
    assert f"--res {value!r}: use WIDTHxHEIGHT in pixels" in err
    assert not (tmp_path / "out").exists()


def test_unknown_camera_lists_the_fixed_views(monkeypatch, tmp_path, capsys):
    path = _file(tmp_path, "truck_loading", LAYOUTS["truck_loading"],
                 '[render]\ncameras = ["nope"]')
    err = _exit(monkeypatch, tmp_path, capsys, path)
    names = err.split("choose from ")[1].strip().split(", ")
    assert {"truck_side", "bed", "ego"} <= set(names) and len(names) == len(set(names))


@pytest.mark.parametrize("script, args", [
    (S.DIG, ()), (S.SITE, ()), (S.TRUCK, ()), (S.FLEET, ())])
def test_typed_actuators_reach_the_simulator(monkeypatch, tmp_path, script, args):
    pytest.importorskip("genesis")
    got = _run(monkeypatch, tmp_path, script, "--actuators", "0.1,0.25", *args)["cfg"]
    assert got.count("tau_s=0.25") == (4 if script == S.FLEET else 1)
    assert "tau_s" not in _run(monkeypatch, tmp_path, script, *args)["cfg"]


def test_actuators_of_the_free_scene(monkeypatch, tmp_path):
    pytest.importorskip("genesis")
    text = FREE.read_text(encoding="utf-8").replace(
        'name  = "digger_1"\n', 'name  = "digger_1"\nactuators = { channels = { swing = '
        '{ tau_s = 0.25 } } }\n', 1)
    path = tmp_path / "in.toml"
    path.write_text(text, encoding="utf-8")
    run = [S.SCENE, "--config", str(path)]
    assert _run(monkeypatch, tmp_path / "o", *run)["cfg"].count("tau_s=0.25") == 1
    got = _run(monkeypatch, tmp_path / "o", *run, "--actuators", "0,0.5")["cfg"]
    assert (got.count("tau_s=0.25"), got.count("tau_s=0.5")) == (0, 4)  # for every machine


def test_channel_that_the_machine_does_not_have(monkeypatch, tmp_path, capsys):
    path = tmp_path / "lag.toml"
    path.write_text("[channels]\nswing = { tau_s = 0.1 }\n")
    monkeypatch.setattr(sys, "argv", ["run_dig.py", "--actuators", str(path), "--out",
                                      str(tmp_path / "o")])
    with pytest.raises(SystemExit) as e:
        runpy.run_path(str(ROOT / "scripts" / S.DIG), run_name="__main__")
    err = capsys.readouterr().err
    assert e.value.code == 2 and "cad_wl: actuators has no channel 'swing'" in err
