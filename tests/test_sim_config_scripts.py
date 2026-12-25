"""Configuration files and the four run scripts: the real parsers and simulator configurations,
without a Genesis scene. Each script runs up to its option parse or to the constructor of its
simulator, in this process."""
from __future__ import annotations

import os
import runpy
import subprocess
import sys
from pathlib import Path

import pytest

from coaria import sim_config as S
from coaria.machines import package as P

ROOT = Path(__file__).resolve().parents[1]
SHIPPED = sorted((ROOT / "configs" / "sim").glob("*.toml"))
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
    path = str(ROOT / "scripts" / script)
    with monkeypatch.context() as m:
        for cls in (FleetSimulator, SiteSimulator, GenesisWheelLoaderBackend):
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
        assert key.type not in ("boolean", "paths"), key  # none in the shipped files
        argv += [key.option, str(v)]
        dests.add(key.dest)
    if sim.layout == "single_machine":
        argv += ["--machine", sim.machines[0]["model"]]
        dests.add("machine")
    return script, argv, dests


@pytest.mark.parametrize("path", SHIPPED, ids=lambda p: p.stem)
def test_shipped_file_equals_the_same_arguments(monkeypatch, tmp_path, path):
    script, argv, dests = _as_arguments(path)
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
                kind = {"integer": int, "number": float}.get(key.type)
                assert options[key.option].type is kind, (script, key.label)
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
    assert seen == set(S.ALL)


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
    monkeypatch.setattr(sys, "argv", [script, *args, "--out", str(tmp_path)])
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


def _build_error(monkeypatch, tmp_path, script: str, *argv: str) -> BaseException:
    """What a run ends with when the scene cannot be built."""
    from coaria.backends.genesis_fleet import FleetSimulator
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend

    def build(self, *a, **k):
        raise RuntimeError("no scene")

    monkeypatch.setattr(SiteSimulator, "_build", build)
    monkeypatch.setattr(FleetSimulator, "_build", build)
    monkeypatch.setattr(GenesisWheelLoaderBackend, "connect", build)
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
    e = _build_error(monkeypatch, tmp_path, script, "--cameras", "ego_loader"
                     if script == S.FLEET else "ego")
    assert isinstance(e, RuntimeError)  # without a file as before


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
