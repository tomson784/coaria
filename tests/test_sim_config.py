"""coaria.sim_config: the reader of the simulator configuration files, its messages, the layout
table and the order default < file < typed argument, on a small parser that is made with the real
option helpers. No NumPy, no simulator (tests/test_sim_config_scripts.py checks the scripts)."""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

import pytest

from coaria import sim_config as S
from coaria.cli_compat import add_renamed_option, add_render_options, check_renamed
from coaria.core.naming import LEGACY_MOTION
from coaria.machines import package as P

ROOT = Path(__file__).resolve().parents[1]
SHIPPED = sorted((ROOT / "configs" / "sim").glob("*.toml"))
SCRIPT_OF = {"backhoe": S.SITE, "dozer": S.SITE, "dump_truck": S.SITE, "fleet": S.FLEET,
             "truck_loading": S.TRUCK, "wheel_loader": S.DIG}


@pytest.fixture(autouse=True)
def _no_packages(monkeypatch):
    monkeypatch.setenv(P.ENV_VAR, "")  # also restores what a test registers


def text(layout="single_machine", models=("cad_wl",), top="", world="", demo="", rest="") -> str:
    out = [f'format = "{S.FORMAT}"', top, "[world]", f'layout = "{layout}"', world]
    for i, m in enumerate(models):
        out += ["[[machines]]", f'name = "m{i}"', f'model = "{m}"', demo if i == 0 else ""]
    return "\n".join([*out, rest, ""])


def write(tmp_path, content: str) -> str:
    p = tmp_path / "a.toml"
    p.write_text(content, encoding="utf-8")
    return str(p)


def parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="run_dig.py")
    add_renamed_option(ap, "--machine", "--model", default="cad_wl")
    P.add_machine_file_option(ap)
    ap.add_argument("--material", default="soil")
    ap.add_argument("--field", default="pit", choices=["pit", "river"])
    ap.add_argument("--plant", default="cad", choices=["field", "cad"])
    ap.add_argument("--no-scenery", action="store_true")
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--policy", default="demo", choices=["demo", "idle"])
    ap.add_argument("--cameras", default="")
    ap.add_argument("--res", default="640x360")
    ap.add_argument("--camera-hz", type=int, default=20)
    ap.add_argument("--cell", type=float, default=None)
    ap.add_argument("--substeps", type=int, default=2)
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--device", default="cpu", choices=["cpu", "gpu"])
    ap.add_argument("--granular", default="t0", choices=["t0", "mpm"])
    ap.add_argument("--granular-config", default="")
    ap.add_argument("--particle-budget", type=int, default=0)
    ap.add_argument("--out", default="outputs/dig")
    ap.add_argument("--tag", default="")
    add_render_options(ap)
    add_renamed_option(ap, "--grains", "--rocks", type=int, default=None)
    add_renamed_option(ap, "--show-parked-grains", "--show-parked-rocks", action="store_true")
    add_renamed_option(ap, "--motion", "--dynamics", LEGACY_MOTION, default="dynamic",
                       choices=["dynamic", "kinematic"])
    S.add_config_options(ap)
    return ap


def parse(path: str | None, *argv: str) -> dict:
    ap = parser()
    ns = S.parse_with_config(ap, S.DIG, [*(["--config", path] if path else []), *argv])
    check_renamed(ap, ns)
    return {k: v for k, v in vars(ns).items() if k not in ("config", "_coaria_old_spellings")}


def error(capsys, path: str, *argv: str) -> str:
    """The one error line, without the file name in front of it."""
    with pytest.raises(SystemExit) as e:
        parse(path, *argv)
    err = capsys.readouterr().err
    assert e.value.code == 2 and err.startswith(f"{path}: ") and err.count("\n") == 1, err
    return err[len(path) + 2:-1]


# -------------------------------------------------------------------- shipped files, key table


def test_shipped_files_start_their_script():
    assert {p.stem for p in SHIPPED} == set(SCRIPT_OF)
    for p in SHIPPED:
        assert S.script_for(str(p), ["--tag", "x"]) == (
            SCRIPT_OF[p.stem], ["--config", str(p), "--tag", "x"])
        used = {k.name for k in S.read(str(p)).values}
        assert {"material", "motion", "cell"} <= used, p.name  # defaults differ per script


def test_key_table_is_consistent():
    labels = [k.label for k in S.KEYS]
    assert len(set(labels)) == len(labels)
    assert {k.section for k in S.KEYS} == {"", "demo", *S.SECTIONS}
    for k in S.KEYS:
        assert k.option.startswith("--") and set(k.scripts) <= set(S.ALL), k


@pytest.mark.parametrize("name", ["manual.md", "manual.ja.md"])
def test_manual_lists_every_key_with_its_option(name):
    doc = (ROOT / "docs" / name).read_text(encoding="utf-8")
    doc = doc.split("scripts/simulate.py`", 1)[1]
    table = next(x for x in doc.split("\n\n") if "`machine_files`" in x and x.startswith("| "))
    rows = [[re.findall(r"`([^`]+)`", c) for c in line.strip("|").split("|")]
            for line in table.splitlines()[2:]]
    options = {key: row[-1] for row in rows for key in row[1]}
    for k in S.KEYS:
        assert k.option in options["demo" if k.section == "demo" else k.name], k.label
    keys = {k.name for k in S.KEYS if k.section != "demo"}
    assert set(options) == keys | {"format", "args", "layout", "name", "model", "demo"}


def test_materials_are_the_terrain_materials():
    pytest.importorskip("numpy")
    from coaria.terrain.heightfield import MATERIALS
    assert set(S.MATERIALS) == set(MATERIALS)


def test_import_needs_the_standard_library_only():
    code = ("import sys, coaria.sim_config as s; s.script_for(sys.argv[1], []); "
            "bad = [m for m in ('numpy', 'yaml', 'genesis', 'rclpy', 'torch', 'numba') "
            "if m in sys.modules]; print(bad); sys.exit(1 if bad else 0)")
    r = subprocess.run([sys.executable, "-c", code, str(SHIPPED[0])], capture_output=True,
                       text=True, check=False, env={"PYTHONPATH": str(ROOT / "src")})
    assert r.returncode == 0, r.stdout + r.stderr


# ------------------------------------------------------------------------------------ messages

WORLD_KEYS = "(valid: field, layout, material, plant, scenery)"


@pytest.mark.parametrize("content, message", [
    ("x = 1", 'format is required (format = "coaria.sim/0.1")'),
    ('format = "coaria.sim/0.9"',
     "format 'coaria.sim/0.9' is not supported (supported: coaria.sim/0.1)"),
    (text(world='materal = "soil"'), f"unknown key 'materal' in [world] {WORLD_KEYS}"),
    (text(top="spawn = 1"), ("unknown key 'spawn' at the top level (valid: args, format, "
                            "machine_files, machines, method, render, run, world)")),
    (text(demo="pose = { x = 1.0 }"),
     "unknown key 'pose' in machines[0] (valid: demo, model, name)"),
    (text(demo="demo = { turns = 1 }"),
     "unknown key 'turns' in machines[0].demo (valid: cycles, passes)"),
    (text(rest="[[piles]]\nx = 1.0"), ("unknown key 'piles' at the top level (valid: args, format, "
                                     "machine_files, machines, method, render, run, world)")),
    (text(world='field = "canyon"'), 'world.field = "canyon": choose from pit, river'),
    (text(world='material = "sand"'),
     'world.material = "sand": choose from soil, crushed_stone, coarse_rock'),
    (text(world='scenery = "no"'), 'world.scenery must be true or false (got "no")'),
    (text(rest='[method]\ncell = "0.1"'), 'method.cell must be a number (got "0.1")'),
    (text(rest="[method]\ncell = true"), "method.cell must be a number (got true)"),
    (text(rest="[method]\ncell = nan"), "method.cell must be a number (got NaN)"),
    (text(rest="[method]\ncell = 0"), "method.cell must be greater than 0 (got 0)"),
    (text(rest="[run]\nseconds = 0"), "run.seconds must be at least 0.05 (got 0)"),
    (text(models=("cad_backhoe",), demo="demo = { cycles = -1 }"),
     "machines[0].demo.cycles must be at least 0 (got -1)"),
    (text(rest="[method]\ngrains = 1.5"), "method.grains must be an integer (got 1.5)"),
    (text(rest="[method]\ngrains = -1"), "method.grains must be at least 0 (got -1)"),
    # old value names are for the command line only
    (text(rest='[method]\nmotion = "physical"'),
     'method.motion = "physical": choose from dynamic, kinematic'),
    (text(rest='[render]\nquality = "photo"'),
     'render.quality = "photo": choose from fast, balanced, camera'),
    (text(rest='[render]\nquality = "fast"\nrenderer = "raytracer"'),
     ('render.quality = "fast" cannot be combined with render.renderer = "raytracer" (choose from '
     "camera)")),
    (text(rest='[render]\ncameras = "side"'),
     'render.cameras must be a list of names (got "side")'),
    (text(rest="[render]\nresolution = [640]"),
     "render.resolution must be [width, height] in pixels (got [640])"),
    (text(rest="[render]\ncamera_hz = 0"), "render.camera_hz must be at least 1 (got 0)"),
    (text(rest='[method]\nparticles = ""'), 'method.particles must be a path (got "")'),
    (f'format = "{S.FORMAT}"\nworld = 1', "world must be a table ([world])"),
    (f'format = "{S.FORMAT}"\n[world]\nfield = "pit"',
     "world.layout is required (single_machine, truck_loading, fleet)"),
    (text(layout="yard"), ('world.layout = "yard": choose from single_machine, truck_loading, '
                          "fleet")),
    (text(models=()), "machines: at least one [[machines]] table is required"),
    (text(models=(), rest='[machines]\nname = "a"'),
     "machines must be written as [[machines]] tables"),
    (text(models=(), rest='[[machines]]\nname = "a"'), "machines[0].model is required"),
    (text(models=(), rest='[[machines]]\nname = "a b"\nmodel = "cad_wl"'),
     'machines[0].name must have only letters, digits and _ (got "a b")'),
    (text(models=(), rest='[[machines]]\nname = "truck"\nmodel = "cad_wl"\n' * 2),
     "machines: name 'truck' is used twice"),
    (text(top='args = ["--substeps", 4]'), "args[1] must be a string (got 4)"),
])
def test_message_names_the_key(tmp_path, capsys, content, message):
    assert error(capsys, write(tmp_path, content)) == message


@pytest.mark.parametrize("layout, models, extra, message", [
    ("single_machine", ("cad_wl", "cad_truck"), {},
     "layout single_machine needs one machine (got: 1 wheel loader, 1 dump truck)"),
    ("truck_loading", ("cad_wl", "cad_wl"), {},
     "layout truck_loading needs one wheel loader and one dump truck (got: 2 wheel loaders)"),
    ("fleet", ("cad_wl",), {},
     ("layout fleet needs the machines excavator = cad_backhoe, loader = cad_wl, truck_a = "
     "cad_truck, truck_b = cad_truck (got: m0 = cad_wl)")),
    ("single_machine", ("cad_x",), {},
     ("machines[0].model 'cad_x': unknown machine (built in: cad_wl, cad_backhoe, cad_backhoe20, "
     "cad_dozer, cad_truck; packages: none)")),
    ("single_machine", ("cad_backhoe",), {"world": 'plant = "cad"'},
     "world.plant is not used for cad_backhoe in layout single_machine"),
    ("single_machine", ("cad_dozer",), {"demo": "demo = { cycles = 2 }"},
     "machines[0].demo.cycles is not used for cad_dozer in layout single_machine"),
    ("single_machine", ("cad_wl",), {"demo": "demo = { passes = 2 }"},
     "machines[0].demo.passes is not used for cad_wl in layout single_machine"),
    ("truck_loading", ("cad_truck", "cad_wl"), {"demo": "demo = { passes = 2 }"},
     "machines[0].demo.passes is not used for cad_truck in layout truck_loading"),
    ("truck_loading", ("cad_wl", "cad_truck"), {"rest": '[run]\ndevice = "cpu"'},
     "run.device is not used in layout truck_loading"),
    ("single_machine", ("cad_wl",), {"top": 'machine_files = ["no/such"]'}, None),
])
def test_layout_table(tmp_path, layout, models, extra, message):
    path = write(tmp_path, text(layout, models, **extra))
    with pytest.raises(S.ConfigError) as e:
        S.script_for(path, [])
    if message is None:  # paths are relative to the file
        assert str(e.value) == (f"{path}: machine_files[0]: {tmp_path}/no/such/{P.MANIFEST}: "
                                "machine package manifest not found")
    else:
        assert str(e.value) == f"{path}: {message}"


def test_unreadable_files(tmp_path):
    for path, part in ((str(tmp_path / "none.toml"), "cannot read the file: No such file"),
                       (str(tmp_path), "cannot read the file: "),
                       (write(tmp_path, "a = "), "not a valid TOML file: ")):
        with pytest.raises(S.ConfigError) as e:
            S.read(path)
        assert str(e.value).startswith(f"{path}: {part}")


# ---------------------------------------------------------------------------------- precedence

FULL = text(top='args = ["--substeps", "4", "--show-parked-grains"]',
            world='field = "river"\nscenery = false\nplant = "field"\nmaterial = "coarse_rock"',
            rest='[method]\nmotion = "kinematic"\ncell = 0.2\ngrains = 0\n'
                 '[render]\ncameras = ["side", "ego"]\nresolution = [320, 180]\ncamera_hz = 10\n'
                 'renderer = "rasterizer"\nquality = "balanced"\n'
                 '[run]\npolicy = "idle"\nseconds = 5\ndevice = "gpu"')


def test_file_values_and_kept_defaults(tmp_path):
    plain = parse(None)
    got = parse(write(tmp_path, FULL))
    assert {k: v for k, v in got.items() if v != plain[k]} == {
        "field": "river", "no_scenery": True, "plant": "field", "material": "coarse_rock",
        "motion": "kinematic", "cell": 0.2, "grains": 0, "cameras": "side,ego",
        "res": "320x180", "camera_hz": 10, "quality": "balanced", "policy": "idle",
        "seconds": 5.0, "device": "gpu", "substeps": 4, "show_parked_grains": True}
    assert isinstance(got["seconds"], float)
    assert parse(write(tmp_path, text())) == plain  # an omitted key keeps the default


def test_scenery_option_only_with_a_file(tmp_path):
    ap = parser()
    S.parse_with_config(ap, S.DIG, [])
    assert "--scenery" not in ap.format_help()  # it would change what an abbreviation means
    ap = parser()
    S.parse_with_config(ap, S.DIG, ["--config", write(tmp_path, text())])
    assert "--scenery" in ap.format_help()


def test_no_file_is_the_plain_parse():
    for argv in ([], ["--model", "x", "--dynamics", "physical", "--rocks", "3", "--seconds", "2"]):
        a, b = parser(), parser()
        ns = S.parse_with_config(a, S.DIG, argv)
        assert vars(ns) == vars(b.parse_args(argv))


def test_typed_arguments_win_also_when_equal_to_the_default_or_old(tmp_path, capsys):
    path = write(tmp_path, FULL)
    got = parse(path, "--field", "pit", "--scenery", "--dynamics", "physical", "--rocks", "7",
                "--material", "soil", "--res=640x360", "--quality", "photo", "--sub", "2",
                "--policy", "demo", "--show-parked-rocks", "--cameras", "")
    want = {"field": "pit", "no_scenery": False, "motion": "dynamic", "grains": 7,
            "material": "soil", "res": "640x360", "quality": "camera", "substeps": 2,
            "policy": "demo", "cameras": "", "cell": 0.2}
    assert {k: got[k] for k in want} == want
    err = capsys.readouterr().err
    assert "--dynamics is deprecated" in err and "--rocks is deprecated" in err


@pytest.mark.parametrize("have, typed, result, dropped", [
    ('quality = "fast"', ["--renderer", "raytracer"], ("raytracer", "camera"), "render.quality"),
    ('quality = "camera"', ["--renderer", "raytracer"], ("raytracer", "camera"), None),
    ('renderer = "raytracer"', ["--quality", "fast"], ("rasterizer", "fast"), "render.renderer"),
    ('renderer = "raytracer"', ["--quality", "camera"], ("raytracer", "camera"), None),
    ('renderer = "raytracer"', ["--quality", "photo"], ("raytracer", "camera"), None),
    ('renderer = "rasterizer"', ["--quality", "raytrace"], ("raytracer", "camera"),
     "render.renderer"),
    ('renderer = "raytracer"\nquality = "camera"',
     ["--renderer", "rasterizer", "--quality", "fast"], ("rasterizer", "fast"), None),
])
def test_renderer_and_quality(tmp_path, capsys, have, typed, result, dropped):
    path = write(tmp_path, text(rest=f"[render]\n{have}"))
    got = parse(path, *typed)
    assert (got["renderer"], got["quality"]) == result
    lines = [x for x in capsys.readouterr().err.splitlines() if x.startswith(path)]
    assert [x.split()[1] for x in lines] == ([dropped] if dropped else [])


def test_particle_profile(tmp_path, capsys):
    (tmp_path / "p.json").write_text('{"solver": "mpm", "machines": {"wheel_loader": '
                                     '{"tool": "cut"}}}')
    section = '[method]\nparticles = "p.json"'
    path = write(tmp_path, text(rest=section))
    assert parse(path)["granular_config"] == str(tmp_path / "p.json")  # relative to the file
    assert error(capsys, path, "--granular", "mpm") == (
        '--granular is overridden by method.particles; add --granular-config "" to drop the '
        "profile")
    got = parse(path, "--granular", "mpm", "--granular-config", "")
    assert (got["granular"], got["granular_config"]) == ("mpm", "")
    assert parse(path, "--granular-config", "x.yaml")["granular_config"] == "x.yaml"
    path = write(tmp_path, text(top='args = ["--granular", "mpm"]', rest=section))
    assert error(capsys, path) == ("args: --granular is overridden by method.particles; remove "
                                   "one of them")
    path = write(tmp_path, text(rest='[method]\nparticles = "none.json"'))
    assert error(capsys, path).startswith("method.particles: ")
    (tmp_path / "p.json").write_text("{")
    assert str(tmp_path / "p.json") in error(capsys, write(tmp_path, text(rest=section)))


@pytest.mark.parametrize("budget", [0, 4096])
def test_particle_budget_is_free_unless_the_profile_sets_it(tmp_path, capsys, budget):
    (tmp_path / "p.json").write_text(
        f'{{"solver": "mpm", "budget": {budget}, "machines": {{"wheel_loader": '
        '{"tool": "cut"}}}')
    section = '[method]\nparticles = "p.json"'
    path = write(tmp_path, text(rest=section))
    if budget:
        assert error(capsys, path, "--particle-budget", "64").startswith(
            "--particle-budget is overridden by method.particles")
    else:
        assert parse(path, "--particle-budget", "64")["particle_budget"] == 64
    path = write(tmp_path, text(top='args = ["--particle-budget", "64"]', rest=section))
    if budget:
        assert error(capsys, path).startswith("args: --particle-budget is overridden")
    else:
        assert parse(path)["particle_budget"] == 64


@pytest.mark.parametrize("args, message", [
    ('["--cell", "0.1"]', "--cell has its own key, use method.cell"),
    ('["--scenery"]', "--scenery / --no-scenery has its own key, use world.scenery"),
    ('["-hx"]', "-hx is not allowed in a file"),
    ('["--model", "cad_wl"]', None),
    ('["--machine", "cad_wl"]', "--machine has its own key, use machines[].model"),
    ('["--out", "x"]', "--out cannot be set in a file"),
    ('["--tag", "x"]', "--tag cannot be set in a file"),
    ('["--config", "x"]', "--config cannot be set in a file"),
    ('["--help"]', "--help is not allowed in a file"),
    ('["--nope"]', "unrecognized arguments: --nope"),
    ('["--substeps", "x"]', "argument --substeps: invalid int value: 'x'"),
    ('["--show-parked-rocks"]',
     "--show-parked-rocks is an old name, use --show-parked-grains"),
])
def test_args_list_errors(tmp_path, capsys, args, message):
    got = error(capsys, write(tmp_path, text(top=f"args = {args}")))
    assert got == f"args: {message or '--model is an old name, use --machine'}"


def test_typed_machine_changes_the_script_and_the_checks(tmp_path, capsys):
    path = write(tmp_path, text())
    assert S.script_for(path, ["--machine", "cad_dozer"])[0] == S.SITE
    script, argv = S.script_for(path, ["--model", "cad_dozer", "--tag", "x"])
    assert (script, argv[2:]) == (S.SITE, ["--machine", "cad_dozer", "--tag", "x"])
    assert "--model is deprecated" in capsys.readouterr().err
    assert S.script_for(path, ["--model=cad_wl"]) == (S.DIG, ["--config", path, "--model=cad_wl"])
    assert error(capsys, path, "--machine", "cad_dozer") == (
        "this file starts run_site.py, not run_dig.py (start it with scripts/simulate.py)")
    assert error(capsys, path, "--machine", "cad_x").startswith("--machine 'cad_x': unknown")
    assert error(capsys, path, "--material", "x").startswith("--material 'x': choose from soil")
    with pytest.raises(S.ConfigError, match="--config cannot be combined"):
        S.script_for(path, ["--config", path])
    for typed, option in (("--mod=cad_wl", "--model"), ("--machine-f=x", "--machine-file"),
                          ("--conf=b.toml", "--config")):
        with pytest.raises(S.ConfigError, match=rf"write the option in full \({option}\)"):
            S.script_for(path, [typed])
    with pytest.raises(S.ConfigError, match="--machine and its old name --model given"):
        S.script_for(path, ["--machine", "cad_dozer", "--model", "cad_backhoe"])
    path = write(tmp_path, text(models=("cad_backhoe",), demo="demo = { cycles = 2 }"))
    with pytest.raises(S.ConfigError, match="cad_dozer in layout single_machine; remove it from"):
        S.script_for(path, ["--machine", "cad_dozer"])
    path = write(tmp_path, text("truck_loading", ("cad_truck", "cad_wl")))
    assert S.script_for(path, ["--truck", "cad_truck"])[0] == S.TRUCK
    with pytest.raises(S.ConfigError, match="--machine 'cad_truck' is not a wheel loader"):
        S.script_for(path, ["--machine", "cad_truck"])
    with pytest.raises(S.ConfigError, match="--truck 'cad_wl' is not a dump truck"):
        S.script_for(path, ["--truck", "cad_wl"])


def test_file_errors(monkeypatch, capsys):
    class GenesisException(Exception):
        pass

    def run(config: str, error: Exception, *typed: str) -> str:
        monkeypatch.setattr(sys, "argv", ["run_dig.py", "--config", config, *typed])
        with pytest.raises(SystemExit) as e, S.file_errors(argparse.Namespace(config=config)):
            raise error
        assert e.value.code == 2
        return capsys.readouterr().err

    assert run("a.toml", ValueError("x\n  y")) == "a.toml: x y\n"
    assert run("a.toml", RuntimeError("x"), "--tag", "t") == (
        "a.toml (with the typed arguments): x\n")
    assert run("a.toml", GenesisException()) == "a.toml: GenesisException\n"
    for config, error in (("", ValueError("x")), ("a.toml", KeyError("x"))):  # goes on
        with pytest.raises(type(error)), S.file_errors(argparse.Namespace(config=config)):
            raise error


# ------------------------------------------------------------------------- scripts/simulate.py


def _simulate(*argv: str) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, str(ROOT / "scripts" / "simulate.py"), *argv],
                          capture_output=True, text=True, check=False, cwd=ROOT,
                          env={"PYTHONPATH": str(ROOT / "src")})


def test_simulate_errors_are_one_line_without_a_traceback(tmp_path):
    path = write(tmp_path, text(world='materal = "soil"'))
    r = _simulate(path)
    assert (r.returncode, r.stdout) == (2, "")
    assert r.stderr == f"{path}: unknown key 'materal' in [world] {WORLD_KEYS}\n"
    for argv in ([], ["--tag", "x", path]):
        r = _simulate(*argv)
        assert r.returncode == 2 and "the configuration file comes first" in r.stderr
        assert "Traceback" not in r.stderr
    r = _simulate("--help")
    assert r.returncode == 0 and r.stdout.startswith("usage: simulate.py FILE")
