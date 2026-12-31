"""coaria.sim_config: the reader of the simulator configuration files, its messages, the layout
table and the order default < file < typed argument, on a small parser that is made with the real
option helpers. No NumPy, no simulator (tests/test_sim_config_scripts.py checks the scripts)."""
from __future__ import annotations

import argparse
import hashlib
import os
import re
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

from coaria import sim_config as S
from coaria.cli_compat import (
    add_actuators_option,
    add_renamed_option,
    add_render_options,
    check_renamed,
)
from coaria.core.actuator_table import actuators_table
from coaria.core.naming import LEGACY_MOTION
from coaria.machines import package as P

ROOT = Path(__file__).resolve().parents[1]
SHIPPED = sorted((ROOT / "configs" / "sim").glob("*.toml"))
SCRIPT_OF = {"backhoe": S.SITE, "dozer": S.SITE, "dump_truck": S.SITE, "fleet": S.FLEET,
             "truck_loading": S.TRUCK, "wheel_loader": S.DIG, "free_scene": S.SCENE,
             "firm_soil": S.SITE, "dig_area": S.SITE, "trench_loading": S.SCENE,
             "pit_entry": S.SCENE, "loader_cut": S.SCENE}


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
    add_actuators_option(ap)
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
    assert set(options) == keys | {
        "format", "args", "layout", "name", "model", "demo", "terrain_origin", "terrain_size", "pose",
        "motion", "lidars", "sensor_suite", "joint_converter", "actuators", "x", "y", "radius",
        "height", "top_radius", "length", "soil"}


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

WORLD_KEYS = "(valid: dig_area, dig_ramp, field, layout, material, plant, scenery)"


@pytest.mark.parametrize("content, message", [
    ("x = 1", 'format is required (format = "coaria.sim/0.1")'),
    ('format = "coaria.sim/0.9"',
     "format 'coaria.sim/0.9' is not supported (supported: coaria.sim/0.1)"),
    (text(world='materal = "soil"'), f"unknown key 'materal' in [world] {WORLD_KEYS}"),
    (text(top="spawn = 1"), ("unknown key 'spawn' at the top level (valid: args, format, "
                            "lidar, machine_files, machines, method, render, run, world)")),
    (text(demo="pose = { x = 1.0 }"),
     "unknown key 'pose' in machines[0] (valid: actuators, demo, model, name)"),
    (text(demo="demo = { turns = 1 }"),
     "unknown key 'turns' in machines[0].demo (valid: cycles, passes)"),
    (text(rest="[[piles]]\nx = 1.0"), ("unknown key 'piles' at the top level (valid: args, format, "
                                     "lidar, machine_files, machines, method, render, run, world)")),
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
     "world.layout is required (single_machine, truck_loading, fleet, free)"),
    (text(layout="yard"), ('world.layout = "yard": choose from single_machine, truck_loading, '
                          "fleet, free")),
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


def free(machine="pose = { x = 0, y = 1.5 }", **kw) -> str:
    return text("free", **{"models": ("cad_wl",), "demo": machine, **kw})


PILE = '[[piles]]\nname = "p"\nx = 5\ny = 0\nradius = 2\nheight = 1'


@pytest.mark.parametrize("content, message", [
    (free(""), "machines[0].pose is required"),
    (free("pose = [0, 1]"), "machines[0].pose must be a table (got [0, 1])"),
    (free("pose = { x = 0 }"), "machines[0].pose.y is required"),
    (free('pose = { x = "0", y = 0 }'), 'machines[0].pose.x must be a number (got "0")'),
    (free("pose = { x = 0, y = inf }"), "machines[0].pose.y must be a number (got Infinity)"),
    (free("pose = { x = 0, y = 0, yaw = 1 }"),
     "unknown key 'yaw' in machines[0].pose (valid: x, y, yaw_deg)"),
    (free("demo = { passes = 1 }"),
     "unknown key 'demo' in machines[0] (valid: actuators, joint_converter, lidars, model, motion, name, pose, sensor_suite)"),
    (free('pose = { x = 0, y = 0 }\nlidars = "roof"'),
     'machines[0].lidars must be a list of names (got "roof")'),
    (free("pose = { x = 0, y = 0 }\nsensor_suite = 1"),
     "machines[0].sensor_suite must be a string (got 1)"),
    (free("pose = { x = 0, y = 0 }\njoint_converter = 1"),
     "machines[0].joint_converter must be a string (got 1)"),
    (free(rest="[lidar]\nhz = 0"), "lidar.hz must be at least 1 (got 0)"),
    (free('pose = { x = 0, y = 0 }\nmotion = "physical"'),
     'machines[0].motion = "physical": choose from kinematic, dynamic'),
    (free(world="terrain_size = [40.0, 0]"),
     "world.terrain_size must be [length x, length y] in m (got [40.0, 0])"),
    (free(world="terrain_origin = 3"), "world.terrain_origin must be [x, y] in m (got 3)"),
    (free(world="terain_size = 3"), ("unknown key 'terain_size' in [world] (valid: dig_area, dig_ramp, field, layout, "
                                    "material, plant, scenery, terrain_origin, terrain_size)")),
    (free(rest="[piles]\nx = 1"), "piles must be written as [[piles]] tables"),
    (free(rest="[[piles]]\nx = 1"), "piles[0].name is required"),
    (free(rest='[[piles]]\nname = "a b"'),
     'piles[0].name must have only letters, digits and _ (got "a b")'),
    (free(rest='[[piles]]\nname = "p"\nx = 1'), "piles[0].y is required"),
    (free(rest=PILE.replace("height = 1", "height = 0")),
     "piles[0].height must be greater than 0 (got 0)"),
    (free(rest=PILE + "\nlength = -1"), "piles[0].length must be at least 0 (got -1)"),
    (free(rest=PILE + "\nslope = 1"), ("unknown key 'slope' in piles[0] (valid: height, length, "
                                       "name, radius, soil, top_radius, x, y)")),
    (free(rest=PILE + "\n" + PILE), "piles: name 'p' is used twice"),
    (free(models=("cad_x",)), ("machines[0].model 'cad_x': unknown machine (built in: cad_wl, "
                              "cad_backhoe, cad_backhoe20, cad_dozer, cad_truck; packages: none)")),
    (free(world='plant = "cad"'), "world.plant is not used in layout free"),
    (free(rest='[method]\nparticles = "p.yaml"'), "method.particles is not used in layout free"),
    (free(rest='[run]\ndevice = "gpu"'), "run.device is not used in layout free"),
])
def test_free_layout_messages(tmp_path, content, message):
    path = write(tmp_path, content)
    with pytest.raises(S.ConfigError) as e:
        S.script_for(path, [])
    assert str(e.value) == f"{path}: {message}"


@pytest.mark.parametrize("option", ["--machine", "--model", "--truck"])
def test_free_layout_refuses_a_typed_machine(tmp_path, option):
    path = write(tmp_path, free())
    with pytest.raises(S.ConfigError, match="is not used in layout free; its machines come"):
        S.script_for(path, [option, "cad_wl"])


def test_free_layout_keeps_what_the_file_sets(tmp_path):
    path = write(tmp_path, free('pose = { x = 0, y = 1.5, yaw_deg = -90 }\nmotion = "kinematic"',
                                world="terrain_origin = [-5, 0]", rest=PILE))
    assert S.script_for(path, ["--tag", "a"]) == (S.SCENE, ["--config", path, "--tag", "a"])
    sim = S.read(path)
    assert sim.machines == ({"name": "m0", "model": "cad_wl", "demo": {}, "motion": "kinematic",
                             "pose": {"x": 0.0, "y": 1.5, "yaw_deg": -90.0}},)
    assert sim.scene == {"terrain_origin": [-5.0, 0.0], "piles": [
        {"name": "p", "x": 5.0, "y": 0.0, "radius": 2.0, "height": 1.0}]}


def test_sensors_of_a_machine_in_a_file(tmp_path):
    path = write(tmp_path, free('pose = { x = 0, y = 0 }\nlidars = ["roof", "rear"]\n'
                                'sensor_suite = "own.yaml"', rest='[lidar]\nobjects = "all"'))
    m = S.read(path).machines[0]
    assert m["lidars"] == ["roof", "rear"] and m["sensor_suite"] == str(tmp_path / "own.yaml")
    path = write(tmp_path, free('pose = { x = 0, y = 0 }\nsensor_suite = "cad_wl_basic/0.1"'))
    assert S.read(path).machines[0]["sensor_suite"] == "cad_wl_basic/0.1"
    for spec, want in (("own.py:Drive", f"{tmp_path / 'own.py'}:Drive"), ("my.mod:F", "my.mod:F"),
                       ("identity", "identity")):
        path = write(tmp_path, free(f'pose = {{ x = 0, y = 0 }}\njoint_converter = "{spec}"'))
        assert S.read(path).machines[0]["joint_converter"] == want
    with pytest.raises(S.ConfigError, match="lidar.objects is not used for cad_wl"):
        S.script_for(write(tmp_path, text(rest='[lidar]\nobjects = "all"')), [])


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


# ------------------------------------------------------------------------- the written settings


def save(out: Path, path: str | None, *argv: str) -> tuple[dict, dict]:
    """(options, report entry) of a parse whose settings are written into `out`."""
    ap = parser()
    ns = S.parse_with_config(ap, S.DIG, [*(["--config", path] if path else []), *argv])
    check_renamed(ap, ns)
    P.apply_machine_files(ap, ns)
    out.mkdir(parents=True, exist_ok=True)
    entry = S.save_config(ap, ns, out)
    return {k: v for k, v in vars(ns).items()
            if k not in ("config", "out", "tag", "_coaria_old_spellings")}, entry


def again(out: Path, *argv: str) -> dict:
    got = parse(str(out / S.CONFIG_NAME), *argv)
    return {k: v for k, v in got.items() if k not in ("out", "tag")}


def written(out: Path) -> dict:
    return tomllib.loads((out / S.CONFIG_NAME).read_text(encoding="utf-8"))


def test_written_file_has_only_what_was_set(tmp_path):
    want, entry = save(tmp_path / "o", None, "--out", "x", "--tag", "y")
    assert written(tmp_path / "o") == entry["settings"] == {
        "format": S.FORMAT, "world": {"layout": "single_machine", "material": "soil"},
        "machines": [{"name": "wheel_loader", "model": "cad_wl"}], "method": {"motion": "dynamic"}}
    assert {k: v for k, v in entry.items() if k != "settings"} == {
        "file": None, "sha256": None, "particles_sha256": None}
    assert again(tmp_path / "o") == want
    assert again(tmp_path / "o", "--policy", "idle") == {**want, "policy": "idle"}


def test_written_file_repeats_file_and_typed_values(tmp_path, capsys):
    path = write(tmp_path, FULL)
    typed = ["--dynamics", "physical", "--rocks", "7", "--scenery", "--res", "800x600",
             "--sub", "3", "--cameras", "side,,chase", "--viewer", "--cell", "0"]
    want, entry = save(tmp_path / "o", path, *typed)
    capsys.readouterr()
    got = entry["settings"]
    assert got == written(tmp_path / "o") == {
        "format": S.FORMAT, "args": ["--substeps", "3", "--show-parked-grains", "--viewer"],
        "world": {"layout": "single_machine", "field": "river", "scenery": True, "plant": "field",
                  "material": "coarse_rock"},
        "machines": [{"name": "m0", "model": "cad_wl"}],
        "method": {"motion": "dynamic", "grains": 7},
        "render": {"cameras": ["side", "chase"], "resolution": [800, 600], "camera_hz": 10,
                   "renderer": "rasterizer", "quality": "balanced"},
        "run": {"policy": "idle", "seconds": 5.0, "device": "gpu"}}
    assert again(tmp_path / "o") == {**want, "cameras": "side,chase", "cell": None}
    assert capsys.readouterr().err == ""  # no old name is left
    assert entry["file"] == path
    assert entry["sha256"] == hashlib.sha256(Path(path).read_bytes()).hexdigest()


@pytest.mark.parametrize("have, typed, want", [
    ('quality = "fast"', ["--renderer", "raytracer"], {"renderer": "raytracer"}),
    ('renderer = "raytracer"', ["--quality", "fast"], {"quality": "fast"}),
    ('renderer = "rasterizer"', ["--quality", "raytrace"],
     {"renderer": "raytracer", "quality": "camera"}),
    ('renderer = "raytracer"', ["--quality", "photo"],
     {"renderer": "raytracer", "quality": "camera"}),
])
def test_written_renderer_and_quality(tmp_path, have, typed, want):
    path = write(tmp_path, text(rest=f"[render]\n{have}"))
    args, entry = save(tmp_path / "o", path, *typed)
    assert entry["settings"]["render"] == want
    assert again(tmp_path / "o") == args


@pytest.mark.parametrize("folder", ["plain", 'a "b" \\c', "地形 #1", "tab\tnl\ndel\x7f"])
def test_written_paths_and_strings(tmp_path, monkeypatch, folder):
    d = tmp_path / folder
    d.mkdir()
    (d / "p.json").write_text('{"solver": "mpm", "machines": {"wheel_loader": {"tool": "cut"}}}')
    (tmp_path / "sub").mkdir()
    monkeypatch.chdir(tmp_path / "sub")
    args, entry = save(tmp_path / "o" / "x", None, "--granular-config", f"../{folder}/p.json",
                       "--granular", "mpm", "--particle-budget", "64")
    assert entry["settings"]["method"]["particles"] == str(d / "p.json")
    assert entry["particles_sha256"] == hashlib.sha256((d / "p.json").read_bytes()).hexdigest()
    # the profile overrides --granular, but it has no budget
    assert entry["settings"]["args"] == ["--particle-budget", "64"]
    monkeypatch.chdir(tmp_path)
    assert again(tmp_path / "o" / "x") == {**args, "granular_config": str(d / "p.json"),
                                           "granular": "t0"}
    path = write(tmp_path, text(rest=f"[method]\nparticles = {S._toml_value(folder + '/p.json')}"))
    _, entry = save(tmp_path / "o" / "y", path)  # a path of the input file
    assert again(tmp_path / "o" / "y")["granular_config"] == str(d / "p.json")
    _, entry = save(tmp_path / "o" / "z", path, "--granular-config", "", "--granular", "mpm")
    assert entry["settings"]["args"] == ["--granular", "mpm"]
    assert "particles" not in entry["settings"]["method"] and entry["particles_sha256"] is None


@pytest.mark.parametrize("argv", [["--seconds", "inf"], ["--grains", "-1"], ["--res", "0x0"],
                                  ["--granular-config", "\udcff.json"]])
def test_value_that_a_file_cannot_hold_is_left_out(tmp_path, monkeypatch, capsys, argv):
    monkeypatch.setattr(S, "_load_profile", lambda path: None)
    monkeypatch.chdir(tmp_path)
    Path("\udcff.json").touch()
    _, entry = save(tmp_path / "o", None, *argv)
    err = capsys.readouterr().err
    assert err.startswith("config.toml: ") and err.endswith("; it is left out\n"), err
    assert err.count("\n") == 1
    assert S.read(str(tmp_path / "o" / S.CONFIG_NAME)).values.keys() == {
        k for k in S.KEYS if k.name in ("material", "motion")}
    assert set(entry["settings"]) == {"format", "world", "machines", "method"}


def test_profile_that_cannot_be_read_again_is_left_out(tmp_path, capsys):
    (tmp_path / "bad.json").write_text("")
    os.mkfifo(tmp_path / "pipe")  # as /dev/stdin or <(...): the script has read it already
    for name in "bad.json", "pipe", "gone.json":
        _, entry = save(tmp_path / "o", None, "--granular", "mpm", "--granular-config",
                        str(tmp_path / name))
        err = capsys.readouterr().err
        assert err.startswith("config.toml: method.particles: ") and err.count("\n") == 1, err
        assert name in err and err.endswith("; it is left out\n"), err
        assert entry["settings"] == written(tmp_path / "o")
        assert entry["settings"]["method"] == {"motion": "dynamic"}
        assert entry["settings"]["args"] == ["--granular", "mpm"]
        assert entry["particles_sha256"] is None


def test_link_in_the_output_folder_is_replaced(tmp_path):
    (tmp_path / "mine.toml").write_text("mine")
    (tmp_path / "o").mkdir()
    (tmp_path / "o" / S.CONFIG_NAME).symlink_to(tmp_path / "mine.toml")
    _, entry = save(tmp_path / "o", None)
    assert (tmp_path / "mine.toml").read_text() == "mine"
    assert written(tmp_path / "o") == entry["settings"]


def test_input_file_in_the_output_folder_is_refused(tmp_path, monkeypatch, capsys):
    out = tmp_path / "o"
    save(out, None)
    save(out, None, "--seconds", "3")  # a normal run overwrites, as for the other results
    before = (out / S.CONFIG_NAME).read_bytes()
    assert b"seconds = 3.0" in before
    (tmp_path / "folder").symlink_to(out)
    (tmp_path / "link.toml").symlink_to(out / S.CONFIG_NAME)
    (out / "mine.toml").write_text(text())
    (tmp_path / "mine_link.toml").symlink_to(out / "mine.toml")
    monkeypatch.chdir(out)
    for path in (str(out / S.CONFIG_NAME), S.CONFIG_NAME, "../o/config.toml",
                 str(tmp_path / "folder" / S.CONFIG_NAME), "../link.toml", "mine.toml",
                 "../mine_link.toml"):
        for to in (out, tmp_path / "folder", Path("../o")):
            with pytest.raises(SystemExit) as e:
                save(to, path)
            err = capsys.readouterr().err
            assert e.value.code == 2 and err.count("\n") == 1, err
            assert err.startswith(f"{path}: this file is in the output folder {to}, "), err
            assert "--tag" in err
    assert (out / S.CONFIG_NAME).read_bytes() == before
    save(out / "sub", S.CONFIG_NAME)  # a folder below is another folder
    _, entry = save(tmp_path / "p", S.CONFIG_NAME)
    assert entry["file"] == S.CONFIG_NAME  # as typed, without the folders above it
    source = write(tmp_path, text())  # config.toml of the output folder is a link to the input
    (tmp_path / "q").mkdir()
    (tmp_path / "q" / S.CONFIG_NAME).symlink_to(source)
    with pytest.raises(SystemExit):
        save(tmp_path / "q", source)
    assert Path(source).read_text() == text()


def test_write_error_goes_on(tmp_path):
    (tmp_path / "o" / S.CONFIG_NAME).mkdir(parents=True)  # as np.save and write_text do
    with pytest.raises(OSError):
        save(tmp_path / "o", None)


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


# ---------------------------------------------------------------- response to the commands


LAG = 'actuators = { channels = { default = { deadtime_s = 0.1 } } }'


def lag(*argv) -> dict:
    return actuators_table(parse(*argv)["actuators"])


def test_actuators_of_the_file_and_typed(tmp_path, capsys):
    want = {"model": "per_joint", "channels": {"default": {"deadtime_s": 0.1}}}
    path = write(tmp_path, text(demo=LAG))
    assert parse(None)["actuators"] is None
    assert parse(write(tmp_path, text()))["actuators"] is None
    write(tmp_path, text(demo=LAG))
    assert lag(path) == want
    assert lag(path, "--actuators", "none") == {"model": "none"}  # typed wins
    assert lag(path, "--actuators", "0,0.3")["channels"] == {"default": {"tau_s": 0.3}}
    write(tmp_path, text(demo='actuators = { channels = { boom = { dead = 1 } } }'))
    assert error(capsys, path).startswith(
        "machines[0].actuators.channels.boom: unknown key 'dead'")
    write(tmp_path, text(top='args = ["--actuators", "none"]'))
    assert "use machines[].actuators" in error(capsys, path)


def test_actuators_by_layout(tmp_path):
    def models(content):
        return S._resolve(S.read(write(tmp_path, content)), None, None)[1]
    names = "\n".join(f'[[machines]]\nname = "{n}"\nmodel = "{m}"' + (f"\n{LAG}" if "a" in n[-1]
                      else "") for n, m in S.FLEET_MACHINES.items())
    fleet = f'format = "{S.FORMAT}"\n[world]\nlayout = "fleet"\n{names}\n'
    assert list(models(fleet)["actuators"]) == ["truck_a"]
    loading = text("truck_loading", ("cad_wl", "cad_truck"), demo=LAG)
    assert models(loading)["actuators"].model == "per_joint"
    with pytest.raises(ValueError, match=r"machines\[0\].actuators is not used: the truck stands"):
        models(text("truck_loading", ("cad_truck", "cad_wl"), demo=LAG))


def test_written_actuators(tmp_path):
    def machines(path, *argv):
        ap = parser()
        args = S.parse_with_config(ap, S.DIG, [*(["--config", path] if path else []), *argv])
        out = tmp_path / "out"
        out.mkdir(exist_ok=True)
        S.save_config(ap, args, out)
        S.read(str(out / S.CONFIG_NAME))  # valid
        return tomllib.loads((out / S.CONFIG_NAME).read_text())["machines"]
    path = write(tmp_path, text(demo='actuators = { model = "own.py:A", channels = { "a b" = '
                                     '{ tau_s = 0.2 } }, params = { k = [1, "x"] } }'))
    assert machines(path)[0]["actuators"] == {
        "model": f"{tmp_path / 'own.py'}:A", "channels": {"a b": {"tau_s": 0.2}},
        "params": {"k": [1, "x"]}}
    assert machines(path, "--actuators", "none")[0]["actuators"] == {"model": "none"}
    assert "actuators" not in machines(None)[0]
