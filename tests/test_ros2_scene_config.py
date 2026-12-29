"""Configuration and command line of the scene bridge (no ROS needed)."""
from pathlib import Path

import pytest

from coaria.adapters.ros2.config import BridgeMode
from coaria.adapters.ros2.scene_config import (
    SceneBridgeConfig,
    bridge_config,
    check_names,
    describe,
    make_scene,
    parse_args,
    scene_from_args,
)
from coaria.core.interfaces import SceneBackend

FREE = str(Path(__file__).parents[1] / "configs/sim/free_scene.toml")
NAMES = ["loader_1", "digger_1", "digger_2", "dozer_1"]


def test_the_file_gives_the_machines_and_typed_arguments_win():
    a = parse_args(["--config", FREE, "--mode", "ros2_lockstep", "--grains", "20"])
    assert [m["name"] for m in a.machines] == NAMES and len(a.piles) == 2
    assert (a.motion, a.cell, a.grains, a.material) == ("dynamic", 0.2, 20, "crushed_stone")
    assert parse_args(["--config", FREE, "--motion", "kinematic"]).motion == "kinematic"
    assert bridge_config(a).mode is BridgeMode.LOCKSTEP
    # what only scripts/run_scene.py uses is named, not refused
    assert a.skipped == ["world.field", "render.cameras", "run.policy"]


def with_sensors(tmp_path) -> str:
    text = Path(FREE).read_text(encoding="utf-8")
    text = text.replace('name  = "digger_1"\n', 'name  = "digger_1"\nlidars = ["roof"]\n', 1)
    p = tmp_path / "sensors.toml"
    p.write_text(text + "\n[lidar]\nhz = 5\nobjects = \"all\"\n", encoding="utf-8")
    assert 'lidars = ["roof"]' in text
    return str(p)


def test_sensors_of_the_file_and_the_command_line(tmp_path, capsys):
    a = parse_args(["--config", with_sensors(tmp_path), "--cameras", "ego_digger_2,ego_loader_1"])
    assert [m.get("lidars") or () for m in a.machines] == [(), ["roof"], (), ()]
    assert (a.lidar_hz, a.lidar_objects) == (5, "all")
    assert a.cameras == ("ego_digger_2", "ego_loader_1") and a.camera_res == (640, 360)
    assert not {"world.field", "render.cameras"} & set(a.skipped)
    for bad in ("overview", "ego_other"):  # only cameras on the machines
        with pytest.raises(SystemExit) as e:
            parse_args(["--config", FREE, "--cameras", bad])
        assert e.value.code == 2 and f"--cameras: {bad}: choose from" in capsys.readouterr().err


def test_mock_has_no_sensors(tmp_path):
    a = parse_args(["--config", with_sensors(tmp_path), "--backend", "mock"])
    assert "the mock has no sensors" in describe(a, scene_from_args(a))


def test_mock_scene_has_the_machines_of_the_file():
    a = parse_args(["--config", FREE, "--backend", "mock"])
    scene = scene_from_args(a)
    assert isinstance(scene, SceneBackend) and list(scene.machines) == NAMES
    lines = describe(a, scene)
    assert "render.cameras" in lines[0]
    assert "/loader_1: cad_wl schema=cad_wl_joints/0.1" in lines


def test_scene_of_the_models(tmp_path, monkeypatch):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    if not all(CAD_MODELS[m].available() for m in ("cad_wl", "cad_backhoe", "cad_dozer")):
        pytest.skip("assets/models not present")
    monkeypatch.chdir(tmp_path)  # its outputs folder
    scene = scene_from_args(parse_args(["--config", FREE, "--motion", "kinematic", "--grains",
                                        "0"]))
    assert list(scene.machines) == NAMES
    assert {m.motion for m in scene.machines.values()} == {"kinematic"}
    assert scene.cfg.terrain_size == (40.0, 30.0) and not scene.cfg.cameras
    assert scene.cfg.machines[2].pose == pytest.approx((11.0, 2.5, 3.14159265))


def test_other_layouts_are_refused(capsys):
    for name in ("wheel_loader", "fleet"):
        with pytest.raises(SystemExit) as e:
            parse_args(["--config", FREE.replace("free_scene", name)])
        assert e.value.code == 2
        assert "the scene bridge needs layout free" in capsys.readouterr().err


@pytest.mark.parametrize(("name", "why"), [("sim", "namespace of the scene"),
                                           ("a__b", "ROS namespace"), ("a_", "ROS namespace")])
def test_names_that_ros_or_the_scene_cannot_use(name, why):
    with pytest.raises(ValueError, match=why):
        make_scene("mock", [{"name": name, "model": "m"}])


def test_invalid_settings():
    with pytest.raises(ValueError, match="no machine"):
        check_names(())
    with pytest.raises(ValueError, match="unknown backend"):
        make_scene("x", [{"name": "a", "model": "m"}])
    for kw in ({"real_time_factor": 0}, {"lockstep_queue": 0}, {"status_period_s": 0}):
        with pytest.raises(ValueError, match="must be"):
            SceneBridgeConfig(**kw)


def test_options_of_the_images_and_the_topics(tmp_path):
    pytest.importorskip("numpy")
    a = parse_args(["--config", FREE, "--cameras", "ego_digger_1,ego_loader_1", "--depth-cameras",
                    "ego_digger_1", "--camera-transport", "jpeg", "--camera-quality", "60",
                    "--device", "gpu", "--seed", "3", "--topic-map", "x.yaml", "--topic-map",
                    "y.yaml"])
    assert a.depth_cameras == ("ego_digger_1",) and (a.device, a.seed) == ("gpu", 3)
    c = bridge_config(a)
    assert (c.transport.transport, c.transport.quality) == ("jpeg", 60)
    assert c.topic_maps == ("x.yaml", "y.yaml")
    assert bridge_config(parse_args(["--config", FREE])).transport is None


@pytest.mark.parametrize(("args", "why"), [
    (["--viewer", "--backend", "mock"], "needs the Genesis backend"),
    (["--viewer", "--cameras", "ego_loader_1"], "not supported together with cameras"),
    (["--camera-transport", "jpeg"], "need --cameras"),
    (["--camera-transport", "h264", "--cameras", "ego_loader_1", "--camera-res", "101x64"],
     "even camera_res"),
    (["--camera-gop-s", "2", "--cameras", "ego_loader_1"], "h264 / hevc")])
def test_options_that_do_not_fit_together(args, why):
    pytest.importorskip("numpy")
    with pytest.raises(ValueError, match=why):
        bridge_config(parse_args(["--config", FREE, *args]))


def test_options_refused_by_the_parser(capsys):
    for args, why in ((["--depth-cameras", "ego_loader_1"], "not among --cameras"),
                      (["--joint-converter", "identity"], "MACHINE=SPEC"),
                      (["--joint-converter", "a=identity", "--joint-converter", "a=package"],
                       "once per machine")):
        with pytest.raises(SystemExit) as e:
            parse_args(["--config", FREE, *args])
        assert e.value.code == 2 and why in capsys.readouterr().err


def test_converters_of_the_file_and_the_command_line(tmp_path, monkeypatch):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    if not all(CAD_MODELS[m].available() for m in ("cad_wl", "cad_backhoe", "cad_dozer")):
        pytest.skip("assets/models not present")
    text = Path(FREE).read_text(encoding="utf-8")
    for n in ("loader_1", "digger_1"):
        text = text.replace(f'name  = "{n}"\n', f'name  = "{n}"\njoint_converter = "identity"\n', 1)
    p = tmp_path / "converters.toml"
    p.write_text(text, encoding="utf-8")
    monkeypatch.chdir(tmp_path)
    a = parse_args(["--config", str(p), "--motion", "kinematic", "--joint-converter",
                    "loader_1=sample_wl_drive"])
    scene = scene_from_args(a)
    assert isinstance(scene, SceneBackend)
    ids = {n: m.schema.id for n, m in scene.machines.items()}
    assert ids["digger_1"] == ids["digger_2"] == "cad_backhoe_joints/0.1"
    assert ids["loader_1"] not in ("cad_wl_joints/0.1", "")  # the typed one wins
    lines = "\n".join(describe(a, scene))
    assert f"schema={ids['loader_1']} (converter)" in lines
    with pytest.raises(ValueError, match="unknown machine nobody"):
        scene_from_args(parse_args(["--config", FREE, "--motion", "kinematic",
                                    "--joint-converter", "nobody=identity"]))
    with pytest.raises(ValueError, match="needs the Genesis backend"):
        scene_from_args(parse_args(["--config", str(p), "--backend", "mock"]))


def test_viewer_draws_in_the_step(monkeypatch):
    from coaria.adapters.ros2 import scene_config
    seen = {}
    monkeypatch.setattr(scene_config, "make_scene", lambda *a, **k: seen.update(k))
    for args, mode in (([], "deferred"), (["--viewer"], "sync")):
        scene_from_args(parse_args(["--config", FREE, *args]))
        assert (seen["render_mode"], seen["show_viewer"]) == (mode, bool(args))


def test_options_reach_the_scene(monkeypatch):
    from coaria.adapters.ros2 import scene_config
    seen = {}
    monkeypatch.setattr(scene_config, "make_scene", lambda *a, **k: seen.update(k))
    cams = ("ego_digger_1", "ego_loader_1")
    scene_from_args(parse_args(["--config", FREE, "--device", "gpu", "--seed", "3", "--cameras",
                                ",".join(cams), "--depth-cameras", cams[0]]))
    assert (seen["device"], seen["seed"]) == ("gpu", 3)
    assert (seen["cameras"], seen["depth_cameras"]) == (cams, cams[:1])


def test_viewer_shows_the_background_of_the_file(tmp_path):
    p = tmp_path / "river.toml"
    text = Path(FREE).read_text(encoding="utf-8")
    p.write_text(text.replace('"pit" ', '"river"\nscenery = false ', 1),
                 encoding="utf-8")
    for args, used in (([], False), (["--viewer"], True), (["--cameras", "ego_loader_1"], True)):
        a = parse_args(["--config", str(p), *args])
        assert (a.field == "river", a.no_scenery) == (used, used)
        assert ("world.field" in a.skipped) is not used


def test_actuators_of_the_file_and_the_command_line(tmp_path):
    text = Path(FREE).read_text(encoding="utf-8").replace(
        'name  = "digger_1"\n', 'name  = "digger_1"\nactuators = { channels = { swing = '
        '{ tau_s = 0.2 } } }\n', 1)
    p = tmp_path / "lag.toml"
    p.write_text(text, encoding="utf-8")
    a = parse_args(["--config", str(p)])
    assert a.actuators is None
    assert [m["name"] for m in a.machines if "actuators" in m] == ["digger_1"]
    typed = parse_args(["--config", str(p), "--actuators", "0.1,0"])
    assert typed.actuators.channels["default"].deadtime_s == 0.1
    lines = describe(parse_args(["--config", str(p), "--backend", "mock"]),
                     scene_from_args(parse_args(["--config", str(p), "--backend", "mock"])))
    assert not any("actuators" in x for x in lines)  # the mock follows no model
