"""Machine packages: manifest validation, discovery, the registry fallbacks and the
sample package examples/machine_package/sample_excavator (kinematic CPU run, control I/O).

The manifest tests need only the standard library; the machine tests need NumPy / trimesh
(the sample's meshes), the Genesis test Genesis on the host CPU (skipped otherwise)."""
import shutil
from pathlib import Path

import pytest

from coaria.machines import package as P

ROOT = Path(__file__).resolve().parents[1]
SAMPLE = ROOT / "examples" / "machine_package" / "sample_excavator"
NAME = "sample_excavator"


@pytest.fixture
def sample_path(monkeypatch):
    monkeypatch.setenv(P.ENV_VAR, str(SAMPLE.parent))
    return SAMPLE


def _copy(tmp_path, name="pkg", edit=None) -> Path:
    """A copy of the sample package with its manifest edited (`edit(text) -> text`)."""
    d = tmp_path / name
    shutil.copytree(SAMPLE, d, ignore=shutil.ignore_patterns("__pycache__"))
    m = d / P.MANIFEST
    if edit is not None:
        m.write_text(edit(m.read_text()))
    return d


# ------------------------------------------------------------------ manifest
def test_sample_manifest_loads_with_every_section():
    pkg = P.load_package(SAMPLE)
    assert (pkg.name, pkg.kind) == (NAME, "excavator")
    assert pkg.urdf == SAMPLE / "urdf" / "sample_excavator.urdf"
    assert list(pkg.joints) == ["swing", "boom", "arm", "bucket"]
    assert pkg.tool["edge_xz"] == (-0.25, -0.62) and pkg.tool["mode"] == "drive"
    assert set(pkg.cameras) == {"ego"} and set(pkg.lidars) == {"roof"}
    assert pkg.dynamic["joint_torque"]["boom"] == 20000.0
    assert pkg.converter.endswith("control/sample_converter.py:make_converter")
    assert pkg.suite_ids() == {"sample_excavator_basic":
                               SAMPLE / "control" / "sample_excavator_basic.yaml"}
    assert P.load_package(SAMPLE / P.MANIFEST) == pkg  # manifest path or directory


@pytest.mark.parametrize("old, new, msg", [
    ('kind = "excavator"', 'kind = "wheel_loader"', "joints.steer is required"),
    ('kind = "excavator"', 'kind = "dump_truck"', "joints.vessel is required"),
    ('kind = "excavator"', 'kind = "crane"', 'its own mechanism is kind "custom"'),
    ('kind = "excavator"', 'kind = "custom"', 'kind "custom" needs format = 2'),
    ('name = "sample_excavator"', 'name = "cad_mine"', "must not start with"),
    ('name = "sample_excavator"', 'name = "local_x"', "must not start with"),
    ('name = "sample_excavator"', 'name = "Big-One"', "must use a-z"),
    ("format = 1", "format = 3", "format must be 1 or 2"),
    ('urdf = "urdf/sample_excavator.urdf"', 'urdf = "urdf/missing.urdf"', "not found"),
    ('swing = 0.7', 'swing = -0.7', "joint_speed.swing must be > 0"),
    ('swing = 0.7', 'swing = "fast"', "must be a finite number"),
    ('bucket = "bucket_joint"', '', "joints.bucket is required"),
    ('edge_xz = [-0.25, -0.62]', 'edge_xz = [-0.25]', "tool.edge_xz must be a list of 2"),
    ('mode = "drive"', 'mode = "push"', "for dozer blades"),
    ('body_link = "swing_link"', '', "travel.body_link is required"),
    ('vfov_deg = 72.0', 'vfov_deg = 200.0', "vfov_deg must be in"),
    ("[demo]", "[demo]\ncolour = 1", "unknown key(s) ['colour'] in [demo]"),
    ("[tool]", "[tool]\nedge = 1", "unknown key(s) ['edge'] in [tool]"),
    ('suites = ["control/sample_excavator_basic.yaml"]', 'suites = ["control/none.yaml"]',
     "not found"),
    ('converter = "control/sample_converter.py:make_converter"',
     'converter = "control/sample_converter.py"', "<file>.py:<factory>"),
])
def test_manifest_errors_name_the_file_and_the_key(tmp_path, old, new, msg):
    d = _copy(tmp_path, edit=lambda t: t.replace(old, new, 1))
    with pytest.raises(P.PackageError, match=None) as e:
        P.load_package(d)
    assert msg in str(e.value)
    assert str(d / P.MANIFEST) in str(e.value)


def test_invalid_toml_and_missing_manifest(tmp_path):
    d = _copy(tmp_path, edit=lambda t: t + "\n[[[")
    with pytest.raises(P.PackageError, match="invalid TOML"):
        P.load_package(d)
    with pytest.raises(P.PackageError, match="manifest not found"):
        P.load_package(tmp_path / "nothing")


# ------------------------------------------------------------------ discovery
def test_no_path_means_no_package_and_nothing_is_read(monkeypatch):
    monkeypatch.delenv(P.ENV_VAR, raising=False)
    assert P.find(NAME) is None and P.find("cad_backhoe") is None


def test_path_entries_parent_package_dir_and_manifest(monkeypatch, tmp_path):
    monkeypatch.setenv(P.ENV_VAR, str(SAMPLE.parent))  # every sample package
    assert set(P.packages()) == {NAME, "sample_wheel_loader", "sample_dump_truck",
                                 "sample_mucking_loader"}
    for value in (str(SAMPLE), str(SAMPLE / P.MANIFEST)):
        monkeypatch.setenv(P.ENV_VAR, value)
        assert set(P.packages()) == {NAME}
    monkeypatch.setenv(P.ENV_VAR, str(tmp_path / "missing"))
    with pytest.raises(P.PackageError, match="not a directory"):
        P.packages()


def test_name_clash_between_packages_is_an_error(monkeypatch, tmp_path):
    _copy(tmp_path, "a")
    _copy(tmp_path, "b")
    monkeypatch.setenv(P.ENV_VAR, str(tmp_path))
    with pytest.raises(P.PackageError, match="already used by"):
        P.packages()


def test_built_in_model_names_are_refused(monkeypatch, tmp_path):
    d = _copy(tmp_path, edit=lambda t: t.replace('name = "sample_excavator"', 'name = "cad_wl"'))
    monkeypatch.setenv(P.ENV_VAR, str(d))
    with pytest.raises(P.PackageError, match="must not start with"):
        P.packages()


def test_add_machine_file_prepends_to_the_environment(monkeypatch, tmp_path):
    other = _copy(tmp_path, edit=lambda t: t.replace('name = "sample_excavator"',
                                                     'name = "other_excavator"'))
    monkeypatch.setenv(P.ENV_VAR, str(other))
    pkg = P.add_machine_file(SAMPLE)
    import os
    entries = os.environ[P.ENV_VAR].split(os.pathsep)
    assert entries == [str(pkg.manifest), str(other)]  # children inherit it
    assert set(P.packages()) == {NAME, "other_excavator"}


# ------------------------------------------------------------------ registry fallbacks
np = pytest.importorskip("numpy")


def test_site_spec_mounts_and_tables(sample_path):
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_site import granular_scenes, is_pool_machine, particle_budget
    from coaria.backends.site_joint import drive_layout, is_joint_site_machine, site_joint_schema
    from coaria.backends.site_physical import crawler_params, is_physical_crawler
    from coaria.machines.site_machine_io import logical_names
    from coaria.robots.camera_mounts import ego_mount
    from coaria.robots.clearance import work_links
    from coaria.robots.lidar_mounts import lidar_mount
    from coaria.robots.site_machines import is_site_machine, site_machine
    spec = site_machine(NAME)
    assert spec.kind == "excavator" and spec.cad == NAME
    assert spec.extra["body_link"] == "swing_link"
    g = spec.tool.geometry
    assert g.mode == "drive" and g.width == pytest.approx(0.41, abs=1e-6)
    assert g.inner_profile_xz is not None and g.plate_outline_xz is not None
    assert is_site_machine(NAME) and is_joint_site_machine(NAME) and is_physical_crawler(NAME)
    assert [c.name for c in site_joint_schema(NAME).inputs] == \
        ["swing_joint", "boom_joint", "arm_joint", "bucket_joint", "track_left", "track_right"]
    assert drive_layout(NAME).radius == 0.15  # [dynamic] roller_radius
    assert crawler_params(NAME).joint_torque["arm"] == 33000.0
    assert ego_mount(NAME).parent == "swing_link" and lidar_mount(NAME).xyz == (0.3, 0.3, 1.43)
    assert work_links(NAME) == ("bucket_link", "arm_link", "boom_link")
    assert granular_scenes(NAME) == ("small_pile",) and particle_budget(NAME) == 24576
    assert is_pool_machine(NAME)
    links, joints, sides = logical_names(NAME)
    assert links == ("base_link", "swing_link", "boom_link", "arm_link", "bucket_link")
    assert joints == tuple(spec.joints.values()) and sides == ("left", "right")


def test_built_in_tables_are_unchanged_by_a_package(sample_path):
    from coaria.backends.genesis_site import SITE_POOL_MACHINES
    from coaria.backends.site_joint import JOINT_SITE_MACHINES
    from coaria.robots.cad_models import CAD_MODELS
    from coaria.robots.camera_mounts import EGO_MOUNTS
    assert NAME not in CAD_MODELS and NAME not in EGO_MOUNTS
    assert NAME not in JOINT_SITE_MACHINES and NAME not in SITE_POOL_MACHINES


def test_prepared_urdf_has_primitive_visuals_and_package_paths(sample_path):
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import cad_model, mesh_dir, urdf_text
    m = cad_model(NAME)
    assert m.package_dir == SAMPLE
    text = urdf_text(m)
    md = mesh_dir(m)
    for link in ("base_link", "swing_link", "boom_link", "arm_link", "bucket_link"):
        assert (md / f"{link}_visual.stl").is_file()
        assert f'{md / (link + "_visual.stl")}' in text
    assert 'rgba="0.93 0.52 0.12 1"' in text  # material reference resolved
    assert "sample_excavator/urdf/sample_excavator.urdf" in text.splitlines()[1]


def test_manifest_names_are_checked_against_the_urdf(monkeypatch, tmp_path):
    pytest.importorskip("trimesh")
    d = _copy(tmp_path, edit=lambda t: t.replace('arm = "arm_joint"', 'arm = "stick_joint"'))
    monkeypatch.setenv(P.ENV_VAR, str(d))
    from coaria.robots.site_machines import site_machine
    with pytest.raises(ValueError, match="'stick_joint' is not a joint"):
        site_machine(NAME)


def test_converter_suite_and_bridge_config(sample_path):
    pytest.importorskip("trimesh")
    from coaria.adapters.ros2.backend import check_genesis_options, is_site_joint_model
    from coaria.adapters.ros2.config import BridgeConfig
    from coaria.adapters.ros2.samples.teleop_mapping import (
        channel_map,
        default_namespace,
        teleop_converter,
    )
    from coaria.joint_io import load_converter
    from coaria.machine_io import find_suite, load_suite
    conv, info = teleop_converter(NAME)
    assert conv.schema.id == "sample_excavator_cmd/0.1"
    assert default_namespace(NAME) == NAME
    cmap = channel_map(conv.schema, info)
    assert (cmap.linear, cmap.angular) == ("vehicle_speed", "yaw_rate")
    # boom lever full up -> the boom's rate limit; a lever inside the dead band -> 0
    out = conv.convert((0.0, 0.0, 0.0, 1.0, 0.03, 0.0))
    assert out[1] == pytest.approx(0.4) and out[2] == 0.0 and out[4:] == (0.0, 0.0)
    path_spec = f"{SAMPLE / 'control' / 'sample_converter.py'}:make_converter"
    assert load_converter(path_spec, info).schema == conv.schema
    suite = load_suite(find_suite("sample_excavator_basic/0.1"))
    assert suite.machine == NAME and len(suite.sensors) == 10
    assert find_suite(str(SAMPLE / "control" / "sample_excavator_basic.yaml")).is_file()
    assert is_site_joint_model(NAME)
    check_genesis_options(10_000_000, NAME, "soil", "pile", "cpu")
    BridgeConfig(backend="genesis", model=NAME, machine=NAME, joint_converter="package",
                 sensor_suite="sample_excavator_basic/0.1")
    with pytest.raises(ValueError, match="needs joint_converter"):
        BridgeConfig(backend="genesis", model=NAME)


def test_sample_runs_the_kinematic_demo_on_the_cpu(sample_path):
    pytest.importorskip("trimesh")
    from coaria.machines.check import run_demo
    r = run_demo(NAME, 12.0)
    assert r["max_payload_m3"] > 0.05  # the bucket filled in the first cut
    assert r["volume_rel_error"] < 1e-9


def test_joint_backend_steps_with_the_package_converter(sample_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.adapters.ros2.backend import make_backend
    from coaria.backends.site_joint import site_machine_info
    from coaria.core.machine import MachineCommand
    from coaria.joint_io import ConvertingBackend, load_converter
    inner = make_backend("genesis", 10_000_000, model=NAME, control_mode="joint", grain_pool=0)
    b = ConvertingBackend(inner, load_converter("package", site_machine_info(inner)))
    b.connect()
    b.reset(seed=0)
    q0 = inner.sim.q["boom_joint"]
    st = b.observe().stamp
    b.send_command(MachineCommand(st, st.ns + 10**9, 0, b.schema.id,
                                  (0.0, 0.0, 0.0, 1.0, 0.0, 0.0)))  # boom lever up
    b.step(50)  # 0.5 s
    assert inner.sim.q["boom_joint"] - q0 == pytest.approx(0.4 * 0.5, abs=0.03)
    b.disconnect()


def test_sample_dynamic_episode_in_genesis_cpu(sample_path, tmp_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, policy = build_scenario(NAME, motion="dynamic", grain_pool=0, out_dir=str(tmp_path))
    sim = SiteSimulator(cfg)
    st = sim.state()
    for _ in range(8 * 20):
        sim.send(policy.act(st))
        st = sim.step(5)
    assert np.isfinite([st.x, st.y, st.yaw, *st.joints.values()]).all()
    assert abs(sim.gt.roll) < 0.1 and abs(sim.gt.pitch) < 0.1
    assert sim.gt.payload_volume > 0.02  # it dug


# ------------------------------------------------------------------ kind dozer
DOZER_URDF = """<?xml version="1.0"?>
<robot name="box_dozer">
  <link name="base_link">
    <inertial><origin xyz="0 0 0.6"/><mass value="9000"/>
      <inertia ixx="4000" ixy="0" ixz="0" iyy="6000" iyz="0" izz="7000"/></inertial>
    <visual><origin xyz="0 0 0.7"/><geometry><box size="3.0 2.2 1.0"/></geometry></visual>
    <collision><origin xyz="0 0 0.7"/><geometry><box size="3.0 2.2 1.0"/></geometry></collision>
  </link>
  <joint name="lift_joint" type="revolute">
    <origin xyz="0 0 0.45"/><parent link="base_link"/><child link="push_arm"/>
    <axis xyz="0 1 0"/><limit lower="-0.31" upper="0.14" effort="1" velocity="1"/>
  </joint>
  <link name="push_arm">
    <inertial><origin xyz="1.0 0 0"/><mass value="800"/>
      <inertia ixx="50" ixy="0" ixz="0" iyy="300" iyz="0" izz="300"/></inertial>
    <visual><origin xyz="1.0 0 0"/><geometry><box size="2.0 2.4 0.15"/></geometry></visual>
  </link>
  <joint name="tilt_joint" type="revolute">
    <origin xyz="2.1 0 0"/><parent link="push_arm"/><child link="blade"/>
    <axis xyz="1 0 0"/><limit lower="-0.17" upper="0.17" effort="1" velocity="1"/>
  </joint>
  <link name="blade">
    <inertial><origin xyz="0.28 0 0.17"/><mass value="1200"/>
      <inertia ixx="900" ixy="0" ixz="0" iyy="150" iyz="0" izz="900"/></inertial>
    <visual><origin xyz="0.28 0 0.17"/><geometry><box size="0.08 3.0 1.2"/></geometry></visual>
    <collision><origin xyz="0.28 0 0.17"/><geometry><box size="0.08 3.0 1.2"/></geometry></collision>
  </link>
</robot>
"""
DOZER_TOML = """format = 1
name = "box_dozer"
kind = "dozer"
urdf = "box_dozer.urdf"
[joints]
lift = "lift_joint"
tilt = "tilt_joint"
[joint_speed]
lift = 0.25
tilt = 0.1
[travel]
track_length = 2.6
track_gauge = 1.9
max_speed = 1.5
max_yaw_rate = 0.4
[tool]
link = "blade"
edge_xz = [0.32, -0.43]
lip_xz = [0.32, 0.77]
"""


def test_a_dozer_package_builds_and_pushes(monkeypatch, tmp_path):
    pytest.importorskip("trimesh")
    d = tmp_path / "box_dozer"
    d.mkdir()
    (d / "box_dozer.urdf").write_text(DOZER_URDF)
    (d / P.MANIFEST).write_text(DOZER_TOML)
    monkeypatch.setenv(P.ENV_VAR, str(d))
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.site_machines import site_machine
    spec = site_machine("box_dozer")
    g = spec.tool.geometry
    assert (spec.kind, g.mode, g.side_spill_cost) == ("dozer", "push", 10.0)
    assert g.width == pytest.approx(3.0, abs=1e-6)
    cfg, policy = build_scenario("box_dozer", grain_pool=0, out_dir=str(tmp_path),
                                 motion="kinematic")
    sim = SiteSimulator(cfg)
    st = sim.state()
    x0 = st.x
    pushed = 0.0
    for _ in range(12 * 20):
        sim.send(policy.act(st))
        st = sim.step(5)
        pushed = max(pushed, sim.gt.last.pushed)
    assert st.x - x0 > 3.0 and pushed > 0.0
    assert abs(sim.total_volume() - sim.v0) / sim.v0 < 1e-9


def test_edge_off_the_tool_outline_is_an_error(monkeypatch, tmp_path):
    pytest.importorskip("trimesh")
    d = _copy(tmp_path, edit=lambda t: t.replace("edge_xz = [-0.25, -0.62]",
                                                 "edge_xz = [-0.15, -0.50]"))
    monkeypatch.setenv(P.ENV_VAR, str(d))
    from coaria.robots.site_machines import site_machine
    with pytest.raises(ValueError, match=r"tool.edge_xz .* off the tool outline .*corners"):
        site_machine(NAME)


# ---------------------------------------------------------- response to the commands
LAG = """
[actuators.channels]
default = { deadtime_s = 0.1 }
boom_joint_name = { tau_s = 0.2 }
"""


def test_actuators_of_the_package_are_the_default_of_its_machine(tmp_path, monkeypatch):
    boom = P.load_package(SAMPLE).joints["boom"]
    d = _copy(tmp_path, edit=lambda t: t + LAG.replace("boom_joint_name", boom))
    pkg = P.load_package(d)
    assert pkg.actuators.model == "per_joint" and list(pkg.actuators.channels) == ["default", boom]
    assert P.load_package(SAMPLE).actuators is None
    monkeypatch.setenv(P.ENV_VAR, str(d))
    assert P.machine_actuators(None, NAME) == pkg.actuators
    assert P.machine_actuators("none", NAME).model == "none"  # an explicit setting wins
    assert P.machine_actuators(None, "cad_wl").model == "none"


@pytest.mark.parametrize("extra, message", [
    ("[actuators.channels]\nblade = { tau_s = 0.1 }", "actuators.channels: no channel 'blade'"),
    ("[actuators.channels]\nboom = { tau = 0.1 }", "actuators.channels.boom: unknown key 'tau'"),
    ("[actuators]\nmodel = 'fast'", "actuators: unknown actuator model 'fast'")])
def test_actuators_errors_name_the_key(tmp_path, extra, message):
    with pytest.raises(P.PackageError, match=message) as e:
        P.load_package(_copy(tmp_path, edit=lambda t: f"{t}\n{extra}\n"))
    assert P.MANIFEST in str(e.value)
