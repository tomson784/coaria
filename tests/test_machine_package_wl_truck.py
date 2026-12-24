"""Machine packages of kind wheel_loader and dump_truck: manifest
validation, the registry fallbacks (wheel_loader.MODELS, dump_truck.TRUCKS, site tables), the
built-in tables unchanged, the check tool, and short runs of the samples
examples/machine_package/sample_wheel_loader / sample_dump_truck (site sim on the CPU without
Genesis; the Genesis tests on the host CPU, skipped without Genesis)."""
import shutil
from pathlib import Path

import pytest

from coaria.machines import package as P

ROOT = Path(__file__).resolve().parents[1]
SAMPLES = ROOT / "examples" / "machine_package"
WL, TRUCK = "sample_wheel_loader", "sample_dump_truck"


@pytest.fixture
def samples(monkeypatch):
    monkeypatch.setenv(P.ENV_VAR, str(SAMPLES))
    return SAMPLES


def _copy(tmp_path, sample, edit=None) -> Path:
    d = tmp_path / sample
    shutil.copytree(SAMPLES / sample, d, ignore=shutil.ignore_patterns("__pycache__"))
    m = d / P.MANIFEST
    if edit is not None:
        m.write_text(edit(m.read_text()))
    return d


# ------------------------------------------------------------------ manifests
def test_wheel_loader_manifest():
    pkg = P.load_package(SAMPLES / WL)
    assert (pkg.name, pkg.kind) == (WL, "wheel_loader")
    assert list(pkg.joints) == ["steer", "boom", "bucket"]
    assert pkg.wheels == ("wheel_rl_joint", "wheel_rr_joint", "wheel_fl_joint", "wheel_fr_joint")
    assert pkg.tool["mode"] == "attitude"  # the wheel loader's default
    assert pkg.travel["wheel_radius"] == 0.6 and pkg.travel["base_link"] is None
    assert pkg.dynamic == {"tractive_force": 80000.0, "max_terrain_force": 110000.0,
                           "suspension": {"sag": 0.03}}
    assert pkg.demo == {"dig_boom": 0.03} and pkg.bed is None


def test_dump_truck_manifest():
    pkg = P.load_package(SAMPLES / TRUCK)
    assert (pkg.name, pkg.kind) == (TRUCK, "dump_truck")
    assert pkg.joints == {"vessel": "bed_joint"} and len(pkg.wheels) == 4
    assert pkg.tool == {} and pkg.dynamic is None
    assert pkg.bed["floor_x"] == (-1.8, 1.6) and pkg.bed["axles_x"] == (2.4, -0.9)
    assert pkg.travel == {"max_speed": 1.5, "max_yaw_rate": 0.35, "track_length": 3.3,
                          "track_gauge": 1.7}  # wheelbase and track from [bed]


@pytest.mark.parametrize("sample, old, new, msg", [
    (WL, 'wheels = ["wheel_rl_joint", "wheel_rr_joint", "wheel_fl_joint", "wheel_fr_joint"]',
     'wheels = ["wheel_rl_joint", "wheel_rr_joint"]', "must list the 4 wheel joints"),
    (WL, 'steer = 0.5', 'swing = 0.5', "joint_speed.steer is required"),
    (WL, 'spawn_height = 0.62', '', "travel.spawn_height is required"),
    (WL, 'mode = "attitude"', 'mode = "push"', "for dozer blades"),
    (WL, 'sag = 0.03', 'sag = 0.03\nstiff = 1', "unknown key(s) ['stiff'] in [dynamic.suspension]"),
    (WL, 'dig_boom = 0.03', 'dig_boom = 3.0', "demo.dig_boom must be in"),
    (WL, 'dig_boom = 0.03', 'scale = 2.0', "unknown key(s) ['scale'] in [demo]"),
    (TRUCK, 'floor_x = [-1.80, 1.60]', 'floor_x = [1.60, -1.80]', "low < high"),
    (TRUCK, 'axles_x = [2.40, -0.90]', 'axles_x = [2.40, -0.90, -2.0]',
     "2 wheel joints per axle"),
    (TRUCK, 'guard_height = 0.90', '', "bed.guard_height is required"),
    (TRUCK, 'link = "bed_link"', '', "bed.link is required"),
    (TRUCK, '[bed]', '[tool]\nlink = "bed_link"\n[bed]', "a dump truck has no [tool]"),
    (TRUCK, '[bed]', '[dynamic]\nroller_radius = 1\n[bed]', "no [dynamic]"),
])
def test_manifest_errors(tmp_path, sample, old, new, msg):
    d = _copy(tmp_path, sample, edit=lambda t: t.replace(old, new, 1))
    with pytest.raises(P.PackageError) as e:
        P.load_package(d)
    assert msg in str(e.value) and str(d / P.MANIFEST) in str(e.value)


def test_kind_lookups(samples):
    assert P.find_kind(WL, ("wheel_loader",)).name == WL
    assert P.find_kind(WL, P.SITE_KINDS) is None
    assert P.find_kind(TRUCK, P.SITE_KINDS).name == TRUCK
    assert P.find_kind(TRUCK, P.CRAWLER_KINDS) is None


# ------------------------------------------------------------------ registry fallbacks
np = pytest.importorskip("numpy")


def test_wheel_loader_registry(samples):
    pytest.importorskip("trimesh")
    from coaria.adapters.ros2.backend import (
        check_genesis_options,
        is_site_joint_model,
        is_wheel_loader_package,
    )
    from coaria.adapters.ros2.samples.teleop_mapping import default_converter, machine_info
    from coaria.backends.genesis_wl import GenesisWLConfig, model_config
    from coaria.machines.site_machine_io import logical_names
    from coaria.machines.wheel_loader_io import LOGICAL_LINKS, geometry_from_model
    from coaria.robots.camera_mounts import ego_mount
    from coaria.robots.site_machines import is_site_machine
    from coaria.robots.wheel_loader import MODELS
    assert WL in MODELS and sorted(MODELS) == ["cad_wl"]  # iteration lists the built-ins
    s = MODELS[WL]
    assert MODELS.get(WL) is s and MODELS.get("sample_excavator") is None
    assert (s.steer_joint, s.bucket_link, s.base_link, s.cad) == \
        ("articulation_joint", "bucket_link", "rear_frame_link", WL)
    assert s.wheel_joints[2:] == ("wheel_fl_joint", "wheel_fr_joint")
    assert s.suspension.sag == 0.03 and s.dig_boom == 0.03
    assert s.edge_x0 == pytest.approx(5.18, abs=0.01)  # computed at the dig pose
    assert s.bucket.width == pytest.approx(2.15, abs=1e-6) and s.bucket.mode == "attitude"
    g = geometry_from_model(WL)
    assert (g.rear_axle_to_hinge_m, g.hinge_to_front_axle_m) == (1.3, 1.3)
    assert g.articulation_limit_rad == pytest.approx(np.radians(40))  # COARIA 40 deg < 0.70
    cfg = model_config(GenesisWLConfig(model=WL))
    assert (cfg.max_speed, cfg.steer_rate, cfg.boom_rate, cfg.tractive_force,
            cfg.max_terrain_force) == (3.0, 0.5, 0.35, 80000.0, 110000.0)
    assert model_config(GenesisWLConfig(model=WL, boom_rate=0.2)).boom_rate == 0.2  # explicit
    assert model_config(GenesisWLConfig()) == GenesisWLConfig()  # cad_wl unchanged
    assert ego_mount(WL).parent == "base" and ego_mount(WL).vfov_deg == 62.0
    assert not is_site_machine(WL) and not is_site_joint_model(WL)
    assert is_wheel_loader_package(WL)
    check_genesis_options(10_000_000, WL, "soil", "pile", "cpu")
    check_genesis_options(10_000_000, WL, "soil", "truck_loading", "cpu", TRUCK)
    assert logical_names(WL)[0] == LOGICAL_LINKS
    info = machine_info(WL)
    assert info.joint_schema.id == "sample_wheel_loader_joints/0.1"
    assert [c.hi for c in info.joint_schema.inputs][:3] == [0.5, 0.35, 0.8]
    assert default_converter(WL) == "package"


def test_wheel_loader_names_checked_against_the_urdf(monkeypatch, tmp_path):
    pytest.importorskip("trimesh")
    from coaria.robots.wheel_loader import MODELS
    d = _copy(tmp_path, WL, edit=lambda t: t.replace('"wheel_fr_joint"]', '"wheel_x_joint"]'))
    monkeypatch.setenv(P.ENV_VAR, str(d))
    with pytest.raises(ValueError, match="'wheel_x_joint' is not a joint"):
        MODELS[WL]
    d = _copy(tmp_path / "b", WL, edit=lambda t: t.replace("wheel_fr = [0.6, 0.45]\n", ""))
    monkeypatch.setenv(P.ENV_VAR, str(d))
    with pytest.raises(ValueError, match=r"'wheel_fr' is not in \[model.wheels\]"):
        MODELS[WL]


def test_dump_truck_registry(samples):
    pytest.importorskip("trimesh")
    from coaria.adapters.ros2.backend import is_site_joint_model, is_truck_package, resolve_truck
    from coaria.backends.genesis_site import granular_scenes, is_pool_machine, particle_budget
    from coaria.backends.site_joint import drive_layout, site_joint_schema
    from coaria.backends.site_physical import (
        is_physical_crawler,
        is_physical_site_machine,
        truck_params,
        truck_wheel_joints,
    )
    from coaria.machines.site_machine_io import logical_names
    from coaria.robots.clearance import work_links
    from coaria.robots.dump_truck import TRUCKS, tipping_bed, truck_spec
    from coaria.robots.site_machines import site_machine
    spec = site_machine(TRUCK)
    assert spec.kind == "dump_truck" and spec.tool is None
    assert spec.extra == {"vessel_link": "bed_link",
                          "vessel_box": ((0.15, 3.55), (-0.95, 0.95), 0.1),
                          "vessel_lip": (0.065, 0.0, 0.125)}
    t = truck_spec(TRUCK)
    assert TRUCK in TRUCKS and sorted(TRUCKS) == ["cad_truck"] and t is TRUCKS[TRUCK]
    assert t.bed_x == (-1.8, 1.6) and t.rim_z == pytest.approx(1.55)
    bed = tipping_bed(TRUCK)
    assert bed.hinge == (-1.95, 0.95) and (bed.lower, bed.upper) == (-0.9, 0.0)
    assert bed.mass == 800.0
    lay = drive_layout(TRUCK)
    assert lay.names == ("wheel_0_left", "wheel_0_right", "wheel_1_left", "wheel_1_right")
    assert (lay.radius, lay.track) == (0.45, 1.7)
    assert [c.name for c in site_joint_schema(TRUCK).inputs] == ["bed_joint", *lay.names]
    assert truck_params(TRUCK).bed_torque == 3.0e5 and truck_params(TRUCK).empty_mass == 4500
    assert truck_wheel_joints(TRUCK)[0] == "wheel_front_left_joint"
    assert is_physical_site_machine(TRUCK) and not is_physical_crawler(TRUCK)
    assert is_site_joint_model(TRUCK) and is_truck_package(TRUCK) and is_pool_machine(TRUCK)
    assert granular_scenes(TRUCK) == ("dump",) and particle_budget(TRUCK) == 40960
    assert resolve_truck("truck_loading", TRUCK) == TRUCK
    assert work_links(TRUCK) == () and logical_names(TRUCK)[2] == ()
    with pytest.raises(ValueError, match="unknown truck"):
        truck_spec("sample_excavator")


def test_vessel_box_follows_the_hinge(monkeypatch, tmp_path):
    """The ledger box is the [bed] floor in the bed link frame: moving the hinge in the URDF
    moves the box the other way."""
    pytest.importorskip("trimesh")
    d = _copy(tmp_path, TRUCK)
    u = d / "urdf" / "sample_dump_truck.urdf"
    u.write_text(u.read_text().replace('<origin xyz="-1.95 0 0.95"/><parent link="base_link"/>'
                                       '<child link="bed_link"/>',
                                       '<origin xyz="-2.05 0 0.90"/><parent link="base_link"/>'
                                       '<child link="bed_link"/>'))
    monkeypatch.setenv(P.ENV_VAR, str(d))
    from coaria.robots.site_machines import site_machine
    (x0, x1), _, fz = site_machine(TRUCK).extra["vessel_box"]
    assert (x0, x1, fz) == pytest.approx((0.25, 3.65, 0.15))


def test_built_in_wheel_loader_and_truck_unchanged(samples):
    """cad_wl / cad_truck give the same specs with packages on the path (the built-in
    tables are looked up first)."""
    pytest.importorskip("trimesh")
    from coaria.backends.site_joint import drive_layout
    from coaria.backends.site_physical import PhysicalTruckParams, truck_params
    from coaria.robots.dump_truck import CAD_TRUCK, TippingBed, tipping_bed, truck_spec
    from coaria.robots.site_machines import site_machine
    from coaria.robots.wheel_loader import MODELS
    if not MODELS.get("cad_wl"):
        pytest.skip("assets/models not present")
    s = MODELS["cad_wl"]
    assert (s.dig_boom, s.edge_x0, s.wheel_radius, s.spawn_height) == (0.06, 6.42, 0.8, 0.82)
    assert truck_spec("cad_truck") is CAD_TRUCK and tipping_bed("cad_truck") == TippingBed()
    assert truck_params("cad_truck") == PhysicalTruckParams()
    assert site_machine("cad_truck").extra["vessel_box"] == ((-0.35, 4.95), (-1.17, 1.17), 0.075)
    assert drive_layout("cad_truck").radius == 0.525


@pytest.mark.parametrize("sample", [WL, TRUCK])
def test_prepared_urdf_lists_links_in_joint_order(samples, sample):
    """Genesis pairs geometry with links by declaration order but numbers the links by the
    joint list; the samples declare links in another order, so the prepared copy reorders."""
    pytest.importorskip("trimesh")
    import xml.etree.ElementTree as ET

    from coaria.robots.cad_models import cad_model, urdf_text
    root = ET.fromstring(urdf_text(cad_model(sample)))
    links = [lk.get("name") for lk in root.findall("link")]
    children = [j.find("child").get("link") for j in root.findall("joint")]
    assert links[1:] == children


# ------------------------------------------------------------------ check tool, runs
@pytest.mark.parametrize("sample", [WL, TRUCK])
def test_check_tool_passes_on_the_samples(samples, tmp_path, sample, capsys):
    pytest.importorskip("trimesh")
    pytest.importorskip("matplotlib")
    from coaria.machines.check import main
    assert main([str(SAMPLES / sample), "--out", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert (tmp_path / "check.png").is_file() and out.rstrip().endswith("OK")
    if sample == WL:
        assert "bottom +0.020 m above the ground at spawn" in out
        assert "edge_x0 5.18 m (computed)" in out
    else:
        assert "(OK: negative tips it up)" in out and "floor_z in the bed frame 0.100: OK" in out


def test_check_tool_finds_a_reversed_vessel_joint(monkeypatch, tmp_path, capsys):
    pytest.importorskip("trimesh")
    d = _copy(tmp_path, TRUCK, edit=lambda t: t.replace("[model]\n", '[model]\nflip = ["bed_joint"]\n'))
    from coaria.machines.check import main
    assert main([str(d), "--no-figure"]) == 1
    assert "WRONG: add the joint to [model] flip" in capsys.readouterr().out


def test_truck_sample_loads_under_the_conveyor_on_the_cpu(samples):
    """The kinematic truck demo (site sim, no Genesis): loaded, then tipped at the dump."""
    pytest.importorskip("trimesh")
    from coaria.machines.check import run_demo
    r = run_demo(TRUCK, 70.0)
    assert r["max_payload_m3"] > 3.0  # the conveyor's load in the bed
    assert r["volume_rel_error"] < 1e-9


def test_wheel_loader_sample_digs_in_genesis_cpu(samples):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.machines.check import run_wl_demo
    r = run_wl_demo(WL, 9.0)  # prepare, approach, crowd, curl (kinematic)
    assert r["max_payload_m3"] > 0.5 and r["volume_rel_error"] < 1e-9


def test_wheel_loader_sample_dynamic_stands_on_its_wheels(samples):
    """Dynamic machine (Genesis CPU): it settles on the four wheels with the bucket clear at
    the measured dig_boom, and the converter's speed command drives it forward."""
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model=WL, grain_pool=0, scenery=False))
    be.connect()
    obs = be.reset()
    pol = WheelLoaderDigPolicy(5 * be.tick_ns, DigParams(dig_boom=be.spec.dig_boom,
                                                         approach_distance=1.0))
    x0 = be.ground_truth().base_pos[0]
    for _ in range(80):  # 4 s: prepare, then approach 1 m
        be.send_action(pol.act(obs))
        obs = be.step(5)
    gt = be.ground_truth()
    assert gt.edge_pos[2] > 0.0  # bucket clear of the ground
    assert gt.base_pos[0] - x0 > 0.5 and abs(gt.base_pos[1]) < 0.2
    be.disconnect()


def test_truck_sample_dynamic_tips_in_genesis_cpu(samples, tmp_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, policy = build_scenario(TRUCK, motion="dynamic", grain_pool=0, out_dir=str(tmp_path))
    sim = SiteSimulator(cfg)
    st = sim.state()
    for _ in range(5 * 20):  # approach the conveyor
        sim.send(policy.act(st))
        st = sim.step(5)
    assert st.x - cfg.start[0] > 2.0 and np.isfinite(list(st.joints.values())).all()
    assert abs(sim.gt.roll) < 0.05 and abs(sim.gt.pitch) < 0.05
