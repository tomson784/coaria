"""Sensors of the machines of a `MachineScene`: LiDARs and sensor suites, against the
single-machine backends and against each other. No Genesis."""
import subprocess
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")
pytest.importorskip("yaml")

from coaria.backends.genesis_site import Pile, SiteConfig, SiteSimulator
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.site_joint import SiteJointBackend
from coaria.backends.site_scenarios import start_joints
from coaria.core.contracts import RobotState
from coaria.machine_io import SensorSuiteBackend, find_suite, load_suite
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.registry import list_machines

ROOT = Path(__file__).resolve().parents[1]
PILE = Pile((6.0, 0.0), 2.0, 1.1, 0.5)


@pytest.fixture(autouse=True)
def _models_present():
    if not all(CAD_MODELS[m].available() for m in list_machines()):
        pytest.skip("assets/models not present")


def _scene(tmp_path, *machines, **kw):
    return MachineScene(MachineSceneConfig(machines=machines, out_dir=str(tmp_path),
                                           **{"piles": (PILE,), "contacts": False, **kw}))


def _drive(port, obs, k):
    st = obs.stamp
    port.send_command(port.schema.command(st, st.ns + 100_000_000, k,
                                          **{c.name: 0.4 * c.hi for c in port.schema.inputs}))


def _same(a, b):
    assert (a.name, a.stamp, a.frame_id, a.encoding, a.shape) \
        == (b.name, b.stamp, b.frame_id, b.encoding, b.shape)
    assert np.array_equal(a.payload, b.payload), a.name


@pytest.mark.parametrize("model", ["cad_backhoe", "cad_dozer", "cad_truck"])
def test_one_machine_measures_as_in_the_single_machine_backend(model, tmp_path):
    scene = _scene(tmp_path / "s", MachineEntry("m", model, (0.0, 0.0, 0.0), "kinematic",
                                                lidars=("roof",), sensor_suite=f"{model}_basic"))
    c = scene.cfg
    old = SiteJointBackend(SiteSimulator(SiteConfig(
        machine=model, start=(0.0, 0.0, 0.0), piles=(PILE,), material=c.material, cell=c.cell,
        terrain_origin=c.terrain_origin, terrain_size=c.terrain_size, motion="kinematic",
        init_joints=start_joints(model), lidars=("roof",), lidar_wait=True,
        out_dir=str(tmp_path / "o"))))
    old.enable_lidar_drain()
    ref = SensorSuiteBackend(old, load_suite(find_suite(f"{model}_basic")))
    scene.connect()
    ref.connect()
    for _ in range(2):  # episodes
        obs, robs = scene.reset()["m"], ref.reset()
        seen = set()
        for k in range(6):
            _drive(scene.machines["m"], obs, k)
            _drive(ref, robs, k)
            obs, robs = scene.step(5)["m"], ref.step(5)
            clouds = [f for f in obs.sensors if f.name.startswith("lidar_")]
            suite = [f for f in obs.sensors if f not in clouds]
            assert obs.machine == robs.machine and obs.state == RobotState()
            for got, want in ((suite, robs.sensors), (clouds, [f for f, _ in old.drain_lidar()])):
                assert len(got) == len(want)
                for a, b in zip(got, want, strict=True):
                    _same(a, b)
            seen |= {f.name for f in obs.sensors}
        assert "lidar_roof" in seen and len(seen) > 4
    setup = scene.sensor_setups()["m"]
    assert setup.lidars["roof"]["parent"] == old.lidar_extrinsics()["roof"]["parent"]
    assert np.array_equal(setup.lidars["roof"]["T"], old.lidar_extrinsics()["roof"]["T"])
    scene.disconnect()


def test_wheel_loader_measures_its_motion(tmp_path):
    """Kinematic, straight ahead on flat ground: speed, position and gravity are known."""
    scene = _scene(tmp_path, MachineEntry("m", "cad_wl", (1.0, 2.0, 0.0), "kinematic",
                                          sensor_suite="cad_wl_basic"), piles=())
    scene.connect()
    m, obs = scene.machines["m"], scene.observe()["m"]
    rate = 1.0 / m.unit.spec.wheel_radius  # 1 m/s
    frames = []
    for k in range(40):
        st = obs.stamp
        m.send_command(m.schema.command(st, st.ns + 100_000_000, k,
                                        **dict.fromkeys(m.drives, rate)))
        obs = scene.step(5)["m"]
        frames += obs.sensors
    last = {f.name: f.payload for f in frames}
    assert m.unit.v == pytest.approx(1.0)
    assert last["wheel_speed"][0] == pytest.approx(1.0, abs=0.1)
    acc = np.mean([f.payload[7:10] for f in frames if f.name == "imu_rear"][-50:], axis=0)
    assert acc == pytest.approx([0.0, 0.0, 9.81], abs=0.05)
    # taps: the rear body is the ground point under the rear axle
    rear = scene._sensors.by_name["m"].taps(obs.stamp).links["rear_body"]
    assert rear.pos == pytest.approx((m.unit.x, m.unit.y, 0.0), abs=1e-6)
    assert obs.state == RobotState() and scene.sensor_stats()["m"]["suite"]["imu_rear"][
        "acquired"] == 200


def _cloud(tmp_path, objects, *machines, **kw):
    scene = _scene(tmp_path, *machines, lidar_objects=objects, **kw)
    scene.connect()
    obs = scene.step(10)
    scene.disconnect()
    return {n: next(f.payload for f in o.sensors if f.name == "lidar_roof")
            for n, o in obs.items() if o.sensors}


def test_a_lidar_sees_the_other_machines_and_on_request_its_own(tmp_path):
    a = MachineEntry("a", "cad_dozer", (0.0, 0.0, 0.0), "kinematic", lidars=("roof",))
    b = MachineEntry("b", "cad_dozer", (0.0, 7.0, 0.0), "kinematic", lidars=("roof",))
    c = {k: _cloud(tmp_path, k, a, b, piles=()) for k in ("off", "scene", "all")}
    alone = _cloud(tmp_path, "scene", a, piles=())

    def hits(p, y):  # above the ground, by the side of the viewer (roof 3.05 m above it)
        up = p[:, 2] > -2.8
        return int((up & (p[:, 1] * y > 4.0) & (abs(p[:, 1]) < 10.0)).sum())
    assert hits(c["off"]["a"], 1) == hits(alone["a"], 1) == 0
    assert np.array_equal(c["off"]["a"], alone["a"])
    assert hits(c["scene"]["a"], 1) > 20 and hits(c["scene"]["a"], -1) == 0
    assert hits(c["scene"]["b"], -1) > 20 and hits(c["scene"]["b"], 1) == 0
    near = {k: int((np.linalg.norm(c[k]["a"][:, :2], axis=1) < 2.0).sum()) for k in c}
    assert near["all"] > near["scene"]


def test_a_lidar_sees_the_load_of_a_truck(tmp_path):
    a = MachineEntry("a", "cad_backhoe20", (0.0, 0.0, 0.0), "kinematic", lidars=("roof",))
    t = MachineEntry("t", "cad_truck", (0.0, 8.0, 0.0), "kinematic")
    clouds = []
    for load in (0.0, 5.0):
        scene = _scene(tmp_path, a, t, lidar_objects="scene", piles=())
        scene.connect()
        if load:
            box = scene.machines["t"].bed.load
            box.add(box.centroid(), load)
        clouds.append(scene.step(10)["a"].sensors[0].payload)
    assert clouds[0].shape != clouds[1].shape or not np.array_equal(*clouds)


def test_sensors_do_not_change_the_machines(tmp_path):
    def run(**kw):
        scene = _scene(tmp_path, MachineEntry("a", "cad_backhoe", (0.0, 0.0, 0.0), "kinematic",
                                              **kw),
                       MachineEntry("b", "cad_wl", (0.0, 9.0, 0.0), "kinematic"),
                       lidar_objects="all")
        scene.connect()
        obs, out = scene.observe(), []
        for k in range(10):
            for n, m in scene.machines.items():
                _drive(m, obs[n], k)
            obs = scene.step(5)
            out.append(({n: o.machine for n, o in obs.items()}, scene.terrain.height.copy()))
            assert not obs["b"].sensors and obs["b"].state.vehicle_velocity is not None
        return scene, out
    plain, a = run()
    _, b = run(lidars=("roof",), sensor_suite="cad_backhoe_basic")
    assert plain._sensors is None and plain.sensor_stats() == {}
    for (fa, ha), (fb, hb) in zip(a, b, strict=True):
        assert fa == fb and np.array_equal(ha, hb)
    assert not any(plain.sensor_setups().values())


def test_mounts_of_a_wheel_loader_are_published_on_the_ground_frame(tmp_path):
    scene = _scene(tmp_path, MachineEntry("m", "cad_wl", (0.0, 0.0, 0.0), "kinematic",
                                          lidars=("roof", "rear")))
    s = scene.sensor_setups()["m"]
    assert {v["parent"] for v in s.lidars.values()} == {"rear_body"} and s.lidar_hz == 10
    assert s.lidars["roof"]["T"][:3, 3] == pytest.approx((1.05, 0.0, 2.77 + 0.8))
    assert s and s.suite is None and not s.cameras


@pytest.mark.parametrize(("kw", "cfg", "match"), [
    ({"lidars": ("nose",)}, {}, "machine 'm': .*nose"),
    ({"lidars": ("roof",)}, {"lidar_hz": 20}, "machine 'm': .*lidar_hz"),
    ({"lidars": ("roof",)}, {"lidar_objects": "x"}, "lidar_objects"),
    ({"sensor_suite": "cad_wl_basic"}, {}, "machine 'm': suite cad_wl_basic/0.1 is for"),
    ({"sensor_suite": "nothing/0.1"}, {}, "machine 'm': no sensor suite"),
    ({"sensor_suite": "cad_dozer_basic"}, {"physics_hz": 200}, "physics_hz = 100")])
def test_refused_sensors(kw, cfg, match, tmp_path):
    with pytest.raises(ValueError, match=match):
        _scene(tmp_path, MachineEntry("m", "cad_dozer", (0.0, 0.0, 0.0), "kinematic", **kw), **cfg)


def test_no_genesis_import(tmp_path):
    code = f"""
import sys
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
s = MachineScene(MachineSceneConfig(machines=(MachineEntry("m", "cad_dozer", motion="kinematic",
    lidars=("roof",), sensor_suite="cad_dozer_basic"),), out_dir={str(tmp_path)!r},
    lidar_objects="all"))
s.connect()
assert s.step(10)["m"].sensors
assert "genesis" not in sys.modules
"""
    subprocess.run([sys.executable, "-c", code], check=True, cwd=ROOT)
