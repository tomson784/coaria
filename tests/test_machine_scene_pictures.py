"""Pictures of a `MachineScene` (Genesis, CPU): images, their times, the render modes, a reset."""
import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")
pytest.importorskip("genesis")

from coaria.backends.genesis_site import Pile, SiteConfig, needs_own_scene
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.parts.conveyor import ConveyorConfig
from coaria.robots.cad_models import CAD_MODELS

MACHINES = (MachineEntry("a", "cad_wl", (0.0, 0.0, 0.0), motion="kinematic"),
            MachineEntry("b", "cad_backhoe", (2.4, 7.0, 0.0), motion="kinematic"),
            MachineEntry("c", "cad_backhoe", (-4.0, 7.0, 0.0), motion="kinematic"))
CAMERAS = ("overview", "follow_c", "ego_a", "ego_b", "gate")
STEPS = 9


def _run(tmp_path, cameras, mode="sync", episodes=2):
    """The scene after the run and, per episode and step, the feedback, images and times."""
    scene = MachineScene(MachineSceneConfig(
        machines=MACHINES, piles=(Pile((8.0, 0.0), 2.0, 1.1, 0.5),), out_dir=str(tmp_path),
        cameras=cameras, camera_res=(96, 64), render_mode=mode,
        camera_fixed={"gate": ((0.0, -14.0, 5.0), (2.0, 2.0, 1.0))}))
    scene.connect()
    out = []
    for _ in range(episodes):
        obs, log = scene.reset(), []
        first = (dict(scene.frames), dict(scene.frame_stamps), obs)
        for k in range(STEPS):
            for n, m in scene.machines.items():
                st = obs[n].stamp
                m.send_command(m.schema.command(
                    st, st.ns + 100_000_000, k, **{c.name: 0.4 * c.hi for c in m.schema.inputs}))
            obs = scene.step(5)
            log.append((dict(scene.frames), dict(scene.frame_stamps), obs))
        out.append((first, log))
    return scene, out


@pytest.fixture(scope="module")
def runs(tmp_path_factory):
    if not all(CAD_MODELS[m.model].available() for m in MACHINES):
        pytest.skip("assets/models not present")
    return {mode or "none": _run(tmp_path_factory.mktemp(mode or "none"),
                                 CAMERAS if mode else (), mode or "sync")
            for mode in ("sync", "deferred", "")}


def test_pictures_do_not_change_the_machines(runs):
    logs = [[(o[n].machine, o[n].state) for _, log in out for *_, o in log for n in "abc"]
            for _, out in runs.values()]
    assert logs[0] == logs[1] == logs[2]
    assert runs["none"][0].frames == {} and runs["none"][0].flush_render() == 0


def test_every_camera_has_an_image_of_its_own_from_the_reset_on(runs):
    for mode in ("sync", "deferred"):
        for (frames, stamps, _), _ in runs[mode][1]:
            assert set(frames) == set(CAMERAS) and set(stamps.values()) == {0}
            assert all(f.shape == (64, 96, 3) and f.dtype == np.uint8 and f.std() > 5
                       for f in frames.values())
            images = [f.tobytes() for f in frames.values()]
            assert len(set(images)) == len(images)


def test_images_follow_the_machines_with_their_acquisition_time(runs):
    period = 50_000_000
    sync, late = (runs[m][1] for m in ("sync", "deferred"))
    for (_, a), (_, b) in zip(sync, late, strict=True):
        for k in range(STEPS):
            assert set(a[k][1].values()) == {(k + 1) * period}
            assert set(b[k][1].values()) == {k * period}  # one camera tick late
        for k in range(1, STEPS):
            assert all(np.array_equal(a[k - 1][0][c], b[k][0][c]) for c in CAMERAS)
        for c in ("ego_a", "ego_b", "follow_c"):
            assert not np.array_equal(a[0][0][c], a[-1][0][c]), c
    scene = runs["deferred"][0]
    assert scene.flush_render() == len(CAMERAS) and scene.flush_render() == 0
    assert all(np.array_equal(scene.frames[c], sync[-1][1][-1][0][c]) for c in CAMERAS)


def test_second_episode_draws_the_same(runs):
    for mode in ("sync", "deferred"):
        (first, log), (first2, log2) = runs[mode][1]
        for x, y in zip([first, *log], [first2, *log2], strict=True):
            assert x[1] == y[1]
            assert all(np.array_equal(x[0][c], y[0][c]) for c in CAMERAS)


def test_a_machine_gets_only_its_own_camera(runs):
    frames, _, obs = runs["sync"][1][1][1][-1]
    for n in "ab":
        (f,) = obs[n].sensors
        assert (f.name, f.frame_id, f.encoding) == ("camera_ego", "camera_ego_optical", "rgb8")
        assert f.payload is frames[f"ego_{n}"] and f.stamp == obs[n].stamp
    assert obs["c"].sensors == ()


@pytest.mark.parametrize("mode", ["sync", "deferred"])
def test_every_new_image_of_a_step(tmp_path, mode):
    if not CAD_MODELS["cad_dozer"].available():
        pytest.skip("assets/models not present")
    scene = MachineScene(MachineSceneConfig(
        machines=(MachineEntry("d", "cad_dozer", motion="kinematic"),), out_dir=str(tmp_path),
        cameras=("ego_d", "top"), camera_res=(96, 64), scenery=False, render_mode=mode,
        all_images=True, lidar_objects="all"))
    scene.connect()
    late = mode == "deferred"  # one camera tick

    def times(obs):
        return [f.stamp.ns // 50_000_000 for f in obs["d"].sensors]
    assert times(scene.observe()) == [0] and times(scene.observe()) == []
    assert times(scene.step(20)) == ([1, 2, 3] if late else [1, 2, 3, 4])
    assert times(scene.step(2)) == []
    assert scene.flush_render() == 2 * late
    assert times(scene.observe()) == [4] * late
    assert times(scene.reset()) == [0] and scene.stamp().epoch == 2
    cam = scene.sensor_setups()["d"].cameras["ego"]
    assert cam["parent"] == "base_link" and cam["res"] == (96, 64) and cam["K"][0][2] == 48.0


def test_a_bed_load_is_drawn_until_the_reset(tmp_path):
    if not CAD_MODELS["cad_truck"].available():
        pytest.skip("assets/models not present")
    scene = MachineScene(MachineSceneConfig(
        machines=(MachineEntry("t", "cad_truck", motion="kinematic"),), out_dir=str(tmp_path),
        cameras=("above",), camera_res=(96, 64), scenery=False,
        camera_fixed={"above": ((0.5, 0.1, 9.0), (0.4, 0.0, 1.0))}))
    scene.connect()
    empty = scene.frames["above"].copy()
    load = scene.machines["t"].bed.load
    load.add(np.array([2.3, 0.0]), 1.5)
    scene.step(5)
    full = scene.frames["above"].copy()
    assert (np.abs(full.astype(int) - empty).max(axis=2) > 20).mean() > 0.02
    scene.reset()
    assert np.array_equal(scene.frames["above"], empty)


def test_split_pictures_and_depths_with_a_conveyor(tmp_path):
    """The images of a run in split mode, their depth and the running conveyor are those drawn at
    once, and an observation has the depth after the image of its camera."""
    if not CAD_MODELS["cad_truck"].available():
        pytest.skip("assets/models not present")

    def run(mode):
        scene = MachineScene(MachineSceneConfig(
            machines=(MachineEntry("t", "cad_truck", motion="kinematic"),),
            out_dir=str(tmp_path / mode), cameras=("ego_t", "top"), depth_cameras=("ego_t",),
            camera_res=(96, 64), scenery=False, render_mode=mode, conveyor=ConveyorConfig()))
        scene.connect()
        scene.conveyor.on = True
        got = {}
        for _ in range(20):
            obs = scene.step(1)
            for c, st in scene.frame_stamps.items():
                got[c, st] = scene.frames[c].copy()
            got["depth", scene.frame_stamps["ego_t"]] = scene.depths["ego_t"].copy()
        scene.flush_render()
        got["top", scene.frame_stamps["top"]] = scene.frames["top"].copy()
        return scene, obs["t"].sensors, got
    (scene, frames, now), (_, _, split) = run("sync"), run("split")
    assert scene.conveyor.fed == pytest.approx(0.2 * scene.conveyor.cfg.flow)
    assert {st for _, st in split} == {0, *(50_000_000 * k for k in range(1, 5))}
    assert set(split) <= set(now)
    assert all(np.array_equal(split[k], now[k]) for k in split)
    assert not np.array_equal(now["top", 0], now["top", 200_000_000])  # stones on the belt
    assert [f.encoding for f in frames] == ["rgb8", "32FC1"]
    assert frames[1].payload is scene.depths["ego_t"] and frames[0].stamp == frames[1].stamp


def test_the_flush_of_a_split_scene_keeps_every_image(tmp_path):
    """With a camera tick every tick one image is drawn and one state waits: both arrive."""
    if not CAD_MODELS["cad_dozer"].available():
        pytest.skip("assets/models not present")
    scene = MachineScene(MachineSceneConfig(
        machines=(MachineEntry("d", "cad_dozer", motion="kinematic"),), out_dir=str(tmp_path),
        cameras=("ego_d",), camera_res=(96, 64), camera_hz=100, scenery=False,
        render_mode="split", all_images=True))
    scene.connect()
    scene.observe()
    got = [f.stamp.ns for f in scene.step(3)["d"].sensors]
    assert scene.flush_render() == 2
    got += [f.stamp.ns for f in scene.observe()["d"].sensors]
    assert got == [10_000_000, 20_000_000, 30_000_000]


@pytest.mark.parametrize("kw, own", [
    ({}, False), ({"motion": "dynamic"}, False), ({"grain_pool": 5}, False),
    ({"device": "gpu"}, False), ({"device": "gpu", "granular": "mpm"}, False), ({"renderer": "nyx"}, True), ({"renderer": "raytracer"}, False)])
def test_the_scene_a_site_simulator_needs(kw, own):
    assert needs_own_scene(SiteConfig(**kw)) is own


def test_a_site_simulator_without_shadows(tmp_path):
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    pictures = []
    for shadow in (True, False):
        cfg, _ = build_scenario("cad_backhoe", motion="kinematic", grain_pool=0, shadow=shadow,
                                cameras=("side",), camera_res=(160, 90), out_dir=str(tmp_path))
        sim = SiteSimulator(cfg)
        sim.step(5)
        pictures.append(sim.frames["side"].astype(int))
    assert abs(pictures[0] - pictures[1]).max() > 30
