"""An excavator digs a trench into the ground and fills the dump truck beside it: ground that can
be dug in scenes with several machines, its settings in scripts/run_scene.py and in the ROS bridges,
and the built-in motion (`coaria.policies.trench_loading`)."""
import dataclasses
import itertools
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from test_dig_area_options import _needs, _script
from test_excavator_truck_clearance import _truck_checker

from coaria import sim_config as S
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.site_scenarios import trench_loading
from coaria.policies.trench_loading import TrenchLoading
from coaria.robots.clearance import _pose_T

ROOT = Path(__file__).resolve().parents[1]
FILE = ROOT / "configs" / "sim" / "trench_loading.toml"
AREA = (6.0, 0.0, 9.0, 4.0, 3.0)
TRUCK = (0.0, 5.7, math.pi)


@pytest.fixture(autouse=True)
def _models():
    _needs("cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck")


def config(digger=(0.0, 0.0, 0.0), truck=TRUCK, area=AREA, size=(22.0, 22.0), origin=(-9.0, -9.0),
           **kw):
    return MachineSceneConfig(
        machines=(MachineEntry("digger", "cad_backhoe20", digger, "kinematic"),
                  MachineEntry("truck", "cad_truck", truck, "kinematic")),
        material="soil", cell=0.1, dig_area=area, terrain_origin=origin, terrain_size=size,
        contacts=False, **kw)


def run(cfg, plan=None, cycles=5, check=None, seconds=200.0):
    """The scene after the built-in motion; `plan`: the configuration that the motion knows."""
    scene = MachineScene(cfg)
    scene.connect()
    name, trench = trench_loading(plan or cfg)
    trench.cycles = cycles
    policy = TrenchLoading({n: m.schema for n, m in scene.machines.items()}, name, trench)
    obs, start, log = scene.observe(), scene.total_volume(), []
    for _ in range(int(20 * seconds)):
        cmds = policy.act(obs)
        for n, cmd in cmds.items():
            scene.machines[n].send_command(cmd)
        log.append(cmds["digger"].values)
        obs = scene.step(5)
        if check is not None:
            q = scene.machines["digger"].schema.named(obs["digger"].machine.values, outputs=True)
            check(obs["digger"].stamp.ns / 1e9, trench.phase,
                  {j: q[f"{j}_position"] for j in trench.spec.joints.values()})
        if policy.done:
            break
    assert scene.total_volume() == pytest.approx(start, rel=1e-12)
    return scene, policy, log


# ----------------------------------------------------------------------------- the motion
@pytest.mark.parametrize("park", [(0.0, 0.0, 0.0), (0.3, -0.3, 0.05), (-0.3, 0.3, -0.05)])
def test_the_truck_is_filled_and_never_touched(park):
    T = _pose_T(*TRUCK) @ _pose_T(*park)  # parked a little beside the plan
    truck = (T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0]))
    from coaria.robots.site_machines import site_machine
    worst = []
    scene, policy, _ = run(config(truck=truck), config(),
                           check=_truck_checker(site_machine("cad_backhoe20"), T, worst))
    trench = policy.trench
    assert policy.done and not trench.timeouts and not worst, worst[:3]
    assert trench.clear_stats["late_gated_ticks"] == 0
    # no phase ended by its own time limit
    log = [*trench.log, ("end", 1e9)]
    for limit, phase in ((3.9, "penetrate"), (14.9, "curl")):
        assert all(b[1] - a[1] < limit for a, b in itertools.pairwise(log) if a[0] == phase)
    assert scene.machines["truck"].payload_volume > (5.0 if park == (0.0, 0.0, 0.0) else 4.5)
    report = scene.dig_area_report()
    assert report["deepest_m"] == pytest.approx(1.25, abs=0.03) and report["over_pit_s"] == {}


def test_the_low_phases_wait_for_a_swing_that_is_held_over_the_truck():
    """to_dig ended by its time limit with the swing over the truck: the bucket stays high."""
    from coaria.robots.site_commands import SiteState
    _, trench = trench_loading(config())
    trench.phase, trench.t0 = "penetrate", 0.0
    q = dict(zip(("boom", "arm", "bucket"), trench.ik.solve(6.8, 4.4, 1.5, np.zeros(3)),
                 strict=True))
    for phase in ("penetrate", "dig", "curl"):
        before = trench.clear_stats["late_gated_ticks"]
        trench.phase = phase
        trench._curl_r = 5.0
        trench.act(SiteState(t=0.1, x=0.0, y=0.0, yaw=0.0, v=0.0,
                             joints={**q, "swing": math.pi / 2}))
        assert trench.clear_stats["late_gated_ticks"] == before + 1, phase


def test_the_same_motion_at_another_place():
    _, _, log = run(config(), cycles=1)
    yaw, (x, y) = math.pi / 2, (3.0, 4.0)
    T = _pose_T(x, y, yaw) @ _pose_T(*TRUCK)
    turned = config((x, y, yaw), (T[0, 3], T[1, 3], yaw + TRUCK[2]),
                    (x, y + 6.0, 4.0, 9.0, 3.0), origin=(-9.0, -5.0))
    scene, policy, log2 = run(turned, cycles=1)
    assert policy.done and np.allclose(log, log2, atol=1e-6)
    assert scene.machines["truck"].payload_volume > 0.9
    right = config(truck=(0.0, -5.7, 0.0), origin=(-9.0, -11.0))
    scene, policy, _ = run(right, cycles=1)
    assert policy.done and scene.machines["truck"].payload_volume > 0.9


@pytest.mark.parametrize("change, reason", [
    ({"truck": (0.0, 7.0, math.pi)}, "5.4 to 6 m to its left or right"),
    ({"truck": (2.0, 5.7, math.pi)}, "2.00 m ahead"),
    ({"truck": (0.0, 5.7, 2.0)}, "parallel to it"),
    ({"area": None}, "needs the ground that it digs"),
    ({"area": (6.0, 2.0, 9.0, 4.0, 3.0)}, "does not hold the trench, 5 to 8 m in front of 'digger'")])
def test_places_that_do_not_fit(change, reason):
    with pytest.raises(ValueError, match=reason):
        trench_loading(config(**change))


@pytest.mark.parametrize("y, truck_y", [(0.7, 6.1), (2.3, 8.3)])
def test_the_limits_of_the_place_belong_to_it(y, truck_y):
    trench_loading(config(digger=(0.0, y, 0.0), truck=(0.0, truck_y, math.pi),
                          area=(6.0, y, 9.0, 4.0, 3.0)))


def test_machines_that_do_not_fit():
    cfg = config()
    for machines in (cfg.machines[:1], cfg.machines * 2,
                     (dataclasses.replace(cfg.machines[0], model="cad_backhoe"), cfg.machines[1])):
        with pytest.raises(ValueError, match="needs one cad_backhoe20 and one cad_truck"):
            trench_loading(dataclasses.replace(cfg, machines=machines))


# ------------------------------------------------------------------------------ the scene
def test_machines_in_a_scene_with_it():
    truck = config().machines[1]
    with pytest.raises(ValueError, match="needs an excavator"):
        MachineScene(dataclasses.replace(config(), machines=(truck,)))
    dozer = MachineEntry("dozer", "cad_dozer", (-4.0, -4.0, 0.0), "kinematic")
    with pytest.raises(ValueError, match="'dozer': dig_area is only for scenes with excavators and"):
        MachineScene(dataclasses.replace(config(), machines=(*config().machines, dozer)))


def test_a_truck_over_the_pit_is_reported_and_a_reset_closes_it():
    scene = MachineScene(config(truck=(6.0, 5.0, 0.0)))
    scene.connect()
    t = scene.terrain
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    t.height[(abs(X - 6.0) < 3.0) & (abs(Y) < 1.9)] = -1.0
    t.revision += 1
    truck = scene.machines["truck"]
    truck.unit.y = 1.0  # over the edge
    with pytest.warns(RuntimeWarning, match="'truck' stands over a pit"):
        scene.step(5)
    assert set(scene.dig_area_report()["over_pit_s"]) == {"truck"}
    scene.reset()
    assert scene.dig_area_report()["deepest_m"] == 0.0 and scene.dig_area_report()["over_pit_s"] == {}


def test_two_excavators_dig_in_one_area():
    from test_dig_area_options import dig
    machines = tuple(MachineEntry(n, "cad_backhoe", (x, 0.0, yaw), "kinematic")
                     for n, x, yaw in (("a", 0.0, 0.0), ("b", 12.0, math.pi)))
    scene = MachineScene(dataclasses.replace(config(), machines=machines))
    scene.connect()
    start = scene.total_volume()
    dig(scene.terrain, (3.0, 4.0), (-0.5, 0.5), 0.8)
    dug = scene.total_volume()
    assert dug < start
    scene.step(20)
    assert scene.total_volume() == pytest.approx(dug, rel=1e-12)
    assert scene.dig_area_report()["over_pit_s"] == {}


def test_the_cameras_that_stand_still_look_at_the_ground_that_can_be_dug():
    from coaria.backends.scene_view import SceneView

    def poses(cfg):
        members = [SimpleNamespace(entry=m) for m in cfg.machines]
        return SceneView._overview_poses(SimpleNamespace(cfg=cfg, members=members))
    with_area, without = poses(config()), poses(config(area=None))
    assert without["top"][1] == pytest.approx((0.0, 2.85, 0.5))
    assert with_area["top"][1] == pytest.approx((5.25, 1.85, 0.5))


# --------------------------------------------------------------------- script and settings
def test_the_run_script_takes_it(monkeypatch, tmp_path, capsys):
    script, args = S.script_for(str(FILE), [])
    cfg, settings = _script(monkeypatch, tmp_path, script, *args)
    assert script == S.SCENE and tuple(cfg.dig_area) == AREA and cfg.ground_soil == "firm"
    assert settings["world"]["dig_area"] == list(AREA)
    again = tmp_path / "again.toml"  # the written settings give the same scene
    again.write_text(S._toml(settings))
    assert _script(monkeypatch, tmp_path, script, "--config", str(again))[0] == cfg
    assert _script(monkeypatch, tmp_path, script, *args, "--ground-soil", "loose")[
        0].ground_soil == "loose"
    # a policy that needs no trench takes any area
    cfg, _ = _script(monkeypatch, tmp_path, script, *args, "--policy", "idle", "--dig-area", "9",
                     "0", "3", "3", "1")
    assert tuple(cfg.dig_area) == (9.0, 0.0, 3.0, 3.0, 1.0)


@pytest.mark.parametrize("name, argv, reason", [
    ("trench_loading", ("--dig-area", "9", "0", "3", "3", "1"), "does not hold the trench"),
    ("free_scene", ("--policy", "trench"), "needs one cad_backhoe20 and one cad_truck"),
    ("free_scene", ("--ground-soil", "loose"), "--ground-soil: there is no --dig-area")])
def test_one_line_for_settings_that_do_not_fit(monkeypatch, tmp_path, capsys, name, argv, reason):
    from test_dig_area_options import _refused
    err = _refused(monkeypatch, tmp_path, capsys, S.SCENE, "--config",
                   str(ROOT / "configs" / "sim" / f"{name}.toml"), *argv)
    assert reason in err and "Traceback" not in err


# ------------------------------------------------------------------------------ ROS bridges
@pytest.mark.parametrize("cameras", [(), ("--cameras", "ego_digger")])
def test_the_scene_bridge_takes_it(cameras, capsys):
    from coaria.adapters.ros2.scene_config import describe, parse_args, scene_from_args
    argv = ["--config", str(FILE), "--motion", "kinematic", *cameras]
    a = parse_args(argv)
    assert not {"world.dig_area", "method.ground_soil"} & set(a.skipped)
    scene = scene_from_args(a)
    assert (tuple(scene.cfg.dig_area), scene.cfg.ground_soil) == (AREA, "firm")
    assert scene.terrain.diggable.any()
    assert "dig_area=6,0,9,4,3 ground_soil=firm" in "".join(describe(a, scene))
    assert parse_args([*argv, "--ground-soil", "loose"]).ground_soil == "loose"
    with pytest.raises(SystemExit):
        parse_args(["--config", str(FILE.with_name("free_scene.toml")), "--ground-soil", "loose"])
    assert "there is no --dig-area" in capsys.readouterr().err


def test_the_bridge_of_one_machine_takes_it(monkeypatch):
    from coaria.adapters.ros2 import backend as B
    from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping
    from coaria.adapters.ros2.shm_host import ShmHost
    area = (3.0, 0.0, 5.0, 3.0, 2.0)
    assert config_from_mapping({}).dig_area is None
    for value in (list(area), "3 0 5 3 2", "3,0,5,3,2"):
        c = config_from_mapping({"dig_area": value, "ground_soil": "loose"})
        assert (c.dig_area, c.ground_soil) == (area, "loose")
    for kw, reason in (({"dig_area": (1.0, 2.0)}, "must be x, y, length, width, depth"),
                       ({"ground_soil": "hard"}, "unknown soil 'hard'")):
        with pytest.raises(ValueError, match=reason):
            BridgeConfig(**kw)
    with pytest.raises(ValueError, match="--frontend cpp does not support dig_area"):
        ShmHost(BridgeConfig(dig_area=area), env={"ROS_DOMAIN_ID": "42"})
    monkeypatch.setattr(B, "importlib", SimpleNamespace(
        util=SimpleNamespace(find_spec=lambda name: object())))
    kw = {"control_mode": "joint", "motion": "kinematic", "material": "soil", "dig_area": area}
    be = B.make_backend("genesis", B.GENESIS_TICK_NS, model="cad_backhoe", **kw)
    assert be.sim.cfg.material == "soil" and be.sim.terrain.firm is not None
    assert be.sim.terrain.diggable.any() and not be.sim.cfg.piles
    loose = B.make_backend("genesis", B.GENESIS_TICK_NS, model="cad_backhoe", ground_soil="loose",
                           **kw)
    assert loose.sim.terrain.firm is None and loose.sim.terrain.diggable.any()
    for model, control in (("cad_dozer", "joint"), ("cad_wl", "machine")):
        with pytest.raises(ValueError, match=f"with pit_entry for bulldozers, not '{model}'"):
            B.make_backend("genesis", B.GENESIS_TICK_NS, model=model,
                           **{**kw, "control_mode": control,
                              "motion": "kinematic" if control == "joint" else "dynamic"})
