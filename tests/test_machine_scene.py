"""`MachineScene`: several machines on one terrain, against the single-machine backends and
against each other. No Genesis."""
import os
import shutil
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from scene_haul import check_haul, haul_config, run_haul

from coaria.backends.genesis_site import Pile, SiteSimulator
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.parts.loader_kinematics import KinematicLoader, KinematicLoaderConfig
from coaria.backends.site_joint import SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.core.contracts import Action, ClockDomain, Stamp
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.registry import list_machines
from coaria.robots.site_commands import SiteJointCommand
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

ROOT = Path(__file__).resolve().parents[1]
STEPS, TICKS = 60, 5


@pytest.fixture(autouse=True)
def _models_present():
    if not all(CAD_MODELS[m].available() for m in list_machines()):
        pytest.skip("assets/models not present")


def _inputs(k, schema):
    """Scripted inputs by step: none first, dig and drive, a gap in which the command expires,
    back off."""
    if k < 3 or 35 <= k < 42:
        return None
    work, drive = (0.4, 0.3) if k < 35 else (-0.3, -0.3)
    frac = {c.name: work if f"{c.name}_position" in schema._out_index else drive
            for c in schema.inputs}
    return {c.name: frac[c.name] * (c.hi if frac[c.name] > 0 else -c.lo) for c in schema.inputs}


def _drive(schema, obs, k, send):
    inputs = _inputs(k, schema)
    if inputs is not None:
        st = obs.stamp
        send(schema.command(st, st.ns + 100_000_000, k, **inputs))


def _run(scene, steps=STEPS, drive=None):
    """Per step the feedback of every machine and the heights, over two episodes."""
    scene.connect()
    out = []
    for _ in range(2):
        obs = scene.reset()
        for k in range(steps):
            for n, m in scene.machines.items():
                if drive is None or n in drive:
                    _drive(m.schema, obs[n], k, m.send_command)
            obs = scene.step(TICKS)
            out.append(({n: o.machine for n, o in obs.items()}, scene.terrain.height.copy()))
    scene.disconnect()
    return out


def _scene(tmp_path, machines, **kw):
    kw = {"piles": (Pile((6.0, 0.0), 2.0, 1.1, 0.5), Pile((6.0, 10.0), 2.0, 1.1, 0.5)), **kw}
    return MachineScene(MachineSceneConfig(machines=tuple(machines), out_dir=str(tmp_path), **kw))


def _package(monkeypatch, name, copy_to=None):
    """The sample package on the machine path; copy_to: a copy whose torque joint takes
    positions."""
    d = ROOT / "examples" / "machine_package" / name
    if copy_to is not None:
        d = Path(shutil.copytree(d, copy_to / name))
        manifest = d / "coaria_machine.toml"
        text = manifest.read_text()
        assert text.count('\nmode = "torque"') == 1
        manifest.write_text(text.replace('\nmode = "torque"', '\nmode = "position"'))
    monkeypatch.setenv("COARIA_MACHINE_PATH", str(d))


@pytest.mark.parametrize("model", ["cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck",
                                   "sample_excavator", "sample_mucking_loader"])
def test_one_machine_equals_the_single_machine_backend(model, tmp_path, monkeypatch):
    if model.startswith("sample"):
        _package(monkeypatch, model, tmp_path if model == "sample_mucking_loader" else None)
    cfg, _ = build_scenario(model, grain_pool=0, out_dir=str(tmp_path), motion="kinematic")
    cfg = replace(cfg, conveyor=None)
    if model == "cad_truck":  # the scene wants the whole truck on the terrain
        cfg = replace(cfg, terrain_origin=(-20.0, -8.0), terrain_size=(42.0, 16.0))
    be = SiteJointBackend(SiteSimulator(cfg))
    scene = MachineScene(MachineSceneConfig(
        machines=(MachineEntry("m", model, cfg.start,
                               motion="kinematic"),), piles=cfg.piles, material=cfg.material,
        terrain_origin=cfg.terrain_origin, terrain_size=cfg.terrain_size, cell=cfg.cell,
        out_dir=str(tmp_path / "scene")))
    assert scene.machines["m"].schema == be.schema
    new = _run(scene)
    be.connect()
    k0, moved = 0, 0.0
    for _ in range(2):
        obs = be.reset()
        for k in range(STEPS):
            _drive(be.schema, obs, k, be.send_command)
            obs = be.step(TICKS)
            fb, height = new[k0]
            a, b = fb["m"], obs.machine
            assert (a.values, a.command_state, a.last_sequence, a.applied_inputs) == \
                (b.values, b.command_state, b.last_sequence, b.applied_inputs)
            assert a.stamp.ns == b.stamp.ns
            assert np.array_equal(height, be.sim.terrain.height)
            moved = max(moved, abs(b.values[0]))
            k0 += 1
    assert moved > 0.05


def _same(a, b, name):
    for (fa, _), (fb, _) in zip(a, b, strict=True):
        x, y = fa[name], fb[name]
        assert (x.values, x.command_state, x.stamp) == (y.values, y.command_state, y.stamp)


@pytest.mark.parametrize("models", [("cad_backhoe", "cad_dozer"), ("cad_wl", "cad_backhoe"),
                                    ("cad_backhoe", "cad_backhoe"), ("cad_wl", "cad_wl")],
                         ids="-".join)
def test_machines_far_apart_do_not_change_each_other(models, tmp_path):
    a = MachineEntry("a", models[0], (0.0, 0.0, 0.0), motion="kinematic")
    b = MachineEntry("b", models[1], (0.0, 10.0, 0.0), motion="kinematic")
    both, only_a, only_b = (_run(_scene(tmp_path, m)) for m in ((a, b), (a,), (b,)))
    _same(both, only_a, "a")
    _same(both, only_b, "b")
    # y < 5 belongs to machine a, the rest to b
    j = int((5.0 + 15.0) / 0.2)
    for (_, h), (_, ha), (_, hb) in zip(both, only_a, only_b, strict=True):
        assert np.array_equal(h[:, :j], ha[:, :j]) and np.array_equal(h[:, j:], hb[:, j:])


def test_empty_scene_runs(tmp_path):
    scene = _scene(tmp_path, ())
    scene.connect()
    assert scene.reset() == {} and scene.step(7) == {}
    assert scene.stamp().ns == 7 * scene.tick_ns and scene.machine_contacts() == {}


def test_every_kind_digs_with_a_closed_ledger(tmp_path):
    ms = [MachineEntry("loader", "cad_wl", (0.0, 0.0, 0.0), motion="kinematic"),
          MachineEntry("digger", "cad_backhoe", (2.4, 10.0, 0.0), motion="kinematic"),
          MachineEntry("dozer", "cad_dozer", (0.0, -9.0, 0.0), motion="kinematic"),
          MachineEntry("truck", "cad_truck", (22.0, 8.0, 0.0), motion="kinematic")]
    scene = _scene(tmp_path, ms, piles=(Pile((8.0, 0.0), 2.0, 1.1, 0.5),
                                        Pile((6.0, 10.0), 2.0, 1.1, 0.5),
                                        Pile((5.0, -9.0), 1.5, 0.8, 0.3)))
    scene.connect()
    v0, h0 = scene.total_volume(), scene.terrain.height.copy()
    assert v0 > 5.0
    low = {"digger": {"boom": -0.5, "bucket": 0.4}, "dozer": {"lift": 0.5}}
    obs, full = scene.observe(), dict.fromkeys(scene.machines, 0.0)
    for k in range(120):
        for n, m in scene.machines.items():
            roles = low.get(n, {})
            spec = m.unit.spec
            inputs = {}
            for c in m.schema.inputs:
                role = next((r for r, j in getattr(spec, "joints", {}).items() if j == c.name),
                            None)
                inputs[c.name] = (roles.get(role, 0.0) if c.name in m.work_joints
                                  else 0.0 if n == "digger" else 0.4) * c.hi
            st = obs[n].stamp
            m.send_command(m.schema.command(st, st.ns + 100_000_000, k, **inputs))
        obs = scene.step(TICKS)
        for n, gt in scene.ground_truth().items():
            full[n] = max(full[n], gt["payload_volume"])
        assert scene.total_volume() == pytest.approx(v0, abs=1e-6)
    assert not np.array_equal(scene.terrain.height, h0)
    assert full["loader"] > 0.1 and full["digger"] > 0.02 and full["truck"] == 0.0
    assert all(o.machine.values != obs["truck"].machine.values for n, o in obs.items()
               if n != "truck")


# ------------------------------------------------------------------ the wheel loader
def _loader(out_dir):
    u = KinematicLoader(KinematicLoaderConfig(), MATERIALS["crushed_stone"], out_dir)
    t = HeightfieldTerrain(40.0, 30.0, 0.2, (-10.0, -15.0), MATERIALS["crushed_stone"])
    t.add_pile((8.0, 0.0), 2.0, 1.1, 0.5)
    u.reset(t)
    u.place(t)
    return u, t


def test_loader_moves_alike_under_an_action_and_joint_rates(tmp_path):
    (a, ta), (b, tb) = _loader(tmp_path / "a"), _loader(tmp_path / "b")
    s, r = a.spec, a.spec.wheel_radius
    dt, period = 0.01, 10_000_000
    rates = {s.steer_joint: 0.2, s.boom_joint: 0.1, s.bucket_joint: 0.3,
             **dict.fromkeys(s.wheel_joints, 1.5 / r)}
    b.send(SiteJointCommand(rates))
    for k in range(400):
        a.action = Action(Stamp(k * period, ClockDomain.SIM, 0), (k + 1) * period, k, 1.5,
                          a.q[s.steer_joint] + 0.2 * dt, 0.1, 0.3)
        for u, t in ((a, ta), (b, tb)):
            u.tick(dt, k * period, t)
    assert a.x > 4.0 and a.yaw > 0.1
    assert (b.x, b.y, b.yaw, b.v) == pytest.approx((a.x, a.y, a.yaw, a.v), abs=1e-9)
    assert b.q == pytest.approx(a.q, abs=1e-9)
    assert np.allclose(ta.height, tb.height, atol=1e-9)


def test_loader_rates_are_limited_and_the_fallback_stops_it(tmp_path):
    u, t = _loader(tmp_path)
    s, c = u.spec, u.cfg
    u.send(SiteJointCommand({s.boom_joint: 9.0, s.steer_joint: -9.0,
                             **dict.fromkeys(s.wheel_joints, 99.0)}))
    for k in range(250):
        u.tick(0.01, k * 10_000_000, t)
        assert abs(u.v) <= c.max_speed + 1e-9
        assert u.q[s.boom_joint] <= c.boom_rate * (k + 1) * 0.01 + 1e-9
    assert u.v == pytest.approx(c.max_speed)
    assert u.drive_velocity() == pytest.approx([c.max_speed / s.wheel_radius] * 4)
    held = {j: u.q[j] for j in (s.steer_joint, s.boom_joint, s.bucket_joint)}
    u.send(SiteJointCommand({}, hold=True))
    for k in range(250):
        u.tick(0.01, k * 10_000_000, t)
    assert u.v == 0.0 and {j: u.q[j] for j in held} == held


# ------------------------------------------------------------------ configuration
def test_contacts_name_the_pair_that_met(tmp_path):
    ms = [MachineEntry("a", "cad_dozer", (0.0, 0.0, 0.0), motion="kinematic"),
          MachineEntry("b", "cad_backhoe", (9.0, 0.0, 0.0), motion="kinematic"),
          MachineEntry("c", "cad_dozer", (0.0, 10.0, 0.0), motion="kinematic")]
    scene = _scene(tmp_path, ms, piles=())
    _run(scene, steps=1)
    assert scene.machine_contacts() == {}
    scene.connect()
    obs = scene.reset()
    for k in range(120):
        m, st = scene.machines["a"], obs["a"].stamp
        m.send_command(m.schema.command(st, st.ns + 100_000_000, k,
                                        **{d: m.schema.inputs[-1].hi * 0.5 for d in m.drives}))
        obs = scene.step(TICKS)
    met = scene.machine_contacts()
    assert list(met) == ["a/b"] and met["a/b"]["min_gap_m"] < 0.15
    assert 0.0 < met["a/b"]["first_s"] <= met["a/b"]["last_s"]


@pytest.mark.parametrize("entry, match", [
    ({"model": "cad_nothing"}, "unknown model 'cad_nothing'.*cad_wl"),
    ({"name": "loader-1"}, "letters, digits"),
    ({"name": "1st"}, "letters, digits"),
    ({"motion": "rigid"}, "unknown motion model 'rigid'"),
    ({"pose": (0.0, float("nan"), 0.0)}, "finite"),
    ({"joints": {"no_role": 0.1}}, "no joints.*no_role.*boom"),
    ({"joints": {"boom": 9.0}}, r"'m': joints\['boom'\] = 9 is outside"),
    ({"joints": {"boom": float("nan")}}, r"joints\['boom'\] = nan is outside"),
    ({"model": "cad_wl", "joints": {"boom": 0.1}}, "starts with its joints"),
])
def test_refused_machines(entry, match, tmp_path):
    e = MachineEntry(**{"motion": "kinematic", "name": "m", "model": "cad_backhoe", **entry})
    with pytest.raises(ValueError, match=match):
        _scene(tmp_path, (e,))


def test_a_machine_without_a_dynamic_model_is_refused(tmp_path, monkeypatch):
    from coaria.backends import machine_scene
    monkeypatch.setattr(machine_scene, "is_physical_site_machine", lambda model: False)
    _scene(tmp_path, (MachineEntry("m", "cad_dozer", motion="kinematic"),))
    with pytest.raises(ValueError, match="'m': cad_dozer has no dynamic motion model"):
        _scene(tmp_path, (MachineEntry("m", "cad_dozer", motion="dynamic"),))


def test_refused_settings(tmp_path):
    twice = (MachineEntry("m", "cad_backhoe", motion="kinematic"),
             MachineEntry("m", "cad_dozer", motion="kinematic"))
    with pytest.raises(ValueError, match="more than once: m"):
        _scene(tmp_path, twice)
    with pytest.raises(ValueError, match="unknown material 'butter'"):
        _scene(tmp_path, (), material="butter")
    with pytest.raises(ValueError, match="physics_hz"):
        _scene(tmp_path, (), physics_hz=110)


def test_a_wheel_loader_package_joins(tmp_path, monkeypatch):
    _package(monkeypatch, "sample_wheel_loader")
    scene = _scene(tmp_path, (MachineEntry("m", "sample_wheel_loader",
                                           motion="kinematic"),), piles=())
    out = _run(scene, steps=20)
    assert scene.machines["m"].schema.id == "sample_wheel_loader_joints/0.1"
    assert max(abs(v) for v in out[-1][0]["m"].values) > 0.05


def test_torque_joints_are_refused(tmp_path, monkeypatch):
    _package(monkeypatch, "sample_mucking_loader")
    with pytest.raises(ValueError, match="torque"):
        _scene(tmp_path, (MachineEntry("m", "sample_mucking_loader", motion="kinematic"),))
    m = _scene(tmp_path, (MachineEntry("m", "sample_mucking_loader", motion="dynamic"),),
               piles=()).machines["m"]
    assert m.dynamic


def test_no_genesis_import(tmp_path):
    code = ("import sys\nfrom coaria.backends.machine_scene import *\n"
            "s = MachineScene(MachineSceneConfig(machines=(MachineEntry('a', 'cad_wl', motion='kinematic'),\n"
            f"    MachineEntry('b', 'cad_dozer', (0., 9., 0.), 'kinematic')), out_dir={str(tmp_path)!r}))\n"
            "s.connect(); s.step(5)\nassert 'genesis' not in sys.modules\n")
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    r = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True,
                       check=False)
    assert r.returncode == 0, r.stderr


@pytest.mark.parametrize("poses, match", [
    ({"a": (-4.0, 6.0, 0.0), "b": (-2.0, 6.5, 0.3)}, "'a' and 'b' overlap at the start"),
    ({"a": (0.0, 0.0, 0.0), "b": (6.0, 0.0, 0.0)}, "'b': starts with a wheel or track on a pile"),
    ({"a": (-10.5, 0.0, 0.0)}, "'a': starts outside the terrain .x -10 to 30 m, y -15 to 15 m"),
    ({"a": (0.0, 14.8, 0.0)}, "'a': starts outside the terrain"),
])
@pytest.mark.parametrize("model", ["cad_wl", "cad_backhoe20", "cad_truck"])
def test_refused_start(poses, match, model, tmp_path):
    with pytest.raises(ValueError, match=match):
        _scene(tmp_path, [MachineEntry(n, model, p, motion="kinematic") for n, p in poses.items()])


@pytest.mark.parametrize("kw, match", [
    ({"piles": (Pile((3.6, 0.0), 1.2, 0.8, 1.0),)}, "starts with a wheel or track on a pile"),
    ({"terrain_size": (13.2, 30.0)}, "'t': starts outside the terrain"),
])
def test_front_wheels_of_a_truck_are_checked(kw, match, tmp_path):
    with pytest.raises(ValueError, match=match):
        _scene(tmp_path, (MachineEntry("t", "cad_truck",
                                       motion="kinematic"),), **{"piles": (), **kw})


@pytest.mark.parametrize("pile", [Pile((650.0, 0.0), 2.0, 1.0), Pile((29.0, 0.0), 2.0, 1.0),
                                  Pile((0.0, 10.0), 2.0, 1.0, 0.0, 8.0)])
def test_refused_pile(pile, tmp_path):
    with pytest.raises(ValueError, match=r"the pile at \(.*\) reaches outside the terrain"):
        _scene(tmp_path, (), piles=(pile,))


def test_time_of_every_machine_is_measured(tmp_path):
    for model in ("cad_wl", "cad_backhoe"):
        scene = _scene(tmp_path, (MachineEntry("m", model, motion="kinematic"),), piles=())
        scene.connect()
        scene.step(20)
        assert scene.timing["machine"] > 0.0, model


def test_no_material_flows_into_the_other_tools(tmp_path, monkeypatch):
    """`HeightfieldTerrain.other_blocked`: during a tool's tick the cells of the others, during the
    relaxation those of all, else none."""
    ms = (MachineEntry("a", "cad_backhoe", motion="kinematic"),
          MachineEntry("b", "cad_dozer", (0.0, 9.0, 0.0), motion="kinematic"),
          MachineEntry("t", "cad_truck", (0.0, -9.0, 0.0), motion="kinematic"))
    scene = _scene(tmp_path, ms, piles=())
    scene.connect()
    t, seen = scene.terrain, []
    cells = {n: np.zeros(t.height.shape, bool) for n in "ab"}
    cells["a"][3, 4], cells["b"][5, 6] = True, True

    def note(name):
        out = t.other_blocked
        seen.append((name, None if out is None else sorted(map(tuple, np.argwhere(out)))))
    for n, m in scene.machines.items():
        m.slot.shove_blocked = cells.get(n)
        monkeypatch.setattr(m, "tick", lambda dt, ns, terrain, n=n: note(n))
    monkeypatch.setattr(t, "relax", lambda iterations: note(("relax", iterations)))
    scene.step(2)  # relaxed in the first tick
    tools = [("a", [(5, 6)]), ("b", [(3, 4)]), ("t", [(3, 4), (5, 6)])]
    assert seen == [*tools, (("relax", 2), [(3, 4), (5, 6)]), *tools]
    assert t.other_blocked is None


def test_a_tool_may_start_over_another_machine(tmp_path):
    ms = (MachineEntry("a", "cad_backhoe20", (0.0, 0.0, 0.0), motion="kinematic"),
          MachineEntry("b", "cad_dozer", (6.5, 0.0, 1.57), motion="kinematic"))
    _scene(tmp_path, ms, piles=())


def test_fixed_camera_with_the_name_of_an_own_one(tmp_path):
    with pytest.raises(ValueError, match=r"camera_fixed: \['ego_m'\] are names"):
        _scene(tmp_path, (MachineEntry("m", "cad_backhoe",
                                       motion="kinematic"),), piles=(), cameras=("ego_m",),
               camera_fixed={"ego_m": ((0.0, -20.0, 5.0), (0.0, 0.0, 1.0))})


def test_sample_policy_holds_and_swings_position_joints_around_their_start(tmp_path, monkeypatch):
    from coaria.policies.scene_sample import SceneSample
    _package(monkeypatch, "sample_mucking_loader", tmp_path)
    e = MachineEntry("m", "sample_mucking_loader", joints={"steer": 0.3, "side_dump": 0.2},
                     motion="kinematic")
    for fraction in (0.0, 0.1):
        scene = _scene(tmp_path, (e,), piles=())
        scene.connect()
        obs = scene.observe()
        q0, policy = dict(scene.machines["m"].unit.q), SceneSample(
            {"m": scene.machines["m"].schema}, fraction)
        far = 0.0
        for _ in range(160):
            for n, cmd in policy.act(obs).items():
                scene.machines[n].send_command(cmd)
            obs = scene.step(TICKS)
            q = scene.machines["m"].unit.q
            far = max(far, *(abs(q[j] - q0[j]) for j in scene.machines["m"].work_joints))
        assert far == 0.0 if fraction == 0.0 else far > 0.02
        assert all(abs(q[j] - q0[j]) < 0.05 for j in scene.machines["m"].work_joints)


@pytest.mark.parametrize("kw, match", [
    ({"cameras": ("side",)}, r"unknown cameras \['side'\].*overview, top, follow_m, ego_m, gate"),
    ({"cameras": ("top", "top")}, "named twice"),
    ({"cameras": ("top",), "camera_hz": 30}, "camera_hz must divide physics_hz"),
    ({"cameras": ("top",), "render_mode": "async"}, "render_mode must be one of"),
    ({"cameras": ("top",), "render_mode": "deferred", "show_viewer": True}, "no show_viewer"),
    ({"cameras": ("top",), "render_mode": "split", "show_viewer": True}, "no show_viewer"),
    ({"cameras": ("top",), "depth_cameras": ("ego_m",)}, "depth_cameras"),
    ({"cameras": ("top",), "renderer": "nyx", "render_mode": "split"}, "not offered with.*split"),
    ({"cameras": ("top",), "renderer": "nyx", "show_viewer": True}, "not offered with show_viewer"),
    ({"cameras": ("ego_m",), "renderer": "nyx", "depth_cameras": ("ego_m",)}, "depth_cameras: "),
    ({"cameras": ("top",), "renderer": "raytracer", "render_mode": "split"}, "not the ray tracer"),
    ({"cameras": ("top",), "terrain_size": (70.0, 50.0)}, "does not fit on the floor.*'pit'"),
])
def test_refused_pictures(kw, match, tmp_path):
    with pytest.raises(ValueError, match=match):
        _scene(tmp_path, (MachineEntry("m", "cad_backhoe", motion="kinematic"),), piles=(),
               camera_fixed={"gate": ((0.0, -20.0, 5.0), (0.0, 0.0, 1.0))}, **kw)


# ------------------------------------------------------------------ the bed of a dump truck
def test_an_excavator_fills_a_truck_that_carries_and_tips(tmp_path):
    scene = MachineScene(haul_config("kinematic", out_dir=str(tmp_path)))
    scene.connect()
    v0 = scene.total_volume()
    log = run_haul(scene)
    check_haul(log, v0, scene.terrain.xs)
    part = run_haul(scene, 380)  # a reset, then one with a load in the bed
    assert scene.ground_truth()["truck"]["payload_volume"] > 0.1
    again = run_haul(scene, 380)
    for a, b, c in zip(log, part, again, strict=False):
        assert a[0]["truck"].values == b[0]["truck"].values == c[0]["truck"].values
        assert a[1] == b[1] == c[1]
        assert np.array_equal(a[2], b[2]) and np.array_equal(a[2], c[2])


def test_every_truck_has_a_bed_of_its_own(tmp_path):
    ms = [MachineEntry(n, "cad_truck", (0.0, y, 0.0), motion="kinematic")
          for n, y in (("a", 0.0), ("b", 6.0))]
    scene = _scene(tmp_path, ms, piles=())
    scene.connect()
    v0 = scene.total_volume()
    scene.machines["b"].bed.load.add(np.array([2.3, 0.9]), 5.0)  # heaped against a side board
    for _ in range(20):
        scene.step(TICKS)
    gt = scene.ground_truth()
    assert gt["a"]["payload_volume"] == 0.0 and 1.5 < gt["b"]["payload_volume"] < 4.9
    assert scene.total_volume() == pytest.approx(v0 + 5.0, abs=1e-9)
    h = scene.terrain.height.sum(axis=0)
    assert 7.4 < h @ scene.terrain.ys / h.sum() < 8.2  # over that board, onto the ground beside it


@pytest.mark.parametrize(("model", "spec"), [("cad_backhoe", "sample_skid_drive"),
                                             ("cad_backhoe", "identity"),
                                             ("cad_truck", "sample_skid_drive")])
def test_a_converter_in_a_scene_equals_that_of_one_machine(model, spec, tmp_path):
    """The same commands give the same feedback, also while one expires and after a refused one."""
    from coaria.joint_io import ConvertingBackend, ConvertingScene, load_converter
    cfg, _ = build_scenario(model, grain_pool=0, out_dir=str(tmp_path), motion="kinematic")
    cfg = replace(cfg, conveyor=None, terrain_origin=(-20.0, -8.0), terrain_size=(42.0, 16.0))
    inner = SiteJointBackend(SiteSimulator(cfg))
    be = ConvertingBackend(inner, load_converter(spec, inner.machine_info()))
    scene = ConvertingScene(MachineScene(MachineSceneConfig(
        machines=(MachineEntry("m", model, cfg.start, motion="kinematic"),
                  MachineEntry("other", "cad_dozer", (14.0, 0.0, 0.0), motion="kinematic")),
        piles=cfg.piles, material=cfg.material, terrain_origin=cfg.terrain_origin,
        terrain_size=cfg.terrain_size, cell=cfg.cell, out_dir=str(tmp_path / "scene"))),
        {"m": spec})
    m = scene.machines["m"]
    assert m.schema == be.schema and (m.name, m.model) == ("m", model)
    assert scene.machines["other"].schema.id == "cad_dozer_joints/0.1"  # as without a converter
    be.connect()
    scene.connect()
    states = set()
    for _ in range(2):
        a, b = be.reset(), scene.reset()
        for k in range(STEPS):
            _drive(be.schema, a, k, be.send_command)
            _drive(m.schema, b["m"], k, m.send_command)
            if k == 20:  # an old sequence
                for obs, send in ((a, be.send_command), (b["m"], m.send_command)):
                    with pytest.raises(ValueError):
                        send(m.schema.command(obs.stamp, obs.stamp.ns + 10**8, 1))
            a, b = be.step(TICKS), scene.step(TICKS)
            x, y = a.machine, b["m"].machine
            assert (x.values, x.command_state, x.last_sequence, x.applied_inputs, x.schema_id,
                    x.stamp.ns) == (y.values, y.command_state, y.last_sequence, y.applied_inputs,
                                    y.schema_id, y.stamp.ns)
            assert y.schema_id == m.schema.id
            states.add(y.command_state)
    assert len(states) == 3  # none, active, expired
    assert m.conversion.counters == be.counters and m.conversion.counters["rejected"] == 2


def test_converters_that_do_not_fit(tmp_path):
    from coaria.joint_io import ConvertingScene
    scene = _scene(tmp_path, (MachineEntry("a", "cad_backhoe", motion="kinematic"),))
    with pytest.raises(ValueError, match="unknown machine b"):
        ConvertingScene(scene, {"b": "identity"})
    with pytest.raises(ValueError, match="machine 'a': unknown joint converter"):
        ConvertingScene(scene, {"a": "nothing"})


def test_wheel_loader_description_equals_that_of_its_backend(tmp_path):
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.joint_io import wheel_loader_info
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", control_mode="joint",
                                                   grain_pool=0, out_dir=str(tmp_path / "wl")))
    m = _scene(tmp_path, (MachineEntry("a", "cad_wl", motion="kinematic"),)).machines["a"]
    assert m.machine_info() == wheel_loader_info(be)
