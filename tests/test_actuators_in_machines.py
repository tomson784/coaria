"""`actuators` of the machines: every kind and motion model answers with the set delay, in every
form of command. Provisional simulation values, not machine data."""
import math
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.parts.loader_kinematics import KinematicLoader, KinematicLoaderConfig
from coaria.backends.site_config import SiteConfig
from coaria.backends.site_unit import CrawlerUnit, TruckUnit, make_site_unit
from coaria.core.contracts import Action, ClockDomain, Stamp
from coaria.core.joint_response import ActuatorConfig
from coaria.core.machine_io import ActuatorSpec
from coaria.robots.site_commands import SiteDriveCommand, SiteJointCommand
from coaria.robots.site_machines import site_machine
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

DT = 0.01
DEAD = 5  # ticks
LAG = ActuatorConfig("per_joint", {"default": ActuatorSpec("deadtime", deadtime_s=DEAD * DT)})
SMOOTH = ActuatorConfig("per_joint", {"default": ActuatorSpec("deadtime_lag", 0.05, 0.1)})
SITE = ("cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck")


def flat():
    return HeightfieldTerrain(20.0, 20.0, 0.2, (-10.0, -10.0), MATERIALS["crushed_stone"])


def unit(machine, motion="kinematic", actuators=LAG):
    spec = site_machine(machine)
    cfg = SiteConfig(machine=machine, motion=motion, actuators=actuators)
    u = make_site_unit(cfg, spec, spec.kinematics(), MATERIALS["crushed_stone"],
                       {"machine": 0.0, "terrain": 0.0})
    t = flat()
    u.reset(t)
    return u, t


def run(u, t, n, t_ns=0):
    """State after each of n ticks."""
    out = []
    for _ in range(n):
        u.tick(DT, t_ns, t)
        out.append(dict(u.q, v=u.v))
    return out


@pytest.mark.parametrize("machine", SITE)
def test_kinematic_machine_follows_the_same_way_later(machine):
    """A dead time shifts the motion of joints and travel by its ticks, for both commands."""
    s = site_machine(machine)
    role, joint = list(s.joints.items())[-1]
    sign = -1.0 if machine == "cad_truck" else 1.0  # the bed tips in the negative direction
    rate = sign * 0.5 * s.joint_speed[role]
    from coaria.backends.site_joint import drive_layout
    commands = [SiteDriveCommand(0.5, 0.0, {role: rate}),
                SiteJointCommand({joint: rate, **dict.fromkeys(drive_layout(machine).names, 1.0)})]
    for cmd in commands:
        tracks = []
        for a in (None, LAG):
            u, t = unit(machine, actuators=a)
            u.send(cmd)
            moving = run(u, t, 20)
            u.send(type(cmd)())
            tracks.append(moving + run(u, t, 20))
        now, late = ([(x[joint], x["v"]) for x in tr] for tr in tracks)
        assert now[0][0] != now[-1][0] and max(abs(v) for _, v in now) > 0
        assert np.allclose(late[DEAD:], now[:-DEAD], atol=1e-12)
        assert np.allclose(late[:DEAD], [(late[0][0], 0.0)] * DEAD, atol=1e-12)


def test_kinematic_expiry_runs_out_and_reset_forgets():
    u, t = unit("cad_backhoe")
    rate = {"boom_joint": 0.2}
    u.send(SiteJointCommand(rate))
    first = run(u, t, 20)
    u.send(SiteJointCommand({}, hold=True))
    after = [x["boom_joint"] for x in run(u, t, 10)]
    q = first[-1]["boom_joint"]
    assert after[DEAD - 1] == pytest.approx(q + 0.2 * DEAD * DT)
    assert after[-1] == after[DEAD - 1]
    u.send(SiteJointCommand(rate))
    run(u, t, 3)
    u.reset(t)
    u.send(SiteJointCommand(rate))
    assert run(u, t, 20) == first


class Body:
    """Records the actuator targets of a dynamic unit."""

    roles = ()

    def __init__(self, roles=()):
        self.roles, self.calls = list(roles), []

    def reaction(self, *a):
        pass

    def command(self, *a):
        self.calls.append(("command", [np.asarray(x, float).copy() for x in a]))

    command_tracks = command_wheels = command

    def track_velocity(self):
        return 0.0, 0.0

    def wheel_velocity(self):
        return np.zeros(6)


@pytest.mark.parametrize("machine", SITE)
def test_dynamic_machine_gets_the_command_later(machine):
    from coaria.backends.site_joint import drive_layout
    s = site_machine(machine)
    role, joint = list(s.joints.items())[-1]
    rate = 0.5 * s.joint_speed[role]
    for cmd in (SiteDriveCommand(0.5, 0.1, {role: rate}),
                SiteJointCommand({joint: rate, **dict.fromkeys(drive_layout(machine).names, 1.0)})):
        calls = []
        for a in (None, LAG):
            u, t = unit(machine, "dynamic", a)
            assert isinstance(u, TruckUnit if machine == "cad_truck" else CrawlerUnit)
            u.phys = Body(s.joints)
            u.send(cmd)
            for _ in range(12):
                u.tick(DT, 0, t)
            calls.append(u.phys.calls)
            assert u.cmd is cmd  # what was sent stays readable
        now, late = calls
        assert any(np.any(x) for x in now[0][1][:-1])
        assert not any(np.any(x) for _, c in late[:DEAD] for x in c[:-1])
        for (_, a), (_, b) in zip(now, late[DEAD:], strict=False):
            assert all(np.array_equal(x, y) for x, y in zip(a, b, strict=True))


def test_custom_machine_by_drive_mode(monkeypatch):
    """Position: the target itself is delayed, approached without overshoot; hold keeps the joint."""
    from pathlib import Path

    from coaria.machines import package as P
    root = Path(__file__).resolve().parents[1]
    monkeypatch.setenv(P.ENV_VAR,
                       str(root / "examples" / "machine_package" / "sample_mucking_loader"))
    s = site_machine("sample_mucking_loader")
    steer, gate = s.joints["steer"], s.joints["side_dump"]

    class Custom(Body):
        def command_drive(self, lay, rates, values, hold, w, dt):
            hold = np.broadcast_to(hold, len(self.roles))
            self.calls.append((dict(rates), values.copy(), hold.copy()))

    u, t = unit("sample_mucking_loader", "dynamic", SMOOTH)
    u.phys = Custom(s.joints)
    u.q[steer] = 0.1
    u.send(SiteJointCommand({steer: 0.3, gate: 1000.0, "drive": 1.0}))
    for _ in range(100):
        u.tick(DT, 0, t)
    i, k = u.phys.roles.index("steer"), u.phys.roles.index("side_dump")
    # the joint is held until its command is there: never a torque joint without a torque
    assert all(h[i] and h[k] for _, _, h in u.phys.calls[:5])
    assert not any(h.any() for _, _, h in u.phys.calls[5:])
    got = [v for _, v, _ in u.phys.calls[5:]]
    assert 0.1 < got[0][i] < 0.15 and got[0][k] == pytest.approx(1000.0)
    assert got[-1][i] == pytest.approx(0.3, abs=1e-3) and max(v[i] for v in got) <= 0.3
    u.q[steer] = 0.25
    u.send(SiteJointCommand({}, hold=True))
    u.tick(DT, 0, t)
    rates, _, hold = u.phys.calls[-1]
    assert hold.all() and rates["drive"] > 0.9  # the drive runs out


def test_a_response_without_values_changes_nothing():
    """Also not for wheels faster than the joint command schema allows (the trucks of the
    fleet)."""
    from coaria.policies.truck_route import wheel_command
    from coaria.robots.dump_truck import truck_spec
    calls = []
    for a in (None, ActuatorConfig("per_joint")):
        u, t = unit("cad_truck", "dynamic", a)
        u.phys = Body()
        u.send(wheel_command(truck_spec("cad_truck"), 4.0, 0.3))
        u.tick(DT, 0, t)
        calls.append(u.phys.calls[0][1])
    assert np.ptp(calls[0][0]) > 0
    assert all(np.array_equal(x, y) for x, y in zip(*calls, strict=True))


def test_hold_reaches_an_own_model_of_the_dynamic_loader(tmp_path):
    f = tmp_path / "own.py"
    f.write_text("from coaria.core.joint_response import PerJointResponse\n\n"
                 "class Own(PerJointResponse):\n"
                 "    def step(self, u, q, dq, hold):\n"
                 "        self.hold = hold\n"
                 "        return super().step(u, q, dq, hold)\n")
    u, _ = dynamic_loader(ActuatorConfig(f"{f}:Own"), tmp_path)
    for hold in (False, True):
        u.apply_joint([0.0] * 7, DT, hold)
        assert u.response._model.hold is hold


def test_dynamic_loader_without_a_valid_action(tmp_path):
    u, _ = dynamic_loader(LAG, tmp_path)
    a = Action(Stamp(0, ClockDomain.SIM, 0), 10**9, 0, 1.0, 0.3, 0.2, 0.0)
    for _ in range(20):
        u.apply_action(a, DT)
    steer, boom, v = u.targets[0], u.targets[1], u.wheel_target
    for _ in range(DEAD):
        u.apply_action(None, DT)
    assert u.targets[0] == steer and u.wheel_target > v
    assert u.targets[1] == pytest.approx(boom + 0.2 * DEAD * DT)
    boom = u.targets[1]
    u.apply_action(None, DT)
    assert u.targets[1] == boom
    for _ in range(20):
        u.apply_action(a, DT)
    u.targets[:], u.wheel_target = 0.0, 0.0
    u.release_commands()
    for _ in range(DEAD):
        u.apply_action(a, DT)
    assert not u.targets.any() and u.wheel_target == 0.0


# ------------------------------------------------------------------ wheel loader
def loader(tmp_path, actuators=LAG):
    k = KinematicLoader(KinematicLoaderConfig(actuators=actuators), MATERIALS["crushed_stone"],
                        tmp_path)
    t = flat()
    k.place(t)
    return k, t


def test_kinematic_loader_follows_later(tmp_path):
    k, _ = loader(tmp_path)
    s = k.spec
    st = Stamp(0, ClockDomain.SIM, 0)
    joint = SiteJointCommand({s.steer_joint: 0.2, s.boom_joint: 0.2,
                              **dict.fromkeys(s.wheel_joints, 1.0)})
    for action in (True, False):
        tracks = []
        for a in (None, LAG):
            k, t = loader(tmp_path, a)
            if action:
                k.action = Action(st, 10**9, 0, 1.0, 0.3, 0.2, 0.0)
            else:
                k.send(joint)
            out = []
            for _ in range(25):
                k.advance(DT, 0, t)
                out.append((k.v, k.q[s.steer_joint], k.q[s.boom_joint]))
            tracks.append(out)
        now, late = tracks
        assert all(x != 0 for x in now[-1])
        assert np.allclose(late[DEAD:], now[:-DEAD], atol=1e-12)
        assert np.allclose(late[:DEAD], 0.0, atol=1e-12)


def test_kinematic_loader_without_a_valid_action(tmp_path):
    k, t = loader(tmp_path)
    s = k.spec
    k.action = Action(Stamp(0, ClockDomain.SIM, 0), 1000, 0, 1.0, 0.3, 0.2, 0.0)
    for _ in range(20):
        k.advance(DT, 0, t)
    steer, boom = k.q[s.steer_joint], k.q[s.boom_joint]
    for _ in range(10):
        k.advance(DT, 2000, t)
    assert k.q[s.steer_joint] == steer  # an angle target: held at once
    assert k.q[s.boom_joint] == pytest.approx(boom + 0.2 * DEAD * DT)


def dynamic_loader(actuators, tmp_path):
    """The simulated wheel loader on an entity that stands still and records its targets."""
    from coaria.backends.fleet_physical import PhysicalLoader
    u = PhysicalLoader(KinematicLoaderConfig(actuators=actuators), MATERIALS["crushed_stone"],
                       tmp_path)
    n = 7
    log = []
    u.entity = SimpleNamespace(
        get_dofs_position=lambda *a: np.zeros(n), get_dofs_velocity=lambda *a: np.zeros(n),
        control_dofs_position=lambda x, d: log.append(np.array(x, float)),
        control_dofs_velocity=lambda x, d: log.append(np.array(x, float)),
        control_dofs_position_velocity=lambda x, v, d: log.append(np.concatenate([x, v])))
    u.d = SimpleNamespace(wheel_dofs=[3, 4, 5, 6], arm_dofs=[0, 1, 2], arm_lo=np.full(3, -1.0),
                          arm_hi=np.full(3, 1.0))
    return u, log


@pytest.mark.parametrize("form", ["action", "joint"])
def test_dynamic_loader_gets_the_command_later(form, tmp_path):
    logs = []
    for a in (None, LAG):
        u, log = dynamic_loader(a, tmp_path)
        for _ in range(12):
            if form == "action":
                u.apply_action(Action(Stamp(0, ClockDomain.SIM, 0), 10**9, 0, 1.0, 0.3, 0.2, 0.1),
                               DT)
            else:
                u.apply_joint([0.2, 0.2, 0.1, 1.0, 1.0, 1.0, 1.0], DT)
        logs.append(log)
    now, late = logs
    assert all(np.any(x) for x in now[:2])
    assert not any(np.any(x) for x in late[:2 * DEAD])
    assert all(np.allclose(x, y, atol=1e-12)
               for x, y in zip(now, late[2 * DEAD:], strict=False))


def test_a_smoothed_rate_ends_in_the_hold_of_the_loader(tmp_path):
    """The loader latches a joint at rate 0 exactly; the lag gets there."""
    u, _ = dynamic_loader(SMOOTH, tmp_path)
    for _ in range(50):
        u.apply_joint([0.0, 0.3, 0.0, 0, 0, 0, 0], DT)
    assert not u.m_latched[1]
    for _ in range(5 + math.ceil(math.log(1000) * 10) + 1):
        u.apply_joint([0.0] * 7, DT)
    assert u.m_latched.all()


# ------------------------------------------------------------------ configurations
def test_scene_hands_the_settings_to_each_machine(tmp_path):
    scene = MachineScene(MachineSceneConfig(out_dir=str(tmp_path), machines=(
        MachineEntry("a", "cad_backhoe", motion="kinematic", actuators=LAG),
        MachineEntry("b", "cad_wl", (0.0, 8.0, 0.0), motion="kinematic", actuators=LAG),
        MachineEntry("c", "cad_dozer", (0.0, -8.0, 0.0), motion="kinematic"))))
    r = {n: m.unit.response for n, m in scene.machines.items()}
    assert r["a"].config is LAG and r["b"].config is LAG and r["c"] is None
    with pytest.raises(ValueError, match=r"cad_backhoe: actuators has no channel 'blade'"):
        MachineScene(MachineSceneConfig(out_dir=str(tmp_path), machines=(MachineEntry(
            "a", "cad_backhoe", motion="kinematic",
            actuators=ActuatorConfig("per_joint", {"blade": ActuatorSpec("identity")})),)))


def test_fleet_hands_the_settings_to_each_machine(tmp_path):
    pytest.importorskip("genesis")  # the trucks of the fleet are simulated bodies in both models
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    cfg = {"out_dir": str(tmp_path), "motion": "kinematic", "grain_pool": 0, "scenery": False}
    sim = FleetSimulator(FleetConfig(**cfg, actuators={"loader": LAG, "truck_a": LAG}))
    r = {n: m.unit.response for n, m in sim._world.machines.items()}
    assert {n for n, x in r.items() if x is not None} == {"loader", "truck_a"}
    with pytest.raises(ValueError, match="no machine"):
        FleetSimulator(FleetConfig(**cfg, actuators={"truck": LAG}))


def test_wheel_loader_backend(tmp_path):
    kin = GenesisWheelLoaderBackend(GenesisWLConfig(motion="kinematic", actuators=LAG,
                                                    out_dir=str(tmp_path)))
    assert kin.unit.response.config is LAG
    dyn = GenesisWheelLoaderBackend(GenesisWLConfig(actuators=LAG, out_dir=str(tmp_path)))
    assert dyn.unit.response.config is LAG
    with pytest.raises(ValueError, match="its own response"):
        dyn.set_control_mode("machine")
    assert dyn.control_mode == "action"
    with pytest.raises(ValueError, match="its own response"):
        GenesisWheelLoaderBackend(GenesisWLConfig(control_mode="machine", actuators=LAG,
                                                  out_dir=str(tmp_path)))


def test_package_values_reach_the_machine(tmp_path, monkeypatch):
    """[actuators] of a package counts without a setting; "none" switches it off. The lever
    commands of a wheel loader keep their own drive model."""
    import shutil
    from pathlib import Path

    from coaria.machines import package as P
    samples = Path(__file__).resolve().parents[1] / "examples" / "machine_package"
    paths = []
    for name in ("sample_excavator", "sample_wheel_loader"):
        d = tmp_path / name
        shutil.copytree(samples / name, d, ignore=shutil.ignore_patterns("__pycache__"))
        with (d / P.MANIFEST).open("a") as f:
            f.write("\n[actuators.channels]\ndefault = { deadtime_s = 0.05 }\n")
        paths.append(str(d))
    monkeypatch.setenv(P.ENV_VAR, ":".join(paths))
    assert unit("sample_excavator", actuators=None)[0].response is not None
    assert unit("sample_excavator", actuators="none")[0].response is None

    def loader(**kw):
        return GenesisWheelLoaderBackend(GenesisWLConfig(
            model="sample_wheel_loader", out_dir=str(tmp_path / "o"), **kw))
    assert loader(control_mode="machine").control_mode == "machine"  # not refused
    with pytest.raises(ValueError, match="has its own response"):
        loader(control_mode="machine", actuators=LAG)
    assert loader(control_mode="action").unit.response is not None
