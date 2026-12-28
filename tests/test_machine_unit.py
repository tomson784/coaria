"""The machine units (`coaria.backends.parts.unit`): which class meets which protocol, and the
unit of the wheel loader scene."""
from __future__ import annotations

import importlib
import inspect
import pkgutil
import sys
import weakref
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

import coaria.backends
from coaria.backends.fleet_physical import PhysicalLoader
from coaria.backends.parts import unit as U
from coaria.backends.parts.loader_dynamics import (
    ACTION_ARM_KP,
    ACTION_ARM_KV,
    ACTION_WHEEL_KV,
    WHEEL_HOLD_KV,
    DynamicLoader,
    LoaderDofs,
)
from coaria.backends.parts.loader_kinematics import KinematicLoader, KinematicLoaderConfig
from coaria.backends.site_unit import CrawlerUnit, KinematicSiteUnit, TruckUnit
from coaria.core.contracts import Action, ClockDomain, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA
from coaria.machines.wheel_loader import WheelLoaderDrive
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.site_commands import SiteDriveCommand, SiteJointCommand
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

PROTOCOLS = (U.MachineUnit, U.ToolUnit, U.BodyUnit, U.SyncedUnit)
# unit class -> the protocols it meets, exactly
UNITS = {
    KinematicLoader: {U.MachineUnit, U.ToolUnit},
    DynamicLoader: {U.MachineUnit, U.BodyUnit},  # its host runs the tool
    PhysicalLoader: set(PROTOCOLS),
    KinematicSiteUnit: {U.MachineUnit, U.ToolUnit},
    CrawlerUnit: set(PROTOCOLS),
    TruckUnit: set(PROTOCOLS),
}


def _needs_cad_wl():
    if not CAD_MODELS["cad_wl"].available():
        pytest.skip("assets/models (cad_wl) not present")


def _loader(out_dir):
    _needs_cad_wl()
    return KinematicLoader(KinematicLoaderConfig(model="cad_wl"), MATERIALS["soil"], out_dir)


def _dynamic_loader(out_dir):
    _needs_cad_wl()
    from coaria.backends.genesis_wl import GenesisWLConfig
    return DynamicLoader(MODELS["cad_wl"], GenesisWLConfig(out_dir=str(out_dir)),
                         WheelLoaderDrive())


def _physical_loader(out_dir):
    _needs_cad_wl()
    return PhysicalLoader(KinematicLoaderConfig(model="cad_wl"), MATERIALS["soil"], out_dir)


def _site(out_dir, machine="cad_backhoe", cls=None, **kw):
    if not CAD_MODELS[machine].available():
        pytest.skip(f"assets/models ({machine}) not present")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    return (cls or SiteSimulator)(build_scenario(
        machine, out_dir=str(out_dir), **{"motion": "kinematic", "grain_pool": 0, **kw})[0])


def _own_scene_site(out_dir, machine="cad_backhoe", **kw):
    """The simulator with a scene of its own, which the particles and the ray tracer use."""
    from coaria.backends.site_own_scene import OwnSceneSite
    return _site(out_dir, machine, OwnSceneSite, **kw)


def _truck_unit(out_dir):
    return _site(out_dir, "cad_truck", motion="dynamic").unit


def _crawler_unit(out_dir):
    return _site(out_dir, motion="dynamic").unit


def _kinematic_site_unit(out_dir):
    return _site(out_dir, motion="kinematic").unit


# unit class -> an instance without a scene
MAKE = {KinematicLoader: _loader, DynamicLoader: _dynamic_loader,
        PhysicalLoader: _physical_loader, KinematicSiteUnit: _kinematic_site_unit,
        CrawlerUnit: _crawler_unit, TruckUnit: _truck_unit}


def _methods(proto) -> dict:
    return {n: f for c in proto.__mro__ if c in PROTOCOLS for n, f in vars(c).items()
            if inspect.isfunction(f) and not n.startswith("_")}


def _attributes(proto) -> set[str]:
    return {n for c in proto.__mro__ if c in PROTOCOLS for n in inspect.get_annotations(c)}


def _has_methods(cls, proto) -> bool:
    return all(callable(getattr(cls, n, None)) for n in _methods(proto))


def _parameters(f) -> list[str]:
    return list(inspect.signature(f).parameters)


def test_protocols_list_their_members():
    # SyncedUnit has the members of all protocols: the tests below take the full set from it
    for f in (_methods, _attributes):
        assert set().union(*map(f, PROTOCOLS)) == set(f(U.SyncedUnit))
    assert set(_methods(U.MachineUnit)) == {"reset", "base_T", "link_T", "tool_T"}
    assert set(_methods(U.SyncedUnit)) == {"reset", "base_T", "link_T", "tool_T", "tick",
                                           "post_build", "support", "sync", "summary"}
    assert _attributes(U.BodyUnit) == {"spec", "kin", "tool_geometry"}
    assert _attributes(U.SyncedUnit) == {"spec", "kin", "tool_geometry", "q", "v", "edge", "last"}


@pytest.mark.parametrize("cls", UNITS, ids=lambda c: c.__name__)
def test_unit_class_meets_the_protocols_of_its_row(cls):
    assert {p for p in PROTOCOLS if _has_methods(cls, p)} == UNITS[cls]
    # and no method of the other protocols, also not a single one
    assert {n for n in _methods(U.SyncedUnit) if hasattr(cls, n)} == \
        set().union(*map(_methods, UNITS[cls]))
    for proto in UNITS[cls]:
        for name, f in _methods(proto).items():
            assert _parameters(getattr(cls, name)) == _parameters(f), name


@pytest.mark.parametrize("cls", UNITS, ids=lambda c: c.__name__)
def test_unit_has_the_attributes_of_its_row(cls, tmp_path):
    u = MAKE[cls](tmp_path)
    # the class and the instance dict, not getattr on the instance: no live read
    assert {n for n in _attributes(U.SyncedUnit) if hasattr(cls, n) or n in vars(u)} == \
        set().union(*map(_attributes, UNITS[cls]))


def test_every_unit_class_has_a_row():
    """Abstract bases are no unit classes."""
    found = set()
    for m in pkgutil.walk_packages(coaria.backends.__path__, "coaria.backends."):
        mod = importlib.import_module(m.name)
        found |= {c for c in vars(mod).values() if inspect.isclass(c) and c not in PROTOCOLS
                  and not inspect.isabstract(c)
                  and c.__module__ == m.name and _has_methods(c, U.MachineUnit)}
    assert found == set(UNITS) == set(MAKE)


def test_kinematic_loader_tool_and_axle_placement(tmp_path):
    u = _loader(tmp_path)
    t = HeightfieldTerrain(20.0, 10.0, 0.5, (-5.0, -5.0), MATERIALS["soil"])
    t.height[:] = 0.25
    assert u.tool_geometry is u.spec.bucket
    np.testing.assert_array_equal(u.tool_T(), u.link_T(u.spec.bucket_link))
    u.place(t)
    assert u.base_z == u.spec.wheel_radius + 0.25
    u.reset(t)  # does not place the axles
    assert (u.base_z, u.pitch) == (u.spec.wheel_radius, 0.0)


class _Sim:
    """Entity and rigid solver of a dynamic loader without a scene: 4 wheel links, 7 dofs
    (articulation, boom, bucket, wheels). Logs the box poses and force ranges written and keeps
    the gains (nan: not written)."""

    def __init__(self, x: float):
        self.x, self.boxes, self.effort = x, [], []
        self.kp, self.kv = np.full(7, np.nan), np.full(7, np.nan)
        self.q, self.dq = np.array([0.1, -0.2, 0.3, 0, 0, 0, 0]), np.arange(7.0)

    def get_links_pos(self, links):
        return np.array([[self.x + k, 0.0, 0.7] for k in range(4)], np.float32)

    def get_links_quat(self, links):
        return np.tile(np.array([0.7071, -0.7071, 0, 0], np.float32), (4, 1))

    def set_base_links_pos(self, pos, links):
        self.boxes.append(pos.copy())

    def set_base_links_quat(self, q, links):
        pass

    def get_dofs_position(self):
        return self.q

    def get_dofs_velocity(self):
        return self.dq

    def get_dofs_control_force(self, dofs):
        return None

    def set_dofs_kp(self, kp, dofs):
        self.kp[dofs] = kp

    def set_dofs_kv(self, kv, dofs):
        self.kv[dofs] = kv

    def set_dofs_force_range(self, lo, hi, dofs):
        self.effort.append((np.asarray(hi).tolist(), list(dofs)))

    def __getattr__(self, name):  # the other actuator writes
        if name.startswith(("control_dofs_", "set_dofs_")):
            return lambda *a: None
        raise AttributeError(name)


def _with_sim(u, sim):
    u.scene = SimpleNamespace(sim=SimpleNamespace(rigid_solver=sim))
    u.entity, u.supports, u.support_links = sim, [object()] * 4, np.arange(4)
    u.d = LoaderDofs([3, 4, 5, 6], 0, 1, 2, [0, 1, 2], 9, [1, 2, 3, 4], np.full(3, -1.0),
                     np.full(3, 1.0), [])
    return u, sim


def _dynamic_with_sim(out_dir, x: float):
    return _with_sim(_dynamic_loader(out_dir), _Sim(x))


def test_dynamic_loader_support_boxes(tmp_path):
    u, sim = _dynamic_with_sim(tmp_path, 100.0)
    t = HeightfieldTerrain(24.0, 20.0, 0.1, (-4.0, -10.0), MATERIALS["soil"])
    t.add_pile((13.0, 0.0), 4.5, 2.2, 0.8, 3.0)
    u.support(t)  # off the pile: the boxes are parked already and are not written
    assert not u.support_active.any() and u.support_h.shape == (4,) and not u.support_on
    assert sim.boxes == []
    sim.x = 10.0
    u.support(t)
    assert u.support_active.any() and u.support_on and len(sim.boxes) == 1
    u.reset(t)
    assert u.support_on  # the boxes are still where they were
    sim.x = 100.0
    u.support(t)  # back to the parking spots, once
    u.support(t)
    assert not u.support_on and len(sim.boxes) == 2
    assert (sim.boxes[1][:, 0] < -100).all()
    u.supports, u.support_active = [], None
    u.support(t)
    assert u.support_active is None


def test_dynamic_loader_reset_release_and_hold_differ(tmp_path):
    u, _sim = _dynamic_with_sim(tmp_path, 0.0)

    def run():
        u.targets, u.wheel_target = np.ones(3), 2.0
        u.apply_machine(WHEEL_LOADER_SCHEMA.fallback_inputs(), 0.01)
        assert u.m_targets is not None and u.wheel_omega is not None
        assert u.wheel_speed == 4.5 * u.spec.wheel_radius

    def released():
        return (u.m_targets is None and not u.m_latched.any() and u.wheel_speed == 0.0
                and u.wheel_omega is None)
    run()
    u.release_commands()
    assert released() and u.targets.tolist() == [1, 1, 1] and u.wheel_target == 2.0
    run()
    u.hold_here()
    assert not released() and u.targets.tolist() == [0.1, -0.2, 0.3] and u.wheel_target == 0.0
    run()
    u.reset()
    assert released() and u.targets.tolist() == [0, 0, 0] and u.wheel_target == 0.0


def test_dynamic_loader_actuators_of_each_control_mode(tmp_path):
    u, sim = _dynamic_with_sim(tmp_path, 0.0)
    e = u.drive.p.effort_limit
    arm = [e["steering"], e["boom"], e["bucket"]]
    wheels = ([u.cfg.tractive_force / 4 * u.spec.wheel_radius] * 4, [3, 4, 5, 6])
    for mode, want, wheel_kv in (
            ("action", [wheels, ([1e7] * 3, [0, 1, 2])], ACTION_WHEEL_KV),
            ("machine", [(arm, [0, 1, 2])], WHEEL_HOLD_KV),
            ("joint", [(arm, [0, 1, 2]), wheels], ACTION_WHEEL_KV)):
        sim.effort.clear()
        sim.kp[:] = sim.kv[:] = np.nan
        u.configure(mode)
        assert sim.effort == want, mode
        np.testing.assert_array_equal(sim.kp, [*ACTION_ARM_KP, *[np.nan] * 4], mode)
        np.testing.assert_array_equal(sim.kv, [*ACTION_ARM_KV, *[wheel_kv] * 4], mode)


def test_dynamic_loader_feedback_values_of_the_schema(tmp_path):
    u, sim = _dynamic_with_sim(tmp_path, 0.0)
    S = WHEEL_LOADER_SCHEMA
    u.wheel_speed = 1.25
    v = dict(zip((c.name for c in S.outputs), u.machine_values(S, sim.q), strict=True))
    assert (v["articulation_angle"], v["boom_angle"], v["bucket_angle"]) == (0.1, -0.2, 0.3)
    assert v["vehicle_speed"] == 1.25 and v["pump_pressure"] == u.drive.p.standby_bar
    from coaria.backends.genesis_wl import joint_schema
    S, sp = joint_schema(u.spec, u.cfg), u.spec
    v = dict(zip((c.name for c in S.outputs), u.joint_values(S, sim.q), strict=True))
    for k, n in enumerate((sp.steer_joint, sp.boom_joint, sp.bucket_joint)):
        assert (v[f"{n}_position"], v[f"{n}_velocity"]) == (sim.q[k], sim.dq[k])
    assert [v[f"{n}_velocity"] for n in sp.wheel_joints] == [3.0, 4.0, 5.0, 6.0]


def test_dynamic_loader_tool_wrench_acts_on_the_bucket_link(tmp_path):
    u, sim = _dynamic_with_sim(tmp_path, 0.0)
    calls = []
    sim.apply_links_external_wrench = lambda **k: calls.append(k)
    u.apply_tool_wrench(np.array([1.0, 2.0, 3.0]), np.array([4.0, 5.0, 6.0]))
    (c,) = calls
    assert c["force"].tolist() == [[1, 2, 3]] and c["torque"].tolist() == [[4, 5, 6]]
    assert c["links_idx"] == [u.d.bucket_link_idx]


class _Body(_Sim):
    """`_Sim` with a base and links that have a pose; `reads`: names of the pose reads."""

    def __init__(self, x: float):
        super().__init__(x)
        self.reads, self.qpos, self.wrenches = [], None, []

    def _link(self, name, dx):
        def pos():
            self.reads.append(name)
            return np.array([self.x + dx, 0.0, 1.0], np.float32)
        return SimpleNamespace(get_pos=pos, get_quat=lambda: np.array([1, 0, 0, 0], np.float32))

    def get_link(self, name):
        return self._link(name, 1.0)

    def get_pos(self):
        return self._link("base", 0.0).get_pos()

    def get_quat(self):
        return np.array([1, 0, 0, 0], np.float32)

    def get_vel(self):
        return np.array([0.5, 0, 0], np.float32)

    def set_qpos(self, q):
        self.qpos, self.x = q, 0.0

    def apply_links_external_wrench(self, force, torque, links_idx):
        self.wrenches.append((np.linalg.norm(force), links_idx))

    def zero_all_dofs_velocity(self):
        self.dq = np.zeros(7)


def _physical_with_body(out_dir, x: float):
    u, body = _with_sim(_physical_loader(out_dir), _Body(x))
    u._qpos0, u.mass, u.wheel_tau = np.arange(3.0), 1e4, 1e4
    return u, body


def test_physical_loader_keeps_the_poses_of_the_last_sync(tmp_path):
    u, body = _physical_with_body(tmp_path, 3.0)
    bucket = u.spec.bucket_link
    u.sync()
    assert body.reads == ["base", bucket]
    assert u.v == 0.5 and [u.q[j] for j in (u.spec.steer_joint, u.spec.boom_joint,
                                            u.spec.bucket_joint)] == [0.1, -0.2, 0.3]
    body.x = 5.0
    assert (u.base_T()[0, 3], u.link_T(bucket)[0, 3], u.tool_T()[0, 3]) == (3.0, 4.0, 4.0)
    assert len(body.reads) == 2  # no read of the simulation
    u.base_T()[0, 3] = u.tool_T()[0, 3] = 9.0  # copies
    assert (u.base_T()[0, 3], u.tool_T()[0, 3]) == (3.0, 4.0)
    boom = u.kin.joints[u.spec.boom_joint].child
    assert u.link_T(boom)[0, 3] == 6.0  # other links: now
    u.sync()
    assert (u.base_T()[0, 3], u.tool_T()[0, 3]) == (5.0, 6.0)


def test_physical_loader_reset_goes_to_the_start_pose(tmp_path):
    u, body = _physical_with_body(tmp_path, 10.0)
    t = HeightfieldTerrain(24.0, 20.0, 0.1, (-4.0, -10.0), MATERIALS["soil"])
    t.add_pile((13.0, 0.0), 4.5, 2.2, 0.8, 3.0)
    u.sync()
    u.targets, u.wheel_target, slot = np.ones(3), 2.0, u.slot
    u.tick(0.01, 0, t)  # no Action: the wheels ramp down, the targets stay near the joints
    assert u.last is not None and u.edge.any() and 0 < u.wheel_target < 2.0
    ((force, links),) = body.wrenches  # the bucket stands in the pile
    assert force == pytest.approx(u.reaction_max) and links == [u.d.bucket_link_idx]
    u.support(t)
    assert u.support_active_ticks == 1 and u.support_on
    u.reset(t)
    assert body.qpos is u._qpos0 and (u.base_T()[0, 3], u.tool_T()[0, 3]) == (0.0, 1.0)
    assert u.targets.tolist() == [0, 0, 0] and u.wheel_target == 0.0
    assert u.last is None and u.action is None and u.support_active_ticks == 0
    assert u.support_on and u.slot is slot  # the boxes are still there; the host owns the slot
    body.x = 100.0
    u.support(t)  # off the pile: parked, not counted
    assert u.support_active_ticks == 0 and not u.support_on


def test_physical_loader_follows_an_action_only_while_it_is_valid(tmp_path):
    t = HeightfieldTerrain(24.0, 20.0, 0.1, (-4.0, -10.0), MATERIALS["soil"])
    a = Action(Stamp(100, ClockDomain.SIM, 0), 200, 0,
               target_vehicle_velocity=3.0, target_articulation_angle=0.5,
               target_boom_velocity=0.2, target_bucket_velocity=0.2)

    def targets(action, t_ns):
        """Wheel and joint targets after one tick from the same moving state."""
        u, body = _physical_with_body(tmp_path, 10.0)
        u.sync()
        u.targets, u.wheel_target, u.action = body.q[:3].copy(), 1.0, action
        u.tick(0.01, t_ns, t)
        assert u.targets_log.tolist() == [u.wheel_target, *u.targets]
        return u.targets_log.tolist()
    stop = targets(None, 150)
    assert stop[0] < 1.0 and stop[1:] == [0.1, -0.2, 0.3]  # ramp down, hold the joints
    for t_ns in (100, 199):  # from the stamp on
        assert all(np.array(targets(a, t_ns)) > [1.0, 0.1, -0.2, 0.3]), t_ns
    for t_ns in (99, 200):  # the end is exclusive
        assert targets(a, t_ns) == stop, t_ns


def test_wheel_loader_scene_makes_the_unit_of_the_dynamic_motion(tmp_path):
    _needs_cad_wl()
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    be = GenesisWheelLoaderBackend(GenesisWLConfig(motion="dynamic", out_dir=str(tmp_path)))
    assert type(be.unit) is DynamicLoader and be._kin is None
    assert be.unit.spec is be.spec and be.unit.cfg is be.cfg and be.unit.drive is be.drive
    assert (be._wheel_speed, be._wheel_omega, be._patch_active) == (0.0, None, False)
    assert not hasattr(be, "arm_lo")  # only after the build
    assert not list(tmp_path.iterdir())  # the URDF is written at its first use


def test_wheel_loader_scene_makes_the_unit_of_the_kinematic_motion(tmp_path):
    _needs_cad_wl()
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    be = GenesisWheelLoaderBackend(GenesisWLConfig(motion="kinematic", out_dir=str(tmp_path)))
    assert type(be.unit) is KinematicLoader and be._kin is be.unit
    assert be.unit.spec is be.spec
    assert (be._wheel_speed, be._wheel_omega, be._patch_active) == (0.0, None, False)
    with pytest.raises(NotImplementedError, match="dynamic variant only"):
        be._taps_setup()


def test_wheel_loader_scene_keeps_its_unit(tmp_path):
    _needs_cad_wl()
    pytest.importorskip("genesis")
    pytest.importorskip("torch")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    be = GenesisWheelLoaderBackend(GenesisWLConfig(motion="kinematic", grain_pool=0,
                                                   scenery=False, out_dir=str(tmp_path)))
    u = be.unit
    be.connect()
    try:
        assert be.unit is be._kin is u
        be.step(2)
        be.reset()
        assert be.unit is be._kin is u
        np.testing.assert_array_equal(be._bucket_pose().origin, u.tool_T()[:3, 3])
    finally:
        be.disconnect()


def test_dynamic_wheel_loader_scene_shares_its_state_with_the_unit(tmp_path):
    _needs_cad_wl()
    pytest.importorskip("genesis")
    pytest.importorskip("torch")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    be = GenesisWheelLoaderBackend(GenesisWLConfig(
        motion="dynamic", control_mode="machine", grain_pool=0, scenery=False,
        pile_center=(8.0, 0.0), resistance="simple",  # "wedge" stops the wheels at the pile
        out_dir=str(tmp_path)))
    u = be.unit

    def shared():
        return (be.unit is u and be.drive is u.drive and be.robot is u.entity
                and be.patches is u.supports and be.patch_links.tolist() == u.support_links.tolist()
                and be.arm_lo is u.d.arm_lo and be.wheel_links is u.d.wheel_links)
    be.connect()
    try:
        assert shared()
        obs, on = be.observe(), False
        for k in range(60):
            be.send_command(be.schema.command(obs.stamp, obs.stamp.ns + 100_000_000, k,
                                              accelerator=1.0, direction=1.0))
            obs = be.step(5)
            on |= u.support_on
            assert be._patch_active is u.support_on
        assert on and be._wheel_speed == u.wheel_speed > 0.1
        assert be._wheel_omega is u.wheel_omega and u.wheel_omega.shape == (4,)
        np.testing.assert_array_equal(
            be.ground_truth().wheel_support_h, np.where(u.support_active, u.support_h, 0.0))
        pos, R = be.base_pose()
        np.testing.assert_array_equal(u.base_T()[:3, 3], pos)
        np.testing.assert_array_equal(u.base_T()[:3, :3], R)
        p = be._bucket_pose()
        np.testing.assert_array_equal(u.tool_T()[:3, 3], p.origin)
        np.testing.assert_array_equal(u.tool_T()[:3, :3], p.rotation)
        assert pos.dtype == p.origin.dtype == np.float32  # as Genesis returns them
        t = be._taps_setup()  # measured by the reset of connect, not at this pose
        assert t is u.measure_taps() is be._taps_setup()
        assert set(t) == {"names", "idx", "rear_offset"} and t["rear_offset"].dtype == float
        assert be.sensor_taps() == u.taps(be.observe().stamp)
        be.reset()
        assert shared()
        t2 = be._taps_setup()
        assert t2 is not t and t2 is u.measure_taps()  # measured again, at the same pose
        np.testing.assert_array_equal(t2["rear_offset"], t["rear_offset"])
        assert (be._wheel_speed, be._wheel_omega) == (0.0, None)
    finally:
        be.disconnect()


@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_dozer", "cad_truck"])
def test_site_scene_shares_its_state_with_the_unit(machine, motion, tmp_path):
    sim = _own_scene_site(tmp_path, machine, motion=motion)
    u = sim.unit

    def shared():
        return (sim.unit is u and sim.gt is u.gt and sim.vessel is u.vessel and sim.q is u.q
                and sim.cmd is u.cmd and sim.spec is u.spec and sim.kin is u.kin
                and sim.cfg is u.cfg and sim.material is u.material and sim.dt == u.dt)
    assert type(u) is (KinematicSiteUnit if motion == "kinematic" else
                       TruckUnit if machine == "cad_truck" else CrawlerUnit) and shared()
    assert sim.timing is u.timing
    assert u.physical is sim.physical is (motion == "dynamic")
    assert sim._crawler is (motion == "dynamic" and machine != "cad_truck")
    assert (sim.vessel is None) == (machine != "cad_truck")
    gt = sim.gt
    sim.x, sim.y, sim.yaw, sim.v, sim.w, sim.t = 1.0, 2.0, 0.5, 0.25, 0.125, 3.0
    assert (u.x, u.y, u.yaw, u.v, u.w, u.t) == (1.0, 2.0, 0.5, 0.25, 0.125, 3.0)
    assert vars(sim).keys().isdisjoint({"x", "y", "yaw", "v", "w", "q", "t", "cmd", "_phys"})
    sim._phys = body = object()
    assert u.phys is body
    sim.conveyor_on = True
    assert sim.state().conveyor_on and not u.state().conveyor_on
    sim._phys = None
    sim.reset()
    assert shared() and sim.gt is not gt and (sim.x, sim.y, sim.yaw) == tuple(sim.cfg.start)
    if machine == "cad_truck":
        assert u.tool_geometry is None and u.tool_T() is None and u.track_tool() is None
    else:
        assert u.tool_geometry is sim.spec.tool.geometry
        np.testing.assert_array_equal(u.tool_T(), sim.link_T(sim.spec.tool.link))


@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_truck"])
def test_site_simulator_shares_its_state_with_the_unit_of_its_scene(machine, motion, tmp_path):
    sim = _site(tmp_path, machine, motion=motion)
    u, gt = sim.unit, sim.gt
    assert u is sim._host.member.unit and sim.terrain is sim._host.terrain
    assert sim.timing is u.timing is sim._host.timing
    sim.x, sim.t = 1.0, 3.0
    assert (u.x, u.t, sim.state().t) == (1.0, 3.0, 3.0)
    sim.reset()
    assert sim.unit is u and sim.gt is u.gt is not gt and sim.vessel is u.vessel
    assert (sim.x, sim.y, sim.yaw) == tuple(sim.cfg.start) and sim.t == 0.0
    assert (sim.vessel is None) == (machine != "cad_truck")


class _SiteBody:
    """The simulated body of a dynamic excavator, 2 m further along x at every read."""

    def __init__(self, q):
        self.q, self.x = q, 0.0

    def read(self, t):
        self.x += 2.0
        T = np.eye(4)
        T[0, 3] = self.x
        return {"T": T, "v": 0.5, "w": 0.0, "q": self.q}

    def euler(self, T):
        return 0.0, 0.0, 0.0


def _edges_of_site_unit(monkeypatch):
    """The previous edge every tracked tool pose of a site unit is given."""
    from coaria.backends import site_unit
    prev, tool_pose = [], site_unit.tool_pose
    monkeypatch.setattr(site_unit, "tool_pose",
                        lambda g, o, R, e, dt: (prev.append(e), tool_pose(g, o, R, e, dt))[1])
    return prev


def test_site_unit_reset_keeps_the_last_edge_and_the_last_body_pose(monkeypatch, tmp_path):
    prev = _edges_of_site_unit(monkeypatch)
    sim = _own_scene_site(tmp_path, motion="dynamic")
    u = sim.unit
    assert prev == [None] and u._T_phys is None
    u.phys = _SiteBody(dict(u.q))
    u.sync()
    u.track_tool()
    T, edge = u.base_T(), u._prev_edge
    assert T[0, 3] == u.x == 2.0
    prev.clear()
    u.reset(sim.terrain)
    assert len(prev) == 1 and prev[0] is edge
    np.testing.assert_array_equal(u.base_T(), T)  # until the body is read again
    np.testing.assert_array_equal(u._prev_edge, edge)  # the tool is where the body is
    assert u.x == sim.cfg.start[0] == 0.0
    u.sync()
    assert u.base_T()[0, 3] == u.x == 4.0


def test_site_unit_drawing_does_not_track_the_edge(tmp_path):
    u = _site(tmp_path).unit
    edge = u._prev_edge
    u.x += 0.01
    assert np.all(u.track_tool(track_velocity=False).velocity == 0) and u._prev_edge is edge
    np.testing.assert_allclose(u.track_tool().velocity, [0.01 / u.dt, 0, 0], atol=1e-9)
    assert u._prev_edge is not edge


def test_kinematic_site_unit_asks_once_per_tick_whether_its_tool_is_off(tmp_path):
    """After the tool pose of the tick is known: the answer depends on the new edge and may be
    counted."""
    sim = _site(tmp_path, "cad_dozer")
    u, t, edges, off, dug = sim.unit, sim.terrain, [], [False], []
    interact = t.interact
    t.interact = lambda *a: (dug.append(len(edges)), interact(*a))[1]

    def tool_off():
        edges.append(u.edge.copy())
        return off[0]
    u.tool_off = tool_off
    sim.send(SiteDriveCommand(v=1.0))
    for k in range(3):
        off[0] = k == 1
        last = u.last
        sim.step(1)
        assert len(edges) == k + 1
        want = u.tool_T() @ [u.tool_geometry.edge_xz[0], 0.0, u.tool_geometry.edge_xz[1], 1.0]
        np.testing.assert_allclose(edges[k], want[:3], atol=1e-12)
        assert u.last is sim.gt.last is not last  # a new report every tick, also while off
    assert dug == [1, 3]  # asked before, and no interaction while off
    assert np.linalg.norm(edges[2] - edges[0]) > 0
    truck = _site(tmp_path, "cad_truck")
    truck.unit.tool_off = lambda: pytest.fail("asked without a tool")
    last = truck.gt.last
    truck.step(2)
    assert truck.gt.last is last


def test_kinematic_site_unit_leaves_clock_and_relaxing_to_the_host(monkeypatch, tmp_path):
    sim = _site(tmp_path)
    u, t = sim.unit, sim.terrain
    monkeypatch.setattr(t, "relax", lambda **k: pytest.fail("relaxed by the unit"))
    u.send(SiteDriveCommand(v=1.0, conveyor_on=True))
    timing = dict(sim.timing)
    u.tick(u.dt, 0, t)
    assert (u.t, sim._tick, sim.conveyor_on) == (0.0, 0, False) and u.x > sim.cfg.start[0]
    assert {k for k in timing if sim.timing[k] != timing[k]} == {"machine", "terrain"}


class _Crawler(_SiteBody):
    """Records what the unit asks of its body, and the terrain relaxing and the scene step."""

    def __init__(self, u, log):
        super().__init__(dict(u.q))
        self.log, self.roles = log, list(u.spec.joints)
        self.driven = [u.spec.joints[r] for r in self.roles]
        for name in ("reaction", "command", "command_tracks", "update_support", "reset",
                     "post_build"):
            setattr(self, name, lambda *a, name=name: log.append((name, a)))

    def read(self, t):
        self.log.append(("read", (t,)))
        return super().read(t)

    def joint_velocity(self):
        return np.arange(len(self.driven), dtype=np.float32)

    def track_velocity(self):
        return 1.0, 3.0

    def summary(self):
        return {"ticks": 1}

    def work_contact_summary(self):
        return {"ticks": 2}


def test_dynamic_crawler_tick_order(monkeypatch, tmp_path):
    sim = _own_scene_site(tmp_path, motion="dynamic")
    u, t, log = sim.unit, sim.terrain, []
    u.phys, sim._built = _Crawler(u, log), True
    sim.scene = SimpleNamespace(step=lambda: log.append(("step", ())))
    interact, relax = t.interact, t.relax
    monkeypatch.setattr(t, "interact", lambda *a: (log.append(("dig", a)), interact(*a))[1])
    monkeypatch.setattr(t, "relax", lambda **k: (log.append(("relax", ())), relax(**k))[1])
    tick = ["dig", "reaction", "command", "relax", "update_support", "step", "read"]
    sim.send(SiteDriveCommand(v=0.5, conveyor_on=True))
    sim.step(1)
    assert [n for n, _ in log] == tick
    calls = dict(log)
    rep, _pose, edge, dt, parts = calls["reaction"]
    assert rep is u.last and edge is u.edge and dt == u.dt and parts is t.last_resistance
    assert calls["command"][0] == u.v_ref == pytest.approx(0.8 * u.dt)
    assert calls["read"] == (0.0,) and u.t == u.dt  # the host advances the clock after it
    assert not sim.conveyor_on  # there is no bed to feed
    log.clear()
    sim.step(1)
    assert [n for n, _ in log] == [n for n in tick if n != "relax"]  # relaxing is at 20 Hz
    log.clear()
    sim.send(SiteJointCommand({"track_left": 1.0, "track_right": 2.0}))
    v_ref = u.v_ref
    sim.step(1)
    assert dict(log)["command_tracks"][:2] == (1.0, 2.0) and u.v_ref == v_ref


def test_dynamic_crawler_wall_time_split(monkeypatch, tmp_path):
    """`timing` with a clock that only the work itself moves: each part by its own power of two."""
    from coaria.backends import site_own_scene, site_unit
    sim = _own_scene_site(tmp_path, motion="dynamic")
    u, t, now = sim.unit, sim.terrain, [0.0]

    def takes(obj, name, seconds, f=lambda *a, **k: None):
        def timed(*a, **k):
            now[0] += seconds
            return f(*a, **k)
        monkeypatch.setattr(obj, name, timed)
    u.phys = body = _Crawler(u, [])
    sim.scene = SimpleNamespace(step=None)
    clock = SimpleNamespace(perf_counter=lambda: now[0])
    monkeypatch.setattr(site_own_scene, "time", clock)
    monkeypatch.setattr(site_unit, "time", clock)
    takes(site_unit, "tool_pose", 1.0, site_unit.tool_pose)
    takes(t, "interact", 2.0, t.interact)
    takes(body, "reaction", 4.0)
    takes(body, "command", 8.0)
    takes(t, "relax", 16.0)
    takes(body, "update_support", 32.0)
    takes(sim.scene, "step", 64.0)
    takes(body, "read", 128.0, body.read)
    before = dict(sim.timing)
    sim._tick_once()
    assert now[0] == 255.0  # every part ran once
    spent = {k: v - before[k] for k, v in sim.timing.items() if v != before[k]}
    assert spent == {"machine": 1.0, "terrain": 2.0 + 4.0 + 8.0 + 16.0 + 32.0, "physics": 64.0}


class _Truck(_SiteBody):
    """Records what the unit of a dynamic dump truck asks of its body."""

    def __init__(self, log):
        super().__init__(None)
        self.log, self.truck = log, object()
        for name in ("command", "command_wheels", "update_payload", "update_support", "reset",
                     "post_build"):
            setattr(self, name, lambda *a, name=name: log.append((name, a)))

    def read(self):
        self.log.append(("read", ()))
        return {**super().read(0.0), "w": 0.25, "q_bed": -0.25}

    def bed_velocity(self):
        return -0.125

    def wheel_velocity(self):
        return np.arange(6, dtype=np.float32)

    def summary(self):
        return {"ticks": 3}


def test_dynamic_truck_tick_order(monkeypatch, tmp_path):
    from coaria.backends.site_joint import drive_layout
    sim = _own_scene_site(tmp_path, "cad_truck", motion="dynamic")
    u, t, log = sim.unit, sim.terrain, []
    u.phys, sim._built = _Truck(log), True
    sim.scene = SimpleNamespace(step=lambda: log.append(("step", ())))
    relax, load = t.relax, sim._dump_truck_tick
    monkeypatch.setattr(t, "relax", lambda **k: (log.append(("relax", ())), relax(**k))[1])
    monkeypatch.setattr(sim, "_dump_truck_tick",
                        lambda dt: (log.append(("load", (sim.conveyor_on,))), load(dt))[1])
    tick = ["command", "load", "relax", "update_payload", "update_support", "step", "read"]
    sim.send(SiteDriveCommand(v=0.5, yaw_rate=0.1, joint_rates={"vessel": -9.0},
                              conveyor_on=True))
    sim.step(1)
    assert [n for n, _ in log] == tick
    calls = dict(log)
    lim = sim.spec.joint_speed["vessel"]
    assert calls["command"] == (u.v_ref, u.w_ref, -lim, u.dt)
    assert u.v_ref == pytest.approx(0.8 * u.dt) and u.w_ref == pytest.approx(0.6 * u.dt)
    assert calls["load"] == (True,)  # the conveyor feeds from the tick of its command on
    vessel, density = calls["update_payload"]
    assert vessel is sim.vessel is u.vessel and density == sim.material.density
    assert calls["update_support"] == (t,)
    assert (u.x, u.v, u.w, u.t) == (2.0, 0.5, 0.25, u.dt)
    assert u.q[sim.spec.joints["vessel"]] == -0.25
    log.clear()
    sim.step(1)
    assert [n for n, _ in log] == [n for n in tick if n != "relax"]  # relaxing is at 20 Hz
    log.clear()
    names = drive_layout("cad_truck").names
    sim.send(SiteJointCommand({**{n: float(k) for k, n in enumerate(names)},
                               sim.spec.joints["vessel"]: 9.0}))
    v_ref = u.v_ref
    sim.step(1)
    omega, rate, dt = dict(log)["command_wheels"]
    assert omega.tolist() == [0, 1, 2, 3, 4, 5] and (rate, dt) == (lim, u.dt)
    assert u.v_ref == v_ref and "command" not in dict(log)


def test_dynamic_truck_wall_time_split(monkeypatch, tmp_path):
    from coaria.backends import site_own_scene, site_unit
    sim = _own_scene_site(tmp_path, "cad_truck", motion="dynamic")
    now = [0.0]

    def takes(obj, name, seconds, f=lambda *a, **k: None):
        def timed(*a, **k):
            now[0] += seconds
            return f(*a, **k)
        monkeypatch.setattr(obj, name, timed)
    sim.unit.phys = body = _Truck([])
    sim.scene = SimpleNamespace(step=None)
    clock = SimpleNamespace(perf_counter=lambda: now[0])
    monkeypatch.setattr(site_own_scene, "time", clock)
    monkeypatch.setattr(site_unit, "time", clock)
    takes(body, "command", 1.0)
    takes(sim, "_dump_truck_tick", 2.0)
    takes(sim.terrain, "relax", 4.0)
    takes(body, "update_payload", 8.0)
    takes(body, "update_support", 16.0)
    takes(sim.scene, "step", 32.0)
    takes(body, "read", 64.0, body.read)
    before = dict(sim.timing)
    sim._tick_once()
    assert now[0] == 127.0  # every part ran once
    spent = {k: v - before[k] for k, v in sim.timing.items() if v != before[k]}
    assert spent == {"machine": 1.0, "terrain": 2.0 + 4.0 + 8.0 + 16.0, "physics": 32.0}


def test_truck_unit_restart_velocities_and_display(monkeypatch, tmp_path):
    from coaria.backends import site_unit
    from coaria.backends.site_physical import truck_wheel_joints
    u = _truck_unit(tmp_path)
    lay = SimpleNamespace(steering="skid", radius=0.5, track=2.0, sides=("left", "right"))
    bed = u.spec.joints["vessel"]
    wheels = truck_wheel_joints("cad_truck")
    u.v, u.w = 1.0, 0.5
    assert (u.joint_velocity(), u.base_twist(), u.summary()) == ({}, None, None)  # no body
    assert u.drive_velocity(lay) == [1.0, 3.0]
    assert [u.display_q()[w] for w in wheels] == [0.0] * 6
    log = []
    u.phys = body = _Truck(log)
    for start, first in ((u.post_build, "post_build"), (u.restart, "reset")):
        log.clear()
        start()
        assert [n for n, _ in log] == [first, "read"]
    assert u.joint_velocity() == {bed: -0.125} and u.work_contact_summary() is None
    assert u.drive_velocity(lay) == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]
    assert u.summary() == {"ticks": 3}
    monkeypatch.setattr(site_unit, "cad_truck_wheel_q", lambda tr, spin, susp: (
        (list(np.arange(12.0)), [*spin, *susp]) if tr is body.truck else None))
    q = u.display_q()
    assert [q[w] for w in wheels] == [0, 1, 2, 3, 4, 5]
    assert [q[f"{w}_susp"] for w in wheels] == [6, 7, 8, 9, 10, 11]
    assert q[bed] == -0.25 and u.q[wheels[1]] == 0.0  # `q` itself is left alone


@pytest.mark.parametrize("own", [True, False])
@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_truck"])
def test_dynamic_site_body_gets_the_parameters_of_the_config(machine, own, monkeypatch,
                                                             tmp_path):
    """SiteConfig.physical_params through the scene build, None: those of the machine. The build
    stops at the body, the Genesis calls before it are mocked."""
    from coaria.backends import site_own_scene, site_physical

    class Reached(Exception):
        pass

    def add_entities(self, scene, gs, out_dir, particles=False):
        raise Reached
    if machine == "cad_truck":
        default, cls = site_physical.truck_params(machine), site_physical.PhysicalSiteTruck
        other = replace(default, bed_lead=2 * default.bed_lead)
    else:
        default, cls = site_physical.crawler_params(machine), site_physical.PhysicalSiteCrawler
        other = replace(default, n_rollers=default.n_rollers + 2)
    params = other if own else None
    sim = _own_scene_site(tmp_path, machine, motion="dynamic", physical_params=params)
    monkeypatch.setitem(sys.modules, "genesis", MagicMock())
    monkeypatch.setattr(site_own_scene, "_disable_marker_xray", lambda: None)
    monkeypatch.setattr(site_own_scene, "vis_options", lambda q: None)
    monkeypatch.setattr(site_own_scene, "scene_kwargs", lambda q, **kw: {})
    monkeypatch.setattr(cls, "add_entities", add_entities)
    with pytest.raises(Reached):
        sim._build()
    assert type(sim.unit.phys) is cls
    assert sim.unit.phys.sim is sim.unit and sim.unit.scene is sim.scene
    assert sim.unit.phys.p is params if own else sim.unit.phys.p == default


def test_crawler_unit_asks_once_per_tick_whether_its_tool_is_off(tmp_path):
    u = _crawler_unit(tmp_path)
    t = HeightfieldTerrain(18.0, 18.0, 0.2, (-6.0, -9.0), MATERIALS["soil"])
    log, asked = [], []
    u.phys = _Crawler(u, log)
    u.tool_off = lambda: (asked.append(u.edge), True)[1]
    t.interact = lambda *a: pytest.fail("dug while off")
    u.tick(u.dt, 0, t)
    assert len(asked) == 1 and asked[0] is u.edge
    assert [n for n, _ in log] == ["reaction", "command"]
    assert log[0][1][0] is u.last and u.last.cut_volume == 0.0


def test_crawler_unit_start_and_restart_track_the_tool_of_the_body(monkeypatch, tmp_path):
    u = _crawler_unit(tmp_path)
    log = []
    u.phys = _Crawler(u, log)
    for start, first in ((u.post_build, "post_build"), (u.restart, "reset")):
        log.clear()
        prev = _edges_of_site_unit(monkeypatch)
        start()
        assert [n for n, _ in log] == [first, "read"] and len(prev) == 1
        np.testing.assert_array_equal(u._prev_edge, u.edge)
        np.testing.assert_allclose(
            u.edge, (u.tool_T() @ [u.tool_geometry.edge_xz[0], 0.0,
                                   u.tool_geometry.edge_xz[1], 1.0])[:3], atol=1e-12)
        monkeypatch.undo()


def test_site_unit_velocities_and_summaries_come_from_the_body(tmp_path):
    lay = SimpleNamespace(steering="skid", radius=0.5, track=2.0, sides=("left", "right"))
    art = SimpleNamespace(steering="articulated", radius=0.5)
    none = SimpleNamespace(steering="none")
    for u in (_crawler_unit(tmp_path), _kinematic_site_unit(tmp_path)):  # no body
        u.v, u.w = 1.0, 0.5
        assert u.joint_velocity() == {} and u.base_twist() is None
        assert u.drive_velocity(lay) == [1.0, 3.0] and u.drive_velocity(art) == [2.0]
        assert u.work_contact_summary() is None
    u = _crawler_unit(tmp_path)
    assert u.summary() is None
    u.phys = ph = _Crawler(u, [])
    ph.entity = SimpleNamespace(get_vel=lambda: np.ones((1, 3), np.float32),
                                get_ang=lambda: np.zeros((1, 3), np.float32))
    assert u.joint_velocity() == {j: float(k) for k, j in enumerate(ph.driven)}
    v, w = u.base_twist()
    assert (v.shape, v.dtype, w.shape) == ((3,), float, (3,)) and v.all() and not w.any()
    u.v = 0.0  # the rollers of the body, not the travel speed
    assert u.drive_velocity(lay) == [1.0, 3.0] and u.drive_velocity(art) == [2.0]
    assert u.drive_velocity(none) == []
    assert (u.summary(), u.work_contact_summary()) == ({"ticks": 1}, {"ticks": 2})


def test_site_unit_does_not_keep_its_host_alive(tmp_path):
    sim = _site(tmp_path)
    sim.step(1)
    host, u = weakref.ref(sim), sim.unit
    del sim
    assert host() is None and u.edge.any()


def test_fleet_reset_keeps_the_last_body_pose_of_the_excavator(monkeypatch, tmp_path):
    _needs_cad_wl()
    for m in ("cad_backhoe", "cad_truck"):
        if not CAD_MODELS[m].available():
            pytest.skip(f"assets/models ({m}) not present")
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    monkeypatch.setattr(FleetSimulator, "_build", lambda self: None)
    fleet = FleetSimulator(FleetConfig(motion="dynamic", grain_pool=0, out_dir=str(tmp_path)))
    u = fleet.exc
    u.phys = _SiteBody(dict(u.q))
    u.sync()
    u.track_tool()
    T, edge = u.base_T(), u._prev_edge
    prev = _edges_of_site_unit(monkeypatch)
    fleet.reset()  # no scene: the body is not put back
    assert fleet.exc is u and len(prev) == 1 and prev[0] is edge
    np.testing.assert_array_equal(fleet.exc.base_T(), T)


@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_own_scene_fleet_relaxes_between_the_excavator_tick_and_its_slot_out(monkeypatch, tmp_path, motion):
    _needs_cad_wl()
    for m in ("cad_backhoe", "cad_truck"):
        if not CAD_MODELS[m].available():
            pytest.skip(f"assets/models ({m}) not present")
    from coaria.backends.fleet_own_scene import OwnSceneFleet
    from coaria.backends.genesis_fleet import FleetConfig
    from coaria.backends.parts.tool import _ToolSlot
    monkeypatch.setattr(OwnSceneFleet, "_build", lambda self: None)
    fleet = OwnSceneFleet(FleetConfig(motion=motion, grain_pool=0, out_dir=str(tmp_path)))
    t, u, calls = fleet.terrain, fleet.exc, []
    shove = np.zeros(t.height.shape, bool)

    def note(name):  # the call, the payload on the terrain, the loader's cells kept out
        return lambda *a, **k: calls.append((name, t.payload_volume, t.other_blocked is shove))
    for name in ("tick", "support"):
        monkeypatch.setattr(u, name, note(name), raising=False)
    monkeypatch.setattr(t, "relax", note("relax"))
    slot = _ToolSlot()
    slot.shove_blocked = shove
    fleet.loader = SimpleNamespace(slot=slot, tick=note("loader tick"),
                                   support=note("loader support"))
    fleet.exc_slot.payload_volume = 0.1
    ground = t.total_volume()
    dynamic = motion == "dynamic"
    for tick in range(6):
        fleet._tick = tick
        fleet._tools_tick(record_total=tick == 0)
        want = [("tick", 0.1, True)]
        want += [("relax", 0.1, True)] * (tick % 5 == 0)
        want += [("support", 0.1, True)] * dynamic
        want += [("loader tick", 0.0, False)]
        want += [("loader support", 0.0, False)] * dynamic
        assert calls == want
        calls.clear()
    assert u.gt.total_volume == pytest.approx(ground + 0.1, rel=1e-12)
    assert fleet.exc_slot.payload_volume == 0.1 and t.payload_volume == 0.0


@pytest.mark.parametrize(("motion", "cls"), [("kinematic", KinematicSiteUnit),
                                             ("dynamic", CrawlerUnit)])
def test_fleet_excavator_is_a_unit_with_the_members_in_use(monkeypatch, tmp_path, motion, cls):
    """What the fleet, its telemetry and the scripts read, call or set on `FleetSimulator.exc`."""
    _needs_cad_wl()
    for m in ("cad_backhoe", "cad_truck"):
        if not CAD_MODELS[m].available():
            pytest.skip(f"assets/models ({m}) not present")
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    monkeypatch.setattr(FleetSimulator, "_build", lambda self: None)
    fleet = FleetSimulator(FleetConfig(motion=motion, grain_pool=0, out_dir=str(tmp_path)))
    u = fleet.exc
    assert type(u) is cls
    # outside the fleet
    assert u.spec.name == "cad_backhoe" and set(u.q) >= set(u.spec.joints.values())
    assert (u.x, u.y, u.yaw) == fleet.exc_cfg.start and u.v == 0.0
    assert set(u.timing) >= {"machine", "terrain"}
    s = u.state()
    assert (s.t, s.x, s.y, s.yaw, s.conveyor_on) == (0.0, u.x, u.y, u.yaw, False)
    assert u.ground_truth() is u.gt and u.last is u.gt.last
    np.testing.assert_array_equal(u.link_T(u.spec.tool.link), u.tool_T())
    assert u.base_T().shape == (4, 4)
    # in the fleet
    assert u.edge is u.gt.tool_edge and u.edge.any() and u.gt.total_volume == 0.0
    assert u.tool_geometry is u.spec.tool.geometry and u.tool_off is None
    assert set(u.display_q()) >= set(u.q) and u.cfg.physical_params is None
    assert u.work_contact_summary() is None and u.cfg is fleet.exc_cfg
    for name in ("reset", "send", "tick"):
        assert callable(getattr(u, name)), name
    for name in ("add_entities", "post_build", "restart", "support", "sync", "summary"):
        assert hasattr(u, name) == (motion == "dynamic"), name
    # on the shared terrain, which a reset renews
    fleet.terrain.height[:] += 0.25
    z = u.gt.base_z
    u.reset(fleet.terrain)
    assert u.gt.base_z == pytest.approx(z + 0.25)
    fleet.reset()
    assert fleet.exc is u and u.gt.base_z == z


def test_site_reset_takes_over_a_changed_config(tmp_path):
    sim = _site(tmp_path)
    sim.cfg.start, sim.cfg.init_joints = (1.0, 2.0, 0.5), {"boom": 5.0}  # beyond its limit
    sim.reset()
    assert (sim.x, sim.y, sim.yaw) == (1.0, 2.0, 0.5) and sim.q["boom_joint"] == 5.0
    sim.cfg.resistance, sim.cfg.relaxation = "wedge", "axis"
    sim.reset()
    assert sim.unit.cfg.resistance == "wedge" and sim.terrain.relaxation == "axis"
    truck = _site(tmp_path, "cad_truck")
    truck.cfg.relaxation = "axis"
    truck.reset()
    assert truck.vessel.hf.relaxation == "axis"


def test_the_bed_of_a_site_truck_has_no_limit(tmp_path):
    """No material falls over the boards of the bed, also after a reset."""
    sim = _site(tmp_path, "cad_truck")
    for _ in range(2):
        v0 = sim.terrain.total_volume()
        sim.vessel.add(np.array([2.3, 0.0]), 9.0)
        sim.step(100)
        assert sim.vessel.volume == pytest.approx(9.0)
        assert sim.terrain.total_volume() == pytest.approx(v0)
        sim.reset()


def test_a_viewer_opens_before_the_bodies_are_built(monkeypatch, tmp_path):
    """Genesis opens no viewer while another scene is built."""
    from coaria.backends import scene_physics
    from coaria.backends.scene_view import SceneView
    log = []
    monkeypatch.setattr(SceneView, "build", lambda self: log.append("view"))
    monkeypatch.setattr(scene_physics, "ScenePhysics", lambda *a, **k: log.append("physics"))
    sim = _site(tmp_path, motion="dynamic", show_viewer=True)
    sim._host.build()
    assert log[:2] == ["view", "physics"]


def test_site_picture_shows_the_tool_of_now(monkeypatch, tmp_path):
    """The simulated body has moved since the unit tracked its tool: the cameras that aim at the
    tool get the pose of now, and the velocity of the tool stays that of the tick."""
    from coaria.backends.scene_view import SceneView
    sim = _site(tmp_path, cameras=("chase",))
    u, view, seen = sim.unit, sim._host._view, []
    monkeypatch.setattr(SceneView, "pose_scene",
                        lambda self: seen.append((self._t, sim.gt.tool_pos.copy())))
    before, edge = sim.gt.tool_pos.copy(), u._prev_edge
    u.x, u.t = u.x + 0.5, 1.5
    view.pose_scene()
    ((t, pos),) = seen
    assert t == 1.5 and u._prev_edge is edge
    np.testing.assert_allclose(pos - before, [0.5, 0, 0], atol=1e-9)


def test_grains_of_a_site_truck_do_not_join_its_load(tmp_path):
    sim = _site(tmp_path, "cad_truck", grain_pool=5)
    grains = sim._host._grains
    p = sim.vessel_T()[:3, 3] + [0.0, 0.0, 0.5]
    assert sim.vessel.inside(np.zeros(3)) and grains._to_bed(p, 0.01) is False
    assert sim.vessel.volume == 0.0


def test_a_site_conveyor_can_come_change_and_go(tmp_path):
    """The conveyor of the configuration counts in every step; what it has fed stays counted."""
    from coaria.backends.parts.conveyor import ConveyorConfig
    from coaria.backends.site_unit import SiteDriveCommand
    sim, on = _site(tmp_path, "cad_truck"), SiteDriveCommand(conveyor_on=True)
    sim.cfg.conveyor = None
    sim.send(on)
    sim.step(10)
    assert sim.conveyor is None and sim.gt.fed_volume == 0.0
    sim.cfg.conveyor = ConveyorConfig(flow=0.2)
    sim.step(10)
    assert sim.gt.fed_volume == pytest.approx(0.02)
    sim.cfg.conveyor = ConveyorConfig(flow=0.4)
    sim.step(10)
    assert sim.gt.fed_volume == pytest.approx(0.06)
    sim.cfg.conveyor = None
    sim.step(10)
    assert sim.conveyor is None and sim.gt.fed_volume == pytest.approx(0.06)
    assert sim.total_volume() == pytest.approx(sim.v0 + 0.06)
    sim.cfg.conveyor = ConveyorConfig(flow=0.2)
    sim.reset()
    assert sim.conveyor.fed == sim.gt.fed_volume == 0.0


def test_a_site_scene_takes_over_what_changed_before_it_is_built(monkeypatch, tmp_path):
    from coaria.backends.scene_view import SceneView
    monkeypatch.setattr(SceneView, "build", lambda self: None)
    sim, params = _site(tmp_path), object()
    sim.cfg.physical_params, sim.cfg.cameras, sim.cfg.camera_hz = params, ("chase",), 10
    sim._host.build()
    view = sim._host._view
    assert sim._host.member.entry.params is params
    assert view.ticks.cameras == ("chase",) and view.terrain is sim.terrain
    assert sim.cameras is view.ticks and sim._every == view.every == 10


@pytest.mark.parametrize("hz", [60, 120, 240])
def test_site_rates_that_do_not_divide_a_second_in_ns(tmp_path, hz):
    sim = _site(tmp_path, physics_hz=hz)
    sim.step(hz)
    assert sim.t == pytest.approx(1.0) and sim._stamp_ns() == hz * (10**9 // hz)
    with pytest.raises(ValueError, match="multiple of 20"):
        _site(tmp_path, physics_hz=50)


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_truck"])
def test_the_terrain_of_a_site_can_be_replaced_by_a_copy(tmp_path, machine):
    import copy
    sim, ref = _site(tmp_path, machine), _site(tmp_path, machine)
    for s in (sim, ref):
        s.step(10)
    old = sim.terrain
    sim.terrain = copy.deepcopy(old)
    assert sim.terrain is not old
    for s in (sim, ref):
        s.step(30)
    assert np.array_equal(sim.terrain.height, ref.terrain.height)
    assert sim.total_volume() == ref.total_volume()
    with pytest.raises(ValueError, match="rigid grains"):
        grains = _site(tmp_path, machine, grain_pool=5)
        grains.terrain = old
