"""Joint-level commands of the site machines.

No Genesis scene: the schemas, the skid-steering conversion, the sample converter, the command
contract of `SiteJointBackend` over the kinematic machines (no scene is built without cameras,
grains, particles or the dynamic motion model). The last tests drive the physical machines in Genesis
(host CPU backend; skipped without Genesis): equal track / wheel speeds drive straight ahead,
expiry stops, opposite speeds turn, the work joint follows its rate.
"""

import math

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.site_joint import (
    JOINT_SITE_MACHINES,
    SiteJointBackend,
    drive_layout,
    site_joint_schema,
    site_machine_info,
    skid_travel,
)
from coaria.backends.site_scenarios import build_scenario
from coaria.core.machine import CommandState, MachineCommand, SchemaRole
from coaria.joint_io import ConvertingBackend, load_converter
from coaria.robots.cad_models import CAD_MODELS

pytestmark = pytest.mark.skipif(
    not all(CAD_MODELS[m].available() for m in JOINT_SITE_MACHINES),
    reason="assets/models (cad_backhoe, cad_dozer, cad_truck) not present")


def _cmd(be, values, seq, ttl_ns=200_000_000, schema=None):
    st = be.observe().stamp
    S = schema or be.schema
    return MachineCommand(st, st.ns + ttl_ns, seq, S.id, tuple(float(v) for v in values))


def _backend(machine, tmp_path, motion="kinematic"):
    cfg, _ = build_scenario(machine, motion=motion, grain_pool=0, out_dir=str(tmp_path))
    return SiteJointBackend(SiteSimulator(cfg))


def test_schemas_name_the_work_joints_and_the_drives():
    names = {m: [c.name for c in site_joint_schema(m).inputs] for m in JOINT_SITE_MACHINES}
    assert names["cad_backhoe"] == ["swing_joint", "boom_joint", "arm_joint", "bucket_joint",
                                    "track_left", "track_right"]
    assert names["cad_dozer"] == ["blade_lift_joint", "blade_tilt_joint", "track_left",
                                  "track_right"]
    assert names["cad_truck"] == ["bed_joint"] + [f"wheel_{k}_{s}" for k in range(3)
                                                  for s in ("left", "right")]
    for m in JOINT_SITE_MACHINES:
        S = site_joint_schema(m)
        assert S.id == f"{m}_joints/0.1" and S.role is SchemaRole.JOINT
        assert S.fallback_inputs() == (0.0,) * len(S.inputs)
        lay = drive_layout(m)
        # full travel speed fits the drive limit
        from coaria.robots.site_machines import site_machine
        assert lay.limit * lay.radius >= site_machine(m).max_speed
    with pytest.raises(ValueError, match="joint commands"):
        drive_layout("no_such_machine")


@pytest.mark.parametrize("machine", JOINT_SITE_MACHINES)
def test_sample_skid_drive_inverts_the_skid_travel(machine):
    S = site_joint_schema(machine)
    lay = drive_layout(machine)

    class _Be:  # what site_machine_info reads
        pass
    be = _Be()
    be.machine, be.joint_schema, be.layout = machine, S, lay
    be.work_joints = tuple(c.name for c in S.inputs if c.name not in lay.names)
    conv = load_converter("sample_skid_drive", site_machine_info(be))
    v, w = 0.6, 0.2
    rates = [0.1] * len(be.work_joints)
    out = conv.convert((v, w, *rates))
    S.check_inputs(out)
    assert out[:len(rates)] == tuple(rates)
    vv, ww = skid_travel(lay, dict(zip([c.name for c in S.inputs], out, strict=True)))
    assert vv == pytest.approx(v) and ww == pytest.approx(w)
    with pytest.raises(ValueError):  # the wheel-loader sample does not fit
        load_converter("sample_wl_drive", site_machine_info(be))


def test_kinematic_backhoe_drives_turns_and_stops_on_expiry(tmp_path):
    be = _backend("cad_backhoe", tmp_path)
    obs = be.reset()
    assert obs.machine.command_state is CommandState.NO_COMMAND
    lay = be.layout
    x0, yaw0 = be.sim.x, be.sim.yaw
    w = 0.5 / lay.radius
    be.send_command(_cmd(be, (0, 0, 0, 0, w, w), 0, ttl_ns=10**9))
    obs = be.step(100)  # 1 s
    assert obs.machine.command_state is CommandState.ACTIVE
    sim = be.sim
    d = math.hypot(sim.x - x0, sim.y)
    assert 0.2 < d < 0.5  # 0.8 m/s^2 ramp to 0.5 m/s
    assert abs(sim.yaw - yaw0) < 1e-9
    fb = dict(zip([c.name for c in be.schema.outputs], obs.machine.values, strict=True))
    assert fb["track_left_velocity"] == pytest.approx(sim.v / lay.radius)
    obs = be.step(150)  # command expired at 1 s: fallback, the ramp stops the machine
    assert obs.machine.command_state is CommandState.EXPIRED
    assert obs.machine.applied_inputs == (0.0,) * 6
    assert sim.v == 0.0
    be.send_command(_cmd(be, (0, 0, 0, 0, -w, w), 1, ttl_ns=10**9))
    be.step(100)
    assert sim.yaw - yaw0 > 0.05  # left track back, right forward: turns left
    with pytest.raises(ValueError, match="sequence"):
        be.send_command(_cmd(be, (0,) * 6, 1))
    with pytest.raises(ValueError):  # out of range: refused, not clamped
        be.send_command(_cmd(be, (0, 0, 0, 0, 10 * lay.limit, 0), 2))


def test_kinematic_dozer_blade_follows_its_rate_and_holds(tmp_path):
    be = _backend("cad_dozer", tmp_path)
    be.reset()
    j = "blade_lift_joint"
    q0 = be.sim.q[j]
    be.send_command(_cmd(be, (0.1, 0, 0, 0), 0, ttl_ns=500_000_000))
    obs = be.step(50)
    fb = dict(zip([c.name for c in be.schema.outputs], obs.machine.values, strict=True))
    assert be.sim.q[j] - q0 == pytest.approx(0.05, abs=1e-6)
    assert fb[f"{j}_velocity"] == pytest.approx(0.1)
    q1 = be.sim.q[j]
    be.step(50)  # expired: held
    assert be.sim.q[j] == pytest.approx(q1)


def test_kinematic_truck_through_the_sample_converter(tmp_path):
    inner = _backend("cad_truck", tmp_path)
    conv = load_converter("sample_skid_drive", site_machine_info(inner))
    be = ConvertingBackend(inner, conv)
    obs = be.reset()
    assert obs.machine.schema_id == "sample_skid_drive/0.1"
    # ideal simulator values, also through the converter (the inner backend's)
    assert inner.capabilities.state_source == "ideal"
    assert be.capabilities.state_source == "ideal"
    x0 = inner.sim.x
    be.send_command(_cmd(be, (1.0, 0.0, 0.0), 0, ttl_ns=10**9, schema=conv.schema))
    obs = be.step(100)
    assert obs.machine.applied_inputs == (1.0, 0.0, 0.0)
    d = math.hypot(inner.sim.x - x0, inner.sim.y)
    assert 0.3 < d < 0.7, d  # 0.8 m/s^2 ramp to 1 m/s


# ---------------------------------------------------------------- Genesis (CPU)
def _physical(machine, tmp_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    be = _backend(machine, tmp_path, "dynamic")
    be.reset()
    return be


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_backhoe20", "cad_dozer"])
def test_physical_crawler_follows_the_track_speeds(machine, tmp_path):
    be = _physical(machine, tmp_path)
    sim, lay, S = be.sim, be.layout, be.schema
    n = len(S.inputs)
    x0, y0, yaw0 = sim.x, sim.y, sim.yaw
    w = 0.4 / lay.radius
    be.send_command(_cmd(be, (0,) * (n - 2) + (w, w), 0, ttl_ns=2 * 10**9))
    obs = be.step(200)
    fb = dict(zip([c.name for c in S.outputs], obs.machine.values, strict=True))
    assert fb["track_left_velocity"] == pytest.approx(w, rel=0.2)
    assert fb["track_right_velocity"] == pytest.approx(w, rel=0.2)
    d = math.hypot(sim.x - x0, sim.y - y0)
    assert 0.3 < d < 1.0, d  # 0.4 m/s for 2 s at most (tracks slip)
    assert abs(sim.yaw - yaw0) < 0.05
    obs = be.step(150)  # expired: tracks stopped
    assert obs.machine.command_state is CommandState.EXPIRED
    assert abs(sim.v) < 0.05
    yaw1 = sim.yaw
    be.send_command(_cmd(be, (0,) * (n - 2) + (-w, w), 1, ttl_ns=2 * 10**9))
    be.step(200)
    assert sim.yaw - yaw1 > 0.05  # turns left (less than the no-slip value: skid steering)
    assert np.isfinite([sim.x, sim.y, sim.yaw, *sim.q.values()]).all()


def test_physical_backhoe_boom_follows_its_rate(tmp_path):
    be = _physical("cad_backhoe", tmp_path)
    q0 = be.sim.q["boom_joint"]
    be.send_command(_cmd(be, (0, 0.2, 0, 0, 0, 0), 0, ttl_ns=10**9))
    obs = be.step(100)
    fb = dict(zip([c.name for c in be.schema.outputs], obs.machine.values, strict=True))
    assert be.sim.q["boom_joint"] - q0 == pytest.approx(0.2, abs=0.05)
    assert fb["boom_joint_velocity"] == pytest.approx(0.2, abs=0.08)
    q1 = be.sim.q["boom_joint"]
    be.step(100)  # expired: held
    assert be.sim.q["boom_joint"] == pytest.approx(q1, abs=0.02)


def test_physical_truck_follows_the_wheel_speeds_and_tips(tmp_path, monkeypatch):
    be = _physical("cad_truck", tmp_path)
    be.connect()  # builds the scene (as the bridge does) and resets
    # the empty bed load is on the payload link from the build: the first tick does not call
    # the link-mass setter (its first call compiles kernels and stalled that tick, about
    # 0.65 s; docs/ros2.md section 16.7)
    ent, calls = be.sim._phys.entity, []
    orig = ent.set_links_mass
    monkeypatch.setattr(ent, "set_links_mass", lambda *a, **k: (calls.append(a), orig(*a, **k)))
    be.step(1)
    assert be.sim._phys.truck._payload_mass == 1.0 and not calls
    monkeypatch.undo()
    sim, lay = be.sim, be.layout
    x0, y0 = sim.x, sim.y
    w = 1.0 / lay.radius
    be.send_command(_cmd(be, (0.0,) + (w,) * 6, 0, ttl_ns=2 * 10**9))
    obs = be.step(200)
    fb = dict(zip([c.name for c in be.schema.outputs], obs.machine.values, strict=True))
    assert np.mean([fb[f"{n}_velocity"] for n in lay.names]) == pytest.approx(w, rel=0.2)
    d = math.hypot(sim.x - x0, sim.y - y0)
    assert 0.8 < d < 2.1, d  # 1 m/s for 2 s at most
    be.step(150)
    assert abs(sim.v) < 0.05  # expired: wheels stopped
    q0 = sim.q["bed_joint"]
    be.send_command(_cmd(be, (-0.2,) + (0.0,) * 6, 1, ttl_ns=10**9))  # negative tips up
    be.step(100)
    assert sim.q["bed_joint"] - q0 == pytest.approx(-0.2, abs=0.06)


# ---------------------------------------------------------------- ROS bridge hosting (no ROS)
def test_bridge_config_and_factory_for_site_machines():
    from coaria.adapters.ros2.backend import SITE_JOINT_MODELS, make_backend
    from coaria.adapters.ros2.config import BridgeConfig
    assert SITE_JOINT_MODELS == JOINT_SITE_MACHINES
    with pytest.raises(ValueError, match="joint_converter"):
        BridgeConfig(backend="genesis", model="cad_backhoe")
    # TODO(bridge): the site machines now provide the camera hand-over
    # (tests/test_site_camera_drain.py); whether BridgeConfig accepts cameras for them (and
    # maps render_mode "auto" to the site's "deferred" in lockstep and "split" in realtime) is
    # asserted by the bridge's tests.
    with pytest.raises(ValueError, match="motion must be one of"):
        BridgeConfig(backend="genesis", model="cad_dozer", joint_converter="identity",
                     motion="mpm")
    BridgeConfig(backend="genesis", model="cad_truck", joint_converter="sample_skid_drive",
                 motion="dynamic")
    pytest.importorskip("genesis")
    with pytest.raises(ValueError, match="joint-level"):
        make_backend("genesis", 10_000_000, model="cad_backhoe")
    be = make_backend("genesis", 10_000_000, model="cad_dozer", control_mode="joint")
    assert isinstance(be, SiteJointBackend) and be.tick_ns == 10_000_000
    be.connect()
    obs = be.step(3)
    assert obs.stamp.ns == 30_000_000 and obs.machine.schema_id == "cad_dozer_joints/0.1"
    info = be.machine_info()
    assert info.wheel_joints == ("track_left", "track_right") and info.track > 0
