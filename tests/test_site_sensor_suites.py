"""Site machine sensor suites: logical names, link twists, `SiteJointBackend.
sensor_taps()` and `SensorSuiteBackend` on the kinematic site machines (no Genesis scene: a
kinematic machine without cameras / grains never builds one). The dynamic variants run in
Genesis: tests/test_site_sensor_suites_genesis.py.

The privileged taps are read here as the evaluation reference only."""
import math

import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("yaml")

from coaria.backends.site_joint import JOINT_SITE_MACHINES, site_joint_schema
from coaria.core.machine import MachineCommand
from coaria.machine_io import SensorSuiteBackend, find_suite, load_suite
from coaria.machine_io.sensors.geodesy import LocalTangentPlane
from coaria.machine_io.sensors.models import rotate
from coaria.machines.site_machine_io import (
    SITE_LOGICAL_JOINTS,
    SITE_LOGICAL_LINKS,
    SITE_TRACK_SIDES,
)
from coaria.robots.cad_models import CAD_MODELS

needs_assets = pytest.mark.skipif(
    not all(CAD_MODELS[m].available() for m in JOINT_SITE_MACHINES),
    reason="assets/models (cad_backhoe, cad_dozer, cad_truck) not present")


def test_tables_cover_the_joint_machines():
    assert set(SITE_LOGICAL_LINKS) == set(SITE_LOGICAL_JOINTS) == set(SITE_TRACK_SIDES) \
        == set(JOINT_SITE_MACHINES)
    for m in JOINT_SITE_MACHINES:
        assert SITE_LOGICAL_LINKS[m][0] == "base_link"


@needs_assets
@pytest.mark.parametrize("machine", JOINT_SITE_MACHINES)
def test_names_match_the_model_and_the_joint_schema(machine):
    from coaria.backends.site_joint import drive_layout
    from coaria.robots.site_machines import site_machine
    spec = site_machine(machine)
    kin = spec.kinematics()
    links = {j.child for j in kin.joints.values()} | {j.parent for j in kin.joints.values()}
    assert set(SITE_LOGICAL_LINKS[machine]) <= links
    # the encoder joints are exactly the work joints of the joint command schema
    assert sorted(SITE_LOGICAL_JOINTS[machine]) == sorted(spec.joints.values())
    names = [c.name for c in site_joint_schema(machine).inputs]
    assert set(SITE_LOGICAL_JOINTS[machine]) <= set(names)
    assert ("track_left" in names) == bool(SITE_TRACK_SIDES[machine])
    assert set(drive_layout(machine).sides) >= set(SITE_TRACK_SIDES[machine])


@needs_assets
@pytest.mark.parametrize("machine", JOINT_SITE_MACHINES)
def test_link_twist_matches_finite_difference(machine):
    """URDFKinematics.link_twist = d/dt of link_transform (central difference) for a moving,
    tilted base and moving joints, every logical link."""
    from coaria.robots.kinematics import axis_angle
    from coaria.robots.site_machines import site_machine
    kin = site_machine(machine).kinematics()
    rng = np.random.default_rng(3)
    joints = list(SITE_LOGICAL_JOINTS[machine])
    q0 = {j: float(rng.uniform(-0.2, 0.2)) for j in joints}
    qd = {j: float(rng.uniform(-0.5, 0.5)) for j in joints}
    v_b, w_b = np.array([0.7, -0.2, 0.1]), np.array([0.05, -0.08, 0.3])
    p0 = np.array([3.0, -2.0, 0.4])
    R0 = axis_angle(np.array([0.3, 0.2, 1.0]), 0.7)

    def pose(t):
        T = np.eye(4)
        ang = np.linalg.norm(w_b) * t
        T[:3, :3] = axis_angle(w_b, ang) @ R0 if ang else R0
        T[:3, 3] = p0 + v_b * t
        return T, {j: q0[j] + qd[j] * t for j in joints}

    h = 1e-6
    for link in SITE_LOGICAL_LINKS[machine]:
        Tb, q = pose(0.0)
        T, v, w = kin.link_twist(link, q, qd, Tb, v_b, w_b)
        assert np.allclose(T, kin.link_transform(link, q, Tb))
        Tp = kin.link_transform(link, *reversed(pose(h)))
        Tm = kin.link_transform(link, *reversed(pose(-h)))
        v_fd = (Tp[:3, 3] - Tm[:3, 3]) / (2 * h)
        dR = (Tp[:3, :3] - Tm[:3, :3]) / (2 * h) @ T[:3, :3].T
        w_fd = np.array([dR[2, 1], dR[0, 2], dR[1, 0]])
        assert np.allclose(v, v_fd, atol=1e-5), (link, v, v_fd)
        assert np.allclose(w, w_fd, atol=1e-5), (link, w, w_fd)


def _backend(machine, tmp_path, motion="kinematic"):
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_joint import SiteJointBackend
    from coaria.backends.site_scenarios import build_scenario
    cfg, _ = build_scenario(machine, motion=motion, grain_pool=0, out_dir=str(tmp_path))
    return SiteJointBackend(SiteSimulator(cfg))


def drive_values(schema, turn=1.3, joint=0.5, travel=0.3):
    vals = []
    for c in schema.inputs:
        if c.name.startswith(("track", "wheel")):
            v = travel * c.hi * (turn if c.name.endswith("right") else 1.0)
        else:
            v = joint * c.hi
        vals.append(v)
    return tuple(vals)


def run_and_check(inner, machine, ticks=300):
    """Drive with a turning travel + moving work joints through SensorSuiteBackend; every
    GNSS fix must lie within 5 sigma of the true antenna point at its acquisition stamp,
    encoders within half a quantum of the joint, track / wheel speeds and the IMU yaw rate
    equal the taps (noise-free channels within their noise)."""
    suite = load_suite(find_suite(f"{machine}_basic/0.1"))
    be = SensorSuiteBackend(inner, suite)
    be.connect()
    S = be.schema
    vals = drive_values(S)
    ltp = LocalTangentPlane(suite.datum)
    truth = {}
    got = {s.name: 0 for s in suite.sensors}
    worst = {"gnss": 0.0, "enc": 0.0, "track": 0.0, "gyro_z": 0.0}
    for k in range(ticks):
        st = be.observe().stamp
        be.send_command(MachineCommand(st, st.ns + 100_000_000, k, S.id, vals, S))
        obs = be.step(1)
        truth[obs.stamp.ns] = inner.sensor_taps()  # privileged reference (evaluation only)
        assert obs.state.vehicle_velocity == 0.0  # no truth in the observation
        for f in obs.sensors:
            spec = suite.sensor(f.name)
            got[f.name] += 1
            tp = truth[f.stamp.ns]  # acquisition stamp = a tick's simulation time
            assert f.stamp.epoch == obs.stamp.epoch
            if spec.type == "gnss":
                lk = tp.links[spec.mount.link]
                off = rotate(lk.quat_xyzw, spec.mount.xyz)
                true = [lk.pos[i] + off[i] for i in range(3)]
                enu = ltp.lla_to_enu(*f.payload[:3])
                for i, std in enumerate(spec.noise.std):
                    err = abs(enu[i] - true[i])
                    assert err < 5 * std + 1e-6, (f.name, i, err)
                    worst["gnss"] = max(worst["gnss"], err)
            elif spec.type == "joint_encoder":
                err = abs(f.payload[0] - tp.joint_q[spec.param("joint")])
                assert err <= spec.noise.quantum / 2 + 1e-9
                worst["enc"] = max(worst["enc"], err)
            elif spec.type == "track_speed":
                err = abs(f.payload[0] - tp.track_surface_speed[spec.param("side")])
                assert err < 5 * spec.noise.std[0]
                worst["track"] = max(worst["track"], err)
            elif spec.type == "wheel_speed":
                assert abs(f.payload[0] - tp.wheel_surface_speed) < 5 * spec.noise.std[0]
            elif spec.type == "imu":
                lk = tp.links[spec.mount.link]
                w_true = rotate((-lk.quat_xyzw[0], -lk.quat_xyzw[1], -lk.quat_xyzw[2],
                                 lk.quat_xyzw[3]), lk.ang_vel)
                err = abs(f.payload[6] - w_true[2])
                # gyro: white noise + bias random walk (3 s at 1e-5 rad/s/sqrt(s))
                assert err < 5 * spec.noise.get("gyro_std") + 1e-3
                worst["gyro_z"] = max(worst["gyro_z"], err)
    health = be.sensor_health()
    for s in suite.sensors:  # every sensor produced at its rate (latency: the last ones queued)
        due = ticks * s.rate_hz // 100
        assert due - (s.latency_ns // 10_000_000) // (100 // s.rate_hz) - 1 <= got[s.name] \
            <= due, (s.name, got[s.name], due)
        assert health[s.name]["acquired"] == due and health[s.name]["dropped"] == 0
    return be, truth, worst


@needs_assets
@pytest.mark.parametrize("machine", JOINT_SITE_MACHINES)
def test_kinematic_suite_tracks_the_taps(machine, tmp_path):
    inner = _backend(machine, tmp_path)
    be, truth, worst = run_and_check(inner, machine)
    print(f"\n{machine} kinematic: worst |err| {worst}")
    last = truth[max(truth)]
    # the machine moved and turned; the base speed agrees with the drives (no slip)
    base = last.links["base_link"]
    speed = math.hypot(base.lin_vel[0], base.lin_vel[1])
    assert speed > 0.1 and abs(base.ang_vel[2]) > 0.01
    assert abs(speed - last.wheel_surface_speed) < 1e-6 + 0.02 * speed
    if SITE_TRACK_SIDES[machine]:
        ts = last.track_surface_speed
        assert ts["right"] > ts["left"] > 0
    # a reset starts a new epoch: the acquisition grid restarts, streams reseeded
    obs = be.reset()
    assert obs.sensors == () and be.sensor_health()[be.suite.sensors[0].name]["acquired"] == 0
    be.disconnect()


@needs_assets
def test_kinematic_base_twist_is_the_integrator_rates(tmp_path):
    """Kinematic: the finite-difference base twist equals the kinematic model's travel speed and
    yaw rate (x / y / yaw) on flat ground."""
    inner = _backend("cad_dozer", tmp_path)
    inner.connect()
    S = inner.schema
    vals = drive_values(S)
    for k in range(120):
        st = inner.observe().stamp
        inner.send_command(MachineCommand(st, st.ns + 100_000_000, k, S.id, vals, S))
        inner.step(1)
    sim = inner.sim
    base = inner.sensor_taps().links["base_link"]
    assert base.ang_vel[2] == pytest.approx(sim.w, abs=1e-9)
    assert base.lin_vel[0] == pytest.approx(sim.v * math.cos(sim.yaw), abs=1e-9)
    assert base.lin_vel[1] == pytest.approx(sim.v * math.sin(sim.yaw), abs=1e-9)


@needs_assets
def test_suite_machine_must_match_and_converter_on_top(tmp_path):
    from coaria.joint_io import ConvertingBackend, load_converter
    inner = _backend("cad_truck", tmp_path)
    with pytest.raises(ValueError, match="is for cad_backhoe"):
        SensorSuiteBackend(inner, load_suite(find_suite("cad_backhoe_basic/0.1")))
    with pytest.raises(ValueError, match="is for wheel_loader"):
        SensorSuiteBackend(inner, load_suite(find_suite("cad_wl_basic/0.1")))
    # the bridge's stack: converter -> SensorSuiteBackend -> SiteJointBackend
    sb = SensorSuiteBackend(inner, load_suite(find_suite("cad_truck_basic/0.1")))
    be = ConvertingBackend(sb, load_converter("sample_skid_drive", inner.machine_info()))
    be.connect()
    st = be.observe().stamp
    be.send_command(be.schema.command(st, st.ns + 500_000_000, 1, vehicle_speed=0.5))
    frames = []
    for _ in range(20):
        obs = be.step(1)
        frames += obs.sensors
        assert obs.machine.schema_id == be.schema.id
    assert {f.name for f in frames} >= {"imu_frame", "bed_encoder", "wheel_speed", "gnss_cab"}
    assert be.sensor_health()["wheel_speed"]["acquired"] == 10


def test_bridge_config_allows_site_suites_with_a_converter():
    from coaria.adapters.ros2.config import BridgeConfig
    cfg = BridgeConfig(backend="genesis", model="cad_dozer", joint_converter="identity",
                       sensor_suite="cad_dozer_basic/0.1", publish_tf_static=True)
    assert cfg.sensor_suite == "cad_dozer_basic/0.1"
    with pytest.raises(ValueError, match="sensor_suite needs machine_io_profile"):
        BridgeConfig(backend="genesis", model="cad_wl", joint_converter="identity",
                     sensor_suite="cad_wl_basic/0.1")
    with pytest.raises(ValueError, match="sensor_suite needs machine_io_profile"):
        BridgeConfig(sensor_suite="cad_wl_basic/0.1")
    with pytest.raises(ValueError, match="publish_eval_gt needs machine_io_profile"):
        BridgeConfig(backend="genesis", model="cad_dozer", joint_converter="identity",
                     sensor_suite="cad_dozer_basic/0.1", publish_eval_gt=True)


# expected /tf_static mounts (child frame -> parent link) per shipped suite; the site machines'
# track / wheel speed sensors are reported in base_link itself (frame_id == mount.link): no
# transform (tf2 refuses base_link -> base_link). The wheel-loader suites are unaffected (their
# wheel_speed frame base_link hangs on rear_body).
def _old_mount_frames(suite):
    """The mount selection before the identity rule (supported, no encoders, first per frame)."""
    out, seen = [], set()
    for s in suite.sensors:
        if s.supported and s.type != "joint_encoder" and s.frame_id not in seen:
            seen.add(s.frame_id)
            out.append(s)
    return out


@pytest.mark.parametrize("suite_id", ["cad_backhoe_basic/0.1", "cad_backhoe20_basic/0.1",
                                      "cad_dozer_basic/0.1",
                                      "cad_truck_basic/0.1", "cad_wl_basic/0.1",
                                      "cad_wl_gnss_heading/0.1", "cad_wl_multi_sensor/0.1",
                                      "wl_full_example/0.1", "wl_retrofit_example/0.1"])
def test_mount_frames_skip_self_transforms(suite_id):
    suite = load_suite(find_suite(suite_id))
    mf = suite.mount_frames()
    assert all(s.frame_id != s.mount.link for s in mf)
    assert len({s.frame_id for s in mf}) == len(mf)
    assert [s.name for s in mf] == [s.name for s in _old_mount_frames(suite)
                                    if s.frame_id != s.mount.link]
    selfs = {s.name for s in suite.sensors if s.frame_id == s.mount.link}
    if suite.machine == "wheel_loader":
        assert not selfs and list(mf) == _old_mount_frames(suite)
    else:
        want = {"cad_backhoe": {"track_speed_left", "track_speed_right"},
                "cad_backhoe20": {"track_speed_left", "track_speed_right"},
                "cad_dozer": {"track_speed_left", "track_speed_right"},
                "cad_truck": {"wheel_speed"}}[suite.machine]
        assert selfs == want
        assert not {s.name for s in mf} & want


def test_identity_mount_required_when_frame_is_the_link():
    from coaria.core.sensors import MountPose, Noise, SensorSpec
    kw = {"name": "v", "type": "wheel_speed", "frame_id": "base_link", "rate_hz": 20,
          "latency_ns": 0, "noise": Noise(std=(0.01,))}
    SensorSpec(mount=MountPose("base_link", (0.0, 0.0, 0.0)), **kw)
    SensorSpec(mount=MountPose("rear_body", (0.0, 0.0, 0.5)), **kw)  # cad_wl style
    with pytest.raises(ValueError, match="must be the identity"):
        SensorSpec(mount=MountPose("base_link", (0.0, 0.0, 0.5)), **kw)
    with pytest.raises(ValueError, match="must be the identity"):
        SensorSpec(mount=MountPose("base_link", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0)), **kw)
