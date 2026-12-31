"""Custom machines: format 2 manifests (kind "custom"), per-joint drive modes
(position / velocity / torque) with the torque clamp and the hold on expiry, the locomotion
types, the tool definition's side pour, the sample package
examples/machine_package/sample_mucking_loader and the built-in machines left as they were.

The manifest tests need only the standard library; the machine tests NumPy / trimesh; the
Genesis test Genesis on the host CPU (skipped otherwise)."""
import shutil
from pathlib import Path

import pytest

from coaria.machines import package as P

ROOT = Path(__file__).resolve().parents[1]
SAMPLE = ROOT / "examples" / "machine_package" / "sample_mucking_loader"
EXC = ROOT / "examples" / "machine_package" / "sample_excavator"
NAME = "sample_mucking_loader"


@pytest.fixture
def sample_path(monkeypatch):
    monkeypatch.setenv(P.ENV_VAR, str(SAMPLE))
    return SAMPLE


def _copy(tmp_path, src=SAMPLE, name="pkg", edit=None) -> Path:
    d = tmp_path / name
    shutil.copytree(src, d, ignore=shutil.ignore_patterns("__pycache__"))
    m = d / P.MANIFEST
    if edit is not None:
        m.write_text(edit(m.read_text()))
    return d


def _position_side_dump(t: str) -> str:
    """The sample with every joint position / velocity (the kinematic model takes it)."""
    return t.replace('mode = "torque"                     # the command is the joint torque',
                     'mode = "position"  # (test) was torque:', 1)


# ------------------------------------------------------------------ manifest
def test_sample_manifest_format_2_custom():
    pkg = P.load_package(SAMPLE)
    assert (pkg.name, pkg.kind, pkg.format) == (NAME, "custom", 2)
    assert list(pkg.joints) == ["steer", "boom", "bucket", "side_dump"]
    assert {r: pkg.drive_mode(r) for r in pkg.joints} == {
        "steer": "position", "boom": "velocity", "bucket": "velocity", "side_dump": "torque"}
    assert pkg.drive["side_dump"]["effort"] == 20000.0
    assert pkg.joint_speed["boom"] == 0.4
    lo = pkg.locomotion
    assert lo["type"] == "articulated" and lo["steer"] == "steer"
    assert lo["contact_length"] == pytest.approx(1.6 + 1.6 + 2 * 0.6)
    assert pkg.travel["track_gauge"] == 1.9
    assert pkg.tool["side_pour"] is True and pkg.tool["mode"] == "attitude"
    assert pkg.granular is False
    assert pkg.dynamic["roller_radius"] == 0.6 and pkg.dynamic["n_rollers"] == 2
    assert pkg.dynamic["plates"] is False and pkg.dynamic["rate_accel"] == {"steer": 0.5}


def test_format_1_manifest_reads_the_same_under_format_2(tmp_path):
    one = P.load_package(EXC)
    two = P.load_package(_copy(tmp_path, EXC, edit=lambda t: t.replace("format = 1",
                                                                       "format = 2")))
    assert one.format == 1 and two.format == 2
    for f in ("kind", "joints", "joint_speed", "travel", "tool", "dynamic", "demo", "drive",
              "locomotion"):
        assert getattr(one, f) == getattr(two, f), f
    assert one.drive_mode("boom") == "velocity"


@pytest.mark.parametrize("old, new, msg", [
    ("format = 2", "format = 1", 'kind "custom" needs format = 2'),
    ('mode = "velocity"                   # the command is the boom rate',
     'mode = "force"  #', "mode must be one of"),
    ("effort = 170000.0", "", "joints.boom.effort is required"),
    ('steer = "steer"', 'steer = "arm"', "must name a role"),
    ('type = "articulated"', 'type = "legs"', "locomotion.type must be one of"),
    ("front_length = 1.6", "front_length = 1.4", "must be equal for now"),
    ("[locomotion]", "[travel]\nmax_speed = 1.0\n[locomotion]", "no [joint_speed] / [travel]"),
    ("side_pour = true", "side_pour = 1", "side_pour must be true or false"),
    ("[control]", "[granular]\nparticles = true\n[control]", "no particle scene yet"),
    ("[joints.steer]", ("[joints.wheels]\njoint = 'x'\nspeed = 1.0\neffort = 1.0\n"
                        "[joints.steer]"), "'wheels' is reserved"),
    ('joint = "boom_joint"', 'joint = "articulation_joint"', "the same URDF joint twice"),
    ("[dynamic.rate_accel]", "[dynamic.rate_accel]\nlift = 1.0", "unknown key(s) ['lift']"),
])
def test_custom_manifest_errors(tmp_path, old, new, msg):
    d = _copy(tmp_path, edit=lambda t: t.replace(old, new, 1))
    with pytest.raises(P.PackageError) as e:
        P.load_package(d)
    assert msg in str(e.value)


def test_articulation_joint_cannot_take_torque(tmp_path):
    d = _copy(tmp_path, edit=lambda t: t.replace(
        'mode = "position"                   # the command is the articulation angle',
        'mode = "torque"  #', 1))
    with pytest.raises(P.PackageError, match="articulation joint takes position or velocity"):
        P.load_package(d)


def test_locomotion_is_only_for_custom(tmp_path):
    d = _copy(tmp_path, EXC, edit=lambda t: t + '\n[locomotion]\ntype = "none"\n')
    with pytest.raises(P.PackageError, match=r"\[locomotion\] is for kind"):
        P.load_package(d)


# ------------------------------------------------------------------ schema (core, pure)
def test_joint_command_schema_units_ranges_and_modes():
    from coaria.core.machine import JointDrive, joint_command_schema, joint_modes
    s = joint_command_schema("m_joints", [
        JointDrive("a", "position", 0.5, 100.0, 0.2, 1.0),
        JointDrive("b", "velocity", 0.4, 100.0),
        JointDrive("c", "torque", 1.0, 2000.0),
        JointDrive("d", "torque", 1.0, 500.0, prismatic=True)], [("drive", 4.0)])
    assert s.id == "m_joints/0.2" and s.role.value == "joint"
    assert [(c.name, c.unit, c.lo, c.hi, c.neutral) for c in s.inputs] == [
        ("a", "rad", 0.2, 1.0, 0.2), ("b", "rad/s", -0.4, 0.4, 0.0),
        ("c", "N m", -2000.0, 2000.0, 0.0), ("d", "N", -500.0, 500.0, 0.0),
        ("drive", "rad/s", -4.0, 4.0, 0.0)]
    assert [c.name for c in s.outputs][:4] == ["a_position", "b_position", "c_position",
                                               "d_position"]
    assert s.outputs[s.output_index("d_position")].unit == "m"
    assert joint_modes(s) == {"a": "position", "b": "velocity", "c": "torque", "d": "torque",
                              "drive": "velocity"}
    with pytest.raises(ValueError, match="finite limits"):
        joint_command_schema("x", [JointDrive("a", "position", 0.5, 1.0, float("-inf"), 1.0)])
    with pytest.raises(ValueError, match="2001"):  # out of range: refused, not clamped
        s.check_inputs((0.5, 0.0, 2001.0, 0.0, 0.0))


# ------------------------------------------------------------------ machine
np = pytest.importorskip("numpy")


def test_spec_schema_drive_layout_and_machine_info(sample_path):
    pytest.importorskip("trimesh")
    from coaria.adapters.ros2.samples.teleop_mapping import machine_info
    from coaria.backends.site_joint import drive_layout, joint_drives, site_joint_schema
    from coaria.machines.site_machine_io import logical_names
    from coaria.robots.site_machines import site_machine
    s = site_machine(NAME)
    assert s.kind == "custom" and s.extra["locomotion"]["type"] == "articulated"
    lay = drive_layout(NAME)
    assert (lay.names, lay.steering, lay.steer_joint) == (("drive",), "articulated",
                                                          "articulation_joint")
    assert lay.limit == pytest.approx(2.5 / 0.6)
    sch = site_joint_schema(NAME)
    assert sch.id == "sample_mucking_loader_joints/0.2"
    assert [c.unit for c in sch.inputs] == ["rad", "rad/s", "rad/s", "N m", "rad/s"]
    assert [d.mode for d in joint_drives(NAME)] == ["position", "velocity", "velocity",
                                                    "torque"]
    info = machine_info(NAME)
    assert info.joint_modes == ("position", "velocity", "velocity", "torque")
    assert info.mode_of("side_dump_joint") == "torque"
    assert logical_names(NAME)[2] == ()  # articulated: no left / right drive speeds


def test_package_converter_carries_torque(sample_path):
    pytest.importorskip("trimesh")
    from coaria.adapters.ros2.samples.teleop_mapping import machine_info
    from coaria.joint_io import load_converter
    info = machine_info(NAME)
    conv = load_converter("package", info)
    assert conv.schema.id == "sample_mucking_loader_levers/0.1"
    out = dict(zip([c.name for c in info.joint_schema.inputs],
                   conv.convert((1.2, 0.3, 50.0, -100.0, 100.0)), strict=True))
    assert out["drive"] == pytest.approx(1.2 / 0.6)
    assert out["articulation_joint"] == 0.3
    assert out["boom_joint"] == pytest.approx(0.2) and out["bucket_joint"] == pytest.approx(-0.8)
    assert out["side_dump_joint"] == pytest.approx(20000.0)  # 100 % lever = the effort (N m)


def test_converter_fallback_must_be_the_joint_fallback(sample_path):
    pytest.importorskip("trimesh")
    from coaria.adapters.ros2.samples.teleop_mapping import machine_info
    from coaria.joint_io.converter import check_converter
    info = machine_info(NAME)

    class Bad:
        schema = joint_schema = info.joint_schema

        def convert(self, values):
            v = list(values)
            v[0] = 0.5  # the articulation target 0.5 for the neutral signal
            return tuple(v)
    with pytest.raises(ValueError, match="joint fallback"):
        check_converter(Bad(), info)


def test_kinematic_model_rejects_torque_joints(sample_path):
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_joint import SiteJointBackend
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.site_commands import SiteJointCommand
    cfg, _ = build_scenario(NAME, device="cpu", motion="kinematic")
    sim = SiteSimulator(cfg)
    with pytest.raises(ValueError, match=r"take torque commands.*--motion dynamic"):
        SiteJointBackend(sim)
    with pytest.raises(ValueError, match="take torque commands"):
        sim.send(SiteJointCommand({"side_dump_joint": 100.0}))


def _kin_backend(monkeypatch, tmp_path):
    d = _copy(tmp_path, edit=_position_side_dump)
    monkeypatch.setenv(P.ENV_VAR, str(d))
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_joint import SiteJointBackend
    from coaria.backends.site_scenarios import build_scenario
    cfg, _ = build_scenario(NAME, device="cpu", motion="kinematic")
    be = SiteJointBackend(SiteSimulator(cfg))
    be.connect()
    return be


def _send(be, seq, seconds=0.2, **values):
    st = be.observe().machine.stamp
    be.send_command(be.schema.command(st, st.ns + round(seconds * 1e9), seq, **values))


def test_kinematic_position_mode_approaches_and_holds_on_expiry(monkeypatch, tmp_path):
    pytest.importorskip("trimesh")
    be = _kin_backend(monkeypatch, tmp_path)
    sim = be.sim
    _send(be, 1, seconds=2.0, articulation_joint=0.3, side_dump_joint=0.5)
    be.step(20)  # 0.2 s: at most 0.5 rad/s x 0.2 s
    assert sim.q["articulation_joint"] == pytest.approx(0.1, abs=1e-9)
    be.step(100)  # 1.2 s in total: reached, not overshot
    assert sim.q["articulation_joint"] == pytest.approx(0.3, abs=1e-9)
    assert sim.q["side_dump_joint"] == pytest.approx(0.5, abs=1e-9)
    be.step(100)  # the command expired at 2.0 s ... (2.2 s now)
    be.step(100)
    assert sim.q["articulation_joint"] == pytest.approx(0.3, abs=1e-9)  # held, not 0
    assert sim.q["side_dump_joint"] == pytest.approx(0.5, abs=1e-9)
    assert be.observe().machine.command_state.value == "expired"


def test_kinematic_articulated_travel(monkeypatch, tmp_path):
    pytest.importorskip("trimesh")
    from coaria.backends.site_joint import articulated_yaw_rate
    be = _kin_backend(monkeypatch, tmp_path)
    sim = be.sim
    _send(be, 1, seconds=5.0, articulation_joint=0.3)
    be.step(150)
    yaw0 = sim.yaw
    _send(be, 2, seconds=5.0, articulation_joint=0.3, drive=2.0)
    be.step(400)  # 4 s, speed ramp 0.8 m/s^2: 1.2 m/s after 1.5 s
    assert sim.v == pytest.approx(1.2, abs=1e-6)
    assert sim.w == pytest.approx(articulated_yaw_rate(be.layout, 1.2, 0.3), abs=1e-6)
    assert sim.yaw > yaw0
    fb = be.observe().machine
    assert fb.values[be.schema.output_index("drive_velocity")] == pytest.approx(2.0, abs=1e-6)


def test_articulated_yaw_rate_formula():
    import math

    from coaria.backends.site_joint import DriveLayout, articulated_yaw_rate, drive_travel
    lay = DriveLayout(("drive",), ("both",), 0.5, 1.8, 4.0, "articulated", "a", 1.5, 1.5)
    assert articulated_yaw_rate(lay, 1.0, 0.0) == 0.0
    w = articulated_yaw_rate(lay, 2.0, 0.4)
    assert w == pytest.approx(2.0 * math.sin(0.4) / (1.5 * math.cos(0.4) + 1.5))
    assert articulated_yaw_rate(lay, -2.0, 0.4) == pytest.approx(-w)  # reverse turns back
    assert drive_travel(lay, {"drive": 4.0}, {"a": 0.4}) == (2.0, pytest.approx(w))
    none = DriveLayout((), (), 1.0, 1.0, 1.0, "none")
    assert drive_travel(none, {}, {}) == (0.0, 0.0)


# ------------------------------------------------------------------ torque clamp / hold
class _Entity:
    """Records the Genesis control calls of PhysicalSiteCrawler (no Genesis needed)."""

    def __init__(self):
        self.calls = []

    def control_dofs_position_velocity(self, pos, vel, dofs):
        self.calls.append(("pd", np.arange(4)[dofs].tolist(), np.asarray(pos, float).copy()))

    def control_dofs_force(self, force, dofs):
        self.calls.append(("force", np.arange(4)[dofs].tolist(), np.asarray(force, float).copy()))


def _crawler(monkeypatch, tmp_path=None):
    if tmp_path is None:
        monkeypatch.setenv(P.ENV_VAR, str(SAMPLE))
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_physical import PhysicalSiteCrawler
    from coaria.backends.site_scenarios import build_scenario
    cfg, _ = build_scenario(NAME, device="cpu", motion="kinematic")
    sim = SiteSimulator(cfg)  # kinematic simulator: the crawler only reads spec / kin / q
    ph = PhysicalSiteCrawler(sim)
    ph.entity = _Entity()
    ph.jdof = [0, 1, 2, 3]
    ph.kp = np.ones(4)
    ph.q_target = np.array([sim.q[j] for j in ph.driven])
    ph.loads = []
    return sim, ph


def test_torque_mode_clamps_to_the_effort_and_holds_on_expiry(monkeypatch):
    pytest.importorskip("trimesh")
    sim, ph = _crawler(monkeypatch)
    assert ph.modes == ["position", "velocity", "velocity", "torque"]
    dt = sim.dt
    ph.command_joints(np.array([0.0, 0.0, 0.0, 25000.0]), hold=False, dt=dt)
    kind, dofs, tau = ph.entity.calls[-1]
    assert (kind, dofs) == ("force", [3]) and tau[0] == 20000.0  # clamped to the effort
    assert ph.entity.calls[-2][1] == [0, 1, 2]  # the other joints stay on the PD
    assert ph.torque_clamped_ticks.tolist() == [0, 0, 0, 1]
    ph.command_joints(np.array([0.0, 0.0, 0.0, -5000.0]), hold=False, dt=dt)
    assert ph.entity.calls[-1][2][0] == -5000.0
    sim.q["side_dump_joint"] = 0.37  # the joint moved under the torque
    ph.command_joints(np.array([0.0, 0.0, 0.0, 0.0]), hold=True, dt=dt)
    kind, dofs, _ = ph.entity.calls[-1]
    assert (kind, dofs) == ("pd", [0, 1, 2, 3])  # back on the PD: held, never zero torque
    assert ph.q_target[3] == pytest.approx(0.37)
    sim.q["side_dump_joint"] = 0.30  # sagging: the hold keeps the target where it began
    ph.command_joints(np.zeros(4), hold=True, dt=dt)
    assert ph.q_target[3] == pytest.approx(0.37)
    assert ph.hold_ticks.tolist() == [2, 0, 0, 2]
    assert all(c[0] == "pd" for c in ph.entity.calls[-2:])


def test_position_mode_rate_limit_and_ramp(monkeypatch):
    pytest.importorskip("trimesh")
    sim, ph = _crawler(monkeypatch)
    dt = sim.dt
    ph.command_joints(np.array([0.6, 0.0, 0.0, 0.0]), hold=False, dt=dt)
    # rate_accel steer 0.5 rad/s^2: the first step of the rate is 0.5 x dt
    assert ph.rate_last[0] == pytest.approx(0.5 * dt)
    for _ in range(400):
        ph.command_joints(np.array([0.6, 0.0, 0.0, 0.0]), hold=False, dt=dt)
        sim.q["articulation_joint"] = float(ph.q_target[0])  # an ideal joint follows
    assert ph.q_target[0] == pytest.approx(0.6, abs=1e-3)  # reached
    assert max(abs(ph.rate_last[0]), 0.0) <= 0.5 + 1e-12
    ph.command_joints(np.array([5.0, 0.0, 0.0, 0.0]), hold=False, dt=dt)  # beyond the limit
    for _ in range(600):
        ph.command_joints(np.array([5.0, 0.0, 0.0, 0.0]), hold=False, dt=dt)
        sim.q["articulation_joint"] = float(ph.q_target[0])
    assert ph.q_target[0] == pytest.approx(0.70)  # the joint limit


def test_built_in_crawlers_keep_velocity_mode_and_their_report(monkeypatch):
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_backhoe"].available():
        pytest.skip("assets/models not present")
    monkeypatch.delenv(P.ENV_VAR, raising=False)
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_joint import joint_drives, site_joint_schema
    from coaria.backends.site_physical import PhysicalSiteCrawler
    from coaria.backends.site_scenarios import build_scenario
    for m in ("cad_backhoe", "cad_dozer"):
        sch = site_joint_schema(m)
        assert sch.id == f"{m}_joints/0.1"
        assert {c.unit for c in sch.inputs} == {"rad/s"}
        assert joint_drives(m) is None
        cfg, _ = build_scenario(m, device="cpu", motion="kinematic")
        sim = SiteSimulator(cfg)
        ph = PhysicalSiteCrawler(sim)
        assert set(ph.modes) == {"velocity"} and ph._drive_summary() == {}
        assert set(sim.joint_modes().values()) == {"velocity"}
        sim.check_joint_modes()  # no error


# ------------------------------------------------------------------ tool definition
def test_side_pour_capacity_and_spill_side(sample_path):
    pytest.importorskip("trimesh")
    from dataclasses import replace

    from coaria.robots.kinematics import axis_angle
    from coaria.robots.site_machines import site_machine
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain
    g = site_machine(NAME).tool.geometry
    assert g.side_pour
    plain = replace(g, side_pour=False)
    t = HeightfieldTerrain(8.0, 8.0, 0.1, (-4.0, -4.0), MATERIALS["crushed_stone"])
    curl = axis_angle(np.array([0.0, -1.0, 0.0]), 0.6)  # curled: holds a load
    level = BucketPose(np.array([0.0, 0.0, 2.0]), curl, np.zeros(3))
    tilt = BucketPose(level.origin, curl @ axis_angle(np.array([1.0, 0.0, 0.0]), 0.5), np.zeros(3))
    c0 = t.bucket_capacity(g, level, confined=False)
    assert c0 == t.bucket_capacity(plain, level, confined=False)  # no roll: the same
    assert t.bucket_capacity(g, tilt, confined=False) < 0.5 * t.bucket_capacity(
        plain, tilt, confined=False)  # without side_pour the roll is taken as small
    # a full bucket tilted left end up pours over the right (-y) side plate
    t.payload_volume = c0
    h0 = t.height.copy()
    t.interact(g, tilt, 0.01)
    dh = t.height - h0
    assert dh.sum() > 0
    ys = t.y0 + (np.arange(dh.shape[1]) + 0.5) * t.cell
    assert float((dh.sum(0) * ys).sum() / dh.sum()) < -0.5


def test_tool_definition_drives_the_proxies(sample_path):
    pytest.importorskip("trimesh")
    from coaria.robots.site_machines import site_machine
    from coaria.terrain import tool_plates as TP
    g = site_machine(NAME).tool.geometry
    assert tuple(g.edge_xz) == (1.20, -0.50) and tuple(g.lip_xz) == (0.70, 0.36)
    assert g.mode == "attitude" and g.inner_profile_xz is not None
    plates = TP.bucket_plates(g)
    assert len(plates) >= 4  # floor, back, top, sides from the manifest's outline


# ------------------------------------------------------------------ check tool
def test_check_tool_static_steps(sample_path, tmp_path, capsys):
    pytest.importorskip("trimesh")
    pytest.importorskip("matplotlib")
    from coaria.machines.check import main
    assert main([str(SAMPLE), "--out", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "[torque]" in out and "lifts the bucket's left end" in out
    assert "side_dump  torque" in out and "hold empty" in out
    assert "sample_mucking_loader_joints/0.2" in out
    assert (tmp_path / "check.png").is_file()


def test_check_tool_kinematic_run_refuses_torque(sample_path, capsys):
    pytest.importorskip("trimesh")
    from coaria.machines.check import main
    assert main([str(SAMPLE), "--no-figure", "--run", "2", "--motion", "kinematic"]) == 1
    assert "take torque commands" in capsys.readouterr().out


def test_sample_check_run_dynamic_in_genesis_cpu(sample_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.machines.check_custom import run_custom
    r = run_custom(NAME, 40.0, "dynamic")
    rows = "\n".join(r["rows"])
    s = r["summary"]
    assert "out of time" not in rows
    assert s["joint_mode"]["side_dump"] == "torque"
    assert s["hold_ticks"]["side_dump"] > 100 and s["joint_saturated_ticks"]["boom"] == 0
    assert s["roll_max_deg"] < 2.0 and s["pitch_max_deg"] < 2.0
    # position target reached; the torque joint held after its command expired
    steer = next(x for x in r["rows"] if x.strip().startswith("steer"))
    assert abs(float(steer.rsplit("error ", 1)[1].split()[0])) < 0.01
    side = next(x for x in r["rows"] if x.strip().startswith("side_dump"))
    assert abs(float(side.rsplit("then ", 1)[1].split()[0])) < 0.005
