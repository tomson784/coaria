"""Fleet telemetry: the recorder on a stand-in simulator (no Genesis), the force parts of the T0
terrain model, and the offline video composer on synthetic data (small video)."""
import csv
import json
import math
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.fleet_telemetry import COLUMNS, FleetTelemetry, truck_struck_m3
from coaria.robots.dump_truck import TRUCKS
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain, StepReport

ROOT = Path(__file__).resolve().parents[1]


def _rot_y(pitch: float) -> np.ndarray:
    c, s = np.cos(pitch), np.sin(pitch)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def test_reaction_parts_sum_to_force():
    """force == cut + passive + weight on every tick of a push through a pile (cutting, then a
    full bucket pushed into the pile); weight is -V rho g along z."""
    mat = MATERIALS["crushed_stone"]
    t = HeightfieldTerrain(10.0, 8.0, 0.1, (0.0, -4.0), mat)
    t.add_pile((7.0, 0.0), 3.0, 1.5, 0.5, 2.0)
    geom = MODELS["cad_wl"].bucket
    seen = {"cut": False, "passive": False}
    for k in range(400):  # edge 3.2 m -> 7.2 m: the bucket fills, then is pushed on (passive)
        pose = BucketPose(np.array([2.0 + k * 0.01, 0.0, 0.85]), _rot_y(-0.05),
                          np.array([1.0, 0.0, 0.0]))
        rep = t.interact(geom, pose, 0.01)
        np.testing.assert_allclose(rep.force, rep.force_cut + rep.force_passive + rep.force_weight,
                                   atol=1e-9)
        assert rep.force_weight[2] == pytest.approx(-t.payload_volume * mat.density * 9.81)
        seen["cut"] |= np.linalg.norm(rep.force_cut) > 0
        seen["passive"] |= np.linalg.norm(rep.force_passive) > 0
    assert seen["cut"] and seen["passive"]


class _Entity:
    """Stand-in for the Genesis entity of a truck (numpy instead of tensors)."""

    def get_vel(self):
        return np.array([2.0, 0.0, 0.0])

    def get_links_net_contact_force(self):
        f = np.zeros((10, 3))
        f[2:8, 2] = [10e3, 11e3, 20e3, 21e3, 30e3, 31e3]
        return f

    def get_dofs_control_force(self, dofs):
        return np.full(len(dofs), 1000.0)

    def get_dofs_position(self, dofs):
        return np.full(len(dofs), 0.05)


def _fake_sim(with_entity: bool = False):
    spec = MODELS["cad_wl"]
    rep = StepReport(cut_volume=0.01, force=np.array([-3e3, 0.0, -4e3]),
                     force_cut=np.array([-3e3, 0.0, 0.0]), force_weight=np.array([0, 0, -4e3]))
    exc_joints = {"swing": "swing_joint", "boom": "boom_joint", "arm": "arm_joint",
                  "bucket": "bucket_joint"}

    def truck(name):
        T = np.eye(4)
        return NS(name=name, T=T, phase="parked", v_cmd=0.0, spec=TRUCKS["cad_truck"],
                  load=NS(volume=2.0), _payload_mass=3200.0,
                  entity=_Entity() if with_entity else None, wheel_dofs=list(range(6)),
                  wheel_links=list(range(2, 8)), susp_dofs=list(range(6, 12)))
    return NS(
        t=0.0, cfg=NS(control_hz=20), material=MATERIALS["crushed_stone"], stats={},
        timing={"machines": 0.0, "trucks": 0.0, "terrain": 0.0, "vis": 0.0, "render": 0.0},
        exc=NS(timing={"machine": 0.0, "terrain": 0.0}, gt=NS(last=None),
               spec=NS(joints=exc_joints), q={j: 0.5 for j in exc_joints.values()}),
        exc_policy=NS(phase="dig", cycle=1), exc_slot=NS(payload_volume=0.1),
        loader=NS(spec=spec, q={spec.steer_joint: 0.1, spec.boom_joint: 0.2,
                                spec.bucket_joint: -0.3}, v=1.5, slot=NS(payload_volume=0.4),
                  last=rep),
        loader_policy=NS(phase="approach_pile", pass_k=0),
        trucks=[truck("truck_a"), truck("truck_b")]), rep


def _run(sim, tel, steps=3):
    for k in range(steps):
        for _ in range(5):  # physics ticks of one control period
            sim.timing["machines"] += 0.002
            sim.exc.gt.last = StepReport(force=np.array([0.0, 0.0, -1e3 * (k + 1)]))
            tel.on_tick(sim)
        sim.timing["vis"] += 0.004
        sim.timing["render"] += 0.02
        sim.t += 0.05
        tel.sample(sim, wall_step_s=0.04)


def test_recorder_columns_units_and_values(tmp_path):
    sim, _ = _fake_sim()
    tel = FleetTelemetry(sim)
    sim.on_tick = tel.on_tick
    _run(sim, tel)
    tel.save(tmp_path, meta={"single_run": True})
    with open(tmp_path / "telemetry.csv") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 3 and list(rows[0]) == list(COLUMNS)
    meta = json.loads((tmp_path / "telemetry_meta.json").read_text())
    assert set(meta["columns"]) == set(COLUMNS)
    for c in ("exc_boom_deg", "wl_F_total_kN", "truck_b_tyre_Fz_axle0_kN", "rtf_1s"):
        assert meta["columns"][c]["unit"]
    # bucket forces are labelled as T0 model output, not applied in the kinematic model
    assert "NOT applied" in meta["columns"]["exc_F_peak_kN"]["source"]
    r = rows[-1]
    assert float(r["exc_boom_deg"]) == pytest.approx(math.degrees(0.5), rel=1e-5)
    assert float(r["wl_lift_deg"]) == pytest.approx(math.degrees(0.2), rel=1e-5)
    assert float(r["wl_F_total_kN"]) == pytest.approx(5.0)
    assert float(r["wl_F_cut_kN"]) == pytest.approx(3.0)
    assert float(r["wl_F_weight_kN"]) == pytest.approx(4.0)
    assert float(r["exc_F_peak_kN"]) == pytest.approx(3.0)  # step k = 2
    assert float(r["dt_physics_s"]) == pytest.approx(0.01)
    assert float(r["dt_render_s"]) == pytest.approx(0.02)
    assert float(r["rtf_step"]) == pytest.approx(1.25)
    assert float(r["rtf_cum"]) == pytest.approx(1.25)
    assert float(r["rtf_physics_only"]) == pytest.approx(5.0)
    assert float(r["truck_a_payload_t"]) == pytest.approx(2.0 * MATERIALS["crushed_stone"].density / 1e3)
    assert math.isnan(float(r["truck_a_tyre_Fz_sum_kN"]))  # no Genesis entity
    assert float(r["truck_rim_overflow_m3"]) == 0.0


def test_rim_overflow_columns_and_labels():
    from coaria.backends.fleet_telemetry import JOINT_SIGN
    sim, _ = _fake_sim()
    sim.stats.update(rim_overflow=0.7, rim_overflow_truck_b=0.7)
    tel = FleetTelemetry(sim)
    _run(sim, tel, steps=1)
    r = tel.rows[-1]
    assert r["truck_rim_overflow_m3"] == pytest.approx(0.7)
    assert r["truck_b_rim_overflow_m3"] == pytest.approx(0.7)
    assert r["truck_a_rim_overflow_m3"] == 0.0
    assert "T0 terrain" in COLUMNS["truck_b_rim_overflow_m3"][1]
    # joint sign conventions and the force-magnitude caveats are in the column sources
    for c, sign in JOINT_SIGN.items():
        assert sign in COLUMNS[c][1]
    assert "not a breakout force" in COLUMNS["wl_F_peak_kN"][1]
    assert "do not add up" in COLUMNS["wl_F_passive_kN"][1]


def test_recorder_reads_truck_entity():
    sim, _ = _fake_sim(with_entity=True)
    tel = FleetTelemetry(sim)
    _run(sim, tel, steps=1)
    r = tel.rows[-1]
    assert r["truck_b_v_mps"] == pytest.approx(2.0)
    assert [r[f"truck_b_tyre_Fz_axle{a}_kN"] for a in range(3)] == pytest.approx([21, 41, 61])
    assert r["truck_b_tyre_Fz_sum_kN"] == pytest.approx(123)
    assert r["truck_b_drive_torque_kNm"] == pytest.approx(6.0)
    assert r["truck_b_susp_comp_mm"] == pytest.approx(50.0)
    tel2 = FleetTelemetry(sim, truck_genesis=False)
    _run(sim, tel2, steps=1)
    assert math.isnan(tel2.rows[-1]["truck_b_v_mps"])


def test_struck_volume_of_cad_truck():
    assert truck_struck_m3(TRUCKS["cad_truck"]) == pytest.approx(8.93, abs=0.01)


@pytest.mark.parametrize("view", ["excavator", "truck_b"])
def test_composer_on_synthetic_run(tmp_path, view):
    imageio = pytest.importorskip("imageio")
    pytest.importorskip("matplotlib")
    pytest.importorskip("PIL")
    sim, _ = _fake_sim(with_entity=True)
    tel = FleetTelemetry(sim)
    n = 20
    _run(sim, tel, steps=n)
    tel.save(tmp_path, meta={"cameras": ["excavator", "follow_b"], "camera_res": [320, 180],
                             "quality": "fast", "truck_struck_m3": 8.93, "single_run": True})
    cam = {"excavator": "excavator", "truck_b": "follow_b"}[view]
    frames = [np.full((180, 320, 3), 10 * k, np.uint8) for k in range(n)]
    imageio.mimsave(tmp_path / f"fleet_{cam}.mp4", frames, fps=20, macro_block_size=8)
    out = tmp_path / f"telemetry_{view}.mp4"
    res = subprocess.run([sys.executable, str(ROOT / "scripts/make_fleet_telemetry_video.py"),
                          str(tmp_path), "--view", view], check=False, capture_output=True, text=True,
                         cwd=ROOT, env={"PYTHONPATH": str(ROOT / "src"), "PATH": "/usr/bin:/bin"})
    assert res.returncode == 0, res.stderr
    rd = imageio.get_reader(out)
    assert rd.count_frames() == n
    assert rd.get_data(0).shape == (1080, 1920, 3)
    rd.close()
    prev = out.with_name(out.stem + "_preview.jpg")
    assert prev.exists() and prev.stat().st_size < 300_000


def test_composer_footer_names_the_motion_model(monkeypatch):
    pytest.importorskip("imageio")
    pytest.importorskip("matplotlib")
    pytest.importorskip("PIL")
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    from make_fleet_telemetry_video import footer_lines
    res = (1280, 720)
    for key in ("motion", "dynamics"):  # dynamics: reports with the old name
        text = footer_lines({}, {key: "kinematic"}, res, res)[0]
        assert "NOT applied to the machine" in text
        text = footer_lines({}, {key: "dynamic" if key == "motion" else "physical"}, res, res)[0]
        assert "(dynamic)" in text and "acts on the machine" in text and "NOT" not in text
    assert "motion model not recorded" in footer_lines({}, {}, res, res)[0]


def test_composer_rejects_frame_row_mismatch(tmp_path):
    imageio = pytest.importorskip("imageio")
    sim, _ = _fake_sim()
    tel = FleetTelemetry(sim)
    _run(sim, tel, steps=10)
    tel.save(tmp_path)
    imageio.mimsave(tmp_path / "fleet_overview.mp4",
                    [np.zeros((64, 64, 3), np.uint8)] * 4, fps=20, macro_block_size=8)
    res = subprocess.run([sys.executable, str(ROOT / "scripts/make_fleet_telemetry_video.py"),
                          str(tmp_path), "--view", "overview"], check=False, capture_output=True, text=True,
                         cwd=ROOT, env={"PYTHONPATH": str(ROOT / "src"), "PATH": "/usr/bin:/bin"})
    assert res.returncode != 0 and "mismatch" in res.stderr
