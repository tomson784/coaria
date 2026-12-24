"""`--policy idle` of the run scripts (coaria.policies.idle): the machines stand in the field and do
nothing. Without Genesis: the policies command zero travel / rates, hold the loader's articulation
and never end. With Genesis (CAD models; skipped without them): a few seconds of each run script
keep the base and the joints where they started (kinematic exactly, physical within a small
sag), the terrain volume, and write report.json / log.csv."""
import csv
import json
import subprocess
import sys
from pathlib import Path

import pytest

from coaria.core.contracts import ClockDomain, Observation, RobotState, Stamp
from coaria.policies.idle import IdleSitePolicy, IdleWheelLoaderPolicy

REPO = Path(__file__).resolve().parents[1]


def test_idle_site_policy_commands_nothing_and_never_ends():
    pytest.importorskip("numpy")
    from coaria.backends.genesis_site import MachineCommand, MachineState
    pol = IdleSitePolicy()
    for k in range(200):
        cmd = pol.act(MachineState(t=0.05 * k, x=1.0, y=2.0, yaw=0.3, v=0.0,
                                   joints={"boom": 0.4, "arm": -0.6}))
        assert cmd == MachineCommand()  # v, yaw_rate 0, no joint rates, conveyor off
    assert pol.phase == "idle" and pol.phase_t == pytest.approx(9.95)
    assert pol.log == [("idle", 0.0)] and pol.timeouts == [] and pol.cycle == 0


def test_idle_loader_policy_holds_the_first_articulation():
    pol = IdleWheelLoaderPolicy(50_000_000)
    for k, art in enumerate((0.21, 0.0, -0.3)):
        st = RobotState(articulation_angle=art, boom_angle=0.5, bucket_angle=0.1)
        obs = Observation(Stamp(k * 50_000_000, ClockDomain.SIM, 0), st)
        a = pol.act(obs)
        assert a.values == (0.0, 0.21, 0.0, 0.0)  # speed 0, articulation of the first step
        assert a.valid_at(obs.stamp) and a.sequence == k + 1
    assert pol.phase == "idle" and pol.phase_t == pytest.approx(0.1) and pol.pass_k == 0
    pol.reset()
    assert pol.articulation is None and pol.sequence == 0


# ------------------------------------------------------------------ Genesis runs of the scripts
def _need(models):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.robots.cad_models import CAD_MODELS
    if not all(CAD_MODELS[m].available() for m in models):
        pytest.skip("assets/models not present")


def _run(script, out, *args, seconds=3.0):
    p = subprocess.run([sys.executable, str(REPO / "scripts" / script), "--policy", "idle",
                        "--seconds", str(seconds), "--no-scenery", "--out", str(out), *args],
                       capture_output=True, text=True, timeout=900, cwd=REPO, check=False)
    assert p.returncode == 0, p.stderr[-3000:]


def _log(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0] if k not in ("phase", "patch_state")}, \
        [r["phase"] for r in rows]


def _drift(col):
    return max(abs(v - col[0]) for v in col)


# every machine in both motion models (dynamic: the crawlers' work joints on torque-limited PDs with
# holding feed-forward, the dump truck's bed on a hinge PD)
SITE_CASES = [(m, d) for m in ("cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck")
              for d in ("kinematic", "dynamic")]
PHYS_JOINT_TOL = 0.02  # rad over the run: the PD's sag under gravity, not a fall


@pytest.mark.parametrize(("machine", "motion"), SITE_CASES)
def test_run_site_idle_stands_still(machine, motion, tmp_path):
    _need([machine])
    _run("run_site.py", tmp_path, "--machine", machine, "--motion", motion)
    out = tmp_path / machine
    rep = json.loads((out / "report.json").read_text())
    assert rep["policy"] == "idle" and rep["phases"] == [["idle", 0.0]]
    assert rep["sim_s"] == pytest.approx(3.0, abs=0.06)  # ran the whole time
    assert rep["phase_timeouts"] == [] and rep["max_payload_m3"] == 0.0
    assert rep["volume_final_m3"] == pytest.approx(rep["volume_initial_m3"], rel=1e-9)
    d, phases = _log(out / "log.csv")
    assert set(phases) == {"idle"}
    joints = [k for k in d if k.startswith("q_")]
    if motion == "kinematic":  # the pose is integrated from the zero command: exact
        for k in ("x", "y", "yaw", "base_z", "pitch", *joints):
            assert _drift(d[k]) == 0.0, k
    else:  # rigid body on its tracks / wheels: settles, does not travel, the PDs hold the joints
        assert max(_drift(d["x"]), _drift(d["y"])) < 0.05
        assert _drift(d["yaw"]) < 0.01
        for k in joints:
            assert _drift(d[k]) < PHYS_JOINT_TOL, (k, _drift(d[k]))
    assert max(abs(v) for v in d["v"][5:]) < 0.05


@pytest.mark.parametrize("motion", ["dynamic", "kinematic"])
def test_run_dig_idle_stands_still(motion, tmp_path):
    _need(["cad_wl"])
    _run("run_dig.py", tmp_path, "--machine", "cad_wl", "--motion", motion, "--no-plots")
    out = tmp_path / "cad_wl_soil"
    rep = json.loads((out / "report.json").read_text())
    assert rep["machine"] == rep["model"] == "cad_wl"  # "model": the old key, same value
    assert rep["policy"] == "idle" and rep["phases"] == [[0.0, "idle"]]
    assert rep["sim_s"] == pytest.approx(3.0, abs=0.06) and rep["max_load_kg"] == 0.0
    assert rep["volume_rel_error"] < 1e-9 and rep["ledger_errors"] == []
    d, _ = _log(out / "log.csv")
    kin = motion == "kinematic"  # kinematic: exact; dynamic: settles on its tyres, PD sag
    assert max(_drift(d["x"]), _drift(d["y"])) <= (0.0 if kin else 0.05)
    tol = 0.0 if kin else 0.02
    for k in ("yaw", "steer", "boom", "bucket"):
        assert _drift(d[k]) <= tol, (k, _drift(d[k]))
    assert all(v == 0.0 for v in d["v_cmd"]) and all(v == 0.0 for v in d["boom_rate_cmd"])


def test_run_truck_loading_idle_stands_still(tmp_path):
    _need(["cad_wl", "cad_truck"])
    _run("run_truck_loading.py", tmp_path, "--motion", "kinematic")
    out = tmp_path / "cad_wl_crushed_stone"
    rep = json.loads((out / "report.json").read_text())
    assert rep["machine"] == rep["model"] == "cad_wl"  # "model": the old key, same value
    assert rep["policy"] == "idle" and rep["completed"] is False and rep["dumps"] == []
    assert rep["sim_s"] == pytest.approx(3.0, abs=0.06) and rep["truck_load_m3"] == 0.0
    assert rep["volume_rel_error"] < 1e-9 and rep["ledger_errors"] == []
    d, _ = _log(out / "log.csv")
    for k in ("x", "y", "yaw", "steer", "boom", "bucket", "edge_z"):
        assert _drift(d[k]) == 0.0, k


@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_fleet_idle_stands_still(motion, tmp_path):
    _need(["cad_backhoe", "cad_wl", "cad_truck"])
    import numpy as np

    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    sim = FleetSimulator(FleetConfig(policy="idle", motion=motion, scenery=False,
                                     out_dir=str(tmp_path), excavator="cad_backhoe",
                                     loader="cad_wl", truck="cad_truck", plant="cad"))
    v0 = sim.total_volume()
    exc_q0, wl_q0 = dict(sim.exc.q), dict(sim.loader.q)
    exc_T0, wl_T0 = sim.exc.base_T().copy(), sim.loader.base_T().copy()
    tr_T0 = [tr.T.copy() for tr in sim.trucks]
    while sim.t < 3.0:
        sim.step()
    assert not sim.finished() and sim.events == []
    assert [tr.phase for tr in sim.trucks] == ["parked", "parked"]
    assert sim.exc_policy.phase == sim.loader_policy.phase == "idle"
    assert sim.total_volume() == pytest.approx(v0, rel=1e-9)
    for tr, T0 in zip(sim.trucks, tr_T0, strict=True):  # rigid bodies: settle on the suspension
        assert np.linalg.norm(tr.T[:2, 3] - T0[:2, 3]) < 0.05
        assert tr.load.volume == 0.0
    tol = 0.0 if motion == "kinematic" else 0.02
    for T, T0 in ((sim.exc.base_T(), exc_T0), (sim.loader.base_T(), wl_T0)):
        assert np.linalg.norm(T[:2, 3] - T0[:2, 3]) <= (0.0 if motion == "kinematic" else 0.05)
    for q, q0 in ((sim.exc.q, exc_q0), (sim.loader.q, wl_q0)):
        for j in q0:
            if "wheel" in j or "track" in j or "roller" in j or "susp" in j:
                continue
            assert abs(q[j] - q0[j]) <= tol, (j, q[j], q0[j])
