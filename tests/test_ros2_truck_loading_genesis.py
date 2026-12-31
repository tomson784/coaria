"""Truck loading over the ROS 2 SIM bridge on Genesis (cad_wl + cad_truck, machine mode).

Runs in the coaria:ros2-genesis image (scripts/ros2_docker.sh test-genesis
tests/test_ros2_truck_loading_genesis.py); skipped where rclpy / coaria_msgs or Genesis is
missing, or without the public CAD models (assets/models: cad_wl, cad_truck).

One Genesis build per module (bridge scenario "truck_loading", physics on the CPU). Two runs of
one loading pass on it, as the dig test of tests/test_ros2_genesis.py:
(a) direct: in-process loop, TargetTracker + TruckLoadingPolicy on the feedback (no ROS);
(b) ROS: lockstep SimBridge + TrackerNode(source "truck_loading", drive "lockstep").
The policy reads the feedback and the prior layout only (`truck_loading_site`); the ground
truth (truck volume, pose) is read by this harness only, after the runs.

The loading sequence is a sample (gains, thresholds and timings as in the direct demo; nothing
is tuned here). Whether it completes in machine mode is a measured outcome, not a requirement
of the bridge: see the xfail on the outcome test. The parity part (same commands, same phase
log, no rejections) is the bridge's contract and is asserted hard."""
import threading
import time

import pytest

from coaria.control import TargetTracker, observation_from_feedback

try:  # any ImportError means "no ROS here" / "no Genesis here" (marker skip, see test_ros2_genesis)
    import genesis  # noqa: F401
    import rclpy  # noqa: F401
    import torch  # noqa: F401
    from coaria_msgs.msg import MachineCommand as MachineCommandMsg  # noqa: F401

    from coaria.adapters.ros2.backend import make_backend
    from coaria.adapters.ros2.bridge import SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    from coaria.adapters.ros2.tracker import TrackerNode
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs) or Genesis "
                                f"not available: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
TICK_NS = 10_000_000
PERIOD_NS = 50_000_000  # the policy's 20 Hz (truck_scenario.make_policy, control_hz 20)
MODEL, TRUCK, MATERIAL, MOTION = "cad_wl", "cad_truck", "crushed_stone", "dynamic"
POLICY_OPTIONS = {"model": MODEL, "truck": TRUCK, "passes": 1, "motion": MOTION}
SIM_CAP_S = 150.0  # simulated-time cap of one pass (the direct demo pass ends in < 45 s)
MAX_PERIODS = round(SIM_CAP_S * 1e9 / PERIOD_NS)
WALL_CAP_S = 3600.0  # wall-clock cap of the ROS run (CPU physics)


def _cad_available() -> bool:
    from coaria.robots.cad_models import CAD_MODELS
    return all(CAD_MODELS[m].available() for m in (MODEL, TRUCK))


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


@pytest.fixture(scope="module")
def be():
    if not _cad_available():
        pytest.skip("assets/models (cad_wl, cad_truck) absent")
    mp = pytest.MonkeyPatch()
    for k, v in SIM_ENV.items():
        mp.setenv(k, v)
    # material as the direct demo (scripts/run_truck_loading.py, where the policy's
    # yaw_rate_scale 0.94 comes from); the bridge default is "soil"
    b = make_backend("genesis", TICK_NS, model=MODEL, material=MATERIAL,
                     scenario="truck_loading", truck=TRUCK)
    yield b
    if b._connected:
        b.disconnect()
    mp.undo()


def _policy():
    # as TrackerNode builds it (tracker.make_policy; default urdf_dir outputs/urdf)
    from coaria.adapters.ros2.tracker import make_policy
    return make_policy("truck_loading", PERIOD_NS, **POLICY_OPTIONS)


def _harness_gt(be, pol) -> dict:
    """Ground truth read by the harness (never given to the policy)."""
    g = be.ground_truth()
    return {"truck_volume": g.truck_volume, "truck_side_spill": g.truck_side_spill,
            "truck_rim_overflow": g.truck_rim_overflow, "total_volume": g.total_volume,
            "initial_volume": be.initial_volume,
            "base_pos": tuple(round(float(x), 3) for x in g.base_pos),
            "base_yaw": round(float(g.base_yaw), 4), "edge_pos":
            tuple(round(float(x), 3) for x in g.edge_pos),
            "truck_pose": pol.p.truck_pose,
            "dump_goal": (tuple(round(float(x), 3) for x in pol.dump_goal(0)[0]),
                          round(float(pol.dump_goal(0)[1]), 4)),
            "odometry_pose": tuple(round(float(x), 3) for x in pol.pose())}


@pytest.fixture(scope="module")
def direct(be):
    """(a) The loop without ROS on the same backend: tracker + policy every 50 ms."""
    pol = _policy()
    t0 = time.monotonic()
    be.connect()
    try:
        obs, tr = be.observe(), TargetTracker()
        cmds, sensors, at_phase = [], set(), {}
        while pol.phase != "done" and len(cmds) < MAX_PERIODS:
            phase = pol.phase
            cmd = tr.command(obs.machine, pol.act(observation_from_feedback(obs.machine)))
            if pol.phase != phase and pol.phase in ("dump", "back_off"):
                at_phase[pol.phase] = _harness_gt(be, pol)  # harness only (start / end of dump)
            cmds.append((cmd.stamp.ns, cmd.sequence, cmd.values))
            be.send_command(cmd)
            obs = be.step(PERIOD_NS // be.tick_ns)
            sensors.add(obs.sensors)
        res = {"cmds": cmds, "log": list(pol.log), "timeouts": list(pol.timeouts),
               "phase": pol.phase, "sensors": sensors, "gt": _harness_gt(be, pol),
               "at_phase": at_phase,
               "sim_s": len(cmds) * PERIOD_NS / 1e9, "wall_s": time.monotonic() - t0}
        assert be.prepare_next_tick()
        res["gt_next"] = _harness_gt(be, pol)  # with the terrain part of the next tick
    finally:
        be.disconnect()
    print(f"\n[direct] {_summary(res)}")
    for ph, g in at_phase.items():
        print(f"[direct] ground truth at the start of {ph}: {g}")
    return res


@pytest.fixture(scope="module")
def ros(be, direct):
    """(b) Lockstep bridge + TrackerNode(source truck_loading). Stopped when the policy is done
    or after as many commands as the direct run (same simulated-time cap)."""
    mp = pytest.MonkeyPatch()
    for k, v in SIM_ENV.items():
        mp.setenv(k, v)
    cmds, lock = [], threading.Lock()

    def on_command(c, fb):
        with lock:
            cmds.append((c.stamp.ns, c.sequence, c.values))

    n_direct = len(direct["cmds"])
    t0 = time.monotonic()
    try:
        with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis"),
                       backend=be) as br:
            tn = TrackerNode(source="truck_loading", drive="lockstep", period_ns=PERIOD_NS,
                             tick_ns=TICK_NS, policy_options=POLICY_OPTIONS)
            tn.on_command = on_command
            timed_out = False
            with tn:
                end = time.monotonic() + WALL_CAP_S
                while not tn.done:
                    with lock:
                        if len(cmds) >= n_direct:
                            break
                    if time.monotonic() > end:
                        timed_out = True
                        break
                    time.sleep(0.05)
            # tn stopped: no more steps; the backend is still connected (bridge open)
            pol = tn.policy
            res = {"cmds": list(cmds), "log": list(pol.log), "timeouts": list(pol.timeouts),
                   "phase": pol.phase, "gt": _harness_gt(be, pol),
                   "sensors": {be.observe().sensors},
                   "rejected": br.rejected, "failed": br.failed, "prepares": br.prepares,
                   "step_failures": tn.step_failures, "wall_timed_out": timed_out,
                   "sim_s": len(cmds) * PERIOD_NS / 1e9, "wall_s": time.monotonic() - t0}
    finally:
        mp.undo()
    print(f"\n[ros] {_summary(res)} rejected={res['rejected']} "
          f"step_failures={res['step_failures']} failed={res['failed']} "
          f"prepares={res['prepares']} wall_timed_out={res['wall_timed_out']}")
    return res


def _summary(r) -> str:
    return (f"phase={r['phase']} sim_s={r['sim_s']:.2f} wall_s={r['wall_s']:.1f} "
            f"commands={len(r['cmds'])} log={r['log']} timeouts={r['timeouts']} gt={r['gt']}")


def test_lockstep_truck_loading_matches_direct_path(direct, ros):
    """The bridge contract: the ROS lockstep path adds no difference (hard)."""
    assert ros["rejected"] == 0 and ros["step_failures"] == 0 and ros["failed"] is None
    assert not ros["wall_timed_out"], "ROS run hit the wall-clock cap"
    assert ros["prepares"] > 0  # the terrain part of each next tick ran early
    assert direct["sensors"] == {()} and ros["sensors"] == {()}  # no ground truth in obs
    n = len(direct["cmds"])
    assert len(ros["cmds"]) >= n
    # bit-identical commands (CPU Genesis deterministic across reconnects, as the dig test)
    assert ros["cmds"][:n] == direct["cmds"]
    assert ros["log"] == direct["log"]  # same phases at the same simulation times
    assert ros["timeouts"] == direct["timeouts"]
    assert direct["phase"] == "done", _summary(direct)  # else the end-state check is vacuous
    assert ros["phase"] == "done" and len(ros["cmds"]) == n
    # final harness ground truth: the lockstep bridge may already have run the terrain part of the
    # next tick (`prepare_next_tick`: ground_truth() then shows it), depending on when the tracker
    # stopped. So the terrain-side values are those of the direct run at its end or after that part,
    # and the bucket edge is not compared
    g, d = ros["gt"], direct["gt"]
    for k in ("base_pos", "base_yaw", "odometry_pose", "truck_side_spill",
              "initial_volume"):
        assert g[k] == d[k], k
    ends = [{k: e[k] for k in ("truck_volume", "total_volume", "truck_rim_overflow")}
            for e in (d, direct["gt_next"])]
    assert {k: g[k] for k in ends[0]} in ends


def test_one_pass_reaches_done_and_conserves_volume(direct, ros):
    """Outcome of the sample cycle (harness ground truth), the parts that hold: done within the
    cap without a phase timeout, material in the bed, volume conserved (as
    tests/test_truck_loading.py)."""
    for r in (direct, ros):
        g = r["gt"]
        assert r["phase"] == "done", (r["log"], r["timeouts"], g)
        assert not r["timeouts"], r["timeouts"]
        assert g["truck_volume"] > 0.0, g
        assert g["total_volume"] == pytest.approx(g["initial_volume"], rel=1e-9), g


# Measured 2026-12-12 (coaria:ros2-genesis, CPU, both runs identical): phase "done" at 30.85 s
# with no phase timeout, but the dump missed most of the bed: truck_volume 1.08 m3,
# truck_side_spill 3.15 m3 (> 0.2 x truck_volume). At the start of "dump" the harness ground
# truth had base yaw -2.13 rad (plan -pi/2; odometry -1.99) and the bucket edge at
# (0.30, -10.02) m, i.e. behind the bed's rear end (bed x 0.35..5.65 m in the world, target
# x 3.0). The sample sequence is not tuned for machine mode with cad_wl / cad_truck; this
# records the outcome, it is not a bridge requirement. strict: a pass is reported as a failure
# so that this note gets updated.
@pytest.mark.xfail(strict=True, reason="untuned sample sequence, machine mode cad_wl/cad_truck "
                   "(measured 2026-12-12): truck_volume 1.08 m3 vs side spill 3.15 m3; heading "
                   "at dump -2.13 rad (plan -1.571), edge behind the bed")
def test_one_pass_side_spill_is_small(direct, ros):
    """Little side spill (< 0.2 x the volume in the bed), as tests/test_truck_loading.py."""
    for r in (direct, ros):
        g = r["gt"]
        assert g["truck_side_spill"] < 0.2 * g["truck_volume"], g
