"""External-topic end-to-end: the bridge as a separate process + the ext_topics sample nodes + a recorder
(coaria.adapters.ros2.ext_topics.e2e). Runs in the coaria:ros2-ext-topics image (scripts/ros2_ext_topics.sh
test tests/test_ros2_ext_topics_e2e.py, about 4 min); skipped where rclpy / com3_msgs, cad_backhoe
(assets/models) or Genesis is missing.

Uses the example files in examples/ros2_ext_topics as they are. The bounds are loose sanity limits of
single runs on the provisional kinematics and gains, not machine requirements. The full
measurement (more scenarios, CSV) is `scripts/ros2_ext_topics.sh e2e --out-dir docs/bench`."""
import importlib.util

import pytest

try:  # any ImportError means "no ROS / com3_msgs here"
    import com3_msgs.msg  # noqa: F401
    import rclpy  # noqa: F401

    from coaria.adapters.ros2.ext_topics import e2e
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"rclpy / com3_msgs not available: "
                                f"{MISSING}")
SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}


def _backhoe_available() -> bool:
    try:
        from coaria.robots.cad_models import CAD_MODELS
        return CAD_MODELS["cad_backhoe"].available()
    except ImportError:
        return False


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


def _by_scenario(results):
    return {r.scenario: r for r in results}


def _check_common(r):
    assert r.get("rtf_observed") > 0.9, r.metrics
    assert r.get("expired_front_during_run") == 0, r.metrics  # streamed at 10 Hz < TTL
    assert r.get("expired_drive_during_run") == 0, r.metrics


def _check_expiry(r, joint):
    assert r.outcome == "expired", r.metrics
    ttl = r.get("ttl_setting")
    # receipt at the bridge is after the recorder's last publish; status is event driven
    assert ttl - 0.05 <= r.get("drive_expired_after_last_cmd") <= ttl + 0.3
    assert ttl - 0.05 <= r.get("front_expired_after_last_cmd") <= ttl + 0.3
    assert r.get("speed_below_0.02_after_last_cmd") < 2.5
    assert r.get(f"joint_motion_after_expiry/{joint}") < 0.03  # holds where it is
    assert r.get("joint_target_gap_at_end") > 0.1  # it did not keep going to the target


@pytest.mark.skipif(not _backhoe_available(), reason="assets/models (cad_backhoe) not mounted")
def test_excavator_bridge_with_samples():
    sessions = (e2e.Session(e2e.POSITION, ("path", "expiry")),
                e2e.Session(e2e.VELOCITY, ("front_velocity",)),
                e2e.Session(e2e.POSITION, ("dig_and_drive",)))
    res = _by_scenario(e2e.run_machine("excavator", sessions, timeout=150.0))
    for name in ("path", "front_velocity", "dig_and_drive"):
        assert res[name].outcome == "done", (name, res[name].metrics)
        _check_common(res[name])
    p = res["path"]
    assert p.get("cross_track_max") < 1.0 and p.get("goal_error") < 0.6
    assert p.get("odom_drift_end") < 0.1  # kinematic crawler: odometry from achieved motion
    assert res["front_velocity"].get("joint_err_max/boom_joint") < 0.1
    d = res["dig_and_drive"]
    assert d.get("cross_track_max") < 1.0 and d.get("goal_error") < 0.5
    for j in ("swing_joint", "boom_joint", "arm_joint", "bucket_joint"):
        assert d.get(f"joint_err_max/{j}") < 0.4  # position mode: P-control lag at kp 2
    _check_expiry(res["expiry"], "boom_joint")


@pytest.mark.skipif(importlib.util.find_spec("genesis") is None, reason="Genesis not installed")
def test_wheel_loader_bridge_with_samples():
    # the same sessions as the CLI default, without front_position (a fresh bridge per session)
    sessions = (e2e.Session(e2e.POSITION, ("dig_and_drive", "expiry")),
                e2e.Session(e2e.VELOCITY, ("path", "front_velocity")))
    res = _by_scenario(e2e.run_machine("wheel_loader", sessions, timeout=150.0))
    for name in ("path", "dig_and_drive", "front_velocity"):
        # path: cad_wl passes about 1 m beside the goal, as far as the yaml tolerance (1.0)
        ends = ("done", "done_outside_tolerance") if name == "path" else ("done",)
        assert res[name].outcome in ends, (name, res[name].metrics)
        _check_common(res[name])
    # right turn: the articulated odometry must account for the articulation rate. 16 runs, some
    # on a busy computer: 0.04-0.12 rad and 0.35-0.75 m; 3 runs without that term: 0.24-0.28 rad
    # and 2.7-3.0 m. The limits lie between the two.
    p = res["path"]
    assert p.get("cross_track_max") < 1.5
    assert p.get("goal_error") < 1.2
    assert p.get("odom_yaw_drift_end") < 0.18 and p.get("odom_drift_end") < 1.5
    d = res["dig_and_drive"]
    assert d.get("goal_error") < 0.6 and d.get("cross_track_max") < 0.5
    assert d.get("odom_drift_end") < 0.2
    for j in ("lift_joint", "tilt_joint"):
        assert d.get(f"joint_err_max/{j}") < 0.4
        assert res["front_velocity"].get(f"joint_err_max/{j}") < 0.15
    _check_expiry(res["expiry"], "lift_joint")
