"""Pure pursuit path following (coaria.control.path_following) on kinematic test models."""
import math

import pytest

from coaria.control.path_following import (
    ArticulatedModel,
    Path,
    PathFollowerParams,
    Pose2D,
    PurePursuit,
    UnicycleModel,
    articulated_curvature,
    articulated_min_turn_radius,
    articulation_for_curvature,
    parse_waypoints,
    path_cross_track_max,
    waypoints_from_start,
    wrap_angle,
    yaw_from_quaternion,
)

DT = 0.1  # 10 Hz, as the ext_topics samples


def run(pp: PurePursuit, model, t_max: float, dt: float = DT, sub: int = 5):
    """Controller at 1/dt, model at sub-steps. Returns (poses, commands, time)."""
    poses, cmds, t = [], [], 0.0
    while t < t_max:
        c = pp.update(model.pose, dt)
        cmds.append(c)
        if c.done:
            break
        for _ in range(sub):
            model.step(c.linear, c.angular, dt / sub)
        poses.append(model.pose)
        t += dt
    return poses, cmds, t


# ------------------------------------------------------------------ helpers
def test_wrap_and_quaternion():
    assert wrap_angle(math.pi) == pytest.approx(math.pi)
    assert wrap_angle(-math.pi) == pytest.approx(math.pi)
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    yaw = 0.7
    assert yaw_from_quaternion(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(yaw)


def test_parse_waypoints_forms():
    assert parse_waypoints("0,0; 5,0;5,5") == [(0, 0), (5, 0), (5, 5)]
    assert parse_waypoints([[0, 0], {"x": 1, "y": 2}]) == [(0, 0), (1, 2)]
    assert parse_waypoints({"waypoints": [[0, 0], [0, 0], [1, 0]]}) == [(0, 0), (1, 0)]
    for bad in ("0,0", [[0, 0]], [[0, "nan"], [1, 1]], 5, [[1]]):
        with pytest.raises((ValueError, TypeError)):
            parse_waypoints(bad)


def test_waypoints_from_start_frame():
    start = Pose2D(10.0, 5.0, math.pi / 2)
    out = waypoints_from_start([(0, 0), (2, 0), (2, 1)], start)
    assert out == [pytest.approx(p) for p in [(10, 5), (10, 7), (9, 7)]]


def test_path_projection_is_monotonic():
    path = Path([(0, 0), (10, 0), (10, 10)])
    assert path.length == pytest.approx(20)
    s, lat = path.project(4, 1)
    assert s == pytest.approx(4) and lat == pytest.approx(1)  # left of the path: +
    s, lat = path.project(11, 5)
    assert s == pytest.approx(15) and lat == pytest.approx(-1)
    s, _ = path.project(1, 0, s_from=6)  # never goes back
    assert s == pytest.approx(6)
    assert path.point_at(12) == pytest.approx((10, 2))


def test_params_validation():
    with pytest.raises(ValueError):
        PathFollowerParams(cruise_speed=0)
    with pytest.raises(ValueError):
        PathFollowerParams(min_speed=2.0, cruise_speed=1.0)
    with pytest.raises(ValueError):
        PathFollowerParams(lookahead_min=3, lookahead_max=2)
    assert PathFollowerParams.articulated_loader().articulated
    assert not PathFollowerParams.crawler().articulated


# ------------------------------------------------------------------ articulated kinematics
def test_articulation_inverse_and_min_radius():
    lr, lf, gmax = 1.65, 1.65, math.radians(40)
    for g in (-0.6, -0.2, 0.0, 0.1, 0.5):
        k = articulated_curvature(g, lr, lf)
        assert articulation_for_curvature(k, lr, lf, gmax) == pytest.approx(g, abs=1e-9)
    assert articulation_for_curvature(10.0, lr, lf, gmax) == pytest.approx(gmax)
    r = articulated_min_turn_radius(lr, lf, gmax)
    assert 4.0 < r < 5.0  # cad_wl: about 4.53 m at the rear axle


# ------------------------------------------------------------------ crawler
def test_crawler_follows_l_path_and_stops():
    wps = [(0, 0), (12, 0), (12, 10)]
    p = PathFollowerParams.crawler()
    pp = PurePursuit(wps, p)
    m = UnicycleModel(Pose2D(0, 0, 0), max_speed=1.0, max_yaw_rate=0.4)
    poses, cmds, _t = run(pp, m, 120)
    assert cmds[-1].done
    assert math.dist((m.x, m.y), wps[-1]) <= p.goal_tolerance + 0.1
    assert path_cross_track_max(pp.path, poses) < 1.5  # corner cut bounded by the lookahead
    assert all(abs(c.angular) <= p.max_yaw_rate + 1e-9 for c in cmds)
    assert all(0 <= c.linear <= p.cruise_speed + 1e-9 for c in cmds)
    # speed command ramps (no jump from 0 to cruise)
    assert cmds[0].linear <= p.max_accel * DT + 1e-9
    # done keeps returning zero
    assert pp.update(m.pose, DT).linear == 0.0 and pp.update(m.pose, DT).done


def test_crawler_turns_in_place_when_path_is_behind():
    pp = PurePursuit([(0, 0), (-10, 0)], PathFollowerParams.crawler())
    m = UnicycleModel(Pose2D(0, 0, 0))
    c = pp.update(m.pose, DT)
    assert c.mode == "rotate" and c.linear == 0.0 and c.angular != 0.0
    _poses, cmds, _ = run(pp, m, 80)
    assert cmds[-1].done
    assert "rotate" in {c.mode for c in cmds} and "track" in {c.mode for c in cmds}
    assert m.x == pytest.approx(-10, abs=0.6)


def test_speed_profile_slows_down_before_goal():
    p = PathFollowerParams.crawler(cruise_speed=1.0, max_decel=0.3, min_speed=0.1)
    pp = PurePursuit([(0, 0), (20, 0)], p)
    m = UnicycleModel(Pose2D(0, 0, 0), max_speed=2.0)
    _, cmds, _ = run(pp, m, 100)
    track = [c for c in cmds if c.mode == "track"]
    assert max(c.linear for c in track) == pytest.approx(1.0)
    near = [c.linear for c in track if c.remaining < 1.0]
    assert near and max(near) < 0.7 and track[-1].linear < 0.45
    for c in track:  # never faster than the stopping profile allows (plus the creep speed)
        assert c.linear <= max(p.min_speed, math.sqrt(2 * p.max_decel * c.remaining)) + 1e-6


# ------------------------------------------------------------------ articulated loader
def test_articulated_respects_min_turn_radius_and_never_turns_in_place():
    p = PathFollowerParams.articulated_loader()
    pp = PurePursuit([(0, 0), (15, 0), (25, 10), (25, 25)], p)
    m = ArticulatedModel(Pose2D(0, 0, 0))
    poses, cmds, _ = run(pp, m, 150)
    assert cmds[-1].done
    assert math.dist((m.x, m.y), (25, 25)) <= p.goal_tolerance + 0.2
    for c in cmds:
        assert c.mode != "rotate"
        assert abs(c.curvature) <= 1 / p.min_turn_radius + 1e-9
        if c.linear > 1e-6:
            assert abs(c.angular / c.linear) <= 1 / p.min_turn_radius + 1e-9
        else:
            assert c.angular == 0.0
    assert path_cross_track_max(pp.path, poses) < 2.0
    assert abs(m.gamma) <= math.radians(40) + 1e-9


def test_articulated_tight_corner_is_limited_not_crashed():
    """A 90 deg corner tighter than the turning radius: the loader overshoots but still
    reaches the goal (pure pursuit with the clamped curvature)."""
    p = PathFollowerParams.articulated_loader()
    pp = PurePursuit([(0, 0), (8, 0), (8, 12)], p)
    m = ArticulatedModel(Pose2D(0, 0, 0))
    _, cmds, _ = run(pp, m, 150)
    assert cmds[-1].done
    assert any(abs(abs(c.curvature) - 1 / p.min_turn_radius) < 1e-9 for c in cmds)


def test_progress_does_not_jump_on_a_loop_back_path():
    """Out and back on a parallel lane: the closest-point search is windowed, so the
    controller does not skip to the return lane."""
    wps = [(0, 0), (10, 0), (10, 3), (0, 3)]
    pp = PurePursuit(wps, PathFollowerParams.crawler(goal_tolerance=0.4))
    m = UnicycleModel(Pose2D(0, 0, 0))
    _, cmds, _ = run(pp, m, 200)
    assert cmds[-1].done and m.x < 1.0 and abs(m.y - 3) < 0.6


# ------------------------------------------------------------------ example files
EXAMPLES = __import__("pathlib").Path(__file__).resolve().parents[1] / "examples" / "ros2_ext_topics"


@pytest.mark.parametrize("name", ["excavator_path.yaml", "wheel_loader_path.yaml",
                                  "excavator_dig_and_drive.yaml",
                                  "wheel_loader_dig_and_drive.yaml"])
def test_example_paths_are_followed_on_the_test_models(name):
    yaml = pytest.importorskip("yaml")
    cfg = yaml.safe_load((EXAMPLES / name).read_text())
    articulated = cfg["vehicle"] == "articulated"
    base = PathFollowerParams.articulated_loader if articulated else PathFollowerParams.crawler
    p = base(**cfg.get("params", {}))
    start = Pose2D(0.0, 0.0, 0.0)  # the bridge demo scenarios start here
    pts = waypoints_from_start(parse_waypoints(cfg["waypoints"]), start)
    pp = PurePursuit(pts, p)
    m = ArticulatedModel(start) if articulated else UnicycleModel(start, max_speed=1.0)
    poses, cmds, _ = run(pp, m, 200)
    assert cmds[-1].done, name
    assert math.dist((m.x, m.y), pts[-1]) <= p.goal_tolerance + 0.2
    assert path_cross_track_max(pp.path, poses) < 2.5


@pytest.mark.parametrize("params,pose", [
    (PathFollowerParams.crawler(), Pose2D(10.3, 0.9, 0.0)),
    (PathFollowerParams.articulated_loader(), Pose2D(10.2, 1.9, 0.0)),
])
def test_done_past_end_outside_tolerance_is_reported(params, pose):
    pp = PurePursuit([(0, 0), (10, 0)], params)
    c = pp.update(pose, DT)
    assert c.done and not c.within_tolerance and c.remaining > params.goal_tolerance
    assert not pp.update(pose, DT).within_tolerance  # stays reported while stopped
    inside = PurePursuit([(0, 0), (10, 0)], params).update(Pose2D(10.0, 0.1, 0.0), DT)
    assert inside.done and inside.within_tolerance
