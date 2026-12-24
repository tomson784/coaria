"""External topic bridge, ROS-free parts (coaria.adapters.ros2.ext_topics.mapping / machines): conversions,
command expiry, odometry, and the simulator adapters without ROS.

The excavator adapter needs assets/models (cad_backhoe) and trimesh; the wheel-loader adapter
runs on the mock backend here (Genesis is covered by tests/test_ros2_ext_topics_bridge.py in the
coaria:ros2-ext-topics image)."""
import importlib.util
import math
import subprocess
import sys

import pytest

from coaria.adapters.ros2.ext_topics.machines import (
    EXCAVATOR_PILE,
    ExcavatorAdapter,
    ExtTopicsMachineConfig,
    make_adapter,
)
from coaria.adapters.ros2.ext_topics.mapping import (
    EXCAVATOR_FRONT,
    EXCAVATOR_JOINTS,
    WHEEL_LOADER_FRONT,
    CommandBook,
    ControlTypeMismatch,
    DeadReckoning,
    FrontMode,
    ParsedJointCmd,
    articulated_curvature,
    articulated_yaw_rate,
    articulation_for_curvature,
    joint_table,
    matrix_quat,
    parse_joint_cmd,
    position_rate,
    quat_yaw,
    tracks_to_twist,
    twist_to_articulation,
    twist_to_tracks,
    wrap_angle,
    yaw_quat,
)

TTL = 300_000_000
P = FrontMode.POSITION
V = FrontMode.VELOCITY


# ---------------------------------------------------------------------------- tables
def test_excavator_table_signs_and_round_trip():
    t = joint_table(EXCAVATOR_JOINTS)
    assert tuple(t) == EXCAVATOR_FRONT
    # external boom + = down, cad_backhoe boom + = up; arm likewise reversed; swing, bucket same
    assert [t[n].sign for n in EXCAVATOR_FRONT] == [1.0, -1.0, -1.0, 1.0]
    for m in EXCAVATOR_JOINTS:
        for x in (-1.3, 0.0, 0.7):
            assert m.to_ext(m.to_native(x)) == pytest.approx(x)
            assert m.rate_to_ext(m.rate_to_native(x)) == pytest.approx(x)
    arm = t["arm_joint"]
    assert arm.to_native(1.6) == pytest.approx(-0.6)
    assert arm.ext_limits(-1.309, 0.436) == pytest.approx((0.564, 2.309))


def test_wrap_angle():
    assert wrap_angle(math.pi) == pytest.approx(math.pi)
    assert wrap_angle(-math.pi) == pytest.approx(math.pi)
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap_angle(0.1 - 4 * math.pi) == pytest.approx(0.1)


# ---------------------------------------------------------------------------- JointCmd
def test_parse_by_name_not_index():
    c = parse_joint_cmd(["bucket_joint", "swing_joint"], 0, [0.5, -0.2], [], EXCAVATOR_FRONT, P)
    assert c.mode is P and c.values == {"bucket_joint": 0.5, "swing_joint": -0.2}


def test_parse_ignores_unknown_names_and_unset_control_type():
    c = parse_joint_cmd(["boom_joint", "blade_joint"], 0, [0.1, 9.0], [], EXCAVATOR_FRONT, P)
    assert c.values == {"boom_joint": 0.1} and c.ignored == ("blade_joint",)
    assert not c.control_type_mismatch
    # 0 = unset (the reference controller / teleop never set it): the bridge mode applies, flagged
    c = parse_joint_cmd(["boom_joint"], 0, [], [0.3], EXCAVATOR_FRONT, V)
    assert c.mode is V and c.values == {"boom_joint": 0.3} and c.control_type_mismatch


def test_parse_refuses_nonzero_control_type_mismatch():
    # a velocity sample on a position bridge: never apply its position zeros
    with pytest.raises(ControlTypeMismatch, match="control_type 1"):
        parse_joint_cmd(["swing_joint", "boom_joint"], 1, [0.0, 0.0], [0.1, 0.0],
                        EXCAVATOR_FRONT, P)
    with pytest.raises(ControlTypeMismatch, match="control_type 2"):
        parse_joint_cmd(["boom_joint"], 2, [0.1], [], EXCAVATOR_FRONT, P)
    # external-simulator behaviour on request
    c = parse_joint_cmd(["boom_joint"], 1, [0.1], [], EXCAVATOR_FRONT, P,
                        ignore_control_type=True)
    assert c.mode is P and c.values == {"boom_joint": 0.1} and not c.control_type_mismatch


def test_book_counts_control_type_mismatch():
    book = CommandBook(300_000_000, V)
    book.put_front(parse_joint_cmd(["boom_joint"], 0, [], [0.3], EXCAVATOR_FRONT, V), 0)
    book.reject("front_cmd: x", control_type_mismatch=True)
    s = book.summary()
    assert s["control_type_mismatch"] == 2 and s["rejected"] == 1


def test_parse_control_type_when_enabled():
    c = parse_joint_cmd(["arm_joint"], 1, [], [0.2], EXCAVATOR_FRONT, P, use_control_type=True)
    assert c.mode is V
    with pytest.raises(ValueError, match="control_type 2"):
        parse_joint_cmd(["arm_joint"], 2, [], [], EXCAVATOR_FRONT, P, use_control_type=True)


@pytest.mark.parametrize("names,pos", [
    (["boom_joint", "arm_joint"], [0.1]),  # array too short
    (["boom_joint", "boom_joint"], [0.1, 0.2]),  # duplicate
    (["boom_joint"], [math.nan]),
    (["lift_joint"], [0.1]),  # no known joint (wheel loader name on the excavator)
])
def test_parse_refuses(names, pos):
    with pytest.raises(ValueError):
        parse_joint_cmd(names, 0, pos, [], EXCAVATOR_FRONT, P)


def test_position_rate_limited():
    assert position_rate(1.0, 0.0, 2.0, 0.4) == pytest.approx(0.4)
    assert position_rate(-1.0, 0.0, 2.0, 0.4, 0.3) == pytest.approx(-0.3)
    assert position_rate(0.05, 0.0, 2.0, 0.4) == pytest.approx(0.1)


# ---------------------------------------------------------------------------- drive
def test_tracks_twist_inverse():
    v, w = tracks_to_twist(0.4, 0.8, 1.2)
    assert v == pytest.approx(0.6) and w == pytest.approx(0.4 / 1.2)
    assert twist_to_tracks(v, w, 1.2) == pytest.approx((0.4, 0.8))


def test_articulation_kinematics():
    lf, lr, lim = 1.55, 1.70, math.radians(40)
    for g in (-0.5, -0.1, 0.0, 0.2, 0.6):
        k = articulated_curvature(g, lf, lr)
        assert articulation_for_curvature(k, lf, lr, lim) == pytest.approx(g, abs=1e-9)
    # small angles: kappa ~ gamma / (lf + lr); left articulation turns left (kappa > 0)
    assert articulated_curvature(0.01, lf, lr) == pytest.approx(0.01 / (lf + lr), rel=1e-3)
    assert articulation_for_curvature(10.0, lf, lr, lim) == pytest.approx(lim)
    assert articulation_for_curvature(-10.0, lf, lr, lim) == pytest.approx(-lim)
    # cmd_vel: w / v; reversing with the same w turns the articulation the other way
    g = twist_to_articulation(1.0, 0.1, lf, lr, lim, hold=0.0)
    assert g > 0 and twist_to_articulation(-1.0, 0.1, lf, lr, lim, hold=0.0) == pytest.approx(-g)
    assert twist_to_articulation(0.0, 0.3, lf, lr, lim, hold=0.123) == 0.123  # standstill: hold


def test_articulation_min_turn_radius_at_40_deg():
    # cad_wl (Lr 1.65 m, Lf 1.65 m): R = (Lf + Lr cos g) / sin g at the rear axle centre
    lf, lr, lim = 1.65, 1.65, math.radians(40)
    assert 1.0 / articulated_curvature(lim, lf, lr) == pytest.approx(4.533, abs=1e-3)
    # an unequal pair (Lr 1.70 m, Lf 1.55 m): the formula is not symmetric in Lf / Lr
    assert 1.0 / articulated_curvature(lim, 1.55, 1.70) == pytest.approx(4.437, abs=1e-3)


@pytest.mark.parametrize("native, expected", [
    (math.radians(40), math.radians(40)),  # public cad_wl URDF: exactly 40 deg, no margin
    (0.9, math.radians(40)),  # wider native range: the bridge still clamps to 40 deg
    (math.radians(37), math.radians(37)),  # narrower native stop wins
])
def test_wheel_loader_bridge_articulation_limit_is_40_deg(monkeypatch, native, expected):
    pytest.importorskip("numpy")
    from coaria.adapters.ros2.ext_topics.machines import WL_ARTICULATION_LIMIT
    from coaria.backends import mock_machine
    assert WL_ARTICULATION_LIMIT == pytest.approx(math.radians(40.0))
    monkeypatch.setitem(mock_machine.JOINT_LIMITS, "articulation", (-native, native))
    a = make_adapter(ExtTopicsMachineConfig("wheel_loader", backend="mock"))
    a.connect()
    try:
        assert a.art_limit == pytest.approx(expected, abs=1e-12)
        # a curvature beyond the reach of the limit commands exactly +-art_limit
        assert twist_to_articulation(1.0, 5.0, a.l_front, a.l_rear, a.art_limit, 0.0) == \
            pytest.approx(expected)
        assert twist_to_articulation(1.0, -5.0, a.l_front, a.l_rear, a.art_limit, 0.0) == \
            pytest.approx(-expected)
    finally:
        a.disconnect()


def test_articulated_yaw_rate_keeps_both_axles_without_side_slip():
    lf, lr = 1.55, 1.70
    # steady state: v * curvature
    assert articulated_yaw_rate(1.2, 0.3, 0.0, lf, lr) == pytest.approx(
        1.2 * articulated_curvature(0.3, lf, lr))
    # standstill, articulating right (g_dot < 0): the rear body turns left
    assert articulated_yaw_rate(0.0, 0.0, -0.4, lf, lr) > 0
    # no lateral velocity at the front axle for any (v, g, g_dot)
    for v, g, gd in ((1.0, 0.2, -0.3), (-0.7, -0.5, 0.4), (0.0, 0.3, 0.2)):
        th = 0.4
        w = articulated_yaw_rate(v, g, gd, lf, lr)
        # rear axle at the origin, hitch lr ahead, front axle lf ahead of the hitch along th + g
        vx = v * math.cos(th) - (lr * math.sin(th) * w + lf * math.sin(th + g) * (w + gd))
        vy = v * math.sin(th) + (lr * math.cos(th) * w + lf * math.cos(th + g) * (w + gd))
        lateral = -math.sin(th + g) * vx + math.cos(th + g) * vy
        assert lateral == pytest.approx(0.0, abs=1e-12)


# ---------------------------------------------------------------------------- CommandBook
def _front(**v):
    return ParsedJointCmd(P, dict(v))


def test_book_ttl_per_joint_and_drive():
    b = CommandBook(TTL, P)
    assert b.put_front(_front(boom_joint=0.1), 0) == 0
    assert b.put_drive(0.5, 0.1, 100_000_000, "cmd_vel") == 1
    assert b.put_front(_front(arm_joint=1.2), 200_000_000) == 2
    r = b.resolve(250_000_000)
    assert r.front == {"boom_joint": 0.1, "arm_joint": 1.2} and r.drive == (0.5, 0.1)
    r = b.resolve(300_000_000)  # boom expires (received at 0)
    assert r.front == {"arm_joint": 1.2} and b.stats.expired["front"] == 1
    r = b.resolve(400_000_000)  # drive expires
    assert r.drive is None and b.state["drive"] == "expired"
    r = b.resolve(500_000_000)
    assert r.front == {} and b.state["front"] == "expired"
    s = b.summary()
    assert s["expired_front"] == 2 and s["expired_drive"] == 1 and s["last_sequence"] == 2


def test_book_emg_holds_and_discards():
    b = CommandBook(TTL, P)
    b.put_front(_front(boom_joint=0.1), 0)
    b.put_drive(0.5, 0.0, 0, "cmd_vel")
    b.set_emg(True)
    r = b.resolve(10)
    assert r.emg and r.front == {} and r.drive is None
    assert b.put_front(_front(boom_joint=0.2), 20) is None
    assert b.put_drive(1.0, 0.0, 20, "cmd_vel") is None
    assert b.stats.discarded_emg == 2
    b.set_emg(False)  # release: nothing in force until fresh commands arrive
    r = b.resolve(30)
    assert not r.emg and r.front == {} and r.drive is None
    b.put_drive(0.3, 0.0, 40, "cmd_vel")
    assert b.resolve(50).drive == (0.3, 0.0)


def test_book_mode_change_replaces_front_and_rejects_nonfinite():
    b = CommandBook(TTL, P)
    b.put_front(_front(boom_joint=0.1, arm_joint=1.0), 0)
    b.put_front(ParsedJointCmd(V, {"boom_joint": 0.2}), 10)
    r = b.resolve(20)
    assert r.mode is V and r.front == {"boom_joint": 0.2}
    assert b.put_drive(math.inf, 0.0, 30, "cmd_vel") is None and b.stats.rejected == 1
    with pytest.raises(ValueError):
        CommandBook(0, P)


# ---------------------------------------------------------------------------- odometry
def test_dead_reckoning_line_and_circle():
    o = DeadReckoning()
    for _ in range(100):
        o.update(1.0, 0.0, 0.01)
    assert (o.x, o.y, o.yaw) == pytest.approx((1.0, 0.0, 0.0))
    o.reset()
    n = 1000
    w = 2 * math.pi / (n * 0.01)
    for _ in range(n):
        o.update(1.0, w, 0.01)
    assert math.hypot(o.x, o.y) < 1e-3  # full circle closes
    o = DeadReckoning(scale=1.1)
    o.update(1.0, 0.0, 1.0)
    assert o.x == pytest.approx(1.1)


def test_quaternions():
    for yaw in (-2.5, 0.0, 0.7, 3.0):
        q = yaw_quat(yaw)
        assert quat_yaw(q) == pytest.approx(yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        assert matrix_quat([[c, -s, 0], [s, c, 0], [0, 0, 1]]) == pytest.approx(q, abs=1e-12) \
            or matrix_quat([[c, -s, 0], [s, c, 0], [0, 0, 1]]) == pytest.approx(
                tuple(-x for x in q), abs=1e-12)


# ---------------------------------------------------------------------------- core safety
def test_ros_free_modules_do_not_import_ros_or_genesis():
    code = ("import sys; import coaria.adapters.ros2.ext_topics.mapping, "
            "coaria.adapters.ros2.ext_topics.machines, coaria.adapters.ros2.ext_topics; "
            "bad = [m for m in ('rclpy', 'genesis', 'torch', 'com3_msgs') if m in sys.modules]; "
            "print(bad); sys.exit(1 if bad else 0)")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                       check=False)
    assert r.returncode == 0, r.stdout + r.stderr


# ---------------------------------------------------------------------------- config guards
@pytest.mark.parametrize("kw,match", [
    ({"kind": "wheel_loader", "model": "local_test_a"}, "non-public"),
    ({"kind": "wheel_loader", "model": "local_test_b"}, "non-public"),
    ({"kind": "wheel_loader", "model": "wl30"}, "not allowed"),
    ({"kind": "wheel_loader", "model": "cad_dozer"}, "not allowed"),
    ({"kind": "excavator", "model": "old_site_machine"}, "not allowed"),
    ({"kind": "dozer"}, "unknown machine kind"),
    pytest.param({"kind": "wheel_loader", "backend": "isaac"}, "unknown backend",
                 marks=pytest.mark.skipif(importlib.util.find_spec("numpy") is None,
                                          reason="cad_wl asset check needs numpy")),
])
def test_config_refuses_models(kw, match):
    with pytest.raises(ValueError, match=match):
        ExtTopicsMachineConfig(**kw)


def test_config_accepts_cad_wl_when_present():
    pytest.importorskip("numpy")
    from coaria.robots.cad_models import CAD_MODELS
    if CAD_MODELS["cad_wl"].available():
        assert ExtTopicsMachineConfig("wheel_loader", model="cad_wl").resolved_model == "cad_wl"
    else:
        with pytest.raises(ValueError, match="needs assets/models"):
            ExtTopicsMachineConfig("wheel_loader", model="cad_wl")


def test_cad_wl_wheel_joints_published_with_the_ext_topics_names():
    pytest.importorskip("numpy")
    from coaria.adapters.ros2.ext_topics.mapping import WHEEL_JOINTS
    from coaria.robots.cad_models import CAD_WL_JOINTS
    assert [WHEEL_JOINTS[n] for n in CAD_WL_JOINTS["wheels"]] == [
        "rear_left_wheel_joint", "rear_right_wheel_joint", "front_left_wheel_joint",
        "front_right_wheel_joint"]


# ---------------------------------------------------------------------------- adapters
def _cad_backhoe_available() -> bool:
    if importlib.util.find_spec("trimesh") is None:
        return False
    from coaria.robots.cad_models import CAD_MODELS
    return CAD_MODELS["cad_backhoe"].available()


needs_backhoe = pytest.mark.skipif(not _cad_backhoe_available(),
                                   reason="assets/models (cad_backhoe) or trimesh missing")


def _run(adapter, book, seconds, refresh=None):
    s = adapter.snapshot()
    for i in range(round(seconds * 100)):
        if refresh is not None and i % 10 == 0:
            refresh(book, s.t_ns)
        s = adapter.step(book.resolve(s.t_ns))
    return s


def _joint(s, name):
    return s.position[s.names.index(name)]


@pytest.fixture
def excavator():
    a = make_adapter(ExtTopicsMachineConfig("excavator", odom_scale=1.05))
    a.connect()
    yield a
    a.disconnect()


@needs_backhoe
def test_excavator_position_mode_reaches_targets(excavator):
    a = excavator
    s = a.snapshot()
    assert s.names == ("swing_joint", "boom_joint", "arm_joint", "bucket_joint", "right_track",
                       "left_track")
    assert _joint(s, "boom_joint") == pytest.approx(-0.4)
    assert _joint(s, "arm_joint") == pytest.approx(1.6)
    goal = {"swing_joint": 0.8, "boom_joint": 0.2, "arm_joint": 1.0, "bucket_joint": 0.3}
    book = CommandBook(TTL, P)
    s = _run(a, book, 6.0, lambda b, t: b.put_front(ParsedJointCmd(P, goal), t))
    for n, x in goal.items():
        assert _joint(s, n) == pytest.approx(x, abs=0.02), n


@needs_backhoe
def test_excavator_velocity_mode_sign_and_expiry(excavator):
    a = excavator
    book = CommandBook(TTL, V)
    b0 = _joint(a.snapshot(), "boom_joint")
    s = _run(a, book, 1.0, lambda b, t: b.put_front(ParsedJointCmd(V, {"boom_joint": 0.2}), t))
    assert _joint(s, "boom_joint") - b0 == pytest.approx(0.2, abs=0.03)  # external + = down
    assert s.velocity[s.names.index("boom_joint")] == pytest.approx(0.2, abs=1e-6)
    b1 = _joint(s, "boom_joint")
    s = _run(a, book, 1.0)  # no new command: expires after the TTL, the boom holds
    assert book.state["front"] == "expired"
    assert _joint(s, "boom_joint") - b1 < 0.2 * 0.3 + 0.03
    b2 = _joint(s, "boom_joint")
    s = _run(a, book, 0.5)
    assert _joint(s, "boom_joint") == pytest.approx(b2, abs=1e-9)


@needs_backhoe
def test_excavator_drive_odom_vs_gnss_and_emg(excavator):
    a = excavator
    book = CommandBook(TTL, P)
    s = _run(a, book, 4.0, lambda b, t: b.put_drive(0.5, 0.0, t, "cmd_vel"))
    assert s.gnss.x > 1.0 and abs(s.gnss.y) < 0.05
    assert s.odom.x == pytest.approx(1.05 * s.gnss.x, rel=0.02)  # odom_scale 1.05: drifts
    assert s.odom.z == 0.0  # odometry is planar
    book.set_emg(True)
    s = _run(a, book, 1.5, lambda b, t: b.put_drive(0.5, 0.0, t, "cmd_vel"))
    assert book.stats.discarded_emg > 0
    x = s.gnss.x
    s = _run(a, book, 0.5)
    assert s.gnss.x == pytest.approx(x, abs=1e-9)  # stopped (ramped down) and held
    assert s.gnss.v == 0.0


@needs_backhoe
def test_excavator_tracks_turn_left(excavator):
    a = excavator
    book = CommandBook(TTL, P)
    v, w = tracks_to_twist(0.2, 0.5, a.spec.track_gauge)
    s = _run(a, book, 3.0, lambda b, t: b.put_drive(v, w, t, "track_cmd"))
    assert quat_yaw(s.gnss.quat) > 0.2 and quat_yaw(s.odom.quat) > 0.2
    assert s.velocity[s.names.index("right_track")] > s.velocity[s.names.index("left_track")]


@needs_backhoe
def test_excavator_scenario_pile_is_reachable(excavator):
    # the documented dig pose (5.4, 4.0) puts the pile centre 3.6 m ahead
    cx, cy = EXCAVATOR_PILE["center"]
    assert math.hypot(cx - 5.4, cy - 4.0) == pytest.approx(3.6)
    assert excavator.sim.terrain.height_at(cx, cy) > 0.8


def test_wheel_loader_mock_lift_and_turn():
    pytest.importorskip("numpy")
    a = make_adapter(ExtTopicsMachineConfig("wheel_loader", backend="mock"))
    a.connect()
    try:
        s = a.snapshot()
        assert s.names == ("lift_joint", "tilt_joint", "articulation_joint")
        assert s.gnss is None  # the mock has no pose
        book = CommandBook(TTL, P)

        def cmd(b, t):
            b.put_front(ParsedJointCmd(P, {"lift_joint": 0.4}), t)
            b.put_drive(1.0, 0.15, t, "cmd_vel")
        s = _run(a, book, 4.0, cmd)
        assert _joint(s, "lift_joint") == pytest.approx(0.4, abs=0.05)
        assert _joint(s, "articulation_joint") > 0.2  # left turn -> left articulation
        assert s.odom.x > 1.5 and quat_yaw(s.odom.quat) > 0.1
        s = _run(a, book, 1.0)  # expired: brake, articulation held
        assert book.state["drive"] == "expired" and abs(s.odom.v) < 0.3
        assert WHEEL_LOADER_FRONT == ("lift_joint", "tilt_joint")
    finally:
        a.disconnect()


def _swing_rates(q_swing: float, target: float) -> float:
    """Swing rate of the excavator adapter's position control (no simulator needed)."""
    from types import SimpleNamespace

    from coaria.adapters.ros2.ext_topics.mapping import Resolved
    ad = ExcavatorAdapter(ExtTopicsMachineConfig("excavator"))
    ad.spec = SimpleNamespace(joint_speed={m.native: 0.7 for m in EXCAVATOR_JOINTS})
    ad.limits = {m.ext_name: (-math.pi, math.pi) for m in EXCAVATOR_JOINTS}
    q = {m.native: 0.0 for m in EXCAVATOR_JOINTS}
    q[ad.maps["swing_joint"].native] = q_swing
    rates = ad._rates(Resolved(P, {"swing_joint": target}), q)
    return rates[ad.maps["swing_joint"].native]


def test_swing_target_unwrapped_to_nearest_no_long_way():
    # 3.0 -> 3.2 (= -3.083 wrapped): short way is +0.2, past the +pi limit -> stop at pi
    r = _swing_rates(3.0, 3.2)
    assert r > 0 and r == pytest.approx(2.0 * (math.pi - 3.0), rel=1e-6)
    assert _swing_rates(3.0, -3.083) > 0  # the same target given wrapped
    assert _swing_rates(math.pi, -3.083) == pytest.approx(0.0, abs=1e-9)  # at the limit: hold
    # inside the range nothing changes
    assert _swing_rates(0.0, 0.2) == pytest.approx(0.4)
    assert _swing_rates(0.5, -0.5) == pytest.approx(-0.7)  # limited by the joint speed
