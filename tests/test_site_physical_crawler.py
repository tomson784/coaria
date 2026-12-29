"""Dynamic crawlers of the site scene: `--motion dynamic` for cad_backhoe,
cad_backhoe20 and cad_dozer.

No Genesis: the lumped physical URDF (same masses, same driven-link kinematics as the CAD URDF),
the holding torques (against finite differences of the potential energy / point work), the track
support plates, the yaw-rate feedback, the tool reaction (resisting only), the dozer stall rule.
The last tests run each machine's episode in Genesis (host CPU backend; skipped without
Genesis): finite state, all phases done, no timeouts, ledger without errors, torques within
the limits.
"""

import re
from dataclasses import replace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_site import Pile, SiteSimulator
from coaria.backends.parts.util import _np
from coaria.backends.site_physical import (
    PHYSICAL_CRAWLERS,
    YawRateFeedback,
    crawler_params,
    crawler_urdf,
    dissipative_reaction,
    holding_torques,
    joint_mass_matrix,
    lump_groups,
    parse_inertials,
    roller_positions,
    tool_reaction,
    track_plate_poses,
)
from coaria.backends.site_scenarios import build_scenario
from coaria.policies.site_scripts import DozerPushPolicy, DozerScenario
from coaria.robots.kinematics import URDFKinematics
from coaria.robots.site_commands import SiteDriveCommand, SiteState
from coaria.robots.site_machines import site_machine
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain, StepReport

CAD_MASS = {"cad_backhoe": 3886.0, "cad_dozer": 11789.0,  # CAD URDF
            "cad_backhoe20": 19500.0}  # MJCF


def _model(machine):
    spec = site_machine(machine)
    kin = spec.kinematics()
    driven = [spec.joints[r] for r in spec.joints]
    group_of, props = lump_groups(kin, parse_inertials(spec.urdf_text()), driven)
    return spec, kin, driven, group_of, props


# ---------------------------------------------------------------- lumped model / URDF
@pytest.mark.parametrize("machine", PHYSICAL_CRAWLERS)
def test_lumped_groups_keep_the_cad_mass_and_centre_of_mass(machine):
    spec, kin, driven, group_of, props = _model(machine)
    inert = parse_inertials(spec.urdf_text())
    m_cad = sum(m for m, _, _ in inert.values())
    assert m_cad == pytest.approx(CAD_MASS[machine], abs=1.0)
    assert sum(m for m, _, _ in props.values()) == pytest.approx(m_cad)
    # one group per driven joint plus the root; display links belong to their carrier
    assert set(props) == {"base_link"} | {kin.joints[j].child for j in driven}
    c_cad = sum(m * (kin.link_transform(n, {}) @ np.append(c, 1.0))[:3]
                for n, (m, c, _) in inert.items()) / m_cad
    c_grp = sum(m * (kin.link_transform(g, {}) @ np.append(c, 1.0))[:3]
                for g, (m, c, _) in props.items()) / m_cad
    assert np.allclose(c_cad, c_grp, atol=1e-9)
    for (m, _, I) in props.values():
        ev = np.linalg.eigvalsh(I)
        assert m > 0 and ev.min() > 0 and ev.max() <= ev.sum() - ev.max() + 1e-6  # physical
    if machine == "cad_backhoe":  # cylinders / rods frozen into the driven links
        assert group_of["arm_cyl_rod_link"] == "arm_link"
        assert group_of["boom_cyl_barrel_link"] == "swing_link"
    elif machine == "cad_backhoe20":  # the same, and the four-bar on the arm / bucket
        assert group_of["boom_cyl_l_rod_link"] == group_of["boom_cyl_r_barrel_link"] == "swing_link"
        assert group_of["side_link"] == "arm_link" and group_of["h_link"] == "bucket_link"
    else:
        assert group_of["ripper"] == group_of["sprocket_left"] == "base_link"
        assert group_of["lift_rod_left"] == "base_link"


@pytest.mark.parametrize("machine", PHYSICAL_CRAWLERS)
def test_physical_urdf_has_the_cad_mass_and_the_same_driven_kinematics(machine):
    spec, kin, driven, group_of, props = _model(machine)
    p = crawler_params(machine)
    text = crawler_urdf(machine, kin, driven, group_of, props, p, spec.track_length,
                        spec.track_gauge, {j: 123.0 for j in driven})
    mass = sum(float(v) for v in re.findall(r'<mass value="([^"]+)"', text))
    assert mass == pytest.approx(CAD_MASS[machine], abs=1.0)
    pk = URDFKinematics(text)
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = {}
        for j in driven:
            lo, hi = kin.limits(j)
            q[j] = float(rng.uniform(max(lo, -3.0), min(hi, 3.0)))
        for j in driven:
            link = kin.joints[j].child
            assert np.allclose(pk.link_transform(link, q), kin.link_transform(link, q),
                               atol=1e-7), (j, q)
    # only the chassis box and the rollers collide (display links are not dynamic)
    n_rollers = len(roller_positions(spec.track_length, spec.track_gauge, p.roller_radius,
                                     p.n_rollers))
    assert text.count("<collision>") == 1 + n_rollers == (15 if machine == "cad_backhoe20" else 11)
    for j in driven:
        jx = re.search(rf'<joint name="{j}" type="\w+">.*?</joint>', text).group(0)
        assert 'effort="123"' in jx  # the given limit, never the URDF effort 1000
    assert "1000" not in re.findall(r'effort="([^"]+)"', text)


@pytest.mark.parametrize("machine", PHYSICAL_CRAWLERS)
def test_sphere_pair_rollers_replace_each_cylinder_by_two_spheres(machine):
    """The fleet's heightfield ground uses two spheres per roller:
    same mass and inertia, two sphere collisions at +-width/4 along the roller axis."""
    from dataclasses import replace
    spec, kin, driven, group_of, props = _model(machine)
    p = crawler_params(machine)
    args = (kin, driven, group_of, props)
    cyl = crawler_urdf(machine, *args, p, spec.track_length, spec.track_gauge)
    pair = crawler_urdf(machine, *args, replace(p, roller_shape="sphere_pair"),
                        spec.track_length, spec.track_gauge)
    n = 2 * p.n_rollers
    assert cyl.count("<cylinder") == n and "<sphere" not in cyl
    assert pair.count("<sphere") == 2 * n and "<cylinder" not in pair
    z = sorted({float(v) for v in re.findall(
        r'<origin xyz="0 0 ([-0-9.]+)" rpy="0 0 0"/><geometry><sphere', pair)})
    assert z == pytest.approx([-p.track_width / 4, p.track_width / 4], abs=1e-4)
    strip = lambda t: re.sub(r"<collision>.*?</collision>", "", t)
    assert strip(cyl) == strip(pair)  # masses, inertias and joints unchanged
    with pytest.raises(ValueError):
        crawler_urdf(machine, *args, replace(p, roller_shape="cone"), spec.track_length,
                     spec.track_gauge)


# ---------------------------------------------------------------- holding torques
def _potential(kin, props, q, base_T, g=9.81):
    return sum(m * g * (kin.link_transform(n, q, base_T) @ np.append(c, 1.0))[2]
               for n, (m, c, _) in props.items())


@pytest.mark.parametrize("machine", PHYSICAL_CRAWLERS)
def test_holding_torques_are_the_gradient_of_the_potential_energy(machine):
    spec, kin, driven, _, props = _model(machine)
    base = np.eye(4)
    a = 0.15  # a pitched and rolled base
    base[:3, :3] = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]]) \
        @ np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    base[:3, 3] = (1.0, -2.0, 0.3)
    q = {j: 0.2 * (k + 1) * (-1) ** k for k, j in enumerate(driven)}
    tau = holding_torques(kin, driven, q, base, props)
    # an external force on the tool: holding torque = -F . dx/dq
    link = spec.tool.link
    x_loc = np.array([0.3, 0.1, -0.2])
    F = np.array([-2000.0, 500.0, -3000.0])
    tau_f = holding_torques(kin, driven, q, base, {k: (0.0, v[1], v[2]) for k, v in props.items()},
                            [(link, (kin.link_transform(link, q, base) @ np.append(x_loc, 1))[:3],
                              F)])
    h = 1e-6
    for k, j in enumerate(driven):
        qp, qm = dict(q), dict(q)
        qp[j] += h
        qm[j] -= h
        dV = (_potential(kin, props, qp, base) - _potential(kin, props, qm, base)) / (2 * h)
        assert tau[k] == pytest.approx(dV, rel=1e-5, abs=1e-3)
        xp = (kin.link_transform(link, qp, base) @ np.append(x_loc, 1))[:3]
        xm = (kin.link_transform(link, qm, base) @ np.append(x_loc, 1))[:3]
        assert tau_f[k] == pytest.approx(-F @ (xp - xm) / (2 * h), rel=1e-5, abs=1e-3)


# ---------------------------------------------------------------- support plates
def _terrain():
    return HeightfieldTerrain(20.0, 20.0, 0.1, (-10.0, -10.0), MATERIALS["crushed_stone"])


def test_track_plates_stay_parked_on_flat_ground_and_rise_at_a_limited_rate():
    t = _terrain()
    T = np.eye(4)
    kw = {"gauge": 1.9, "width": 0.56, "plate_length": 3.4, "thick": 0.5,
              "threshold": 0.03, "rise": 0.01, "park": lambda k: (-50.0 - k, 0.0, -2.0)}
    act, top, ctr, _, _ = track_plate_poses(t, T, prev_top=np.zeros(2), **kw)
    assert not act.any() and np.allclose(ctr[:, 0], [-50.0, -51.0])
    t.add_pile((0.0, 0.95), 1.0, 0.4, 0.2)  # under the left track only
    act, top, ctr, q, target = track_plate_poses(t, T, prev_top=np.zeros(2), **kw)
    assert act.tolist() == [True, False]
    assert target[0] > 0.3 and top[0] == pytest.approx(0.01)  # rate-limited rise
    # the plate top is the top face: centre half a thickness below along the plate normal
    assert ctr[0, 2] == pytest.approx(0.01 - 0.25, abs=1e-6)
    assert np.allclose(q[0], [1, 0, 0, 0], atol=1e-6)  # symmetric pile: no slope
    tops = np.zeros(2)
    for _ in range(100):
        act, tops, *_ = track_plate_poses(t, T, prev_top=tops, **kw)
    assert tops[0] == pytest.approx(target[0])
    # lower ground under it again: the plate drops at once
    t2 = _terrain()
    t2.add_pile((0.0, 0.95), 1.0, 0.1, 0.2)
    act, top2, *_ = track_plate_poses(t2, T, prev_top=tops, **kw)
    assert act[0] and top2[0] < 0.11


# ---------------------------------------------------------------- yaw feedback, reaction
def test_yaw_rate_feedback_adds_the_error_and_is_clamped():
    fb = YawRateFeedback(3.0, 6.0, 0.5, 1.6)
    assert fb(0.2, 0.2, 0.01) == pytest.approx(0.2)
    out = fb(0.3, 0.075, 0.01)  # turning at a quarter of the command (P2)
    assert out > 0.3 + 3.0 * 0.2
    for _ in range(10000):
        out = fb(0.4, 0.0, 0.01)
    assert out == pytest.approx(1.6) and fb.i == pytest.approx(0.5)
    fb.reset()
    assert fb.i == 0.0


def test_3d_reaction_only_resists_the_motion():
    m, dt = 4000.0, 0.01
    # standing tool: no force at all (not even a vertical one)
    assert np.allclose(dissipative_reaction(np.array([-1e4, 0, 5e3]), np.zeros(3), m, dt, 0.0,
                                            keep_vertical=False), 0.0)
    # moving down into the ground: the upward resistance is kept, at most m |v| / dt
    f = dissipative_reaction(np.array([0, 0, 1e6]), np.array([0, 0, -0.1]), m, dt, 0.0,
                             keep_vertical=False)
    assert np.allclose(f, [0, 0, m * 0.1 / dt])
    # a force along the motion is dropped
    assert np.allclose(dissipative_reaction(np.array([1e4, 0, 0]), np.array([0.5, 0, 0]), m, dt,
                                            0.0, keep_vertical=False), 0.0)


def test_tool_reaction_keeps_the_payload_weight_and_clamps():
    rep = StepReport()
    rep.force_weight = np.array([0.0, 0.0, -3000.0])
    rep.force = np.array([-8000.0, 0.0, -3000.0 + 1000.0])  # cut against +x motion, weight
    o, edge, cen = np.zeros(3), np.array([0.5, 0.0, -0.5]), np.array([0.2, 0.0, -0.2])
    f, tq, loads = tool_reaction(rep, edge, cen, o, np.array([0.4, 0.0, 0.0]), 4000.0, 0.01,
                                 1e9)
    assert f[0] == pytest.approx(-8000.0) and f[2] == pytest.approx(-3000.0)
    assert np.allclose(tq, np.cross(edge, [-8000.0, 0, 0]) + np.cross(cen, [0, 0, -3000.0]))
    assert [x.tolist() for x, _ in loads] == [edge.tolist(), cen.tolist()]
    # standing: the weight only
    f, _, _ = tool_reaction(rep, edge, cen, o, np.zeros(3), 4000.0, 0.01, 1e9)
    assert np.allclose(f, [0, 0, -3000.0])
    # clamp scales both parts
    f, _, (_, (_, w)) = tool_reaction(rep, edge, cen, o, np.array([0.4, 0, 0]), 4000.0, 0.01,
                                      4271.0)
    assert np.linalg.norm(f) == pytest.approx(4271.0, rel=1e-3)
    assert w[2] == pytest.approx(-3000.0 * 4271.0 / np.hypot(8000.0, 3000.0), rel=1e-3)


# ---------------------------------------------------------------- dozer stall rule
def _push(pol, v, seconds, x=3.0, t0=0.0):
    out = None
    for k in range(int(seconds * 20)):
        s = SiteState(t0 + k * 0.05, x, 0.0, 0.0, v, {"lift": 0.05, "tilt": 0.0})
        out = pol.act(s)
    return out


def test_dozer_stall_rule_raises_the_blade_only_when_enabled():
    spec = site_machine("cad_dozer")
    on = DozerPushPolicy(spec, DozerScenario(stall_retry=True))
    on.phase = "push"
    cmd = _push(on, 0.0, 6.0)
    # 2 s grace, then one raise per 1.5 s of standing still: 4.0 / 5.5 s
    assert [r for _, r in on.stall_retries] == [0.05, 0.1]
    assert cmd.joint_rates["lift"] == pytest.approx(2.0 * (0.05 - 0.1 - 0.05))
    for _ in range(3):
        _push(on, 0.0, 1.6, t0=10.0)
    assert on.raise_offset == pytest.approx(0.2)  # retry_max
    moving = DozerPushPolicy(spec, DozerScenario(stall_retry=True))
    moving.phase = "push"
    _push(moving, 0.8, 10.0)
    assert moving.stall_retries == []
    off = DozerPushPolicy(spec, DozerScenario())
    off.phase = "push"
    cmd = _push(off, 0.0, 10.0)
    assert off.stall_retries == [] and cmd.joint_rates["lift"] == pytest.approx(0.0)
    # only the physical scenario turns it on
    assert build_scenario("cad_dozer", motion="dynamic")[1].sc.stall_retry
    assert not build_scenario("cad_dozer", motion="kinematic")[1].sc.stall_retry


@pytest.mark.parametrize("machine,profile,kw", [
    ("cad_backhoe", None, {}),  # region (small pile)
    ("cad_backhoe", "hybrid_dig", {}),  # cut
    ("cad_backhoe", "coarse_0.1", {}),  # cut, 0.1 m
    ("cad_dozer", None, {}),  # region (small windrow)
    ("cad_dozer", "dozer_cut", {}),  # cut (BladeFeeder)
    ("cad_dozer", None, {"granular_psize": 0.1, "granular_grid_density": 5}),  # region 0.1 m
])
def test_physical_crawler_takes_every_mpm_scheme(machine, profile, kw):
    """Physical x MPM is accepted for the schemes the kinematic crawlers have
    (constructed only: no Genesis build, no GPU)."""
    from pathlib import Path

    from coaria.backends.genesis_site import granular_profile_kwargs
    from coaria.terrain.granular_profile import load_profile
    gkw = {"granular": "mpm", **kw}
    if profile:
        root = Path(__file__).resolve().parents[1]
        gkw = granular_profile_kwargs(machine, load_profile(
            str(root / "configs" / "granular" / f"{profile}.yaml")))
    cfg, _ = build_scenario(machine, motion="dynamic", device="gpu", **gkw)
    sim = SiteSimulator(cfg)
    assert sim.physical and sim.particles and not sim._built
    assert cfg.granular_scheme == ("cut" if profile else "region")


# ---------------------------------------------------------------- Genesis (CPU)
def _episode(machine, tmp_path, rocks, seconds, **kw):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    cfg, policy = build_scenario(machine, motion="dynamic", grain_pool=rocks,
                                 out_dir=str(tmp_path), **kw)
    sim = SiteSimulator(cfg)
    st = sim.state()
    xs, phases, payload = [], [], []
    for _ in range(int(seconds * 20)):
        sim.send(policy.act(st))
        st = sim.step(5)
        xs.append((st.x, st.y, st.yaw, st.v, sim.gt.base_z, sim.gt.pitch, sim.gt.roll,
                   *st.joints.values()))
        phases.append(policy.phase)
        payload.append(sim.gt.payload_volume)
        if policy.phase == "done" and policy.phase_t > 1.5:
            break
    sim.phases_logged = phases
    sim.payload_logged = payload
    return sim, policy, np.array(xs)


def _common_checks(sim, policy, xs):
    assert np.isfinite(xs).all()
    assert policy.phase == "done" and not policy.timeouts, (policy.log, policy.timeouts)
    ph = sim.dynamic_summary()
    lim = ph["joint_torque_limit_Nm"]
    for r, v in ph["joint_torque_max_Nm"].items():
        assert 0 < v <= lim[r] * 1.0001, (r, v)
    assert abs(xs[:, 5]).max() < 0.35 and abs(xs[:, 6]).max() < 0.35  # no tip-over
    lg = sim.pool_log
    assert lg["ledger_checks"] > 100 and lg["ledger_errors"] == 0, lg["ledger_first_errors"]
    ref = sim.v0 + sim.gt.fed_volume
    assert abs(sim.total_volume() - ref) / ref < 1e-9
    return ph


@pytest.mark.parametrize("resistance", ["simple", "wedge"])
def test_physical_backhoe_episode_digs_and_keeps_the_ledger(tmp_path, resistance):
    sim, policy, xs = _episode("cad_backhoe", tmp_path, 20, 90, resistance=resistance)
    assert sim.terrain.resistance.name == resistance
    ph = _common_checks(sim, policy, xs)
    assert [p for p, _ in policy.log].count("dump") == 3
    assert ph["reaction_max_N"] > 0  # the tool reaction was fed back
    assert np.hypot(xs[:, 0], xs[:, 1]).max() < 0.3  # stands where it was put


@pytest.mark.parametrize("resistance", ["simple", "wedge"])
def test_physical_backhoe20_episode_stays_level_and_carries_its_loads(tmp_path, resistance):
    """The 20 t backhoe with its provisional torque limits and rate slew. Bounds
    with margin from the runs of 2026-12-15 (export mass, old limits: roll / pitch 0.05 /
    0.08 deg, az_max about 22 m/s^2 at the settle of t = 0, 0.98-1.08 m3 carried with 60
    grains), still met after the mass fix and the torque review of 2026-12-16 (default dig:
    roll / pitch 0.06 / 0.02 deg, az 22 m/s^2, 1.06 m3); before the rate slew the return swing
    lifted a track (roll 4.6 deg, az 85 m/s^2). The wedge resistance has higher arm and bucket
    limits and meets the same bounds."""
    sim, policy, xs = _episode("cad_backhoe20", tmp_path, 20, 90, resistance=resistance)
    assert sim.terrain.resistance.name == resistance
    ph = _common_checks(sim, policy, xs)
    assert [p for p, _ in policy.log].count("dump") == 3
    lim = ph["joint_torque_limit_Nm"]
    assert (lim["arm"], lim["bucket"]) == ((2.6e5, 1.3e5) if resistance == "simple"
                                           else (3.9e5, 1.95e5))
    assert np.hypot(xs[:, 0], xs[:, 1]).max() < 0.3
    assert abs(xs[:, 5]).max() < np.radians(1.5) and abs(xs[:, 6]).max() < np.radians(1.5)
    assert ph["az_max_m_s2"] < 40.0, ph["az_max_at"]
    carried = [v for v, a, b in zip(sim.payload_logged, sim.phases_logged,
                                    sim.phases_logged[1:]) if a == "swing_dump" and b == "dump"]
    assert len(carried) == 3 and min(carried) > 0.7, carried
    sim.reset()  # the built scene serves its own resistance only
    sim.cfg.resistance = {"simple": "wedge", "wedge": "simple"}[resistance]
    with pytest.raises(ValueError, match=f"was built for '{resistance}'"):
        sim.reset()


@pytest.mark.parametrize("resistance", ["simple", "wedge"])
def test_physical_dozer_episode_pushes_and_keeps_the_ledger(tmp_path, resistance):
    sim, policy, xs = _episode("cad_dozer", tmp_path, 20, 180, resistance=resistance)
    assert sim.terrain.resistance.name == resistance
    ph = _common_checks(sim, policy, xs)
    assert [p for p, _ in policy.log].count("push") == 2
    assert xs[:, 0].max() > 14.0  # reached the end of the second pass
    assert ph["reaction_max_N"] > 0.5 * ph["reaction_clamp_N"]  # pushed against the berm
    push = np.array([p == "push" for p in sim.phases_logged])
    assert abs(xs[push, 1]).max() < 0.5  # kept the lane while pushing


def test_slipping_dozer_tracks_stay_on_the_ground(tmp_path):
    """A push above the grip of the tracks: they slip, and the machine stays down (with the
    contacts of the "wedge" resistance)."""
    pytest.importorskip("genesis")
    cfg, _ = build_scenario("cad_dozer", motion="dynamic", grain_pool=0,
                            resistance="wedge", out_dir=str(tmp_path))
    sim = SiteSimulator(replace(cfg, piles=()))
    sim.step(1)  # builds the scene
    ph, solver = sim.unit.phys, sim.scene.sim.rigid_solver
    grip, weight = 0.8 * ph.mass * 9.81, ph.mass * 9.81
    push, ph.reaction = 0.0, lambda *a: solver.apply_links_external_wrench(
        force=np.array([[-push, 0.0, 0.0]]), torque=np.zeros((1, 3)), links_idx=[ph.tool_idx])
    sim.send(SiteDriveCommand(1.0, 0.0, {}))
    lifted, speed = 0, []
    for k in range(400):
        push = 0.0 if k < 200 else 1.15 * grip
        st = sim.step(1)
        if k >= 220:
            f = np.asarray(ph.entity.get_links_net_contact_force().cpu())[ph.roller_links, 2].sum()
            lifted += f < 0.5 * weight
            speed.append(st.v)
    assert lifted == 0
    assert speed[-1] < speed[0] - 0.5  # it does slip back


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_dozer"])
def test_reset_after_a_run_starts_without_a_false_edge_velocity(machine, tmp_path):
    """The first tick after a reset sees the tool at rest, not the way back from where the
    previous episode left it."""
    pytest.importorskip("genesis")
    cfg, _ = build_scenario(machine, motion="dynamic", scenery=False, grain_pool=0,
                            out_dir=str(tmp_path))
    sim = SiteSimulator(cfg)
    speeds = []
    track = sim.unit.track_tool

    def recorded(track_velocity=True):
        pose = track(track_velocity)
        speeds.append(float(np.linalg.norm(pose.velocity)))
        return pose

    rates = {"swing": 0.5} if machine == "cad_backhoe" else {}
    sim.reset()
    sim.step(1)  # builds the scene
    start = sim.gt.tool_edge.copy()
    sim.send(SiteDriveCommand(v=-0.5, joint_rates=rates))
    sim.step(100)
    assert np.linalg.norm(sim.gt.tool_edge - start) > 0.1  # the tool is somewhere else now
    sim.reset()
    assert np.allclose(sim.gt.tool_edge, start, atol=0.02)
    sim.unit.track_tool = recorded
    sim.step(5)
    assert len(speeds) == 5 and max(speeds) < 0.5  # m/s


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_backhoe20", "cad_dozer"])
def test_joint_mass_matrix_is_the_one_of_genesis(machine, tmp_path):
    """At the start and after the joints and the machine have moved."""
    pytest.importorskip("genesis")
    cfg, _ = build_scenario(machine, motion="dynamic", scenery=False, grain_pool=0,
                            out_dir=str(tmp_path))
    sim = SiteSimulator(replace(cfg, piles=()))
    sim.reset()
    sim.step(1)  # builds the scene
    ph, seen = sim.unit.phys, []
    sim.send(SiteDriveCommand(0.5, 0.2, dict.fromkeys(ph.roles, 0.2)))
    for _ in range(2):
        want = _np(ph.entity.get_mass_mat())[np.ix_(ph.jdof, ph.jdof)]
        got = joint_mass_matrix(sim.unit.kin, ph.driven, sim.unit.q, ph.props, ph.armature)
        assert got == pytest.approx(want, abs=1e-5 * float(np.abs(want).max()))
        seen.append(got)
        sim.step(100)
    if machine != "cad_dozer":  # its lift does not see where the blade is tilted to
        assert np.abs(seen[1] - seen[0]).max() > 1e-3 * np.abs(seen[0]).max()


def test_no_support_plate_stays_where_the_machine_stood_at_a_reset(tmp_path):
    """Reset with both tracks on a heap: the plates leave with the machine."""
    pytest.importorskip("genesis")
    cfg, _ = build_scenario("cad_backhoe", grain_pool=0, motion="dynamic", scenery=False,
                            out_dir=str(tmp_path))
    cfg.start, cfg.piles = (0.0, 0.0, 0.0), [Pile((3.8, 0.0), 2.5, 0.5, 1.5)]
    sim = SiteSimulator(cfg)
    sim.reset()
    sim.step(1)  # builds the scene
    phys = sim.unit.phys
    parked = [_np(p.get_pos()).copy() for p in phys.plates]
    sim.send(SiteDriveCommand(v=0.8))
    sim.step(250)
    assert phys.plate_on.all()
    assert all(abs(_np(p.get_pos())[0] - sim.unit.x) < 1.0 for p in phys.plates)
    sim.reset()
    assert not phys.plate_on.any()
    for p, at in zip(phys.plates, parked, strict=True):
        assert _np(p.get_pos()) == pytest.approx(at)
