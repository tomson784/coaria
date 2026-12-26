"""Dynamic variant of the site machines: `--motion dynamic` for cad_truck.

No Genesis: the dissipative terrain reaction (probe P6: a resisting force must never push the
machine), the option rules (other machines and the particle mode are errors),
the tipping-bed URDF. The last test runs the conveyor episode in Genesis (host CPU backend;
skipped without Genesis): finite state, ledger without errors, the bed tips and empties.
"""

import math
import re

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_site import SiteConfig, SiteSimulator
from coaria.backends.site_physical import (
    BED_TORQUE_LIMIT,
    PHYSICAL_SITE_MACHINES,
    dissipative_reaction,
)
from coaria.backends.site_scenarios import build_scenario
from coaria.robots.dump_truck import CAD_TRUCK, TippingBed, truck_urdf


# ---------------------------------------------------------------- terrain reaction (P6)
def test_reaction_never_pushes_a_standing_machine():
    f = dissipative_reaction(np.array([-5e5, 2e5, -3e4]), np.zeros(3), 1e4, 0.01, 1e6)
    assert f[0] == 0.0 and f[1] == 0.0 and f[2] == -3e4


def test_reaction_only_resists_and_is_clamped():
    m, dt = 1e4, 0.01
    # against the motion: kept up to m |v| / dt
    f = dissipative_reaction(np.array([-3e5, 0, 0]), np.array([0.1, 0, 0]), m, dt, 1e7)
    assert f[0] == pytest.approx(-m * 0.1 / dt)
    f = dissipative_reaction(np.array([-2e5, 0, 0]), np.array([30.0, 0, 0]), m, dt, 1e7)
    assert f[0] == pytest.approx(-2e5)
    # along the motion: dropped (a terrain reaction does not drive the machine)
    f = dissipative_reaction(np.array([2e5, 0, 0]), np.array([1.0, 0, 0]), m, dt, 1e7)
    assert np.allclose(f, 0.0)
    # sideways part of the force is not applied, only its component against the motion
    f = dissipative_reaction(np.array([-1e5, 4e5, 0]), np.array([20.0, 0, 0]), m, dt, 1e7)
    assert np.allclose(f, [-1e5, 0, 0])
    # clamp: the whole vector scaled
    f = dissipative_reaction(np.array([-3e5, 0, -4e5]), np.array([100.0, 0, 0]), m, dt, 2.5e5)
    assert np.linalg.norm(f) == pytest.approx(2.5e5)
    assert f[0] / f[2] == pytest.approx(3 / 4)


@pytest.mark.parametrize("ratio", [0.9, 1.2, 1.5])
def test_constant_force_above_friction_does_not_push_back(ratio):
    """A 1D machine (traction limited by friction 0.8 W) against a constant
    resistance above that limit must stop, not be pushed backwards."""
    m, g, mu, dt = 1.2e4, 9.81, 0.8, 0.01
    W = m * g
    x, v = 0.0, 0.8
    xs = []
    for _ in range(2000):
        traction = float(np.clip(m * (0.8 - v) / 0.2, -mu * W, mu * W))
        f = dissipative_reaction(np.array([-ratio * W, 0, 0]), np.array([v, 0, 0]), m, dt,
                                 1.25 * W)
        v += (traction + f[0]) / m * dt
        x += v * dt
        xs.append(x)
    assert v >= -1e-9 and min(np.diff(xs)) >= -1e-9  # never moves backwards


# ---------------------------------------------------------------- options
def test_physical_truck_takes_the_mpm_dump():
    """Physical x MPM (dump, 0.05 and 0.1 m) is accepted (constructed only, no
    build); the particle scene keeps rigid collision for the physical machine."""
    for kw in ({}, {"granular_psize": 0.1, "granular_grid_density": 5}):
        cfg, _ = build_scenario("cad_truck", motion="dynamic", granular="mpm", device="gpu",
                                **kw)
        sim = SiteSimulator(cfg)
        assert sim.physical and sim.particles and not sim._built
        assert cfg.granular_scene == "dump"
        assert sim._granular_opts().rigid_collision
    kin, _ = build_scenario("cad_truck", granular="mpm", device="gpu", motion="kinematic")
    assert not SiteSimulator(kin)._granular_opts().rigid_collision  # unchanged (proxies MJCF)


def test_motion_value_is_checked_and_the_default_is_dynamic():
    cfg, _ = build_scenario("cad_truck")
    sim = SiteSimulator(cfg)
    assert cfg.motion == "dynamic" and sim.physical and not sim._built
    assert SiteConfig(machine="cad_dozer").motion == "dynamic"
    with pytest.raises(ValueError, match="motion"):
        build_scenario("cad_truck", motion="rigid")
    assert PHYSICAL_SITE_MACHINES == ("cad_truck", "cad_backhoe", "cad_backhoe20", "cad_dozer")


# ---------------------------------------------------------------- tipping-bed URDF
def test_tipping_bed_urdf_keeps_the_mass_and_hangs_the_payload_on_the_bed():
    plain = truck_urdf(CAD_TRUCK)
    tip = truck_urdf(CAD_TRUCK, tipping_bed=TippingBed())
    mass = [sum(float(v) for v in re.findall(r'<mass value="([^"]+)"', u)) for u in (plain, tip)]
    assert mass[0] == pytest.approx(mass[1])
    j = re.search(r'<joint name="bed_tip" type="revolute">.*?</joint>', tip).group(0)
    assert '<parent link="chassis"/>' in j and '<axis xyz="0 1 0"/>' in j
    assert 'lower="-0.872664626"' in j and 'upper="0"' in j
    pj = re.search(r'<joint name="payload" type="fixed">.*?</joint>', tip).group(0)
    assert '<parent link="bed"/>' in pj
    # hinge = the CAD bed link frame of cad_truck (vessel frame of the site scene)
    from coaria.robots.site_machines import site_machine
    kin = site_machine("cad_truck").kinematics()
    T = kin.link_transform("bed", {n: 0.0 for n in kin.joints})
    assert np.allclose(T[:3, 3], [TippingBed().hinge[0], 0.0, TippingBed().hinge[1]])
    assert kin.joints["bed_joint"].axis @ np.array([0, 1.0, 0]) == pytest.approx(1.0)
    with pytest.raises(ValueError, match="suspension"):
        truck_urdf(CAD_TRUCK, suspension=None, tipping_bed=TippingBed())


# ---------------------------------------------------------------- Genesis (CPU)
def test_physical_truck_episode_tips_and_keeps_the_ledger(tmp_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.terrain.protocol import ledger_errors
    cfg, policy = build_scenario("cad_truck", motion="dynamic", grain_pool=20,
                                 out_dir=str(tmp_path))
    sim = SiteSimulator(cfg)
    st = sim.state()
    q_min, xs, max_vessel = 0.0, [], 0.0
    for _ in range(90 * 20):
        sim.send(policy.act(st))
        st = sim.step(5)
        q_min = min(q_min, st.joints["vessel"])
        max_vessel = max(max_vessel, sim.vessel.volume)
        xs.append((st.x, st.y, st.yaw, st.v, sim.gt.base_z, sim.gt.pitch, sim.gt.roll))
        if policy.phase == "done" and policy.phase_t > 1.5:
            break
    xs = np.array(xs)
    assert np.isfinite(xs).all()
    assert policy.phase == "done" and not policy.timeouts, (policy.log, policy.timeouts)
    assert max_vessel > 3.0  # loaded under the conveyor (16 s x 0.25 m3/s)
    assert q_min < -0.8  # the bed tipped (limit -0.873)
    assert sim.vessel.volume < 0.05  # and poured out
    assert abs(st.joints["vessel"]) < 0.02  # lowered again
    assert abs(xs[:, 6]).max() < 0.1 and abs(xs[:, 5]).max() < 0.2  # no roll-over / pitch-up
    assert abs(xs[:, 4]).max() < 0.5  # stays on the ground
    ph = sim.dynamic_summary()
    assert 0 < ph["bed_torque_max_Nm"] <= BED_TORQUE_LIMIT * 1.0001
    lg = sim.pool_log
    assert lg["ledger_checks"] > 100 and lg["ledger_errors"] == 0, lg["ledger_first_errors"]
    ref = sim.v0 + sim.gt.fed_volume
    assert not ledger_errors(sim.terrain, ref, extra_volume=sim.vessel.volume)
    assert abs(sim.total_volume() - ref) / ref < 1e-9
    assert math.isfinite(sim.gt.total_volume)
