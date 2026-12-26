"""Kinematic site machines (assets/models, cad_backhoe): FK, IK and a headless scenario run.

Skipped when assets/models or the optional dependencies are missing. Headless runs build no
Genesis scene. (The scripted cycles of all CAD site machines: test_cad_models.)
"""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("trimesh")
pytest.importorskip("genesis")

from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.site_machines import site_machine

pytestmark = pytest.mark.skipif(not CAD_MODELS["cad_backhoe"].available(),
                                reason="assets/models (cad_backhoe) not present")


def test_fk_matches_urdf_joint_origins():
    k = site_machine("cad_backhoe").kinematics()
    # zero pose: the chain transform is the product of the joint origins
    j = k.joints["boom_joint"]
    T = k.link_transform(j.child, {})
    Tp = k.link_transform(j.parent, {})
    assert np.allclose(T, Tp @ j.origin)
    # rotating swing by pi/2 rotates the boom foot about the swing axis (z)
    p0 = k.link_transform("boom_link", {})[:3, 3]
    p1 = k.link_transform("boom_link", {"swing_joint": np.pi / 2})[:3, 3]
    sw = k.link_transform(k.joints["swing_joint"].child, {})[:3, 3]
    assert np.hypot(*(p0 - sw)[:2]) == pytest.approx(np.hypot(*(p1 - sw)[:2]), abs=1e-9)
    assert p0[2] == pytest.approx(p1[2], abs=1e-9)


def test_excavator_ik_reaches_pin_targets_within_limits():
    from coaria.policies.site_scripts import ExcavatorIK
    ik = ExcavatorIK(site_machine("cad_backhoe"))
    q0 = np.array([0.4, -0.6, 1.2])  # the scenario's start pose
    for r, z in [(2.2, 0.3), (3.0, 0.8), (2.6, 1.6), (3.9, 0.0)]:
        q = ik.solve(r, z, 1.0, q0)
        _, pin = ik.fk(q)
        assert np.allclose(pin, [r, z], atol=1e-3)
        assert np.all(q >= ik.lo - 1e-9) and np.all(q <= ik.hi + 1e-9)


def test_gt_total_volume_is_current_after_each_step():
    """gt.total_volume is refreshed only on the last tick of a step (no whole-grid sum on the
    other ticks); after every step it must equal the total, bit for bit."""
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, policy = build_scenario("cad_backhoe", cycles=1, grain_pool=0, motion="kinematic")
    sim = SiteSimulator(cfg)
    st = sim.state()
    for _ in range(200):
        sim.send(policy.act(st))
        st = sim.step(cfg.physics_hz // 20)
        assert sim.gt.total_volume == sim.total_volume()
