"""Replay contract (CPU, no Genesis): the fleet excavator's dig cycle keeps its work links out
of truck A (docs/contacts.md).

ExcavatorDigPolicy is integrated with the kinematic joint-rate rule of genesis_site (20 Hz control,
100 Hz integration, joint speed limits and joint limits). The truck is placed at the park pose of
the site plan, and at the plan pose shifted by the park tolerance (+-0.3 m along / across the
truck and diagonally, +-0.05 rad of yaw) while the planner still uses the plan pose. Every 0.01 s,
every collision-geometry sample of bucket_link / arm_link / boom_link (`link_collision_points`,
the visual mesh where the collision mesh lost most of the link) must stay MARGIN outside the
truck's part boxes (`truck_part_boxes`) and outside the physics collider boxes of the physical
truck (`truck_collision_boxes`: frame, hollow bed floor plate and walls, cab), and outside the
bed interior from the floor to the rim (`_bed_interior`: the load is not a collider, so the
contract that work links stay above the rim over the bed is checked here, not by physics).
Without a truck the cycle must be the earlier one (phase log pinned). A truck the planner cannot
clear (yaw 0 layout) may stall the cycle into phase timeouts but never lets a work link into it.
"""
import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")  # site_machine reads the bucket mesh

from coaria.backends.genesis_fleet import EXCAVATOR_GROUPS
from coaria.backends.site_scenarios import build_scenario
from coaria.policies.site_scripts import ExcavatorDigPolicy, ExcavatorScenario
from coaria.robots.clearance import (
    Boxes,
    TruckSite,
    _pose_T,
    boxes_from,
    link_collision_points,
    truck_part_boxes,
)
from coaria.robots.dump_truck import CAD_TRUCK, truck_collision_boxes
from coaria.robots.site_commands import SiteState
from coaria.robots.site_machines import site_machine

MARGIN = 0.03  # m: mesh samples must stay this far outside the truck boxes
FLEET_EXCAVATORS = [g for g in EXCAVATOR_GROUPS if not g.startswith("local_")
                    and EXCAVATOR_GROUPS[g].get("clearance")]
WORK = ("bucket_link", "arm_link", "boom_link")


def _replay(spec, pol, init, check=None, tmax=200.0):
    kin, lim = spec.kinematics(), spec.joint_speed
    roles = ("swing", "boom", "arm", "bucket")
    q = {spec.joints["swing"]: 0.0}
    q.update({spec.joints[k]: v for k, v in init.items()})
    t = 0.0
    while t < tmax and pol.phase != "done":
        s = SiteState(t=t, x=0.0, y=0.0, yaw=0.0, v=0.0,
                         joints={r: q[spec.joints[r]] for r in roles})
        c = pol.act(s)
        for _ in range(5):
            for r, rate in c.joint_rates.items():
                n = spec.joints[r]
                lo, hi = kin.limits(n)
                q[n] = float(np.clip(q[n] + np.clip(rate, -lim[r], lim[r]) * 0.01, lo, hi))
            t += 0.01
            if check is not None:
                check(t, pol.phase, q)
    return pol


def _bed_interior(spec):
    """(name, center, size) of the bed interior bed_x x bed_y from floor_z to rim_z. The hollow
    bed (2026-12-16) has no collider there; the planner contract still keeps the work links
    above the rim (and out of the load)."""
    (x0, x1), (y0, y1) = spec.bed_x, spec.bed_y
    return ("plan_bed_interior", ((x0 + x1) / 2, (y0 + y1) / 2, (spec.floor_z + spec.rim_z) / 2),
            (x1 - x0, y1 - y0, spec.rim_z - spec.floor_z))


def _truck_checker(spec, T, worst):
    """check(t, phase, q) collecting (t, phase, link, part, depth) of samples inside the truck
    part boxes / physics boxes / bed interior at pose T grown by MARGIN."""
    kin = spec.kinematics()
    phys = boxes_from([(f"phys_{n}", c, s) for n, c, s in truck_collision_boxes(CAD_TRUCK)]
                      + [_bed_interior(CAD_TRUCK)])
    parts = truck_part_boxes(CAD_TRUCK)
    tb = Boxes(
        np.concatenate([parts.c, phys.c]), np.concatenate([parts.R, phys.R]),
        np.concatenate([parts.h, phys.h]), parts.labels + phys.labels
    ).transformed(T).inflated(MARGIN)
    Rt = np.swapaxes(tb.R, 1, 2)
    cor = tb.corners().reshape(-1, 3)
    lo, hi = cor.min(axis=0), cor.max(axis=0)  # world AABB of all truck boxes (prefilter)
    pts = {lk: link_collision_points(spec.urdf_text(), lk, spacing=0.06, voxel=0.03)
           for lk in WORK}

    def check(t, phase, q):
        for lk, P in pts.items():
            Tl = kin.link_transform(lk, q)
            W = P @ Tl[:3, :3].T + Tl[:3, 3]
            W = W[np.all((W >= lo) & (W <= hi), axis=1)]
            if not len(W):
                continue
            loc = np.einsum("kij,knj->kni", Rt, W[None] - tb.c[:, None])
            inside = (tb.h[:, None] - np.abs(loc)).min(axis=2)
            k, n = np.unravel_index(int(np.argmax(inside)), inside.shape)
            if inside[k, n] > 0:
                worst.append((round(t, 2), phase, lk, tb.labels[k], round(float(inside[k, n]), 3)))
    return check


@pytest.mark.parametrize("group", FLEET_EXCAVATORS)
@pytest.mark.parametrize("offset", [
    (0.0, 0.0, 0.0), (0.3, 0.0, 0.0), (-0.3, 0.0, 0.0), (0.0, 0.3, 0.0), (0.0, -0.3, 0.0),
    (0.3, 0.3, 0.0), (-0.3, -0.3, 0.0), (0.3, -0.3, 0.0), (-0.3, 0.3, 0.0),
    (0.0, 0.0, 0.05), (0.0, 0.0, -0.05)])
def test_work_links_stay_out_of_truck(group, offset):
    g = EXCAVATOR_GROUPS[group]
    spec = site_machine(group)
    park = g["park"]
    pol = ExcavatorDigPolicy(spec, ExcavatorScenario(**g["sc"], truck=TruckSite(CAD_TRUCK, park)),
                             cycles=6)
    # the truck as parked (plan pose + offset in the truck frame), the planner keeps the plan pose
    T = _pose_T(*park) @ _pose_T(*offset)
    worst = []
    _replay(spec, pol, g["init"], _truck_checker(spec, T, worst))
    assert pol.phase == "done" and not pol.timeouts
    assert not worst, worst[:5]
    assert [p for p, _ in pol.log].count("dump") == 6
    assert pol.clear_stats["late_gated_ticks"] == 0  # the low phases never needed the gates


def test_truck_the_planner_cannot_clear_stalls_but_is_never_entered():
    """cad_backhoe with truck A in the earlier yaw-0 layout (cab and front guard in the swing
    sweep, no clear via pose): to_dig / swing_dump may end by their timeouts, and the low
    phases after a timed-out to_dig stay gated; no work-link sample enters the truck."""
    g = EXCAVATOR_GROUPS["cad_backhoe"]
    spec = site_machine("cad_backhoe")
    park = (g["park"][0], g["park"][1], 0.0)
    pol = ExcavatorDigPolicy(spec, ExcavatorScenario(**g["sc"], truck=TruckSite(CAD_TRUCK, park)),
                             cycles=6)
    worst = []
    _replay(spec, pol, g["init"], _truck_checker(spec, _pose_T(*park), worst), tmax=260.0)
    assert not worst, worst[:5]


def test_without_truck_the_cycle_is_unchanged():
    """No truck given (single-machine site scenes): the phase times of the earlier cycle."""
    cfg, pol = build_scenario("cad_backhoe", cycles=3, motion="kinematic")
    _replay(site_machine("cad_backhoe"), pol, cfg.init_joints)
    assert pol.clear is None
    assert pol.log == [
        ("to_dig", 0.0), ("penetrate", 2.05), ("dig", 2.7), ("curl", 6.0), ("swing_dump", 7.15),
        ("dump", 9.55), ("to_dig", 12.6), ("penetrate", 15.3), ("dig", 15.9), ("curl", 19.2),
        ("swing_dump", 20.55), ("dump", 23.2), ("to_dig", 26.2), ("penetrate", 28.4),
        ("dig", 29.15), ("curl", 32.45), ("swing_dump", 34.1), ("dump", 36.25), ("home", 39.3),
        ("done", 42.15)]


def test_low_phases_stay_gated_while_the_swing_is_away_from_the_pile():
    """penetrate after a to_dig that timed out with the swing still over the truck: the low
    target is not tracked ungated (via pose, swing gate); near the dig azimuth it is plain
    `_track`."""
    g = EXCAVATOR_GROUPS["cad_backhoe"]
    spec = site_machine("cad_backhoe")
    pol = ExcavatorDigPolicy(spec, ExcavatorScenario(**g["sc"], truck=TruckSite(CAD_TRUCK,
                                                                               g["park"])))
    pol._goto("penetrate", 0.0)
    q = pol.ik.solve(3.4, 2.9, 1.6, np.array([0.4, -0.6, 1.2]))  # dump pose
    over = SiteState(t=0.0, x=0.0, y=0.0, yaw=0.0, v=0.0,
                        joints={"swing": 1.45, "boom": q[0], "arm": q[1], "bucket": q[2]})
    c = pol.act(over)
    assert pol.clear_stats["late_gated_ticks"] == 1
    # the low penetrate target would meet the truck on the swing back: the via pose instead (the
    # high pose may swing on: the swing gate checks the current pose)
    assert pol.clear_stats["via_ticks"] == 1
    sc = pol.sc
    z = pol._surface(sc.dig_r0 + 0.6 * sc.size) - sc.depth0 + 0.9 * sc.size
    q_low = pol.ik.solve(sc.dig_r0 - 0.1 * sc.size, z, sc.bucket_angles[0], q)
    plain = pol._track(over, q_low, 0.0)
    assert c.joint_rates["boom"] != pytest.approx(plain.joint_rates["boom"])
    near = SiteState(t=0.05, x=0.0, y=0.0, yaw=0.0, v=0.0,
                        joints={"swing": 0.02, "boom": q[0], "arm": q[1], "bucket": q[2]})
    pol.act(near)
    assert pol.clear_stats["late_gated_ticks"] == 1


def test_planned_truck_follows_the_machine_base_motion():
    """The base turned by +0.1 rad since the start: in the base frame the planned truck is
    0.1 rad further back in azimuth (`ExcavatorClearance.set_base_motion`)."""
    from coaria.robots.clearance import ExcavatorClearance
    g = EXCAVATOR_GROUPS["cad_backhoe"]
    c = ExcavatorClearance(site_machine("cad_backhoe"), TruckSite(CAD_TRUCK, g["park"]))
    az0 = c._t_az
    c.set_base_motion(np.linalg.solve(_pose_T(0.0, 0.0, 0.1), np.eye(4)))
    assert c._t_az == pytest.approx(az0 - 0.1, abs=1e-9)
    assert c.stats["base_updates"] == 1
    c.set_base_motion(np.linalg.solve(_pose_T(0.001, 0.0, 0.1005), np.eye(4)))  # below tolerance
    assert c.stats["base_updates"] == 1
