"""Physical machine-vs-truck contact in Genesis (docs/contacts.md).

Genesis host CPU backend, skipped without Genesis (run through the GPU lock wrapper anyway):

- the contact masks as Genesis builds them: a URDF link with the work-link masks
  (`set_tool_masks`) falls through a Plane, a Terrain, a fixed Box and a grain-masked Box and
  rests on a URDF box that carries the tool bit (`add_tool_affinity`);
- the physical cad_backhoe (`PhysicalSiteCrawler`, its work links carrying their CAD collision
  geometry) swung, and in a second case lowered, into a parked physical truck (`truck_urdf`):
  the work links stay out of the truck (their collision samples at most `MAX_DEPTH` inside the
  truck's physics boxes), the physics contact is reported (`work_contact_summary`), nothing goes
  non-finite, the crawler does not tip over and the truck moves less than `MAX_TRUCK_SHIFT`.
  What gives way is the machine (torque-limited joints): in the first run of 2026-12-16 the
  bucket pressed against the side board at the swing torque limit and the undercarriage turned
  (base yaw 33 deg, 1.1 m) while the swing joint reached its target; pressing the bucket down
  on the bed lifted the crawler (roll 17 deg) with the bucket resting on the bed's top (the bed
  was then one solid box from the floor to the rim). Since the hollow bed (floor plate and
  walls, 2026-12-16) the bucket goes down into the bed and rests on its floor.
"""
import math

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

MAX_DEPTH = 0.03  # m: collision samples inside the truck's physics boxes
MAX_TRUCK_SHIFT = 0.05  # m


def _gs():
    gs = pytest.importorskip("genesis")
    if not getattr(gs, "_initialized", False):
        gs.init(backend=gs.cpu, logging_level="warning", seed=0)
    return gs


def test_tool_masks_as_genesis_builds_them(tmp_path):
    from coaria.backends.genesis_wl import _np
    from coaria.backends.site_physical import add_tool_affinity, set_tool_masks
    gs = _gs()
    tool = tmp_path / "tool.urdf"
    tool.write_text('<robot name="tool"><link name="bucket_link"><collision><geometry>'
                    '<box size="0.4 0.4 0.4"/></geometry></collision><inertial><mass value="50"/>'
                    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
                    '</link></robot>')
    target = tmp_path / "target.urdf"
    target.write_text('<robot name="target"><link name="chassis"><collision><geometry>'
                      '<box size="2 2 0.4"/></geometry></collision><inertial><mass value="500"/>'
                      '<inertia ixx="10" ixy="0" ixz="0" iyy="10" iyz="0" izz="10"/></inertial>'
                      '</link></robot>')
    scene = gs.Scene(sim_options=gs.options.SimOptions(dt=0.01, substeps=2),
                     rigid_options=gs.options.RigidOptions(enable_self_collision=False),
                     show_viewer=False)
    scene.add_entity(gs.morphs.Plane())
    scene.add_entity(gs.morphs.Terrain(pos=(-2.0, -2.0, 0.0), horizontal_scale=0.5,
                                       vertical_scale=0.01, height_field=np.full((8, 8), 30.0)))
    scene.add_entity(gs.morphs.Box(pos=(0.0, 0.0, 2.0), size=(1.0, 1.0, 0.2), fixed=True))
    grain = scene.add_entity(gs.morphs.Box(pos=(0.0, 0.0, 3.0), size=(0.3, 0.3, 0.3)),
                             material=gs.materials.Rigid(gravity_compensation=1.0))
    t = scene.add_entity(gs.morphs.URDF(file=str(target), pos=(0.0, 0.0, -2.0), fixed=True))
    e = scene.add_entity(gs.morphs.URDF(file=str(tool), pos=(0.0, 0.0, 4.0)))
    assert set_tool_masks(e, ["bucket_link"]) == 1
    add_tool_affinity(t)
    for g in grain.geoms:  # the rigid grains' masks (genesis_tool_proxy PROXY_MASK = 1 << 16)
        g.desc.conaffinity = int(g.desc.conaffinity) | (1 << 16)
    scene.build()
    for _ in range(300):
        scene.step()
    z = float(_np(e.get_pos())[2])
    # target top -1.8; the tool (0.4 m) rests on it: centre -1.6
    assert z == pytest.approx(-1.6, abs=0.05)
    assert float(_np(grain.get_pos())[2]) == pytest.approx(3.0, abs=0.05)  # not hit on the way


# ---------------------------------------------------------------------------- crawler vs truck
def _site_with_truck(tmp_path, monkeypatch, park):
    """Physical cad_backhoe site scene plus a parked physical CAD truck at `park` (x, y, yaw)."""
    from coaria.backends.genesis_fleet import DumpTruck, TruckRoute
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.genesis_wl import _write_atomic
    from coaria.backends.site_physical import PhysicalSiteCrawler, add_tool_affinity
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.dump_truck import CAD_TRUCK, truck_urdf
    from coaria.terrain.heightfield import MATERIALS
    pytest.importorskip("genesis")
    truck = DumpTruck("truck", CAD_TRUCK, TruckRoute(park[:2], park[2], approach=0.0),
                      MATERIALS["crushed_stone"])
    orig_add, orig_post = PhysicalSiteCrawler.add_entities, PhysicalSiteCrawler.post_build

    def add_entities(self, scene, gs, out_dir, particles=False):
        orig_add(self, scene, gs, out_dir, particles)
        path = out_dir / "urdf" / "contact_truck.urdf"
        _write_atomic(path, truck_urdf(CAD_TRUCK, suspension=truck.suspension))
        ent = scene.add_entity(gs.morphs.URDF(file=str(path), visualization=False,
                                              links_to_keep=["payload"]),
                               material=gs.materials.Rigid(friction=1.0))
        add_tool_affinity(ent)
        truck.entity_pending = ent

    def post_build(self):
        orig_post(self)
        truck.attach(truck.entity_pending)
        truck.drive(0.0, 0.0)

    monkeypatch.setattr(PhysicalSiteCrawler, "add_entities", add_entities)
    monkeypatch.setattr(PhysicalSiteCrawler, "post_build", post_build)
    cfg, _ = build_scenario("cad_backhoe", motion="dynamic", grain_pool=0,
                            out_dir=str(tmp_path))
    sim = SiteSimulator(cfg)
    return sim, truck


def _truck_depth_checker(sim, truck):
    """depth() -> (largest depth of a work-link collision sample inside the truck's physics
    boxes, link, box)."""
    from coaria.robots.clearance import WORK_LINKS, boxes_from, link_collision_points, points_depth
    from coaria.robots.dump_truck import CAD_TRUCK, truck_collision_boxes
    boxes = boxes_from(truck_collision_boxes(CAD_TRUCK))
    pts = {lk: link_collision_points(sim.spec.urdf_text(), lk, spacing=0.03, voxel=0.015)
           for lk in WORK_LINKS["cad_backhoe"]}

    def depth():
        truck.sync()
        B = boxes.transformed(truck.T)
        best = (-1.0, None, None)
        for lk, P in pts.items():
            T = sim.link_T(lk)
            d, k = points_depth(P @ T[:3, :3].T + T[:3, 3], B)
            if d > best[0]:
                best = (d, lk, B.labels[k])
        return best
    return depth


def _drive(sim, policy_rates, seconds, check):
    """Step `seconds` at 100 Hz, rates from policy_rates(state) every 0.05 s; check() every
    tick. Returns the states."""
    from coaria.robots.site_commands import SiteDriveCommand
    out = []
    st = sim.state()
    for k in range(int(seconds * 100)):
        if k % 5 == 0:
            sim.send(SiteDriveCommand(joint_rates=policy_rates(st)))
        st = sim.step(1)
        out.append((st.t, st.x, st.y, st.yaw, sim.gt.pitch, sim.gt.roll,
                    *(st.joints[r] for r in ("swing", "boom", "arm", "bucket"))))
        check(st)
    return np.array(out)


def _pose_rates(ik, q_t, swing_t, gain=2.5):
    def rates(st):
        q = np.array([st.joints[r] for r in ("boom", "arm", "bucket")])
        r = gain * (q_t - q)
        return {"boom": r[0], "arm": r[1], "bucket": r[2],
                "swing": gain * math.remainder(swing_t - st.joints["swing"], 2 * math.pi)}
    return rates


@pytest.mark.parametrize("case", ["swing_low_into_side", "boom_down_into_bed",
                                  "swing_over_bed_into_guard"])
def test_physical_work_links_stop_at_the_truck(tmp_path, monkeypatch, case):
    from coaria.policies.site_scripts import ExcavatorIK
    from coaria.robots.dump_truck import CAD_TRUCK
    # truck A of the fleet layout (cad_backhoe group): bed centre (0.3, 3.55), heading -x
    park = (0.3, 3.55, math.pi)
    sim, truck = _site_with_truck(tmp_path, monkeypatch, park)
    ik = ExcavatorIK(sim.spec)
    depth = _truck_depth_checker(sim, truck)
    worst = [(-1.0, None, None)]

    def check(st):
        d = depth()
        if d[0] > worst[0][0]:
            worst[0] = d
    st = sim.state()
    q0 = np.array([st.joints[r] for r in ("boom", "arm", "bucket")])
    if case == "swing_low_into_side":
        # bucket pin low (below the rim, 1.87 m) at 3.4 m reach, then swing towards the truck
        q_low = ik.solve(3.4, 1.0, 1.6, q0)
        _drive(sim, _pose_rates(ik, q_low, 0.0), 4.0, check)
        assert worst[0][0] <= 0.0  # not near the truck yet
        T0 = truck.T.copy()  # settled on its suspension
        xs = _drive(sim, _pose_rates(ik, q_low, 1.5), 8.0, check)
        # the bucket ends against the side board (outside the truck: y < 3.55 - 1.315)
        assert sim.link_T("bucket_link")[1, 3] < park[1] - CAD_TRUCK.outer_half_width
    elif case == "swing_over_bed_into_guard":
        # bucket over the bed below the front guard top (2.67 m; the guard is 0.075 m thick),
        # then swing on towards the guard and the cab (about 2.2-2.4 rad)
        q_hi = ik.solve(3.4, 2.9, 1.6, q0)
        _drive(sim, _pose_rates(ik, q_hi, 0.0), 4.0, check)
        T0 = truck.T.copy()
        _drive(sim, _pose_rates(ik, q_hi, 1.45), 5.0, check)
        q_mid = ik.solve(3.4, 2.6, 1.6, q_hi)
        _drive(sim, _pose_rates(ik, q_mid, 1.45), 2.0, check)
        assert worst[0][0] <= 0.0
        xs = _drive(sim, _pose_rates(ik, q_mid, 2.7), 6.0, check)
    else:
        # bucket high over the bed (dump pose, 2.9 m), then the pin target 0.8 m (into the bed)
        q_hi = ik.solve(3.4, 2.9, 1.6, q0)
        _drive(sim, _pose_rates(ik, q_hi, 0.0), 4.0, check)
        T0 = truck.T.copy()
        _drive(sim, _pose_rates(ik, q_hi, 1.45), 5.0, check)
        assert worst[0][0] <= 0.0
        q_dn = ik.solve(3.4, 0.8, 1.6, q_hi)
        xs = _drive(sim, _pose_rates(ik, q_dn, 1.45), 6.0, check)
        # the bed is hollow (floor plate and walls, since 2026-12-16): the bucket goes into the
        # bed (its pin below the rim, 1.87 m) and stops on the floor (its collision samples at
        # most MAX_DEPTH into the floor plate, checked below), inside the walls
        truck.sync()
        pin = np.linalg.inv(truck.T) @ sim.link_T("bucket_link")[:, 3]
        assert pin[2] < CAD_TRUCK.rim_z, pin
        assert CAD_TRUCK.bed_x[0] < pin[0] < CAD_TRUCK.bed_x[1], pin
        assert CAD_TRUCK.bed_y[0] < pin[1] < CAD_TRUCK.bed_y[1], pin
        # ... and it reached the floor (not held by a joint limit or an intermediate surface):
        # the lowest bucket collision sample is within 5 cm above the floor plate's top
        from coaria.robots.clearance import link_collision_points
        P = link_collision_points(sim.spec.urdf_text(), "bucket_link", spacing=0.03, voxel=0.015)
        Tb = np.linalg.inv(truck.T) @ sim.link_T("bucket_link")
        low = float((P @ Tb[:3, :3].T + Tb[:3, 3])[:, 2].min()) - CAD_TRUCK.floor_plate_top_z
        assert -MAX_DEPTH <= low <= 0.05, low
    assert np.isfinite(xs).all()
    wc = sim.work_contact_summary()
    assert wc["ticks"] > 0 and wc["max_N"] > 0, wc  # the physics contact is reported
    assert worst[0][0] <= MAX_DEPTH, worst[0]
    ph = sim.dynamic_summary()
    # no tip-over (the episode tests' bound, 0.35 rad)
    assert ph["pitch_max_deg"] < 20.0 and ph["roll_max_deg"] < 20.0, ph
    truck.sync()
    assert np.hypot(*(truck.T[:2, 3] - T0[:2, 3])) < MAX_TRUCK_SHIFT
    for k, v in ph["joint_torque_max_Nm"].items():
        assert v <= ph["joint_torque_limit_Nm"][k] * 1.0001
