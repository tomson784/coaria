"""Dump truck as a rigid body: it drives on the pit floor and is stopped by the quarry wall
(static collision heightfield of the scenery field) instead of passing through it."""
import pytest

pytest.importorskip("trimesh")
gs = pytest.importorskip("genesis")


def test_truck_driving_into_the_quarry_wall_is_stopped(tmp_path):
    import numpy as np

    from coaria.backends.genesis_fleet import DumpTruck, add_quarry_collision
    from coaria.backends.scene_assets import quarry_floor_radius
    from coaria.policies.truck_route import RouteDriver, TruckRoute
    from coaria.robots.dump_truck import CAD_TRUCK, truck_urdf

    if not getattr(gs, "_initialized", False):
        gs.init(backend=gs.cpu, logging_level="warning")
    ctr = (6.0, -17.0)
    toe_x = ctr[0] + quarry_floor_radius(ctr, 38.0, ctr[0] + 100.0, ctr[1])  # wall toe on +x
    spec = CAD_TRUCK
    urdf = tmp_path / "truck.urdf"
    urdf.write_text(truck_urdf(spec))
    scene = gs.Scene(sim_options=gs.options.SimOptions(dt=0.01, substeps=2),
                     rigid_options=gs.options.RigidOptions(enable_self_collision=False),
                     show_viewer=False)
    add_quarry_collision(scene, ctr)
    ent = scene.add_entity(gs.morphs.URDF(file=str(urdf), visualization=False,
                                          links_to_keep=["payload"]))
    scene.build()
    # loading spot well inside the floor, route leaving straight into the wall (+x)
    driver = RouteDriver(TruckRoute((toe_x - 25.0, ctr[1]), 0.0, approach=5.0, leave=60.0))
    truck = DumpTruck("t", spec, driver.route.start())
    truck.attach(ent)
    t = 0.0
    for _ in range(4000):
        if driver.parked:
            driver.depart(t)
        T = truck.T
        truck.drive(*driver.drive(T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0]), 0.01, t))
        scene.step()
        truck.sync()
        t += 0.01
        if driver.phase == "gone":
            break
    assert driver.phase == "gone" and driver.log[-1][1] == "blocked"
    front_x = truck.T[0, 3] + spec.cab_x[1]
    assert toe_x - 2.0 < front_x < toe_x + 1.0  # reached the wall, did not pass through it
    assert abs(truck.T[2, 3]) < 0.3  # still on the floor (not climbing the 7 m face)
    assert np.isfinite(truck.T).all()


def test_suspension_params_balance_the_static_load():
    import numpy as np

    from coaria.robots.dump_truck import (
        CAD_TRUCK,
        Suspension,
        suspension_params,
        wheel_static_loads,
    )
    spec, susp = CAD_TRUCK, Suspension()
    loads = wheel_static_loads(spec, 9000.0, spec.nominal_payload_kg)
    assert np.isclose(2 * loads.sum(), (9000.0 + spec.nominal_payload_kg) * 9.81)
    for a, f in zip(suspension_params(spec, susp), loads, strict=True):
        assert np.isclose(a["k"] * susp.sag_full, f)  # sag at nominal payload
        assert a["lower"] < 0 < a["offset"] < a["upper"]


def _crossing_peak_az(tmp_path, suspension, h=0.2):
    import numpy as np

    from coaria.robots.dump_truck import CAD_TRUCK, suspension_params, truck_urdf
    spec = CAD_TRUCK
    urdf = tmp_path / f"t{suspension is not None}.urdf"
    urdf.write_text(truck_urdf(spec, suspension=suspension))
    scene = gs.Scene(sim_options=gs.options.SimOptions(dt=0.01, substeps=2),
                     rigid_options=gs.options.RigidOptions(enable_self_collision=False),
                     show_viewer=False)
    scene.add_entity(gs.morphs.Plane())
    scene.add_entity(gs.morphs.Box(pos=(9.0, 0.0, h / 2), size=(2.0, 6.0, h), fixed=True))
    kw = {"links_to_keep": ["payload"]} if suspension else {}
    ent = scene.add_entity(gs.morphs.URDF(file=str(urdf), pos=(0.0, 0.0, 0.02), **kw))
    scene.build()
    wd = [j.dofs_idx_local[0] for j in ent.joints if j.name.startswith("wheel_")]
    ent.set_dofs_kv(np.full(len(wd), 2.0e4), wd)
    ent.set_dofs_force_range(np.full(len(wd), -1.6e4), np.full(len(wd), 1.6e4), wd)
    if suspension:
        sp = suspension_params(spec, suspension)
        sd = [j.dofs_idx_local[0] for j in ent.joints if j.name.startswith("susp_")]
        ent.set_dofs_stiffness(np.array([sp[i]["k"] for i in range(3) for _ in range(2)]), sd)
        ent.set_dofs_position(np.array([sp[i]["offset"] for i in range(3) for _ in range(2)]), sd)
    for _ in range(100):
        scene.step()
    peak, vz0 = 0.0, None
    for _ in range(1000):
        ent.control_dofs_velocity(np.full(len(wd), 2.0 / spec.wheel_radius), wd)
        scene.step()
        vz = float(np.asarray(ent.get_vel())[2])
        if vz0 is not None:
            peak = max(peak, abs(vz - vz0) / 0.01)
        vz0 = vz
    assert float(np.asarray(ent.get_pos())[0]) > 14.0  # crossed the step
    return peak


def test_suspension_softens_a_step(tmp_path):
    from coaria.robots.dump_truck import Suspension

    if not getattr(gs, "_initialized", False):
        gs.init(backend=gs.cpu, logging_level="warning")
    rigid = _crossing_peak_az(tmp_path, None)
    soft = _crossing_peak_az(tmp_path, Suspension())
    assert soft < 0.3 * rigid, (soft, rigid)


def test_vessel_load_centroid_follows_an_uneven_load():
    import numpy as np

    from coaria.robots.dump_truck import CAD_TRUCK
    from coaria.terrain.heightfield import MATERIALS
    from coaria.terrain.vessel import VesselLoad
    spec = CAD_TRUCK
    vl = VesselLoad(spec.bed_box, MATERIALS["crushed_stone"])
    c0 = vl.centroid()
    assert np.allclose(c0, [0.0, 0.0, spec.floor_z], atol=0.06)
    vl.add(np.array([1.8, 0.5, spec.floor_z]), 1.0)  # a heap towards the front left
    c = vl.centroid()
    assert c[0] > 0.8 and c[1] > 0.1 and c[2] > spec.floor_z
