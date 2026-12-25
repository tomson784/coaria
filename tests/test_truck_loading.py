"""Truck loading: vessel ledger, truck geometry, articulated dead reckoning, and a headless
Genesis loading pass (skipped without Genesis)."""
import math

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.policies.truck_loading import LoaderGeometry, LoadingParams, TruckLoadingPolicy
from coaria.robots.dump_truck import CAD_TRUCK
from coaria.terrain.heightfield import MATERIALS
from coaria.terrain.vessel import VesselLoad

GEOM = LoaderGeometry(0.0, 1.8, 1.0, 0.6, 2.36, 2.96)


def test_vessel_segment_deposit_is_exact_and_stays_in_the_bed():
    s = CAD_TRUCK
    v = VesselLoad(s.bed_box, MATERIALS["crushed_stone"])
    v.add_segment(np.array([-1.5, 0.3]), np.array([1.0, 0.3]), 2.5)
    assert v.volume == pytest.approx(2.5, rel=1e-12)
    for _ in range(50):
        v.hf.relax(iterations=3, rate=0.3)
    assert v.volume == pytest.approx(2.5, rel=1e-12)  # walls: nothing leaves the grid
    assert v.inside(np.array([0.0, 0.0])) and not v.inside(np.array([0.0, 1.2]))


def test_truck_geometry_of_cad_truck():
    s = CAD_TRUCK  # measured from the cad_truck meshes (coaria.robots.dump_truck)
    assert s.rim_z == pytest.approx(1.87)  # floor 1.15 + sides 0.72
    assert s.bed_volume == pytest.approx(5.30 * 2.34 * 0.72)  # 8.93 m3 struck
    (_, size), _ = s.collision_boxes()
    assert size[2] == pytest.approx(s.floor_z)  # bed walls above the chassis are not colliders


def test_dead_reckoning_matches_articulated_kinematics_on_a_circle():
    # constant articulation: the rear axle drives on a circle of radius (Lr cos g + Lf)/sin g
    p = LoadingParams(yaw_rate_scale=1.0)
    pol = TruckLoadingPolicy(50_000_000, GEOM, p)
    g, v, dt = 0.4, 1.0, 0.05
    for k in range(400):
        pol._odometry(v, g, dt if k else 0.0)
    R = (GEOM.rear_axle_to_hitch * math.cos(g) + GEOM.hitch_to_front_axle) / math.sin(g)
    x, y, th = pol.pose()
    assert math.hypot(x - 0.0, y - R) == pytest.approx(R, rel=2e-3)
    assert _wrap_deg(th - (v * (400 - 1) * dt / R)) == pytest.approx(0.0, abs=0.2)


def _wrap_deg(a):
    return math.degrees((a + math.pi) % (2 * math.pi) - math.pi)


def test_dump_goal_puts_the_front_tyre_at_the_side_gap():
    p = LoadingParams()
    pol = TruckLoadingPolicy(50_000_000, GEOM, p)
    rear, heading = pol.dump_goal(0)
    assert heading == pytest.approx(-math.pi / 2)
    front_tyre_y = rear[1] - (GEOM.rear_axle_to_hitch + GEOM.hitch_to_front_axle
                              + GEOM.tyre_radius)
    side_y = p.truck_pose[1] + p.truck.outer_half_width
    assert front_tyre_y - side_y == pytest.approx(p.side_gap)
    assert rear[0] == pytest.approx(p.truck_pose[0] + p.bed_x_targets[0])


def test_one_pass_loads_the_truck_and_conserves_volume():
    pytest.importorskip("genesis")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
    from coaria.backends.truck_scenario import make_policy, truck_loading_config
    cfg, params = truck_loading_config("cad_wl", "crushed_stone", passes=1)
    be = GenesisWheelLoaderBackend(cfg)
    pol = make_policy(be, params)
    be.connect()
    settle, settled = be._settle_truck_load, []

    def counted_settle():
        settled.append(be.truck_load.volume)
        settle()
    be._settle_truck_load = counted_settle
    try:
        obs = be.reset()
        pol.reset()
        assert be.terrain.spill_sink == be._spill_sink
        assert be.grains is not None and be.grains.vessel_sink == be._grain_to_bed
        v0 = be.terrain.total_volume() + be.truck_load.volume
        for _ in range(20 * 45):
            be.send_action(pol.act(obs))
            obs = be.step(5)
            if pol.phase == "done":
                break
        g = be.ground_truth()
        assert pol.phase == "done", pol.log
        assert g.truck_volume > 2.0  # m3, provisional scenario expectation
        assert settled and min(settled) > 0.0  # the load relaxes once there is one
        assert g.truck_side_spill < 0.2 * g.truck_volume
        assert g.total_volume == pytest.approx(v0, rel=1e-9)
        assert obs.sensors == ()  # no ground truth in the observation
    finally:
        be.disconnect()



@pytest.mark.parametrize("model", ["cad_wl"])
def test_sensor_mount_links_have_no_collision(model, tmp_path):
    # a sensor box below the bucket once propped the front tyres off the ground on the second
    # loading pass; the public model has none with a collision, local ones are stripped
    import re

    from coaria.robots.wheel_loader import MODELS
    text = MODELS[model].urdf_path(tmp_path).read_text(encoding="utf-8")
    links = dict(re.findall(r'<link name="([^"]+)">(.*?)</link>', text, flags=re.DOTALL))
    for name, body in links.items():
        if re.search(r"_(imu|gnss|lidar)_link$", name):
            assert "<collision>" not in body, name
    assert "<collision>" in links[MODELS[model].bucket_link]


def _cad_wl_available() -> bool:
    from coaria.robots.cad_models import CAD_MODELS
    return all(CAD_MODELS[m].available() for m in ("cad_wl", "cad_truck"))


@pytest.mark.parametrize("model, truck", [
    pytest.param("cad_wl", "cad_truck", marks=pytest.mark.skipif(
        not _cad_wl_available(), reason="assets/models (cad_wl, cad_truck) absent")),
])
@pytest.mark.parametrize("motion", ["dynamic", "kinematic"])
def test_backend_free_loading_setup_matches_the_genesis_scenario(model, truck, motion,
                                                                 tmp_path):
    # the ROS nodes build the policy without a backend (truck_loading_site); it must be the one
    # the direct path (truck_scenario.make_policy) runs
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.backends.truck_scenario import make_policy, truck_loading_config
    from coaria.policies import truck_loading_site as site
    from coaria.robots.wheel_loader import MODELS
    d = GenesisWLConfig()
    assert (site.PILE_CENTER, site.PILE_RADIUS) == (d.pile_center, d.pile_radius)
    cfg, params = truck_loading_config(model, "crushed_stone", passes=2, truck=truck,
                                       motion=motion, out_dir=str(tmp_path))
    direct = make_policy(GenesisWheelLoaderBackend(cfg), params)
    ros = site.make_loading_policy(50_000_000, model, truck, 2, motion, tmp_path / "urdf")
    assert ros.period_ns == direct.period_ns == 50_000_000
    assert ros.g == direct.g and ros.p == direct.p
    # the shift to the rear axle and the dead-reckoning scale (unchanged from before the split)
    x0 = ros.g.base_to_rear_axle
    assert ros.p.start_pose == (x0, 0.0, 0.0)
    assert ros.p.dig_end_x == pytest.approx(13.0 - 4.5 + 3.0 - MODELS[model].edge_x0 + x0)
    assert ros.p.yaw_rate_scale == (1.0 if motion == "kinematic" else 0.94)
    assert ros.p.truck_pose == (3.0, -10.0, 0.0) and ros.p.truck.name == truck
    assert ros.p.bed_x_targets == (0.9, -0.9) and ros.truck_ready


def test_loading_site_refuses_bad_options():
    from coaria.policies.truck_loading_site import make_loading_policy
    with pytest.raises(ValueError, match="model"):
        make_loading_policy(50_000_000, model="wl99")
    with pytest.raises(ValueError, match="truck"):
        make_loading_policy(50_000_000, model="cad_wl", truck="tipper")
    with pytest.raises(ValueError, match="passes"):
        make_loading_policy(50_000_000, model="cad_wl", truck="cad_truck", passes=0)
    with pytest.raises(ValueError, match="motion"):
        make_loading_policy(50_000_000, model="cad_wl", truck="cad_truck", motion="mpm")


@pytest.mark.parametrize("kw, known", [({"model": "old_loader"}, "cad_wl"),
                                       ({"truck": "old_truck"}, "cad_truck")])
def test_loading_site_refuses_an_unknown_model(kw, known):
    """An unknown loader or truck is refused with ValueError naming the known ones (not a
    bare KeyError)."""
    from coaria.backends.truck_scenario import truck_loading_config
    from coaria.policies.truck_loading_site import loading_params, make_loading_policy
    name = kw.get("model") or kw["truck"]
    for call in (lambda: make_loading_policy(50_000_000, **kw), lambda: loading_params(**kw),
                 lambda: truck_loading_config(**kw)):
        with pytest.raises(ValueError, match=f"unknown .*'{name}'.*'{known}'"):
            call()


def test_loading_site_is_backend_free():
    import subprocess
    import sys
    code = ("import sys, coaria.policies.truck_loading_site; "
            "print(sorted(m for m in ('genesis', 'torch', 'rclpy') if m in sys.modules))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                         check=True).stdout.strip()
    assert out == "[]"


def test_loading_policy_refuses_private_models_without_the_opt_in(monkeypatch):
    """The ROS nodes' factory gates the non-public descriptions like every other entry point
    (no private asset is needed: the refusal comes before any lookup)."""
    from coaria.policies.truck_loading_site import make_loading_policy
    from coaria.private_models import ENV_VAR
    monkeypatch.delenv(ENV_VAR, raising=False)
    for m in ("local_test_a", "local_test_b"):  # any local_* name is private
        with pytest.raises(ValueError, match="non-public"):
            make_loading_policy(50_000_000, model=m)


def test_truck_loading_clash_monitor_is_set_up_without_genesis(tmp_path):
    """run_truck_loading's clash monitor (docs/contacts.md): built from the kinematic loader and
    the truck, its timing key exists before the first step (a KeyError('clash') once stopped the
    run), and a tick reports the loader / truck pair (CPU, no Genesis build)."""
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
    from coaria.backends.truck_scenario import truck_loading_config
    cfg, _ = truck_loading_config("cad_wl", "crushed_stone", passes=1, motion="kinematic",
                                  out_dir=str(tmp_path))
    be = GenesisWheelLoaderBackend(cfg)
    assert be.machine_contacts() is None
    be._init_clash()
    assert be.timing["clash"] == 0.0
    be.clash.update(0.01)
    mc = be.machine_contacts()
    assert set(mc["pairs"]) == {"loader/truck"} and mc["contact_ticks"] == 0
    assert mc["ticks"] == 1
