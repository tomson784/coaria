"""Flow of the load of a tipped dump-truck bed (`terrain.bed_flow`). CPU only, no Genesis."""
import pytest

np = pytest.importorskip("numpy")

from coaria.robots.dump_truck import CAD_TRUCK
from coaria.terrain.bed_flow import BedFlow
from coaria.terrain.heightfield import MATERIALS
from coaria.terrain.resistance import soil_strength
from coaria.terrain.vessel import VesselLoad

DT = 0.01


def _flow(volume=4.0, material="soil", tailgate=0.72):
    load = VesselLoad(CAD_TRUCK.bed_box, MATERIALS[material])
    load.add(np.array([sum(CAD_TRUCK.bed_x) / 2, 0.0]), volume)
    for _ in range(400):
        load.settle()
    return BedFlow(load, tailgate)


def _run(flow, tip_deg, seconds):
    """Per step: what left [m3], its speed [m/s], x of the centre of mass [m]."""
    log = []
    for _ in range(round(seconds / DT)):
        out, speed = flow.step(np.radians(tip_deg), DT)
        log.append((float(out.sum()), speed, float(flow.load.centroid()[0])))
    return np.array(log)


@pytest.mark.parametrize("material", ["soil", "crushed_stone", "coarse_rock"])
def test_a_load_slides_only_when_the_bed_is_steeper_than_its_friction(material):
    friction = soil_strength(MATERIALS[material]).tool_friction_deg
    flow = _flow(material=material)
    x0, v0 = flow.load.centroid()[0], flow.load.volume
    rest = _run(flow, friction - 6.0, 4.0)
    assert not flow.speed.any() and rest[:, 0].sum() == 0.0 and flow.load.volume == pytest.approx(v0)
    assert x0 - 0.5 < rest[-1, 2] < x0  # the slopes settle towards the rear, no more
    gone = _run(flow, friction + 15.0, 12.0)
    assert gone[:, 0].sum() > 0.95 * v0
    assert (gone[:, 1] >= 0.0).all() and gone[:, 1].max() > 1.0


def test_the_ledger_is_exact_and_the_load_moves_to_the_rear_before_it_leaves():
    flow = _flow()
    v0, x0 = flow.load.volume, flow.load.centroid()[0]
    out = 0.0
    for k in range(600):
        parts, _ = flow.step(np.radians(min(0.143 * k, 48.0)), DT)
        out += float(parts.sum())
        assert (parts >= 0.0).all()
        assert flow.load.volume + out == pytest.approx(v0, abs=1e-12)
        assert (flow.load.hf.height >= flow.load.floor - 1e-12).all()
        if out < 0.01 * v0:
            x = flow.load.centroid()[0]
    assert x < x0 - 0.2 and flow.load.volume < 1e-3


def test_the_gap_under_the_tailgate_limits_the_flow():
    tip = np.radians(45.0)
    slow, fast = _flow(8.0, tailgate=0.4), _flow(8.0, tailgate=5.0)
    assert slow.gap(tip) == pytest.approx(0.8 * np.sin(tip / 2)) and slow.gap(-0.1) == 0.0
    for _ in range(300):
        width = CAD_TRUCK.bed_y[1] - CAD_TRUCK.bed_y[0]
        out, speed = slow.step(tip, DT)
        assert out.sum() <= slow.gap(tip) * width * speed * DT + 1e-12
        fast.step(tip, DT)
    assert slow.load.volume > fast.load.volume + 1.0


def test_a_shut_tailgate_keeps_the_load():
    flow = _flow(tailgate=0.0)
    v0 = flow.load.volume
    assert _run(flow, 45.0, 3.0)[:, 0].sum() == 0.0 and flow.load.volume == pytest.approx(v0)
    assert flow.load.centroid()[0] < CAD_TRUCK.bed_x[0] + 1.5  # it lies against the tailgate


def _wedge(slope_deg, tip_deg, seconds):
    """Steepest slopes [deg] along the bed, towards the rear (< 0) and the front, after a ridge
    with both sides at `slope_deg` lay in a bed too rough to slide in."""
    load = VesselLoad(CAD_TRUCK.bed_box, MATERIALS["soil"])
    ridge = 0.8 - np.tan(np.radians(slope_deg)) * np.abs(load.hf.xs)
    load.hf.height = load.floor + np.repeat(np.maximum(ridge, 0.0)[:, None], load.hf.ny, 1)
    flow = BedFlow(load, 0.72)
    flow.friction = 1e3
    v0 = load.volume
    _run(flow, tip_deg, seconds)
    assert load.volume == pytest.approx(v0, abs=1e-12)
    d = load.hf.height[:, 0] - load.floor
    s = np.degrees(np.arctan(np.diff(d) / load.hf.cell))[(d[1:] > 0.02) & (d[:-1] > 0.02)]
    return s.min(), s.max()


def test_the_slopes_of_a_tipped_load_rest_at_their_angle_to_the_horizontal():
    phi, tip = MATERIALS["soil"].repose_angle_deg, 15.0
    down, up = _wedge(phi, tip, 10.0)
    assert up == pytest.approx(phi - tip, abs=1.0)  # rises to the front: steeper than in the bed
    assert down < -phi + 1.0  # falls to the front: less steep than in the bed, it stays
    down, _ = _wedge(phi + tip + 15.0, tip, 10.0)
    assert down == pytest.approx(-phi - tip, abs=1.0)


def test_the_pressure_of_a_heap_adds_to_its_sliding():
    """At the front end of a uniform slope: active earth pressure K_a g cos(tip) dh/dx."""
    flow = _flow()
    hf, tip = flow.load.hf, np.radians(40.0)
    hf.height = np.repeat((flow.load.floor + 0.2 + 0.1 * (hf.xs - hf.xs[0]))[:, None], hf.ny, 1)
    flow._relax = lambda *a: None
    flow.step(tip, DT)
    phi, delta = (np.radians(getattr(soil_strength(hf.material), k))
                  for k in ("friction_deg", "tool_friction_deg"))
    a = 9.81 * (np.sin(tip) - np.tan(delta) * np.cos(tip)
                + (1 - np.sin(phi)) / (1 + np.sin(phi)) * np.cos(tip) * 0.1)
    np.testing.assert_allclose(flow.speed[1:-2], -a * DT, rtol=1e-6)


@pytest.mark.parametrize("cell", [0.1, 0.05])
def test_a_layer_slides_as_a_rigid_block_does(cell):
    """Without earth pressure: a = g (sin - tan(delta) cos), over a dry floor too."""
    load, tip = VesselLoad(CAD_TRUCK.bed_box, MATERIALS["soil"], cell), np.radians(40.0)
    xs = load.hf.xs
    load.hf.height[(xs > 0.5) & (xs < 2.0)] += 0.3
    flow, v0, out, t = BedFlow(load, 9.0), load.volume, 0.0, 0.0
    flow.pressure, flow._relax = 0.0, lambda *a: None
    while out < 0.5 * v0:
        parts, speed = flow.step(tip, DT / 2)
        out, t = out + parts.sum(), t + DT / 2
    a = 9.81 * (np.sin(tip) - flow.friction * np.cos(tip))
    way = 1.25 - load.box_x[0]
    assert t == pytest.approx(np.sqrt(2 * way / a), rel=0.05)
    assert speed == pytest.approx(np.sqrt(2 * way * a), rel=0.05)


def test_a_part_load_does_not_run_ahead_of_its_sliding():
    """In a bed steeper than the angle of repose too: the slopes carry nothing over the floor."""
    load = VesselLoad(CAD_TRUCK.bed_box, MATERIALS["soil"])
    load.add(np.array([1.5, 0.0]), 0.5)
    flow = BedFlow(load, 0.72)
    flow.friction = 1e3
    _run(flow, 48.0, 0.5)
    assert load.centroid()[0] > 0.7


def test_a_load_stops_when_the_bed_comes_down():
    flow = _flow()
    _run(flow, 40.0, 0.9)
    assert flow.speed.any() and flow.load.volume > 0.5
    _run(flow, 5.0, 15.0)
    v = flow.load.volume
    assert not flow.speed.any() and v > 0.1
    assert _run(flow, 5.0, 1.0)[:, 0].sum() == 0.0 and flow.load.volume == pytest.approx(v)


def test_a_load_that_reaches_the_rear_edge_is_not_held_there():
    """In a bed less steep than its friction the soil at the edge falls out, the rest stays."""
    load = VesselLoad(CAD_TRUCK.bed_box, MATERIALS["soil"])
    load.hf.height += 0.4
    flow, v0 = BedFlow(load, 0.72), load.volume
    out = _run(flow, 10.0, 10.0)[:, 0].sum()
    assert 0.1 < out < 0.1 * v0 and not flow.speed.any()
    np.testing.assert_allclose(load.hf.height[20:], load.floor + 0.4)
