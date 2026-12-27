"""The "isotropic" slope relaxation of the T0 terrain (HeightfieldTerrain.relaxation): the same
slope in every direction, on a slope along a grid axis the bits of "axis" up to rounding, the
numba kernels and the active windows like the plain NumPy code, and the option that chooses it."""
import copy

import pytest

np = pytest.importorskip("numpy")

from coaria.core.naming import RELAXATIONS, check_relaxation
from coaria.terrain import heightfield as hf
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain
from coaria.terrain.vessel import VesselLoad


def _terrain(nx, ny, rng=None, cell=0.1, relaxation="isotropic"):
    t = HeightfieldTerrain(nx * cell, ny * cell, cell, relaxation=relaxation)
    if rng is not None:
        t.add_pile((nx * cell / 2, ny * cell / 2), nx * cell / 4, 1.5, 0.1, 0.4)
        t.height += rng.random(t.height.shape) * rng.choice([0.0, 0.05, 0.5])
    return t


def _toe_angles(t, material):
    """Slope angle from the top to the toe of a pile at the origin, 0 to 90 deg."""
    r = np.linspace(0, 7, 1400)
    top = float((t.height - t.base).max())
    toes = []
    for a in np.radians(np.arange(0, 91, 7.5)):
        z = t.heights_at(r * np.cos(a), r * np.sin(a)) - t.base_mean
        toes.append(r[np.argmax(z < 0.02)])
    return np.degrees(np.arctan(top / np.array(toes))), max(toes) / min(toes)


@pytest.mark.parametrize("material", ["soil", "crushed_stone"])
def test_a_heap_has_the_repose_angle_in_every_direction(material):
    m = MATERIALS[material]

    def heap(relaxation):
        t = HeightfieldTerrain(14.0, 14.0, 0.2, (-7.0, -7.0), m, relaxation=relaxation)
        for _ in range(200):
            t.deposit(0.0, 0.0, 0.06, 0.3)
            t.relax(iterations=12)
        t.relax(iterations=3000)
        assert t.total_volume() == pytest.approx(12.0, abs=1e-9)
        return _toe_angles(t, m)
    angle, ratio = heap("isotropic")
    assert np.abs(angle - m.repose_angle_deg).max() < 3.0
    assert ratio < 1.15
    angle, ratio = heap("axis")  # steeper across the grid
    assert angle.max() > m.repose_angle_deg + 5.0 and ratio > 1.25


@pytest.mark.parametrize("axis", [0, 1])
def test_a_slope_along_an_axis_is_that_of_the_axis_relaxation(axis):
    a, b = (_terrain(40, 30, relaxation=r) for r in RELAXATIONS)
    ridge = np.maximum(0.0, 1.0 - 0.15 * np.abs(np.arange(a.height.shape[axis]) - 15))
    for t in (a, b):
        t.height += ridge[:, None] if axis == 0 else ridge[None, :]
    assert a.relax(iterations=50) == pytest.approx(b.relax(iterations=50), rel=1e-9)
    np.testing.assert_allclose(a.height, b.height, atol=1e-12)


def _cases(seed, n):
    rng = np.random.default_rng(seed)
    for k in range(n):
        nx, ny = (int(v) for v in rng.integers(2, 90, 2))
        t = _terrain(nx, ny, rng)
        kw = {"iterations": int(rng.integers(1, 5)), "rate": float(rng.choice([0.25, 0.4]))}
        if k % 3 == 1:
            kw |= {"tol": 0.005, "blocked": rng.random((nx, ny)) < 0.1}
        elif k % 3 == 2:
            t.shove_blocked = rng.random((nx, ny)) < 0.05
        yield t, kw


def test_numba_and_numpy_give_the_same_bits(monkeypatch):
    pytest.importorskip("numba")
    for t, kw in _cases(1, 60):
        a, b = copy.deepcopy(t), copy.deepcopy(t)
        monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
        va = a.relax(**kw)
        monkeypatch.setenv("COARIA_TERRAIN_KERNEL", "numpy")
        assert va == b.relax(**kw)
        assert np.array_equal(a.height, b.height)


@pytest.mark.parametrize("kernel", ["", "numpy"])
def test_active_windows_match_the_whole_grid(monkeypatch, kernel):
    monkeypatch.setenv("COARIA_TERRAIN_KERNEL", kernel) if kernel else \
        monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
    rng = np.random.default_rng(2)
    less = 0
    for k in range(40):
        t = _terrain(int(rng.integers(60, 160)), int(rng.integers(60, 160)))
        for _ in range(int(rng.integers(1, 4))):  # heaps apart, at the border, close together
            x, y = rng.random(2) * (t.nx, t.ny) * t.cell
            t.deposit(x, y, 0.3 * rng.random(), 0.3)
        if k % 2:
            t.other_blocked = rng.random(t.height.shape) < 0.05
        w = copy.deepcopy(t)
        for _ in range(3):
            wins = t._active_windows(np.tan(np.radians(34.0)) * t.cell, 4, True)
            less += sum((b - a) * (d - c) for a, b, c, d in wins) < t.height.size / 2
            t.relax()
            monkeypatch.setattr(hf, "RELAX_ACTIVE_MIN_CELLS", 10 ** 9)
            w.relax()
            monkeypatch.undo()
            if kernel:
                monkeypatch.setenv("COARIA_TERRAIN_KERNEL", kernel)
            assert np.array_equal(t.height, w.height)
    assert less > 60  # the windows do save work


def test_ledger_base_and_blocked_cells():
    rng = np.random.default_rng(3)
    for _ in range(20):
        t = _terrain(50, 40, rng)
        v, lo = t.ground_volume(), t.base.copy()
        block = np.zeros(t.height.shape, bool)
        block[20:30, 15:25] = True
        inside = t.height[block].copy()
        t.relax(iterations=20, blocked=block)
        assert np.array_equal(t.height[block], inside)
        t.relax_local((2.0, 2.0), half=1.0)
        t.relax(iterations=200)
        assert t.ground_volume() == pytest.approx(v, abs=1e-10)
        assert (t.height >= lo - 1e-12).all()


def test_early_stop_when_no_slope_is_too_steep():
    t = _terrain(40, 40)
    t.deposit(2.0, 2.0, 0.5, 0.3)
    t.relax(iterations=5000, rate=0.4, tol=1e-4, window=(0, 40, 0, 40))
    h, tan = t.height, np.tan(np.radians(34.0))
    assert max(np.abs(hf._iso_excess(h, a, tan * t.cell, None)).max() for a in (0, 1)) < 1e-4
    assert t.relax(iterations=1, tol=1e-4) < 1e-3


def test_a_truck_load():
    box = ((-2.0, 2.0), (-1.0, 1.0), 1.0)
    assert VesselLoad(box, MATERIALS["soil"]).hf.relaxation == "isotropic"
    v = VesselLoad(box, MATERIALS["soil"], relaxation="isotropic")
    v.add(np.array([0.5, 0.2]), 2.0)
    for _ in range(100):
        v.settle()
    assert v.volume == pytest.approx(2.0, abs=1e-10)


def test_names():
    for r in RELAXATIONS:
        check_relaxation(r)
        assert HeightfieldTerrain(1.0, 1.0, 0.1, relaxation=r).relaxation == r
    assert HeightfieldTerrain(1.0, 1.0, 0.1).relaxation == "isotropic"
    with pytest.raises(ValueError, match="here: unknown slope relaxation 'Axis' .*axis, isotropic"):
        check_relaxation("Axis", "here")
    with pytest.raises(ValueError, match="unknown slope relaxation"):
        HeightfieldTerrain(1.0, 1.0, 0.1, relaxation="8")


# ------------------------------------------------------------------------------- simulators
def _available(*machines):
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    if not all(CAD_MODELS[m].available() for m in machines):
        pytest.skip("assets/models not present")


def _loads(host):
    """Every height field of a host: the terrain and the loads of truck beds."""
    beds = [t.load for t in getattr(host, "trucks", ())]
    beds += [m.bed.load for m in getattr(host, "machines", {}).values() if m.bed is not None]
    beds += [v for v in (getattr(host, "vessel", None), getattr(host, "truck_load", None)) if v]
    return [host.terrain, *(v.hf for v in beds)]


@pytest.mark.parametrize("relaxation", RELAXATIONS)
def test_simulators_pass_it_to_the_terrain_and_the_truck_loads(monkeypatch, tmp_path, relaxation):
    _available("cad_wl", "cad_backhoe", "cad_truck")
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    from coaria.backends.site_scenarios import build_scenario
    kw = {"out_dir": str(tmp_path), "grain_pool": 0, "relaxation": relaxation}
    cfg, _ = build_scenario("cad_truck", motion="kinematic", **kw)
    monkeypatch.setattr(FleetSimulator, "_build", lambda self: None)
    scene = MachineScene(MachineSceneConfig(machines=(
        MachineEntry("t", "cad_truck", motion="kinematic"),), **kw))
    scene.connect()
    for host, n in ((SiteSimulator(cfg), 2), (scene, 2),
                    (FleetSimulator(FleetConfig(motion="kinematic", **kw)), 3)):
        fields = _loads(host)
        assert len(fields) == n and {f.relaxation for f in fields} == {relaxation}


def test_the_ros_bridge_passes_it(monkeypatch):
    _available("cad_backhoe")
    from types import SimpleNamespace

    from coaria.adapters.ros2 import backend as B
    from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping
    assert config_from_mapping({"relaxation": "isotropic"}).relaxation == "isotropic"
    with pytest.raises(ValueError, match="unknown slope relaxation"):
        BridgeConfig(relaxation="8")
    with pytest.raises(ValueError, match="make_backend: relaxation: unknown"):
        B.make_backend("mock", B.GENESIS_TICK_NS, relaxation="8")
    monkeypatch.setattr(B, "importlib", SimpleNamespace(
        util=SimpleNamespace(find_spec=lambda name: object())))
    for r in RELAXATIONS:
        be = B.make_backend("genesis", B.GENESIS_TICK_NS, relaxation=r, model="cad_backhoe",
                            control_mode="joint")
        assert be.sim.terrain.relaxation == r
