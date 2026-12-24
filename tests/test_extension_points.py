"""Extension points of the terrain package (coaria.terrain.protocol; docs/extending/).
NumPy only, synthetic geometry (no assets, no Genesis)."""
import dataclasses

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain.heightfield import (
    MATERIALS,
    BucketGeometry,
    BucketPose,
    HeightfieldTerrain,
    Material,
)
from coaria.terrain.protocol import (
    TerrainModel,
    ledger_errors,
    register_material,
    validate_material,
)
from coaria.terrain.vessel import VesselLoad

# a loader-like bucket profile defined here (no robots import)
_P = np.array([(0.06, -0.20), (0.10, -0.52), (0.30, -0.78), (0.55, -0.88), (1.36, -0.88),
               (1.40, -0.82), (1.06, 0.74), (0.86, 0.82), (0.30, 0.60), (0.06, 0.25)]) * 0.92
GEOM = BucketGeometry(tuple(map(tuple, _P)), tuple(_P[5]), tuple(_P[6]), 2.5)


def _rot_y(pitch):
    c, s = np.cos(pitch), np.sin(pitch)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def _dig_and_dump(t):
    dt = 0.01
    for k in range(400):
        pose = BucketPose(np.array([2.0 + k * dt, 0.0, 0.85]), _rot_y(-0.05),
                          np.array([1.0, 0.0, 0.0]))
        rep = t.interact(GEOM, pose, dt)
        if rep.cut_volume or rep.pushed or rep.spilled:
            t.relax_local(pose.origin)
        if k % 5 == 0:
            t.relax()
    for _ in range(300):
        t.interact(GEOM, BucketPose(np.array([3.0, 0.0, 2.5]), _rot_y(-0.9)), dt)
        t.relax()


def test_heightfield_and_vessel_satisfy_the_terrain_protocol():
    t = HeightfieldTerrain(4.0, 4.0, 0.1)
    assert isinstance(t, TerrainModel)
    assert isinstance(VesselLoad(((-1.0, 1.0), (-1.0, 1.0), 0.5), MATERIALS["soil"]).hf,
                      TerrainModel)
    # members the backends use exist on the class (not only set in __init__)
    for name in ("interact", "relax", "relax_local", "deposit", "heights_at", "support_plane",
                 "total_volume", "ground_volume", "fill_polygon", "bucket_capacity"):
        assert callable(getattr(HeightfieldTerrain, name))


def test_ledger_errors_pass_after_a_dig_cycle_and_detect_violations():
    t = HeightfieldTerrain(10.0, 8.0, 0.1, (0.0, -4.0), MATERIALS["soil"])
    t.add_pile((7.0, 0.0), 3.0, 1.5, 0.5, 2.0)
    v0 = t.total_volume()
    _dig_and_dump(t)
    assert ledger_errors(t, v0) == []
    # material moved into another ledger the caller tracks
    i, j = np.unravel_index(np.argmax(t.height - t.base), t.height.shape)
    t.height[i, j] -= 0.01
    moved = 0.01 * t.cell_area
    assert ledger_errors(t, v0, extra_volume=moved) == []
    assert any("not conserved" in e for e in ledger_errors(t, v0))
    t.height[i, j] = t.base[i, j] - 0.1
    assert any("negative volume" in e for e in ledger_errors(t, v0, rel=1.0))


def test_existing_materials_are_valid_and_bad_ones_are_rejected():
    for m in MATERIALS.values():
        validate_material(m)
    base = MATERIALS["crushed_stone"]
    for bad in ({"density": 0.0}, {"repose_angle_deg": 85.0}, {"repose_angle_deg": float("nan")},
                {"porosity": 1.0}, {"cut_resistance": -1.0}, {"color": (1.2, 0.5, 0.5)},
                {"display_stone_diameter": (0.2, 0.1)}, {"name": ""}):
        with pytest.raises(ValueError):
            validate_material(dataclasses.replace(base, **bad))


def test_registered_material_conserves_volume_and_relaxes_to_its_repose_angle():
    gravel = Material("test_gravel_20_40", density=1650.0, repose_angle_deg=38.0,
                      cut_resistance=60e3, fill_resistance=10e3, color=(0.5, 0.5, 0.48))
    try:
        register_material(gravel)
        with pytest.raises(ValueError):
            register_material(gravel)  # name taken
        assert register_material(gravel, replace=True) is gravel
        m = MATERIALS["test_gravel_20_40"]  # backends look it up by name
        t = HeightfieldTerrain(10.0, 8.0, 0.1, (0.0, -4.0), m)
        t.add_pile((7.0, 0.0), 3.0, 1.5, 0.5, 2.0)
        v0 = t.total_volume()
        _dig_and_dump(t)
        assert ledger_errors(t, v0) == []
        # angle of repose: a column collapses to slopes near tan(repose) (grid tolerance as in
        # test_terrain_t0.test_relaxation_respects_repose_and_conserves)
        c = HeightfieldTerrain(4.0, 4.0, 0.1, material=m)
        c.height[20, 20] += 3.0
        v1 = c.total_volume()
        for _ in range(300):
            c.relax(iterations=2)
        tan = np.tan(np.radians(m.repose_angle_deg))
        for axis in (0, 1):
            assert np.abs(np.diff(c.height, axis=axis)).max() <= tan * c.cell * 1.6
        assert ledger_errors(c, v1, rel=1e-12) == []
    finally:
        MATERIALS.pop("test_gravel_20_40", None)
    assert "test_gravel_20_40" not in MATERIALS
