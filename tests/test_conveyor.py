"""Belt conveyor (`parts.conveyor`): where the material lands and the volume it adds. No Genesis."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.parts.conveyor import Conveyor, ConveyorConfig
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain
from coaria.terrain.vessel import VesselLoad

SOIL, DT = MATERIALS["soil"], 0.01


def _terrain():
    return HeightfieldTerrain(18.0, 18.0, 0.2, (-9.0, -9.0), SOIL)


def _bed(xy=(0.0, 0.0), z=1.5):
    T = np.eye(4)
    T[:3, 3] = (*xy, z)
    return SimpleNamespace(T=T, load=VesselLoad(((-1.5, 1.5), (-1.0, 1.0), 0.0), SOIL))


def test_it_feeds_only_while_it_runs():
    cv, t = Conveyor(ConveyorConfig(), SOIL), _terrain()
    v0 = t.total_volume()
    cv.tick(DT, (), t)
    assert (cv.on, cv.fed, t.total_volume()) == (False, 0.0, v0)
    cv.on = True
    for _ in range(20):
        cv.tick(DT, (), t)
    assert cv.fed == cv.spilled == pytest.approx(20 * DT * cv.cfg.flow)
    assert t.total_volume() - v0 == pytest.approx(cv.fed)
    cv.reset()
    assert (cv.on, cv.fed, cv.spilled) == (False, 0.0, 0.0)


def test_the_bed_under_the_stream_gets_it_whichever_it_is():
    cv, t = Conveyor(ConveyorConfig(), SOIL), _terrain()
    x, y, _ = cv.landing_point((), t)
    far, near = _bed((x + 6.0, y)), _bed((x, y))
    p = cv.landing_point((far, near), t)
    assert p[2] == pytest.approx(1.5, abs=0.1) and abs(p[1] - y) < 1.0  # on the floor of the bed
    v0, cv.on = t.total_volume(), True
    for _ in range(20):
        cv.tick(DT, (far, near), t)
    assert near.load.volume == pytest.approx(cv.fed) and far.load.volume == 0.0
    assert cv.spilled == 0.0 and t.total_volume() == v0


def test_the_stream_falls_from_the_head_to_the_landing_point():
    cv, t = Conveyor(ConveyorConfig(), SOIL), _terrain()
    p = cv.stream_points(50, 0.0, (), t)
    land = cv.landing_point((), t)
    assert np.linalg.norm(p[0] - cv.cfg.head) < 0.3
    assert p[:, 2].min() > land[2] and np.all(np.diff(p[:, 1]) > 0)
    assert np.linalg.norm(p[-1] - land) < 0.5
