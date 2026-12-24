"""ROS-free metrics of the external-topic end-to-end runs (coaria.adapters.ros2.ext_topics.e2e_metrics)."""
import math

import pytest

from coaria.adapters.ros2.ext_topics.e2e_metrics import (
    cross_track,
    first_time,
    interp,
    point_segment_distance,
    rms,
    settle_time,
)


def test_cross_track_on_polyline():
    path = [(0, 0), (4, 0), (4, -4)]
    d = cross_track(path, [(2, 0.5), (4.3, -2), (5, 1), (-1, 0)])
    assert d == pytest.approx([0.5, 0.3, math.sqrt(2), 1.0])
    assert point_segment_distance(1, 1, (0, 0), (0, 0)) == pytest.approx(math.sqrt(2))
    with pytest.raises(ValueError):
        cross_track([(0, 0)], [(1, 1)])


def test_rms_interp_and_times():
    assert rms([3, 4]) == pytest.approx(math.sqrt(12.5))
    assert math.isnan(rms([]))
    ts, vs = [0.0, 1.0, 2.0], [0.0, 10.0, 20.0]
    assert interp(ts, vs, 1.5) == pytest.approx(15.0)
    assert interp(ts, vs, -1) == 0.0 and interp(ts, vs, 5) == 20.0
    assert first_time(ts, [False, True, True], 1.5) == 2.0
    # settles only once it stays below the threshold
    assert settle_time([0, 1, 2, 3, 4], [1, 0, 1, 0, 0], 0.0, 0.5) == 3
    assert settle_time([0, 1], [1, 1], 0.0, 0.5) is None
