"""Debug hit labels of the LiDAR (pure NumPy, no Genesis).

`intersect(..., return_index=True)`, `scan_heightfield(..., return_labels=True)`, the object
names of `LidarObjects` and the producer's debug drain. The default outputs stay bit for bit
the same with the option off.
"""

import pytest

np = pytest.importorskip("numpy")

from types import SimpleNamespace

from coaria.backends.lidar_producer import LidarProducer
from coaria.core.contracts import ClockDomain, Stamp
from coaria.rendering.lidar_model import (
    LABEL_GROUND_PLANE,
    LABEL_TERRAIN,
    LidarPattern,
    scan_heightfield,
)
from coaria.rendering.lidar_objects import (
    LidarObjects,
    boxes,
    concat,
    intersect,
    spheres,
    vessel_field,
)
from coaria.robots.dump_truck import CAD_TRUCK, pose_matrix
from coaria.terrain.heightfield import MATERIALS
from coaria.terrain.vessel import VesselLoad

MS = 1_000_000


def _scene():
    """Two boxes, a sphere and a truck stand-in (its chassis and cab collision boxes + its load
    field), mixed named / unnamed."""
    a = boxes([(8.0, 0.0, 1.0)], [(1.0, 3.0, 2.0)], names=("link:boom",))
    b = boxes([(0.0, 8.0, 1.0)], [(3.0, 1.0, 2.0)])  # unnamed -> "box"
    s = spheres([(-8.0, 0.0, 0.5)], [0.6], names=("rock",))
    vl = VesselLoad(CAD_TRUCK.bed_box, MATERIALS["crushed_stone"],
                    wall_heights=CAD_TRUCK.wall_heights)
    vl.hf.height[:] += 0.5  # a 0.5 m load (an empty bed's floor ties with the chassis top)
    vl.hf.revision += 1
    T = pose_matrix(0.0, -14.0, 0.0)
    cb = CAD_TRUCK.collision_boxes()
    t = boxes([c for c, _ in cb], [z for _, z in cb], T, names=("truck:chassis", "truck:cab"))
    return concat(a, s, b, t, vessel_field(vl, T))


def test_object_names_follow_the_index_order():
    o = _scene()
    nm = o.object_names()
    assert len(nm) == len(o) == 2 + 2 + 1 + 1
    # boxes first (in concat order), then spheres, then fields
    assert nm[:4] == ("link:boom", "box", "truck:chassis", "truck:cab")
    assert nm[4] == "rock" and nm[5] == "load"
    # unnamed objects: generic names; a single part keeps its own
    plain = concat(boxes([(1, 1, 1)], [(1, 1, 1)]), spheres([(3, 3, 3)], [1.0]))
    assert plain.names == () and plain.object_names() == ("box", "sphere")
    assert LidarObjects().object_names() == ()


def test_intersect_index_names_the_object_hit_and_keeps_t_and_normal():
    o = _scene()
    org = np.array([0.0, 0.0, 1.0])
    d = np.array([[1.0, 0, 0], [0, 1.0, 0], [-1.0, 0, 0], [0, -1.0, 0], [0, 0, 1.0]])
    t0, n0 = intersect(o, org, d, 100.0)
    t, n, k = intersect(o, org, d, 100.0, return_index=True)
    assert t.tobytes() == t0.tobytes() and n.tobytes() == n0.tobytes()
    nm = o.object_names()
    # at z 1 m (below the bed floor): the truck chassis box
    assert [nm[i] for i in k[:4]] == ["link:boom", "box", "rock", "truck:chassis"]
    assert k[4] == -1 and not np.isfinite(t[4])
    # straight down onto the truck bed from above: the load field
    org2 = np.array([0.0, -14.0, 8.0])
    _, _, k2 = intersect(o, org2, np.array([[0, 0, -1.0]]), 100.0, return_index=True)
    assert nm[k2[0]] == "load"


def test_scan_labels_terrain_plane_and_objects():
    h = np.zeros((100, 100))  # 20 m x 20 m grid around the sensor
    h[60:70, 40:60] = 0.8  # a bump in the grid
    x0 = y0 = -10.0
    pat = LidarPattern("t", (-25.0, -10.0, -4.0, 0.0), 360, 0.5, 80.0)
    T = np.eye(4)
    T[2, 3] = 2.5
    objs = concat(boxes([(5.0, 0.0, 1.0)], [(1.0, 2.0, 2.0)], names=("link:bucket",)),
                  spheres([(-4.0, -4.0, 0.4)], [0.5], names=("rock",)))
    a = scan_heightfield(h, x0, y0, 0.2, T, pat, ground_z=0.0, objects=objs)
    b, lab = scan_heightfield(h, x0, y0, 0.2, T, pat, ground_z=0.0, objects=objs,
                              return_labels=True)
    assert a.tobytes() == b.tobytes()
    assert lab.dtype == np.int32 and lab.shape == (len(b),)
    w = b[:, :3].astype(float) + T[:3, 3]
    inside = (np.abs(w[:, 0]) <= 10.0) & (np.abs(w[:, 1]) <= 10.0)
    assert set(np.unique(lab)) == {LABEL_GROUND_PLANE, LABEL_TERRAIN, 0, 1}
    assert np.all(~inside[lab == LABEL_GROUND_PLANE])
    assert np.all(inside[lab == LABEL_TERRAIN])
    # bucket points lie on its box, rock points on its sphere
    bk = w[lab == 0]
    assert len(bk) > 5 and np.all(np.abs(bk[:, 0] - 4.5) < 1e-4)
    rk = w[lab == 1]
    assert len(rk) > 0 and np.allclose(np.linalg.norm(rk - (-4.0, -4.0, 0.4), axis=1), 0.5,
                                       atol=1e-4)
    # without objects: terrain / plane only, same cloud as the default
    c = scan_heightfield(h, x0, y0, 0.2, T, pat, ground_z=0.0)
    d, lab2 = scan_heightfield(h, x0, y0, 0.2, T, pat, ground_z=0.0, return_labels=True)
    assert c.tobytes() == d.tobytes()
    assert set(np.unique(lab2)) <= {LABEL_GROUND_PLANE, LABEL_TERRAIN}


def test_scan_labels_with_xyzirt_and_noise_stay_aligned():
    h = np.zeros((60, 60))
    pat = LidarPattern("t", (-20.0, -5.0), 128, 0.5, 40.0)
    T = np.eye(4)
    T[2, 3] = 2.0
    wall = boxes([(4.0, 0.0, 1.0)], [(0.5, 4.0, 4.0)], names=("truck:wall",))
    kw = {"ground_z": 0.0, "objects": wall, "fields": "xyzirt", "scan_period_s": 0.1,
          "noise_std": 0.05}
    a = scan_heightfield(h, -6.0, -6.0, 0.2, T, pat, rng=np.random.default_rng(3), **kw)
    b, lab = scan_heightfield(h, -6.0, -6.0, 0.2, T, pat, rng=np.random.default_rng(3),
                              return_labels=True, **kw)
    assert a.tobytes() == b.tobytes() and len(lab) == len(b)
    az = np.degrees(np.arctan2(b[:, 1], b[:, 0]))
    assert np.all(lab[(np.abs(az) < 20) & (b[:, 4] == 1)] == 0)  # level ring, ahead: the wall


def _terrain():
    return SimpleNamespace(height=np.zeros((100, 100)), x0=-10.0, y0=-10.0, cell=0.2,
                           revision=0)


def test_producer_debug_drain_is_opt_in_and_keeps_the_cloud():
    wall = boxes([(6.0, 0.0, 1.0)], [(1.0, 20.0, 4.0)], names=("truck:wall",))
    st = Stamp(100 * MS, ClockDomain.SIM, 0)
    out = {}
    for dbg in (False, True):
        lp = LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=10, wait=True,
                           objects="scene")
        lp.enable_drain(4)
        if dbg:
            lp.enable_debug(4)
        lp.capture(st, _terrain(), {"base": np.eye(4)}, objects=wall)
        lp.poll()
        (f, _), = lp.drain()
        out[dbg] = (f, lp.drain_debug())
        lp.close()
    (f0, d0), (f1, d1) = out[False], out[True]
    assert d0 == []
    assert f0.payload.tobytes() == f1.payload.tobytes() and f0.encoding == f1.encoding
    (rec,) = d1
    assert rec.name == "lidar_roof" and rec.stamp_ns == f1.stamp.ns and rec.epoch == 0
    assert rec.labels.shape == (len(f1.payload),)
    assert rec.object_names == ("truck:wall",)
    assert set(np.unique(rec.labels)) <= {LABEL_GROUND_PLANE, LABEL_TERRAIN, 0}
    assert (rec.labels == 0).sum() > 100
    assert rec.sensor_T.shape == (4, 4) and rec.sensor_T[2, 3] > 1.0
    # the label-0 points are the wall face (x = 5.5 in the world = base frame)
    w = f1.payload[:, :3].astype(float) @ rec.sensor_T[:3, :3].T + rec.sensor_T[:3, 3]
    assert np.allclose(w[rec.labels == 0, 0], 5.5, atol=1e-4)


def test_producer_debug_records_are_dropped_at_reset():
    lp = LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=10, wait=True)
    lp.enable_drain(4)
    lp.enable_debug(4)
    lp.capture(Stamp(100 * MS, ClockDomain.SIM, 0), _terrain(), {"base": np.eye(4)})
    lp.poll()
    lp.reset(1)
    assert lp.drain() == [] and lp.drain_debug() == []
    lp.capture(Stamp(100 * MS, ClockDomain.SIM, 1), _terrain(), {"base": np.eye(4)})
    lp.poll()
    (rec,) = lp.drain_debug()
    assert rec.epoch == 1 and rec.object_names == ()
    assert set(np.unique(rec.labels)) <= {LABEL_GROUND_PLANE, LABEL_TERRAIN}
    lp.close()
