"""One tool on the T0 terrain (`coaria.backends.parts.tool`): edge velocity, terrain step and
several tools on one terrain, against the steps written out here. NumPy only, synthetic
geometry (no assets)."""
import pytest

np = pytest.importorskip("numpy")

from types import SimpleNamespace

from coaria.backends.parts.tool import _ToolSlot, lift_tool, tool_pose, tool_step
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketGeometry,
    BucketPose,
    HeightfieldTerrain,
    StepReport,
)

DT = 0.01
BUCKET = BucketGeometry(((1.0, 0.0), (0.7, 1.0), (0.0, 1.0), (-0.1, 0.5), (0.0, 0.0)),
                        edge_xz=(1.0, 0.0), lip_xz=(0.7, 1.0), width=2.0)
BLADE = BucketGeometry(((-0.1, -0.3), (0.05, -0.3), (0.05, 0.8), (-0.1, 0.8)),
                       edge_xz=(0.05, -0.3), lip_xz=(0.05, 0.8), width=2.0,
                       side_spill_cost=10.0, mode="push")
# per-tool state of the terrain, and what one tool leaves for the next at swap-out
SLOT_KEYS = ("payload_volume", "depth_filtered", "surcharge_filtered", "blocked", "sweep_dir",
             "blade_v", "shove_hold", "shove_blocked")
CLEARED = {"payload_volume": 0.0, "blocked": None, "sweep_dir": None, "blade_v": None,
           "shove_hold": False, "shove_blocked": None}
REPORT_KEYS = tuple(vars(StepReport()))


def _rot(pitch, yaw=0.0):
    c, s, cz, sz = np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1.0]]) \
        @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _terrain():
    t = HeightfieldTerrain(12.0, 10.0, 0.2, (0.0, -5.0), MATERIALS["soil"])
    t.add_pile((7.0, 0.0), 2.5, 1.2)
    return t


def _bucket_T(k):
    """Into the pile (100 ticks), then lift and turn down until the payload spills."""
    x = 3.0 + 0.025 * min(k, 100)
    up = max(k - 100, 0)
    T = np.eye(4)
    T[:3, :3] = _rot(-0.02 * min(k, 40) / 40 + 0.012 * up)
    T[:3, 3] = [x, -0.8, 0.08 + 0.012 * up]
    return T


def _blade_T(k):
    """Towards the same pile from the other side, slightly oblique."""
    T = np.eye(4)
    T[:3, :3] = _rot(0.0, np.pi + 0.1)
    T[:3, 3] = [10.0 - 0.02 * k, 1.3, 0.35]
    return T


def _ref_pose(g, T, prev, dt):
    o, R = T[:3, 3], T[:3, :3]
    edge = o + R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])
    v = np.zeros(3) if prev is None else (edge - prev) / dt
    return BucketPose(o, R, v), edge


def _ref_step(t, g, pose, edge, dt):
    rep = t.interact(g, pose, dt)
    if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
        t.relax_local(edge, half=3.0)
    return rep


def _same(a, b, keys):
    for k in keys:
        x, y = getattr(a, k), getattr(b, k)
        assert (x is None) == (y is None), k
        assert x is None or np.array_equal(x, y), k


def test_tool_pose_is_the_edge_and_its_velocity():
    T = _bucket_T(130)
    pose, edge = tool_pose(BUCKET, T[:3, 3], T[:3, :3], None, DT)
    np.testing.assert_allclose(edge, (T @ [1.0, 0.0, 0.0, 1.0])[:3], atol=1e-15)
    assert np.array_equal(pose.velocity, np.zeros(3))
    assert np.array_equal(pose.origin, T[:3, 3]) and np.array_equal(pose.rotation, T[:3, :3])
    prev = edge.copy()
    T2 = T.copy()  # turned about the link origin: the edge moves, the origin does not
    T2[:3, :3] = T[:3, :3] @ _rot(0.02)
    moved, edge2 = tool_pose(BUCKET, T2[:3, 3], T2[:3, :3], edge, DT)
    assert np.array_equal(moved.velocity, (edge2 - prev) / DT)
    assert np.linalg.norm(moved.velocity) == pytest.approx(2.0, rel=1e-3)
    slow, _ = tool_pose(BUCKET, T2[:3, 3], T2[:3, :3], edge, 5 * DT)  # the pools' rate
    assert np.array_equal(slow.velocity, (edge2 - prev) / (5 * DT))
    assert np.array_equal(edge, prev)  # the caller's edge is not written to


@pytest.mark.parametrize(("geom", "path", "ticks"),
                         [(BUCKET, _bucket_T, 220), (BLADE, _blade_T, 150)],
                         ids=["bucket", "blade"])
def test_only_tool_of_a_terrain_equals_the_steps_written_out(geom, path, ticks):
    a, b = _terrain(), _terrain()
    v0 = a.total_volume()
    pa = pb = None
    seen = np.zeros(3, bool)
    for k in range(ticks):
        T = path(k)
        pose, pa = tool_pose(geom, T[:3, 3], T[:3, :3], pa, DT)
        ra = tool_step(a, geom, pose, pa, DT)
        ref, pb = _ref_pose(geom, T, pb, DT)
        rb = _ref_step(b, geom, ref, pb, DT)
        assert np.array_equal(pose.velocity, ref.velocity) and np.array_equal(pa, pb)
        _same(ra, rb, REPORT_KEYS)
        _same(a, b, ("height", "revision", *SLOT_KEYS))
        seen |= [ra.cut_volume > 0, ra.pushed > 0, ra.spilled > 0]
    assert seen[0] and (seen[1] if geom is BLADE else seen[2])  # the path did move material
    assert a.total_volume() == pytest.approx(v0, rel=1e-12)


def test_two_tools_share_a_terrain_through_their_slots():
    """Bucket and blade in turn on one pile: as swapping every per-tool value by hand."""
    tools = {"bucket": (BUCKET, _bucket_T), "blade": (BLADE, _blade_T)}
    a, b = _terrain(), _terrain()
    v0 = a.total_volume()
    slots = {n: _ToolSlot() for n in tools}
    hand = {n: vars(_ToolSlot()).copy() for n in tools}
    pa, pb = dict.fromkeys(tools), dict.fromkeys(tools)
    used = set()
    for k in range(220):
        for n, (g, path) in tools.items():
            T = path(k)
            pose, pa[n] = tool_pose(g, T[:3, 3], T[:3, :3], pa[n], DT)
            ra = tool_step(a, g, pose, pa[n], DT, slot=slots[n])

            ref, pb[n] = _ref_pose(g, T, pb[n], DT)
            for key in SLOT_KEYS:
                setattr(b, key, hand[n][key])
            rb = _ref_step(b, g, ref, pb[n], DT)
            hand[n] = {key: getattr(b, key) for key in SLOT_KEYS}
            for key, val in CLEARED.items():
                setattr(b, key, val)

            _same(ra, rb, REPORT_KEYS)
            _same(slots[n], SimpleNamespace(**hand[n]), SLOT_KEYS)
            _same(a, b, ("height", "revision", *SLOT_KEYS))
            assert all(getattr(a, key) is val or getattr(a, key) == val
                       for key, val in CLEARED.items())
            if ra.cut_volume > 0:
                used.add(n)
        carried = sum(s.payload_volume for s in slots.values())
        assert a.total_volume() + carried == pytest.approx(v0, rel=1e-12)
        assert slots["blade"].payload_volume == 0.0
        if k == 99:
            assert slots["bucket"].payload_volume > 0.05  # not lost to the blade's turn
    assert used == set(tools)
    assert slots["blade"].blade_v is not None and slots["bucket"].blade_v is None


class _Recorder:
    """Terrain stand-in: the calls and the payload the terrain held at each."""

    def __init__(self, rep):
        self.rep, self.calls = rep, []
        for k in SLOT_KEYS:
            setattr(self, k, CLEARED.get(k, 0.0))

    def interact(self, geom, pose, dt):
        self.calls.append(("interact", self.payload_volume, dt))
        return self.rep

    def relax_local(self, center, half):
        self.calls.append(("relax_local", self.payload_volume, half, center))


@pytest.mark.parametrize(("moved", "relaxed"), [({}, False), ({"cut_volume": 1e-9}, True),
                                                ({"pushed": 1e-9}, True), ({"spilled": 1e-9}, True),
                                                ({"to_payload": 1.0, "displaced": 1.0}, False)])
def test_relaxes_around_the_edge_only_after_a_change(moved, relaxed):
    edge, rep = np.array([1.0, 2.0, 3.0]), StepReport(**moved)
    slot = _ToolSlot()
    slot.payload_volume = 0.7
    for s, held in ((None, 0.0), (slot, 0.7)):
        t = _Recorder(rep)
        assert tool_step(t, BUCKET, BucketPose(edge, np.eye(3)), edge, DT, slot=s) is rep
        assert t.calls[0] == ("interact", held, DT)
        assert len(t.calls) == 1 + relaxed
        if relaxed:  # still with this tool's state in
            assert t.calls[1][:3] == ("relax_local", held, 3.0) and t.calls[1][3] is edge
        assert t.payload_volume == 0.0
    assert slot.payload_volume == 0.7


def test_lift_tool_frees_the_cells_and_keeps_the_load():
    t = _terrain()
    cells = np.ones(t.height.shape, bool)
    before = {"payload_volume": 0.4, "depth_filtered": 0.2, "surcharge_filtered": 0.1,
              "sweep_dir": np.array([1.0, 0.0, 0.0])}
    for k, v in {**before, "blocked": cells, "shove_blocked": cells, "shove_hold": True,
                 "blade_v": np.ones(3)}.items():
        setattr(t, k, v)
    lift_tool(t)
    assert t.blocked is None and t.shove_blocked is None and t.blade_v is None
    assert t.shove_hold is False
    assert all(getattr(t, k) is v for k, v in before.items())
