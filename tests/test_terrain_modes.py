"""Tool modes of the T0 terrain: "push" (dozer blade: no carried payload, berm in the terrain)
and "drive" (backhoe drag: the cut chip is driven into the bucket). NumPy only, synthetic
geometry (no assets)."""
import pytest

np = pytest.importorskip("numpy")

from coaria.terrain.heightfield import MATERIALS, BucketGeometry, BucketPose, HeightfieldTerrain


def _rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


BLADE = BucketGeometry(((-0.1, -0.3), (0.05, -0.3), (0.05, 0.8), (-0.1, 0.8)),
                       edge_xz=(0.05, -0.3), lip_xz=(0.05, 0.8), width=3.0,
                       side_spill_cost=10.0, mode="push")
# backhoe-like bucket, opening towards +x (edge at the top of the profile at zero curl)
BUCKET = ((-0.8, 0.2), (-0.4, -0.2), (0.08, -0.06), (0.0, 1.24), (-0.7, 0.65))


def _layer(depth=0.3, x0=3.0):
    t = HeightfieldTerrain(16.0, 10.0, 0.1, (0.0, -5.0), MATERIALS["crushed_stone"])
    t.height[t.xs > x0, :] += depth
    return t


def _push(t, R, x_from=2.0, x_to=7.0, speed=1.0, dt=0.01):
    n = int((x_to - x_from) / speed / dt)
    for k in range(n):
        o = np.array([x_from + k * speed * dt, 0.0, 0.3])  # edge at grade (z = 0)
        rep = t.interact(BLADE, BucketPose(o, R, np.array([speed, 0.0, 0.0])), dt)
        if rep.cut_volume > 0 or rep.pushed > 0:
            t.relax_local(o, half=3.0)
        assert t.payload_volume == 0.0  # the blade carries nothing
    return o


def test_blade_pushes_a_berm_in_the_terrain_and_conserves_volume():
    t = _layer()
    v0 = t.total_volume()
    o = _push(t, np.eye(3))
    assert t.total_volume() == pytest.approx(v0, rel=1e-12)
    ahead = t.xs > o[0] + 0.05
    berm = (t.height[ahead] - 0.3).clip(0).sum() * t.cell_area
    assert berm > 1.5  # m^3 rolled ahead of the blade (about 4 m x 3 m x 0.3 m cut)
    # crescent, not a prism: the berm is higher at the blade centre than near its ends
    x = o[0] + 0.5
    mid = t.height_at(x, 0.0)
    ends = max(t.height_at(x, 1.3), t.height_at(x, -1.3))
    assert mid > ends + 0.1
    # behind the blade the layer is cleared down to grade
    behind = (t.xs > 3.3) & (t.xs < o[0] - 0.5)
    j = np.abs(t.ys) < 1.0
    assert t.height[np.ix_(behind, j)].max() < 0.05


def test_blade_berm_follows_the_motion_not_the_blade_axis():
    t = _layer()
    h0 = t.height.copy()
    o = _push(t, _rot_z(0.4), x_to=5.0)  # blade axis 0.4 rad (23 deg) off the travel direction
    add = (t.height - h0).clip(0)
    ahead = t.xs > o[0]
    _, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    m = add * ahead[:, None]
    yc = float((m * Y).sum() / m.sum())
    assert abs(yc) < 0.3  # centred on the travel line, not shifted along the blade axis


def _drag(mode, depth=0.3, dt=0.01):
    t = HeightfieldTerrain(12.0, 6.0, 0.1, (0.0, -3.0), MATERIALS["crushed_stone"])
    t.height[...] += 1.0
    g = BucketGeometry(BUCKET, edge_xz=(0.0, 1.24), lip_xz=(0.08, -0.06), width=0.7, mode=mode)
    R = _rot_y(np.pi)  # opening faces -x (towards the machine), edge pointing down
    v0 = t.total_volume()
    pushed = 0.0
    for k in range(300):  # drag 3 m towards -x at 1 m/s
        o = np.array([9.0 - k * dt, 0.0, 1.0 - depth + 1.24])
        rep = t.interact(g, BucketPose(o, R, np.array([-1.0, 0.0, 0.0])), dt)
        pushed += rep.pushed
        if rep.cut_volume > 0 or rep.pushed > 0:
            t.relax_local(o, half=3.0)
    assert t.total_volume() == pytest.approx(v0, rel=1e-12)
    return t.payload_volume, pushed, g.struck_capacity


def test_drag_drives_the_cut_into_the_bucket():
    pay_drive, pushed_drive, cap = _drag("drive")
    pay_att, pushed_att, _ = _drag("attitude")
    assert pay_drive >= 0.95 * cap  # filled to its interior volume
    assert pay_drive > pay_att + 0.2  # the attitude limit alone holds much less here
    assert pushed_att > pushed_drive  # ... and shoves the rest in front of the rim


def test_capacity_is_continuous_with_the_opening_facing_up():
    """Regression: the horizontal axis of the bucket plane was taken from the horizontal part of
    the bucket x axis, which vanishes with the opening straight up (excavator curl pose during
    the swing); the capacity then dropped to ~0 and the load spilled mid-swing."""
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (-2.0, -2.0), MATERIALS["crushed_stone"])
    g = BucketGeometry(BUCKET, edge_xz=(0.0, 1.24), lip_xz=(0.08, -0.06), width=0.7)
    o = np.array([0.0, 0.0, 3.0])  # well above the ground (free capacity only)
    caps = []
    for tilt in np.linspace(-0.1, 0.1, 21):  # x axis within 0.1 rad of vertical
        for yaw in (0.0, 0.7, 1.5, 3.0):
            R = _rot_z(yaw) @ _rot_y(-np.pi / 2 + tilt)
            caps.append(t.bucket_capacity(g, BucketPose(o, R)))
    caps = np.array(caps).reshape(21, 4)
    assert np.allclose(caps, caps[:, :1], atol=1e-9)  # independent of the swing angle
    assert caps.min() > 0.8 * caps.max()  # no collapse at vertical


def _sweep(v, R=None, steps=150, dt=0.01, start=(6.0, 0.0), z_edge=0.7, mode="drive",
           global_relax=False, pre=None):
    """Move the bucket (opening towards -x, edge down) with velocity v (or v(k) per step)
    through a 1 m layer from `start` (edge position); returns (terrain, totals of the step
    reports)."""
    t = HeightfieldTerrain(12.0, 6.0, 0.1, (0.0, -3.0), MATERIALS["crushed_stone"])
    t.height[...] += 1.0
    g = BucketGeometry(BUCKET, edge_xz=(0.0, 1.24), lip_xz=(0.08, -0.06), width=0.7,
                       mode=mode)
    R = _rot_y(np.pi) if R is None else R
    if callable(v):  # v(k): per step
        vel = v
    else:
        v_const = np.asarray(v, float)
        vel = lambda k: v_const
    v0 = t.total_volume()
    e = np.array([start[0], start[1], z_edge])
    tot = {"cut": 0.0, "to_payload": 0.0, "displaced": 0.0, "pushed": 0.0}
    if pre is not None:  # pre(terrain, geometry, R, origin at the start)
        pre(t, g, R, e - R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]]))
    v0 = t.total_volume()  # (includes the payload)
    for k in range(steps):
        v = np.asarray(vel(k), float)
        e = e + v * dt if k else e
        o = e - R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])
        rep = t.interact(g, BucketPose(o, R, v), dt)
        tot["cut"] += rep.cut_volume
        tot["to_payload"] += rep.to_payload
        tot["displaced"] += rep.displaced
        tot["pushed"] += rep.pushed
        assert rep.displaced <= rep.pushed + 1e-12  # the displaced part is deposited
        if rep.cut_volume > 0 or rep.pushed > 0:
            t.relax_local(o, half=3.0)
        if global_relax and k % 5 == 0:  # as genesis_site / genesis_wl (20 Hz at 100 Hz)
            t.relax(iterations=2)
    assert t.total_volume() == pytest.approx(v0, rel=1e-12)
    return t, tot


def test_drive_bucket_backed_into_the_pile_loads_nothing():
    """The outer shell pushing material (the bucket moving against its opening, i.e. with its
    back / floor first) shoves it aside: nothing enters the bucket (2026-12-16; before, a
    "drive" bucket loaded whatever it cut while it had room)."""
    t, tot = _sweep((1.0, 0.0, 0.0))  # opening faces -x, the bucket moves +x
    assert tot["cut"] > 0.1
    assert t.payload_volume == 0.0 and tot["to_payload"] == 0.0
    assert tot["displaced"] == pytest.approx(tot["cut"], rel=1e-9)


def test_drive_bucket_moved_sideways_loads_nothing():
    t, tot = _sweep((0.0, 1.0, 0.0), start=(6.0, -2.0))  # across the bucket width
    assert tot["cut"] > 0.1
    assert t.payload_volume == 0.0


def test_drive_bucket_drag_still_fills_through_the_opening():
    t, tot = _sweep((-1.0, 0.0, 0.0), steps=300)
    assert t.payload_volume > 0.3
    # the cut swept by the opening is loaded; at most a thin skin under the floor is not
    assert tot["displaced"] < 0.2 * tot["cut"]


def test_drive_bucket_pressed_straight_down_loads_only_what_the_opening_sweeps():
    """Edge first, straight down, opening facing -x and tilted 30 deg down: the material under
    the opening comes in, the material under the floor is shoved aside."""
    R = _rot_y(np.pi - 0.52)
    _t, tot = _sweep((0.0, 0.0, -1.0), R=R, steps=100, z_edge=1.2)
    assert tot["cut"] > 0.1
    assert 0.0 < tot["to_payload"] < tot["cut"]
    assert tot["displaced"] > 0.0


def test_drive_bucket_backed_in_and_stalled_keeps_shoving_without_a_cut_loop():
    """Below 0.05 m/s the last faster direction holds (a stalled bucket keeps pushing with
    the face it pushed with), and the berm the shell leaves does not slump back under the
    bucket (blocked footprint): a bucket at rest does not cut the same material every tick."""
    t, tot = _sweep(lambda k: (1.0, 0.0, 0.0) if k < 40 else (0.02, 0.0, 0.0), steps=140)
    assert t.payload_volume == 0.0
    _t2, tot2 = _sweep((1.0, 0.0, 0.0), steps=40)
    assert tot["cut"] - tot2["cut"] < 0.05  # 100 slow / still steps add little (2 cm moved)
    _t3, tot3 = _sweep(lambda k: (1.0, 0.0, 0.0) if k < 40 else (0.0, 0.0, 0.0), steps=140)
    assert tot3["cut"] - tot2["cut"] < 1e-9
    # also with the whole-grid relax of the backends, which keeps the blocked footprint too
    for mode in ("drive", "attitude"):
        _t4, tot4 = _sweep(lambda k: (1.0, 0.0, 0.0) if k < 40 else (0.0, 0.0, 0.0), steps=340,
                           mode=mode, global_relax=True)
        _t5, tot5 = _sweep((1.0, 0.0, 0.0), steps=40, mode=mode, global_relax=True)
        assert tot4["cut"] - tot5["cut"] < 1e-9, mode


def test_drive_bucket_slow_drag_still_loads():
    t, tot = _sweep((-0.04, 0.0, 0.0), steps=300)
    assert t.payload_volume > 0.03 and tot["displaced"] == 0.0


def test_loader_bucket_dragged_backwards_loads_nothing():
    """The same rule for the wheel-loader ("attitude") bucket: dragged back first (e.g.
    back-dragging to level), what its floor and back cut is shoved aside, not loaded; driven
    into the pile through its opening it still loads."""
    t, tot = _sweep((1.0, 0.0, 0.0), mode="attitude")
    assert tot["cut"] > 0.1
    assert t.payload_volume == 0.0
    assert tot["displaced"] == pytest.approx(tot["cut"], rel=1e-9)
    t, tot = _sweep((-1.0, 0.0, 0.0), steps=300, mode="attitude")
    assert t.payload_volume > 0.05
    assert tot["displaced"] < 0.2 * tot["cut"]


def test_full_bucket_is_not_split():
    """A full bucket takes nothing in, so its whole cut is pushed ahead as before
    (`_push_ahead`): not split, so a full loader bucket jittering sideways while stalled in the
    pile does not spread its cut to its sides (`_shove` along the jitter)."""
    for mode in ("attitude", "drive"):
        t = HeightfieldTerrain(12.0, 6.0, 0.1, (0.0, -3.0), MATERIALS["crushed_stone"])
        t.height[...] += 1.0
        g = BucketGeometry(BUCKET, edge_xz=(0.0, 1.24), lip_xz=(0.08, -0.06), width=0.7,
                           mode=mode)
        R = _rot_y(np.pi)
        e = np.array([6.0, 0.0, 0.7])
        o = e - R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])
        cap = t.bucket_capacity(g, BucketPose(o, R, np.zeros(3)))
        assert cap > 0.01
        t.payload_volume = 1.2 * max(cap, g.struck_capacity)  # full (spills down to it)
        disp = pushed = 0.0
        for k in range(60):
            v = np.array([0.0, 0.5 if k % 2 else -0.5, 0.0])
            rep = t.interact(g, BucketPose(o + [0.0, 0.005 * (k % 2), 0.0], R, v), 0.01)
            disp += rep.displaced
            pushed += rep.pushed
        assert pushed > 0.01, mode
        assert disp == 0.0, mode


def test_leftover_in_a_tilted_bucket_is_not_full():
    """A few litres left at an attitude that holds little (after a dump) do not make the bucket
    "full": moved back first it still shoves what its shell cuts (not into its own track)."""
    for mode in ("attitude", "drive"):
        def pre(t, g, R, o):
            t.payload_volume = t.bucket_capacity(g, BucketPose(o, R, np.zeros(3)))
            assert 0.0 < t.payload_volume < 0.5 * g.struck_capacity
        _t, tot = _sweep((1.0, 0.0, 0.0), mode=mode, pre=pre)
        assert tot["displaced"] > 0.3 * tot["cut"], mode
        assert tot["to_payload"] == 0.0, mode


def test_blade_is_not_split():
    _t, tot = _sweep((1.0, 0.0, 0.0), mode="push")
    assert tot["displaced"] == 0.0 and tot["pushed"] > 0.1


def test_shoved_material_goes_ahead_of_the_pushing_face():
    """A loader bucket dragged backwards leaves what its back pushed behind the back plate
    (along the motion), not in front of the edge (its own track, taken in on the next pass)."""
    for mode in ("attitude", "drive"):
        t0 = HeightfieldTerrain(12.0, 6.0, 0.1, (0.0, -3.0), MATERIALS["crushed_stone"])
        t0.height[...] += 1.0
        t, tot = _sweep((1.0, 0.0, 0.0), mode=mode)  # opening -x, moving +x: back first
        add = np.clip(t.height - t0.height, 0.0, None)
        x_end = 6.0 + 1.49  # edge x at the end
        ahead = add[t.xs > x_end + 0.3].sum()
        behind = add[t.xs < x_end - 1.0].sum()
        assert tot["displaced"] > 0.1
        assert ahead > 5 * behind, mode


def test_sweep_direction_follows_motion_without_a_cut():
    """The direction a slow cut is judged by is the last faster motion, also when that motion
    cut nothing: shoved back first (+x), lifted out, carried 2 m towards the opening side (-x)
    through the air, then lowered slowly (< 0.05 m/s) into the layer moving -x: loads (the
    stale +x of the shove would shove it all)."""
    def v(k):
        if k < 40:
            return (1.0, 0.0, 0.0)
        if k < 80:
            return (0.0, 0.0, 1.0)
        if k < 280:
            return (-1.0, 0.0, 0.0)
        return (-0.03, 0.0, -0.03)
    t, _tot = _sweep(v, steps=1300)
    assert t.payload_volume > 0.01


def test_blade_pressed_down_puts_its_cut_on_both_sides():
    """A blade lowered straight into the ground: what it cuts goes around it (`_shove`), not
    only into the berm in front of the edge (`_push_ahead` assumes the edge across a horizontal
    motion; 2026-12-16). Pushing forward still builds the berm ahead."""
    t = _layer(depth=0.5, x0=0.0)
    h0 = t.height.copy()
    v0 = t.total_volume()
    v = np.array([0.0, 0.0, -0.5])
    for k in range(60):  # edge from 0.6 down to 0.3 (0.2 m into the 0.5 m layer)
        o = np.array([8.0, 0.0, 0.9 - 0.005 * k])
        rep = t.interact(BLADE, BucketPose(o, np.eye(3), v), 0.01)
        if rep.cut_volume > 0 or rep.pushed > 0:
            t.relax_local(o, half=3.0)
    assert t.total_volume() == pytest.approx(v0, rel=1e-12)
    add = np.clip(t.height - h0, 0.0, None)
    mid = 8.0 - 0.025  # middle of the blade section (x -0.1 .. 0.05 from the origin)
    front = add[t.xs > mid + 0.2].sum()
    back = add[t.xs < mid - 0.2].sum()
    assert front > 0 and back > 0
    assert 0.3 < front / back < 3.0


def test_blade_lifted_out_keeps_pushing_ahead():
    """Lifted fast while creeping forward (end of a pass): still `_push_ahead`, not around the
    blade into the graded track behind (only a falling blade is "pressed down")."""
    from coaria.terrain.heightfield import HeightfieldTerrain as HT
    assert not HT._blade_off_axis(BLADE, np.eye(3), np.array([0.1, 0.0, 0.6]))
    assert HT._blade_off_axis(BLADE, np.eye(3), np.array([0.1, 0.0, -0.6]))


def test_blade_jitter_is_not_off_axis():
    """A physical blade pushing a heavy berm creeps forward with its contact jitter sideways
    (+-0.6 m/s tick to tick): decided on the low-passed velocity (`blade_v`) it still pushes
    the crescent ahead, not sideways (`_shove`)."""
    import coaria.terrain.heightfield as hf
    t = _layer(depth=0.5, x0=0.0)
    calls = []
    orig = hf.HeightfieldTerrain._shove
    t._shove = lambda *a, **k: (calls.append(1), orig(t, *a, **k))
    for k in range(100):
        v = np.array([0.1, 0.6 if k % 2 else -0.6, 0.0])
        o = np.array([4.0 + 0.001 * k, 0.0, 0.6])
        t.interact(BLADE, BucketPose(o, np.eye(3), v), 0.01)
    assert t.blade_v is not None and abs(t.blade_v[1]) < 0.1
    assert not calls


def test_whole_grid_relax_keeps_the_cells_tools_occupy():
    """relax() over the whole grid leaves the cells in `shove_blocked` (this tool's shell
    shoving) and `other_blocked` (the other tools of a shared terrain, genesis_fleet) alone,
    also on the active-window fast path. A full bucket's `blocked` is relax_local's only (the
    pile slumping onto it is what a curl heaps in)."""
    def grid():
        t = HeightfieldTerrain(8.0, 8.0, 0.1, (0.0, 0.0), MATERIALS["crushed_stone"])
        t.add_pile((4.0, 4.0), 2.0, 1.5)
        t.height[30:34, 38:42] = 0.0  # holes next to the pile (cut by a tool)
        t.height[46:50, 38:42] = 0.0
        return t
    m1 = np.zeros((80, 80), bool)
    m1[30:34, 38:42] = True
    m2 = np.zeros((80, 80), bool)
    m2[46:50, 38:42] = True
    t = grid()
    v0 = t.total_volume()
    t.shove_blocked, t.other_blocked = m1, m2
    for _ in range(20):
        t.relax(iterations=2)
    assert np.all(t.height[m1] == 0.0) and np.all(t.height[m2] == 0.0)
    assert t.total_volume() == pytest.approx(v0, rel=1e-12)
    t2 = grid()
    t2.blocked = m1 | m2  # a full bucket's: not kept by the whole-grid relax
    for _ in range(20):
        t2.relax(iterations=2)
    assert t2.height[m1].max() > 0.05 and t2.height[m2].max() > 0.05
