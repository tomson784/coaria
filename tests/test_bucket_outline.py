"""Inner outline of the buckets (coaria.robots.bucket_outline): the payload is drawn inside
the plates, not on the outer skin of the bucket (user report 2026-12-09: the simple payload
model showed through the back of the bucket)."""
from dataclasses import replace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.wl_visuals import payload_heap
from coaria.robots.bucket_outline import inner_outline, offset_segments
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _seg_dist(p, a, b):
    d = b - a
    s = np.clip((p - a) @ d / (d @ d), 0, 1)
    return np.linalg.norm(p - (a + s[:, None] * d), axis=1)


def _inside(p, poly):
    a, c = poly, np.roll(poly, -1, axis=0)
    x, z = p[:, 0, None], p[:, 1, None]
    cross = (a[None, :, 1] > z) != (c[None, :, 1] > z)
    with np.errstate(divide="ignore", invalid="ignore"):
        xi = a[None, :, 0] + (z - a[None, :, 1]) * (c[None, :, 0] - a[None, :, 0]) \
            / (c[None, :, 1] - a[None, :, 1])
    return (np.sum(cross & (x < xi), axis=1) % 2) == 1


def test_a_member_in_one_section_only_is_not_a_wall():
    """A bracket cut by one section (of several) does not cut the interior off."""
    env = np.array([[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]])
    shell = offset_segments(env, 0.05, skip_edges=(1,))  # open to +x
    member = np.array([[[1.4, 0.2], [1.4, 1.8]]])
    slices = [shell] * 4 + [np.concatenate([shell, member])]
    inner = inner_outline(slices, env, (2.0, 0.0), (2.0, 2.0))
    assert inner[:, 0].max() > 1.9  # reaches the opening past the member
    alone = inner_outline([np.concatenate([shell, member])] * 3, env, (2.0, 0.0), (2.0, 2.0))
    assert not _inside(np.array([[1.6, 1.0]]), alone).all()  # control: a wall when in all


@pytest.mark.parametrize("name", ["cad_wl"])
@pytest.mark.parametrize("ang,frac", [(0.3, 0.5), (-0.3, 1.0), (-0.6, 1.2), (-1.2, 1.0)])
def test_payload_is_drawn_inside_the_plates(name, ang, frac):
    """The heap mesh never reaches the outer skin of the bucket: its points in the bucket
    frame lie inside the inner outline or beyond the opening line (the heap on top)."""
    b = MODELS[name].bucket
    if b.inner_profile_xz is None:
        pytest.skip("no inner outline (trimesh or the CAD assets missing)")
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS["soil"])
    pose = BucketPose(np.zeros(3), _rot_y(ang))
    surf = payload_heap(t, b, pose, frac * t.bucket_capacity(b, pose), b.width / 2 - 0.08)
    pts = np.concatenate([surf.top.reshape(-1, 3), surf.bottom.reshape(-1, 3)])[:, [0, 2]]
    inner = np.asarray(b.inner_profile_xz)
    e, lip = np.asarray(b.edge_xz), np.asarray(b.lip_xz)
    n = np.array([lip[1] - e[1], -(lip[0] - e[0])])
    n /= np.linalg.norm(n)
    if (inner.mean(0) - e) @ n > 0:
        n = -n  # outward normal of the opening
    beyond = (pts - e) @ n > -0.01
    near = np.min([_seg_dist(pts, inner[k], inner[(k + 1) % len(inner)])
                   for k in range(len(inner))], axis=0) < 0.02
    assert (_inside(pts, inner) | beyond | near).all()
    # and the old outline (on the outer skin) is no longer used for drawing
    old = replace(b, inner_profile_xz=None)
    assert old.inner_profile_xz is None and b.inner_profile_xz != old.profile_xz
