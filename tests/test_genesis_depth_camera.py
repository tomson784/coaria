"""Depth images of the Genesis cameras, host (Genesis; skipped without it).

Wheel loader (cad_wl, public): sync / deferred / async render modes hand over the same depth
image right after the colour frame (same stamp, frame_id), as new float32 arrays; the terrain
pixels match a ray cast of the T0 height field from the camera pose (`depth_geometry`), nothing
is seen behind the terrain, and the machine is seen in front of it (a world-fixed "side" view).
Site machine (cad_backhoe kinematic, public CAD; skipped without assets/models): sync and
deferred give the same depth, with the same geometry check. Measured values are printed."""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")

from depth_geometry import compare, terrain_depth

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.rendering.depth_image import DEPTH_ENCODING

RES = (160, 96)
MS = 1_000_000


def _pairs(drained):
    """{(cam, stamp): (rgb frame, depth frame or None)} checking depth follows its colour."""
    out = {}
    for i, (f, _) in enumerate(drained):
        if f.encoding == DEPTH_ENCODING:
            prev = drained[i - 1][0]
            assert i > 0 and prev.encoding == "rgb8"
            assert (prev.name, prev.stamp, prev.frame_id) == (f.name, f.stamp, f.frame_id)
            continue
        nxt = drained[i + 1][0] if i + 1 < len(drained) else None
        dep = nxt if nxt is not None and nxt.encoding == DEPTH_ENCODING else None
        out[(f.name, f.stamp.ns)] = (f, dep)
    return out


def _wl(mode: str):
    cfg = GenesisWLConfig(model="cad_wl", material="soil", cameras=("ego", "side"),
                          depth_cameras=("ego", "side"), camera_res=RES, render_mode=mode,
                          render_wait=True, scenery=False, control_mode="machine")
    be = GenesisWheelLoaderBackend(cfg)
    be.enable_frame_drain(64)
    be.connect()
    try:
        got = be.drain_frames()
        be.step(23)
        be.flush_render()
        got += be.drain_frames()
        poses = be._camera_poses()  # machine at rest: the pose of every frame (test only)
        intr = be.camera_intrinsics()
        terrain = be.terrain
        geo = {c: terrain_depth(*_pose3(poses[c]), intr[c]["K"], RES, terrain)
               for c in ("ego", "side")}
    finally:
        be.disconnect()
    return got, geo


def _pose3(p):
    return (p[0], p[1], p[2] if len(p) > 2 else np.array([0.0, 0.0, 1.0]))


@pytest.fixture(scope="module")
def wl_runs():
    return {m: _wl(m) for m in ("sync", "deferred", "async")}


def test_wl_depth_follows_colour_in_every_mode_and_is_equal(wl_runs):
    ref = None
    for mode, (got, _) in wl_runs.items():
        p = _pairs(got)
        stamps = sorted({ns for (_, ns) in p})
        assert stamps[:4] == [0, 50 * MS, 100 * MS, 150 * MS], (mode, stamps)
        for (name, ns), (f, d) in p.items():
            assert d is not None, (mode, name, ns)
            assert d.payload.dtype == np.float32 and d.payload.shape == (RES[1], RES[0])
            assert d.payload.flags.c_contiguous and not np.isnan(d.payload).any()
        arrs = [d.payload for _, d in p.values()]
        assert not any(np.shares_memory(arrs[i], arrs[j])
                       for i in range(len(arrs)) for j in range(i + 1, len(arrs)))
        if ref is None:
            ref = p
            continue
        common = sorted(set(ref) & set(p))
        assert len(common) >= 8
        same = [k for k in common if np.array_equal(ref[k][1].payload, p[k][1].payload)]
        print(f"{mode}: depth equal to sync in {len(same)} of {len(common)}")
        assert len(same) == len(common)


def test_wl_depth_geometry(wl_runs):
    got, geo = wl_runs["sync"]
    p = _pairs(got)
    for cam in ("ego", "side"):
        last = max(ns for (n, ns) in p if n == f"camera_{cam}")
        d = p[(f"camera_{cam}", last)][1].payload
        c = compare(d, geo[cam])
        fin = np.isfinite(d)
        print(f"cad_wl {cam}: {c}, finite {fin.mean():.3f}, depth range "
              f"{float(d[fin].min()):.2f}..{float(d[fin].max()):.2f} m")
        assert c["nan"] == 0 and c["terrain_px"] > 0.2 * d.size
        assert c["match"] > 0.5 and c["behind"] < 0.02
    # the world-fixed side view sees the machine in front of the terrain
    d = p[("camera_side", max(ns for (n, ns) in p if n == "camera_side"))][1].payload
    assert compare(d, geo["side"])["nearer"] > 0.01


def test_site_backhoe_depth_sync_deferred_and_geometry(tmp_path):
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_joint import SiteJointBackend
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_backhoe"].available():
        pytest.skip("assets/models (cad_backhoe) absent")
    out = {}
    for mode in ("sync", "deferred"):
        cfg, _ = build_scenario("cad_backhoe", grain_pool=0, out_dir=str(tmp_path / mode),
                                cameras=("ego",), depth_cameras=("ego",), camera_res=RES,
                                render_mode=mode, motion="kinematic")
        be = SiteJointBackend(SiteSimulator(cfg))
        be.enable_frame_drain(64)
        be.connect()
        try:
            got = be.drain_frames()
            be.step(23)
            be.flush_render()
            got += be.drain_frames()
            sim = be.sim
            pos, look, *up = sim._camera_pose("ego")  # test-side geometry only
            geo = terrain_depth(pos, look, up[0] if up else (0, 0, 1),
                                be.camera_intrinsics()["ego"]["K"], RES,
                                sim._display_terrain())
        finally:
            be.disconnect()
        out[mode] = (_pairs(got), geo)
    ps, geo = out["sync"]
    pd, _ = out["deferred"]
    assert all(d is not None for _, d in ps.values()) and all(d is not None for _, d in pd.values())
    common = sorted(set(ps) & set(pd))
    assert [ns for _, ns in common][:4] == [0, 50 * MS, 100 * MS, 150 * MS]
    same = [k for k in common if np.array_equal(ps[k][1].payload, pd[k][1].payload)]
    print(f"cad_backhoe: deferred depth equal to sync in {len(same)} of {len(common)}")
    assert len(same) == len(common)
    d = ps[common[-1]][1].payload
    c = compare(d, geo)
    print(f"cad_backhoe ego: {c}")
    assert c["nan"] == 0 and c["terrain_px"] > 0.2 * d.size
    assert c["match"] > 0.5 and c["behind"] < 0.02
