"""Camera frame drain of the Genesis wheel loader: every frame of a multi-tick step,
in acquisition order, owned by the caller (sync: detached by a copy; async: poll() copies), the
same pixels in sync and async at the same stamp, intrinsics. Skipped without Genesis."""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig


def _run(mode: str):
    cfg = GenesisWLConfig(model="cad_wl", material="soil", cameras=("ego",), camera_res=(96, 64),
                          render_mode=mode, render_wait=True, scenery=False,
                          control_mode="machine")
    be = GenesisWheelLoaderBackend(cfg)
    be.enable_frame_drain(64)
    be.connect()
    try:
        got = be.drain_frames()  # the connect reset's frame
        alias = None
        if mode == "sync":  # does the renderer hand out the same buffer twice? (informational)
            poses = be._camera_poses()
            a = be.vis.render(poses)["ego"]
            b = be.vis.render(poses)["ego"]
            alias = bool(np.shares_memory(a, b))
        obs = be.step(23)  # camera ticks 5, 10, 15, 20 (observe() keeps only the latest)
        got += be.drain_frames()
        latest = {s.name: s for s in obs.sensors}
        intr = be.camera_intrinsics()
        copy_s = be.drain_copy_s
    finally:
        be.disconnect()
    return got, latest, intr, alias, copy_s


def test_drain_keeps_every_frame_owned_and_equal_in_sync_and_async():
    fs, latest_s, intr, alias, copy_s = _run("sync")
    fa, _, _, _, _ = _run("async")
    print("sync renderer output aliases its previous output:", alias, "copy s:", copy_s)
    ts = [f.stamp.ns for f, _ in fs]
    assert ts == [0, 50_000_000, 100_000_000, 150_000_000, 200_000_000]
    assert {f.stamp.epoch for f, _ in fs} == {1}
    # sync: a drained frame never shares memory with another one or with observe()'s frame
    arrs = [f.payload for f, _ in fs]
    assert not any(np.shares_memory(arrs[i], arrs[j])
                   for i in range(len(arrs)) for j in range(i + 1, len(arrs)))
    assert not np.shares_memory(arrs[-1], latest_s["camera_ego"].payload)
    assert copy_s > 0.0
    # async: one render late; frames up to 150 ms are back for sure after 23 ticks
    ta = [f.stamp.ns for f, _ in fa]
    assert ta[:4] == ts[:4] and ta == sorted(ta)
    for (f1, _), (f2, _) in zip(fs, fa, strict=False):
        assert f1.stamp.ns == f2.stamp.ns and np.array_equal(f1.payload, f2.payload)
    assert all(t > 0 for _, t in fs + fa)  # capture perf_counter recorded
    k = intr["ego"]
    assert k["res"] == (96, 64) and k["frame_id"] == "camera_ego_optical"
    assert k["K"][0, 2] == 48.0 and k["K"][1, 2] == 32.0
