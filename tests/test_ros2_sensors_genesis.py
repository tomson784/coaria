"""SIM bridge cameras and reset on the Genesis wheel loader: cad_wl (public), CPU
physics, ego camera rendered by the async render worker process.

Runs in the coaria:ros2-mio image, best with the WSL GPU overlay (scripts/ros2_machine_io.sh
--wsl-gpu test-genesis tests/test_ros2_sensors_genesis.py); without it the render worker uses
llvmpipe (CPU) and the realtime smoke test may fall below its bound. Minutes (scene builds).
Measured values are printed (-s)."""
import time

import pytest

np = pytest.importorskip("numpy")

try:  # marker skip, not a module-level skip (launch_testing plugin, see test_ros2_genesis.py)
    import genesis  # noqa: F401
    import rclpy  # noqa: F401
    from coaria_io_msgs.msg import SensorFrameInfo  # noqa: F401
    from coaria_msgs.srv import Reset  # noqa: F401
    from test_ros2_sensors import Client, counts, ns_of, wait_for

    from coaria.adapters.ros2 import sensor_convert as sc
    from coaria.adapters.ros2.bridge import SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

from coaria.adapters.ros2.backend import make_backend
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"ROS 2 / Genesis missing: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
RES = (160, 96)
N_STEPS = 10  # lockstep steps of 5 ticks (50 ms)
TICK = 10_000_000


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


def lever(k: int) -> dict[str, float]:
    return {"accelerator": 0.4, "service_brake": 0.0, "boom_lever": 0.6 if k < 5 else -0.4,
            "bucket_lever": 0.5, "steering": 0.3}


def test_lockstep_images_equal_direct_path_and_reset_with_worker():
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", scenario="pile",
                       cameras=("ego",), camera_res=RES, status_period_s=0.5)
    ros: dict[int, np.ndarray] = {}
    with SimBridge(cfg) as br:
        cl = Client(lockstep=True)
        try:
            wait_for(lambda: cl.node.count_publishers(sc.camera_topic("/wheel_loader", "ego",
                                                                      "image_raw")) >= 1,
                     30.0, "image publisher")
            time.sleep(0.5)
            fb = cl.wait_fb()
            epoch = fb.epoch
            # 50 ticks. async: a frame comes back one render after its camera tick, at the
            # latest at the next camera tick (explicit wait), so after 50 ticks the frames of
            # 0, 50, ..., 400 ms are out for sure; 500 ms only if the worker was done by the
            # end of the last step
            for k in range(N_STEPS):
                r = cl.step(5, cl.cmd(k, fb, **lever(k)))
                assert r.success, r.message
                fb = r.feedback
            sync = cl.wait_sync(lambda s: s.stamp_ns == 500_000_000, 30.0)
            n = counts(sync)["camera_ego"]
            assert n in (10, 11)
            wait_for(lambda: len(cl.img["ego"]) == n, 30.0, f"{n} images")
            for m in cl.img["ego"]:
                ros[ns_of(m.header.stamp)] = sc.image_array(m).copy()
            assert sorted(ros) == [k * 50_000_000 for k in range(n)]
            assert [m.sequence for m in cl.meta["ego"]] == list(range(n))
            stats = br.camera_stats()
            print("lockstep camera stats", stats)
            assert stats["camera_queue_overflow"] == 0 and stats["camera_drain_dropped"] == 0
            assert stats["render_skipped"] == 0
            # static mount of the ego camera (rear_body -> camera_ego_optical)
            ext = br.backend.camera_extrinsics()["ego"]
            print("ego extrinsic (rear_body)", np.round(ext["T"], 3).tolist())
            assert ext["parent"] == "rear_body" and 2.0 < ext["T"][2][3] < 4.5
            # reset with the worker running: the frame of the last camera tick (500 ms, still
            # being rendered when the steps ended) is published first, in the old epoch (no
            # loss); then the reset renders the start pose again
            r = cl.reset(seed=0)
            assert r.success, r.message
            assert r.epoch == epoch + 1 and r.feedback.stamp_ns == 0
            wait_for(lambda: len(cl.meta["ego"]) == N_STEPS + 2, 30.0, "tail + reset frame")
            old = [(x.epoch, x.sequence, x.stamp_ns) for x in cl.meta["ego"][:N_STEPS + 1]]
            assert old == [(epoch, k, k * 50_000_000) for k in range(N_STEPS + 1)]
            for m in cl.img["ego"][n:N_STEPS + 1]:
                ros[ns_of(m.header.stamp)] = sc.image_array(m).copy()
            assert br.camera_stats()["camera_reset_dropped"] == 0
            n = N_STEPS + 1
            m = cl.meta["ego"][-1]
            assert (m.epoch, m.sequence, m.stamp_ns) == (r.epoch, 0, 0)
            img0 = sc.image_array(cl.img["ego"][-1])
            assert np.array_equal(img0, ros[0])  # same start state, same image
            r2 = cl.step(10)
            assert r2.success and r2.feedback.epoch == r.epoch
            wait_for(lambda: len(cl.meta["ego"]) >= n + 2, 30.0, "frames after the reset")
            assert all(x.epoch == r.epoch for x in cl.meta["ego"][n:])
        finally:
            cl.close()
    # direct path: same backend options, same commands, every frame drained
    be = make_backend("genesis", TICK, scenario="pile", cameras=("ego",), camera_res=RES,
                      render_wait=True)
    be.enable_frame_drain(64)
    be.connect()
    try:
        obs = be.observe()
        direct = {}
        for k in range(N_STEPS):
            st = obs.machine.stamp
            be.send_command(S.command(st, st.ns + 1_000_000_000, k, **lever(k)))
            obs = be.step(5)
        assert be.flush_render() == 1  # the 500 ms frame, still being rendered
        for f, _ in be.drain_frames():
            direct[f.stamp.ns] = f.payload
    finally:
        be.disconnect()
    common = sorted(set(direct) & set(ros))
    assert common == [k * 50_000_000 for k in range(N_STEPS + 1)]
    same = [t for t in common if np.array_equal(ros[t], direct[t])]
    print("pixel-equal frames", len(same), "of", len(common))
    assert len(same) == len(common)


def test_realtime_smoke_rtf_and_camera_rate():
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, backend="genesis", scenario="flat",
                       cameras=("ego",), camera_res=(640, 360), status_period_s=0.5)
    with SimBridge(cfg) as br:
        cl = Client(lockstep=False)
        try:
            fb0 = cl.wait_fb()
            wait_for(lambda: len(cl.meta["ego"]) >= 2, 30.0, "first frames")
            n0, w0, s0 = len(cl.meta["ego"]), time.monotonic(), cl.latest().stamp_ns
            time.sleep(5.0)
            n1, w1, s1 = len(cl.meta["ego"]), time.monotonic(), cl.latest().stamp_ns
            rtf = (s1 - s0) / 1e9 / (w1 - w0)
            hz = (n1 - n0) / (w1 - w0)
            st, cs = br.stats(), br.camera_stats()
            print(f"realtime rtf={rtf:.3f} camera_rx_hz={hz:.1f} overruns={st['overruns']} "
                  f"ticks={st['ticks']} camera={cs}")
            assert fb0.epoch >= 1
            assert rtf > 0.9
            assert hz > 5.0  # loose: the measured rate is reported, not asserted at 20 Hz
            assert cs["render_skipped"] is not None
            seqs = [m.sequence for m in cl.meta["ego"]]
            assert seqs == sorted(seqs)
        finally:
            cl.close()


def test_lockstep_depth_headers_geometry_and_direct_path():
    """Depth of the ego camera through the async render worker, lockstep, cad_wl on
    flat ground at rest: one 32FC1 image per colour image with the same header (stamp,
    frame_id), camera_info and frame_info; the terrain pixels match a ray cast of the T0
    height field from the camera pose (test-side geometry), nothing behind the terrain; the
    same depth as the direct path at the same stamps."""
    from depth_geometry import compare, terrain_depth
    from test_ros2_sensors import KEEP_ALL
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", scenario="flat",
                       cameras=("ego",), depth_cameras=("ego",), camera_res=RES,
                       status_period_s=0.5)
    ros = {}
    with SimBridge(cfg) as br:
        cl = Client(lockstep=True)
        dep = []
        cl.node.create_subscription(_image_type(),
                                    sc.camera_topic("/wheel_loader", "ego", "depth"),
                                    lambda m: cl._add(dep, m), KEEP_ALL)
        try:
            wait_for(lambda: br._cam.depth["ego"].get_subscription_count() >= 1
                     and cl.node.count_publishers(sc.camera_topic("/wheel_loader", "ego",
                                                                  "image_raw")) >= 1,
                     30.0, "depth / image match")
            time.sleep(0.5)
            for _ in range(N_STEPS):
                r = cl.step(5)
                assert r.success, r.message
            sync = cl.wait_sync(lambda s: s.stamp_ns == 500_000_000, 30.0)
            n = counts(sync)["camera_ego"]
            assert n in (10, 11)
            wait_for(lambda: len(dep) == n and len(cl.img["ego"]) == n
                     and len(cl.info["ego"]) == n and len(cl.meta["ego"]) == n, 30.0,
                     f"{n} depth images")
            for d, im, ci, fi in zip(dep, cl.img["ego"], cl.info["ego"], cl.meta["ego"],
                                     strict=True):
                assert d.header == im.header == ci.header == fi.header
                assert (d.encoding, d.width, d.height) == ("32FC1", *RES)
                ros[ns_of(d.header.stamp)] = sc.depth_array(d)
            assert sorted(ros) == [k * 50_000_000 for k in range(n)]
            st = br.camera_stats()
            print("lockstep depth camera stats", st)
            assert st["depth_published"] == n and st["depth_missing"] == 0
            assert st["depth_orphaned"] == 0 and st["camera_drain_dropped"] == 0
            # geometry: machine at rest (no command), camera pose and terrain from the
            # simulator (test-side check only; never published)
            be = br.inner
            pos, look, up = be._camera_poses()["ego"]
            K = br.camera_info["ego"]["K"]
            exp = terrain_depth(pos, look, up, K, RES, be.terrain)
            last = ros[max(ros)]
            c = compare(last, exp)
            fin = np.isfinite(last)
            print(f"cad_wl ego depth vs terrain ray cast: {c}; finite {fin.mean():.3f}, "
                  f"range {float(last[fin].min()):.2f}..{float(last[fin].max()):.2f} m")
            assert c["nan"] == 0 and c["terrain_px"] > 0.2 * last.size
            assert c["match"] > 0.5 and c["behind"] < 0.02
            # image centre (may show the bucket: printed, not asserted)
            print("centre depth", float(last[RES[1] // 2, RES[0] // 2]),
                  "terrain", float(exp[RES[1] // 2, RES[0] // 2]))
        finally:
            cl.close()
    be = make_backend("genesis", TICK, scenario="flat", cameras=("ego",), camera_res=RES,
                      render_wait=True, depth_cameras=("ego",))
    be.enable_frame_drain(64)
    be.connect()
    try:
        for _ in range(N_STEPS):
            be.step(5)
        be.flush_render()
        direct = {f.stamp.ns: f.payload for f, _ in be.drain_frames() if f.encoding == "32FC1"}
    finally:
        be.disconnect()
    common = sorted(set(direct) & set(ros))
    assert len(common) >= 10
    same = [t for t in common if np.array_equal(ros[t], direct[t])]
    print("depth equal to the direct path", len(same), "of", len(common))
    assert len(same) == len(common)


def _image_type():
    from sensor_msgs.msg import Image
    return Image
