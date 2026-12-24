"""SIM bridge sensors of the site machines: cad_backhoe with the ego camera
(bridge render_mode "auto" = the site's "deferred" read-back in lockstep, as here; "split"
in realtime and forced) and the roof LiDAR, kinematic
and physical; a kinematic site machine with LiDAR only (no Genesis scene). Lockstep, sample
skid-steer converter, end to end through ROS: images, clouds, sync markers,
joint_states, /clock, /tf_static and the reset service.

Runs in the coaria:ros2-mio image (scripts/ros2_machine_io.sh test-genesis
tests/test_ros2_site_sensors_genesis.py); needs assets/models (public CAD models). Without the
WSL GPU overlay the cameras render with llvmpipe (CPU). Minutes. Measured values are printed."""
import time

import pytest

np = pytest.importorskip("numpy")

from test_ros2_lidar_genesis import (
    MISSING,
    NS,
    SCAN_NS,
    GenesisClient,
    check_cloud_msg,
    counts,
    ns_of,
    ready,
    tf_by_child,
    wait_for,
)

if not MISSING:
    from coaria.adapters.ros2 import sensor_convert as sc
    from coaria.adapters.ros2.bridge import SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"ROS 2 / Genesis missing: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
RES = (160, 96)
CAM_NS = 50_000_000  # 20 Hz
BACKHOE_JOINTS = ["swing_joint", "boom_joint", "arm_joint", "bucket_joint"]


def _available(model) -> bool:
    from coaria.robots.cad_models import CAD_MODELS
    return CAD_MODELS[model].available()


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)
    monkeypatch.delenv("COARIA_EVAL_GT", raising=False)


def drive(cl, br, fb, steps, ticks, seq0=0, speed=0.3):
    """`steps` lockstep steps of `ticks` with a skid-steer command in each request."""
    from coaria_msgs.srv import Step

    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.core.contracts import ClockDomain, Stamp
    for k in range(steps):
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
        cmd = br.schema.command(st, st.ns + 500_000_000, seq0 + k + 1, vehicle_speed=speed)
        req = Step.Request(ticks=ticks)
        req.with_command, req.command = True, command_to_msg(cmd)
        r = cl.call(cl.step_cli, req)
        assert r.success, r.message
        fb = r.feedback
    return fb


@pytest.mark.skipif(not MISSING and not _available("cad_backhoe"),
                    reason="assets/models (cad_backhoe) absent")
@pytest.mark.parametrize("motion,render_mode", [("kinematic", "auto"),
                                                 ("dynamic", "auto"),
                                                 ("kinematic", "split"),
                                                 ("dynamic", "split")])
def test_backhoe_camera_lidar_joint_states_tf_and_reset(motion, render_mode):
    # render_mode "split": the same stamps and counts below (the 1.0 s
    # frame is read back at tick 104, after the last request: it comes in the reset's tail)
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_backhoe",
                       joint_converter="sample_skid_drive", site_motion=motion,
                       cameras=("ego",), camera_res=RES, render_mode=render_mode,
                       lidars=("roof",), publish_tf_static=True, status_period_s=0.5)
    t_conn = time.perf_counter()
    with SimBridge(cfg) as br:
        print(f"\ncad_backhoe {motion} {render_mode}: bridge up in "
              f"{time.perf_counter() - t_conn:.1f} s")
        assert br.backend.sim.cfg.render_mode == {"auto": "deferred",
                                                   "split": "split"}[render_mode]
        cl = GenesisClient(lockstep=True, cams=("ego",))
        try:
            ready(cl, sc.lidar_topic(NS, "roof"))
            ready(cl, sc.camera_topic(NS, "ego", "image_raw"))
            tf = tf_by_child(cl)
            assert set(tf) == {"camera_ego_optical", "lidar_roof"}
            assert tf["camera_ego_optical"].header.frame_id == "swing_link"
            assert tf["lidar_roof"].header.frame_id == "swing_link"
            lt = tf["lidar_roof"].transform.translation
            assert (lt.x, lt.y, lt.z) == pytest.approx((0.35, 0.40, 1.94), abs=1e-6)
            r = cl.step(1)
            assert r.success, r.message
            fb = r.feedback
            epoch = fb.epoch
            t0 = time.perf_counter()
            fb = drive(cl, br, fb, 20, 5)  # 1.01 s
            wall = time.perf_counter() - t0
            assert fb.stamp_ns == 1_010_000_000
            sync = cl.wait_sync(lambda s: s.epoch == epoch and s.stamp_ns == fb.stamp_ns)
            c = counts(sync)
            print(f"cad_backhoe {motion}: 100 ticks in {wall:.2f} s wall; sync {c}; "
                  f"camera {br.camera_stats()}; lidar {br.lidar_stats()}")
            # deferred: the frame of the last camera tick (1.0 s) is read at the next one;
            # t = 0 (reset frame) .. 0.95 s for sure
            assert c["camera_ego"] in (20, 21)
            assert c["lidar_roof"] == 10  # lockstep scans inline
            wait_for(lambda: len(cl.img["ego"]) == c["camera_ego"]
                     and len(cl.imetas()) == c["camera_ego"], 60.0, "images")
            wait_for(lambda: len(cl.clouds()) == c["lidar_roof"], 60.0, "clouds")
            assert [ns_of(m.header.stamp) for m in cl.img["ego"]] == [
                k * CAM_NS for k in range(c["camera_ego"])]
            assert cl.imetas() == [(epoch, k * CAM_NS, k) for k in range(c["camera_ego"])]
            assert cl.cmetas() == [(epoch, (k + 1) * SCAN_NS, k)
                                   for k in range(c["lidar_roof"])]
            im = cl.img["ego"][-1]
            assert (im.width, im.height, im.encoding) == (*RES, "rgb8")
            assert im.header.frame_id == "camera_ego_optical"
            px = sc.image_array(im)
            assert px.std() > 1.0  # not a blank image
            assert cl.info["ego"][-1].header == im.header
            for m in cl.clouds():
                pts, _ = check_cloud_msg(m, "lidar_roof")
                # the LiDAR (2.3 m above the machine base) sees mostly ground below it
                assert np.median(pts[:, 2]) < -0.5 and m.width > 1000
            print(f"points/cloud {[m.width for m in cl.clouds()]}, median z "
                  f"{[round(float(np.median(sc.pointcloud2_points(m)[0][:, 2])), 3) for m in cl.clouds()]}")
            # joint_states: the 4 work joints (URDF names), position and velocity
            wait_for(lambda: cl.js, 30.0, "joint_states")
            js = cl.js[-1]
            assert list(js.name) == BACKHOE_JOINTS
            assert len(js.position) == 4 and len(js.velocity) == 4
            assert all(np.isfinite(js.position)) and all(np.isfinite(js.velocity))
            st = br.camera_stats()
            assert st["camera_queue_overflow"] == 0 and st["camera_drain_dropped"] == 0
            ls = br.lidar_stats()
            assert ls["lidar_drain_dropped"] == 0 and ls["lidar_queue_overflow"] == 0
            # reset: the old epoch's tail first (deferred 1.0 s frame; no running scan: lockstep
            # scans inline), then the
            # new epoch's t = 0 frame; /clock back to 0
            n_img_before, n_cl_before = len(cl.img["ego"]), len(cl.clouds())
            with cl.lock:
                n_clock = len(cl.clock)
            rr = cl.reset(seed=0)
            assert rr.success, rr.message
            e1 = rr.epoch
            assert e1 == epoch + 1 and rr.feedback.stamp_ns == 0
            wait_for(lambda: any(ns_of(m.clock) == 0 for m in cl.clock[n_clock:]), 30.0,
                     "/clock 0")
            cl.wait_sync(lambda s: s.epoch == e1)
            with cl.lock:
                old = [counts(s) for s in cl.syncs if s.epoch == epoch]
            old_img = max(x["camera_ego"] for x in old)
            old_lid = max(x["lidar_roof"] for x in old)
            print(f"old epoch totals: images {old_img}, clouds {old_lid} (before the reset "
                  f"call {n_img_before} / {n_cl_before}); tails camera "
                  f"{br.camera_tail_published} lidar {br.lidar_tail_published}")
            assert old_img == 21 and old_lid == 10  # the 1.0 s frame and scan are not lost
            assert br.lidar_tail_published == 0
            # reset frame of the new epoch (t = 0)
            wait_for(lambda: len(cl.imetas()) == old_img + 1, 60.0, "reset frame")
            assert cl.imetas()[-1] == (e1, 0, 0)
            assert cl.imetas()[:old_img] == [(epoch, k * CAM_NS, k) for k in range(old_img)]
            wait_for(lambda: len(cl.cmetas()) == old_lid, 30.0, "old-epoch clouds")
            fb = rr.feedback
            fb = drive(cl, br, fb, 4, 6, seq0=1000)  # 0.24 s
            sync = cl.wait_sync(lambda s: s.epoch == e1 and s.stamp_ns == 240_000_000)
            c1 = counts(sync)
            print(f"new epoch sync at 0.24 s: {c1}")
            # 0.1, 0.2 s (inline scans); no t = 0 scan
            assert c1["camera_ego"] in (4, 5) and c1["lidar_roof"] == 2
            wait_for(lambda: len(cl.imetas()) == old_img + c1["camera_ego"], 60.0,
                     "new-epoch images")
            wait_for(lambda: len(cl.cmetas()) == old_lid + c1["lidar_roof"], 60.0,
                     "new-epoch clouds")
            assert cl.imetas()[old_img:] == [(e1, k * CAM_NS, k)
                                            for k in range(c1["camera_ego"])]
            assert cl.cmetas()[old_lid:] == [(e1, (k + 1) * SCAN_NS, k)
                                             for k in range(c1["lidar_roof"])]
            with cl.lock:
                clocks = [ns_of(m.clock) for m in cl.clock[n_clock:]]
            i0 = clocks.index(0)
            assert clocks[i0:] == sorted(clocks[i0:]) and clocks[-1] == 240_000_000
            assert br.camera_stats()["camera_stale_dropped"] == 0
            assert br.lidar_stats()["lidar_stale_dropped"] == 0
            assert br.rejected == 0 and br.failed is None
        finally:
            cl.close()


@pytest.mark.skipif(not MISSING and not _available("cad_backhoe"),
                    reason="assets/models (cad_backhoe) absent")
def test_backhoe_split_camera_every_tick_lockstep_reset():
    """render_mode "split" with camera_hz = physics_hz (100 Hz) in lockstep: the bridge's flush
    before the reset finds a frame drawn but not read and another synced; both are published
    in the old epoch (read back, taken, drawn, read back), then the new epoch's t = 0 frame."""
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_backhoe",
                       joint_converter="sample_skid_drive", cameras=("ego",), camera_res=RES,
                       render_mode="split", camera_hz=100, status_period_s=0.5)
    with SimBridge(cfg) as br:
        cl = GenesisClient(lockstep=True, cams=("ego",))
        try:
            ready(cl, sc.camera_topic(NS, "ego", "image_raw"))
            r = cl.step(1)
            assert r.success, r.message
            epoch = r.feedback.epoch
            fb = drive(cl, br, r.feedback, 4, 1)  # tick 5: drawn 4, synced 5
            assert fb.stamp_ns == 50_000_000
            rr = cl.reset(seed=0)
            assert rr.success, rr.message
            assert rr.epoch == epoch + 1 and br.failed is None
            wait_for(lambda: len(cl.imetas()) == 7, 60.0, "old epoch + reset frame")
            assert cl.imetas() == [(epoch, k * 10_000_000, k) for k in range(6)] + [
                (epoch + 1, 0, 0)]
            assert br.camera_stats()["camera_drain_dropped"] == 0
        finally:
            cl.close()


@pytest.mark.parametrize("model", ["cad_dozer", "cad_truck"])
def test_kinematic_site_lidar_only_without_genesis_scene(model):
    if not _available(model):
        pytest.skip(f"assets/models ({model}) absent")
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model=model,
                       joint_converter="sample_skid_drive" if model == "cad_dozer" else
                       "identity", site_motion="kinematic", lidars=("roof",),
                       publish_tf_static=True, status_period_s=0.5)
    t_conn = time.perf_counter()
    with SimBridge(cfg) as br:
        print(f"\n{model} kinematic lidar-only: bridge up in {time.perf_counter() - t_conn:.1f} s")
        sim = br.backend.sim
        assert not sim.needs_scene and not sim._built
        cl = GenesisClient(lockstep=True)
        try:
            ready(cl, sc.lidar_topic(NS, "roof"))
            tf = tf_by_child(cl)
            assert set(tf) == {"lidar_roof"}
            assert tf["lidar_roof"].header.frame_id == "base_link"
            h = tf["lidar_roof"].transform.translation.z
            epoch = None
            t0 = time.perf_counter()
            for k in (10, 10, 30, 1, 9, 40):
                r = cl.step(k)
                assert r.success, r.message
                epoch = r.feedback.epoch
            wall = time.perf_counter() - t0
            assert r.feedback.stamp_ns == 1_000_000_000
            sync = cl.wait_sync(lambda s: s.epoch == epoch and s.stamp_ns == 1_000_000_000)
            n = counts(sync)["lidar_roof"]
            print(f"{model}: 100 ticks in {wall:.2f} s wall, sync {counts(sync)}, "
                  f"lidar {br.lidar_stats()}")
            assert set(counts(sync)) == {"lidar_roof"} and n == 10  # inline: none running
            wait_for(lambda: len(cl.cmetas()) == n, 30.0, "clouds")
            assert cl.cmetas() == [(epoch, (k + 1) * SCAN_NS, k) for k in range(n)]
            near = []
            for m in cl.clouds():
                pts, _ = check_cloud_msg(m, "lidar_roof")
                near.append(float((np.abs(pts[:, 2] + h) < 0.3).mean()))
            print(f"{model}: h {h:.3f}, points/cloud {[m.width for m in cl.clouds()]}, "
                  f"fraction |z+h|<0.3 {np.round(near, 3)}")
            assert np.median(near) > 0.3  # site terrain has piles: loose
            assert not sim._built  # still no Genesis scene after stepping
            rr = cl.reset(seed=0)
            assert rr.success and rr.epoch == epoch + 1
            cl.wait_sync(lambda s: s.epoch == rr.epoch)
            with cl.lock:
                assert max(counts(s)["lidar_roof"] for s in cl.syncs
                           if s.epoch == epoch) == 10
            n_old = len(cl.cmetas())
            assert n_old == 10
            assert cl.step(20).success
            wait_for(lambda: len(cl.cmetas()) >= n_old + 1, 30.0, "new-epoch clouds")
            assert all(e == rr.epoch for e, _, _ in cl.cmetas()[n_old:])
            assert cl.cmetas()[n_old] == (rr.epoch, SCAN_NS, 0)
        finally:
            cl.close()


@pytest.mark.skipif(not MISSING and not _available("cad_backhoe"),
                    reason="assets/models (cad_backhoe) absent")
def test_backhoe_depth_headers_and_geometry():
    """Depth of the ego camera of the kinematic cad_backhoe (deferred read-back),
    lockstep, at rest: one 32FC1 image per colour image with the same header, camera_info and
    frame_info; the terrain pixels match a ray cast of the T0 height field from the camera pose
    (test-side geometry), nothing behind the terrain."""
    from depth_geometry import compare, terrain_depth
    from sensor_msgs.msg import Image
    from test_ros2_lidar_genesis import KEEP_ALL
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_backhoe",
                       joint_converter="sample_skid_drive", site_motion="kinematic",
                       cameras=("ego",), depth_cameras=("ego",), camera_res=RES,
                       render_mode="auto", status_period_s=0.5)
    with SimBridge(cfg) as br:
        assert br.backend.sim.cfg.render_mode == "deferred"
        cl = GenesisClient(lockstep=True, lidars=(), cams=("ego",))
        dep = []
        cl.node.create_subscription(Image, sc.camera_topic(NS, "ego", "depth"),
                                    lambda m: cl._add(dep, m), KEEP_ALL)
        try:
            ready(cl, sc.camera_topic(NS, "ego", "image_raw"))
            wait_for(lambda: br._cam.depth["ego"].get_subscription_count() >= 1, 30.0,
                     "depth subscription")
            time.sleep(0.5)
            r = cl.step(1)
            assert r.success, r.message
            fb = drive(cl, br, r.feedback, 20, 5, speed=0.0)  # at rest, 1.01 s
            sync = cl.wait_sync(lambda s: s.epoch == fb.epoch and s.stamp_ns == fb.stamp_ns)
            n = counts(sync)["camera_ego"]
            assert n in (20, 21)
            wait_for(lambda: len(dep) == n and len(cl.img["ego"]) == n
                     and len(cl.info["ego"]) == n and len(cl.imetas()) == n, 60.0,
                     f"{n} depth images")
            with cl.lock:
                metas = list(cl.imeta["ego"])
            for d, im, ci, fi in zip(dep, cl.img["ego"], cl.info["ego"], metas, strict=True):
                assert d.header == im.header == ci.header == fi.header
                assert (d.encoding, d.width, d.height) == ("32FC1", *RES)
            assert [ns_of(d.header.stamp) for d in dep] == [k * CAM_NS for k in range(n)]
            st = br.camera_stats()
            print(f"cad_backhoe depth camera stats {st}")
            assert st["depth_published"] == n and st["depth_missing"] == 0
            assert st["depth_orphaned"] == 0
            sim = br.inner.sim  # test-side geometry only (never published)
            pos, look, *up = sim._camera_pose("ego")
            exp = terrain_depth(pos, look, up[0] if up else (0.0, 0.0, 1.0),
                                br.camera_info["ego"]["K"], RES, sim._display_terrain())
            last = sc.depth_array(dep[-1])
            c = compare(last, exp)
            fin = np.isfinite(last)
            print(f"cad_backhoe ego depth vs terrain ray cast: {c}; finite {fin.mean():.3f}")
            assert c["nan"] == 0 and c["terrain_px"] > 0.2 * last.size
            assert c["match"] > 0.5 and c["behind"] < 0.02
        finally:
            cl.close()


# ---------------------------------------------------------------- site sensor suites
@pytest.mark.parametrize("model,motion", [("cad_dozer", "kinematic"),
                                            ("cad_backhoe", "dynamic")])
def test_site_sensor_suite_over_the_bridge(model, motion):
    """`--sensor-suite <model>_basic/0.1` with the joint converter and no profile: every sensor
    of the suite at its rate (lockstep, sync marker), GNSS within noise of the true antenna
    point at the acquisition stamp, encoders = the joint values (URDF names, as joint_states),
    MachineIoInfo without profile fields, the mounts on /tf_static next to the LiDAR's."""
    if not _available(model):
        pytest.skip(f"assets/models ({model}) absent")
    from test_ros2_lidar_genesis import TF_STATIC_QOS
    from test_ros2_machine_io_bridge import Client
    from tf2_msgs.msg import TFMessage

    from coaria.adapters.ros2.machine_io import convert
    from coaria.machine_io import find_suite, load_suite
    from coaria.machine_io.sensors.geodesy import LocalTangentPlane
    from coaria.machine_io.sensors.models import rotate
    suite_id = f"{model}_basic/0.1"
    suite = load_suite(find_suite(suite_id))
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model=model,
                       joint_converter="sample_skid_drive", site_motion=motion,
                       sensor_suite=suite_id, lidars=("roof",), publish_tf_static=True,
                       status_period_s=0.5)
    t_conn = time.perf_counter()
    with SimBridge(cfg) as br:
        print(f"\n{model} {motion} + {suite_id}: bridge up in "
              f"{time.perf_counter() - t_conn:.1f} s")
        assert br.io_profile is None and br.io_suite.full_id == suite_id
        cl = Client(lockstep=True, suite=suite, raw=br.schema)
        tfs = []
        cl.node.create_subscription(TFMessage, "/tf_static", lambda m: cl._add(tfs, m),
                                    TF_STATIC_QOS)
        try:
            wait_for(lambda: cl.info is not None, 30.0, "machine_io/info")
            info = cl.info
            assert info.profile_id == "" and info.profile_sha256 == "" and info.command_hz == 0
            assert info.suite_id == suite_id and info.suite_sha256 == suite.sha256
            assert list(info.raw_names) == [c.name for c in br.schema.inputs]
            assert list(info.sensor_names) == [s.name for s in suite.sensors]
            wait_for(lambda: tfs, 30.0, "/tf_static")
            time.sleep(0.2)
            assert all(t.header.frame_id != t.child_frame_id for t in tfs[-1].transforms)
            tf = {t.child_frame_id: t.header.frame_id for t in tfs[-1].transforms}
            for s in suite.sensors:
                if s.type == "joint_encoder":
                    continue
                if s.frame_id == s.mount.link:  # track speed in base_link: no self transform
                    assert s.frame_id not in tf or tf[s.frame_id] != s.frame_id
                else:
                    assert tf[s.frame_id] == s.mount.link  # URDF link names
            assert tf["lidar_roof"] in {"base_link", "swing_link"}
            fb = cl.wait(lambda f: True, 30.0)
            epoch = fb.epoch
            truth = {}
            t0 = time.perf_counter()
            for k in range(10):  # 10 x 10 ticks = 1.0 s; GNSS acquisitions at the step ends
                r = cl.step(10, command=cl.raw(k, fb=fb, valid_s=0.5, vehicle_speed=0.3,
                                               yaw_rate=0.1),
                            timeout=120.0)
                assert r.success, r.message
                fb = r.feedback
                truth[fb.stamp_ns] = br.inner.sensor_taps()  # privileged, test only
            wall = time.perf_counter() - t0
            assert fb.stamp_ns == 1_000_000_000
            wait_for(lambda: cl.syncs and cl.syncs[-1].stamp_ns == fb.stamp_ns, 30.0, "sync")
            last = dict(zip(cl.syncs[-1].sensor_names, cl.syncs[-1].published, strict=True))
            print(f"{model} {motion}: 100 ticks in {wall:.2f} s wall; sync {last}")
            for s in suite.sensors:
                per = 100 // s.rate_hz
                want = (100 - s.latency_ns // 10_000_000) // per
                assert last[s.name] == want, (s.name, last[s.name], want)
                wait_for(lambda s=s, want=want: len(cl.frames[s.name]) == want, 30.0, s.name)
            assert last["lidar_roof"] == 10
            ltp = LocalTangentPlane(suite.datum)
            errs, enc = [], []
            for s in suite.sensors:
                for m in cl.frames[s.name]:
                    ns = convert.time_to_ns(m.header.stamp)
                    assert ns % (100 // s.rate_hz * 10_000_000) == 0
                    assert m.header.frame_id == s.frame_id
                    tp = truth.get(ns)
                    if tp is None:
                        continue
                    f = convert.msg_to_frame(m, s, epoch)
                    if s.type == "gnss":
                        lk = tp.links[s.mount.link]
                        off = rotate(lk.quat_xyzw, s.mount.xyz)
                        e = ltp.lla_to_enu(*f.payload[:3])
                        err = max(abs(e[i] - lk.pos[i] - off[i]) / s.noise.std[i]
                                  for i in range(3))
                        errs.append(err)
                    elif s.type == "joint_encoder":
                        assert list(m.name) == [s.param("joint")]
                        enc.append(abs(f.payload[0] - tp.joint_q[s.param("joint")]))
            print(f"{model} {motion}: GNSS |err|/std max {max(errs):.2f} (n {len(errs)}), "
                  f"encoder |err| max {max(enc):.5f} rad (n {len(enc)})")
            assert errs and max(errs) < 5.0
            assert enc and max(enc) <= 0.00075 + 1e-9
            wait_for(lambda: any(st.values and any(kv.key == "suite" for kv in st.values)
                                 for st in cl.io_status), 30.0, "machine_io/status")
            vals = {kv.key: kv.value for kv in cl.io_status[-1].values}
            assert vals["suite"] == suite_id and vals["profile"] == ""
            assert vals["sensor_queue_overflow"] == "0"
            assert br.rejected == 0 and br.failed is None
        finally:
            cl.close()


def test_site_sensor_suite_reset_over_the_bridge():
    """Reset service with a site suite (cad_dozer kinematic, `cad_dozer_basic/0.1`, lockstep):
    epoch + 1, the old epoch's sensor_sync counts stay those of its last step (values still in
    the latency queue, e.g. the GNSS fix acquired at the last tick, are dropped, not published
    late), the new epoch's counts restart from 0 and its frames restart on the acquisition grid
    (first stamp = one period, as after connect)."""
    if not _available("cad_dozer"):
        pytest.skip("assets/models (cad_dozer) absent")
    from coaria_msgs.srv import Reset
    from test_ros2_machine_io_bridge import Client

    from coaria.adapters.ros2.machine_io import convert
    from coaria.machine_io import find_suite, load_suite
    suite_id = "cad_dozer_basic/0.1"
    suite = load_suite(find_suite(suite_id))
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_dozer",
                       joint_converter="sample_skid_drive", site_motion="kinematic",
                       sensor_suite=suite_id, status_period_s=0.5)

    def want(s, ticks):  # frames released after `ticks` (acquired at k * period, k >= 1)
        return (ticks - s.latency_ns // 10_000_000) // (100 // s.rate_hz)

    def run(cl, fb, steps, seq0):
        for k in range(steps):
            r = cl.step(10, command=cl.raw(seq0 + k, fb=fb, valid_s=0.5, vehicle_speed=0.3,
                                           yaw_rate=0.1), timeout=120.0)
            assert r.success, r.message
            fb = r.feedback
        return fb

    with SimBridge(cfg) as br:
        cl = Client(lockstep=True, suite=suite, raw=br.schema)
        rcli = cl.node.create_client(Reset, f"{cl.ns}/reset")
        try:
            fb = cl.wait(lambda f: True, 30.0)
            e0 = fb.epoch
            fb = run(cl, fb, 5, 0)  # 0.5 s
            assert fb.stamp_ns == 500_000_000
            wait_for(lambda: cl.syncs and cl.syncs[-1].stamp_ns == fb.stamp_ns, 30.0, "sync")
            for s in suite.sensors:
                wait_for(lambda s=s: len(cl.frames[s.name]) == want(s, 50), 30.0, s.name)
            n_old = {s.name: len(cl.frames[s.name]) for s in suite.sensors}
            assert rcli.wait_for_service(timeout_sec=30.0)
            fut = rcli.call_async(Reset.Request(seed=0))
            wait_for(fut.done, 120.0, "reset response")
            rr = fut.result()
            assert rr.success, rr.message
            e1 = rr.epoch
            assert e1 == e0 + 1 and rr.feedback.stamp_ns == 0 and rr.feedback.epoch == e1
            fb = run(cl, rr.feedback, 3, 1000)  # 0.3 s in the new epoch
            assert fb.epoch == e1 and fb.stamp_ns == 300_000_000
            wait_for(lambda: cl.syncs and cl.syncs[-1].epoch == e1
                     and cl.syncs[-1].stamp_ns == fb.stamp_ns, 30.0, "new-epoch sync")
            with cl.lock:
                syncs = list(cl.syncs)
            old = [dict(zip(m.sensor_names, m.published, strict=True)) for m in syncs
                   if m.epoch == e0]
            new = [dict(zip(m.sensor_names, m.published, strict=True)) for m in syncs
                   if m.epoch == e1]
            print(f"\nreset: old epoch {e0} last sync {old[-1]}; new epoch {e1} syncs "
                  f"{[m.stamp_ns for m in syncs if m.epoch == e1]} last {new[-1]}")
            assert [m.epoch for m in syncs] == sorted(m.epoch for m in syncs)  # no old after new
            for s in suite.sensors:
                assert max(c[s.name] for c in old) == want(s, 50), s.name
                assert new[-1][s.name] == want(s, 30), s.name
                assert all(c[s.name] <= want(s, 30) for c in new), s.name
                wait_for(lambda s=s: len(cl.frames[s.name]) == n_old[s.name] + want(s, 30),
                         30.0, f"new-epoch {s.name}")
                period = 100 // s.rate_hz * 10_000_000
                stamps = [convert.time_to_ns(m.header.stamp)
                          for m in cl.frames[s.name][n_old[s.name]:]]
                assert stamps == [(k + 1) * period for k in range(want(s, 30))], s.name
            time.sleep(0.3)  # nothing of the old epoch arrives late
            assert all(len(cl.frames[s.name]) == n_old[s.name] + want(s, 30)
                       for s in suite.sensors)
            assert br.resets == 1 and br.rejected == 0 and br.failed is None
        finally:
            cl.close()
