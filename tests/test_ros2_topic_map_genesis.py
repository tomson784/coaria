"""S8: Genesis cad_wl (public CAD wheel loader), CPU physics, two LiDARs (roof, rear)
and the cad_wl_multi_sensor suite under the opt-in topic remap table wl_example_names, end to end
through ROS.

Runs in the coaria:ros2-mio image (scripts/ros2_machine_io.sh test-genesis
tests/test_ros2_topic_map_genesis.py). One scene build (about a minute). Measured values are
printed (-s)."""
import threading
import time

import pytest

np = pytest.importorskip("numpy")

try:  # marker skip, not a module-level skip (launch_testing plugin, see test_ros2_genesis.py)
    import genesis  # noqa: F401
    import rclpy
    from coaria_io_msgs.msg import SensorFrameInfo, SensorSync
    from coaria_msgs.srv import Step
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import NavSatFix, PointCloud2
    from tf2_msgs.msg import TFMessage

    from coaria.adapters.ros2 import sensor_convert as sc
    from coaria.adapters.ros2.bridge import SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

from ros2_first_call import step_ready

from coaria.robots.lidar_mounts import LIDAR_MOUNTS


def node_missing(e: Exception) -> bool:
    """NodeNameNonExistentError lives in a private rclpy module (rclpy._rclpy_pybind11):
    matched by class name and message instead of imported (tests/test_ros2_topic_map.py)."""
    msg = str(e).lower()
    return (type(e).__name__ == "NodeNameNonExistentError"
            or any(k in msg for k in ("nonexistent", "non-existent", "non_existent", "not found")))

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"ROS 2 / Genesis missing: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
SCAN_NS = 100_000_000  # 10 Hz
KEEP_ALL = (QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE) if not MISSING else None)
TF_STATIC_QOS = (QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL) if not MISSING else None)
LIDAR = {"top_lidar": ("/wl/top_lidar/cloud", "roof"),
         "back_lidar": ("/wl/back_lidar/cloud", "rear")}
GNSS = ("/wl/gps/antenna1/navsat", "/wl/gps/antenna2/navsat")
BASE_H = 0.8  # cad_wl: the base link (rear-axle centre) above rear_body (ground point)


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)
    monkeypatch.delenv("COARIA_EVAL_GT", raising=False)


def wait_for(pred, timeout=10.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.005)
    raise AssertionError(f"timeout waiting for {what}")


def ns_of(t) -> int:
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


def test_cad_wl_two_lidars_under_example_names():
    cfg = BridgeConfig(machine="wl", mode=BridgeMode.LOCKSTEP, backend="genesis",
                       model="cad_wl", scenario="flat", machine_io_profile="cad_wl_canonical",
                       sensor_suite="cad_wl_multi_sensor/0.1", lidars=("roof", "rear"),
                       publish_tf_static=True, topic_map="wl_example_names")
    t_build = time.perf_counter()
    with SimBridge(cfg) as br:
        build_s = time.perf_counter() - t_build
        ctx = Context()
        rclpy.init(context=ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        n = Node("coaria_topic_map_genesis_client", context=ctx)
        lock = threading.Lock()
        got = {k: [] for k in (*LIDAR, *GNSS, "meta_top_lidar", "meta_back_lidar", "sync", "tf")}

        def add(k):
            def cb(m):
                with lock:
                    got[k].append(m)
            return cb
        for k, (topic, _) in LIDAR.items():
            n.create_subscription(PointCloud2, topic, add(k), KEEP_ALL)
            n.create_subscription(SensorFrameInfo, f"/wl/{k}/meta",
                                  add(f"meta_{k}"), KEEP_ALL)
        for topic in GNSS:
            n.create_subscription(NavSatFix, topic, add(topic), KEEP_ALL)
        n.create_subscription(SensorSync, "/wl/machine_io/sensor_sync", add("sync"), KEEP_ALL)
        n.create_subscription(TFMessage, "/tf_static", add("tf"), TF_STATIC_QOS)
        step_cli = n.create_client(Step, "/wl/step")
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(n)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        try:
            pubs = {}

            def graph():
                try:
                    pubs.update(n.get_publisher_names_and_types_by_node("coaria_sim_bridge_wl",
                                                                        "/"))
                except Exception as e:  # not discovered yet (node_missing)
                    if node_missing(e):
                        return False
                    raise
                return all(t in pubs for t, _ in LIDAR.values())
            wait_for(graph, 20.0, "remapped LiDAR publishers")
            assert not [t for t in pubs if t.startswith("/wl/sensors/lidar/")]
            for k, (topic, _) in LIDAR.items():
                wait_for(lambda topic=topic: n.count_publishers(topic) >= 1, 10.0, topic)

            def step(ticks):
                assert step_ready(step_cli, 30.0)
                fut = step_cli.call_async(Step.Request(ticks=ticks))
                wait_for(fut.done, 120.0, "step")
                r = fut.result()
                assert r.success, r.message
                return r.feedback
            t0 = time.perf_counter()
            fb = step(1)
            for _ in range(10):
                fb = step(10)
            wall = time.perf_counter() - t0
            assert fb.stamp_ns == 101 * 10_000_000
            wait_for(lambda: got["sync"] and got["sync"][-1].stamp_ns == fb.stamp_ns, 10.0,
                     "sync")
            last = dict(zip(got["sync"][-1].sensor_names, got["sync"][-1].published,
                            strict=True))
            assert last["lidar_roof"] == last["lidar_rear"] == 10
            want = [k * SCAN_NS for k in range(1, 11)]
            ext = br.backend.lidar_extrinsics()
            for k, (topic, mount) in LIDAR.items():
                wait_for(lambda k=k: len(got[k]) >= 10 and len(got[f"meta_{k}"]) >= 10, 30.0,
                         topic)
                clouds = got[k]
                assert len(clouds) == 10
                # acquisition stamps (the scan's tick), COARIA frame names (not remapped)
                assert [ns_of(m.header.stamp) for m in clouds] == want, k
                assert {m.header.frame_id for m in clouds} == {f"lidar_{mount}"}
                assert [ns_of(m.header.stamp) for m in got[f"meta_{k}"]] == want
                h = float(ext[mount]["T"][2][3])  # LiDAR above the rear_body ground point
                assert h == pytest.approx(LIDAR_MOUNTS["cad_wl"][mount].xyz[2] + BASE_H,
                                          abs=0.05)
                pts, _ = sc.pointcloud2_points(clouds[0])
                near = np.abs(pts[:, 2] + h) < 0.15  # flat ground at z = -h
                print(f"cad_wl {k} ({topic}, lidar_{mount}): h {h:.3f}, points/cloud "
                      f"{[m.width for m in clouds]}, first cloud median z "
                      f"{np.median(pts[:, 2]):.3f}, |z+h|<0.15 {near.mean():.3f}")
                assert len(pts) > 1000 and near.mean() > 0.8
            assert got["top_lidar"][0].data != got["back_lidar"][0].data
            for topic in GNSS:  # the suite's GNSS under the example names
                wait_for(lambda topic=topic: len(got[topic]) >= 9, 10.0, topic)
                assert all(ns_of(m.header.stamp) % SCAN_NS == 0 for m in got[topic])
            wait_for(lambda: got["tf"], 10.0, "/tf_static")
            tf = {t.child_frame_id: t for t in got["tf"][-1].transforms}
            rear = tf["lidar_rear"]
            assert rear.header.frame_id == "rear_body"
            assert rear.transform.translation.x == pytest.approx(-1.9, abs=1e-6)
            assert rear.transform.translation.z == pytest.approx(1.25 + BASE_H, abs=0.05)
            assert {"lidar_roof", "imu_front_link", "imu_cab_link"} <= set(tf)
            print(f"MEASURED cad_wl remap genesis: build {build_s:.1f} s, 101 ticks in "
                  f"{wall:.2f} s wall (1 run, not a benchmark), sync {last}")
        finally:
            ex.shutdown(timeout_sec=2.0)
            th.join(timeout=5.0)
            n.destroy_node()
            rclpy.shutdown(context=ctx)
