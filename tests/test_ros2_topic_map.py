"""S8: the SIM bridge with the opt-in topic remap table wl_example_names (Mock backend), through
ROS: graph names, types and message flow under the example (provisional) names.

Runs in the coaria:ros2-mio container (scripts/ros2_machine_io.sh test tests/test_ros2_topic_map.py);
skipped where rclpy, coaria_msgs (with srv/Reset) or coaria_io_msgs is not importable."""
import threading
import time

import pytest

try:  # marker skip, not a module-level skip (see tests/test_ros2_machine_io_bridge.py)
    import rclpy
    from coaria_io_msgs.msg import MachineIoInfo, SensorFrameInfo, SensorSync
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Reset, Step  # noqa: F401
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, NavSatFix, PointCloud2
    from tf2_msgs.msg import TFMessage

    from coaria.adapters.ros2 import bridge as bridge_mod
    from coaria.adapters.ros2.bridge import FEEDBACK_QOS, INFO_QOS, SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    from coaria.adapters.ros2.machine_io import convert
    from coaria.adapters.ros2.topic_map import load_topic_map, published_topics
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

from ros2_first_call import step_ready

from coaria.machine_io import load_bound


def node_missing(e: Exception) -> bool:
    """The graph query for a node not (yet) discovered: rclpy raises NodeNameNonExistentError
    (private module rclpy._rclpy_pybind11; matched by class name and message so a moved class
    neither skips this module nor breaks the test)."""
    msg = str(e).lower()
    return (type(e).__name__ == "NodeNameNonExistentError"
            or any(k in msg for k in ("nonexistent", "non-existent", "non_existent", "not found")))

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs with Reset + "
                                f"coaria_io_msgs) not available: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
NODE = "coaria_sim_bridge_wl"
KEEP_ALL = (QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE) if not MISSING else None)
TF_STATIC_QOS = (QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL) if not MISSING else None)
MSG = ({"sensor_msgs/msg/NavSatFix": NavSatFix, "sensor_msgs/msg/Imu": Imu,
        "sensor_msgs/msg/JointState": JointState, "sensor_msgs/msg/Image": Image,
        "sensor_msgs/msg/CameraInfo": CameraInfo, "sensor_msgs/msg/PointCloud2": PointCloud2,
        "coaria_io_msgs/msg/SensorFrameInfo": SensorFrameInfo} if not MISSING else {})


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)
    monkeypatch.delenv("COARIA_EVAL_GT", raising=False)


def wait_for(pred, timeout=5.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.005)
    raise AssertionError(f"timeout waiting for {what}")


def ns_of(t) -> int:
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


def cfg(**kw):
    tm = load_topic_map("wl_example_names")
    d = {"machine": "wl", "mode": BridgeMode.LOCKSTEP, "machine_io_profile": "cad_wl_canonical",
         "sensor_suite": tm.intended["sensor_suite"], "cameras": tuple(tm.intended["cameras"]),
         "lidars": tuple(tm.intended["lidars"]), "camera_res": (64, 36),
         "publish_tf_static": True, "topic_map": "wl_example_names"}
    d.update(kw)
    return BridgeConfig(**d)


class Client:
    """Subscribes to every remap TARGET (KEEP_ALL), the sync marker, feedback and /tf_static."""

    def __init__(self, tm, subscribe=True):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node("coaria_topic_map_test_client", context=self.ctx)
        self.lock = threading.Lock()
        self.msgs = {r.target: [] for r in tm.remaps}
        self.fb, self.syncs, self.tf = [], [], []
        self.info = None
        if subscribe:
            for r in tm.remaps:
                n.create_subscription(MSG[r.type], r.target,
                                      lambda m, k=r.target: self._add(self.msgs[k], m), KEEP_ALL)
        n.create_subscription(MachineFeedbackMsg, "/wl/feedback",
                              lambda m: self._add(self.fb, m), FEEDBACK_QOS)
        n.create_subscription(SensorSync, "/wl/machine_io/sensor_sync",
                              lambda m: self._add(self.syncs, m), KEEP_ALL)
        n.create_subscription(TFMessage, "/tf_static", lambda m: self._add(self.tf, m),
                              TF_STATIC_QOS)
        n.create_subscription(MachineIoInfo, "/wl/machine_io/info",
                              lambda m: setattr(self, "info", m), INFO_QOS)
        self.step_cli = n.create_client(Step, "/wl/step")
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _add(self, lst, m):
        with self.lock:
            lst.append(m)

    def bridge_graph(self):
        """(publishers, subscriptions) of the bridge node; empty until it is discovered."""
        try:
            pubs = dict(self.node.get_publisher_names_and_types_by_node(NODE, "/"))
            subs = dict(self.node.get_subscriber_names_and_types_by_node(NODE, "/"))
        except Exception as e:  # see node_missing
            if node_missing(e):
                return {}, {}
            raise
        return pubs, subs

    def step(self, ticks, timeout=10.0):
        assert step_ready(self.step_cli, timeout)
        fut = self.step_cli.call_async(Step.Request(ticks=ticks))
        wait_for(fut.done, timeout, "step response")
        return fut.result()

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def test_remapped_graph_and_message_flow():
    tm = load_topic_map("wl_example_names")
    c = cfg()
    _, suite = load_bound(c.machine_io_profile, c.sensor_suite)
    expected = published_topics(c, suite)
    with SimBridge(c) as br:
        assert len(br.topic_map_active) == len(tm.remaps) and not br.topic_map_inactive
        cl = Client(tm)
        try:
            def graph_ready():
                pubs, _ = cl.bridge_graph()
                return all(r.target in pubs for r in tm.remaps)
            wait_for(graph_ready, 10.0, "remapped publishers in the graph")
            pubs, subs = cl.bridge_graph()
            for r in tm.remaps:
                assert pubs[r.target] == [r.type], r.target
                assert r.source not in pubs, r.source  # renamed, not duplicated
            # every other topic of the bridge keeps its COARIA name (published_topics agrees
            # with the graph)
            mapped = tm.mapping()
            want = {mapped.get(t, t): ty for t, ty in expected.items()}
            got = {**pubs, **subs}
            for t, ty in want.items():
                assert got.get(t) == [ty], t
            assert set(pubs) | set(subs) <= set(want) | {"/rosout", "/parameter_events"}
            assert subs["/wl/command"] == ["coaria_msgs/msg/MachineCommand"]
            assert not [t for t in got if t.startswith("/coaria_eval")]
            # the latched machine_io/info lists the names in the graph (the targets)
            wait_for(lambda: cl.info is not None, 5.0, "machine_io/info")
            topics = list(cl.info.sensor_topics)
            assert topics and all(t in pubs for t in topics), topics
            assert "/wl/gps/antenna1/navsat" in topics
            assert not [t for t in topics if t.startswith("/wl/sensors/")]
            # messages flow on the new names (lockstep, 1.01 s)
            fb = cl.step(1).feedback
            t0 = fb.stamp_ns - 10_000_000
            for _ in range(10):
                r = cl.step(10)
                assert r.success, r.message
                fb = r.feedback
            wait_for(lambda: cl.syncs and cl.syncs[-1].stamp_ns == fb.stamp_ns, 5.0, "sync")
            last = dict(zip(cl.syncs[-1].sensor_names, cl.syncs[-1].published, strict=True))
            n_of = {"/wl/gps/antenna1/navsat": last["gnss_front"],
                    "/wl/gps/antenna2/navsat": last["gnss_rear"],
                    "/wl/inertial/front_body": last["imu_front"],
                    "/wl/inertial/rear_body": last["imu_rear"],
                    "/wl/inertial/cabin": last["imu_cab"],
                    "/wl/joint_sensors/articulation_angle": last["articulation_encoder"],
                    "/wl/front_camera/image": last["camera_ego"],
                    "/wl/top_lidar/cloud": last["lidar_roof"],
                    "/wl/back_lidar/cloud": last["lidar_rear"]}
            assert n_of["/wl/gps/antenna2/navsat"] == 9 and n_of["/wl/inertial/cabin"] == 101
            assert n_of["/wl/back_lidar/cloud"] == 10
            for topic, n in n_of.items():
                wait_for(lambda topic=topic, n=n: len(cl.msgs[topic]) >= n, 5.0, topic)
                assert len(cl.msgs[topic]) == n, topic
                stamps = [ns_of(m.header.stamp) for m in cl.msgs[topic]]
                assert stamps == sorted(stamps) and stamps[-1] <= fb.stamp_ns, topic
                assert all((t - t0) % 10_000_000 == 0 for t in stamps), topic
            # contents unchanged: COARIA frame ids, acquisition stamps
            assert cl.msgs["/wl/gps/antenna1/navsat"][0].header.frame_id == "gnss_front_link"
            assert cl.msgs["/wl/inertial/cabin"][0].header.frame_id == "imu_cab_link"
            assert list(cl.msgs["/wl/joint_sensors/articulation_angle"][0].name) == ["articulation"]
            fr = {cl.msgs[f"/wl/{k}/cloud"][0].header.frame_id
                  for k in ("top_lidar", "back_lidar")}
            assert fr == {"lidar_roof", "lidar_rear"}
            img = cl.msgs["/wl/front_camera/image"]
            info = cl.msgs["/wl/front_camera/info"]
            wait_for(lambda: len(info) >= len(img), 5.0, "camera_info")
            assert [ns_of(m.header.stamp) for m in info] == [ns_of(m.header.stamp) for m in img]
            # /tf_static: the suite, camera and both LiDAR mounts under COARIA frame names
            wait_for(lambda: cl.tf, 5.0, "/tf_static")
            kids = {t.child_frame_id for t in cl.tf[-1].transforms}
            assert {"gnss_front_link", "imu_front_link", "imu_cab_link", "camera_ego_optical",
                    "lidar_roof", "lidar_rear"} <= kids
            print(f"\nMEASURED topic map: {len(tm.remaps)} remaps active, counts "
                  f"{ {k.removeprefix('/wl/'): v for k, v in n_of.items()} }")
        finally:
            cl.close()


def test_default_keeps_the_coaria_names():
    """Without --topic-map (default) nothing is renamed: the sources are in the graph and no
    target is."""
    tm = load_topic_map("wl_example_names")
    with SimBridge(cfg(topic_map="")) as br:
        assert br.topic_map is None
        cl = Client(tm, subscribe=False)
        try:
            wait_for(lambda: all(r.source in cl.bridge_graph()[0] for r in tm.remaps), 10.0,
                     "COARIA names in the graph")
            pubs, _ = cl.bridge_graph()
            assert not {r.target for r in tm.remaps} & set(pubs)
            wait_for(lambda: cl.info is not None, 5.0, "machine_io/info")
            assert list(cl.info.sensor_topics) and all(t in pubs for t in cl.info.sensor_topics)
            assert "/wl/sensors/gnss/gnss_front" in cl.info.sensor_topics
        finally:
            cl.close()


def test_inactive_rules_and_cpp_refusal():
    """Without the LiDAR / camera options their rules are inactive (no renaming of absent
    topics); the C++ front-end refuses --topic-map (exit 2)."""
    with SimBridge(cfg(cameras=(), lidars=())) as br:
        inactive = {r.source for r in br.topic_map_inactive}
        assert inactive and all("/camera/" in s or "/lidar/" in s for s in inactive)
        cl = Client(load_topic_map("wl_example_names"), subscribe=False)
        try:
            wait_for(lambda: "/wl/gps/antenna2/navsat" in cl.bridge_graph()[0], 10.0, "gnss")
        finally:
            cl.close()
    assert bridge_mod.main(["--frontend", "cpp", "--machine", "wl", "--topic-map",
                            "wl_example_names"]) == 2
    assert convert.TOPIC_KIND["joint_encoder"] == "joint"
