"""Sensor topics of the scene bridge through ROS: machines with a suite, LiDARs and a camera. Runs
where rclpy, coaria_msgs (SceneStep) and coaria_io_msgs are importable (scripts/ros2_docker.sh),
skipped elsewhere. SIM domain."""
import time
from pathlib import Path

import pytest

# Skip by marker, not by a module-level pytest.skip (see tests/test_ros2_genesis.py).
try:
    import numpy as np
    import trimesh  # noqa: F401
    import yaml  # noqa: F401
    from coaria_io_msgs.msg import MachineIoInfo, SensorFrameInfo, SensorSync
    from coaria_msgs.srv import SceneReset, SceneStep  # noqa: F401 - the bridge needs both
    from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
    from test_ros2_scene_bridge import Client, sim_domain, until  # noqa: F401 - a fixture
    from tf2_msgs.msg import TFMessage

    from coaria.adapters.ros2.bridge import CAMERA_RT_QOS, INFO_QOS, SENSOR_QOS, SYNC_QOS
    from coaria.adapters.ros2.config import BridgeMode
    from coaria.adapters.ros2.scene_bridge import SceneBridge
    from coaria.adapters.ros2.scene_config import SceneBridgeConfig
    from coaria.adapters.ros2.sensor_convert import image_array, pointcloud2_points
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    from coaria.robots.cad_models import CAD_MODELS
    MISSING = ""
except ImportError as e:
    MISSING = str(e)
    Client = object  # Receiver is defined, not used

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs + "
                                f"coaria_io_msgs) not available: {MISSING}")
SUITE = "cad_backhoe_basic"
CAMERAS = {"cameras": ("ego_c",), "camera_res": (96, 64), "all_images": True, "scenery": False}


def scene(tmp_path, names="abcd", **kw):
    if not all(CAD_MODELS[m].available() for m in ("cad_backhoe", "cad_wl", "cad_dozer")):
        pytest.skip("assets/models not present")
    return MachineScene(MachineSceneConfig(machines=tuple(m for m in (
        MachineEntry("a", "cad_backhoe", (0.0, 0.0, 0.0), "kinematic", lidars=("roof",),
                     sensor_suite=SUITE),
        MachineEntry("b", "cad_backhoe", (0.0, 9.0, 0.0), "kinematic", sensor_suite=SUITE),
        MachineEntry("c", "cad_wl", (0.0, -8.0, 0.0), "kinematic", lidars=("roof", "rear")),
        MachineEntry("d", "cad_dozer", (12.0, 0.0, 0.0), "kinematic"))
        if m.name in names), out_dir=str(tmp_path), **{"contacts": False, "lidar_objects": "scene", **kw}))


class Receiver(Client):
    """Also keeps what comes on the sensor topics, by topic."""

    def __init__(self, bridge, topics):
        super().__init__({n: m.schema for n, m in bridge.scene.machines.items()})
        self.got = {t: [] for t in topics}
        for t, (kind, qos) in topics.items():
            self.node.create_subscription(kind, t, self.got[t].append, qos)
        self.wait_matched(bridge, bridge.lockstep)
        until(lambda: all(bridge.node.count_subscribers(t) for t in topics), "sensor topics")
        until(lambda: all(self.node.count_publishers(t) for t in topics), "sensor publishers")
        time.sleep(0.3)  # matched on both sides


TOPICS = {} if MISSING else {
    "/a/sensors/imu/imu_upper": (Imu, SENSOR_QOS),
    "/b/sensors/imu/imu_upper": (Imu, SENSOR_QOS),
    "/a/sensors/lidar/roof": (PointCloud2, SENSOR_QOS),
    "/c/sensors/lidar/rear": (PointCloud2, SENSOR_QOS),
    "/a/sensors/lidar/roof/frame_info": (SensorFrameInfo, SENSOR_QOS),
    "/a/machine_io/sensor_sync": (SensorSync, SYNC_QOS),
    "/c/sensors/sync": (SensorSync, SYNC_QOS),
    "/b/machine_io/info": (MachineIoInfo, INFO_QOS), "/tf_static": (TFMessage, INFO_QOS)}


def test_lockstep_delivers_every_frame_of_every_machine(tmp_path):
    direct = scene(tmp_path / "d")
    direct.connect()
    direct.reset()
    br = SceneBridge(scene(tmp_path / "b"), SceneBridgeConfig(mode=BridgeMode.LOCKSTEP,
                                                             publish_tf_static=True))
    with br:
        cl = Receiver(br, TOPICS)
        try:
            assert not cl.step(101).success and br.ticks == 0
            cl.call(cl.reset_cli, SceneReset.Request())
            want = {n: [] for n in "abcd"}
            for ticks in (7, 20, 3, 40):
                assert cl.step(ticks).success
                for n, o in direct.step(ticks).items():
                    want[n] += o.sensors
            g = cl.got
            until(lambda: g["/a/machine_io/sensor_sync"]
                  and g["/a/machine_io/sensor_sync"][-1].stamp_ns == 700_000_000, "marker")
            m = g["/a/machine_io/sensor_sync"][-1]
            counts = dict(zip(m.sensor_names, m.published, strict=True))
            assert counts == {s: sum(f.name == s for f in want["a"]) for s in counts}
            assert counts["imu_upper"] == 70 and counts["lidar_roof"] == 7
            for n in "ab":
                imu = until(lambda n=n: (x := g[f"/{n}/sensors/imu/imu_upper"])[69:] and x, "imu")
                ref = [f for f in want[n] if f.name == "imu_upper"]
                assert len(imu) == 70 and {x.header.frame_id for x in imu} == {
                    f"{n}/imu_upper_link"}
                assert [x.angular_velocity.x for x in imu] == [f.payload[4] for f in ref]
            for t, n in (("/a/sensors/lidar/roof", "a"), ("/c/sensors/lidar/rear", "c")):
                name = "lidar_" + t.rpartition("/")[2]
                clouds = until(lambda t=t: g[t][6:] and g[t], t)
                assert len(clouds) == 7 and clouds[0].header.frame_id == f"{n}/{name}"
                for x, f in zip(clouds, [f for f in want[n] if f.name == name], strict=True):
                    assert np.array_equal(pointcloud2_points(x)[0], f.payload[:, :3])
            assert [x.sequence for x in g["/a/sensors/lidar/roof/frame_info"]] == list(range(7))
            m = until(lambda: g["/c/sensors/sync"], "marker of c")[-1]
            assert dict(zip(m.sensor_names, m.published, strict=True)) == {
                "lidar_roof": 7, "lidar_rear": 7}
            info = g["/b/machine_io/info"][-1]
            assert info.suite_id == f"{SUITE}/0.1"
            assert "/b/sensors/imu/imu_upper" in info.sensor_topics
            tf = {(t.header.frame_id, t.child_frame_id) for t in g["/tf_static"][-1].transforms}
            assert {("a/swing_link", "a/imu_upper_link"), ("b/swing_link", "b/imu_upper_link"),
                    ("a/swing_link", "a/lidar_roof"), ("c/rear_body", "c/lidar_rear")} <= tf
            names = {n for n, _ in cl.node.get_topic_names_and_types()}
            assert not [n for n in names if n.startswith("/d/sensors")]
            # a reset starts the counts again
            cl.call(cl.reset_cli, SceneReset.Request())
            assert cl.step(10).success
            until(lambda: g["/a/machine_io/sensor_sync"][-1].stamp_ns == 100_000_000, "marker")
            m = g["/a/machine_io/sensor_sync"][-1]
            assert dict(zip(m.sensor_names, m.published, strict=True))["imu_upper"] == 10
        finally:
            cl.close()


def test_realtime_keeps_every_imu_sample_and_the_latest_cloud(tmp_path):
    br = SceneBridge(scene(tmp_path, lidar_wait=False),
                     SceneBridgeConfig(mode=BridgeMode.REALTIME, status_period_s=0.2))
    with br:
        cl = Receiver(br, {t: TOPICS[t] for t in ("/a/sensors/imu/imu_upper",)}
                      | {"/c/sensors/lidar/roof": (PointCloud2, CAMERA_RT_QOS)})
        try:
            imu, clouds = cl.got.values()
            until(lambda: len(imu) > 100 and len(clouds) > 5, "sensors")
            t = [x.header.stamp.sec * 10**9 + x.header.stamp.nanosec for x in imu[:100]]
            assert set(np.diff(t)) == {10_000_000}
            r = cl.call(cl.reset_cli, SceneReset.Request())
            assert r.success
            until(lambda: imu[-1].header.stamp.sec < 1, "new episode")
            values = {v.key: v.value for v in cl.status[-1].values}
            assert int(values["sensors_published"]) > 200 and values["sensors_dropped"] == "0"
        finally:
            cl.close()


def test_images_of_a_machine(tmp_path):
    pytest.importorskip("genesis")
    direct = scene(tmp_path / "d", "c", **CAMERAS)
    direct.connect()
    direct.reset()
    br = SceneBridge(scene(tmp_path / "b", "c", **CAMERAS), SceneBridgeConfig(mode=BridgeMode.LOCKSTEP))
    with br:
        cl = Receiver(br, {"/c/sensors/camera/ego/image_raw": (Image, SENSOR_QOS),
                           "/c/sensors/camera/ego/camera_info": (CameraInfo, SENSOR_QOS),
                           "/c/sensors/camera/ego/frame_info": (SensorFrameInfo, SENSOR_QOS)})
        try:
            img, info, meta = cl.got.values()
            assert cl.step(20).success
            until(lambda: len(img) == len(info) == len(meta) == 5, "images")  # and that of t = 0
            assert [x.stamp_ns for x in meta] == [k * 50_000_000 for k in range(5)]
            assert [x.sequence for x in meta] == list(range(5))
            assert img[0].header.frame_id == "c/camera_ego_optical"
            assert (info[0].width, info[0].height, info[0].k[2]) == (96, 64, 48.0)
            want = [f for f in direct.step(20)["c"].sensors if f.name == "camera_ego"]
            assert len(want) == 4
            for x, f in zip(img[1:], want, strict=True):
                assert abs(image_array(x).astype(int) - f.payload).mean() < 1.0
            assert image_array(img[-1]).std() > 5.0
        finally:
            cl.close()


def test_shipped_file_with_sensors():
    from coaria.adapters.ros2.scene_config import describe, parse_args, scene_from_args
    root = Path(__file__).parents[1]
    a = parse_args(["--config", str(root / "configs/sim/free_scene.toml"), "--motion",
                    "kinematic", "--cameras", "ego_loader_1", "--mode", "ros2_lockstep"])
    a.machines[0]["lidars"] = ["roof"]
    s = scene_from_args(a)
    assert "camera=ego lidar=roof" in "\n".join(describe(a, s))
    assert set(SceneBridge(s).sensors) == {"loader_1"}
