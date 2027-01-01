"""Options of the scene bridge through ROS: depth and compressed images, `machine_io/status`,
renamed topics and joint converters, each for one machine of several. Runs where rclpy,
coaria_msgs (SceneStep) and coaria_io_msgs are importable, skipped elsewhere. SIM domain."""
import threading

import pytest

# Skip by marker, not by a module-level pytest.skip (see tests/test_ros2_genesis.py).
try:
    import numpy as np
    import trimesh  # noqa: F401
    import yaml
    from coaria_io_msgs.msg import MachineIoInfo, SensorFrameInfo, SensorSync
    from coaria_msgs.srv import SceneReset, SceneStep  # noqa: F401 - the bridge needs both
    from diagnostic_msgs.msg import DiagnosticStatus
    from sensor_msgs.msg import CompressedImage, Image, Imu
    from test_ros2_scene_bridge import sim_domain, until  # noqa: F401 - a fixture
    from test_ros2_scene_sensors import CAMERAS, SUITE, Receiver, scene

    from coaria.adapters.ros2 import camera_encode as ce
    from coaria.adapters.ros2.bridge import (
        CAMERA_RT_QOS,
        INFO_QOS,
        SENSOR_QOS,
        STATUS_QOS,
        SYNC_QOS,
    )
    from coaria.adapters.ros2.config import BridgeMode
    from coaria.adapters.ros2.scene_bridge import SceneBridge
    from coaria.adapters.ros2.scene_config import SceneBridgeConfig
    from coaria.adapters.ros2.sensor_convert import depth_array, image_array
    from coaria.adapters.ros2.topic_map import scene_topics
    from coaria.joint_io import ConvertingScene
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs + "
                                f"coaria_io_msgs) not available: {MISSING}")
CAM = "/c/sensors/camera/ego"


def lockstep(**kw):
    return SceneBridgeConfig(mode=BridgeMode.LOCKSTEP, status_period_s=0.2, **kw)


def values_of(status) -> dict:
    return {v.key: v.value for v in status.values}


def test_depth_belongs_to_its_image(tmp_path):
    pytest.importorskip("genesis")
    kw = {**CAMERAS, "depth_cameras": ("ego_c",)}
    direct = scene(tmp_path / "d", "bc", **kw)
    direct.connect()
    direct.reset()
    br = SceneBridge(scene(tmp_path / "b", "bc", **kw), lockstep())
    with br:
        cl = Receiver(br, {f"{CAM}/image_raw": (Image, SENSOR_QOS),
                           f"{CAM}/depth": (Image, SENSOR_QOS),
                           f"{CAM}/frame_info": (SensorFrameInfo, SENSOR_QOS),
                           "/c/sensors/sync": (SensorSync, SYNC_QOS)})
        try:
            img, depth, meta, sync = cl.got.values()
            assert cl.step(20, {"c": cl.command("c", 1, frac=1.0)}).success  # it drives
            until(lambda: len(img) == len(depth) == len(meta) == 5, "images")
            until(lambda: sync[-1].stamp_ns == 200_000_000, "marker")
            assert dict(zip(sync[-1].sensor_names, sync[-1].published, strict=True)) == {
                "camera_ego": 5, "lidar_roof": 2, "lidar_rear": 2}  # a depth image does not count
            assert [x.sequence for x in meta] == list(range(5))
            for a, b in zip(img, depth, strict=True):
                assert a.header == b.header and b.encoding == "32FC1"
            m = direct.machines["c"]
            t = direct.stamp()
            m.send_command(m.schema.command(t, t.ns + 10**9, 1,
                                            **{i.name: i.hi for i in m.schema.inputs}))
            want = [f.payload for f in direct.step(20)["c"].sensors if f.encoding == "32FC1"]
            assert len(want) == 4

            def apart(a, b):
                near = np.isfinite(a) & np.isfinite(b)
                assert near.mean() > 0.3
                return abs(a - b)[near].mean()
            got = [depth_array(x) for x in depth[1:]]
            other = min(apart(a, b) for a, b in zip(want[1:], want, strict=False))
            assert max(apart(a, b) for a, b in zip(got, want, strict=True)) < 0.3 * other
        finally:
            cl.close()


def test_png_images_are_the_images(tmp_path):
    pytest.importorskip("genesis")
    topics, got = {}, {}
    for t in ("raw", "png"):
        leaf, kind = ("image_raw", Image) if t == "raw" else ("image_raw/compressed",
                                                              CompressedImage)
        br = SceneBridge(scene(tmp_path / t, "c", **CAMERAS),
                         lockstep(transport=None if t == "raw" else ce.CameraTransport(t)))
        with br:
            cl = Receiver(br, {f"{CAM}/{leaf}": (kind, SENSOR_QOS)})
            try:
                assert cl.step(10).success
                got[t] = cl.got[f"{CAM}/{leaf}"]
                until(lambda t=t: len(got[t]) == 3, "images")
                topics[t] = {n for n, _ in cl.node.get_topic_names_and_types() if CAM in n}
                stats = br.stats()
            finally:
                cl.close()
    assert topics["png"] == topics["raw"] - {f"{CAM}/image_raw"} | {f"{CAM}/image_raw/compressed"}
    for a, b in zip(got["raw"], got["png"], strict=True):
        assert a.header == b.header
        assert np.array_equal(image_array(a), ce.decode_compressed(b.format, bytes(b.data)))
    assert (stats["camera_transport"], stats["camera_encoded"]) == ("png", 3)


def test_every_episode_of_a_video_starts_with_a_keyframe(tmp_path):
    pytest.importorskip("genesis")
    pytest.importorskip("av")
    msgs = pytest.importorskip("ffmpeg_image_transport_msgs.msg")
    topic = f"{CAM}/image_raw/ffmpeg"
    br = SceneBridge(scene(tmp_path, "c", **CAMERAS), lockstep(
        transport=ce.CameraTransport("h264", encoder="libx264")))
    with br:
        cl = Receiver(br, {topic: (msgs.FFMPEGPacket, SENSOR_QOS),
                           f"{CAM}/frame_info": (SensorFrameInfo, SENSOR_QOS)})
        try:
            img, meta = cl.got.values()
            assert cl.step(10).success
            assert cl.call(cl.reset_cli, SceneReset.Request()).success
            assert cl.step(10).success
            until(lambda: len(img) == len(meta) == 6, "packets")
        finally:
            cl.close()
    epochs = [m.epoch for m in meta]
    assert epochs == [epochs[0]] * 3 + [epochs[0] + 1] * 3
    assert all(img[i].flags & ce.AV_PKT_FLAG_KEY for i in (0, 3))
    dec = ce.VideoDecoder(img[0].encoding)
    assert len([f for m in img for f in dec.decode(bytes(m.data))]) == 6


def test_a_camera_topic_that_cannot_start_is_the_error(tmp_path, monkeypatch):
    """Not a later one of the clean-up, which closes the scene."""
    from coaria.adapters.ros2 import scene_sensors

    def broken(*a, **kw):
        raise RuntimeError("no encoder")
    monkeypatch.setattr(scene_sensors, "CameraTopics", broken)
    s, closed = scene(tmp_path, "bc", **CAMERAS), []
    close = s.disconnect
    monkeypatch.setattr(s, "disconnect", lambda: (closed.append(1), close()))
    br = SceneBridge(s, lockstep())
    with pytest.raises(RuntimeError, match="no encoder"):
        br.start()
    assert closed and br.node is None and not br.context.ok()


def test_realtime_encodes_on_a_thread_of_its_own(tmp_path, monkeypatch):
    pytest.importorskip("genesis")
    names, orig = set(), ce.JpegEncoder.encode

    def enc(self, rgb):
        names.add(threading.current_thread().name)
        return orig(self, rgb)
    monkeypatch.setattr(ce.JpegEncoder, "encode", enc)
    br = SceneBridge(scene(tmp_path, "bc", render_mode="deferred", lidar_wait=False, **CAMERAS),
                     SceneBridgeConfig(mode=BridgeMode.REALTIME, status_period_s=0.2,
                                       transport=ce.CameraTransport("jpeg")))
    with br:
        cl = Receiver(br, {f"{CAM}/image_raw/compressed": (CompressedImage, CAMERA_RT_QOS),
                           f"{CAM}/frame_info": (SensorFrameInfo, CAMERA_RT_QOS)})
        try:
            img, meta = cl.got.values()
            until(lambda: len(img) >= 5, "images", 20.0)
            epoch = meta[-1].epoch
            assert cl.call(cl.reset_cli, SceneReset.Request()).success
            until(lambda: meta[-1].epoch == epoch + 1, "images of the new episode", 20.0)
            assert br.failed is None
        finally:
            cl.close()
    assert names == {"images"}


def test_status_of_the_suites(tmp_path):
    br = SceneBridge(scene(tmp_path, "abd"), lockstep())
    with br:
        cl = Receiver(br, {f"/{n}/machine_io/status": (DiagnosticStatus, STATUS_QOS)
                           for n in "ab"})
        try:
            assert cl.step(100).success
            for n in "ab":
                s = cl.got[f"/{n}/machine_io/status"]
                until(lambda s=s: s and values_of(s[-1])["sensor_acquired"] != "0"
                      and values_of(s[-1])["sensor_published"] != "0", "status")
                v = values_of(s[-1])
                assert (s[-1].name, s[-1].level) == (f"coaria_machine_io/{n}", DiagnosticStatus.OK)
                assert v["suite"] == f"{SUITE}/0.1" and v["sensor_queue_overflow"] == "0"
                assert v["sensor.imu_upper"].startswith("acquired=100 dropped=0")
            assert not cl.node.count_publishers("/d/machine_io/status")
        finally:
            cl.close()


def test_topics_of_one_machine_renamed(tmp_path):
    table = tmp_path / "a.yaml"
    table.write_text(yaml.safe_dump({
        "format": "coaria.ros2.topic_map/0.1",
        "topic_map": {"id": "t", "version": "0.1", "namespace": "/a", "provisional": True},
        "remaps": [{"from": "/a/sensors/imu/imu_upper", "to": "/a/imu/data",
                    "type": "sensor_msgs/msg/Imu"},
                   {"from": "/a/sensors/lidar/rear", "to": "/a/back/cloud",
                    "type": "sensor_msgs/msg/PointCloud2"}]}), encoding="utf-8")
    cfg = lockstep(topic_maps=(str(table),))
    br = SceneBridge(scene(tmp_path, "ab"), cfg)
    assert [r.target for r in br.topic_map_active] == ["/a/imu/data"]
    assert [r.target for r in br.topic_map_inactive] == ["/a/back/cloud"]
    with br:
        cl = Receiver(br, {"/a/imu/data": (Imu, SENSOR_QOS),
                           "/b/sensors/imu/imu_upper": (Imu, SENSOR_QOS),
                           "/a/machine_io/info": (MachineIoInfo, INFO_QOS)})
        try:
            a, b, info = cl.got.values()
            assert cl.step(10).success
            until(lambda: len(a) == len(b) == 10 and info, "samples")
            assert a[0].header.frame_id == "a/imu_upper_link"  # frames keep their names
            assert "/a/imu/data" in info[-1].sensor_topics
            assert not cl.node.count_publishers("/a/sensors/imu/imu_upper")
            pubs = dict(cl.node.get_publisher_names_and_types_by_node("coaria_scene_bridge", "/"))
            want = scene_topics(br.machines, {n: s.setup for n, s in br.sensors.items()},
                                lockstep=True)
            want["/a/imu/data"] = want.pop("/a/sensors/imu/imu_upper")
            pubs = {t: k for t, k in pubs.items() if t not in ("/rosout", "/parameter_events")}
            assert pubs == {t: [k] for t, k in want.items() if not t.endswith("/command")}
        finally:
            cl.close()
    other = tmp_path / "x.yaml"
    other.write_text(table.read_text().replace("/a", "/x"), encoding="utf-8")
    with pytest.raises(ValueError, match="no machine for its namespace /x"):
        SceneBridge(scene(tmp_path, "ab"), lockstep(topic_maps=(str(other),)))


def test_a_converter_for_one_machine(tmp_path):
    br = SceneBridge(ConvertingScene(scene(tmp_path, "ad"), {"a": "sample_skid_drive"}), lockstep())
    with br:
        cl = Receiver(br, {"/a/machine_io/status": (DiagnosticStatus, STATUS_QOS)})
        try:
            assert cl.schemas["a"].id == "sample_skid_drive/0.1"
            r = cl.step(10, {n: cl.command(n, 1) for n in "ad"})
            assert r.success
            fb = dict(zip(r.machines, r.feedback, strict=True))
            assert fb["a"].schema_id == "sample_skid_drive/0.1"
            assert fb["d"].schema_id == "cad_dozer_joints/0.1"
            assert fb["a"].last_sequence == fb["d"].last_sequence == 1
            assert any(fb["a"].values) and fb["a"].applied_inputs == cl.command("a", 1).values
            bad = cl.command("a", 2)
            bad.schema_id = "cad_backhoe_joints/0.1"  # what the machine takes without it
            assert not cl.step(1, {"a": bad}).success
            s = cl.got["/a/machine_io/status"]
            until(lambda: s and values_of(s[-1])["raw_accepted"] == "1", "counters")
        finally:
            cl.close()


def test_a_trench_is_dug_through_the_bridge(tmp_path):
    """The commands of the built-in motion, sent through ROS and directly, give the same ground;
    the reset closes the trench."""
    from pathlib import Path

    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.adapters.ros2.scene_config import parse_args, scene_from_args
    from coaria.backends.site_scenarios import trench_loading
    from coaria.policies.trench_loading import TrenchLoading
    from coaria.robots.cad_models import CAD_MODELS
    if not all(CAD_MODELS[m].available() for m in ("cad_backhoe20", "cad_truck")):
        pytest.skip("assets/models not present")
    a = parse_args(["--config", str(Path(__file__).parents[1] / "configs/sim/trench_loading.toml"),
                    "--motion", "kinematic", "--mode", "ros2_lockstep"])
    direct, hosted = scene_from_args(a), scene_from_args(a)
    direct.connect()
    obs = direct.reset()
    policy = TrenchLoading({n: m.schema for n, m in direct.machines.items()},
                           *trench_loading(direct.cfg))
    with SceneBridge(hosted, lockstep()) as br:
        cl = Receiver(br, {})
        try:
            for _ in range(20 * 18):  # one cycle: the soil lies in the truck
                cmds = policy.act(obs)
                for n, c in cmds.items():
                    direct.machines[n].send_command(c)
                epoch = cl.fb["digger"][-1].epoch
                msgs = {n: command_to_msg(c) for n, c in cmds.items()}
                for m in msgs.values():
                    m.epoch = epoch
                r = cl.step(5, msgs)
                assert r.success, r.message
                obs = direct.step(5)
            np.testing.assert_array_equal(hosted.terrain.height, direct.terrain.height)
            assert hosted.dig_area_report()["deepest_m"] > 0.2
            load = direct.machines["truck"].payload_volume
            assert load > 0.5 and hosted.machines["truck"].payload_volume == pytest.approx(load)
            assert cl.call(cl.reset_cli, SceneReset.Request()).success
            assert hosted.dig_area_report()["deepest_m"] == 0.0
        finally:
            cl.close()


def test_machines_drive_through_a_pit_through_the_bridge():
    """The commands of the sample motion, sent through ROS and directly, move the machines the
    same way: down to the bottom and out again."""
    from pathlib import Path

    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.adapters.ros2.scene_config import parse_args, scene_from_args
    from coaria.backends.site_scenarios import pit_routes
    from coaria.policies.pit_drive import PitDrive
    from coaria.robots.cad_models import CAD_MODELS
    if not all(CAD_MODELS[m].available() for m in ("cad_dozer", "cad_wl")):
        pytest.skip("assets/models not present")
    a = parse_args(["--config", str(Path(__file__).parents[1] / "configs/sim/pit_entry.toml"),
                    "--motion", "kinematic", "--mode", "ros2_lockstep"])
    direct, hosted = scene_from_args(a), scene_from_args(a)
    direct.connect()
    obs = direct.reset()
    policy = PitDrive({n: m.schema for n, m in direct.machines.items()}, pit_routes(direct.cfg))
    with SceneBridge(hosted, lockstep()) as br:
        cl = Receiver(br, {})
        try:
            z = [[m.unit.base_T()[2, 3] for m in hosted.machines.values()]]
            for _ in range(20 * 80):
                cmds = policy.act(obs)
                for n, c in cmds.items():
                    direct.machines[n].send_command(c)
                msgs = {n: command_to_msg(c) for n, c in cmds.items()}
                for n, m in msgs.items():
                    m.epoch = cl.fb[n][-1].epoch
                r = cl.step(5, msgs)
                assert r.success, r.message
                obs = direct.step(5)
                for n, m in direct.machines.items():
                    np.testing.assert_array_equal(hosted.machines[n].unit.base_T(), m.unit.base_T())
                z.append([m.unit.base_T()[2, 3] for m in hosted.machines.values()])
                if policy.done:
                    break
            z = np.array(z) - z[0]
            assert policy.done and z.min(0) == pytest.approx([-1.0, -1.0], abs=0.05)
            assert z[-1] == pytest.approx([0.0, 0.0], abs=0.02)
        finally:
            cl.close()
