"""S8: opt-in topic remap table (coaria.adapters.ros2.topic_map, configs/machine_io/remaps),
the cad_wl_multi_sensor suite and the cad_wl rear LiDAR mount. Host only (no ROS); the ROS graph
checks are in tests/test_ros2_topic_map.py (Docker)."""
import copy

import pytest

yaml = pytest.importorskip("yaml")

from coaria.adapters.ros2 import sensor_convert as sc
from coaria.adapters.ros2 import topic_map as tmod
from coaria.adapters.ros2.config import EVAL_PREFIX, BridgeConfig, BridgeMode, config_from_mapping
from coaria.adapters.ros2.topic_map import (
    REMAP_DIR,
    find_topic_map,
    load_topic_map,
    published_topics,
    topic_map_from_mapping,
    valid_topic_name,
)
from coaria.machine_io import find_suite, load_bound, load_suite
from coaria.robots.lidar_mounts import LIDAR_MOUNTS, lidar_mount

TM = load_topic_map("wl_example_names")


def _intended_cfg(tm=TM, **kw) -> BridgeConfig:
    it = tm.intended
    d = {"machine": tm.namespace.strip("/"), "mode": BridgeMode.LOCKSTEP,
         "machine_io_profile": it["machine_io_profile"], "sensor_suite": it["sensor_suite"],
         "cameras": tuple(it["cameras"]), "lidars": tuple(it["lidars"]),
         "publish_tf_static": True}
    d.update(kw)
    return BridgeConfig(**d)


def _raw():
    with open(find_topic_map("wl_example_names"), encoding="utf-8") as f:
        return yaml.safe_load(f)


def test_shipped_tables():
    assert sorted(p.stem for p in REMAP_DIR.glob("*.yaml")) == ["wl_example_names"]
    assert TM.full_id == "wl_example_names/0.1" and TM.provisional and TM.namespace == "/wl"
    assert load_topic_map("wl_example_names/0.1").sha256 == TM.sha256
    with pytest.raises(ValueError, match="the file is"):
        load_topic_map("wl_example_names/0.2")
    with pytest.raises(ValueError, match="unknown topic map"):
        load_topic_map("no_such_table")


def test_names_valid_unique_and_safe():
    srcs = [r.source for r in TM.remaps]
    dsts = [r.target for r in TM.remaps]
    assert len(set(srcs)) == len(srcs) and len(set(dsts)) == len(dsts)
    assert not set(srcs) & set(dsts)
    for n in srcs + dsts:
        assert valid_topic_name(n), n
        assert not n.startswith(EVAL_PREFIX)
    # generic example names under /wl, outside COARIA's own /wl/sensors/ namespace
    assert all(d.startswith("/wl/") and not d.startswith("/wl/sensors/") for d in dsts)
    kept = {t for t, _ in TM.kept}
    assert not kept & set(srcs)
    assert {"/wl/command", "/wl/feedback"} <= kept  # the real command boundary is a relay
    assert any("strain" in r for r, _ in TM.not_simulated)


def test_a_file_that_is_not_yaml(tmp_path):
    p = tmp_path / "x.yaml"
    p.write_text("a: [1", encoding="utf-8")
    with pytest.raises(ValueError, match="x.yaml"):
        load_topic_map(str(p))


def test_example_names():
    m = TM.mapping()
    assert m["/wl/sensors/gnss/gnss_front"] == "/wl/gps/antenna1/navsat"
    assert m["/wl/sensors/gnss/gnss_rear"] == "/wl/gps/antenna2/navsat"
    assert {m[f"/wl/sensors/imu/imu_{k}"] for k in ("front", "rear", "cab")} == {
        "/wl/inertial/front_body", "/wl/inertial/rear_body", "/wl/inertial/cabin"}
    assert m["/wl/sensors/lidar/roof"] == "/wl/top_lidar/cloud"
    assert m["/wl/sensors/lidar/rear"] == "/wl/back_lidar/cloud"
    assert m["/wl/sensors/camera/ego/image_raw"] == "/wl/front_camera/image"
    assert m["/wl/sensors/camera/ego/camera_info"] == "/wl/front_camera/info"
    # the command topic is not renamed (a real command boundary is another message type)
    assert "/wl/command" not in m


def test_every_source_is_published_with_the_intended_options():
    cfg = _intended_cfg()
    _, suite = load_bound(cfg.machine_io_profile, cfg.sensor_suite)
    pub = published_topics(cfg, suite)
    for r in TM.remaps:
        assert r.source in pub, r.source
        assert pub[r.source] == r.type, r.source
    active, inactive = TM.check_against(pub)
    assert len(active) == len(TM.remaps) and not inactive
    for model_lidar in TM.intended["lidars"]:  # the LiDAR mounts exist on the intended model
        lidar_mount(TM.intended["model"], model_lidar)
    # realtime publishes the same sensor topics (no sync marker)
    rt = published_topics(_intended_cfg(mode=BridgeMode.REALTIME), suite)
    assert {r.source for r in TM.remaps} <= set(rt)
    # without the camera / LiDAR options their rules are inactive, the rest stays active
    pub2 = published_topics(_intended_cfg(cameras=(), lidars=()), suite)
    active, inactive = TM.check_against(pub2)
    assert {r.source for r in inactive} == {r.source for r in TM.remaps
                                            if "/camera/" in r.source or "/lidar/" in r.source}
    assert TM.ros_args(r.source for r in active)[:1] == ["--ros-args"]
    assert len(TM.ros_args(r.source for r in active)) == 1 + 2 * len(active)


def test_published_topics_names_match_the_bridge_helpers():
    assert tmod.camera_topic_name("/wl", "ego", "image_raw") == sc.camera_topic("/wl", "ego",
                                                                                "image_raw")
    assert tmod.lidar_topic_name("/wl", "rear") == sc.lidar_topic("/wl", "rear")
    assert tmod.EVAL_PREFIX == EVAL_PREFIX
    assert tmod.sensor_topic_name("/wl", "joint_encoder", "x") == "/wl/sensors/joint/x"
    pub = published_topics(BridgeConfig())  # default bridge: canonical topics only
    assert set(pub) == {"/wheel_loader/command", "/wheel_loader/feedback",
                        "/wheel_loader/bridge_status", "/clock", "/wheel_loader/joint_states"}


def test_collision_with_an_unmapped_topic_is_refused():
    d = _raw()
    d["remaps"][0]["to"] = "/wl/sensors/imu/imu_rear_x"
    tm = topic_map_from_mapping(d)
    pub = {r.source for r in tm.remaps} | {"/wl/sensors/imu/imu_rear_x"}
    with pytest.raises(ValueError, match="collide"):
        tm.check_against(pub)


@pytest.mark.parametrize("edit,match", [
    (lambda d: d.update(format="x/0.1"), "format"),
    (lambda d: d["remaps"][1].update(to=d["remaps"][0]["to"]), "repeated 'to'"),
    (lambda d: d["remaps"][1].update({"from": d["remaps"][0]["from"]}), "repeated 'from'"),
    (lambda d: d["remaps"][0].update(to="/wl/x/1bad"), "invalid ROS topic name"),
    (lambda d: d["remaps"][0].update(to="/wl/x//x"), "invalid ROS topic name"),
    (lambda d: d["remaps"][0].update(to="wl/sensor/x"), "invalid ROS topic name"),
    (lambda d: d["remaps"][0].update(to="/wl/a__b"), "invalid ROS topic name"),
    (lambda d: d["remaps"][0].update(to="/other/gnss"), "not under /wl"),
    (lambda d: d["remaps"][0].update({"from": f"{EVAL_PREFIX}/wl/ground_truth/odom"}),
     "evaluation"),
    (lambda d: d["remaps"][0].update(to=f"{EVAL_PREFIX}/x"), "evaluation"),
    (lambda d: d["remaps"][1].update({"from": d["remaps"][0]["to"]}), "both a source"),
    (lambda d: d["remaps"][0].update(extra=1), "unknown keys"),
    (lambda d: d["remaps"][0].update(type="NavSatFix"), "pkg/msg/Type"),
    (lambda d: d["topic_map"].update(provisional="yes"), "provisional"),
    (lambda d: d["topic_map"].update(namespace="/a/b"), "namespace"),
    (lambda d: d["kept"].append({"topic": d["remaps"][0]["from"], "reason": "x"}),
     "also remapped"),
    (lambda d: d.update(remaps=[]), "non-empty"),
])
def test_invalid_tables_are_refused(edit, match):
    d = copy.deepcopy(_raw())
    edit(d)
    with pytest.raises(ValueError, match=match):
        topic_map_from_mapping(d)


def test_bridge_config_option():
    assert BridgeConfig().topic_map == ""  # default: no renaming
    cfg = config_from_mapping({"machine": "wl", "topic_map": "wl_example_names"})
    assert cfg.topic_map == "wl_example_names"
    with pytest.raises(ValueError, match="namespace /wl"):
        BridgeConfig(topic_map="wl_example_names")  # machine wheel_loader -> /wheel_loader
    with pytest.raises(ValueError, match="unknown topic map"):
        BridgeConfig(machine="wl", topic_map="nope")


def test_cli_prints_the_rules(capsys):
    assert tmod.main(["wl_example_names", "--ros-args"]) == 0
    out = capsys.readouterr().out.split()
    assert out[0] == "--ros-args" and out.count("-r") == len(TM.remaps)
    assert "/wl/sensors/gnss/gnss_front:=/wl/gps/antenna1/navsat" in out
    assert tmod.main(["nope"]) == 2


# ------------------------------------------------------------------ suite and LiDAR mount
def test_cad_wl_multi_sensor_suite():
    s = load_suite(find_suite("cad_wl_multi_sensor/0.1"))
    assert s.provisional and s.machine == "wheel_loader"
    by_type = {}
    for sp in s.sensors:
        by_type.setdefault(sp.type, []).append(sp)
    assert len(by_type["gnss"]) == 2 and len(by_type["imu"]) == 3
    assert [sp.param("joint") for sp in by_type["joint_encoder"]] == ["articulation"]
    assert [sp.supported for sp in by_type["strain"]] == [False]  # declared, not simulated
    assert "wheel_speed" not in by_type
    assert {sp.mount.link for sp in by_type["imu"]} == {"rear_body", "front_body"}
    basic = load_suite(find_suite("cad_wl_basic/0.1"))
    for name in ("gnss_front", "gnss_rear", "imu_rear", "articulation_encoder"):
        assert s.sensor(name).mount == basic.sensor(name).mount, name
        assert s.sensor(name).frame_id == basic.sensor(name).frame_id
    # the default suite of the profile is unchanged
    assert load_bound("cad_wl_canonical")[1].full_id == "cad_wl_basic/0.1"


def test_cad_wl_rear_lidar_mount():
    m = LIDAR_MOUNTS["cad_wl"]["rear"]
    roof = LIDAR_MOUNTS["cad_wl"]["roof"]
    assert m.parent == "base" and m.rpy_deg == (0.0, 0.0, 0.0) and m.note
    assert m.xyz[0] < -1.5 < roof.xyz[0] and 1.0 < m.xyz[2] < roof.xyz[2]
    assert lidar_mount("cad_wl", "rear") is m
    from coaria.backends.lidar_producer import validate_lidar_config
    assert set(validate_lidar_config("cad_wl", ("roof", "rear"), 100, 10)) == {"roof", "rear"}
    with pytest.raises(ValueError):
        lidar_mount("cad_backhoe", "rear")  # only cad_wl has a second mount


def test_tables_of_a_scene():
    from coaria.core.sensors import SensorSetup
    cams = {"ego": {}}
    setups = {"wl": SensorSetup(load_suite(find_suite("cad_wl_multi_sensor")), cams, 20,
                                {"roof": {}, "rear": {}}, 10, ("ego",))}
    pub = tmod.scene_topics(("wl", "digger"), setups, lockstep=True, transport="jpeg")
    assert {"/wl/sensors/camera/ego/image_raw/compressed", "/wl/sensors/camera/ego/depth",
            "/wl/machine_io/sensor_sync", "/digger/feedback", "/sim/bridge_status"} <= set(pub)
    assert not [t for t in pub if t.startswith("/digger/sensors")] and "/tf_static" not in pub
    active, rest = tmod.scene_remaps((TM,), ("wl", "digger"), pub)
    assert {r.source for r in rest} == {"/wl/sensors/camera/ego/image_raw"}  # jpeg instead
    assert len(active) == len(TM.remaps) - 1
    with pytest.raises(ValueError, match="no machine for its namespace /wl"):
        tmod.scene_remaps((TM,), ("digger",), pub)
    with pytest.raises(ValueError, match="two topic maps for /wl"):
        tmod.scene_remaps((TM, TM), ("wl",), pub)
    raw = _raw()
    raw["remaps"].append({"from": "/digger/feedback", "to": "/wl/other",
                          "type": "coaria_msgs/msg/MachineFeedback"})
    with pytest.raises(ValueError, match="are not topics of /wl"):
        tmod.scene_remaps((topic_map_from_mapping(raw),), ("wl",), pub)
