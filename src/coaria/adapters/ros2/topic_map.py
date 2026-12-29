"""Opt-in topic remap tables of the SIM bridge (docs/machine_io.md §7.3).

A table (`configs/machine_io/remaps/<id>.yaml`, format `coaria.ros2.topic_map/0.1`) renames
some of the bridge's topics (e.g. `/wl/sensors/gnss/gnss_front`) to the names a real
machine's stack uses (e.g. `/wl/gps/antenna1/navsat`). Off by default: without `--topic-map` every
name stays as it is. The shipped table `wl_example_names` is a PROVISIONAL example (暫定;
generic names chosen by COARIA, not the names of any real machine); for a real stack, write
its own table (an id here or a YAML path, e.g. kept locally under the gitignored
`configs/local/`).

Mechanism: ROS 2 remapping rules (`--ros-args -r <from>:=<to>`, one per entry) given to the
bridge node only (`Node(cli_args=...)`). Publishers, subscriptions and services are created
under their COARIA names and rcl renames them; message contents (header.frame_id, stamps) do
not change. tf frame names are not remapped (they stay COARIA's; docs/machine_io.md §7.3).

Safety rules checked at load time:
- every name is an absolute, valid ROS 2 topic name; no two entries share a source or a target;
- nothing under the evaluation namespace (`/coaria_eval`) is a source or a target: ground
  truth is never renamed onto a real stack's name;
- every target lies under the table's `namespace` (the bridge's `/<machine>`).
At bridge start (`check_against`): a target must not collide with a topic the bridge publishes
under its own (unmapped) name. Sources the bridge does not publish with the given options are
reported as inactive (a rule for a missing topic does nothing).

ROS-free (PyYAML imported lazily): usable and tested on the host. `published_topics` lists the
topics (name -> type) the rclpy bridge creates for a configuration; the Docker tests compare
it with the ROS graph.

Command line: `python3 -m coaria.adapters.ros2.topic_map <id> [--ros-args]` prints the table or
the `--ros-args -r ...` arguments (to apply the same renames to another node).
"""
from __future__ import annotations

import hashlib
import json
import re
import sys
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path

FORMAT = "coaria.ros2.topic_map/0.1"
REPO_ROOT = Path(__file__).resolve().parents[4]
REMAP_DIR = REPO_ROOT / "configs" / "machine_io" / "remaps"
EVAL_PREFIX = "/coaria_eval"  # = config.EVAL_PREFIX (kept here so this module stays leaf)

# machine I/O sensor topics (`<ns>/sensors/<kind>/<name>`, docs/machine_io.md §7); the ROS
# conversions (machine_io.convert) use this same table
SENSOR_TOPIC_KIND = {"gnss": "gnss", "imu": "imu", "joint_encoder": "joint",
                     "wheel_speed": "wheel_speed", "gnss_heading": "gnss_heading",
                     "gnss_velocity": "gnss_velocity", "track_speed": "track_speed"}
SENSOR_MSG_TYPE = {"gnss": "sensor_msgs/msg/NavSatFix", "imu": "sensor_msgs/msg/Imu",
                   "joint_encoder": "sensor_msgs/msg/JointState",
                   "wheel_speed": "geometry_msgs/msg/TwistWithCovarianceStamped",
                   "gnss_heading": "sensor_msgs/msg/Imu",
                   "gnss_velocity": "geometry_msgs/msg/TwistWithCovarianceStamped",
                   "track_speed": "geometry_msgs/msg/TwistWithCovarianceStamped"}

# absolute ROS 2 topic name: tokens of [A-Za-z0-9_], not starting with a digit, no "__"
_TOKEN = r"[A-Za-z_][A-Za-z0-9_]*"
_NAME_RE = re.compile(rf"^(/{_TOKEN})+$")


def valid_topic_name(name: str) -> bool:
    """Absolute ROS 2 topic name (rcl rules, tilde / substitutions not allowed)."""
    return isinstance(name, str) and bool(_NAME_RE.match(name)) and "__" not in name


def sensor_topic_name(ns: str, sensor_type: str, name: str) -> str:
    """`<ns>/sensors/<kind>/<name>` (KeyError for a type without a topic)."""
    return f"{ns.rstrip('/')}/sensors/{SENSOR_TOPIC_KIND[sensor_type]}/{name}"


def camera_topic_name(ns: str, cam: str, leaf: str) -> str:
    return f"{ns.rstrip('/')}/sensors/camera/{cam}/{leaf}"  # = sensor_convert.camera_topic


def lidar_topic_name(ns: str, name: str) -> str:
    return f"{ns.rstrip('/')}/sensors/lidar/{name}"  # = sensor_convert.lidar_topic


@dataclass(frozen=True)
class Remap:
    source: str  # the bridge's (COARIA) name
    target: str  # the name in the real stack (provisional / example)
    type: str  # ROS type, e.g. sensor_msgs/msg/NavSatFix (documentation; checked in Docker)
    note: str = ""


@dataclass(frozen=True)
class TopicMap:
    id: str
    version: str
    namespace: str  # "/wl": the bridge's --machine must give this namespace
    provisional: bool
    doc: str
    remaps: tuple[Remap, ...]
    kept: tuple[tuple[str, str], ...]  # (topic, reason): COARIA names kept on purpose
    not_simulated: tuple[tuple[str, str], ...]  # (real sensor / topic, reason)
    intended: Mapping[str, object]  # the bridge options the table was written for
    sha256: str

    @property
    def full_id(self) -> str:
        return f"{self.id}/{self.version}"

    def ros_args(self, active: Iterable[str] | None = None) -> list[str]:
        """`--ros-args -r <from>:=<to> ...` (only the sources in `active` if given)."""
        keep = None if active is None else set(active)
        out = ["--ros-args"]
        for r in self.remaps:
            if keep is None or r.source in keep:
                out += ["-r", f"{r.source}:={r.target}"]
        return out

    def mapping(self) -> dict[str, str]:
        return {r.source: r.target for r in self.remaps}

    def check_against(self, published: Iterable[str]) -> tuple[tuple[Remap, ...],
                                                                 tuple[Remap, ...]]:
        """(active, inactive) entries for the topics the bridge creates (`published`).
        ValueError if a target equals a published topic that stays under its own name."""
        pub = set(published)
        sources = {r.source for r in self.remaps}
        clash = sorted(r.target for r in self.remaps if r.target in pub - sources)
        if clash:
            raise ValueError(f"topic map {self.full_id}: targets {clash} collide with topics "
                             "the bridge publishes under that name")
        active = tuple(r for r in self.remaps if r.source in pub)
        return active, tuple(r for r in self.remaps if r.source not in pub)


def _canonical_sha256(d: object) -> str:
    return hashlib.sha256(json.dumps(d, sort_keys=True, separators=(",", ":"),
                                     ensure_ascii=False).encode()).hexdigest()


def _strict(d: object, path: str, required: set[str], optional: set[str]) -> Mapping:
    if not isinstance(d, Mapping):
        raise ValueError(f"{path}: expected a mapping")  # noqa: TRY004
    missing = required - set(d)
    if missing:
        raise ValueError(f"{path}: missing keys {sorted(missing)}")
    unknown = set(d) - required - optional
    if unknown:
        raise ValueError(f"{path}: unknown keys {sorted(unknown)}")
    return d


def _pairs(items: object, path: str, key: str) -> tuple[tuple[str, str], ...]:
    if items is None:
        return ()
    if not isinstance(items, list):
        raise ValueError(f"{path}: expected a list")  # noqa: TRY004
    out = []
    for i, it in enumerate(items):
        e = _strict(it, f"{path}[{i}]", {key, "reason"}, set())
        out.append((str(e[key]), str(e["reason"])))
    return tuple(out)


def topic_map_from_mapping(d: Mapping, *, source: str = "<mapping>") -> TopicMap:
    """Validate a parsed table (see the module doc for the rules)."""
    try:
        top = _strict(d, "", {"format", "topic_map", "remaps"},
                      {"kept", "not_simulated"})
        if top["format"] != FORMAT:
            raise ValueError(f"format must be {FORMAT!r}, got {top['format']!r}")
        h = _strict(top["topic_map"], "topic_map", {"id", "version", "namespace",
                                                    "provisional"}, {"doc", "intended_for"})
        ns = str(h["namespace"])
        if not valid_topic_name(ns) or ns.count("/") != 1:
            raise ValueError(f"topic_map.namespace must be one absolute token like '/wl', "
                             f"got {ns!r}")
        if not isinstance(h["provisional"], bool):
            raise ValueError("topic_map.provisional must be true / false")  # noqa: TRY004
        intended = h.get("intended_for") or {}
        _strict(intended, "topic_map.intended_for", set(),
                {"machine_io_profile", "sensor_suite", "cameras", "lidars", "model"})
        if not isinstance(top["remaps"], list) or not top["remaps"]:
            raise ValueError("remaps: expected a non-empty list")
        remaps = []
        for i, it in enumerate(top["remaps"]):
            e = _strict(it, f"remaps[{i}]", {"from", "to", "type"}, {"note"})
            r = Remap(str(e["from"]), str(e["to"]), str(e["type"]), str(e.get("note", "")))
            for what, name in (("from", r.source), ("to", r.target)):
                if not valid_topic_name(name):
                    raise ValueError(f"remaps[{i}].{what}: invalid ROS topic name {name!r}")
                if name == EVAL_PREFIX or name.startswith(EVAL_PREFIX + "/"):
                    raise ValueError(f"remaps[{i}].{what}: {name!r} is under the evaluation "
                                     f"namespace {EVAL_PREFIX} (ground truth is never renamed)")
            if not r.target.startswith(ns + "/"):
                raise ValueError(f"remaps[{i}].to: {r.target!r} is not under {ns}")
            if r.source == r.target:
                raise ValueError(f"remaps[{i}]: from == to ({r.source!r})")
            if not re.match(r"^[A-Za-z0-9_]+/msg/[A-Za-z0-9_]+$", r.type):
                raise ValueError(f"remaps[{i}].type: expected pkg/msg/Type, got {r.type!r}")
            remaps.append(r)
        for what, vals in (("from", [r.source for r in remaps]),
                           ("to", [r.target for r in remaps])):
            dup = sorted({v for v in vals if vals.count(v) > 1})
            if dup:
                raise ValueError(f"remaps: repeated '{what}' names {dup}")
        both = sorted({r.source for r in remaps} & {r.target for r in remaps})
        if both:
            raise ValueError(f"remaps: names {both} are both a source and a target (chains "
                             "are not allowed)")
        kept = _pairs(top.get("kept"), "kept", "topic")
        mapped = {r.source for r in remaps}
        for t, _ in kept:
            if t in mapped:
                raise ValueError(f"kept: {t!r} is also remapped")
        return TopicMap(
            id=str(h["id"]), version=str(h["version"]), namespace=ns,
            provisional=h["provisional"], doc=str(h.get("doc", "")), remaps=tuple(remaps),
            kept=kept, not_simulated=_pairs(top.get("not_simulated"), "not_simulated", "real"),
            intended=dict(intended), sha256=_canonical_sha256(d))
    except (KeyError, TypeError, ValueError) as e:
        raise ValueError(f"{source}: {e}") from None


def find_topic_map(id_or_path: str) -> Path:
    """`configs/machine_io/remaps/<id>.yaml` ("<id>" or "<id>/<version>") or a YAML path."""
    p = Path(id_or_path)
    if p.suffix in (".yaml", ".yml"):
        if not p.is_file():
            raise FileNotFoundError(f"topic map file not found: {id_or_path}")
        return p
    tid = id_or_path.split("/", 1)[0]
    if not re.match(r"^[A-Za-z0-9_]+$", tid):
        raise ValueError(f"invalid topic map id {id_or_path!r}")
    q = REMAP_DIR / f"{tid}.yaml"
    if not q.is_file():
        known = sorted(x.stem for x in REMAP_DIR.glob("*.yaml"))
        raise ValueError(f"unknown topic map {id_or_path!r} (shipped: {known})")
    return q


def load_topic_map(id_or_path: str) -> TopicMap:
    """Load and validate a table; "<id>/<version>" must match the file's version."""
    import yaml
    path = find_topic_map(id_or_path)
    with open(path, encoding="utf-8") as f:
        try:
            d = yaml.safe_load(f)
        except yaml.YAMLError as e:
            raise ValueError(f"topic map {path}: {e}") from e
    tm = topic_map_from_mapping(d, source=str(path))
    if "/" in id_or_path and not id_or_path.endswith((".yaml", ".yml")) \
            and id_or_path != tm.full_id:
        raise ValueError(f"topic map {id_or_path!r}: the file is {tm.full_id}")
    return tm


def sensor_topics(ns: str, *, lockstep: bool, suite=None, cameras=(), depth_cameras=(), lidars=(),
                  transport: str = "raw") -> dict[str, str]:
    """Topics (name -> ROS type) of the sensors of the machine with the namespace `ns`."""
    out: dict[str, str] = {}
    if suite is not None:
        for s in suite.sensors:
            if s.supported and s.type in SENSOR_TOPIC_KIND:
                out[sensor_topic_name(ns, s.type, s.name)] = SENSOR_MSG_TYPE[s.type]
        out[f"{ns}/machine_io/info"] = "coaria_io_msgs/msg/MachineIoInfo"
        out[f"{ns}/machine_io/status"] = "diagnostic_msgs/msg/DiagnosticStatus"
        if lockstep:
            out[f"{ns}/machine_io/sensor_sync"] = "coaria_io_msgs/msg/SensorSync"
    elif lockstep and (cameras or lidars):
        out[f"{ns}/sensors/sync"] = "coaria_io_msgs/msg/SensorSync"
    for cam in cameras:
        if transport == "raw":
            out[camera_topic_name(ns, cam, "image_raw")] = "sensor_msgs/msg/Image"
        elif transport in ("h264", "hevc"):
            out[camera_topic_name(ns, cam, "image_raw/ffmpeg")] = \
                "ffmpeg_image_transport_msgs/msg/FFMPEGPacket"
        else:
            leaf = "image_raw/zstd" if transport == "zstd" else "image_raw/compressed"
            out[camera_topic_name(ns, cam, leaf)] = "sensor_msgs/msg/CompressedImage"
        out[camera_topic_name(ns, cam, "camera_info")] = "sensor_msgs/msg/CameraInfo"
        out[camera_topic_name(ns, cam, "frame_info")] = "coaria_io_msgs/msg/SensorFrameInfo"
    for cam in depth_cameras:
        out[camera_topic_name(ns, cam, "depth")] = "sensor_msgs/msg/Image"
    for name in lidars:
        t = lidar_topic_name(ns, name)
        out[t] = "sensor_msgs/msg/PointCloud2"
        out[f"{t}/frame_info"] = "coaria_io_msgs/msg/SensorFrameInfo"
    return out


def scene_topics(names: Iterable[str], setups: Mapping[str, object], *, lockstep: bool,
                 clock: bool = True, joint_states: bool = True, tf_static: bool = False,
                 transport: str = "raw") -> dict[str, str]:
    """`published_topics` for the scene bridge: `names` of the machines, `setups` those with
    sensors (`coaria.core.sensors.SensorSetup`)."""
    out = {"/sim/bridge_status": "diagnostic_msgs/msg/DiagnosticStatus"}
    if clock:
        out["/clock"] = "rosgraph_msgs/msg/Clock"
    if tf_static:
        out["/tf_static"] = "tf2_msgs/msg/TFMessage"
    for n in names:
        out |= {f"/{n}/command": "coaria_msgs/msg/MachineCommand",
                f"/{n}/feedback": "coaria_msgs/msg/MachineFeedback"}
        if joint_states:
            out[f"/{n}/joint_states"] = "sensor_msgs/msg/JointState"
        if (s := setups.get(n)) is not None:
            out |= sensor_topics(f"/{n}", lockstep=lockstep, suite=s.suite, cameras=s.cameras,
                                 depth_cameras=s.depth_cameras, lidars=s.lidars,
                                 transport=transport)
    return out


def scene_remaps(tables: Iterable[TopicMap], names: Iterable[str], published: Iterable[str]
                 ) -> tuple[tuple[Remap, ...], tuple[Remap, ...]]:
    """(active, inactive) entries of one table per machine (`namespace` = `/<name>`).
    ValueError for a table without its machine, two for one machine, or a collision."""
    tables, names, published = tuple(tables), tuple(names), set(published)
    seen: set[str] = set()
    for t in tables:
        if t.namespace.removeprefix("/") not in names:
            raise ValueError(f"topic map {t.full_id}: no machine for its namespace {t.namespace} "
                             f"(machines: {', '.join(names)})")
        if t.namespace in seen:
            raise ValueError(f"two topic maps for {t.namespace}")
        seen.add(t.namespace)
        other = [r.source for r in t.remaps if not r.source.startswith(t.namespace + "/")]
        if other:
            raise ValueError(f"topic map {t.full_id}: {other} are not topics of {t.namespace}")
    pairs = [t.check_against(published) for t in tables]
    return (tuple(r for active, _ in pairs for r in active),
            tuple(r for _, rest in pairs for r in rest))


def published_topics(cfg, suite=None) -> dict[str, str]:
    """Topics (name -> ROS type) the rclpy SIM bridge creates for the BridgeConfig `cfg` and
    its sensor suite `suite` (a `coaria.core.sensors.SensorSuite` or None): publishers and
    the command subscription; services and the evaluation topic are not listed."""
    ns = f"/{cfg.machine}"
    lockstep = getattr(cfg.mode, "value", cfg.mode) == "ros2_lockstep"
    out = {f"{ns}/command": "coaria_msgs/msg/MachineCommand",
           f"{ns}/feedback": "coaria_msgs/msg/MachineFeedback",
           f"{ns}/bridge_status": "diagnostic_msgs/msg/DiagnosticStatus"}
    if cfg.publish_clock:
        out["/clock"] = "rosgraph_msgs/msg/Clock"
    if cfg.publish_joint_states and not cfg.machine_io_profile:
        out[f"{ns}/joint_states"] = "sensor_msgs/msg/JointState"
    out |= sensor_topics(ns, lockstep=lockstep, suite=suite, cameras=cfg.cameras,
                         depth_cameras=cfg.depth_cameras, lidars=cfg.lidars,
                         transport=getattr(cfg, "camera_transport", "raw"))
    if cfg.publish_tf_static:
        out["/tf_static"] = "tf2_msgs/msg/TFMessage"
    return out


def main(argv: list[str] | None = None) -> int:
    import argparse
    p = argparse.ArgumentParser(description="Print a SIM topic remap table (provisional).")
    p.add_argument("table", help="id (configs/machine_io/remaps) or YAML path")
    p.add_argument("--ros-args", dest="ros_args", action="store_true",
                   help="print the `--ros-args -r from:=to ...` arguments only")
    a = p.parse_args(argv)
    try:
        tm = load_topic_map(a.table)
    except (ValueError, FileNotFoundError) as e:
        print(f"topic map: {e}", file=sys.stderr)
        return 2
    if a.ros_args:
        print(" ".join(tm.ros_args()))
        return 0
    print(f"{tm.full_id} (namespace {tm.namespace}, provisional={tm.provisional}, "
          f"sha256 {tm.sha256[:12]})")
    for r in tm.remaps:
        print(f"  {r.source} -> {r.target}  [{r.type}]")
    for t, why in tm.kept:
        print(f"  kept {t}: {why}")
    for t, why in tm.not_simulated:
        print(f"  not simulated {t}: {why}")
    return 0


if __name__ == "__main__":
    sys.exit(main())


__all__ = ["EVAL_PREFIX", "FORMAT", "REMAP_DIR", "SENSOR_MSG_TYPE", "SENSOR_TOPIC_KIND", "Remap",
           "TopicMap", "camera_topic_name", "find_topic_map", "lidar_topic_name",
           "load_topic_map", "published_topics", "scene_remaps", "scene_topics", "sensor_topic_name",
           "sensor_topics", "topic_map_from_mapping",
           "valid_topic_name"]
