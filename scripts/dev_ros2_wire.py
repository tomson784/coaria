#!/usr/bin/env python3
"""What the SIM bridges send, for refactors (developer tool): record it for short scripted runs and
compare two recordings.

  scripts/dev_ros2_wire.py capture --label base [--only GLOB] [--shard 1/3]
  scripts/dev_ros2_wire.py diff base new          # exit 1 on a difference
  scripts/dev_ros2_wire.py list

Runs where rclpy, coaria_msgs, coaria_io_msgs and (video) ffmpeg_image_transport_msgs are
importable, on the SIM domain. Every case runs in its own process against a bridge in that process
and a client that calls its services, one after the other: the cases use the same topic names. To run
them at the same time, give each container a part (`--shard`). Recorded in outputs/ros2_wire/<label>/<case>.json:
- `endpoints`: publishers, subscriptions and services of the bridge node: name in the graph, type,
  and (not of the services) history, depth, reliability and durability of the QoS;
- `messages` (lockstep): every message the bridge handed to a publisher, in order: topic and
  sha256 of its field values; the text of the small ones, to read a difference;
- `responses` (lockstep): the same for the service responses.

Not compared, because it holds wall-clock values or depends on them: the values of the statistics
in bridge_status (its keys are), and the messages of the realtime cases (only their endpoints)."""
from __future__ import annotations

import argparse
import fnmatch
import hashlib
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "ros2_wire"
SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
RES = (96, 64)
TEXT_MAX = 6000  # characters of a message kept as text
STEPS, TICKS = 4, 10  # per episode; two episodes

MOCK_CAM = {"cameras": ("ego", "side"), "camera_res": RES, "depth_cameras": ("ego",),
            "lidars": ("roof",), "publish_tf_static": True}
WL = {"backend": "genesis", "model": "cad_wl", "grain_pool": 0, "cameras": ("ego",),
      "camera_res": RES, "lidars": ("roof",), "publish_tf_static": True, "scenery": False}
BACKHOE = {"backend": "genesis", "model": "cad_backhoe", "machine": "digger", "grain_pool": 0,
           "joint_converter": "sample_skid_drive", "sensor_suite": "cad_backhoe_basic/0.1",
           "cameras": ("ego",), "camera_res": RES, "depth_cameras": ("ego",), "lidars": ("roof",),
           "publish_tf_static": True, "scenery": False}
PROFILE = {"machine": "wl", "machine_io_profile": "cad_wl_canonical",
           "sensor_suite": "cad_wl_multi_sensor/0.1"}
TRANSPORTS = ("jpeg", "png", "zstd", "h264", "hevc")
# case -> settings of BridgeConfig
SINGLE = {
    "mock": {},
    "mock_sensors": MOCK_CAM,
    "mock_xyzirt": {"lidars": ("roof",), "lidar_fields": "xyzirt"},
    **{f"mock_{t}": {**MOCK_CAM, "camera_transport": t} for t in TRANSPORTS},
    "mock_profile": {**PROFILE, "publish_tf_static": True},
    "wl": WL,
    "wl_profile": {**WL, **PROFILE, "lidars": ("roof", "rear"), "topic_map": "wl_example_names"},
    "backhoe": BACKHOE,
    "backhoe_kinematic": {**BACKHOE, "motion": "kinematic", "joint_converter": "identity"},
}
SCENE_MACHINES = ({"name": "a", "model": "cad_backhoe", "pose": {"x": 0.0, "y": 0.0},
                   "lidars": ["roof"], "sensor_suite": "cad_backhoe_basic"},
                  {"name": "c", "model": "cad_wl", "pose": {"x": 0.0, "y": -8.0},
                   "lidars": ["roof", "rear"]},
                  {"name": "d", "model": "cad_dozer", "pose": {"x": 12.0, "y": 0.0}})
SCENE = {"cameras": ("ego_a", "ego_c"), "camera_res": RES, "all_images": True, "scenery": False,
         "contacts": False, "lidar_objects": "scene"}
SCENES = {
    "scene": {"motion": "kinematic", **SCENE},
    "scene_dynamic": {"motion": "dynamic", **SCENE},
    "scene_mock": None,
    "scene_options": {"motion": "kinematic", **SCENE, "depth_cameras": ("ego_a",),
                      "converters": {"a": "sample_skid_drive", "c": "sample_wl_drive"}},
}
SCENE_OPTIONS = {"scene_options": "h264"}  # case -> transport of the images
REALTIME = ("mock_sensors", "mock_jpeg", "mock_h264", "scene", "scene_options")
CASES = (*SINGLE, *SCENES, *(f"{c}_realtime" for c in REALTIME))


# --------------------------------------------------------------------------- recording
def qos_of(q) -> dict:
    return {"history": q.history.name, "depth": q.depth, "reliability": q.reliability.name,
            "durability": q.durability.name}


class Tap:
    """Wraps `create_*` and `publish` of rclpy: the endpoints and messages of the bridge nodes."""

    def __init__(self) -> None:
        self.endpoints: list[dict] = []
        self.messages: list[dict] = []
        self.keep = True
        self._lock = threading.Lock()
        self._topics: dict[int, str] = {}

    def install(self) -> None:
        from rclpy.node import Node
        from rclpy.publisher import Publisher
        tap, publish = self, Publisher.publish

        def wrap(kind: str, create):
            def made(node, type_, name, *a, **kw):
                e = create(node, type_, name, *a, **kw)
                if node.get_name().startswith("coaria_"):
                    full = e.topic_name if kind != "service" else e.srv_name
                    if not full.startswith("/rosout") and "parameter" not in full:
                        tap.endpoints.append({
                            "kind": kind, "name": full,
                            "type": f"{type_.__module__.split('.')[0]}/{type_.__name__}",
                            **({} if kind == "service" else {"qos": qos_of(e.qos_profile)})})
                        if kind == "publisher":
                            tap._topics[id(e)] = full
                return e
            return made

        for kind in ("publisher", "subscription", "service"):
            setattr(Node, f"create_{kind}", wrap(kind, getattr(Node, f"create_{kind}")))

        def recorded(pub, msg):
            topic = tap._topics.get(id(pub))
            if topic is not None and tap.keep:
                with tap._lock:
                    tap.messages.append({"topic": topic, **digest(msg)})
            return publish(pub, msg)
        Publisher.publish = recorded


def feed(h, v) -> int:
    """The value of a field into the hash `h` (not the serialized message: its padding bytes are
    not set); the bytes fed."""
    if hasattr(v, "get_fields_and_field_types"):
        return sum(feed(h, name) + feed(h, getattr(v, name))
                   for name in v.get_fields_and_field_types())
    if hasattr(v, "tobytes"):  # array.array, numpy
        raw = v.tobytes()
    elif isinstance(v, (list, tuple)):
        return feed(h, len(v)) + sum(feed(h, x) for x in v)
    else:
        raw = v if isinstance(v, bytes) else repr(v).encode()
    h.update(len(raw).to_bytes(8, "little") + raw)
    return len(raw)


def digest(msg) -> dict:
    from diagnostic_msgs.msg import DiagnosticStatus
    if isinstance(msg, DiagnosticStatus) and "machine_io" not in msg.name:
        return {"status": [int.from_bytes(msg.level, "little") if isinstance(msg.level, bytes)
                           else int(msg.level), msg.name, msg.message, msg.hardware_id],
                "keys": [v.key for v in msg.values]}
    h = hashlib.sha256()
    n = feed(h, msg)
    out = {"type": type(msg).__name__, "sha256": h.hexdigest(), "bytes": n}
    if n < TEXT_MAX // 2:
        out["text"] = str(msg)[:TEXT_MAX]
    return out


# --------------------------------------------------------------------------- the runs
class Caller:
    """A client node in a context of its own."""

    def __init__(self) -> None:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        self.context = Context()
        rclpy.init(context=self.context, domain_id=int(SIM_ENV["ROS_DOMAIN_ID"]))
        self.node = Node("wire_client", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.responses: list[dict] = []

    def call(self, client, req):
        if not client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError(f"{client.srv_name}: no service")
        fut = client.call_async(req)
        self.executor.spin_until_future_complete(fut, timeout_sec=120.0)
        if not fut.done():
            raise RuntimeError(f"{client.srv_name}: no answer")
        self.responses.append({"service": client.srv_name, **digest(fut.result())})
        return fut.result()

    def close(self) -> None:
        import rclpy
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


def inputs_of(schema, k: int) -> dict[str, float]:
    """A small deflection of every continuous input, of changing sign."""
    out = {}
    for i, c in enumerate(schema.inputs):
        if c.discrete is None:
            side = (c.hi if (i + k) % 2 else c.lo) - c.neutral
            out[c.name] = c.neutral + 0.15 * side
    return out


def message(schema, fb, sequence: int, k: int):
    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.core.contracts import ClockDomain, Stamp
    st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
    return command_to_msg(schema.command(st, st.ns + 500_000_000, sequence, **inputs_of(schema, k)))


def drive(cl: Caller, bridge, schemas: dict, single: str) -> None:
    """Two episodes: commands with the request, one by topic, a refused one, steps without. In
    lockstep the bridge publishes a step before it takes the next, so the order repeats."""
    from coaria_msgs.msg import MachineCommand
    from coaria_msgs.srv import Reset, Step
    if single:
        step = cl.node.create_client(Step, f"/{single}/step")
        reset = cl.node.create_client(Reset, f"/{single}/reset")
        reset_type = Reset
    else:
        from coaria_msgs.srv import SceneReset, SceneStep
        step = cl.node.create_client(SceneStep, "/sim/step")
        reset = cl.node.create_client(SceneReset, "/sim/reset")
        reset_type = SceneReset
    name = next(iter(schemas))
    topic = cl.node.create_publisher(MachineCommand, f"/{name}/command", 10)
    t_end = time.monotonic() + 20.0
    while not topic.get_subscription_count():
        if time.monotonic() > t_end:
            raise RuntimeError("command topic not matched")
        time.sleep(0.02)
    from coaria.adapters.ros2.first_call import wait_step_answers
    if not wait_step_answers(step, lambda fut, s: cl.executor.spin_until_future_complete(
            fut, timeout_sec=s), 20.0):
        raise RuntimeError(f"{step.srv_name}: no answer")
    time.sleep(0.3)  # matched on both sides

    def do_step(msgs: dict, wait: int = 0):
        if single:
            req = Step.Request(ticks=TICKS, with_command=bool(msgs))
            if msgs:
                req.command = msgs[single]
            if wait:
                req.wait, req.wait_sequence, req.wait_timeout_s = True, wait, 10.0
            res = cl.call(step, req)
            return {single: res.feedback}
        req = SceneStep.Request(ticks=TICKS)
        req.machines, req.commands = list(msgs), list(msgs.values())
        if wait:
            req.wait_machines, req.wait_sequences = [name], [wait]
            req.wait_timeout_s = 10.0
        res = cl.call(step, req)
        return dict(zip(res.machines, res.feedback, strict=True))

    for seed in (3, 4):
        res = cl.call(reset, reset_type.Request(seed=seed))
        if not res.success:
            raise RuntimeError(res.message)
        fb = {single: res.feedback} if single else dict(zip(res.machines, res.feedback,
                                                            strict=True))
        for k in range(STEPS):
            fb = do_step({n: message(s, fb[n], k + 1, k) for n, s in schemas.items()})
        fb = do_step({})
        topic.publish(message(schemas[name], fb[name], 50, 1))
        fb = do_step({}, wait=50)
        fb = do_step({name: message(schemas[name], fb[name], 2, 1)})  # an old sequence: refused
    do_step({})


def run_case(case: str, path: Path) -> None:
    os.environ.update(SIM_ENV)
    sys.path.insert(0, str(ROOT / "src"))
    from coaria import local_models
    local_models.load_manifest = lambda *a, **k: {}  # public models only
    tap = Tap()
    tap.install()
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    lockstep = not case.endswith("_realtime")
    base = case.removesuffix("_realtime")
    mode = BridgeMode.LOCKSTEP if lockstep else BridgeMode.REALTIME
    if base in SINGLE:
        from coaria.adapters.ros2.bridge import SimBridge
        cfg = BridgeConfig(mode=mode, status_period_s=1e6, **SINGLE[base])
        bridge, single = SimBridge(cfg), cfg.machine
        schemas = {single: bridge.schema}
    else:
        from coaria.adapters.ros2.scene_bridge import SceneBridge
        from coaria.adapters.ros2.scene_config import SceneBridgeConfig, make_scene
        settings = SCENES[base]
        scene = make_scene("mock" if settings is None else "genesis", SCENE_MACHINES,
                           **{"out_dir": str(path.parent / "tmp" / case), **(settings or {})})
        more = {}
        if base in SCENE_OPTIONS:
            from coaria.adapters.ros2.camera_encode import CameraTransport
            more["transport"] = CameraTransport(SCENE_OPTIONS[base])
        bridge = SceneBridge(scene, SceneBridgeConfig(
            mode=mode, status_period_s=1e6, publish_tf_static=settings is not None, **more))
        single, schemas = "", {n: m.schema for n, m in scene.machines.items()}
    t0 = time.monotonic()
    out: dict = {"case": case}
    with bridge:
        if lockstep:
            cl = Caller()
            try:
                drive(cl, bridge, schemas, single)
            finally:
                cl.close()
            out["responses"] = cl.responses
        else:
            time.sleep(0.5)
        if bridge.failed:
            raise RuntimeError(bridge.failed)
    out["endpoints"] = sorted(tap.endpoints, key=lambda e: (e["kind"], e["name"]))
    if lockstep:
        out["messages"] = tap.messages
    path.write_text(json.dumps(out, indent=1), encoding="utf-8")
    print(f"{case}: {len(out['endpoints'])} endpoints, {len(tap.messages)} messages, "
          f"{time.monotonic() - t0:.0f} s", flush=True)


# --------------------------------------------------------------------------- command line
def capture(a) -> int:
    d = Path(a.out) / a.label
    k, n = (int(x) for x in a.shard.split("/"))
    names = [c for c in CASES if fnmatch.fnmatch(c, a.only)][k - 1::n]
    if not names:
        print(f"no case matches {a.only!r}", file=sys.stderr)
        return 2
    d.mkdir(parents=True, exist_ok=True)
    if not a.force and (old := [c for c in names if (d / f"{c}.json").exists()]):
        print(f"{d}: exists already: {', '.join(old)} (--force)", file=sys.stderr)
        return 2

    def one(case: str) -> bool:
        (d / f"{case}.json").unlink(missing_ok=True)  # a case that fails leaves no recording
        r = subprocess.run([sys.executable, __file__, "run", case, str(d / f"{case}.json")],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                           timeout=600, check=False)
        last = r.stdout.strip().splitlines()
        print(last[-1] if r.returncode == 0 and last else f"{case}: FAILED\n{r.stdout[-3000:]}",
              flush=True)
        return r.returncode == 0
    return min(1, sum(not one(c) for c in names))


def compare(x: list, y: list, what: str) -> list[str]:
    for i, (p, q) in enumerate(zip(x, y, strict=False)):
        if p != q:
            keys = [k for k in {**p, **q} if p.get(k) != q.get(k)]
            who = p.get("topic") or p.get("service") or p.get("name")
            show = "text" if "text" in keys else keys[0]
            head = f"{what} {i} ({who}): {', '.join(keys)}"
            return [f"{head}\n    - {str(p.get(show))[:1500]}\n    + {str(q.get(show))[:1500]}"]
    return [f"{what}: {len(x)} and {len(y)}"] if len(x) != len(y) else []


def diff(a) -> int:
    d0, d1 = Path(a.out) / a.base, Path(a.out) / a.new
    n0, n1 = ({p.stem for p in d.glob("*.json") if fnmatch.fnmatch(p.stem, a.only)}
              for d in (d0, d1))
    bad = 0
    for c in sorted(n0 | n1):
        if c not in n0 or c not in n1:
            print(f"{c}: only in {a.base if c in n0 else a.new}")
            bad += 1
            continue
        x, y = (json.loads((d / f"{c}.json").read_text()) for d in (d0, d1))
        out = []
        for part in ("endpoints", "responses", "messages"):
            out += compare(x.get(part, []), y.get(part, []), part)
        print(f"{c}: " + ("same" if not out else "DIFFERENT\n  " + "\n  ".join(out)))
        bad += bool(out)
    if not n0 | n1:
        print("nothing to compare", file=sys.stderr)
        return 2
    return 1 if bad else 0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Record and compare what the SIM bridges send.")
    p.add_argument("--out", default=str(OUT))
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("--label", required=True)
    c.add_argument("--only", default="*")
    c.add_argument("--shard", default="1/1", metavar="K/N", help="every N-th case from the K-th")
    c.add_argument("--force", action="store_true")
    f = sub.add_parser("diff")
    f.add_argument("base")
    f.add_argument("new")
    f.add_argument("--only", default="*")
    sub.add_parser("list")
    r = sub.add_parser("run")  # one case, in this process
    r.add_argument("case", choices=CASES)
    r.add_argument("path", type=Path)
    a = p.parse_args(argv)
    if a.cmd == "list":
        print("\n".join(CASES))
        return 0
    if a.cmd == "run":
        run_case(a.case, a.path)
        return 0
    return capture(a) if a.cmd == "capture" else diff(a)


if __name__ == "__main__":
    sys.exit(main())
