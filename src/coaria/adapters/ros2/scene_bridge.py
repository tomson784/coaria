"""SIM bridge of a scene with several machines: one node hosts a
`coaria.core.interfaces.SceneBackend` and gives every machine its own topics.

  python3 -m coaria.adapters.ros2.scene_bridge --config configs/sim/free_scene.toml

Per machine, under its name in the scene:
- `/<name>/command` (coaria_msgs/MachineCommand, subscribed): the joint-level inputs of its schema
- `/<name>/feedback` (coaria_msgs/MachineFeedback; transient-local depth 1), with the command
  counters of this machine
- `/<name>/joint_states` (sensor_msgs/JointState: the work joints)
- `/<name>/sensors/...`, `/<name>/machine_io/...`: camera, LiDARs and the sensors of a suite, for
  a machine that has them (`scene_sensors`)
For the whole scene:
- `/clock` (rosgraph_msgs/Clock): the one simulation time of all machines
- `/sim/step` (coaria_msgs/srv/SceneStep, lockstep only), `/sim/reset`
  (coaria_msgs/srv/SceneReset, both modes)
- `/sim/bridge_status` (diagnostic_msgs/DiagnosticStatus; transient-local depth 1)
- `/tf_static` (optional): the mounts of the sensors, frames named `<name>/<frame>`
No ground truth is published. A remap table per machine (`topic_map`) can rename its topics.

Modes, as in `bridge` (one machine per process):
- ros2_realtime: a physics thread steps the scene one tick per period of the wall clock and never
  waits on ROS. The latest command of every machine wins (`LatestSlot`; the replaced ones are
  counted), and so does the latest set of feedback. Compressed images have a thread of their own.
- ros2_lockstep: the scene advances on the step service only. The topic commands of each machine
  wait in a bounded FIFO; the step applies them in arrival order, then the commands of the
  request, then steps all machines. The topics of a step are published after its response.

A command that a machine refuses is counted and named in its feedback. Any other error stops the
simulation: bridge_status turns ERROR, steps and resets are refused and `main` exits with 1.

Simulation only. `check_sim_domain` must pass before rclpy is initialised (SIM domain, localhost
discovery)."""
from __future__ import annotations

import signal
import sys
import threading
import traceback

from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
from coaria_msgs.srv import SceneReset, SceneStep
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from coaria.core.interfaces import MachinePort, SceneBackend

from .config import DomainError
from .host import BridgeHost, Channel, Observations, Output
from .qos import INFO_QOS, MAX_IO_STEP_TICKS
from .scene_config import (
    SCENE_NS,
    SceneBridgeConfig,
    bridge_config,
    check_names,
    describe,
    parse_args,
    scene_from_args,
    sensor_setups,
)
from .scene_sensors import Item, MachineSensorTopics
from .topic_map import load_topic_map, scene_remaps, scene_topics


class _MachineTopics(Channel):
    """The channel of one machine and its joint states."""

    def __init__(self, port: MachinePort, queue: int) -> None:
        super().__init__(port, queue)
        names = {c.name: i for i, c in enumerate(self.schema.outputs)}
        self.joints = [(j, i, names.get(f"{j}_velocity")) for n, i in names.items()
                       if (j := n.removesuffix("_position")) != n]
        self._js_pub = None

    def advertise_joints(self, node: Node) -> None:
        self._js_pub = node.create_publisher(JointState, f"/{self.port.name}/joint_states", 10)

    def publish(self, fb: MachineFeedbackMsg) -> None:
        self.fb_pub.publish(fb)
        if self._js_pub is not None and self.joints:
            js = JointState()
            js.header.stamp = fb.header.stamp
            js.name = [j for j, _, _ in self.joints]
            js.position = [fb.values[p] for _, p, _ in self.joints]
            if all(v is not None for _, _, v in self.joints):
                js.velocity = [fb.values[v] for _, _, v in self.joints]
            self._js_pub.publish(js)


class SceneBridge(BridgeHost):
    """Threads, commands, steps and resets: `host.BridgeHost`."""

    LABEL = "coaria scene bridge"

    def __init__(self, scene: SceneBackend, config: SceneBridgeConfig | None = None, *, env=None,
                 freeze_gc: bool = False) -> None:
        cfg = config or SceneBridgeConfig()
        check_names(scene.machines)
        super().__init__(scene, cfg, {n: _MachineTopics(m, cfg.lockstep_queue)
                                      for n, m in scene.machines.items()},
                         node_name="coaria_scene_bridge", status_topic=f"/{SCENE_NS}/bridge_status",
                         env=env, freeze_gc=freeze_gc)
        self.sensors = {n: MachineSensorTopics(n, s, scene.machines[n].schema)
                        for n, s in sensor_setups(scene).items()}
        self.topic_map_active = self.topic_map_inactive = ()
        if cfg.topic_maps:  # a table that does not fit is refused before the scene is built
            self.topic_map_active, self.topic_map_inactive = scene_remaps(
                [load_topic_map(t) for t in cfg.topic_maps], self.machines, scene_topics(
                    self.machines, {n: s.setup for n, s in self.sensors.items()},
                    lockstep=self.lockstep, clock=cfg.publish_clock,
                    joint_states=cfg.publish_joint_states, tf_static=cfg.publish_tf_static,
                    transport=getattr(cfg.transport, "transport", "raw")))
        self._first: dict[str, list[Item]] = {}  # lockstep: images of the start, with the first step

    def _ros_args(self) -> list[str] | None:
        rules = [x for r in self.topic_map_active for x in ("-r", f"{r.source}:={r.target}")]
        return ["--ros-args", *rules] if rules else None

    def _advertise(self, node: Node, obs: Observations, group) -> None:
        cfg = self.config
        if cfg.publish_joint_states:
            for m in self.machines.values():
                m.advertise_joints(node)
        for s in self.sensors.values():
            s.advertise(node, self.scene.tick_ns, self.lockstep, group, cfg.transport)
            s.publish_info(self.scene.stamp(), {r.source: r.target for r in self.topic_map_active})
        if cfg.publish_tf_static:
            self._tf_pub = node.create_publisher(TFMessage, "/tf_static", INFO_QOS)
            self._tf_pub.publish(TFMessage(
                transforms=[t for s in self.sensors.values() for t in s.transforms()]))

    def _services(self, node: Node, group) -> None:
        if self.lockstep:
            node.create_service(SceneStep, f"/{SCENE_NS}/step", self._on_step, callback_group=group)
        node.create_service(SceneReset, f"/{SCENE_NS}/reset", self._on_reset, callback_group=group)

    def _close_sensors(self) -> None:
        for s in self.sensors.values():
            s.close()

    # ----------------------------------------------------------------- services
    def _answer(self, res, message: str = "", fb: list[MachineFeedbackMsg] | None = None):
        res.success, res.message = not message, message
        if fb is not None:
            res.machines, res.feedback = list(self.machines), fb
        return res

    async def _on_reset(self, req: SceneReset.Request, res: SceneReset.Response):
        try:
            if self.failed is not None:
                return self._answer(res, f"bridge failed: {self.failed}")
            obs, fb = await self._reset_to(int(req.seed))
            if obs is None:
                return self._answer(res, f"bridge failed: {self.failed}" if self.failed
                                    else "the bridge is stopping")
            res.epoch = int(fb[0].epoch)
            return self._answer(res, fb=fb)
        except Exception as e:  # noqa: BLE001 - answer the call, never raise into the executor
            self._fail("reset service", e)
            return self._answer(res, f"bridge failed: {self.failed}")

    async def _on_step(self, req: SceneStep.Request, res: SceneStep.Response):
        try:
            if self.failed is not None:
                return self._answer(res, f"bridge failed: {self.failed}")
            message, notes, fb = self._check_request(req), [], None
            if not message:
                message, notes, fb = await self._advance(
                    int(req.ticks), list(zip(req.machines, req.commands, strict=True)),
                    {n: int(s) for n, s in zip(req.wait_machines, req.wait_sequences, strict=True)},
                    req.wait_timeout_s)
            if fb is None:
                fb = self._feedback(self.scene.observe())
            self._answer(res, message, fb)
            if not message:
                res.message = "; ".join(f"{n}: {x}" for n, x in notes)
            return res
        except Exception as e:  # noqa: BLE001 - answer the call, never raise into the executor
            self._fail("step service", e)
            return self._answer(res, f"bridge failed: {self.failed}")

    def _check_request(self, req: SceneStep.Request) -> str:
        """Why the request is refused; "" if it is well formed."""
        if req.ticks < 1:
            return "ticks must be >= 1"
        if self.sensors and req.ticks > MAX_IO_STEP_TICKS:
            return (f"ticks {req.ticks} > {MAX_IO_STEP_TICKS}: with sensors a step has at most "
                    f"{MAX_IO_STEP_TICKS} ticks (every message of a step fits the queues)")
        for what, names, values in (("machines and commands", req.machines, req.commands),
                                    ("wait_machines and wait_sequences", req.wait_machines,
                                     req.wait_sequences)):
            if len(names) != len(values):
                return f"{what} must have the same length ({len(names)}, {len(values)})"
            if len(set(names)) != len(names):
                return f"{what}: a machine is named twice"
            unknown = sorted(set(names) - set(self.machines))
            if unknown:
                return (f"unknown machine {', '.join(map(repr, unknown))} (choose from "
                        f"{', '.join(self.machines)})")
        return ""

    # ----------------------------------------------------------------- output
    def _apart(self) -> bool:
        return any(s.apart for s in self.sensors.values())

    def _publish_images(self) -> None:
        for s in self.sensors.values():
            if s.apart:
                s.publish_images(self._epoch)

    def _collect(self, obs: Observations) -> None:
        if not self.lockstep:
            for n, s in self.sensors.items():
                s.put(obs[n].sensors)
            if self._images is not None:  # not yet at the start: the first step wakes it
                self._image_wake.set()

    def _restarted(self, obs: Observations) -> None:
        self._first = {}
        self._collect(obs)

    def _output(self, obs: Observations, sensors: bool = True) -> Output:
        if not self.lockstep:
            if not sensors:
                self._collect(obs)
            items = {n: s.take() for n, s in self.sensors.items()} if sensors else {}
        else:  # every frame of the observations
            items = {n: self._first.get(n, []) + s.number(obs[n].sensors)
                     for n, s in self.sensors.items()}
            self._first = {} if sensors else items
        return self._feedback(obs), items if sensors else {}

    def _publish(self, output: Output) -> None:
        fb, items = output
        for n, x in items.items():
            self.sensors[n].publish(x, fb[0].stamp_ns, fb[0].epoch)
        for m, msg in zip(self.machines.values(), fb, strict=True):
            m.publish(msg)
        self._publish_clock(fb[0].stamp_ns)

    def stats(self) -> dict:
        out = super().stats()
        if self.sensors:
            ss = self.sensors.values()
            scans = [x["lidar"]["skipped"] for x in self.scene.sensor_stats().values()
                     if "lidar" in x]
            out |= {"sensors_published": sum(s.published for s in ss),
                    "sensors_overwritten": sum(s.overwritten for s in ss),
                    "sensors_dropped": sum(s.dropped for s in ss),
                    "lidar_skipped": sum(scans)}
            images = [x for s in ss if (x := s.image_stats()) is not None]
            if images:
                n = sum(x["encoded"] for x in images)
                out |= {"camera_transport": self.config.transport.transport, "camera_encoded": n,
                        "camera_encode_ms_mean": 1e3 * sum(x["encode_s"] for x in images)
                        / max(n, 1),
                        "camera_bytes_mean": sum(x["encoded_bytes"] for x in images) // max(n, 1)}
        return out

    def _publish_status(self, state: str = "") -> None:
        st, w = self.stats(), self._window()
        level, message = self._level(state, w["overruns"])
        if level == DiagnosticStatus.OK and st.get("sensors_dropped"):
            level, message = DiagnosticStatus.WARN, "sensor frames dropped"
        values = {"mode": self.config.mode.value, "machines": ",".join(self.machines),
                  "rtf": f"{w['rtf']:.3f}", "step_ms_window": f"{w['step_ms_mean']:.3f}",
                  **{k: f"{v:.3f}" if isinstance(v, float) else str(v) for k, v in st.items()}}
        self._status_pub.publish(DiagnosticStatus(
            level=level, name="coaria_scene_bridge", message=message, hardware_id="simulation",
            values=[KeyValue(key=k, value=v) for k, v in values.items()]))
        health = self.scene.sensor_stats() if self.sensors else {}
        for n, s in self.sensors.items():
            c = getattr(self.machines[n].port, "conversion", None)
            s.publish_status(health.get(n, {}).get("suite", {}), self.failed,
                             getattr(c, "counters", None), getattr(c, "last_reject", ""))


def main(argv: list[str] | None = None) -> int:
    a = parse_args(argv)
    try:
        cfg = bridge_config(a)
        scene = scene_from_args(a)
        bridge = SceneBridge(scene, cfg, freeze_gc=True)
    except (DomainError, ValueError, RuntimeError, FileNotFoundError) as e:
        print(f"coaria scene bridge refused to start: {a.config}: {e}", file=sys.stderr)
        return 2
    for line in describe(a, scene):
        print(f"coaria scene bridge: {line}", flush=True)
    for r in bridge.topic_map_active:
        print(f"coaria scene bridge: topic {r.source} -> {r.target}", flush=True)
    for r in bridge.topic_map_inactive:
        print(f"coaria scene bridge: not published, not renamed: {r.source}", flush=True)
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    print("coaria scene bridge: building the scene ...", flush=True)
    try:
        bridge.start()
    except Exception as e:  # noqa: BLE001 - report any start failure, exit 1
        print(f"coaria scene bridge failed to start: {type(e).__name__}: {e}", file=sys.stderr)
        traceback.print_exc()
        return 1
    print(f"coaria scene bridge: ready after {bridge.connect_s:.1f} s, "
          f"domain={bridge.domain_id} rmw={bridge.rmw} mode={cfg.mode.value}", flush=True)
    while not done.wait(0.2) and bridge.failed is None:
        pass
    bridge.stop()
    st = bridge.stats()
    print("coaria scene bridge: stopped, " + " ".join(
        f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}" for k, v in st.items()), flush=True)
    if bridge.failed is not None:
        print(f"coaria scene bridge: FAILED: {bridge.failed}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
