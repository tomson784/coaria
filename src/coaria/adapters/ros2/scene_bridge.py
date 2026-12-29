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

import math
import signal
import sys
import threading
import time
import traceback
from collections import deque
from collections.abc import Mapping
from typing import Self

import rclpy
from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
from coaria_msgs.srv import SceneReset, SceneStep
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock as RosClock
from rclpy.clock import ClockType
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from coaria.core.contracts import Observation
from coaria.core.interfaces import MachinePort, SceneBackend
from coaria.core.machine import MachineCommand

from .backend import freeze_gc_after_connect, unfreeze_gc
from .bridge import STOP_PHYSICS_WAIT_S
from .buffers import CLOSED, CommandFifo, LatestSlot, StaleEpochError
from .config import BridgeMode, DomainError, check_sim_domain
from .mapping import feedback_to_msg, msg_to_command, ns_to_time
from .qos import (
    CLOCK_QOS,
    FEEDBACK_QOS,
    INFO_QOS,
    LOCKSTEP_COMMAND_QOS,
    MAX_IO_STEP_TICKS,
    REALTIME_COMMAND_QOS,
    STATUS_QOS,
)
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

Observations = Mapping[str, Observation]
Output = tuple[list[MachineFeedbackMsg], dict[str, list[Item]]]  # what a step publishes


class _MachineTopics:
    """The topics and the command queue of one machine."""

    def __init__(self, port: MachinePort, queue: int) -> None:
        self.port, self.schema = port, port.schema
        self.slot: LatestSlot[MachineCommand] = LatestSlot()  # realtime
        self.fifo: CommandFifo[MachineCommand] = CommandFifo(queue)  # lockstep
        self._lock = threading.Lock()  # counters: executor and physics thread
        self.received = self.rejected = 0
        self.last_reject_reason = ""
        names = {c.name: i for i, c in enumerate(self.schema.outputs)}
        self.joints = [(j, i, names.get(f"{j}_velocity")) for n, i in names.items()
                       if (j := n.removesuffix("_position")) != n]

    def advertise(self, node: Node, cfg: SceneBridgeConfig, on_command, cmd_group,
                  pub_group) -> None:
        ns = f"/{self.port.name}"
        self._fb_pub = node.create_publisher(MachineFeedbackMsg, f"{ns}/feedback", FEEDBACK_QOS,
                                             callback_group=pub_group)
        self._js_pub = (node.create_publisher(JointState, f"{ns}/joint_states", 10)
                        if cfg.publish_joint_states else None)
        lockstep = cfg.mode is BridgeMode.LOCKSTEP
        node.create_subscription(MachineCommandMsg, f"{ns}/command", on_command,
                                 LOCKSTEP_COMMAND_QOS if lockstep else REALTIME_COMMAND_QOS,
                                 callback_group=cmd_group)

    def reject(self, reason: str) -> str:
        with self._lock:
            self.rejected += 1
            self.last_reject_reason = reason
        return reason

    def convert(self, msg: MachineCommandMsg) -> MachineCommand | None:
        with self._lock:
            self.received += 1
        try:
            return msg_to_command(msg, {self.schema.id: self.schema})
        except (ValueError, KeyError) as e:
            self.reject(f"seq {msg.sequence}: {e}")
            return None

    def apply(self, cmd: MachineCommand) -> bool:
        try:
            self.port.send_command(cmd)  # schema, clock / epoch, expiry, sequence
            return True
        except (ValueError, RuntimeError) as e:
            self.reject(f"seq {cmd.sequence}: {e}")
            return False

    def queue(self, msg: MachineCommandMsg, cmd: MachineCommand | None) -> None:
        """lockstep: a topic command into the FIFO. One of another epoch is refused and its
        sequence is not seen, so it cannot satisfy a wait of the new epoch."""
        try:
            if cmd is None:
                self.fifo.mark_seen(int(msg.sequence), int(msg.epoch))
            elif not self.fifo.put(cmd.sequence, cmd, cmd.stamp.epoch):
                self.reject(f"seq {cmd.sequence}: lockstep queue full ({self.fifo.maxlen})")
        except StaleEpochError as e:
            if cmd is not None:
                self.reject(str(e))

    def feedback(self, obs: Observation) -> MachineFeedbackMsg:
        with self._lock:
            received, rejected, reason = self.received, self.rejected, self.last_reject_reason
        return feedback_to_msg(obs.machine, self.schema, frame_id=self.port.name,
                               received=received, rejected=rejected,
                               overwritten=self.slot.overwritten, last_reject_reason=reason)

    def publish(self, fb: MachineFeedbackMsg) -> None:
        self._fb_pub.publish(fb)
        if self._js_pub is not None and self.joints:
            js = JointState()
            js.header.stamp = fb.header.stamp
            js.name = [j for j, _, _ in self.joints]
            js.position = [fb.values[p] for _, p, _ in self.joints]
            if all(v is not None for _, _, v in self.joints):
                js.velocity = [fb.values[v] for _, _, v in self.joints]
            self._js_pub.publish(js)


class SceneBridge:
    """Owns its rclpy Context, node, executor thread and (realtime) physics thread."""

    def __init__(self, scene: SceneBackend, config: SceneBridgeConfig | None = None, *, env=None,
                 freeze_gc: bool = False) -> None:
        """`freeze_gc`: as for `bridge.SimBridge`; the command line sets it."""
        self.config = cfg = config or SceneBridgeConfig()
        self.domain_id = check_sim_domain(env)  # raises DomainError before touching ROS
        check_names(scene.machines)
        self.scene = scene
        self.machines = {n: _MachineTopics(m, cfg.lockstep_queue)
                         for n, m in scene.machines.items()}
        self.sensors = {n: MachineSensorTopics(n, s, scene.machines[n].schema)
                        for n, s in sensor_setups(scene).items()}
        self.lockstep = cfg.mode is BridgeMode.LOCKSTEP
        self.topic_map_active = self.topic_map_inactive = ()
        if cfg.topic_maps:  # a table that does not fit is refused before the scene is built
            self.topic_map_active, self.topic_map_inactive = scene_remaps(
                [load_topic_map(t) for t in cfg.topic_maps], self.machines, scene_topics(
                    self.machines, {n: s.setup for n, s in self.sensors.items()},
                    lockstep=self.lockstep, clock=cfg.publish_clock,
                    joint_states=cfg.publish_joint_states, tf_static=cfg.publish_tf_static,
                    transport=getattr(cfg.transport, "transport", "raw")))
        self._freeze_gc, self._gc_frozen = freeze_gc, False
        self._stats_lock = threading.Lock()
        self.ticks = self.overruns = self.resyncs = self.resets = 0
        self.commands_flushed = 0  # pending at a reset
        self.step_s_sum = self.step_s_max = self.connect_s = 0.0  # step_s_max: per tick
        self._win = (0, 0.0, 0.0, 0)  # status window: ticks, step sum, wall, overruns
        self.failed: str | None = None  # first fatal error; nothing steps any more
        self._obs_slot: LatestSlot[Observations] = LatestSlot()
        self._pending: deque[Output] = deque()  # published after the response
        self._first: dict[str, list[Item]] = {}  # images of the start, with the first step
        self._waiters: list[tuple[dict[str, int], Future]] = []  # steps waiting for sequences
        # realtime reset: request -> physics thread -> `_on_ready`, which answers it
        self._reset_lock = threading.Lock()
        self._reset_req: tuple[int, Future] | None = None
        self._reset_done: deque[tuple[Future, Observations]] = deque()
        self._reset_fut: Future | None = None  # executor thread only
        self._stop = threading.Event()
        self._physics: threading.Thread | None = None
        self._spin: threading.Thread | None = None
        self._images: threading.Thread | None = None  # realtime, compressed images
        self._image_wake = threading.Event()
        self._epoch = 0  # of the latest observation
        self.context: Context | None = None
        self.node: Node | None = None
        self.executor: SingleThreadedExecutor | None = None
        self._status_pub = self._status_guard = None
        self.rmw = ""

    # ----------------------------------------------------------------- lifecycle
    def start(self) -> SceneBridge:
        # the scene first: a long build leaves no half-started node on ROS
        t0 = time.monotonic()
        self.scene.connect()
        self.connect_s = time.monotonic() - t0
        if self._freeze_gc:
            self._gc_frozen = freeze_gc_after_connect()
        try:
            self._start_ros()
        except BaseException:
            self.stop()
            raise
        return self

    def _start_ros(self) -> None:
        cfg = self.config
        obs = self.scene.observe()
        self._check(obs)
        for m in self.machines.values():
            m.fifo.set_epoch(self.scene.stamp().epoch)
        self._epoch = self.scene.stamp().epoch
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain_id,
                   signal_handler_options=SignalHandlerOptions.NO)
        self.rmw = rclpy.get_rmw_implementation_identifier()
        remaps = {r.source: r.target for r in self.topic_map_active}
        rules = [x for a, b in remaps.items() for x in ("-r", f"{a}:={b}")]
        node = self.node = Node("coaria_scene_bridge", context=self.context,
                                cli_args=["--ros-args", *rules] if rules else None)
        cmd_group, srv_group, pub_group = (MutuallyExclusiveCallbackGroup() for _ in range(3))
        for m in self.machines.values():
            m.advertise(node, cfg, self._guarded("command", self._command_callback(m)),
                        cmd_group, pub_group)
        for s in self.sensors.values():
            s.advertise(node, self.scene.tick_ns, self.lockstep, pub_group, cfg.transport)
            s.publish_info(self.scene.stamp(), remaps)
        if cfg.publish_tf_static:
            self._tf_pub = node.create_publisher(TFMessage, "/tf_static", INFO_QOS)
            self._tf_pub.publish(TFMessage(
                transforms=[t for s in self.sensors.values() for t in s.transforms()]))
        self._clock_pub = (node.create_publisher(Clock, "/clock", CLOCK_QOS)
                           if cfg.publish_clock else None)
        self._status_pub = node.create_publisher(
            DiagnosticStatus, f"/{SCENE_NS}/bridge_status", STATUS_QOS, callback_group=pub_group)
        status_cb = self._guarded("status", self._on_status)
        self._status_guard = node.create_guard_condition(status_cb, callback_group=pub_group)
        # steady clock: the system clock of a host may be stepped
        node.create_timer(cfg.status_period_s, status_cb, callback_group=pub_group,
                          clock=RosClock(clock_type=ClockType.STEADY_TIME))
        if self.lockstep:
            # a waiting step keeps its own group busy
            self._wait_group = MutuallyExclusiveCallbackGroup()
            node.create_service(SceneStep, f"/{SCENE_NS}/step", self._on_step,
                                callback_group=srv_group)
        else:
            self._guard = node.create_guard_condition(self._guarded("feedback", self._on_ready),
                                                      callback_group=pub_group)
        node.create_service(SceneReset, f"/{SCENE_NS}/reset", self._on_reset,
                            callback_group=srv_group)  # never while a step is in flight
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(node)
        self._win = (0, 0.0, time.monotonic(), 0)
        self._publish((self._feedback(obs), {}))  # epoch and stamp for the first commands
        # nobody can have subscribed to an image yet: it waits for the first step or tick
        if self.lockstep:
            self._first = self._number(obs)
        else:
            self._keep(obs)
        self._publish_status("ready")
        self._spin = threading.Thread(target=self._spin_loop, name="ros-executor", daemon=True)
        self._spin.start()
        if any(s.apart for s in self.sensors.values()):
            self._images = threading.Thread(target=self._image_loop, name="images", daemon=True)
            self._images.start()
        if not self.lockstep:
            self._physics = threading.Thread(target=self._physics_loop, name="physics",
                                             daemon=True)
            self._physics.start()

    def stop(self) -> None:
        self._stop.set()
        physics_alive = False
        if self._physics is not None:
            self._physics.join(timeout=STOP_PHYSICS_WAIT_S)  # it may be inside a reset
            physics_alive = self._physics.is_alive()
        if self.executor is not None:  # first: no callback after the final status
            self.executor.shutdown(timeout_sec=2.0)
            if self._spin is not None:
                self._spin.join(timeout=5.0)
            self.executor = None
        if self._images is not None:
            self._image_wake.set()
            self._images.join(timeout=5.0)
        if self.context is not None and self.context.ok():
            try:
                while self._pending:  # lockstep: the topics of the last step
                    self._publish(self._pending.popleft())
                if self._status_pub is not None:
                    self._publish_status("stopped")
            except Exception as e:  # noqa: BLE001 - best effort while shutting down
                print(f"coaria scene bridge: last topics not published: {e}", file=sys.stderr)
        if self.node is not None:
            if self._images is None or not self._images.is_alive():
                for s in self.sensors.values():
                    s.close()  # encoders
            self.node.destroy_node()
            self.node = None
        if self.context is not None and self.context.ok():
            rclpy.shutdown(context=self.context)
        self._status_pub = None
        if physics_alive:  # never close the scene under a running physics thread
            print("coaria scene bridge: physics thread still running; scene not disconnected",
                  file=sys.stderr, flush=True)
        else:
            self.scene.disconnect()
        if self._gc_frozen:
            unfreeze_gc()
            self._gc_frozen = False

    def __enter__(self) -> Self:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # ----------------------------------------------------------------- failures
    def _spin_loop(self) -> None:
        try:
            self.executor.spin()
        except Exception as e:  # noqa: BLE001 - context shut down, or a callback raised
            if not self._stop.is_set():
                self._fail("executor", e)

    def _guarded(self, where: str, fn):
        def cb(*args):
            try:
                return fn(*args)
            except Exception as e:  # noqa: BLE001 - never raise into the executor
                self._fail(f"{where} callback", e)
                return None
        return cb

    def _fail(self, where: str, exc: BaseException) -> None:
        """Keep the first fatal error, log it, publish the ERROR status."""
        msg = f"{where}: {type(exc).__name__}: {exc}"
        with self._stats_lock:
            first = self.failed is None
            if first:
                self.failed = msg
        text = f"scene bridge failed: {msg}\n{''.join(traceback.format_exception(exc))}"
        if self.node is not None:
            self.node.get_logger().error(text)
        else:
            print(text, file=sys.stderr, flush=True)
        if first and self._status_guard is not None:
            self._status_guard.trigger()

    @staticmethod
    def _check(obs: Observations) -> None:
        for name, o in obs.items():
            if o.machine is None:
                raise RuntimeError(f"{name}: observation without machine feedback")
            if not all(math.isfinite(v) for v in o.machine.values):
                raise FloatingPointError(f"{name}: non-finite feedback (diverged physics): "
                                         f"{o.machine.values}")

    # ----------------------------------------------------------------- commands
    def _command_callback(self, m: _MachineTopics):
        def on_command(msg: MachineCommandMsg) -> None:
            cmd = m.convert(msg)
            if self.failed is not None:
                m.reject(f"seq {msg.sequence}: bridge failed ({self.failed})")
            elif self.lockstep:
                m.queue(msg, cmd)
                self._wake_waiters()
            elif cmd is not None:
                m.slot.put(cmd)
        return on_command

    # ----------------------------------------------------------------- stepping
    def _step(self, ticks: int) -> Observations:
        t0 = time.perf_counter()
        obs = self.scene.step(ticks)
        dt = time.perf_counter() - t0
        with self._stats_lock:
            self.ticks += ticks
            self.step_s_sum += dt
            self.step_s_max = max(self.step_s_max, dt / ticks)
        self._check(obs)
        return obs

    def _reset_scene(self, seed: int) -> Observations:
        """At a tick boundary. The pending commands of the old epoch are dropped."""
        flushed = sum(m.fifo.clear(epoch=CLOSED) + (m.slot.take() is not None)
                      for m in self.machines.values())
        obs = self.scene.reset(seed=seed)
        self._check(obs)
        for m in self.machines.values():
            m.fifo.set_epoch(self.scene.stamp().epoch)
        self._epoch = self.scene.stamp().epoch
        with self._stats_lock:
            self.resets += 1
            self.commands_flushed += flushed
        return obs

    def _physics_loop(self) -> None:
        try:
            self._run_physics()
        except Exception as e:  # noqa: BLE001 - never die silently
            self._fail("physics thread", e)

    def _run_physics(self) -> None:
        period = self.scene.tick_ns / 1e9 / self.config.real_time_factor
        deadline = time.monotonic()
        while not self._stop.is_set() and self.failed is None:
            with self._reset_lock:
                req, self._reset_req = self._reset_req, None
            if req is not None:
                obs = self._reset_scene(req[0])
                self._obs_slot.take()  # of the old epoch
                self._keep(obs)
                self._reset_done.append((req[1], obs))
                self._guard.trigger()
                deadline = time.monotonic()  # no burst after the reset
                continue
            for m in self.machines.values():
                cmd = m.slot.take()
                if cmd is not None:
                    m.apply(cmd)
            obs = self._step(1)
            self._keep(obs)
            self._obs_slot.put(obs)
            self._guard.trigger()  # wakes the executor; does not wait for the publish
            deadline += period
            delay = deadline - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                resync = delay < -5 * period  # far behind: do not burst to catch up
                with self._stats_lock:
                    self.overruns += 1
                    self.resyncs += resync
                if resync:
                    deadline = time.monotonic()

    def _image_loop(self) -> None:
        """realtime with a compressing transport: the images of all machines. One that is not
        taken before the next of its camera comes is replaced and counted."""
        try:
            while not self._stop.is_set():
                if self._image_wake.wait(0.1):
                    self._image_wake.clear()
                    for s in self.sensors.values():
                        if s.apart and not self._stop.is_set():
                            s.publish_images(self._epoch)
        except Exception as e:  # noqa: BLE001 - never die silently
            self._fail("image thread", e)

    def _on_ready(self) -> None:
        """realtime, executor thread: answer a finished reset, publish the latest feedback."""
        while self._reset_done:
            fut, obs = self._reset_done.popleft()
            self._publish((self._feedback(obs), {}))
            if not fut.done():
                fut.set_result(obs)
        obs = self._obs_slot.take()
        if obs is not None:
            self._publish((self._feedback(obs), {n: s.take() for n, s in self.sensors.items()}))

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
            if self.lockstep:
                self._flush_publish()  # the topics of the last step first
                obs = self._reset_scene(int(req.seed))
                self._first = {}
                self._publish((self._feedback(obs), self._number(obs)))
            else:
                fut = self._reset_fut = Future()
                with self._reset_lock:
                    self._reset_req = int(req.seed), fut
                if self.failed is not None:  # it failed before it could take the request
                    self._status_guard.trigger()
                obs = await fut
                self._reset_fut = None
                if obs is None:
                    return self._answer(res, f"bridge failed: {self.failed}")
            res.epoch = int(next(iter(obs.values())).stamp.epoch)
            return self._answer(res, fb=self._feedback(obs))
        except Exception as e:  # noqa: BLE001 - answer the call, never raise into the executor
            self._fail("reset service", e)
            return self._answer(res, f"bridge failed: {self.failed}")

    async def _on_step(self, req: SceneStep.Request, res: SceneStep.Response):
        try:
            if self.failed is not None:
                return self._answer(res, f"bridge failed: {self.failed}")
            message = self._check_request(req)
            if not message and req.wait_machines:
                want = {n: int(s) for n, s in zip(req.wait_machines, req.wait_sequences,
                                                  strict=True)}
                timeout = req.wait_timeout_s if req.wait_timeout_s > 0 else 1.0
                if not await self._wait_sequences(want, timeout):
                    late = [f"{n} {s}" for n, s in want.items()
                            if self.machines[n].fifo.max_sequence < s]
                    message = f"timeout waiting for command sequence: {', '.join(late)}"
            note = ""
            if not message:
                note, message = self._apply_commands(req)
            if message:
                return self._answer(res, message, self._feedback(self.scene.observe()))
            obs = self._step(int(req.ticks))
            fb, new, first = self._feedback(obs), self._number(obs), self._first
            self._first = {}
            self._pending.append((fb, {n: first.get(n, []) + x for n, x in new.items()}))
            self.executor.create_task(self._flush_publish)  # runs after the response is sent
            self._answer(res, fb=fb)
            res.message = note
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

    def _apply_commands(self, req: SceneStep.Request) -> tuple[str, str]:
        """The queued topic commands of every machine, then those of the request: (note about
        refused topic commands, why the scene must not step)."""
        notes = []
        for n, m in self.machines.items():
            for cmd in m.fifo.drain():
                if not m.apply(cmd):
                    notes.append(f"{n}: queued command rejected: {m.last_reject_reason}")
        # every message is converted before the first is applied
        cmds = [(n, self.machines[n].convert(msg))
                for n, msg in zip(req.machines, req.commands, strict=True)]
        bad = [n for n, cmd in cmds if cmd is None]
        if not bad:
            bad = [n for n, cmd in cmds if not self.machines[n].apply(cmd)][:1]
        return "; ".join(notes), "; ".join(
            f"{n}: request command rejected: {self.machines[n].last_reject_reason}" for n in bad)

    def _seen(self, want: dict[str, int]) -> bool:
        return all(self.machines[n].fifo.max_sequence >= s for n, s in want.items())

    def _wake_waiters(self) -> None:
        for want, fut in self._waiters:
            if not fut.done() and self._seen(want):
                fut.set_result(True)

    async def _wait_sequences(self, want: dict[str, int], timeout_s: float) -> bool:
        """True once a command of at least the wanted sequence has arrived for every machine
        (queued or refused). Waiting, waking and the timeout all run on the executor thread."""
        if self._seen(want):
            return True
        fut = Future()
        entry = (want, fut)
        self._waiters.append(entry)
        # steady clock: /clock only advances on steps
        timer = self.node.create_timer(
            timeout_s, lambda: None if fut.done() else fut.set_result(False),
            callback_group=self._wait_group, clock=RosClock(clock_type=ClockType.STEADY_TIME))
        try:
            return bool(await fut)
        finally:
            timer.cancel()
            self.node.destroy_timer(timer)
            self._waiters.remove(entry)

    # ----------------------------------------------------------------- output
    def _feedback(self, obs: Observations) -> list[MachineFeedbackMsg]:
        return [m.feedback(obs[n]) for n, m in self.machines.items()]

    def _number(self, obs: Observations) -> dict[str, list[Item]]:
        """lockstep: every sensor frame of the observations."""
        return {n: s.number(obs[n].sensors) for n, s in self.sensors.items()}

    def _keep(self, obs: Observations) -> None:
        """realtime, stepping thread: the sensor frames for the executor."""
        for n, s in self.sensors.items():
            s.put(obs[n].sensors)
        if self._images is not None:
            self._image_wake.set()

    def _publish(self, output: Output) -> None:
        fb, items = output
        for n, x in items.items():
            self.sensors[n].publish(x, fb[0].stamp_ns, fb[0].epoch)
        for m, msg in zip(self.machines.values(), fb, strict=True):
            m.publish(msg)
        if self._clock_pub is not None:
            self._clock_pub.publish(Clock(clock=ns_to_time(fb[0].stamp_ns)))

    def _flush_publish(self) -> None:
        try:
            while self._pending:
                self._publish(self._pending.popleft())
        except Exception as e:  # noqa: BLE001 - a task must not raise into the executor
            self._fail("publish", e)

    def _on_status(self) -> None:
        self._publish_status()
        if self.failed is not None and self._reset_fut is not None \
                and not self._reset_fut.done():
            self._reset_fut.set_result(None)  # no physics thread will answer it

    def stats(self) -> dict:
        with self._stats_lock:
            n = max(self.ticks, 1)
            out = {"ticks": self.ticks, "overruns": self.overruns, "resyncs": self.resyncs,
                   "resets": self.resets, "step_ms_mean": 1e3 * self.step_s_sum / n,
                   "step_ms_max": 1e3 * self.step_s_max, "connect_s": self.connect_s,
                   "commands_flushed": self.commands_flushed}
        ms = self.machines.values()
        out |= {"received": sum(m.received for m in ms),
                "rejected": sum(m.rejected for m in ms),
                "overwritten": sum(m.slot.overwritten for m in ms)}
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
        st, now = self.stats(), time.monotonic()
        t0, s0, w0, o0 = self._win
        self._win = st["ticks"], self.step_s_sum, now, st["overruns"]
        dn, dt = st["ticks"] - t0, now - w0
        if self.failed is not None:
            level, message = DiagnosticStatus.ERROR, f"failed: {self.failed}"
        elif state == "stopped":
            level, message = DiagnosticStatus.STALE, "stopped"
        elif st["overruns"] > o0:
            level = DiagnosticStatus.WARN
            message = f"{st['overruns'] - o0} overruns in the last window"
        elif st.get("sensors_dropped"):
            level, message = DiagnosticStatus.WARN, "sensor frames dropped"
        else:
            level, message = DiagnosticStatus.OK, state or "running"
        values = {"mode": self.config.mode.value, "machines": ",".join(self.machines),
                  "rtf": f"{dn * self.scene.tick_ns / 1e9 / dt if dt > 0 else 0.0:.3f}",
                  "step_ms_window": f"{1e3 * (self.step_s_sum - s0) / dn if dn else 0.0:.3f}",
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
