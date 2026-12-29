"""What the two SIM bridges share: `BridgeHost` puts a `coaria.core.interfaces.SceneBackend` on ROS 2.
`scene_bridge.SceneBridge` hosts any number of machines, `bridge.SimBridge` one.

Here: the rclpy context, node and executor thread, the commands and the feedback of every machine
(`Channel`), the physics thread of the realtime mode, the steps of the lockstep mode, resets,
failures, the statistics and the order of the shutdown. A subclass creates its other publishers and
its services (`_advertise`, `_services`), says what an observation publishes (`_output`, `_publish`)
and fills the status (`_publish_status`).

Threads:
- the executor thread (single-threaded executor) runs every callback and publishes everything but
  the images of the next point. Waiting callbacks are coroutines, so it never blocks on another
  one; in lockstep it also steps the scene.
- realtime: the physics thread steps the scene one tick per period of the wall clock and never waits
  for ROS. Commands reach it through a latest-wins slot per machine, observations leave through
  another. With compressed images (`_apart`) a third thread encodes and publishes them.
- lockstep: the topics of a step are published by an executor task after its response, so that the
  publishing overlaps the round trip of the client."""
from __future__ import annotations

import math
import sys
import threading
import time
import traceback
from collections import deque
from collections.abc import Mapping, Sequence
from typing import Any, Self

import rclpy
from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock as RosClock
from rclpy.clock import ClockType
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from rosgraph_msgs.msg import Clock

from coaria.core.contracts import Observation
from coaria.core.interfaces import MachinePort, SceneBackend
from coaria.core.machine import MachineCommand

from .backend import freeze_gc_after_connect, unfreeze_gc
from .buffers import CLOSED, CommandFifo, LatestSlot, StaleEpochError
from .config import BridgeConfig, BridgeMode, check_sim_domain
from .mapping import feedback_to_msg, msg_to_command, ns_to_time
from .qos import (
    CLOCK_QOS,
    FEEDBACK_QOS,
    LOCKSTEP_COMMAND_QOS,
    REALTIME_COMMAND_QOS,
    STATUS_QOS,
)
from .scene_config import SceneBridgeConfig
from .tick_profile import TickProfile

STOP_JOIN_S = 5.0  # stop(): usual wait for a thread
STOP_BUSY_WAIT_S = 120.0  # and the longest extra wait for one inside a step or reset

Observations = Mapping[str, Observation]
Output = tuple[list[MachineFeedbackMsg], Any]  # the feedback, and what the subclass adds


class Channel:
    """`/<name>/command` and `/<name>/feedback` of one machine, its command queue and counters."""

    def __init__(self, port: MachinePort, queue: int) -> None:
        self.port, self.schema = port, port.schema
        self.slot: LatestSlot[MachineCommand] = LatestSlot()  # realtime
        self.fifo: CommandFifo[MachineCommand] = CommandFifo(queue)  # lockstep
        self._lock = threading.Lock()  # counters: executor and physics thread
        self.received = self.rejected = 0
        self.last_reject_reason = ""

    def advertise(self, node: Node, lockstep: bool, on_command, cmd_group, pub_group) -> None:
        ns = f"/{self.port.name}"
        self.fb_pub = node.create_publisher(MachineFeedbackMsg, f"{ns}/feedback", FEEDBACK_QOS,
                                            callback_group=pub_group)
        node.create_subscription(MachineCommandMsg, f"{ns}/command", on_command,
                                 LOCKSTEP_COMMAND_QOS if lockstep else REALTIME_COMMAND_QOS,
                                 callback_group=cmd_group)

    def reject(self, reason: str) -> None:
        with self._lock:
            self.rejected += 1
            self.last_reject_reason = reason

    def refuse(self, msg: MachineCommandMsg, reason: str) -> None:
        """A message that is not even read."""
        with self._lock:
            self.received += 1
        self.reject(f"seq {msg.sequence}: {reason}")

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


class BridgeHost:
    """Owns its rclpy Context, node, executor thread and (realtime) physics thread."""

    LABEL = "coaria bridge"  # of its lines on stderr

    def __init__(self, scene: SceneBackend, config: BridgeConfig | SceneBridgeConfig,
                 channels: Mapping[str, Channel], *, node_name: str, status_topic: str,
                 env=None, freeze_gc: bool = False,
                 signal_handlers: SignalHandlerOptions = SignalHandlerOptions.NO) -> None:
        """`freeze_gc`: after the scene is built, freeze the garbage collector of the process
        (`freeze_gc_after_connect`; undone in `stop`). The command lines set it; library users
        leave it off."""
        self.domain_id = check_sim_domain(env)  # raises DomainError before touching ROS
        self.scene, self.config, self.machines = scene, config, dict(channels)
        self.lockstep = config.mode is BridgeMode.LOCKSTEP
        self._node_name, self._status_topic = node_name, status_topic
        self._signal_handlers = signal_handlers
        self._freeze_gc, self._gc_frozen = freeze_gc, False
        self._stats_lock = threading.Lock()
        self.ticks = 0
        self.overruns = 0  # realtime: ticks that ended after their deadline
        self.resyncs = 0  # realtime: deadline reset after falling far behind
        self.resets = 0
        self.commands_flushed = 0  # pending at a reset
        self.connect_s = 0.0
        self.step_s_sum = self.step_s_max = 0.0  # step_s_max: per tick
        self._last_step_s = 0.0
        self._win = (0, 0.0, 0.0, 0)  # status window: ticks, step sum, wall, overruns
        self._win_max = 0.0
        self._prof: TickProfile | None = None  # realtime, measurement only
        self.failed: str | None = None  # first fatal error; nothing steps any more
        self._obs_slot: LatestSlot[Observations] = LatestSlot()
        self._pending: deque[Output] = deque()  # published after the response
        self._waiters: list[tuple[dict[str, int], Future]] = []  # steps waiting for sequences
        # realtime reset: request -> physics thread -> `_on_ready`, which answers it
        self._reset_lock = threading.Lock()
        self._reset_req: tuple[int, Future] | None = None
        self._reset_done: deque[tuple[Future, Observations]] = deque()
        self._reset_fut: Future | None = None  # executor thread only
        self._stop = threading.Event()
        self._physics: threading.Thread | None = None
        self._spin: threading.Thread | None = None
        self._spinning = False
        self._images: threading.Thread | None = None  # realtime, compressed images
        self._image_wake = threading.Event()
        self._epoch = 0  # of the latest observation
        self.context: Context | None = None
        self.node: Node | None = None
        self.executor: SingleThreadedExecutor | None = None
        self._status_pub = self._status_guard = None
        self.rmw = ""

    # ----------------------------------------------------------------- of the subclass
    def _ros_args(self) -> list[str] | None:
        """Arguments of the node (remap rules)."""
        return None

    def _started(self, obs: Observations) -> None:
        """The scene is built, ROS is not up yet."""

    def _advertise(self, node: Node, obs: Observations, group) -> None:
        """Create the publishers of the subclass and publish what is sent once."""

    def _services(self, node: Node, group) -> None:
        """Create the services; `group` runs one of them at a time."""

    def _apart(self) -> bool:
        """realtime: whether the images have a thread of their own (`_publish_images`)."""
        return False

    def _publish_images(self) -> None: ...

    def _collect(self, obs: Observations) -> None:
        """After every step, on the thread that did it: the sensor frames."""

    def _restarted(self, obs: Observations) -> None:
        """After a reset, on the thread that did it: drop what is left of the old epoch."""

    def _output(self, obs: Observations, sensors: bool = True) -> Output:
        """What to publish for `obs`. `sensors` False: before anybody can have subscribed."""
        raise NotImplementedError

    def _publish(self, output: Output) -> None:
        raise NotImplementedError

    def _end_of_epoch(self) -> None:
        """lockstep, before a reset and at the end: the frames that are still being made."""

    def _between_steps(self) -> None:
        """lockstep, after the topics of a step."""

    def _publish_status(self, state: str = "") -> None:
        raise NotImplementedError

    def _close_sensors(self) -> None: ...

    # ----------------------------------------------------------------- lifecycle
    def start(self) -> Self:
        # the scene first: a long build leaves no half-started node on ROS; a failure of it is
        # the caller's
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
        self._set_epoch(obs)
        self._started(obs)
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain_id,
                   signal_handler_options=self._signal_handlers)
        self.rmw = rclpy.get_rmw_implementation_identifier()
        node = self.node = Node(self._node_name, context=self.context, cli_args=self._ros_args())
        cmd_group, srv_group, pub_group = (MutuallyExclusiveCallbackGroup() for _ in range(3))
        for m in self.machines.values():
            m.advertise(node, self.lockstep, self._guarded("command", self._command_callback(m)),
                        cmd_group, pub_group)
        self._advertise(node, obs, pub_group)
        self._clock_pub = (node.create_publisher(Clock, "/clock", CLOCK_QOS)
                           if cfg.publish_clock else None)
        self._status_pub = node.create_publisher(DiagnosticStatus, self._status_topic, STATUS_QOS,
                                                 callback_group=pub_group)
        status_cb = self._guarded("status", self._on_status)
        self._status_guard = node.create_guard_condition(status_cb, callback_group=pub_group)
        # steady clock: the system clock of a host may be stepped
        node.create_timer(cfg.status_period_s, status_cb, callback_group=pub_group,
                          clock=RosClock(clock_type=ClockType.STEADY_TIME))
        if self.lockstep:  # a waiting step keeps its own group busy
            self._wait_group = MutuallyExclusiveCallbackGroup()
        else:
            self._guard = node.create_guard_condition(self._guarded("feedback", self._on_ready),
                                                      callback_group=pub_group)
        self._services(node, srv_group)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(node)
        self._win = (0, 0.0, time.monotonic(), 0)
        # epoch and stamp for the first commands; the first frames wait for the first step
        self._publish(self._output(obs, sensors=False))
        self._publish_status("ready")
        self._spinning = True
        self._spin = threading.Thread(target=self._spin_loop, name="ros-executor", daemon=True)
        self._spin.start()
        if not self.lockstep:
            if self._apart():
                self._images = threading.Thread(target=self._image_loop, name="images",
                                                daemon=True)
                self._images.start()
            self._physics = threading.Thread(target=self._physics_loop, name="physics",
                                             daemon=True)
            self._physics.start()

    def stop(self) -> None:
        self._stop.set()
        busy = self._physics is not None and not self._joined(self._physics)
        t_end = time.monotonic() + 1.0
        while (self._reset_fut is not None or self._waiters) and self._spinning \
                and time.monotonic() < t_end:
            self._status_guard.trigger()  # refuses a reset or a step that nobody will do any more
            time.sleep(0.01)
        if self.executor is not None:  # first: no callback after the final status
            self.executor.shutdown(timeout_sec=2.0)
            if self._spin is not None and not self._joined(self._spin):
                busy = True  # lockstep: it runs the steps and the resets
            self.executor = None
        if self._images is not None:
            self._image_wake.set()
            self._images.join(timeout=5.0)
        if self.context is not None and self.context.ok():
            if not busy:
                try:
                    self._flush_publish()  # the topics of the last step
                except Exception as e:  # noqa: BLE001 - never raise out of the shutdown
                    self._fail("publish", e)
            for what, last in (("last sensor frames", None if busy else self._last_frames),
                               ("stop status", self._last_status)):
                try:
                    if last is not None:
                        last()
                except Exception as e:  # noqa: BLE001 - best effort while shutting down
                    print(f"{self.LABEL}: {what} not published: {e}", file=sys.stderr)
        if self.node is not None:
            if self._images is None or not self._images.is_alive():
                try:
                    self._close_sensors()  # encoders
                except Exception as e:  # noqa: BLE001 - go on with the shutdown
                    print(f"{self.LABEL}: sensors not closed: {e}", file=sys.stderr)
            self.node.destroy_node()
            self.node = None
        if self.context is not None and self.context.ok():
            rclpy.shutdown(context=self.context)
        self._status_pub = None
        if busy:  # never close the scene under a running step or reset
            print(f"{self.LABEL}: step or reset still running; simulation not disconnected",
                  file=sys.stderr, flush=True)
        else:
            self.scene.disconnect()
        if self._gc_frozen:
            unfreeze_gc()
            self._gc_frozen = False

    def _joined(self, thread: threading.Thread) -> bool:
        """Wait for a thread that ends after the step or reset it is in."""
        thread.join(timeout=STOP_JOIN_S)
        if thread.is_alive():  # e.g. inside a reset (Genesis: seconds)
            print(f"{self.LABEL}: waiting for the {thread.name} thread (reset in progress?)",
                  file=sys.stderr, flush=True)
            thread.join(timeout=STOP_BUSY_WAIT_S)
        return not thread.is_alive()

    def _last_frames(self) -> None:
        if self.lockstep and self.failed is None:
            self._end_of_epoch()

    def _last_status(self) -> None:
        if self._status_pub is not None:
            self._publish_status("stopped")

    def __enter__(self) -> Self:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # ----------------------------------------------------------------- failures
    def _spin_loop(self) -> None:
        try:
            self.executor.spin()
        except Exception as e:  # noqa: BLE001 - context shut down, or a callback raised
            self._spinning = False
            if not self._stop.is_set():
                self._fail("executor", e)
        finally:
            self._spinning = False

    def _guarded(self, where: str, fn):
        """rclpy raises the exception of a callback out of `spin`: it marks the bridge as failed
        instead."""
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
        text = f"bridge failed: {msg}\n{''.join(traceback.format_exception(exc))}"
        if self.node is not None:
            self.node.get_logger().error(text)
        else:
            print(f"{self.LABEL}: {text}", file=sys.stderr, flush=True)
        if not first or self.context is None or not self.context.ok():
            return
        try:
            if self._spinning:
                self._status_guard.trigger()  # the executor publishes it
            elif self._status_pub is not None:
                self._publish_status()
        except Exception as e:  # noqa: BLE001 - best effort; logged above
            print(f"{self.LABEL}: status not published: {e}", file=sys.stderr)

    @staticmethod
    def _check(obs: Observations) -> None:
        for name, o in obs.items():
            if o.machine is None:
                raise RuntimeError(f"{name}: observation without machine feedback (the bridge "
                                   "needs a backend with machine-level commands)")
            if not all(math.isfinite(v) for v in o.machine.values):
                raise FloatingPointError(f"{name}: non-finite machine feedback (diverged "
                                         f"physics): {o.machine.values}")

    # ----------------------------------------------------------------- commands
    def _command_callback(self, m: Channel):
        def on_command(msg: MachineCommandMsg) -> None:
            if self.failed is not None:
                m.refuse(msg, f"bridge failed ({self.failed})")
                return
            cmd = m.convert(msg)
            if self.lockstep:
                m.queue(msg, cmd)
                self._wake_waiters()
            elif cmd is not None:
                m.slot.put(cmd)
        return on_command

    # ----------------------------------------------------------------- stepping
    def _set_epoch(self, obs: Observations) -> None:
        self._epoch = next(iter(obs.values())).stamp.epoch
        for m in self.machines.values():
            m.fifo.set_epoch(self._epoch)

    def _step(self, ticks: int) -> Observations:
        t0 = time.perf_counter()
        obs = self.scene.step(ticks)
        dt = time.perf_counter() - t0
        with self._stats_lock:
            self.ticks += ticks
            self.step_s_sum += dt
            self._last_step_s = dt
            self.step_s_max = max(self.step_s_max, dt / ticks)
            self._win_max = max(self._win_max, dt / ticks)
        self._check(obs)
        self._collect(obs)
        return obs

    def _reset_scene(self, seed: int) -> Observations:
        """At a tick boundary. The pending commands of the old epoch are dropped; none is accepted
        until the new epoch is known."""
        flushed = sum(m.fifo.clear(epoch=CLOSED) + (m.slot.take() is not None)
                      for m in self.machines.values())
        obs = self.scene.reset(seed=seed)
        self._check(obs)
        self._set_epoch(obs)
        self._restarted(obs)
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
        prof = self._prof
        while not self._stop.is_set() and self.failed is None:
            with self._reset_lock:
                req, self._reset_req = self._reset_req, None
            if req is not None:
                self._obs_slot.take()  # of the old epoch; before the frames of the new one
                obs = self._reset_scene(req[0])
                self._reset_done.append((req[1], obs))
                self._guard.trigger()
                deadline = time.monotonic()  # no burst after the reset
                continue
            if prof is not None:
                prof.begin(time.monotonic())
            for m in self.machines.values():
                cmd = m.slot.take()
                if cmd is not None:
                    m.apply(cmd)
            obs = self._step(1)
            self._obs_slot.put(obs)
            self._guard.trigger()  # wakes the executor; does not wait for the publish
            deadline += period
            now = time.monotonic()
            delay = deadline - now
            if prof is not None:
                with self._stats_lock:
                    prof.end(now, deadline, period, self._last_step_s)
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
        """realtime with a compressing transport. An image that is not taken before the next of
        its camera comes is replaced and counted."""
        try:
            while not self._stop.is_set():
                if self._image_wake.wait(0.1):
                    self._image_wake.clear()
                    if not self._stop.is_set():
                        self._publish_images()
        except Exception as e:  # noqa: BLE001 - never die silently
            self._fail("image thread", e)

    def _on_ready(self) -> None:
        """realtime, executor thread: answer a finished reset, publish the latest observation."""
        while self._reset_done:
            fut, obs = self._reset_done.popleft()
            self._publish(self._output(obs))
            if not fut.done():
                fut.set_result(obs)
        obs = self._obs_slot.take()
        if obs is not None:
            self._publish(self._output(obs))

    # ----------------------------------------------------------------- services
    async def _reset_to(self, seed: int) -> tuple[Observations | None, list[MachineFeedbackMsg]]:
        """Reset the scene and publish its start; (None, []) if the bridge failed or stopped
        before."""
        if self.lockstep:
            self._flush_publish()  # the topics of the last step first
            self._end_of_epoch()
            obs = self._reset_scene(seed)
            out = self._output(obs)
            self._publish(out)
            return obs, out[0]
        fut = self._reset_fut = Future()
        with self._reset_lock:
            self._reset_req = seed, fut
        if self.failed is not None:  # it failed before it could take the request
            self._status_guard.trigger()
        obs = await fut
        self._reset_fut = None
        return obs, [] if obs is None else self._feedback(obs)

    async def _advance(self, ticks: int, commands: Sequence[tuple[str, MachineCommandMsg]],
                       wait: Mapping[str, int], timeout_s: float
                       ) -> tuple[str, list[tuple[str, str]], list[MachineFeedbackMsg] | None]:
        """One step request: wait for the topic commands `wait` (sequence by machine), apply the
        queued ones in arrival order, then `commands`, step and publish later. Returns why it did
        not step ("" if it did), the refused topic commands (machine, reason) and the feedback
        (None after a timeout, a failure or at stop)."""
        arrived = not wait or await self._wait_sequences(dict(wait), timeout_s if timeout_s > 0
                                                         else 1.0)
        if self.failed is not None:  # while it waited
            return f"bridge failed: {self.failed}", [], None
        if self._stop.is_set():
            return "the bridge is stopping", [], None
        if not arrived:
            missing = {n: s for n, s in wait.items() if self.machines[n].fifo.max_sequence < s}
            return self._late(missing or wait), [], None  # none: it came just after the timeout
        notes = [(n, f"queued command rejected: {m.last_reject_reason}")
                 for n, m in self.machines.items() for cmd in m.fifo.drain() if not m.apply(cmd)]
        # every message is converted before the first is applied
        cmds = [(n, self.machines[n].convert(msg)) for n, msg in commands]
        bad = [n for n, cmd in cmds if cmd is None]
        if not bad:
            bad = [n for n, cmd in cmds if not self.machines[n].apply(cmd)][:1]
        if bad:
            return "; ".join(self._of(n, "request command rejected: "
                                         f"{self.machines[n].last_reject_reason}")
                             for n in bad), notes, self._feedback(self.scene.observe())
        out = self._output(self._step(ticks))
        self._pending.append(out)
        if (executor := self.executor) is not None:  # None: stopping; stop() publishes the rest
            executor.create_task(self._after_response)
        return "", notes, out[0]

    def _of(self, machine: str, text: str) -> str:
        """`text` about one machine in a message of a service."""
        return f"{machine}: {text}"

    def _late(self, want: Mapping[str, int]) -> str:
        return ("timeout waiting for command sequence: "
                + ", ".join(f"{n} {s}" for n, s in want.items()))

    def _seen(self, want: Mapping[str, int]) -> bool:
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

    def _publish_clock(self, stamp_ns: int) -> None:
        if self._clock_pub is not None:
            self._clock_pub.publish(Clock(clock=ns_to_time(stamp_ns)))

    def _flush_publish(self) -> None:
        while self._pending:
            self._publish(self._pending.popleft())

    def _after_response(self) -> None:
        for where, fn in (("publish", self._flush_publish),
                          ("prepare next tick", self._between_steps)):
            try:
                fn()
            except Exception as e:  # noqa: BLE001 - a task must not raise into the executor
                self._fail(where, e)
                return

    def _on_status(self) -> None:
        if self.failed is not None or self._stop.is_set():
            if self._reset_fut is not None and not self._reset_fut.done():
                self._reset_fut.set_result(None)  # no physics thread will answer it
            for _, fut in self._waiters:
                if not fut.done():
                    fut.set_result(False)
        self._publish_status()  # last: it may raise

    def stats(self) -> dict[str, Any]:
        """Counters since the start. Step times are wall clock per tick."""
        with self._stats_lock:
            n = max(self.ticks, 1)
            out = {"ticks": self.ticks, "overruns": self.overruns, "resyncs": self.resyncs,
                   "resets": self.resets, "step_ms_mean": 1e3 * self.step_s_sum / n,
                   "step_ms_max": 1e3 * self.step_s_max, "connect_s": self.connect_s,
                   "commands_flushed": self.commands_flushed}
        ms = self.machines.values()
        return out | {"received": sum(m.received for m in ms),
                      "rejected": sum(m.rejected for m in ms),
                      "overwritten": sum(m.slot.overwritten for m in ms)}

    def _window(self) -> dict[str, float]:
        """Since the last call: seconds, rtf, step_ms_mean, step_ms_max, overruns."""
        now = time.monotonic()
        with self._stats_lock:
            t0, s0, w0, o0 = self._win
            self._win = self.ticks, self.step_s_sum, now, self.overruns
            wmax, self._win_max = self._win_max, 0.0
            n, s, _, over = self._win
        dt, dn = now - w0, n - t0
        return {"seconds": dt, "rtf": dn * self.scene.tick_ns / 1e9 / dt if dt > 0 else 0.0,
                "step_ms_mean": 1e3 * (s - s0) / dn if dn else 0.0, "step_ms_max": 1e3 * wmax,
                "overruns": over - o0}

    def _level(self, state: str, overruns: int) -> tuple[bytes, str]:
        """Level and message of the status. `overruns`: of the window (realtime only)."""
        if self.failed is not None:
            return DiagnosticStatus.ERROR, f"failed: {self.failed}"
        if state == "stopped":
            return DiagnosticStatus.STALE, "stopped"
        if overruns:
            return DiagnosticStatus.WARN, f"{overruns} overruns in the last window"
        return DiagnosticStatus.OK, state or "running"


__all__ = ["BridgeHost", "Channel", "Observations", "Output"]
