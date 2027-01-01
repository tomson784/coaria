"""Physics host for the C++ ROS front-end (experimental, opt-in: `--frontend cpp`).

ROS-free: this process never imports rclpy, so no ROS thread competes with the physics for the
GIL. It hosts the backend (Mock or Genesis, same guards as the rclpy bridge), creates the
shared-memory segment and the doorbell sockets (`shm`), and starts the C++ front-end
(ros2/coaria_bridge_cpp) as its child. The front-end owns everything on ROS: the command
subscription, the step service, the feedback / clock / joint_states / bridge_status publishers.

Same semantics as the rclpy bridge:
- Validation stays here: every command goes through `convert.msg_to_command` and the backend's
  `send_command` (schema, range, clock, epoch, expiry, sequence). The front-end only counts what
  it receives and refuses what it cannot hand over (lockstep queue full, bridge failed).
- lockstep: the front-end keeps the bounded FIFO of topic commands (refused when full, never
  dropped) and the waits for a sequence; one step request at a time crosses to this process.
- realtime: this process runs the physics on the wall clock. It takes the latest command from
  the seqlock slot without waiting and rings the feedback doorbell without blocking; commands it
  never took are counted as overwritten.

Ownership and lifetime of the segment:
- Created here (O_CREAT | O_EXCL, mode 0600) under a random name. The front-end maps it by
  name, reports b"A", and the name is unlinked here right after (or on any start failure). From
  then on only the two mappings keep it alive: nothing is left in /dev/shm when either process
  dies.
- This process owns the layout and all host-written regions; the front-end writes only the
  RMW id in the header, the latest command slot and the lockstep request.

Site machines: `joint_converter` builds the same
`ConvertingBackend` over the Genesis backend in control mode "joint" as the rclpy bridge. The
command / feedback vectors take the schema's sizes (at most `shm.MAX_CH` channels, names from
the header); joint_states of the work joints come from the backend's `joint_state_indices()`
(header `JS_MAP`, published by the front-end from the feedback values). Sensors (cameras,
LiDAR, sensor suites, machine I/O profiles) stay refused.

SIM domain: `check_sim_domain` runs here before anything starts, and the front-end applies the
same rules again before it creates a ROS context.
"""
from __future__ import annotations

import argparse
import math
import mmap
import os
import secrets
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import traceback
from pathlib import Path
from typing import Self

from coaria.cli_compat import (
    add_actuators_option,
    add_firm_soil_options,
    add_ground_grip_option,
    add_relaxation_option,
    add_renamed_option,
    add_resistance_option,
    check_renamed,
    firm_soil_values,
    keep_short_options,
)
from coaria.core.contracts import Observation
from coaria.core.machine import CommandState, MachineCommand
from coaria.core.naming import LEGACY_MOTION

from . import shm
from .backend import (
    CommandSimBackend,
    check_hosted_backend,
    freeze_gc_after_connect,
    make_backend,
    unfreeze_gc,
)
from .config import (
    BridgeConfig,
    BridgeMode,
    DomainError,
    check_sim_domain,
    config_from_mapping,
    ignore_old_motion_flag,
)
from .convert import msg_to_command

EXE_ENV = "COARIA_BRIDGE_CPP"
EXE_REL = Path("lib/coaria_bridge_cpp/coaria_bridge_cpp")
_STATE = {CommandState.NO_COMMAND: 0, CommandState.ACTIVE: 1, CommandState.EXPIRED: 2}
_SEQ = struct.Struct("<Q")
LATEST_TRIES = 64  # realtime: reads of a slot being written before this tick goes without


class FrontendError(RuntimeError):
    """The C++ front-end is missing, refused to start or exited."""

    def __init__(self, msg: str, returncode: int | None = None) -> None:
        super().__init__(msg)
        self.returncode = returncode


def find_frontend(env=None) -> Path:
    env = os.environ if env is None else env
    if env.get(EXE_ENV):
        p = Path(env[EXE_ENV])
        if p.is_file():
            return p
        raise FrontendError(f"{EXE_ENV}={p} does not exist")
    for prefix in env.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix and (Path(prefix) / EXE_REL).is_file():
            return Path(prefix) / EXE_REL
    raise FrontendError("coaria_bridge_cpp not found (built in the ROS images, "
                        "docs/ros2_internals.md §13); use the default --frontend python")


# The wheel loader behind a joint converter has not been compared with the rclpy bridge on
# this front-end: refused until a parity test exists.
_CPP_JOINT_CONVERTER_ONLY_SITE = ("--frontend cpp: --joint-converter only for the site "
                                  "machines (wheel loader: rclpy front-end only)")


def joint_state_map(backend, publish: bool) -> tuple[tuple, bool]:
    """(JS_MAP fields for `shm.pack_js_map`, whether the front-end publishes joint_states),
    the rclpy bridge's rule (SimBridge): a backend with `joint_state(obs)` (site machines)
    publishes its work joints, here through the fixed feedback indices of
    `joint_state_indices()` (refused without them: the front-end cannot call Python); a
    site machine without `joint_state` publishes none; otherwise the wheel loader's fixed
    articulation / boom / bucket (empty map)."""
    if not callable(getattr(backend, "joint_state", None)):
        return (), publish and not getattr(backend, "is_site_machine", False)
    idx = getattr(backend, "joint_state_indices", None)
    got = idx() if callable(idx) else None
    if got is None:
        raise ValueError("--frontend cpp: the backend has joint_state() but no "
                         "joint_state_indices() (joint_states would differ from the rclpy "
                         "bridge)")
    names, pos, vel = got
    n_out = len(backend.schema.outputs)
    if not all(0 <= i < n_out for i in (*pos, *vel)):
        raise ValueError(f"joint_state_indices() outside the {n_out} feedback values")
    return (tuple(names), tuple(pos), tuple(vel)), publish


class ShmHost:
    def __init__(self, config: BridgeConfig | None = None,
                 backend: CommandSimBackend | None = None, *, env=None,
                 frontend: Path | None = None, spin_us: float = 0.0,
                 freeze_gc: bool = False) -> None:
        """`freeze_gc`: as SimBridge (the command line sets it; undone in stop())."""
        self.config = cfg = config or BridgeConfig()
        self._freeze_gc = freeze_gc
        self._gc_frozen = False
        self.domain_id = check_sim_domain(env)  # raises DomainError before anything starts
        self._env = dict(os.environ if env is None else env)
        unsupported = [k for k in ("machine_io_profile", "sensor_suite", "cameras", "lidars",
                                   "tick_profile", "topic_map", "viewer", "dig_area")
                       if getattr(cfg, k, None)]
        if unsupported:
            raise ValueError(f"--frontend cpp does not support {', '.join(unsupported)} "
                             "(rclpy front-end only)")
        if cfg.joint_converter and backend is None:
            from .backend import is_site_joint_model
            if not is_site_joint_model(cfg.model):  # refused before Genesis builds a scene
                raise ValueError(_CPP_JOINT_CONVERTER_ONLY_SITE)
        self.frontend = frontend or find_frontend(self._env)
        inner = backend or make_backend(cfg.backend, cfg.tick_ns, model=cfg.model,
                                        material=cfg.material, scenario=cfg.scenario,
                                        device=cfg.device, seed=cfg.seed,
                                        grain_pool=cfg.grain_pool, truck=cfg.truck,
                                        control_mode="joint" if cfg.joint_converter
                                        else "machine", motion=cfg.motion,
                                        resistance=cfg.resistance,
                                        relaxation=cfg.relaxation,
                                        pile_soil=cfg.pile_soil, firm_soil=cfg.firm_soil,
                                        ground_grip=cfg.ground_grip,
                                        actuators=cfg.actuators)
        check_hosted_backend(inner)
        if cfg.joint_converter:  # as SimBridge (topic = the converter's schema)
            from coaria.joint_io import ConvertingBackend, load_converter, wheel_loader_info
            if getattr(inner, "control_mode", None) != "joint":
                raise ValueError("joint_converter: the backend is not in control mode 'joint'")
            if not getattr(inner, "is_site_machine", False):
                raise ValueError(_CPP_JOINT_CONVERTER_ONLY_SITE)
            info = (inner.machine_info() if callable(getattr(inner, "machine_info", None))
                    else wheel_loader_info(inner))
            self.backend = ConvertingBackend(inner, load_converter(cfg.joint_converter, info))
        else:
            self.backend = inner
        if self.backend.tick_ns != cfg.tick_ns:
            raise ValueError(f"backend tick_ns {self.backend.tick_ns} != bridge tick_ns "
                             f"{cfg.tick_ns}")
        self.schema = self.backend.schema
        if len(self.schema.inputs) > shm.MAX_CH or len(self.schema.outputs) > shm.MAX_CH:
            raise ValueError(f"schema {self.schema.id} has more than {shm.MAX_CH} channels")
        self.js_map, self.publish_joint_states = joint_state_map(self.backend,
                                                                 cfg.publish_joint_states)
        self.lockstep = cfg.mode is BridgeMode.LOCKSTEP
        self.received = 0  # commands that reached this process (the front-end counts arrivals)
        self.rejected = 0
        self.last_reject_reason = ""
        self.overwritten = 0
        self.latest_busy = 0  # realtime: ticks that skipped a slot being written (see _take_latest)
        self.ticks = 0
        self.overruns = 0
        self.resyncs = 0
        self.step_s_max = 0.0
        self._step_s_sum = 0.0
        self._step_ticks = 0
        self.connect_s = 0.0
        self.failed: str | None = None
        self.rmw = ""
        self.shm_name = ""
        self._mm: mmap.mmap | None = None
        self._fd = -1
        self._rpc: socket.socket | None = None
        self._evt: socket.socket | None = None
        self._child: subprocess.Popen | None = None
        self._fb_seq = 0
        self._taken = 0  # realtime: wcount of the last command taken
        self._last_call = 0  # lockstep: call id of the last step answered
        # lockstep: both processes poll the shared memory for up to spin_us before they block
        # on the doorbell (0: block at once). Keeps both CPUs awake; costs CPU time
        if not 0.0 <= spin_us <= 1e6:
            raise ValueError("spin_us must be within 0..1e6")
        self.spin_us = spin_us
        self.spin_s = spin_us * 1e-6
        self._last_obs: Observation | None = None
        # lockstep: the backend's command-independent part of the next tick, run after each
        # answered step while the front-end and the client do the round trip
        prepare = getattr(self.backend, "prepare_next_tick", None)
        self._prepare_fn = prepare if self.lockstep and cfg.lockstep_prepare else None
        # lockstep, served in a background thread (embedded host): after a failure keep
        # answering step requests ("bridge failed: ...") until stop(). A request the front-end
        # sent before it handled the b"X" bell would otherwise wait for stop() (a prepare can
        # fail after its step was answered). `main` serves in the main thread: there the host
        # stops at once and the front-end answers "physics host gone".
        self._answer_after_fail = False
        self.prepares = 0
        self._prepare_s_sum = 0.0
        self._stop = threading.Event()
        self._loop: threading.Thread | None = None

    # ----------------------------------------------------------------- lifecycle
    def start(self, thread: bool = True) -> Self:
        """Connect the backend, then start the front-end (nothing is on ROS before the backend
        is ready). `thread`: serve in a background thread (tests); `main` serves in the main
        thread instead."""
        t0 = time.monotonic()
        self.backend.connect()
        self.connect_s = time.monotonic() - t0
        if self._freeze_gc:
            self._gc_frozen = freeze_gc_after_connect()
        try:
            obs = self.backend.observe()
            if obs.machine is None:
                raise RuntimeError("backend reports no machine feedback (observe().machine is "
                                   "None): the bridge needs a machine-level backend")
            self._start_frontend(obs)
        except BaseException:
            self.stop()
            raise
        if thread:
            self._answer_after_fail = True
            self._loop = threading.Thread(target=self.serve, name="shm-host", daemon=True)
            self._loop.start()
        return self

    def _start_frontend(self, obs: Observation) -> None:
        cfg = self.config
        lay = shm.layout(cfg.lockstep_queue)
        self.shm_name = f"coaria_bridge_{os.getpid()}_{secrets.token_hex(4)}"
        path = f"/dev/shm/{self.shm_name}"
        self._fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            os.ftruncate(self._fd, lay["total_size"])
            self._mm = mm = mmap.mmap(self._fd, lay["total_size"])
            shm.HEADER.pack_into(
                mm, 0, shm.MAGIC, shm.header_version(*self.js_map[:1]),
                shm.MODE_LOCKSTEP if self.lockstep else shm.MODE_REALTIME, lay["total_size"],
                cfg.lockstep_queue, len(self.schema.inputs), len(self.schema.outputs),
                shm.CMD.size, shm.FEEDBACK.size, shm.REQ_HEAD.size, shm.OFF_FB, shm.OFF_LATEST,
                shm.OFF_REQ, shm.OFF_REPLY, cfg.tick_ns, shm.enc(self.schema.id, shm.SCHEMA_LEN),
                shm.pack_names([c.name for c in self.schema.inputs]),
                shm.pack_names([c.name for c in self.schema.outputs]), b"", 0, 0,
                *shm.pack_js_map(*self.js_map))
            self._write_feedback(obs)
            rpc_h, rpc_c = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            evt_h, evt_c = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            self._rpc, self._evt = rpc_h, evt_h
            args = [str(self.frontend), "--shm", self.shm_name, "--host-pid", str(os.getpid()),
                    "--rpc-fd", str(rpc_c.fileno()), "--evt-fd", str(evt_c.fileno()),
                    "--machine", cfg.machine, "--status-period", str(cfg.status_period_s),
                    "--backend", cfg.backend,
                    "--model", str(getattr(getattr(self.backend, "cfg", None), "model", "")),
                    "--clock", "1" if cfg.publish_clock else "0",
                    "--joint-states", "1" if self.publish_joint_states else "0",
                    "--spin-us", str(self.spin_us)]
            try:
                self._child = subprocess.Popen(args, env=self._env,
                                               pass_fds=(rpc_c.fileno(), evt_c.fileno()))
            finally:
                rpc_c.close()
                evt_c.close()
            self._expect(b"A", 10.0, "attach")
        finally:
            self._unlink()  # attached (or failed): the name is no longer needed
        self._evt.send(b"I")
        self._expect(b"Y", 60.0, "ROS start")
        self.rmw = shm.dec(mm[shm.HEADER_RMW_OFFSET:shm.HEADER_RMW_OFFSET + shm.RMW_LEN])

    def _expect(self, code: bytes, timeout: float, what: str) -> None:
        self._evt.settimeout(timeout)
        try:
            b = self._evt.recv(16)
        except TimeoutError:
            raise FrontendError(f"front-end did not report {what} within {timeout} s") from None
        finally:
            self._evt.settimeout(None)
        if b != code:
            rc = self._child.wait(timeout=10.0) if self._child is not None else None
            raise FrontendError(f"front-end exited before {what} (exit code {rc})", rc)

    def _unlink(self) -> None:
        if self.shm_name:
            try:
                os.unlink(f"/dev/shm/{self.shm_name}")
            except FileNotFoundError:
                pass

    def stop(self) -> None:
        self._stop.set()
        if self._loop is not None and self._loop is not threading.current_thread():
            self._loop.join(timeout=5.0)
        if self._child is not None:
            try:
                self._evt.send(b"Q")
            except OSError:
                pass  # front-end already gone
            try:
                self._child.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                self._child.kill()
                self._child.wait()
        for s in (self._rpc, self._evt):
            if s is not None:
                s.close()
        self._rpc = self._evt = None
        if self._mm is not None:
            self._mm.close()
            self._mm = None
        if self._fd >= 0:
            os.close(self._fd)
            self._fd = -1
        self._unlink()
        try:
            self.backend.disconnect()
        except RuntimeError:
            pass
        if self._gc_frozen:  # process-wide: give the frozen objects back to the collector
            unfreeze_gc()
            self._gc_frozen = False

    def __enter__(self) -> Self:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # ----------------------------------------------------------------- serving
    def serve(self) -> None:
        """Run until stop() / a failure / the front-end exits (lockstep or realtime)."""
        try:
            if self.lockstep:
                self._serve_lockstep()
            else:
                self._serve_realtime()
        except Exception as e:  # noqa: BLE001 - never die silently: log, ERROR, stop
            self._fail("physics host", e)

    def _fail(self, where: str, exc: BaseException | str) -> None:
        if self.failed is not None:
            return
        if isinstance(exc, BaseException):
            self.failed = f"{where}: {type(exc).__name__}: {exc}"
            tb = "".join(traceback.format_exception(exc))
        else:
            self.failed, tb = f"{where}: {exc}", ""
        print(f"coaria sim bridge failed: {self.failed}\n{tb}", file=sys.stderr, flush=True)
        if self._mm is not None:
            try:
                obs = self._last_obs or self.backend.observe()
                self._write_feedback(obs)
            except Exception as e:  # noqa: BLE001 - the failure itself is already recorded
                print(f"coaria sim bridge: feedback not written: {e}", file=sys.stderr)
            self._ring(b"X")

    def _ring(self, code: bytes) -> None:
        """Doorbell to the front-end; never blocks (a full socket buffer drops the bell: the
        feedback slot holds the latest value anyway)."""
        try:
            self._evt.send(code, socket.MSG_DONTWAIT)
        except (BlockingIOError, OSError, AttributeError):
            pass

    def _serve_lockstep(self) -> None:
        """One step per new request call id (written last by the front-end). The b"S"
        doorbell only wakes this process; doorbells of requests already seen by polling are
        drained without blocking. Every reply is rung back with b"R" (the front-end drains
        the ones it did not wait for)."""
        rpc, mm, spin_s = self._rpc, self._mm, self.spin_s
        rpc.setblocking(False)
        poller = select.poll()
        poller.register(rpc, select.POLLIN)
        clock = time.perf_counter
        req_id = shm.OFF_REQ
        while not self._stop.is_set() and (self.failed is None or self._answer_after_fail):
            while True:  # drain doorbells (never blocks)
                try:
                    if not rpc.recv(16):
                        if not self._stop.is_set():
                            self._fail("front-end", "exited (rpc socket closed)")
                        return
                except BlockingIOError:
                    break
            if (spin_s > 0 and self.failed is None
                    and _SEQ.unpack_from(mm, req_id)[0] == self._last_call):
                # poll for the next request for a while before sleeping on the doorbell: the
                # host's CPU stays awake between steps
                end = clock() + spin_s
                while _SEQ.unpack_from(mm, req_id)[0] == self._last_call and clock() < end:
                    pass
            if _SEQ.unpack_from(mm, req_id)[0] == self._last_call:
                poller.poll(200)  # doorbell, or check stop() again after 0.2 s
                continue
            stepped = self._handle_step()
            try:
                rpc.send(b"R", socket.MSG_DONTWAIT)
            except BlockingIOError:  # cannot happen with one bell per step; the id is in shm
                pass
            if stepped and self._prepare_fn is not None:
                self._prepare_next()

    def _prepare_next(self) -> None:
        """After the reply: the command-independent part of the next tick
        (`prepare_next_tick`), overlapping the front-end's response and the client's next
        request. The next step applies its command first and skips that part; same results."""
        if self.failed is not None or self._stop.is_set():
            return
        try:
            t0 = time.perf_counter()
            self._prepare_fn()
            self._prepare_s_sum += time.perf_counter() - t0
            self.prepares += 1
        except Exception as e:  # noqa: BLE001 - stop (failed); the next step is refused
            self._fail("prepare next tick", e)

    def _serve_realtime(self) -> None:
        period = self.config.tick_ns / 1e9 / self.config.real_time_factor
        deadline = time.monotonic()
        evt = self._evt
        while not self._stop.is_set() and self.failed is None:
            c = self._take_latest()
            if c is not None:
                cmd = self._convert(c)
                if cmd is not None:
                    self._apply(cmd)
            obs = self._timed_step(1)
            self._write_feedback(obs)
            self._ring(b"F")
            try:
                if not evt.recv(16, socket.MSG_DONTWAIT):
                    if not self._stop.is_set():
                        self._fail("front-end", "exited (event socket closed)")
                    return
            except BlockingIOError:
                pass
            deadline += period
            delay = deadline - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                resync = delay < -5 * period
                self.overruns += 1
                self.resyncs += resync
                if resync:
                    deadline = time.monotonic()

    # ----------------------------------------------------------------- commands
    def _reject(self, reason: str) -> None:
        self.rejected += 1
        self.last_reject_reason = reason

    def _convert(self, c: shm.SlotCommand) -> MachineCommand | None:
        self.received += 1
        if c.oversize:
            self._reject(f"seq {c.sequence}: command exceeds the shared-memory slot (at most "
                         f"{shm.MAX_CH} channels, names < {shm.NAME_LEN} bytes)")
            return None
        if c.has_nul:  # the rclpy path rejects these too (unknown schema / domain / channel)
            self._reject(f"seq {c.sequence}: a string field contains a NUL character")
            return None
        try:
            return msg_to_command(c, {self.schema.id: self.schema})
        except (ValueError, KeyError) as e:
            self._reject(f"seq {c.sequence}: {e}")
            return None

    def _apply(self, cmd: MachineCommand) -> bool:
        if self.failed is not None:
            self._reject(f"seq {cmd.sequence}: bridge failed ({self.failed})")
            return False
        try:
            self.backend.send_command(cmd)
            return True
        except (ValueError, RuntimeError) as e:
            self._reject(f"seq {cmd.sequence}: {e}")
            return False

    def _take_latest(self) -> shm.SlotCommand | None:
        """The latest command, if a new one was written. Never waits on the front-end: after
        LATEST_TRIES reads that found the slot being written (or torn), no command is taken
        this tick; the slot keeps the latest value, so it is taken on a later tick (or counted
        as overwritten). A front-end that died in the middle of a write cannot stall the
        physics."""
        mm, off = self._mm, shm.OFF_LATEST
        body = off + shm.LATEST_HEAD.size
        for _ in range(LATEST_TRIES):
            s1, w = shm.LATEST_HEAD.unpack_from(mm, off)
            if w == self._taken:
                return None
            if s1 & 1:
                continue  # the front-end is writing
            raw = mm[body:body + shm.CMD.size]
            if _SEQ.unpack_from(mm, off)[0] == s1:
                break
        else:
            self.latest_busy += 1
            return None
        self.overwritten += w - self._taken - 1
        self._taken = w
        return shm.decode_cmd(raw, 0)

    # ----------------------------------------------------------------- lockstep
    def _handle_step(self) -> bool:
        """One step request from the shared memory; True when the backend stepped."""
        mm = self._mm
        call_id, ticks, nq, with_cmd, _ = shm.REQ_HEAD.unpack_from(mm, shm.OFF_REQ)
        base = shm.OFF_REQ + shm.REQ_HEAD.size
        success, stepped, message = True, False, ""
        try:
            if self.failed is not None:
                success, message = False, f"bridge failed: {self.failed}"
            else:
                for i in range(nq):
                    cmd = self._convert(shm.decode_cmd(mm, base + shm.CMD.size * (1 + i)))
                    if cmd is not None and not self._apply(cmd):
                        message = f"queued command rejected: {self.last_reject_reason}"
                obs = None
                if with_cmd:
                    cmd = self._convert(shm.decode_cmd(mm, base))
                    if cmd is None or not self._apply(cmd):
                        success = False
                        message = f"request command rejected: {self.last_reject_reason}"
                        obs = self.backend.observe()
                if obs is None:
                    obs = self._timed_step(int(ticks))
                    stepped = True
                self._write_feedback(obs)
        except Exception as e:  # noqa: BLE001 - answer the call, then stop (failed)
            self._fail("step", e)
            success, stepped, message = False, False, f"bridge failed: {self.failed}"
        shm.REPLY_BODY.pack_into(mm, shm.OFF_REPLY + 8, int(success), int(stepped),
                                 shm.enc(message, shm.TEXT_LEN))
        _SEQ.pack_into(mm, shm.OFF_REPLY, call_id)  # last: the front-end may poll for it
        self._last_call = call_id
        return stepped

    # ----------------------------------------------------------------- physics / output
    def _timed_step(self, ticks: int) -> Observation:
        t0 = time.perf_counter()
        obs = self.backend.step(ticks)
        dt = time.perf_counter() - t0
        self.ticks += ticks
        self._step_s_sum += dt
        self._step_ticks += ticks
        self.step_s_max = max(self.step_s_max, dt / ticks)
        if obs.machine is None:
            raise RuntimeError("backend returned an observation without machine feedback")
        if not all(math.isfinite(v) for v in obs.machine.values):
            raise FloatingPointError(f"non-finite machine feedback (diverged physics): "
                                     f"{obs.machine.values}")
        self._last_obs = obs
        return obs

    def _write_feedback(self, obs: Observation) -> None:
        fb, s = obs.machine, obs.state
        pad = shm.MAX_CH
        vals = tuple(fb.values) + (0.0,) * (pad - len(fb.values))
        app = tuple(fb.applied_inputs) + (0.0,) * (pad - len(fb.applied_inputs))
        mm, off = self._mm, shm.OFF_FB
        seq = self._fb_seq
        # pack first: a value that does not fit raises here, before the seqlock is odd (an odd
        # sequence left behind would make every reader give up on the feedback)
        body = shm.FB_BODY.pack(
            fb.stamp.ns, fb.last_sequence, fb.stamp.epoch,
            _STATE[fb.command_state], len(fb.values), len(fb.applied_inputs),
            shm.enc(fb.stamp.domain.value, shm.DOMAIN_LEN), shm.enc(fb.schema_id, shm.SCHEMA_LEN),
            *vals, *app, s.articulation_angle, s.boom_angle, s.bucket_angle,
            self.received, self.rejected, self.overwritten, self.ticks, self.overruns,
            self.resyncs, self._step_ticks, self._step_s_sum, self.step_s_max, self.connect_s,
            int(self.failed is not None), 0, shm.enc(self.last_reject_reason, shm.TEXT_LEN),
            shm.enc(self.failed or "", shm.TEXT_LEN))
        _SEQ.pack_into(mm, off, seq + 1)  # odd: writing
        mm[off + 8:off + 8 + len(body)] = body
        _SEQ.pack_into(mm, off, seq + 2)
        self._fb_seq = seq + 2

    def stats(self) -> dict[str, float]:
        n = self._step_ticks
        return {"ticks": self.ticks, "overruns": self.overruns, "resyncs": self.resyncs,
                # includes the prepared parts of ticks (comparable with a direct backend)
                "step_ms_mean": (1e3 * (self._step_s_sum + self._prepare_s_sum) / n
                                 if n else 0.0),
                "prepares": self.prepares,
                "prepare_ms_mean": (1e3 * self._prepare_s_sum / self.prepares
                                    if self.prepares else 0.0),
                "step_ms_max": 1e3 * self.step_s_max, "connect_s": self.connect_s,
                "received": self.received, "rejected": self.rejected,
                "overwritten": self.overwritten, "latest_busy": self.latest_busy}


def run(cfg: BridgeConfig, spin_us: float = 0.0) -> int:
    """`python -m coaria.adapters.ros2.bridge --frontend cpp ...` (same CLI and log lines)."""
    try:
        host = ShmHost(cfg, spin_us=spin_us, freeze_gc=True)
    except (DomainError, ValueError, RuntimeError) as e:
        print(f"coaria sim bridge refused to start: {e}", file=sys.stderr)
        return 2
    done = threading.Event()

    def on_signal(*_):
        done.set()
        host._stop.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, on_signal)
    print(f"coaria sim bridge: connecting backend {cfg.backend} "
          f"({cfg.model if cfg.backend == 'genesis' else 'mock'}) ...", flush=True)
    try:
        host.start(thread=False)
    except FrontendError as e:
        print(f"coaria sim bridge failed to start: {e}", file=sys.stderr, flush=True)
        return 2 if e.returncode == 2 else 1
    except Exception as e:  # noqa: BLE001 - report any start failure, exit 1
        print(f"coaria sim bridge failed to start: {type(e).__name__}: {e}", file=sys.stderr)
        traceback.print_exc()
        return 1
    print(f"coaria sim bridge: ready after {host.connect_s:.1f} s, domain={host.domain_id} "
          f"rmw={host.rmw} mode={cfg.mode.value} executor=cpp spin_us={host.spin_us:g} "
          f"backend={cfg.backend} schema={host.schema.id} topics={cfg.topic('')}*", flush=True)
    if not done.is_set():
        host.serve()
    host.stop()
    st = host.stats()
    print(f"coaria sim bridge: stopped after {host.ticks} ticks, received={st['received']} "
          f"rejected={st['rejected']} overwritten={st['overwritten']} "
          f"overruns={st['overruns']} resyncs={st['resyncs']} "
          f"step_ms_mean={st['step_ms_mean']:.3f} step_ms_max={st['step_ms_max']:.3f} "
          f"prepares={st['prepares']} prepare_ms_mean={st['prepare_ms_mean']:.3f} "
          f"connect_s={st['connect_s']:.1f}", flush=True)
    if host.failed is not None:
        print(f"coaria sim bridge: FAILED: {host.failed}", file=sys.stderr, flush=True)
        return 1
    return 0


def main(argv: list[str] | None = None) -> int:
    from coaria.machines.package import add_machine_file_option, apply_machine_files

    from .backend import (
        BACKENDS,
        BRIDGE_TRUCKS,
        DEFAULT_TRUCK,
        DEVICES,
        GENESIS_MODELS,
        SCENARIOS,
        SITE_JOINT_MODELS,
        SITE_MOTIONS,
    )
    p = argparse.ArgumentParser(description="COARIA SIM bridge, C++ front-end + physics host "
                                "(experimental). Simulation only.")
    p.add_argument("--frontend", default="cpp", choices=["cpp"])
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--mode", default=BridgeMode.REALTIME.value,
                   choices=[m.value for m in BridgeMode])
    p.add_argument("--backend", default="mock", choices=list(BACKENDS))
    p.add_argument("--tick-ns", type=int, default=10_000_000)
    p.add_argument("--rtf", type=float, default=1.0, help="realtime pacing factor")
    p.add_argument("--lockstep-queue", type=int, default=1024)
    p.add_argument("--no-clock", action="store_true")
    p.add_argument("--no-joint-states", action="store_true")
    g = p.add_argument_group("Genesis backend (--backend genesis)")
    g.add_argument("--model", default=None,
                   help=f"public wheel loader model {GENESIS_MODELS} (default "
                        f"cad_wl), or a site machine "
                        f"{SITE_JOINT_MODELS} with --joint-converter, or a machine package on "
                        "COARIA_MACHINE_PATH / --machine-file")
    add_machine_file_option(g)
    g.add_argument("--joint-converter", default="",
                   help="joint-level commands (as the rclpy bridge; site machines: "
                        "'sample_skid_drive'). joint_states: the work joints")
    add_renamed_option(g, "--motion", ("--site-motion", "--site-dynamics"), LEGACY_MOTION,
                       default=None, choices=list(SITE_MOTIONS),
                       help="motion model: site machines dynamic (default) or kinematic; the "
                            "wheel loader dynamic (default, the only one it hosts). Old "
                            "spellings --site-motion, --site-dynamics (site machines only; "
                            "ignored for the wheel loader)")
    g.add_argument("--material", default="soil")
    g.add_argument("--scenario", default="pile", choices=list(SCENARIOS))
    g.add_argument("--truck", default="",  # checked by resolve_truck
                   help=f"--scenario truck_loading only: static truck {BRIDGE_TRUCKS} or a "
                        f"dump-truck machine package (default {DEFAULT_TRUCK})")
    g.add_argument("--device", default="cpu", choices=list(DEVICES))
    g.add_argument("--seed", type=int, default=0)
    add_renamed_option(g, "--grains", "--rocks", type=int, default=None,
                   help="rigid grain pool size (default: material default); 0 = T0 only")
    add_resistance_option(g)
    add_relaxation_option(g)
    add_firm_soil_options(g)
    add_ground_grip_option(g)
    add_actuators_option(g)
    p.add_argument("--status-period", type=float, default=1.0)
    p.add_argument("--spin-us", type=float, default=0.0,
                   help="lockstep: poll the shared memory for up to this many µs before "
                        "blocking (both processes; costs CPU time). 0: block at once")
    p.add_argument("--no-lockstep-prepare", action="store_true",
                   help="lockstep: do not run the backend's command-independent part of the "
                        "next tick while waiting for the next request")
    keep_short_options(p)
    a, rest = p.parse_known_args(argv)
    if rest:  # options of the rclpy bridge that this front-end does not have
        names = [r.split("=", 1)[0] for r in rest if r.startswith("--")] or rest
        print("coaria sim bridge refused to start: --frontend cpp has no "
              f"{', '.join(dict.fromkeys(names))}", file=sys.stderr)
        return 2
    check_renamed(p, a)
    apply_machine_files(p, a)  # before the config checks (package names, converter)
    ignore_old_motion_flag(a)  # --site-motion / --site-dynamics: site machines only
    try:
        cfg = _config(a)
    except ValueError as e:  # e.g. a site machine without --joint-converter
        print(f"coaria sim bridge refused to start: {e}", file=sys.stderr)
        return 2
    return run(cfg, a.spin_us)


def _config(a: argparse.Namespace) -> BridgeConfig:
    return config_from_mapping({"machine": a.machine, "mode": a.mode, "backend": a.backend,
                               "tick_ns": a.tick_ns, "real_time_factor": a.rtf,
                               "lockstep_queue": a.lockstep_queue,
                               "publish_clock": not a.no_clock,
                               "publish_joint_states": not a.no_joint_states,
                               "model": a.model, "material": a.material,
                               "joint_converter": a.joint_converter,
                               "motion": a.motion, "resistance": a.resistance,
                               "relaxation": a.relaxation, "pile_soil": a.pile_soil,
                               "firm_soil": firm_soil_values(a),
                               "ground_grip": a.ground_grip, "actuators": a.actuators,
                               "scenario": a.scenario, "truck": a.truck,
                               "device": a.device, "seed": a.seed,
                               "grain_pool": a.grains,
                               "status_period_s": a.status_period,
                               "lockstep_prepare": not a.no_lockstep_prepare})


if __name__ == "__main__":
    sys.exit(main())
