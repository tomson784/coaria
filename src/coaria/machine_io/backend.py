"""`MachineIoBackend`: a RAW-command machine around any canonical `CommandSimBackend`.

Pure Python wrapper; it imports nothing from `coaria.backends`. Per physics tick:

1. the RAW command in effect: the last accepted command while valid, else the profile's RAW
   fallback (`CommandState.EXPIRED` after a command, `NO_COMMAND` before any);
2. the `ActuatorModel` turns RAW into canonical inputs (deadtime, lag, calibration, ...);
3. a one-tick canonical command goes to the inner backend, which steps one tick;
4. the `SensorSampler` acquires the due sensors from the inner backend's privileged
   `sensor_taps()` and releases frames after their latency.

`observe()` returns ONLY what the machine reports: `machine` = `MachineFeedback` with the RAW
outputs (subset of the canonical outputs named in `raw.outputs`, possibly empty; each passed
through its `OutputModel`: latency in ticks, Gaussian noise from a seeded stream, quantum; an
output without a model is reported IDEALISED, i.e. the plant value) and `sensors`
= frames released since the previous observation (acquisition order). `state` is the default
`RobotState()` (no truth). Ground truth is reachable only through `eval_ground_truth()`, for
evaluation. The step(1) loop cost on Genesis is NOT measured yet (E2 metric).

The fallback is a simulation convention.
"""
from __future__ import annotations

import random
from collections import deque

from coaria.core.contracts import Capabilities, Observation, RobotState, SensorFrame, Stamp
from coaria.core.machine import (
    CommandState,
    MachineCommand,
    MachineFeedback,
    MachineSchema,
    validate_command,
)
from coaria.core.machine_io import ActuationProfile, PlantView
from coaria.core.sensors import SensorSuite
from coaria.machine_io.actuators import make_actuator
from coaria.machine_io.sensors.sampler import SensorSampler, sensor_seed

TICK_NS = 10_000_000  # 100 Hz physics: the only verified rate


class MachineIoBackend:
    def __init__(self, inner, profile: ActuationProfile, suite: SensorSuite | None = None,
                 *, check_binding: bool = True) -> None:
        if inner.tick_ns != TICK_NS:
            raise ValueError(f"MachineIoBackend needs a {TICK_NS} ns tick (100 Hz), inner has "
                             f"{inner.tick_ns}")
        if inner.schema.id != profile.canonical.id:
            raise ValueError(f"inner backend takes {inner.schema.id}, profile maps to "
                             f"{profile.canonical.id}")
        for _, src in profile.raw_output_from:
            inner.schema.output_index(src)  # KeyError if the inner feedback lacks it
        if suite is not None and check_binding:
            from coaria.machine_io.files import bind
            bind(profile, suite)
        self.inner, self.profile, self.suite = inner, profile, suite
        self.schema: MachineSchema = profile.raw
        self.tick_ns = inner.tick_ns
        self.ticks_per_command = 100 // profile.command_hz
        self.capabilities = Capabilities(f"machine_io:{profile.schema_id}", simulation=True,
                                         can_step=True, can_reset=True,
                                         sensors=tuple(s.name for s in suite.sensors)
                                         if suite else (), state_source="measured")
        self.actuator = make_actuator(profile, self.tick_ns)
        self.sampler = SensorSampler(suite, self.tick_ns) if suite is not None else None
        self._raw_out = [inner.schema.output_index(src) for _, src in profile.raw_output_from]
        models = dict(profile.raw_output_models)
        self._omodel = []  # per raw output: (delay ticks, noise std, quantum, lo, hi)
        for c in profile.raw.outputs:
            m = models.get(c.name)
            self._omodel.append((0, 0.0, 0.0, c.lo, c.hi) if m is None else (
                round(m.latency_s * 1e9 / self.tick_ns), m.noise_std, m.quantum, c.lo, c.hi))
        self._hist: deque[list[float]] = deque(
            maxlen=1 + max((d for d, *_ in self._omodel), default=0))
        self._reported: tuple[float, ...] = ()
        self._connected = False
        self.counters = {"accepted": 0, "rejected": 0, "expired": 0}
        self.last_reject: str = ""
        self._local_reset(None)

    # ------------------------------------------------------------------ lifecycle
    def _local_reset(self, obs: Observation | None) -> None:
        self._obs = obs
        self._tick = 0
        self._cmd: MachineCommand | None = None
        self._last_sequence = -1
        self._state = CommandState.NO_COMMAND
        self._applied = self.profile.raw.fallback_inputs()
        self._act_state = self.actuator.init()
        self._frames: list[SensorFrame] = []
        self._q_prev: tuple[float, float, float] | None = None
        self._inner_seq = -1
        epoch = obs.stamp.epoch if obs is not None else 0
        if self.sampler is not None:
            self.sampler.reset(epoch)
        self._out_rng = random.Random(sensor_seed(self.suite.seed if self.suite else 0, epoch,
                                                  "<raw_outputs>"))
        self._hist.clear()
        self._reported = ()
        if obs is not None:
            self._report(obs)

    def _report(self, obs: Observation) -> None:
        """Values the machine reports this tick (latency / noise / quantum per output)."""
        fb = obs.machine
        self._hist.append([float(fb.values[i]) for i in self._raw_out])
        out = []
        for j, (delay, std, q, lo, hi) in enumerate(self._omodel):
            v = self._hist[max(0, len(self._hist) - 1 - delay)][j]
            if std > 0:
                v += self._out_rng.gauss(0.0, std)
            if q > 0:
                v = round(v / q) * q
            out.append(min(max(v, lo), hi))
        self._reported = tuple(out)

    def connect(self) -> None:
        if self._connected:
            raise RuntimeError("already connected")
        self.inner.connect()
        self._connected = True
        if self.sampler is not None and any(s.supported for s in self.suite.sensors):
            if not hasattr(self.inner, "sensor_taps"):
                self.inner.disconnect()
                self._connected = False
                raise ValueError("the inner backend has no sensor_taps(); the sensor suite "
                                 f"{self.suite.full_id} cannot be simulated")
            taps = self.inner.sensor_taps()
            missing = sorted({s.mount.link for s in self.suite.sensors if s.supported}
                             - set(taps.links))
            joints = {str(s.param("joint")) for s in self.suite.sensors
                      if s.type == "joint_encoder"}
            missing += sorted(f"joint:{j}" for j in joints - set(taps.joint_q))
            if missing:
                self.inner.disconnect()
                self._connected = False
                raise ValueError(f"the inner backend does not provide {missing} for suite "
                                 f"{self.suite.full_id}")
        self._local_reset(self.inner.observe())

    def disconnect(self) -> None:
        self._cmd = None
        self._connected = False
        self.inner.disconnect()

    def _require(self) -> Observation:
        if not self._connected or self._obs is None:
            raise RuntimeError("backend is disconnected")
        return self._obs

    def reset(self, *, seed: int = 0) -> Observation:
        self._require()
        obs = self.inner.reset(seed=seed)
        self._local_reset(obs)
        return self.observe()

    # ------------------------------------------------------------------ commands
    @property
    def now(self) -> Stamp:
        return self._require().stamp

    def send_command(self, cmd: MachineCommand) -> None:
        try:
            validate_command(cmd, self.schema, self.now, self._last_sequence)
        except ValueError as e:
            self.counters["rejected"] += 1
            self.last_reject = str(e)
            raise
        self.counters["accepted"] += 1
        self._last_sequence = cmd.sequence
        self._cmd = cmd

    def send_action(self, action) -> None:
        raise TypeError("MachineIoBackend takes RAW machine commands: use send_command")

    # ------------------------------------------------------------------ stepping
    def _plant(self, obs: Observation) -> PlantView:
        fb = obs.machine
        o = self.inner.schema.named(fb.values, outputs=True)
        q = (o["articulation_angle"], o["boom_angle"], o["bucket_angle"])
        dt = self.tick_ns / 1e9
        dq = (0.0, 0.0, 0.0) if self._q_prev is None else tuple(
            (a - b) / dt for a, b in zip(q, self._q_prev, strict=True))
        return PlantView(o["vehicle_speed"], q, dq)  # type: ignore[arg-type]

    def step(self, ticks: int = 1) -> Observation:
        obs = self._require()
        if type(ticks) is not int or ticks < 1:
            raise ValueError("ticks must be a positive integer")
        cs = self.profile.canonical
        for _ in range(ticks):
            now = obs.stamp
            cmd = self._cmd
            if cmd is not None and cmd.valid_at(now):
                self._applied, self._state = cmd.values, CommandState.ACTIVE
            else:
                if cmd is not None:
                    self._state = CommandState.EXPIRED
                    self.counters["expired"] += 1
                    self._cmd = None
                self._applied = self.profile.raw.fallback_inputs()
            plant = self._plant(obs)
            self._q_prev = plant.joint_q
            self._act_state, canon = self.actuator.step(self._act_state, self._applied,
                                                        self._state, self.tick_ns, plant)
            self._inner_seq += 1
            self.inner.send_command(MachineCommand(now, now.ns + self.tick_ns, self._inner_seq,
                                                   cs.id, canon, cs))
            obs = self.inner.step(1)
            self._tick += 1
            self._report(obs)
            if self.sampler is not None:
                if self.sampler.due(self._tick):
                    taps = (self.inner.sensor_taps()
                            if any(s.supported for s in self.suite.sensors) else None)
                    self.sampler.on_tick(self._tick, taps)
                self._frames.extend(self.sampler.release(self._tick))
        self._obs = obs
        return self.observe()

    def prepare_next_tick(self) -> bool:
        """Passed to the inner backend (its command-independent part of the next tick, e.g.
        GenesisWheelLoaderBackend.prepare_next_tick); False when it has none."""
        self._require()
        fn = getattr(self.inner, "prepare_next_tick", None)
        return bool(fn()) if fn is not None else False

    def observe(self) -> Observation:
        obs = self._require()
        mfb = MachineFeedback(obs.stamp, self.schema.id, self._reported, self._state,
                              self._last_sequence, tuple(self._applied))
        frames, self._frames = tuple(self._frames), []
        return Observation(obs.stamp, RobotState(), sensors=frames, machine=mfb)

    # ------------------------------------------------------------------ cameras
    # Camera frames are produced by the inner backend; they are not part of the sensor suite
    # (`observe().sensors` carries only the suite's frames). The bridge takes every camera frame
    # through these pass-throughs.
    def enable_frame_drain(self, maxlen: int = 64) -> None:
        fn = getattr(self.inner, "enable_frame_drain", None)
        if fn is None:
            raise ValueError("the inner backend has no cameras (enable_frame_drain)")
        fn(maxlen)

    def drain_frames(self) -> list:
        fn = getattr(self.inner, "drain_frames", None)
        return fn() if fn is not None else []

    def camera_intrinsics(self) -> dict[str, dict]:
        fn = getattr(self.inner, "camera_intrinsics", None)
        return fn() if fn is not None else {}

    def camera_extrinsics(self) -> dict[str, dict]:
        fn = getattr(self.inner, "camera_extrinsics", None)
        return fn() if fn is not None else {}

    def flush_render(self) -> int:
        fn = getattr(self.inner, "flush_render", None)
        return fn() if fn is not None else 0

    # ------------------------------------------------------------------ LiDAR
    # Point clouds come from the inner backend through this separate hand-over; a suite's
    # `type: lidar` sensor stays unsupported (the sampler does not produce clouds).
    def enable_lidar_drain(self, maxlen: int = 16) -> None:
        fn = getattr(self.inner, "enable_lidar_drain", None)
        if fn is None:
            raise ValueError("the inner backend has no LiDAR (enable_lidar_drain)")
        fn(maxlen)

    def drain_lidar(self) -> list:
        fn = getattr(self.inner, "drain_lidar", None)
        return fn() if fn is not None else []

    def flush_lidar(self) -> int:
        fn = getattr(self.inner, "flush_lidar", None)
        return fn() if fn is not None else 0

    def lidar_extrinsics(self) -> dict[str, dict]:
        fn = getattr(self.inner, "lidar_extrinsics", None)
        return fn() if fn is not None else {}

    # ------------------------------------------------------------------ diagnostics
    def sensor_health(self) -> dict[str, dict[str, int]]:
        return self.sampler.health if self.sampler is not None else {}

    def eval_ground_truth(self) -> object | None:
        """PRIVILEGED: the inner backend's pose for EVALUATION only (`eval_pose()`: a dict
        with stamp_ns, epoch, x, y, yaw, v, yaw_rate of the rear_body logical frame; falls
        back to `ground_truth()`)."""
        for name in ("eval_pose", "ground_truth"):
            fn = getattr(self.inner, name, None)
            if callable(fn):
                return fn()
        return None


__all__ = ["MachineIoBackend"]
