"""`SensorSuiteBackend`: a sensor suite on a backend WITHOUT a machine I/O profile.

Pure Python wrapper (imports nothing from `coaria.backends`). For machines whose command stays
the backend's own schema (the site machines' joint-level commands, possibly
behind a `coaria.joint_io` converter), it adds what `MachineIoBackend` adds for the wheel
loader's RAW profiles, minus the actuation part:

- commands pass through unchanged (`send_command` -> the inner backend: its schema, clock,
  epoch, expiry and sequence checks);
- the inner backend is stepped tick by tick; on every tick a sensor is due, the
  `SensorSampler` acquires from the inner backend's PRIVILEGED `sensor_taps()` (stamp = the
  tick's simulation time = acquisition time) and releases frames after their latency;
- `observe()`: the inner observation with `state` = `RobotState()` (no truth) and `sensors` =
  the suite frames released since the previous observation (acquisition order). Camera frames
  of the inner backend are NOT put there (they use the `drain_frames` hand-over, as with
  `MachineIoBackend`); `machine` (the feedback: joint / drive encoder values) is the inner's.

The suite must be for the inner backend's machine (`SensorSuite.machine` ==
`inner.sensor_machine`, "wheel_loader" when the backend does not say), and `connect()` checks
that the taps provide every mounted link, encoder joint and track side. Other attributes
(cameras, LiDAR, `machine_info`, `joint_state`, ...) are the inner backend's.
Reset: a new epoch reseeds every noise stream (`sensor_seed`) and restarts the acquisition grid.
"""
from __future__ import annotations

from dataclasses import replace

from coaria.core.contracts import Observation, RobotState, SensorFrame
from coaria.core.sensors import SensorSuite
from coaria.machine_io.sensors.sampler import SensorSampler

TICK_NS = 10_000_000  # 100 Hz physics: the only verified rate


class SensorSuiteBackend:
    def __init__(self, inner, suite: SensorSuite) -> None:
        if inner.tick_ns != TICK_NS:
            raise ValueError(f"SensorSuiteBackend needs a {TICK_NS} ns tick (100 Hz), inner "
                             f"has {inner.tick_ns}")
        machine = getattr(inner, "sensor_machine", "wheel_loader")
        if suite.machine != machine:
            raise ValueError(f"suite {suite.full_id} is for {suite.machine}, the backend "
                             f"simulates {machine}")
        if not callable(getattr(inner, "sensor_taps", None)):
            raise ValueError("the inner backend has no sensor_taps(); the sensor suite "  # noqa: TRY004
                             f"{suite.full_id} cannot be simulated")
        self.inner, self.suite = inner, suite
        self.schema = inner.schema
        self.tick_ns = inner.tick_ns
        self.sampler = SensorSampler(suite, self.tick_ns)
        self._supported = any(s.supported for s in suite.sensors)
        self._frames: list[SensorFrame] = []
        self._tick = 0
        self._obs: Observation | None = None

    def __getattr__(self, name: str):
        if name == "inner":  # not set yet (during __init__)
            raise AttributeError(name)
        return getattr(self.inner, name)

    # ------------------------------------------------------------------ lifecycle
    def _check_taps(self) -> None:
        taps = self.inner.sensor_taps()
        sup = [s for s in self.suite.sensors if s.supported]
        missing = sorted({s.mount.link for s in sup} - set(taps.links))
        joints = {str(s.param("joint")) for s in sup if s.type == "joint_encoder"}
        missing += sorted(f"joint:{j}" for j in joints - set(taps.joint_q))
        sides = {str(s.param("side")) for s in sup if s.type == "track_speed"}
        missing += sorted(f"track:{k}" for k in sides - set(taps.track_surface_speed))
        if missing:
            raise ValueError(f"the inner backend does not provide {missing} for suite "
                             f"{self.suite.full_id}")

    def _local_reset(self, obs: Observation) -> None:
        self._tick = 0
        self._frames = []
        self.sampler.reset(obs.stamp.epoch)
        self._obs = obs

    def connect(self) -> None:
        self.inner.connect()
        try:
            if self._supported:
                self._check_taps()
        except BaseException:
            self.inner.disconnect()
            raise
        self._local_reset(self.inner.observe())

    def disconnect(self) -> None:
        self.inner.disconnect()

    def reset(self, *, seed: int = 0) -> Observation:
        obs = self.inner.reset(seed=seed)
        self._local_reset(obs)
        return self.observe()

    # ------------------------------------------------------------------ commands / stepping
    def send_command(self, cmd) -> None:
        self.inner.send_command(cmd)

    def send_action(self, action) -> None:
        self.inner.send_action(action)

    def step(self, ticks: int = 1) -> Observation:
        if type(ticks) is not int or ticks < 1:
            raise ValueError("ticks must be a positive integer")
        obs = self._obs
        for _ in range(ticks):
            obs = self.inner.step(1)
            self._tick += 1
            if self.sampler.due(self._tick):
                self.sampler.on_tick(self._tick,
                                     self.inner.sensor_taps() if self._supported else None)
            self._frames.extend(self.sampler.release(self._tick))
        self._obs = obs
        return self.observe()

    def observe(self) -> Observation:
        obs = self._obs if self._obs is not None else self.inner.observe()
        frames, self._frames = tuple(self._frames), []
        return replace(obs, state=RobotState(), sensors=frames)

    # ------------------------------------------------------------------ diagnostics
    def sensor_health(self) -> dict[str, dict[str, int]]:
        return self.sampler.health


__all__ = ["SensorSuiteBackend"]
