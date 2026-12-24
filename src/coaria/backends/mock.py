"""Deterministic toy state transition; NOT a physical wheel loader model."""
from dataclasses import replace
from math import pi

from coaria.core.contracts import Action, Capabilities, ClockDomain, Observation, RobotState, Stamp
from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD


def clamp(value: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, value))


class MockBackend:
    capabilities = Capabilities("mock", simulation=True, can_step=True, can_reset=True,
                                state_source="ideal")

    def __init__(self, tick_ns: int = 10_000_000) -> None:
        if type(tick_ns) is not int or tick_ns <= 0:
            raise ValueError("tick_ns must be a positive integer")
        self.tick_ns = tick_ns
        self._connected = False
        self._epoch = 0
        self._tick = 0
        self._state = RobotState()
        self._action: Action | None = None
        self._last_sequence = -1

    def connect(self) -> None:
        if self._connected:
            raise RuntimeError("already connected")
        self._connected = True
        self.reset()

    def disconnect(self) -> None:
        self._action = None
        self._connected = False

    def _require_connected(self) -> None:
        if not self._connected:
            raise RuntimeError("backend is disconnected")

    def _stamp(self) -> Stamp:
        return Stamp(self._tick * self.tick_ns, ClockDomain.SIM, self._epoch)

    def observe(self) -> Observation:
        self._require_connected()
        return Observation(self._stamp(), self._state)

    def reset(self, *, seed: int = 0) -> Observation:
        self._require_connected()
        # seed reserved; mock has no random transitions
        self._epoch += 1
        self._tick = 0
        self._state = RobotState()
        self._action = None
        self._last_sequence = -1
        return self.observe()

    def send_action(self, action: Action) -> None:
        self._require_connected()
        if not action.valid_at(self._stamp()):
            raise ValueError("action expired, future-dated or from a different clock/epoch")
        if action.sequence <= self._last_sequence:
            raise ValueError("action sequence must increase")
        self._last_sequence = action.sequence
        self._action = action

    def step(self, ticks: int = 1) -> Observation:
        self._require_connected()
        if type(ticks) is not int or ticks < 1:
            raise ValueError("ticks must be a positive integer")
        dt = self.tick_ns / 1e9
        for _ in range(ticks):
            a = self._action
            if a is not None and a.valid_at(self._stamp()):
                # Instantaneous velocity and steering response are intentionally fake.
                self._state = RobotState(
                    clamp(a.target_vehicle_velocity, -2.0, 2.0),
                    clamp(a.target_articulation_angle, -ARTICULATION_LIMIT_RAD, ARTICULATION_LIMIT_RAD),
                    clamp(self._state.boom_angle + clamp(a.target_boom_velocity, -1., 1.) * dt,
                          -0.3, 1.3),
                    clamp(self._state.bucket_angle + clamp(a.target_bucket_velocity, -1., 1.) * dt,
                          -pi / 2, pi / 2),
                )
            else:
                # Mock timeout: stop motion and hold angles.
                self._state = replace(self._state, vehicle_velocity=0.)
                self._action = None
            self._tick += 1
        return self.observe()
