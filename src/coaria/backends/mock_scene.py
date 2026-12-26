"""A scene of several mock machines without a simulator (`MockScene`), for tests of code that
drives a `core.interfaces.SceneBackend`. Joints follow their rates at once and stop at their
limits; there is no terrain and no pose. Standard library and Core only."""
from __future__ import annotations

from collections.abc import Mapping
from types import MappingProxyType

from coaria.core.contracts import Observation, RobotState, Stamp
from coaria.core.machine import MachineSchema, joint_rate_schema
from coaria.core.scene import MachineLink, SimClock, check_ticks

JOINT_LIMIT = 1.0  # rad, |angle| of every mock work joint


def mock_schema(model: str) -> MachineSchema:
    """`<model>_joints/0.1`: two work joints and two drives."""
    return joint_rate_schema(f"{model}_joints", [("boom_joint", 0.5), ("tool_joint", 1.0)],
                             [("drive_left", 5.0), ("drive_right", 5.0)])


class MockSceneMachine(MachineLink):
    """One machine of a `MockScene`."""

    def __init__(self, name: str, model: str, clock: SimClock) -> None:
        super().__init__(name, model, mock_schema(model), clock)
        self.reset()

    def reset(self) -> None:
        self.commands.reset()
        self.q = {"boom_joint": 0.0, "tool_joint": 0.0}
        self.speed = {f"{n}_velocity": 0.0 for n in self.schema.named(self.commands.applied)}

    def tick(self, dt: float) -> None:
        inputs, _ = self.take_inputs()
        for j, q in self.q.items():
            self.q[j] = min(max(q + inputs[j] * dt, -JOINT_LIMIT), JOINT_LIMIT)
            inputs[j] = (self.q[j] - q) / dt
        self.speed = {f"{n}_velocity": v for n, v in inputs.items()}

    def observe(self) -> Observation:
        named = {**{f"{j}_position": q for j, q in self.q.items()}, **self.speed}
        values = tuple(float(named[c.name]) for c in self.schema.outputs)
        return Observation(self.clock.stamp(), RobotState(), (), machine=self.feedback(values))


class MockScene:
    """`machines`: (name, model) of each machine; any model name will do."""

    def __init__(self, machines: tuple[tuple[str, str], ...], tick_ns: int = 10_000_000) -> None:
        self.tick_ns = tick_ns
        self.clock = SimClock(tick_ns)
        names = [n for n, _ in machines]
        if len(set(names)) != len(names):
            raise ValueError("machine names must be unique")
        self.machines: Mapping[str, MockSceneMachine] = MappingProxyType(
            {n: MockSceneMachine(n, m, self.clock) for n, m in machines})
        self._connected = False

    def connect(self) -> None:
        self._connected = True
        self.reset()

    def disconnect(self) -> None:
        for m in self.machines.values():
            m.commands.clear()
        self._connected = False

    def stamp(self) -> Stamp:
        return self.clock.stamp()

    def _require(self) -> None:
        if not self._connected:
            raise RuntimeError("scene is disconnected")

    def reset(self, *, seed: int = 0) -> dict[str, Observation]:
        self._require()
        self.clock.restart()
        for m in self.machines.values():
            m.reset()
        return self.observe()

    def step(self, ticks: int = 1) -> dict[str, Observation]:
        self._require()
        check_ticks(ticks)
        for _ in range(ticks):
            for m in self.machines.values():
                m.tick(self.tick_ns / 1e9)
            self.clock.tick += 1
        return self.observe()

    def observe(self) -> dict[str, Observation]:
        return {n: m.observe() for n, m in self.machines.items()}


__all__ = ["MockScene", "MockSceneMachine", "mock_schema"]
