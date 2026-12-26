"""Separate robot I/O, simulated time advancement and policy contracts."""
from collections.abc import Mapping
from typing import Protocol, runtime_checkable

from .contracts import Action, Capabilities, Observation, Stamp
from .machine import MachineCommand, MachineSchema


class RobotBackend(Protocol):
    @property
    def capabilities(self) -> Capabilities: ...
    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def observe(self) -> Observation: ...
    def send_action(self, action: Action) -> None: ...


class SimulationBackend(RobotBackend, Protocol):
    def reset(self, *, seed: int = 0) -> Observation: ...
    def step(self, ticks: int = 1) -> Observation: ...


@runtime_checkable
class CommandSimBackend(Protocol):
    """A simulated machine driven by `MachineCommand`s of its `schema` (machine or joint level).

    `send_command` applies the receiver checks of `coaria.core.machine.validate_command`. `step`
    advances `ticks` ticks of `tick_ns`; a tick without a valid command applies the schema's
    fallback inputs (joints with a position or torque command hold where they are instead, see
    `coaria.core.machine.joint_command_schema`), and `observe().machine` reports the command
    state and the applied inputs.
    `isinstance` checks only that the members are present; tests/test_command_backend_protocol.py
    checks the clock, the receiver checks, that a command drives the machine and that it stops
    doing so on expiry. The hold of position and torque joints is checked in
    tests/test_machine_package_custom.py."""
    schema: MachineSchema
    tick_ns: int

    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def observe(self) -> Observation: ...
    def send_command(self, cmd: MachineCommand) -> None: ...  # raises ValueError if rejected
    def step(self, ticks: int = 1) -> Observation: ...


@runtime_checkable
class MachinePort(Protocol):
    """One machine of a `SceneBackend`: it takes the `MachineCommand`s of its `schema` and
    reports what it measures. Its `name` is its address; machines of one model have the same
    schema id. The rules of `send_command`, expiry and fallback are those of
    `CommandSimBackend`."""
    name: str
    model: str
    schema: MachineSchema

    def send_command(self, cmd: MachineCommand) -> None: ...  # raises ValueError if rejected
    def observe(self) -> Observation: ...


@runtime_checkable
class SceneBackend(Protocol):
    """A simulated scene with any number of machines on one clock. `step` and `reset` return the
    observation of every machine by name; one tick moves them all."""
    machines: Mapping[str, MachinePort]
    tick_ns: int

    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def stamp(self) -> Stamp: ...
    def reset(self, *, seed: int = 0) -> dict[str, Observation]: ...
    def step(self, ticks: int = 1) -> dict[str, Observation]: ...


class Policy(Protocol):
    def reset(self) -> None: ...
    def act(self, observation: Observation) -> Action: ...
