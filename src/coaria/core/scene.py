"""Parts of a scene with several machines: its one clock (`SimClock`) and the command side of
each of its machines (`MachineLink`).

Standard library and Core only."""
from __future__ import annotations

from .command_slot import CommandSlot
from .contracts import ClockDomain, Stamp
from .machine import MachineCommand, MachineFeedback, MachineSchema


class SimClock:
    """Simulated time of a scene: whole ticks of `tick_ns` in the current epoch."""

    def __init__(self, tick_ns: int) -> None:
        if type(tick_ns) is not int or tick_ns <= 0:
            raise ValueError("tick_ns must be a positive integer")
        self.tick_ns = tick_ns
        self.tick = 0
        self.epoch = 0

    def restart(self) -> None:
        """New episode: time 0 of the next epoch."""
        self.tick = 0
        self.epoch += 1

    def stamp(self) -> Stamp:
        return Stamp(self.tick * self.tick_ns, ClockDomain.SIM, self.epoch)


class MachineLink:
    """Name, model, schema and commands of one machine of a scene. The base of the machines a
    scene hands out (`coaria.core.interfaces.MachinePort`)."""

    def __init__(self, name: str, model: str, schema: MachineSchema, clock: SimClock) -> None:
        self.name = name
        self.model = model
        self.schema = schema
        self.clock = clock
        self.commands = CommandSlot(schema)

    def send_command(self, cmd: MachineCommand) -> None:
        """The command of this machine from the next tick on; ValueError if rejected
        (`coaria.core.machine.validate_command`)."""
        self.commands.send(cmd, self.clock.stamp())

    def take_inputs(self) -> tuple[dict[str, float], bool]:
        """(inputs of this tick by name, whether they are a valid command)."""
        ok = self.commands.take(self.clock.stamp())
        return self.schema.named(self.commands.applied), ok

    def feedback(self, values: tuple[float, ...]) -> MachineFeedback:
        c = self.commands
        return MachineFeedback(self.clock.stamp(), self.schema.id, values, c.state,
                               c.last_sequence, tuple(c.applied))


def check_ticks(ticks: int) -> None:
    if type(ticks) is not int or ticks < 1:
        raise ValueError("ticks must be a positive integer")
