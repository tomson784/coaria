"""The command rules of ONE machine in a simulator (`CommandSlot`): which `MachineCommand` is
accepted, which inputs a tick applies, and what the feedback reports about it.

Standard library and Core only."""
from __future__ import annotations

from .contracts import Stamp
from .machine import CommandState, MachineCommand, MachineSchema, validate_command


class CommandSlot:
    """The last accepted command of a machine and the inputs in effect.

    `send` stores a command that passes `validate_command`; `take`, once per tick, gives the
    inputs of that tick: the command while it is valid, afterwards the schema's fallback."""

    schema: MachineSchema
    state: CommandState
    last_sequence: int  # of the last accepted command since the reset, -1: none
    applied: tuple[float, ...]  # inputs of the last tick, in schema order

    def __init__(self, schema: MachineSchema) -> None:
        self.schema = schema
        self.reset()

    def reset(self) -> None:
        """New episode: no command, the sequence starts again."""
        self._cmd: MachineCommand | None = None
        self.last_sequence = -1
        self.state = CommandState.NO_COMMAND
        self.applied = self.schema.fallback_inputs()

    @property
    def pending(self) -> bool:
        """A command is kept that no tick has found expired yet."""
        return self._cmd is not None

    def clear(self) -> None:
        """Forget the command; sequence, state and inputs stay as last reported."""
        self._cmd = None

    def send(self, cmd: MachineCommand, now: Stamp) -> None:
        """Accept `cmd` or raise ValueError; a rejected command changes nothing."""
        validate_command(cmd, self.schema, now, self.last_sequence)
        self.last_sequence = cmd.sequence
        self._cmd = cmd

    def take(self, now: Stamp) -> bool:
        """Set `applied` and `state` for the tick at `now`. False without a valid command: the
        fallback inputs apply, and position / torque joints hold where they are."""
        cmd = self._cmd
        if cmd is not None and cmd.valid_at(now):
            self.applied, self.state = cmd.values, CommandState.ACTIVE
            return True
        if cmd is not None:
            self.state = CommandState.EXPIRED
            self._cmd = None
        self.applied = self.schema.fallback_inputs()
        return False
