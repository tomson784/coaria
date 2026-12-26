"""`CommandSlot`: the command rules of one machine. Standard library and Core only."""
import pytest

from coaria.core.command_slot import CommandSlot
from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA, CommandState, MachineCommand, joint_rate_schema

TICK = 10_000_000
SCHEMA = joint_rate_schema("m_joints", [("boom", 0.5)], [("wheel", 3.0)])


def at(tick, epoch=1, domain=ClockDomain.SIM):
    return Stamp(tick * TICK, domain, epoch)


def cmd(sequence, tick=0, ticks=3, values=(0.2, 1.0), schema_id=SCHEMA.id, epoch=1):
    st = at(tick, epoch)
    return MachineCommand(st, st.ns + ticks * TICK, sequence, schema_id, values)


def reported(slot):
    return slot.state, slot.last_sequence, slot.applied


def test_no_command_applies_the_fallback():
    slot = CommandSlot(WHEEL_LOADER_SCHEMA)
    assert slot.take(at(0)) is False
    assert reported(slot) == (CommandState.NO_COMMAND, -1, WHEEL_LOADER_SCHEMA.fallback_inputs())
    assert slot.applied != WHEEL_LOADER_SCHEMA.neutral_inputs()  # the service brake


def test_command_applies_up_to_its_last_tick():
    slot = CommandSlot(SCHEMA)
    slot.send(cmd(4), at(0))
    assert reported(slot) == (CommandState.NO_COMMAND, 4, (0.0, 0.0))  # applied by a tick only
    for k in range(3):
        assert slot.take(at(k)) is True
        assert reported(slot) == (CommandState.ACTIVE, 4, (0.2, 1.0))
    for k in (3, 4):
        assert slot.take(at(k)) is False
        assert reported(slot) == (CommandState.EXPIRED, 4, (0.0, 0.0))
    slot.send(cmd(5, tick=5), at(5))
    assert slot.take(at(5)) and slot.state is CommandState.ACTIVE


@pytest.mark.parametrize("bad, match", [
    (cmd(6, schema_id="other/0.1"), "machine expects"),
    (cmd(6, values=(0.2,)), "inputs, got"),
    (cmd(6, values=(0.9, 0.0)), "outside"),
    (cmd(6, epoch=0), "clock/epoch"),
    (cmd(6, tick=2), "future-dated"),
    (cmd(6, ticks=1), "expired"),  # valid_until_ns is exclusive
    (cmd(5), "sequence must increase"),
])
def test_rejected_command_changes_nothing(bad, match):
    slot = CommandSlot(SCHEMA)
    slot.send(cmd(5), at(0))
    slot.take(at(0))
    before = reported(slot)
    with pytest.raises(ValueError, match=match):
        slot.send(bad, at(1))
    assert reported(slot) == before
    assert slot.take(at(1)) and reported(slot) == before


def test_clear_forgets_the_command_and_reset_the_sequence():
    slot = CommandSlot(SCHEMA)
    slot.send(cmd(2), at(0))
    slot.take(at(0))
    slot.clear()
    assert reported(slot) == (CommandState.ACTIVE, 2, (0.2, 1.0))
    assert slot.take(at(1)) is False
    with pytest.raises(ValueError, match="sequence"):
        slot.send(cmd(2), at(1))
    slot.reset()
    assert reported(slot) == (CommandState.NO_COMMAND, -1, (0.0, 0.0))
    slot.send(cmd(0, epoch=2), at(0, epoch=2))
