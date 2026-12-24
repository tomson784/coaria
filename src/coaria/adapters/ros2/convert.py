"""Command conversion and checks shared by the rclpy bridge and the shared-memory host
(ROS-free: works on any object with the MachineCommand message fields).

`msg_to_command` is the single place where a received command message (coaria_msgs, or the
same fields decoded from the shared-memory slot of the C++ front-end) becomes a
`MachineCommand`. Values are validated with the Core rules (no clamping); the backend's
`send_command` then checks clock / epoch / expiry / sequence (`validate_command`).
"""
from __future__ import annotations

from collections.abc import Mapping, Sequence

from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine import SCHEMAS, MachineCommand, MachineSchema

INT64_MAX = 2**63 - 1


def stamp_from(msg) -> Stamp:
    try:
        domain = ClockDomain(msg.clock_domain)
    except ValueError:
        raise ValueError(f"unknown clock domain {msg.clock_domain!r}") from None
    return Stamp(int(msg.stamp_ns), domain, int(msg.epoch))


def msg_to_command(m, schemas: Mapping[str, MachineSchema] = SCHEMAS) -> MachineCommand:
    """Convert and check a command message (raises ValueError / KeyError -> ValueError)."""
    seq = int(m.sequence)
    if not 0 <= seq <= INT64_MAX:  # feedback.last_sequence is int64 (MachineFeedback.msg)
        raise ValueError(f"sequence {seq} outside 0..2**63-1")
    schema = schemas.get(m.schema_id)
    if schema is None:
        raise ValueError(f"unknown schema {m.schema_id!r}")
    values: Sequence[float] = [float(v) for v in m.values]
    names = list(m.names)
    if names:
        if len(names) != len(values):
            raise ValueError("names and values differ in length")
        if len(set(names)) != len(names):
            raise ValueError("duplicate channel names")
        v = list(schema.neutral_inputs())
        for n, x in zip(names, values, strict=True):
            try:
                v[schema.input_index(n)] = x
            except KeyError as e:
                raise ValueError(str(e)) from None
        values = v
    elif len(values) != len(schema.inputs):
        raise ValueError(f"{schema.id}: expected {len(schema.inputs)} values, got {len(values)}")
    return MachineCommand(stamp_from(m), int(m.valid_until_ns), seq, schema.id,
                          tuple(values), schema)
