"""Mapping between coaria.core.machine types and coaria_msgs (needs the built messages).

Lossless for the header: stamp_ns / clock_domain / epoch / sequence / valid_until_ns are carried
as integers; header.stamp only mirrors stamp_ns for ROS tools. Values are validated with the
same rules as the Core types (out of range or unknown channels raise ValueError, no clamping).
"""
from __future__ import annotations

from builtin_interfaces.msg import Time
from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg

from coaria.core.machine import CommandState, MachineCommand, MachineFeedback, MachineSchema

from .convert import msg_to_command  # noqa: F401 - re-exported (ROS-free)
from .convert import stamp_from as _stamp_from

_STATE_TO_MSG = {CommandState.NO_COMMAND: MachineFeedbackMsg.COMMAND_NO_COMMAND,
                 CommandState.ACTIVE: MachineFeedbackMsg.COMMAND_ACTIVE,
                 CommandState.EXPIRED: MachineFeedbackMsg.COMMAND_EXPIRED}
_STATE_FROM_MSG = {v: k for k, v in _STATE_TO_MSG.items()}


def ns_to_time(ns: int) -> Time:
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def command_to_msg(cmd: MachineCommand, frame_id: str = "") -> MachineCommandMsg:
    m = MachineCommandMsg()
    m.header.stamp = ns_to_time(cmd.stamp.ns)
    m.header.frame_id = frame_id
    m.stamp_ns = cmd.stamp.ns
    m.clock_domain = cmd.stamp.domain.value
    m.epoch = cmd.stamp.epoch
    m.sequence = cmd.sequence
    m.valid_until_ns = cmd.valid_until_ns
    m.schema_id = cmd.schema_id
    m.names = [c.name for c in cmd.schema.inputs] if cmd.schema is not None else []
    m.values = [float(v) for v in cmd.values]
    return m


def feedback_to_msg(fb: MachineFeedback, schema: MachineSchema, *, frame_id: str = "",
                    received: int = 0, rejected: int = 0, overwritten: int = 0,
                    last_reject_reason: str = "") -> MachineFeedbackMsg:
    m = MachineFeedbackMsg()
    m.header.stamp = ns_to_time(fb.stamp.ns)
    m.header.frame_id = frame_id
    m.stamp_ns = fb.stamp.ns
    m.clock_domain = fb.stamp.domain.value
    m.epoch = fb.stamp.epoch
    m.schema_id = fb.schema_id
    m.names = [c.name for c in schema.outputs]
    m.values = [float(v) for v in fb.values]
    m.command_state = _STATE_TO_MSG[fb.command_state]
    m.last_sequence = fb.last_sequence
    m.applied_inputs = [float(v) for v in fb.applied_inputs]
    m.commands_received = received
    m.commands_rejected = rejected
    m.commands_overwritten = overwritten
    m.last_reject_reason = last_reject_reason
    return m


def msg_to_feedback(m: MachineFeedbackMsg) -> MachineFeedback:
    state = _STATE_FROM_MSG.get(m.command_state)
    if state is None:
        raise ValueError(f"unknown command_state {m.command_state}")
    return MachineFeedback(_stamp_from(m), m.schema_id, tuple(float(v) for v in m.values),
                           state, int(m.last_sequence),
                           tuple(float(v) for v in m.applied_inputs))
