"""Shared-memory layout between the C++ ROS front-end and the Python physics host.

ROS-free. One POSIX shared-memory segment (/dev/shm/coaria_bridge_<pid>_<rand>, mode 0600)
created by the Python host, mapped by the C++ front-end (ros2/coaria_bridge_cpp). The host
writes the layout (offsets, sizes, schema) into the header; the front-end refuses a segment
whose magic, version or struct sizes differ from its own (`coaria_bridge_cpp --print-layout`).

Regions (all little-endian, naturally aligned, x86-64):
- header: layout, schema id and channel names (host), RMW id (front-end); since VERSION 2 the
  joint_states map after them (`JS_MAP`): n_joint_states = 0 is
  the wheel loader (articulation, boom, bucket from `FEEDBACK.joints`, as in VERSION 1);
  n_joint_states > 0 a site machine: the work joints by URDF name, position = feedback
  values[pos_idx], velocity = values[vel_idx] (the indices the backend's
  `joint_state_indices()` reports, same values as its `joint_state(obs)`). Fixed for the
  segment's life; the regions below and their offsets are those of VERSION 1. The host writes
  VERSION 2 only for a non-empty map and VERSION 1 otherwise (`header_version`), so the
  wheel loader still runs with the VERSION 1 front-ends of images built before this change.
- feedback: `FEEDBACK` written by the host after every step (seqlock: `seq` odd while writing),
  read by the front-end, which publishes feedback / clock / joint_states.
- latest (realtime): `LATEST` latest-wins command slot written by the front-end (seqlock;
  `wcount` counts writes, so the host counts the commands it never took as overwritten).
- reply / request (lockstep): one step at a time. The front-end writes the request (queued
  topic commands in arrival order, optional request command, ticks) and rings the doorbell; the
  host steps, writes the feedback and the reply, rings back. No concurrent access.

Doorbells: two AF_UNIX SOCK_SEQPACKET socket pairs (the front-end inherits its ends):
- rpc (lockstep): front-end -> host b"S" (step request ready), host -> front-end b"R" (reply).
- evt: host -> front-end b"I" (initial feedback written, start ROS), b"F" (feedback ready,
  realtime, sent non-blocking: the physics loop never waits on ROS), b"X" (host failed),
  b"Q" (quit); front-end -> host b"A" (attached), b"Y" (ROS ready).
End of file on either socket means the peer process is gone.

Seqlocks rely on x86-64 store / load ordering (TSO) for the Python side, which cannot issue
memory fences. Other architectures are not supported by this prototype.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

MAGIC = 0x3148534149524F43  # b"COARISH1" little-endian
VERSION = 2  # 2: JS_MAP after the VERSION 1 header
# Written when JS_MAP is empty (the wheel loader): the VERSION 1 front-ends of the existing
# images accept the segment (they read neither the header size nor JS_MAP, whose
# n_joint_states is 0); a VERSION 2 front-end accepts VERSION 1 with n_joint_states 0.
VERSION_V1 = 1
MAX_CH = 16
NAME_LEN = 32
SCHEMA_LEN = 64
DOMAIN_LEN = 16
TEXT_LEN = 256
RMW_LEN = 64

MODE_REALTIME = 0
MODE_LOCKSTEP = 1
FLAG_OVERSIZE = 1  # the command did not fit the slot (rejected by the host)
FLAG_NUL = 2  # a string field contains a NUL byte (cut in the slot; rejected by the host)

# CmdSlot: stamp_ns, sequence, valid_until_ns, epoch, n_values, n_names, flags, clock_domain,
# schema_id, values[16], names[16][32]
CMD = struct.Struct(f"<qQqIIII{DOMAIN_LEN}s{SCHEMA_LEN}s{MAX_CH}d{MAX_CH * NAME_LEN}s")
# Feedback: seq, stamp_ns, last_sequence, epoch, command_state, n_values, n_applied,
# clock_domain, schema_id, values[16], applied[16], joints[3], received, rejected, overwritten,
# ticks, overruns, resyncs, step_ticks, step_s_sum, step_s_max, connect_s, failed, pad,
# last_reject_reason, failed_msg
FEEDBACK = struct.Struct(f"<QqqIIII{DOMAIN_LEN}s{SCHEMA_LEN}s{MAX_CH}d{MAX_CH}d3d"
                         f"7Q3dII{TEXT_LEN}s{TEXT_LEN}s")
FB_BODY = struct.Struct(FEEDBACK.format.replace("<Q", "<", 1))  # without seq
LATEST_HEAD = struct.Struct("<QQ")  # seq, wcount; CMD follows
REQ_HEAD = struct.Struct("<QIIII")  # call_id, ticks, n_queued, with_command, pad; CMD x (1 + n)
REPLY = struct.Struct(f"<QII{TEXT_LEN}s")  # call_id, success, stepped, message
REPLY_BODY = struct.Struct(f"<II{TEXT_LEN}s")  # written first; call_id last (completion mark)
# Header: magic, version, mode, total_size, queue_capacity, n_inputs, n_outputs, sizeof_cmd,
# sizeof_fb, sizeof_req_head, off_fb, off_latest, off_req, off_reply, tick_ns, schema_id,
# input_names, output_names, rmw, attached, pad
# input_names, output_names, rmw, attached, pad (VERSION 1 fields, offsets unchanged), then
# JS_MAP: n_joint_states, pad, js_names, js_pos_idx, js_vel_idx
HEADER_V1 = struct.Struct(f"<QIIQIIIIIIQQQQq{SCHEMA_LEN}s{MAX_CH * NAME_LEN}s"
                          f"{MAX_CH * NAME_LEN}s{RMW_LEN}sII")
JS_MAP = struct.Struct(f"<II{MAX_CH * NAME_LEN}s{MAX_CH}i{MAX_CH}i")
HEADER = struct.Struct(HEADER_V1.format + JS_MAP.format[1:])
HEADER_RMW_OFFSET = HEADER_V1.size - 8 - RMW_LEN
HEADER_JS_OFFSET = HEADER_V1.size

OFF_FB = 4096
OFF_LATEST = OFF_FB + 1024
OFF_REPLY = OFF_LATEST + 1024
OFF_REQ = OFF_REPLY + 512

assert CMD.size == 760 and FEEDBACK.size == 1000 and HEADER_V1.size == 1248
assert HEADER.size == 1248 + JS_MAP.size == 1896 and HEADER.size <= OFF_FB
assert REQ_HEAD.size == 24 and REPLY.size == 272 and LATEST_HEAD.size + CMD.size <= 1024


def layout(queue_capacity: int) -> dict[str, int]:
    """Offsets and sizes (compared with `coaria_bridge_cpp --print-layout` by the tests)."""
    return {"sizeof_cmd": CMD.size, "sizeof_fb": FEEDBACK.size, "sizeof_header": HEADER.size,
            "sizeof_req_head": REQ_HEAD.size, "sizeof_reply": REPLY.size,
            "sizeof_latest_head": LATEST_HEAD.size, "header_off_js": HEADER_JS_OFFSET,
            "off_fb": OFF_FB, "off_latest": OFF_LATEST,
            "off_reply": OFF_REPLY, "off_req": OFF_REQ,
            "total_size": OFF_REQ + REQ_HEAD.size + CMD.size * (1 + queue_capacity)}


def pack_js_map(names=(), pos_idx=(), vel_idx=()) -> tuple:
    """JS_MAP fields: () = the wheel loader's fixed joints (n_joint_states 0)."""
    n = len(names)
    if not (n == len(pos_idx) == len(vel_idx)) or n > MAX_CH:
        raise ValueError(f"joint_states map: {n} names, {len(pos_idx)} position and "
                         f"{len(vel_idx)} velocity indices (at most {MAX_CH})")
    for name in names:
        if len(name.encode("utf-8")) >= NAME_LEN or "\0" in name:
            raise ValueError(f"joint name {name!r} does not fit the shared memory "
                             f"(< {NAME_LEN} bytes, no NUL)")
    pad = [-1] * (MAX_CH - n)
    return (n, 0, pack_names(names), *pos_idx, *pad, *vel_idx, *pad)


def header_version(names=()) -> int:
    """VERSION written in the header: 1 for an empty joint_states map (wheel loader, readable
    by VERSION 1 front-ends), 2 only for site machines (their work joints in JS_MAP)."""
    return VERSION if names else VERSION_V1


def enc(s: str, n: int) -> bytes:
    """UTF-8, truncated to n - 1 bytes (NUL-terminated in the slot)."""
    b = s.encode("utf-8")[: n - 1]
    return b.decode("utf-8", "ignore").encode("utf-8")


def dec(b: bytes) -> str:
    return b.split(b"\0", 1)[0].decode("utf-8", "replace")


def pack_names(names, n: int = MAX_CH) -> bytes:
    out = bytearray(n * NAME_LEN)
    for i, name in enumerate(names[:n]):
        e = enc(name, NAME_LEN)
        out[i * NAME_LEN: i * NAME_LEN + len(e)] = e
    return bytes(out)


def unpack_names(b: bytes, count: int) -> list[str]:
    return [dec(b[i * NAME_LEN:(i + 1) * NAME_LEN]) for i in range(count)]


@dataclass(slots=True)
class SlotCommand:
    """A command decoded from a slot: the MachineCommand message fields that
    `convert.msg_to_command` reads, plus the oversize and NUL flags."""
    stamp_ns: int
    sequence: int
    valid_until_ns: int
    epoch: int
    clock_domain: str
    schema_id: str
    values: list[float]
    names: list[str]
    oversize: bool = False
    has_nul: bool = False


def decode_cmd(buf, off: int) -> SlotCommand:
    (stamp, seq, valid, epoch, nv, nn, flags, dom, sid, *rest) = CMD.unpack_from(buf, off)
    vals, names = rest[:MAX_CH], rest[MAX_CH]
    nv, nn = min(nv, MAX_CH), min(nn, MAX_CH)
    return SlotCommand(stamp, seq, valid, epoch, dec(dom), dec(sid), list(vals[:nv]),
                       unpack_names(names, nn) if nn else [], bool(flags & FLAG_OVERSIZE),
                       bool(flags & FLAG_NUL))


def encode_cmd(buf, off: int, c: SlotCommand) -> None:
    """Test helper (the front-end encodes in C++)."""
    vals = list(c.values[:MAX_CH]) + [0.0] * (MAX_CH - min(len(c.values), MAX_CH))
    nul = any("\0" in t for t in (c.clock_domain, c.schema_id, *c.names[:MAX_CH]))
    flags = (FLAG_OVERSIZE if c.oversize else 0) | (FLAG_NUL if c.has_nul or nul else 0)
    CMD.pack_into(buf, off, c.stamp_ns, c.sequence, c.valid_until_ns, c.epoch,
                  min(len(c.values), MAX_CH), min(len(c.names), MAX_CH),
                  flags, enc(c.clock_domain, DOMAIN_LEN),
                  enc(c.schema_id, SCHEMA_LEN), *vals, pack_names(c.names))
