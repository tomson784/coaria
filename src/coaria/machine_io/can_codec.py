"""RAW values <-> CAN frames: a small codec for the user's own real-machine driver.

NOT part of the contract (the contract is the RAW `MachineCommand`); COARIA sends nothing on a
bus. The frame layout is a YAML subset of a DBC:

- signals: start_bit / length in a 64-bit payload integer; raw integer = round((value - offset)
  / factor); unsigned or two's-complement signed.
- byte_order little: payload integer = int.from_bytes(data, "little") (Intel layout).
  byte_order big: payload integer = int.from_bytes(data, "big") and start_bit counts from the
  least significant bit of that integer. This is a SIMPLIFIED big-endian layout, not the DBC
  Motorola start-bit convention; check the bit positions against the real DBC.
- alive_counter: (start_bit, length); must advance by exactly 1 (mod 2^length) per frame.
- checksum: xor8 or crc8 (SAE J1850: poly 0x1D, init 0xFF, xorout 0xFF) over the other 7
  bytes, stored in byte `byte`.

Pure Python.
"""
from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from coaria.core.machine import MachineSchema

CHECKSUMS = ("xor8", "crc8")


@dataclass(frozen=True)
class CanSignal:
    channel: str
    start_bit: int
    length: int
    factor: float = 1.0
    offset: float = 0.0
    signed: bool = False

    def __post_init__(self) -> None:
        if not (0 <= self.start_bit and 1 <= self.length and self.start_bit + self.length <= 64):
            raise ValueError(f"signal {self.channel}: bits outside the 64-bit payload")
        if self.factor == 0:
            raise ValueError(f"signal {self.channel}: factor must not be 0")


@dataclass(frozen=True)
class CanFrameSpec:
    id: int
    extended: bool
    period_ms: int
    byte_order: str
    signals: tuple[CanSignal, ...]
    alive_counter: tuple[int, int] | None = None  # (start_bit, length)
    checksum: tuple[str, int] | None = None  # (type, byte index)

    def __post_init__(self) -> None:
        if self.byte_order not in ("little", "big"):
            raise ValueError(f"frame {self.id:#x}: byte_order little | big")
        if not 0 <= self.id < (1 << (29 if self.extended else 11)):
            raise ValueError(f"frame id {self.id:#x} out of range")
        if self.period_ms <= 0:
            raise ValueError(f"frame {self.id:#x}: period_ms must be > 0")
        used: list[tuple[str, int, int]] = [(s.channel, s.start_bit, s.length)
                                            for s in self.signals]
        if self.alive_counter is not None:
            sb, ln = self.alive_counter
            if not (0 <= sb and 1 <= ln <= 8 and sb + ln <= 64):
                raise ValueError(f"frame {self.id:#x}: alive counter bits invalid")
            used.append(("alive_counter", sb, ln))
        if self.checksum is not None:
            kind, byte = self.checksum
            if kind not in CHECKSUMS or not 0 <= byte < 8:
                raise ValueError(f"frame {self.id:#x}: checksum must be {CHECKSUMS} in byte 0..7")
            used.append(("checksum", self._byte_bit(byte), 8))
        occupied: dict[int, str] = {}
        for name, sb, ln in used:
            for b in range(sb, sb + ln):
                if b in occupied:
                    raise ValueError(f"frame {self.id:#x}: {name} overlaps {occupied[b]}")
                occupied[b] = name

    def _byte_bit(self, byte: int) -> int:
        """Lowest payload-integer bit of data byte `byte`."""
        return 8 * byte if self.byte_order == "little" else 8 * (7 - byte)


@dataclass(frozen=True)
class CanSpec:
    bitrate: int
    frames: tuple[CanFrameSpec, ...]

    def __post_init__(self) -> None:
        ids = [(f.id, f.extended) for f in self.frames]
        if len(set(ids)) != len(ids):
            raise ValueError("duplicate CAN frame ids")
        if self.bitrate <= 0:
            raise ValueError("bitrate must be > 0")


def xor8(data: bytes) -> int:
    x = 0
    for b in data:
        x ^= b
    return x


def crc8_j1850(data: bytes) -> int:
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


_CHECK = {"xor8": xor8, "crc8": crc8_j1850}


class CanCodec:
    """Encode RAW values (schema input order) into frames and decode them back."""

    def __init__(self, raw: MachineSchema, spec: CanSpec) -> None:
        self.raw, self.spec = raw, spec
        seen: dict[str, int] = {}
        for f in spec.frames:
            for s in f.signals:
                if s.channel not in {c.name for c in raw.inputs}:
                    raise ValueError(f"CAN signal {s.channel!r} is not a raw input of {raw.id}")
                if s.channel in seen:
                    raise ValueError(f"raw input {s.channel} appears in two CAN signals")
                seen[s.channel] = f.id
        missing = [c.name for c in raw.inputs if c.name not in seen]
        if missing:
            raise ValueError(f"raw inputs without a CAN signal: {missing}")

    @staticmethod
    def _to_bytes(f: CanFrameSpec, word: int) -> bytes:
        return word.to_bytes(8, f.byte_order)

    @staticmethod
    def _to_word(f: CanFrameSpec, data: bytes) -> int:
        if len(data) != 8:
            raise ValueError(f"frame {f.id:#x}: expected 8 data bytes, got {len(data)}")
        return int.from_bytes(data, f.byte_order)

    def encode(self, values: Sequence[float], counter: int = 0) -> list[tuple[int, bool, bytes]]:
        self.raw.check_inputs(tuple(values))
        named = self.raw.named(tuple(values))
        out = []
        for f in self.spec.frames:
            word = 0
            for s in f.signals:
                n = round((named[s.channel] - s.offset) / s.factor)
                lo, hi = ((-(1 << (s.length - 1)), (1 << (s.length - 1)) - 1) if s.signed
                          else (0, (1 << s.length) - 1))
                if not lo <= n <= hi:
                    raise ValueError(f"{s.channel}: {named[s.channel]} does not fit "
                                     f"{s.length} bits (raw {n})")
                word |= (n & ((1 << s.length) - 1)) << s.start_bit
            if f.alive_counter is not None:
                sb, ln = f.alive_counter
                word |= (counter % (1 << ln)) << sb
            data = bytearray(self._to_bytes(f, word))
            if f.checksum is not None:
                kind, byte = f.checksum
                data[byte] = _CHECK[kind](bytes(data[:byte] + data[byte + 1:]))
            out.append((f.id, f.extended, bytes(data)))
        return out

    def decode(self, frames: Sequence[tuple[int, bool, bytes]],
               last_counters: dict[int, int] | None = None
               ) -> tuple[tuple[float, ...], dict[int, int]]:
        """Values in raw schema order, plus the new counters (frame id -> counter). Raises
        ValueError on a missing frame, checksum or counter error, or an invalid value."""
        last = dict(last_counters or {})
        got = {(fid, ext): bytes(data) for fid, ext, data in frames}
        named: dict[str, float] = {}
        for f in self.spec.frames:
            data = got.get((f.id, f.extended))
            if data is None:
                raise ValueError(f"frame {f.id:#x} missing")
            if f.checksum is not None:
                kind, byte = f.checksum
                if data[byte] != _CHECK[kind](data[:byte] + data[byte + 1:]):
                    raise ValueError(f"frame {f.id:#x}: checksum mismatch")
            word = self._to_word(f, data)
            if f.alive_counter is not None:
                sb, ln = f.alive_counter
                c = (word >> sb) & ((1 << ln) - 1)
                if f.id in last and (c - last[f.id]) % (1 << ln) != 1:
                    raise ValueError(f"frame {f.id:#x}: alive counter {last[f.id]} -> {c}")
                last[f.id] = c
            for s in f.signals:
                n = (word >> s.start_bit) & ((1 << s.length) - 1)
                if s.signed and n >= 1 << (s.length - 1):
                    n -= 1 << s.length
                named[s.channel] = round(n * s.factor + s.offset, 9)
        values = tuple(named[c.name] for c in self.raw.inputs)
        self.raw.check_inputs(values)
        return values, last


def can_spec_from_mapping(o) -> CanSpec:
    """`can:` section of a profile (strict reader from coaria.machine_io.files)."""
    from coaria.machine_io.files import _bool, _int, _list, _num, _Obj, _str
    frames = []
    for i, fd in enumerate(_list(o.get("frames"), o.p("frames"))):
        f = _Obj(fd, f"{o.p('frames')}[{i}]")
        sigs = []
        for j, sd in enumerate(_list(f.get("signals"), f.p("signals"))):
            s = _Obj(sd, f"{f.p('signals')}[{j}]")
            sigs.append(CanSignal(_str(s.get("channel"), s.p("channel")),
                                  _int(s.get("start_bit"), s.p("start_bit")),
                                  _int(s.get("length"), s.p("length")),
                                  _num(s.get("factor", 1.0), s.p("factor")),
                                  _num(s.get("offset", 0.0), s.p("offset")),
                                  _bool(s.get("signed", False), s.p("signed"))))
            s.done()
        ac = cs = None
        if f.get("alive_counter", None) is not None:
            a = f.obj("alive_counter")
            ac = (_int(a.get("start_bit"), a.p("start_bit")), _int(a.get("length"),
                                                                   a.p("length")))
            a.done()
        if f.get("checksum", None) is not None:
            c = f.obj("checksum")
            cs = (_str(c.get("type"), c.p("type")), _int(c.get("byte"), c.p("byte")))
            c.done()
        frames.append(CanFrameSpec(_int(f.get("id"), f.p("id")),
                                   _bool(f.get("extended", False), f.p("extended")),
                                   _int(f.get("period_ms"), f.p("period_ms")),
                                   _str(f.get("byte_order", "little"), f.p("byte_order")),
                                   tuple(sigs), ac, cs))
        f.done()
    spec = CanSpec(_int(o.get("bitrate"), o.p("bitrate")), tuple(frames))
    o.done()
    return spec


__all__ = ["CanCodec", "CanFrameSpec", "CanSignal", "CanSpec", "can_spec_from_mapping",
           "crc8_j1850", "xor8"]
