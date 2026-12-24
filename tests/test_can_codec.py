"""CanCodec (example encoding for a user's own driver; not the contract)."""
import pytest

from coaria.core.machine import ChannelSpec, MachineSchema, SchemaRole
from coaria.machine_io.can_codec import (
    CanCodec,
    CanFrameSpec,
    CanSignal,
    CanSpec,
    crc8_j1850,
    xor8,
)

RAW = MachineSchema("demo", "0.1", (
    ChannelSpec("a", "percent", 0, 100, 50),
    ChannelSpec("b", "rad/s", -1.5, 1.5, 0.0),
    ChannelSpec("fnr", "enum", -1, 1, 0, (-1.0, 0.0, 1.0)),
), (), role=SchemaRole.RAW)


def _spec(order="little", checksum=("xor8", 7)):
    if order == "big" and checksum is not None:  # byte 7 holds the lowest bits in "big"
        checksum = (checksum[0], 0)
    return CanSpec(250000, (CanFrameSpec(0x18FF1000, True, 50, order, (
        CanSignal("a", 0, 16, 0.01),
        CanSignal("b", 16, 16, 0.001, 0.0, True),
        CanSignal("fnr", 32, 2, 1, -1),
    ), (48, 4), checksum),))


@pytest.mark.parametrize("order", ["little", "big"])
@pytest.mark.parametrize("cs", ["xor8", "crc8"])
def test_round_trip(order, cs):
    c = CanCodec(RAW, _spec(order, (cs, 7)))
    for vals in ((50.0, 0.0, 0.0), (12.34, -1.234, -1.0), (100.0, 1.5, 1.0), (0.0, -1.5, 1.0)):
        frames = c.encode(vals, counter=3)
        assert len(frames) == 1 and frames[0][0] == 0x18FF1000 and frames[0][1]
        assert len(frames[0][2]) == 8
        out, counters = c.decode(frames)
        assert out == pytest.approx(vals, abs=1e-9)
        assert counters == {0x18FF1000: 3}


def test_little_vs_big_layout_differs():
    a = CanCodec(RAW, _spec("little")).encode((50.0, 0.0, 0.0))[0][2]
    b = CanCodec(RAW, _spec("big")).encode((50.0, 0.0, 0.0))[0][2]
    assert a[0:2] == (5000).to_bytes(2, "little")
    assert b[6:8] == (5000).to_bytes(2, "big")


def test_signed_encoding():
    c = CanCodec(RAW, _spec())
    data = c.encode((0.0, -0.001, 0.0))[0][2]
    assert int.from_bytes(data[2:4], "little") == 0xFFFF


def test_counter_wrap_repeat_skip():
    c = CanCodec(RAW, _spec())
    v = (50.0, 0.0, 0.0)
    _, last = c.decode(c.encode(v, 15))
    _, last = c.decode(c.encode(v, 16), last)  # wraps to 0: ok
    assert last == {0x18FF1000: 0}
    with pytest.raises(ValueError, match="alive counter"):
        c.decode(c.encode(v, 0), last)  # repeat
    with pytest.raises(ValueError, match="alive counter"):
        c.decode(c.encode(v, 2), last)  # skip


def test_checksum_failure():
    c = CanCodec(RAW, _spec())
    fid, ext, data = c.encode((50.0, 0.0, 0.0))[0]
    bad = bytearray(data)
    bad[0] ^= 0x01
    with pytest.raises(ValueError, match="checksum"):
        c.decode([(fid, ext, bytes(bad))])


def test_out_of_range_values_rejected():
    c = CanCodec(RAW, _spec())
    with pytest.raises(ValueError):
        c.encode((120.0, 0.0, 0.0))
    s = CanSpec(250000, (CanFrameSpec(1, False, 50, "little", (
        CanSignal("a", 0, 16, 0.01), CanSignal("b", 16, 16, 0.001, 0.0, True),
        CanSignal("fnr", 32, 2, 1, -1)), None, None),))
    c2 = CanCodec(RAW, s)
    data = bytearray(c2.encode((50.0, 0.0, 0.0))[0][2])
    data[0:2] = (20000).to_bytes(2, "little")  # 200 %: outside the raw range
    with pytest.raises(ValueError):
        c2.decode([(1, False, bytes(data))])


def test_invalid_specs():
    with pytest.raises(ValueError, match="overlaps"):
        CanFrameSpec(1, False, 50, "little", (CanSignal("a", 0, 16), CanSignal("b", 8, 16)))
    with pytest.raises(ValueError, match="64-bit"):
        CanSignal("a", 60, 8)
    with pytest.raises(ValueError, match="overlaps"):
        CanFrameSpec(1, False, 50, "little", (CanSignal("a", 56, 8),), None, ("xor8", 7))
    with pytest.raises(ValueError, match="without a CAN signal"):
        CanCodec(RAW, CanSpec(250000, (CanFrameSpec(1, False, 50, "little",
                                                    (CanSignal("a", 0, 16),)),)))
    with pytest.raises(ValueError, match="out of range"):
        CanFrameSpec(0x800, False, 50, "little", ())


def test_checksum_functions():
    assert xor8(b"\x01\x02\x04") == 0x07
    assert crc8_j1850(b"123456789") == 0x4B  # SAE J1850 check value


def test_shipped_profile_can_section():
    pytest.importorskip("yaml")
    from coaria.machine_io.files import find_profile, load_profile
    p = load_profile(find_profile("wl_ecu_example"))
    c = CanCodec(p.raw, p.can)
    v = p.raw.fallback_inputs()
    frames = c.encode(v, 0)
    assert len(frames) == 3  # EEC2 + two example frames
    assert c.decode(frames)[0] == pytest.approx(v)
