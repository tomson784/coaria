"""ROS-free command conversion (convert.msg_to_command) and the shared-memory slot codec."""
from __future__ import annotations

import mmap
from types import SimpleNamespace

import pytest

from coaria.adapters.ros2 import shm
from coaria.adapters.ros2.convert import INT64_MAX, msg_to_command
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S


def msg(sequence=0, **kw):
    return SimpleNamespace(**{"stamp_ns": 0, "clock_domain": "sim", "epoch": 0,
                              "sequence": sequence, "valid_until_ns": 10**9, "schema_id": S.id,
                              "values": [0.5], "names": ["accelerator"], **kw})


def test_sequence_range():
    assert msg_to_command(msg(INT64_MAX)).sequence == INT64_MAX
    for bad in (INT64_MAX + 1, 2**64 - 1, -1):
        with pytest.raises(ValueError, match="sequence"):
            msg_to_command(msg(bad))


def test_slot_flags_nul_strings():
    buf = mmap.mmap(-1, shm.CMD.size)
    c = shm.SlotCommand(1, 2, 3, 0, "sim\0x", S.id, [0.5], ["accelerator"])
    shm.encode_cmd(buf, 0, c)
    d = shm.decode_cmd(buf, 0)
    assert d.has_nul and not d.oversize and d.clock_domain == "sim"
    shm.encode_cmd(buf, 0, shm.SlotCommand(1, 2, 3, 0, "sim", S.id, [0.5], ["accelerator"]))
    assert not shm.decode_cmd(buf, 0).has_nul


def test_header_v2_keeps_the_v1_fields_and_packs_the_joint_states_map():
    """VERSION 2: the VERSION 1 header fields at the same
    offsets, then JS_MAP; the regions after the header did not move."""
    assert shm.VERSION == 2 and shm.HEADER_V1.size == 1248 == shm.HEADER_JS_OFFSET
    assert shm.HEADER.format.startswith(shm.HEADER_V1.format)
    assert (shm.OFF_FB, shm.OFF_LATEST, shm.OFF_REPLY, shm.OFF_REQ) == (4096, 5120, 6144, 6656)
    assert shm.layout(1024)["total_size"] == 6656 + 24 + 760 * 1025  # as VERSION 1
    assert shm.pack_js_map() == (0, 0, bytes(shm.MAX_CH * shm.NAME_LEN),
                                 *([-1] * shm.MAX_CH), *([-1] * shm.MAX_CH))
    f = shm.pack_js_map(("swing_joint", "boom_joint"), (0, 1), (4, 5))
    buf = bytearray(shm.JS_MAP.size)
    shm.JS_MAP.pack_into(buf, 0, *f)
    n, _, names, *idx = shm.JS_MAP.unpack_from(buf, 0)
    assert n == 2 and shm.unpack_names(names, 2) == ["swing_joint", "boom_joint"]
    assert idx[:2] == [0, 1] and idx[shm.MAX_CH:shm.MAX_CH + 2] == [4, 5]
    for bad in ((("a",), (0,), ()), (("x" * 32,), (0,), (1,)), (("a\0b",), (0,), (1,)),
                (tuple(f"j{i}" for i in range(17)), tuple(range(17)), tuple(range(17)))):
        with pytest.raises(ValueError):
            shm.pack_js_map(*bad)
    # VERSION 2 only with work joints; an empty map (wheel loader) keeps VERSION 1, which the
    # VERSION 1 front-ends of older images accept (JS_MAP lies in bytes they never read)
    assert shm.header_version() == shm.header_version(()) == shm.VERSION_V1 == 1
    assert shm.header_version(("swing_joint",)) == shm.VERSION == 2
    assert shm.HEADER_V1.size + shm.JS_MAP.size <= shm.OFF_FB


def test_joint_state_map_follows_the_rclpy_bridge_rule():
    pytest.importorskip("numpy")
    from coaria.adapters.ros2.shm_host import joint_state_map
    from coaria.backends.site_joint import site_joint_schema
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_dozer"].available():
        pytest.skip("assets/models (cad_dozer) not mounted (Mock image)")
    wl = SimpleNamespace(schema=S)
    assert joint_state_map(wl, True) == ((), True)  # wheel loader: fixed joints
    assert joint_state_map(wl, False) == ((), False)
    site_no_js = SimpleNamespace(schema=S, is_site_machine=True)
    assert joint_state_map(site_no_js, True) == ((), False)  # nothing to publish
    js = site_joint_schema("cad_dozer")
    idx = (("blade_lift_joint", "blade_tilt_joint"), (0, 1), (2, 3))
    site = SimpleNamespace(schema=js, is_site_machine=True, joint_state=lambda obs: None,
                           joint_state_indices=lambda: idx)
    assert joint_state_map(site, True) == (idx, True)
    site.joint_state_indices = lambda: (("a",), (0,), (len(js.outputs),))
    with pytest.raises(ValueError, match="outside"):
        joint_state_map(site, True)
    del site.joint_state_indices
    with pytest.raises(ValueError, match="joint_state_indices"):
        joint_state_map(site, True)
