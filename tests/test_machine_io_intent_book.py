"""IntentBook (host part): stamp window, independent expiry, clear, ranges."""
import pytest

from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine_io import IntentTiming
from coaria.machine_io.intent_book import IntentBook
from coaria.machines.wheel_loader_io import INTENT_SCHEMA

MS = 1_000_000
T = IntentTiming(ttl_s=0.3, max_age_s=0.2, clock_skew_s=0.01)


def at(ns, epoch=1):
    return Stamp(ns, ClockDomain.SIM, epoch)


def test_window_old_future_unstamped():
    b = IntentBook(T, INTENT_SCHEMA)
    now = 1000 * MS
    assert not b.put_drive(1.0, 0.0, now - 201 * MS, now)
    assert not b.put_drive(1.0, 0.0, now + 11 * MS, now)
    assert not b.put_drive(1.0, 0.0, 0, now)
    assert b.stats["rejected_old"] == b.stats["rejected_future"] == 1
    assert b.stats["rejected_unstamped"] == 1
    assert b.resolve(at(now), 0) is None
    assert b.put_drive(1.0, 0.1, now - 200 * MS, now)  # edge of the window: accepted
    c = b.resolve(at(now), 0)
    assert c.schema_id == INTENT_SCHEMA.id and c.valid_until_ns == now + 100 * MS
    assert INTENT_SCHEMA.named(c.values) == {"vehicle_velocity": 1.0, "yaw_rate": 0.1,
                                             "boom_velocity": 0.0, "bucket_velocity": 0.0}


def test_unstamped_uses_receipt_time_when_allowed():
    b = IntentBook(IntentTiming(accept_unstamped=True), INTENT_SCHEMA)
    assert b.put_drive(0.5, 0.0, 0, 50 * MS)
    assert b.resolve(at(50 * MS), 0).valid_until_ns == 350 * MS


def test_parts_expire_independently():
    b = IntentBook(T, INTENT_SCHEMA)
    assert b.put_drive(2.0, 0.2, 100 * MS, 100 * MS)
    assert b.put_implement(0.3, None, 250 * MS, 250 * MS)
    c = b.resolve(at(300 * MS), 0)
    assert c.valid_until_ns == 400 * MS  # the earliest valid part
    assert c.value("vehicle_velocity") == 2.0 and c.value("boom_velocity") == 0.3
    c = b.resolve(at(400 * MS), 1)  # drive expired (exclusive), implement still valid
    assert c.value("vehicle_velocity") == 0.0 and c.value("yaw_rate") == 0.0
    assert c.value("boom_velocity") == 0.3 and c.valid_until_ns == 550 * MS
    assert b.stats["expired_drive"] == 1
    assert b.resolve(at(550 * MS), 2) is None
    assert b.stats["expired_implement"] == 1


def test_implement_keeps_the_other_joint_and_clear():
    b = IntentBook(T, INTENT_SCHEMA)
    b.put_implement(0.2, 0.4, 10 * MS, 10 * MS)
    b.put_implement(None, -0.1, 20 * MS, 20 * MS)
    c = b.resolve(at(30 * MS), 0)
    assert c.value("boom_velocity") == 0.2 and c.value("bucket_velocity") == -0.1
    assert not b.put_implement(None, None, 20 * MS, 20 * MS)
    b.clear()
    assert b.resolve(at(30 * MS), 1) is None


@pytest.mark.parametrize("v,w", [(20.0, 0.0), (0.0, 3.0), (float("nan"), 0.0)])
def test_out_of_range_rejected_not_clamped(v, w):
    b = IntentBook(T, INTENT_SCHEMA)
    assert not b.put_drive(v, w, 10 * MS, 10 * MS)
    assert b.stats["rejected_range"] == 1 and b.resolve(at(10 * MS), 0) is None
