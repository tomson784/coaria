"""Background LiDAR worker: one scan in flight, skip / wait, discard, errors."""
from __future__ import annotations

import threading

import pytest

np = pytest.importorskip("numpy")

from coaria.rendering.lidar_model import PRESETS, scan_heightfield
from coaria.rendering.lidar_worker import LidarJob, LidarResult, LidarWorker

TIMEOUT = 10.0


def job(epoch=0, stamp=0, name="roof", **kw):
    h = np.zeros((100, 100))
    T = np.eye(4)
    T[2, 3] = 2.0
    return LidarJob(name, epoch, stamp, h, -5.0, -5.0, 0.1, T, "generic16", **kw)


class Gate:
    """scan_fn that blocks each scan until released, so tests control the timing."""

    def __init__(self, fail_on=None):
        self.started = threading.Semaphore(0)
        self.release = threading.Semaphore(0)
        self.fail_on = fail_on

    def __call__(self, j):
        self.started.release()
        assert self.release.acquire(timeout=TIMEOUT)
        if self.fail_on is not None and j.stamp_ns == self.fail_on:
            raise RuntimeError(f"scan failed at {j.stamp_ns}")
        return np.full((1, 4), float(j.stamp_ns), dtype=np.float32)

    def wait_started(self):
        assert self.started.acquire(timeout=TIMEOUT)


def test_real_scan_result_matches_direct_call():
    with LidarWorker() as w:
        j = job(epoch=3, stamp=50_000_000, t_capture=1.25)
        assert w.submit(j)
        (res,) = w.flush(timeout=TIMEOUT)
        assert isinstance(res, LidarResult)
        assert (res.name, res.epoch, res.stamp_ns, res.t_capture) == ("roof", 3, 50_000_000, 1.25)
        ref = scan_heightfield(j.height, j.x0, j.y0, j.cell, j.sensor_T, PRESETS["generic16"])
        np.testing.assert_array_equal(res.xyzi, ref)
        assert w.poll() == []
        # cached hmax grid by key gives the same points
        assert w.submit(job(hmax_key=("t", 7)))
        assert w.submit(job(hmax_key=("t", 7)), wait=True, timeout=TIMEOUT)
        out = w.flush(timeout=TIMEOUT)
        assert len(out) == 2 and w._hmax.builds == 1
        np.testing.assert_array_equal(out[0].xyzi, ref)
        assert w.stats()["completed"] == 3


def test_skip_when_busy_and_wait_when_lockstep():
    g = Gate()
    w = LidarWorker(scan_fn=g)
    try:
        assert w.submit(job(stamp=1))
        g.wait_started()
        assert w.busy
        assert not w.submit(job(stamp=2))  # realtime: skipped, no wait
        assert w.stats()["skipped"] == 1
        assert w.poll() == []
        # lockstep: blocks until the first scan finishes
        done = threading.Event()

        def lockstep():
            assert w.submit(job(stamp=3), wait=True, timeout=TIMEOUT)
            done.set()

        th = threading.Thread(target=lockstep)
        th.start()
        assert not done.wait(0.05)  # still blocked by the scan in flight
        g.release.release()
        assert done.wait(TIMEOUT)
        th.join(TIMEOUT)
        g.wait_started()
        g.release.release()
        out = w.flush(timeout=TIMEOUT)
        assert [r.stamp_ns for r in out] == [1, 3]
        assert w.stats() == {"submitted": 2, "completed": 2, "skipped": 1, "discarded": 0,
                             "errors": 0}
    finally:
        g.release.release()
        w.close()


def test_wait_timeout_counts_as_skipped():
    g = Gate()
    w = LidarWorker(scan_fn=g)
    try:
        assert w.submit(job(stamp=1))
        g.wait_started()
        assert not w.submit(job(stamp=2), wait=True, timeout=0.01)
        assert w.skipped == 1
        with pytest.raises(TimeoutError):
            w.flush(timeout=0.01)
        g.release.release()
        assert [r.stamp_ns for r in w.flush(timeout=TIMEOUT)] == [1]
    finally:
        w.close()


def test_discard_drops_finished_and_in_flight():
    g = Gate()
    w = LidarWorker(scan_fn=g)
    try:
        assert w.submit(job(epoch=0, stamp=1))
        g.wait_started()
        g.release.release()
        assert w.submit(job(epoch=0, stamp=2), wait=True, timeout=TIMEOUT)  # 1 finished
        g.wait_started()
        assert w.discard() == 2  # finished 1 (not polled) + 2 in flight
        g.release.release()
        assert w.flush(timeout=TIMEOUT) == []
        assert w.stats()["discarded"] == 2 and w.stats()["completed"] == 1
        # the next episode is delivered normally
        assert w.submit(job(epoch=1, stamp=0))
        g.wait_started()
        g.release.release()
        (r,) = w.flush(timeout=TIMEOUT)
        assert (r.epoch, r.stamp_ns) == (1, 0)
        assert w.discard() == 0
    finally:
        w.close()


def test_exception_surfaces_on_poll_and_flush():
    g = Gate(fail_on=2)
    w = LidarWorker(scan_fn=g)
    try:
        assert w.submit(job(stamp=1))
        g.wait_started()
        g.release.release()
        assert w.submit(job(stamp=2), wait=True, timeout=TIMEOUT)
        g.wait_started()
        g.release.release()
        with pytest.raises(RuntimeError, match="scan failed at 2"):
            w.flush(timeout=TIMEOUT)
        assert w.errors == 1
        # raised once; the earlier result is still delivered, and the worker keeps working
        assert [r.stamp_ns for r in w.poll()] == [1]
        assert w.submit(job(stamp=3))
        g.wait_started()
        g.release.release()
        assert [r.stamp_ns for r in w.flush(timeout=TIMEOUT)] == [3]
    finally:
        w.close()


def test_real_exception_from_bad_job_and_close():
    w = LidarWorker()
    bad = job()._replace(height=np.zeros(10))  # 1-D heights
    assert w.submit(bad)
    with pytest.raises(ValueError):
        w.flush(timeout=TIMEOUT)
    w.close()
    w.close()  # idempotent
    assert not w._thread.is_alive()
    with pytest.raises(RuntimeError):
        w.submit(job())


def test_close_wakes_a_blocked_lockstep_submit():
    g = Gate()
    w = LidarWorker(scan_fn=g)
    assert w.submit(job(stamp=1))
    g.wait_started()
    err = []

    def lockstep():
        try:
            w.submit(job(stamp=2), wait=True, timeout=TIMEOUT)
        except RuntimeError as e:
            err.append(e)

    th = threading.Thread(target=lockstep)
    th.start()
    closer = threading.Thread(target=w.close)
    closer.start()
    th.join(TIMEOUT)
    assert not th.is_alive() and len(err) == 1
    g.release.release()
    closer.join(TIMEOUT)
    assert not w._thread.is_alive()


# ------------------------------------------------------------------ inline (lockstep)
def test_inline_scans_on_the_caller_thread_with_the_same_result():
    """inline=True: no thread, the scan runs in `submit` on the caller's
    thread; the result is the threaded one bit for bit and is handed over by the next poll."""
    threads = []

    def fn(j):
        threads.append(threading.current_thread())
        return w._scan(j)

    w = LidarWorker(inline=True, scan_fn=fn)
    assert w._thread is None and not w.busy
    j = job(epoch=3, stamp=50_000_000, t_capture=1.25, hmax_key=("t", 7))
    assert w.submit(j) and w.submit(job(stamp=2, hmax_key=("t", 7)), wait=True)
    assert threads == [threading.current_thread()] * 2 and not w.busy
    out = w.poll()
    assert [(r.name, r.epoch, r.stamp_ns, r.t_capture) for r in out] == [
        ("roof", 3, 50_000_000, 1.25), ("roof", 0, 2, 0.0)]
    with LidarWorker() as t:
        assert t.submit(j)
        (ref,) = t.flush(timeout=TIMEOUT)
    assert out[0].xyzi.tobytes() == ref.xyzi.tobytes() and w._hmax.builds == 1
    assert w.poll() == [] and w.flush(timeout=0.0) == []
    assert w.stats() == {"submitted": 2, "completed": 2, "skipped": 0, "discarded": 0,
                         "errors": 0}
    s, n = w.scan_time()
    assert n == 2 and s > 0
    w.close()
    w.close()
    with pytest.raises(RuntimeError):
        w.submit(job())


def test_inline_discard_and_exception_follow_the_threaded_rules():
    def fn(j):
        if j.stamp_ns == 2:
            raise RuntimeError("scan failed at 2")
        return np.full((1, 4), float(j.stamp_ns), dtype=np.float32)

    w = LidarWorker(inline=True, scan_fn=fn)
    assert w.submit(job(stamp=1))
    assert w.submit(job(stamp=2))  # raises at the next poll / flush, not here
    with pytest.raises(RuntimeError, match="scan failed at 2"):
        w.poll()
    assert w.errors == 1 and [r.stamp_ns for r in w.flush(timeout=0.0)] == [1]
    assert w.submit(job(epoch=0, stamp=3))
    assert w.discard() == 1  # finished, not polled; nothing is ever in flight
    assert w.poll() == [] and w.stats()["discarded"] == 1
    assert w.submit(job(epoch=1, stamp=4))
    assert [(r.epoch, r.stamp_ns) for r in w.poll()] == [(1, 4)]
    assert w.scan_time()[1] == 4  # the failed scan is timed too


def test_workers_with_the_same_turn_scan_one_at_a_time():
    gates, turn = [Gate(), Gate()], threading.Lock()
    workers = [LidarWorker(scan_fn=g, turn=turn) for g in gates]
    try:
        assert workers[0].submit(job(stamp=1))
        gates[0].wait_started()
        assert workers[1].submit(job(stamp=2)) and workers[1].busy
        assert not gates[1].started.acquire(timeout=0.2)
        gates[0].release.release()
        gates[1].wait_started()  # its turn, after the first scan
        gates[1].release.release()
        assert [w.flush(TIMEOUT)[0].stamp_ns for w in workers] == [1, 2]
    finally:
        for w in workers:
            w.close()
