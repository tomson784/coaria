"""When a scene draws and reads its cameras (`camera_ticks.CameraTicks`), without Genesis: a
picture whose images show the time of the state that was posed."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.backends import camera_ticks
from coaria.backends.camera_ticks import CameraTicks

MS = 1_000_000


def test_unknown_mode():
    with pytest.raises(ValueError, match="render_mode must be one of"):
        CameraTicks(None, "later", (), 1, {})


def _split(monkeypatch, every, cameras=("a", "b"), depth=()):
    """CameraTicks in split mode over recorded stages."""
    monkeypatch.setattr(camera_ticks.split_render, "sync", lambda scene: None)
    log, pending = [], []
    pic = SimpleNamespace(scene=None, cams={}, pipe=None, show_viewer=False,
                          quality=SimpleNamespace(renderer="rasterizer"),
                          pose_scene=lambda: log.append("vis"), pose_camera=lambda *a: None)
    ticks = CameraTicks(pic, "split", cameras, every, {"vis": 0.0, "render": 0.0}, depth)

    def draw(stamp):
        assert not pending, "drawn again before it was read"
        log.append(("draw", stamp // MS))
        pending.append(stamp)
        ticks.synced = None

    def flush(pipe):
        for c in cameras:
            ticks.stamps[c] = pending[-1]
        log.append(("read", pending.pop() // MS))
        return len(cameras)
    ticks.draw = draw
    ticks.io = SimpleNamespace(has_pending=lambda: bool(pending), flush=flush,
                               prefetch_depth=lambda pipe: log.append("depth"),
                               discard=lambda: len(cameras) * len(pending) if pending else 0)
    return ticks, log


@pytest.mark.parametrize("depth", [(), ("a",)])
def test_split_does_one_part_per_step(monkeypatch, depth):
    ticks, log = _split(monkeypatch, 5, depth=depth)
    steps = []
    for k in range(1, 11):
        ticks.split_step(k, k % 5 == 0, 10 * k * MS)
        steps.append(log[:])
        log.clear()
    kept = [["depth"]] if depth else [[]]
    assert steps == [[], [], [], [], ["vis"], [("draw", 50)], [], *kept, [("read", 50)], ["vis"]]
    assert ticks.stamps == {"a": 50 * MS, "b": 50 * MS} and ticks.synced == 100 * MS


def test_split_reads_before_it_draws_again(monkeypatch):
    ticks, log = _split(monkeypatch, 1)
    for k in range(1, 5):
        ticks.split_step(k, True, 10 * k * MS)
    assert log == ["vis", ("draw", 10), "vis", ("read", 10), ("draw", 20), "vis",
                   ("read", 20), ("draw", 30), "vis"]


def test_flush_hands_over_or_counts_what_it_overwrites(monkeypatch):
    for take in (None, []):
        ticks, _ = _split(monkeypatch, 1)
        ticks.split_step(1, True, 10 * MS)
        ticks.split_step(2, True, 20 * MS)  # 10 ms drawn, 20 ms synced
        n = ticks.flush(None if take is None else lambda t=take, s=ticks.stamps: t.append(dict(s)))
        assert n == 4 and ticks.stamps == {"a": 20 * MS, "b": 20 * MS}
        assert ticks.discarded == (2 if take is None else 0)
        assert take is None or take == [{"a": 10 * MS, "b": 10 * MS}]
        assert ticks.flush() == 0


def test_a_reset_drops_and_counts_what_is_on_its_way(monkeypatch):
    ticks, _ = _split(monkeypatch, 5)
    ticks.split_step(5, True, 50 * MS)
    ticks.frames["a"] = np.zeros(1)
    ticks.reset()
    assert (ticks.discarded, ticks.synced, ticks.frames, ticks.stamps) == (2, None, {}, {})
