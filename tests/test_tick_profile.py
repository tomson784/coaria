"""Timing measurement of the realtime bridge loop and the RTF bench columns
(docs/ros2_internals.md §16.7.2, ROS-free and Genesis-free: fake clocks and timers)."""
from __future__ import annotations

import csv
import importlib.util as iu
from pathlib import Path

import pytest

from coaria.adapters.ros2.tick_profile import (
    TickProfile,
    backend_timing,
    breakdown_str,
    lateness_ms,
    split_render,
    summarize,
)

ROOT = Path(__file__).resolve().parents[1]


def _bench():
    spec = iu.spec_from_file_location("bench_rtf", ROOT / "scripts/bench_ros2_genesis_rtf.py")
    mod = iu.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_lateness_quantile_counts_on_time_ticks_as_zero():
    assert lateness_ms([], 100, 0.99) == 0.0
    assert lateness_ms([5.0], 0, 0.99) == 0.0
    # 2 late of 100: rank 99 is the larger, rank 98 the smaller, the median 0
    assert lateness_ms([3.0, 7.0], 100, 0.99) == 7.0
    assert lateness_ms([3.0, 7.0], 100, 0.98) == 3.0
    assert lateness_ms([3.0, 7.0], 100, 0.5) == 0.0
    # 1 late of 1000: p99 still 0 (fewer than 1% late)
    assert lateness_ms([9.0], 1000, 0.99) == 0.0
    assert lateness_ms([1.0, 2.0, 3.0], 3, 1.0) == 3.0
    with pytest.raises(ValueError):
        lateness_ms([1.0], 3, 1.5)
    with pytest.raises(ValueError):
        lateness_ms([1.0, 2.0], 3, 0.5, n_late=1)  # fewer late ticks than samples


def test_lateness_quantile_from_a_sample_of_the_late_ticks():
    """When only a sample of the late values is kept, the dropped late ticks still count as
    late (not as on-time ticks): the rank among the late ticks is scaled to the sample."""
    # 100 ticks all late, 10 values kept (uniform 1..10): p50 is mid-sample, not 0
    sample = [float(k) for k in range(1, 11)]
    assert lateness_ms(sample, 100, 0.5, n_late=100) == 6.0
    assert lateness_ms(sample, 100, 0.99, n_late=100) == 10.0
    assert lateness_ms(sample, 100, 0.0, n_late=100) == 1.0
    # 50 of 100 late, 5 kept: below the median still 0, above it from the sample
    assert lateness_ms([1.0, 2.0, 3.0, 4.0, 5.0], 100, 0.49, n_late=50) == 0.0
    assert lateness_ms([1.0, 2.0, 3.0, 4.0, 5.0], 100, 0.99, n_late=50) == 5.0
    # complete sample: same as without n_late
    assert lateness_ms([3.0, 7.0], 100, 0.99, n_late=2) == lateness_ms([3.0, 7.0], 100, 0.99)


def test_split_render_and_breakdown():
    d = {"vis": 1.0, "render": 5.0, "readback": 2.0}
    s = split_render(d)
    assert s == {"vis": 1.0, "readback": 2.0, "render_draw": 3.0}
    assert d["render"] == 5.0  # input unchanged
    assert split_render({"render": 4.0}) == {"render": 4.0}  # no read-back timer: as is
    assert breakdown_str({"a": 1.0, "b": 0.12345}) == "a:1.000;b:0.123"


def test_backend_timing_sources():
    class Snap:
        def timing_snapshot(self):
            return {"render": 1, "readback": 0.5}

    class Dict:
        def __init__(self):
            self.timing = {"physics": 0.25}

    assert backend_timing(Snap())() == {"render": 1.0, "readback": 0.5}
    d = Dict()
    f = backend_timing(d)
    d.timing["physics"] = 0.5  # read live, not copied at creation
    assert f() == {"physics": 0.5}
    assert backend_timing(object()) is None


def test_tick_profile_attributes_overrun_ticks():
    tm = {"machine": 0.0, "vis": 0.0, "render": 0.0, "readback": 0.0}
    p = TickProfile(lambda: dict(tm))
    period = 0.010
    # tick 1: on time; 2 ms step (1 ms machine), 0.5 ms bridge part
    p.begin(0.000)
    tm["machine"] += 0.001
    p.end(0.0025, 0.010, period, step_s=0.002)
    # tick 2: renders, 14 ms step (vis 2, render 11 of which readback 6, machine 1): ends
    # 5 ms after its deadline 0.020 (its own loop 15 ms > period)
    p.begin(0.010)
    tm["machine"] += 0.001
    tm["vis"] += 0.002
    tm["render"] += 0.011
    tm["readback"] += 0.006
    p.end(0.025, 0.020, period, step_s=0.014)
    # tick 3: starts late (carried), short step, still 1 ms late: not its own fault
    p.begin(0.025)
    tm["machine"] += 0.001
    p.end(0.031, 0.030, period, step_s=0.0015)
    s = p.summary()
    assert s["profile_ticks"] == 3 and s["late_ticks"] == 2
    assert s["late_own"] == 1 and s["late_render"] == 1
    assert s["late_ms_max"] == pytest.approx(5.0)
    assert s["late_ms_p99"] == pytest.approx(5.0)
    assert s["late_ms_p50"] == pytest.approx(1.0)
    o = s["overrun_ms"]
    # means over the 2 overrun ticks [ms]
    assert o["step"] == pytest.approx((14 + 1.5) / 2)
    assert o["render_draw"] == pytest.approx(5 / 2) and o["readback"] == pytest.approx(6 / 2)
    assert o["vis"] == pytest.approx(1.0) and o["machine"] == pytest.approx(1.0)
    # step_other = step - (machine + vis + render): tick 2: 14 - 14 = 0, tick 3: 1.5 - 1 = 0.5
    assert o["step_other"] == pytest.approx(0.25)
    # bridge = loop - step: tick 2: 15 - 14 = 1, tick 3: 6 - 1.5 = 4.5
    assert o["bridge"] == pytest.approx(2.75)
    # wake: tick 3 started 5 ms after its scheduled start 0.020
    assert o["wake"] == pytest.approx(2.5)
    assert s["tick_ms"]["step"] == pytest.approx((2 + 14 + 1.5) / 3, abs=1e-3)
    assert "render" not in o  # split into render_draw + readback


def test_tick_profile_without_timers_and_bounded_samples():
    p = TickProfile(None, keep=2)
    for k in range(4):  # every tick 1 ms late
        p.begin(0.01 * k)
        p.end(0.01 * (k + 1) + 0.001, 0.01 * (k + 1), 0.01, step_s=0.005)
    s = p.summary()
    assert s["late_ticks"] == 4 and s["late_dropped"] == 2 and len(p.late_ms) == 2
    assert set(s["overrun_ms"]) == {"wake", "step", "bridge"}
    assert TickProfile().summary()["overrun_ms"] == {}
    # every tick was late: the percentiles must not fall to 0 after samples were dropped
    assert s["late_ms_p50"] == pytest.approx(1.0) and s["late_ms_p99"] == pytest.approx(1.0)
    assert s["late_ms_mean_overrun"] == pytest.approx(1.0)


def test_tick_profile_sample_stays_unbiased_after_drops():
    """1000 ticks, all late, lateness rising 0.01..10 ms, keep 50: the dropped late ticks
    still count as late (p50 near the true 5 ms, not 0); mean / max exact (running)."""
    p = TickProfile(None, keep=50)
    for k in range(1000):
        t0 = 0.01 * k
        p.begin(t0)
        p.end(t0 + 0.01 + 1e-5 * (k + 1), t0 + 0.01, 0.01, step_s=0.001)
    s = p.summary()
    assert s["late_ticks"] == 1000 and s["late_dropped"] == 950 and len(p.late_ms) == 50
    assert 3.0 < s["late_ms_p50"] < 7.0  # true median 5.0; a uniform sample of 50
    assert s["late_ms_p99"] > 8.0
    assert s["late_ms_max"] == pytest.approx(10.0)
    assert s["late_ms_mean_overrun"] == pytest.approx(5.005, abs=1e-3)


def test_tick_profile_snapshot_is_a_bounded_raw_copy():
    """The bridge takes `snapshot()` under its stats lock (the physics thread takes that lock
    every tick): a copy of at most `keep` floats plus the part sums, no sorting; the work
    (sorting, averaging) is `summarize()`, called after the lock is released."""
    tm = {"vis": 0.0}
    p = TickProfile(lambda: dict(tm), keep=8)
    for k in range(100):
        p.begin(0.01 * k)
        tm["vis"] += 0.001
        p.end(0.01 * (k + 1) + 0.002, 0.01 * (k + 1), 0.01, step_s=0.004)
    snap = p.snapshot()
    assert len(snap["late_ms"]) == 8 and snap["late"] == 100
    assert set(snap["sum_all"]) == {"wake", "step", "vis", "step_other", "bridge"}
    # new objects: later ticks do not change the snapshot
    late0, sums0 = list(snap["late_ms"]), dict(snap["sum_all"])
    p.begin(1.0)
    p.end(1.02, 1.01, 0.01, step_s=0.004)
    assert snap["late_ms"] == late0 and snap["sum_all"] == sums0
    assert snap["late_ms"] is not p.late_ms and snap["sum_all"] is not p.sum_all
    assert summarize(snap)["profile_ticks"] == 100
    assert p.summary()["profile_ticks"] == 101


def test_camera_frames_readback_timer():
    pytest.importorskip("numpy")
    from coaria.backends.render_setup import CameraFrames

    class Pipe:
        def submit(self, name, cam, force_render=False):
            return None  # deferred

        def collect(self, name, cam):
            return f"img-{name}"

    frames, stamps = {}, {}
    cf = CameraFrames(frames, stamps, "deferred")
    assert cf.readback_s == 0.0
    assert cf.flush(Pipe()) == 0 and cf.readback_s == 0.0  # nothing pending: not timed
    cf.render(Pipe(), "ego", None, 10)
    cf.end(Pipe())  # first frame of the camera: read at once
    assert frames == {"ego": "img-ego"} and stamps == {"ego": 10}
    assert cf.readback_s > 0.0


def test_site_timing_snapshot_has_readback():
    pytest.importorskip("numpy")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    try:
        cfg, _ = build_scenario("cad_backhoe", grain_pool=0, out_dir="outputs/test_tick_profile",
                                motion="kinematic")
    except (FileNotFoundError, ValueError) as e:  # public CAD assets absent
        pytest.skip(str(e))
    sim = SiteSimulator(cfg)  # headless: no Genesis scene
    snap = sim.timing_snapshot()
    assert snap["readback"] == 0.0 and set(sim.timing) <= set(snap)


def test_bench_timing_columns():
    b = _bench()
    assert b.pctl([], 0.99) == "" and b.pctl([3, 1, 2], 0.5) == 2
    sw = b.step_wall_columns([0.001, 0.002, 0.003, 0.010])
    assert sw == {"step_wall_ms_mean": 4.0, "step_wall_ms_p50": 3.0, "step_wall_ms_p99": 10.0}
    assert b.step_wall_columns([]) == {}
    lock = {"step_wall_ms_mean": 1.5, "step_wall_ms_p99": 3.0}
    direct = {"step_wall_ms_mean": 0.5, "step_wall_ms_p99": 1.0}
    assert b.bridge_cost_columns(lock, direct) == {"bridge_cost_ms_mean": 1.0,
                                                   "bridge_cost_ms_p99": 2.0}
    assert b.bridge_cost_columns(lock, None) == {}
    ms = b.timer_delta_ms_tick({"vis": 0.0, "render": 0.0, "readback": 0.0},
                               {"vis": 0.01, "render": 0.05, "readback": 0.02}, 10)
    assert ms == pytest.approx({"vis": 1.0, "readback": 2.0, "render_draw": 3.0})
    cols = b.backend_timing_columns(ms)
    assert cols["be_render_ms_tick"] == pytest.approx(5.0)
    assert cols["be_readback_ms_tick"] == pytest.approx(2.0)
    assert cols["be_vis_ms_tick"] == pytest.approx(1.0)
    assert cols["be_ms_tick"] == "vis:1.000;readback:2.000;render_draw:3.000"
    wl = b.backend_timing_columns({"physics": 2.0, "render": 0.5})  # no read-back timer
    assert wl["be_render_ms_tick"] == 0.5 and "be_readback_ms_tick" not in wl
    tp = {"backend_vis_ms_per_tick": 0.4, "backend_render_draw_ms_per_tick": 0.6,
          "backend_readback_ms_per_tick": 0.3, "late_ms_p99": 2.5, "late_ms_max": 9.0,
          "late_own": 3, "late_render": 5, "late_ticks": 6,
          "overrun_ms_wake": 0.1, "overrun_ms_step": 7.0, "tick_ms_step": 1.0}
    c = b.tick_profile_columns(tp)
    assert c["be_render_ms_tick"] == pytest.approx(0.9)
    assert c["late_ms_p99"] == 2.5 and c["late_own"] == 3 and c["late_render"] == 5
    assert c["overrun_ms"] == "wake:0.100;step:7.000" and c["tick_ms"] == "step:1.000"
    assert b.tick_profile_columns({}) == {}
    assert set(b.TIMING_FIELDS).isdisjoint(b.FIELDS + b.SENSOR_FIELDS)


def test_bench_append_keeps_older_header(tmp_path):
    b = _bench()
    new = b.FIELDS + b.SENSOR_FIELDS + b.TIMING_FIELDS
    assert b.check_append_header(tmp_path / "none.csv", new) == new
    old = tmp_path / "old.csv"
    with old.open("w", newline="") as f:
        csv.writer(f).writerow(b.FIELDS + b.SENSOR_FIELDS)
    assert b.check_append_header(old, new) == b.FIELDS + b.SENSOR_FIELDS
    cur = tmp_path / "cur.csv"
    with cur.open("w", newline="") as f:
        csv.writer(f).writerow(new)
    assert b.check_append_header(cur, new) == new
    other = tmp_path / "other.csv"
    other.write_text("a,b\n")
    with pytest.raises(SystemExit):
        b.check_append_header(other, new)
    # the committed CSVs (older layouts) still read with DictReader
    for p in (ROOT / "docs/bench").glob("ros2_bridge_genesis_rtf*.csv"):
        rows = list(csv.DictReader(p.open(newline="")))
        assert rows and "rtf" in rows[0], p
