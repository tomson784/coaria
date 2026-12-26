"""The YouTube reel of the gallery (scripts/make_youtube_reel.py). CPU only; no recordings."""
import datetime as dt
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import demo_manifest as dm
import make_gallery as mg
import make_youtube_reel as yr

REPORT = {"rtf": 1.4727, "cameras": ["ego", "side"], "camera_res": [640, 360],
          "camera_hz": 20, "device": "cpu", "versions": {"genesis-world": "1.5.0"}}
REEL = {**mg.REEL_DEFAULTS, "environment": "テスト機"}


def _entries():
    return {e.cell.id: e for s in mg.load_gallery() for e in s.entries}


def _fake_status(root: Path, video_s: dict, missing=()):
    """A status_fn for plan(): one run folder per cell with an empty *_<camera>.mp4."""
    def fn(_root, cells):
        out = []
        for c in cells:
            if c.id in missing:
                out.append(dm.Status(c, None, "missing", ["未撮影"]))
                continue
            run = root / c.id
            run.mkdir(parents=True, exist_ok=True)
            cam = next(e.camera for e in _entries().values() if e.cell.id == c.id)
            cam = cam.removeprefix("telemetry_")
            (run / f"x_{cam}.mp4").write_bytes(b"")
            out.append(dm.Status(c, run, "ok", [], dt.datetime(2026, 12, 16, 12), "abc1234",
                                 10.0, dict(REPORT)))
        return out
    return fn


def _plan(tmp_path, ids=None, missing=(), video_s=60.0):
    sections = mg.load_gallery()
    return yr.plan(sections, tmp_path, ids, REEL, probe=lambda p: video_s,
                   status_fn=_fake_status(tmp_path, {}, missing))


def test_fmt_time():
    assert yr.fmt_time(0) == "0:00"
    assert yr.fmt_time(75.9) == "1:15"
    assert yr.fmt_time(3725) == "62:05"
    assert yr.fmt_time(3725, hours=True) == "1:02:05"
    assert yr.fmt_time(5, hours=True) == "0:00:05"


def test_chapter_rules():
    assert yr.chapter_problems([0, 20, 40], 60) == []
    assert any("at least 3" in p for p in yr.chapter_problems([0, 20], 60))
    assert any("0:00" in p for p in yr.chapter_problems([1, 20, 40], 60))
    assert any("< 10 s" in p for p in yr.chapter_problems([0, 20, 25], 60))
    assert any("< 10 s" in p for p in yr.chapter_problems([0, 20, 40], 45))  # last one


def test_window_fits_and_holds():
    assert yr.window(0.0, 18.0, 60.0) == (0.0, 18.0, 0.0)
    assert yr.window(50.0, 18.0, 60.0) == (42.0, 18.0, 0.0)       # moved back
    assert yr.window(5.0, 18.0, 15.0) == (0.0, 15.0, 0.0)         # whole video
    assert yr.window(0.0, 18.0, 6.0) == (0.0, 6.0, 4.0)           # held to 10 s


def test_plan_timeline_and_chapters(tmp_path):
    missing = ("cad_wl_t0_fast_ego",)
    items, skipped = _plan(tmp_path, missing=missing)
    ids = [it.entry.cell.id for it in items]
    assert skipped and skipped[0][0] == "cad_wl_t0_fast_ego"
    assert "cad_wl_t0_fast_ego" not in ids
    assert len(items) + len(skipped) == len(_entries())
    assert ids == [i for i in _entries() if i not in missing]     # gallery order
    assert items[0].chapter_s == 0 and items[0].clip_s == REEL["open_s"] + REEL["card_s"]
    assert items[0].card and items[1].card is None
    starts = [it.chapter_s for it in items]
    assert starts == sorted(starts)
    assert yr.chapter_problems(starts, yr.total_s(items)) == []
    # a section's first chapter starts at its card, the others at their clip
    for it in items[1:]:
        assert it.chapter_s == it.clip_s - (REEL["card_s"] if it.card else 0)
    chap = yr.chapters(items)
    assert chap[0].startswith("0:00 掘削: ")
    assert all("（RTF 1.47）" in c for c in chap)
    # the telemetry entry without its overlay video falls back to the raw view, with a note
    tel = next(it for it in items if it.entry.cell.id == "fleet_cad_pool_telemetry_fast_ego")
    assert tel.video.name == "x_overview.mp4" and "telemetry_overview" in tel.note


def test_ids_select_and_short_videos_hold(tmp_path):
    items, skipped = _plan(tmp_path, ids=["cad_dozer_pool_fast_ego", "cad_wl_pool_fast_ego"],
                           video_s=4.0)
    assert [it.entry.cell.id for it in items] == ["cad_wl_pool_fast_ego",
                                                  "cad_dozer_pool_fast_ego"]
    assert not skipped
    assert all(it.length == 4.0 and it.freeze_s == 6.0 for it in items)
    assert all(it.card for it in items)                            # two sections


def test_overlay_text_composition():
    e = _entries()["cad_wl_pool_fast_ego"]
    lines = yr.overlay_lines(e, REPORT, dm.load(), "テスト機", "2026-12-16")
    assert len(lines) == 4
    assert lines[0] == "掘削: ホイールローダー cad_wl・剛体粒プール"
    assert lines[1] == "土砂: 剛体粒プール ／ 画質: fast ／ 動力学的（既定） ／ カメラ 2 台 640×360 20 Hz"
    assert lines[2] == "RTF 1.47　計測: テスト機、Genesis は CPU、2026-12-16 撮影"
    assert lines[3] == yr.NOTE and "等倍" in yr.NOTE and "RTF" in yr.NOTE
    k = _entries()["cad_backhoe_pool_physical_fast_ego"]
    assert "／ 動力学的（既定） ／" in yr.condition_line(k, REPORT, dm.load())   # not the scene default
    f = _entries()["fleet_cad_pool_fast_ego"]
    assert yr.title_line(f).startswith("複数台（")                    # no "複数台: 複数台"
    assert yr.rtf_line({}, "", "").startswith("RTF —　計測: " + yr.DEFAULT_ENVIRONMENT)
    assert yr.cameras_text({}) == "カメラ —"


def test_description_fits_and_lists_chapters(tmp_path):
    items, skipped = _plan(tmp_path)
    d = yr.description(items, skipped, REEL)
    assert len(d) <= yr.DESCRIPTION_MAX
    for c in yr.chapters(items):
        assert c in d
    assert "等倍" in d and "テスト機" in d and "2026-12-16" in d
    assert "abc1234" not in d and "リンク" not in d and "<" not in d  # no commit id, no placeholder
    url = "https://example.org/coaria"
    d2 = yr.description(items, skipped, {**REEL, "repository": url + "/"})
    assert f"- リポジトリ: {url}\n" in d2 and f"{url}/blob/main/docs/gallery.ja.md" in d2
    data = yr.reel_json(items, skipped, {"res": [1920, 1080]})
    assert data["entries"][0]["start_s"] == 0
    assert all(e["rtf"] == REPORT["rtf"] and e["commit"] == "abc1234" for e in data["entries"])


def test_update_toml_round_trip_and_links(tmp_path):
    items, skipped = _plan(tmp_path, ids=["cad_wl_pool_fast_ego", "cad_dozer_pool_fast_ego"])
    rj = tmp_path / "reel.json"
    rj.write_text(json.dumps(yr.reel_json(items, skipped, {})), encoding="utf-8")
    y = tmp_path / "youtube.toml"
    y.write_text('url = "https://www.youtube.com/watch?v=abc"\ntitle = "見る"\n')
    sections = mg.load_gallery()
    yr.update_toml(rj, sections, y)
    ids = {e.cell.id for s in sections for e in s.entries}
    got = mg.load_youtube(ids, y)
    assert got["url"] == "https://www.youtube.com/watch?v=abc" and got["title"] == "見る"
    want = {it.entry.cell.id: int(it.chapter_s) for it in items}
    assert got["start"] == want and want["cad_wl_pool_fast_ego"] == 0
    assert y.read_text(encoding="utf-8") == mg.dump_youtube(got, sections)  # stable
    page = mg.render(sections, got)
    t = want["cad_dozer_pool_fast_ego"]
    assert f"(https://www.youtube.com/watch?v=abc&t={t}s)" in page
    assert page.count("<br>動画 準備中 |") == len(ids) - 2


def test_video_link():
    assert mg.video_link("https://youtu.be/abc", 12) == "https://youtu.be/abc?t=12s"
    assert (mg.video_link("https://www.youtube.com/watch?v=abc", 0)
            == "https://www.youtube.com/watch?v=abc&t=0s")
    assert (mg.video_link("https://www.youtube.com/watch?v=abc&t=5s", 70)
            == "https://www.youtube.com/watch?v=abc&t=70s")


def test_render_a_tiny_reel(tmp_path):
    av = pytest.importorskip("av")
    np = pytest.importorskip("numpy")
    src = tmp_path / "run" / "dig_side.mp4"
    src.parent.mkdir()
    with av.open(str(src), "w") as c:   # 1 s at 20 fps, 64x48 (4:3: pillarboxed into 16:9)
        st = c.add_stream("mpeg4", rate=20)
        st.width, st.height, st.pix_fmt = 64, 48, "yuv420p"
        for k in range(20):
            a = np.full((48, 64, 3), 12 * k, np.uint8)
            f = av.VideoFrame.from_ndarray(a, format="rgb24")
            for p in st.encode(f):
                c.mux(p)
        for p in st.encode(None):
            c.mux(p)
    assert yr.probe_seconds(src) == pytest.approx(1.0)
    e = _entries()["cad_wl_pool_fast_ego"]
    it = yr.Item(e, "掘削", src.parent, src, REPORT, "ok", [], "abc1234", "2026-12-16",
                 1.0, *yr.window(0.0, 18.0, 1.0), card="掘削", card_sub="説明")
    it.lines = yr.overlay_lines(e, REPORT, dm.load())
    reel = {**REEL, "open_s": 1.0, "card_s": 0.5}
    yr.timeline([it], reel)
    out = tmp_path / "reel.mp4"
    n = yr.render([it], out, (320, 180), 10.0, "libx264", font=None, reel=reel)
    assert n == 10 + 5 + 100            # opening, card, 1 s clip held to 10 s
    with av.open(str(out)) as c:
        s = c.streams.video[0]
        frames = list(c.decode(s))
        assert (s.width, s.height) == (320, 180) and len(frames) == n
        img = frames[15 + 5].to_ndarray(format="rgb24")
    assert img[5:15, 5:15].mean() < 60        # the box is dark at the top left
    assert img[170:, 150:170].mean() > 40     # the source fills the bottom centre
    assert img[90, 2].max() < 30              # pillarbox: black at the side
    assert yr.fit((64, 48), (320, 180)) == (240, 180, 40, 0)


def test_box_placement_per_entry():
    es = _entries()
    tele, dig = es["fleet_cad_pool_telemetry_fast_ego"], es["cad_wl_pool_fast_ego"]
    assert dig.reel["box"] is None   # the other entries keep --corner
    assert all(e.reel["box"] is None for e in es.values() if e is not tele)

    def mk(e):
        return yr.Item(e, "", Path("."), Path("x.mp4"), REPORT, "ok", [], None, "", 20.0, 0.0, 18.0)
    assert yr.box_place(mk(dig), "tl") == "tl" and yr.box_place(mk(dig), "br") == "br"
    assert yr.box_place(mk(tele), "tl") == "above"
    res, box = (1920, 1080), (1200, 200)
    assert yr.layout("tl", (1920, 1080), box, res) == ((1920, 1080, 0, 0), (24, 24))
    (w, h, x, y), (bx, by) = yr.layout("above", (1920, 1080), box, res)
    assert y >= by + box[1] and y + h <= 1080 and (w, h) == (1478, 832)   # below the box
    assert bx == x and by == 24                                          # on the source's edge


def test_legacy_and_private_runs_are_never_used(tmp_path):
    assert yr.forbidden_run(Path("/o/demos/cad_wl_pool_fast_ego/cad_wl_soil"), REPORT) is None
    assert yr.forbidden_run(Path("/o/demos/legacy_x_t0_fast_ego/legacy_x"), REPORT)
    assert yr.forbidden_run(Path("/o/x"), {**REPORT, "model": "local_test_a"})
    assert yr.forbidden_run(Path("/o/x"), {**REPORT, "machines": ["legacy_x"]})
    # a run that matches a gallery cell but mentions a private model is skipped
    base = _fake_status(tmp_path, {})

    def fn(root, cells):
        out = base(root, cells)
        out[0].report = {**out[0].report, "machine": "local_test_b"}
        return out
    items, skipped = yr.plan(mg.load_gallery(), tmp_path, ["cad_wl_pool_fast_ego"], REEL,
                             probe=lambda p: 30.0, status_fn=fn)
    assert not items and "legacy/private" in skipped[0][1]


def test_frames_follow_the_timeline_without_drift():
    # 30 fps with 15.43 s clips: per-segment rounding would drift; the grid does not
    fps, t, n = 30.0, 0.0, 0
    for _ in range(40):
        n += yr.frames_between(t, t + 15.43, fps)
        t += 15.43
        assert abs(n / fps - t) <= 0.5 / fps


def test_wrap_keeps_closing_marks_off_the_line_start():
    pytest.importorskip("PIL")
    from PIL import Image, ImageDraw, ImageFont
    d = ImageDraw.Draw(Image.new("RGB", (1, 1)))
    f = ImageFont.load_default(20)
    for w in range(40, 400, 7):
        lines = yr._wrap(d, "まだない。次の行、テスト。", f, w)
        assert "".join(lines).replace(" ", "") == "まだない。次の行、テスト。"
        assert not any(ln[0] in "、。）" for ln in lines[1:]), (w, lines)


def test_wrap_does_not_split_ascii_words():
    pytest.importorskip("PIL")
    from PIL import Image, ImageDraw, ImageFont
    d = ImageDraw.Draw(Image.new("RGB", (1, 1)))
    f = ImageFont.load_default(20)
    text = "場面の既定は運動学的な型。cad_backhoe20 は 20t クラス"
    for w in range(150, 500, 9):
        lines = yr._wrap(d, text, f, w)
        assert all(d.textlength(ln.rstrip("、。）"), font=f) <= w for ln in lines)
        assert sum("cad_backhoe20" in ln for ln in lines) == 1, (w, lines)
