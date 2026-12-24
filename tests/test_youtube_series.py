"""The YouTube series of all demo cells (scripts/make_youtube_series.py). CPU only; no
recordings (fake runs and lengths; the render test encodes two tiny synthetic clips)."""
import copy
import datetime as dt
import json
import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import demo_manifest as dm
import make_youtube_reel as yr
import make_youtube_series as ys

M = dm.load()
CELLS = list(dm.cells())
REPORT = {"rtf": 1.2345, "versions": {"genesis-world": "1.5.0"}}
COUNTS = {"dig": 41, "truck_loading": 15, "backhoe": 64, "dozer": 41, "dump_truck": 35,
          "fleet": 42}


def _cfg():
    return ys.load_config()


def _groups():
    cfg = _cfg()
    by_video, skipped = ys.assign(cfg, CELLS, M)
    return cfg, by_video, skipped, {
        v["key"]: ys.group_cells(by_video[v["key"]], v, M, cfg["series"]["max_tiles"])
        for v in cfg["video"]}


def _measured_s(c: dm.Cell) -> float:
    """Lengths like the recordings (the design's measured table)."""
    if c.scene == "dig":
        return 15.4 if c.method.startswith("mpm") else 19.0
    if c.scene == "truck_loading":
        return 68.2 if c.motion else 75.7
    if c.scene == "fleet":
        return 107.2
    if c.machine == "cad_dozer":
        if c.method.startswith("mpm"):
            return 19.5
        return 116.5 if c.motion else 61.6
    if c.machine == "cad_truck":
        return 68.5
    return 48.4 if c.machine == "cad_backhoe20" else 43.8


def _fake_status(root: Path, missing=(), outside=(), report=None):
    def fn(_root, cells):
        out = []
        for c in cells:
            if c.id in missing:
                out.append(dm.Status(c, None, "missing", ["未撮影"]))
                continue
            run = root / ("elsewhere" if c.id in outside else c.id) / "run"
            run.mkdir(parents=True, exist_ok=True)
            for cam in ("side", "ego", "truck_side", "overview", "telemetry_overview"):
                (run / f"x_{cam}.mp4").write_bytes(b"")
            out.append(dm.Status(c, run, "ok", [], dt.datetime(2026, 12, 17, 9), "abc1234",
                                 10.0, dict(report or REPORT)))
        return out
    return fn


def _probe(path: Path) -> float:
    cid = path.parent.parent.name
    return _measured_s(next(c for c in CELLS if c.id == cid))


def _plans(tmp_path, keys=None, **kw):
    cfg, by_video, _, _ = _groups()
    out = []
    for v in cfg["video"]:
        if keys and v["key"] not in keys:
            continue
        out.append(ys.plan_video(v, by_video[v["key"]], cfg["series"], tmp_path, M,
                                 status_fn=_fake_status(tmp_path, **kw), probe=_probe))
    return cfg, out


# ---------------------------------------------------------------- grouping


def test_every_cell_in_exactly_one_video_and_group():
    cfg, by_video, skipped, groups = _groups()
    assert not skipped
    ids = [c.id for k in groups for g in groups[k] for c in g.cells]
    assert len(ids) == len(set(ids)) == len(CELLS) == 238
    assert set(ids) == {c.id for c in CELLS}
    assert {k: len(v) for k, v in by_video.items()} == COUNTS
    for k, gs in groups.items():
        for g in gs:
            assert 1 <= len(g.cells) <= cfg["series"]["max_tiles"], g.title
            assert g.kind != "other", (k, g.title)
            assert g.title.isascii()


def test_planned_chapter_counts():
    _, _, _, groups = _groups()
    assert {k: len(v) for k, v in groups.items()} == {
        "dig": 9, "truck_loading": 4, "backhoe": 14, "dozer": 9, "dump_truck": 8, "fleet": 9}
    tl = [g.title for g in groups["truck_loading"]]
    assert tl[2].endswith("T0 (height field) grid 0.1 / 0.2 / 0.3 m, "
                          "motion model: dynamic (default)")
    assert tl[3].endswith("motion model: kinematic")
    bh = [g.title for g in groups["backhoe"]]
    assert bh[0].startswith("cad_backhoe - ") and bh[-1].startswith("cad_backhoe20 (20 t) - ")
    assert bh[-1].endswith("rasterizer, balanced / rasterizer, camera / raytracer, camera")      # 2 methods: per method
    assert "Rendering rasterizer, camera: five soil methods" in [g.title for g in groups["dig"]]
    assert any("front of the blade" in g.title for g in groups["dozer"])


def test_method_groups_start_with_the_plain_cell_and_differ_little():
    _, _, _, groups = _groups()
    for gs in groups.values():
        for g in gs:
            if g.kind != "method":
                continue
            plain = g.cells[0]
            assert ys.is_plain(plain), g.title
            pv = ys.cell_values(plain, M)
            for c in g.cells[1:]:
                cv = ys.cell_values(c, M)
                assert sum(pv[a] != cv[a] for a in ys.AXES) <= 2, c.id


def test_shared_and_varying_axes_and_labels():
    _, _, _, groups = _groups()
    for gs in groups.values():
        for g in gs:
            assert set(g.shared) | set(g.axes) == set(ys.AXES)
            assert not set(g.shared) & set(g.axes)
            labels = [ys.tile_label(c, g.axes, M) for c in g.cells]
            if g.kind != "method":
                assert len(set(labels)) == len(labels), g.title   # tiles tell apart
            for c, lab in zip(g.cells, labels):
                assert lab.isascii()
                for a, v in g.shared.items():
                    name = ys.TILE_EN[a].get(v, v)
                    if name:
                        assert name not in lab.split(", "), (c.id, a, lab)
            if "motion" in g.axes:      # every tile names its motion model
                assert all(lab.split(", ")[-1] in ("dynamic", "kinematic") for lab in labels)
            if "material" in g.axes:    # and its material, the default included
                assert all(lab.split(", ")[0] for lab in labels)
            assert all(lab and "default setup" not in lab for lab in labels)
    c = next(c for c in CELLS if c.id == "cad_dozer_pool_physical_fast_ego")
    assert c.motion == "dynamic"
    assert ys.tile_label(c, ["motion", "material"], M) == "crushed stone, dynamic"
    c = next(c for c in CELLS if c.id == "cad_wl_t0_cell02_kinematic_fast_ego")
    assert ys.tile_label(c, ["variant", "motion"], M) == "T0 grid 0.2 m, kinematic"


def test_grid_tile_of_the_scene_default_size_says_default():
    c = next(c for c in CELLS if c.id == "cad_wl_t0_cell01_fast_ego")     # dig: cell 0.1
    assert dm.scene_cell(c.scene, M) == 0.1
    assert ys.tile_label(c, ["variant"], M) == "T0 grid 0.1 m (default)"
    c = next(c for c in CELLS if c.id == "cad_wl_t0_cell02_fast_ego")
    assert ys.tile_label(c, ["variant"], M) == "T0 grid 0.2 m"
    fleet = next(c for c in CELLS if c.scene == "fleet" and c.variant == "cell02")
    assert dm.scene_cell("fleet", M) == 0.2
    assert ys.tile_label(fleet, ["variant"], M) == "T0 grid 0.2 m (default)"


def test_shared_text_names_the_motion_model_the_same_way():
    _, _, _, groups = _groups()
    g = groups["dozer"][1]           # rigid grain pool: motion models differ
    assert ys.shared_text(g, M) == ("rigid grain pool - rendering rasterizer, fast - "
                                    "motion model: per tile (default kinematic)")
    g = next(g for g in groups["dig"] if g.kind == "quality")
    assert ys.shared_text(g, M) == ("rendering rasterizer, balanced - soil - "
                                    "motion model: dynamic (default)")
    g = next(g for g in groups["dig"] if g.kind == "grid")
    assert ys.shared_text(g, M).endswith("motion model: per tile (default dynamic)")
    texts = [ys.shared_text(g, M) for gs in groups.values() for g in gs]
    for t in texts:
        assert "dynamics" not in t and "physical" not in t
        assert t.count("motion model: ") == 1, t


def test_chapter_titles_write_t0_with_height_field():
    _, _, _, groups = _groups()
    titles = [g.title for gs in groups.values() for g in gs]
    assert any("T0 (height field)" in t for t in titles)
    for t in titles:
        if "T0" in t:
            assert "T0 (height field)" in t, t


# ---------------------------------------------------------------- config


def test_override_group_first_and_rest_covered():
    cfg = _cfg()
    v = next(v for v in cfg["video"] if v["key"] == "dozer")
    v["group"] = [{"title": "Hand-picked", "ids": ["cad_dozer_mpm_cut_fast_ego",
                                                   "cad_dozer_t0_fast_ego"]}]
    by_video, _ = ys.assign(cfg, CELLS, M)
    gs = ys.group_cells(by_video["dozer"], v, M)
    assert gs[0].title == "Hand-picked" and gs[0].kind == "custom"
    assert [c.id for c in gs[0].cells] == ["cad_dozer_mpm_cut_fast_ego", "cad_dozer_t0_fast_ego"]
    ids = [c.id for g in gs for c in g.cells]
    assert sorted(ids) == sorted(c.id for c in by_video["dozer"]) and len(ids) == len(set(ids))


@pytest.mark.parametrize("change, msg", [
    (lambda c: c["video"][3].__setitem__("group", [{"title": "x", "ids": ["nope"]}]),
     "unknown cell"),
    (lambda c: c["video"].append({**copy.deepcopy(c["video"][3]), "key": "dozer2"}),
     "in two videos"),
    (lambda c: c["video"].pop(), "in no video"),
    (lambda c: c["video"][0].__setitem__("speed", 2.5), "speed"),
    (lambda c: c["video"][0].__setitem__("machines", ["cad_wl", "wl25"]), "wl25"),
    (lambda c: c["video"][3].__setitem__("group", [{"title": "x", "ids": ["local_dozer"]}]),
     "local_"),
    (lambda c: c["video"][0].__setitem__("cameras", ["bed"]), "camera"),
    (lambda c: c["video"][3].__setitem__("group", [{"title": "x",
                                                    "ids": ["cad_wl_t0_fast_ego"]}]),
     "not a cell of this video"),
])
def test_config_errors(change, msg):
    cfg = _cfg()
    change(cfg)
    with pytest.raises(ys.ConfigError, match=msg):
        ys.assign(cfg, CELLS, M)


def test_pbd_cells_are_left_out():
    base = next(c for c in CELLS if c.id == "cad_wl_pool_fast_ego")
    fake = dm.Cell("cad_wl_pbd_fast_ego", "dig", "cad_wl", "pbd", "fast", True,
                   (*base.argv, "--granular", "pbd"))
    by_video, skipped = ys.assign(_cfg(), [*CELLS, fake], M)
    assert skipped == [("cad_wl_pbd_fast_ego", "PBD cells are not shown")]
    assert fake.id not in {c.id for cs in by_video.values() for c in cs}


def test_check_command_passes():
    assert ys.main(["--check"]) == 0


# ---------------------------------------------------------------- layout


def test_grid_layout_shapes_and_sizes():
    res, hdr, gap = (1920, 1080), 96, 12
    shapes = {1: (1, 1), 2: (2, 1), 3: (2, 2), 4: (2, 2), 5: (3, 2), 6: (3, 2), 7: (3, 3),
              8: (3, 3), 9: (3, 3)}
    for n, shape in shapes.items():
        assert ys.grid_shape(n) == shape
        rects = ys.grid_layout(n, res, hdr, gap)
        assert len(rects) == n
        for x, y, w, h in rects:
            assert w % 2 == 0 and h % 2 == 0
            assert abs(w * 9 / 16 - h) <= 1
            assert x >= 0 and y >= hdr and x + w <= res[0] and y + h <= res[1]
        for i, a in enumerate(rects):
            for b in rects[i + 1:]:
                assert (a[0] + a[2] <= b[0] or b[0] + b[2] <= a[0]
                        or a[1] + a[3] <= b[1] or b[1] + b[3] <= a[1])
    with pytest.raises(ValueError):
        ys.grid_layout(10, res, hdr, gap)
    size = {n: ys.grid_layout(n, res, hdr, gap)[0][2:] for n in (2, 4, 6, 9)}
    assert size == {2: (942, 530), 4: (842, 474), 6: (624, 352), 9: (554, 312)}


# ---------------------------------------------------------------- timeline


def test_timeline_and_chapters_of_the_planned_videos(tmp_path):
    cfg, plans = _plans(tmp_path)
    s = cfg["series"]
    lo, hi = s["target_min"]
    for vp in plans:
        assert vp.n_cells == COUNTS[vp.key] and not vp.skipped
        assert lo <= vp.total_s / 60 <= hi, (vp.key, vp.total_s / 60)
        starts = [ch.start_s for ch in vp.chapters]
        assert starts[0] == 0
        assert yr.chapter_problems(starts, vp.total_s) == []
        t = s["open_s"]
        for k, ch in enumerate(vp.chapters):
            assert ch.card_at == pytest.approx(t)
            if k:
                assert ch.start_s == ch.card_at
            longest = max(_measured_s(tl.cell) for tl in ch.tiles)
            assert ch.grid_s == pytest.approx(len(vp.cameras) * longest / vp.speed)
            for tl in ch.tiles:
                assert tl.held_s == pytest.approx(
                    len(vp.cameras) * (longest - _measured_s(tl.cell)) / vp.speed)
            t += s["card_s"] + ch.grid_s
        assert vp.total_s == pytest.approx(t)
        fps = s["fps"]
        n = yr.frames_between(0, vp.chapters[0].card_at, fps)
        for ch in vp.chapters:
            n += yr.frames_between(ch.card_at, ch.grid_at, fps)
            for p in range(len(vp.cameras)):
                a = ch.grid_at + p * ch.pass_s
                n += yr.frames_between(a, a + ch.pass_s, fps)
        assert n == round(vp.total_s * fps)
    fleet = next(vp for vp in plans if vp.key == "fleet")
    tele = next(t for ch in fleet.chapters for t in ch.tiles
                if t.cell.id == "fleet_cad_pool_telemetry_fast_ego")
    assert tele.videos["overview"].name == "x_telemetry_overview.mp4"


def test_missing_and_misplaced_runs_are_skipped(tmp_path):
    _, plans = _plans(tmp_path, keys=["dozer"], missing=("cad_dozer_t0_fast_ego",),
                      outside=("cad_dozer_pool_fast_ego",))
    vp = plans[0]
    assert [c for c, _ in vp.skipped] == ["cad_dozer_t0_fast_ego", "cad_dozer_pool_fast_ego"]
    assert vp.n_cells == 39
    shown = {t.cell.id for ch in vp.chapters for t in ch.tiles}
    assert "cad_dozer_t0_fast_ego" not in shown and "cad_dozer_pool_fast_ego" not in shown


def test_runs_of_removed_or_private_models_are_refused(tmp_path):
    _, plans = _plans(tmp_path, keys=["dump_truck"],
                      report={**REPORT, "model": "assets/local/x.urdf"})
    assert plans[0].n_cells == 0 and len(plans[0].skipped) == 35


# ---------------------------------------------------------------- texts


def test_chapters_description_and_json(tmp_path):
    cfg, plans = _plans(tmp_path)
    for vp in plans:
        lines = ys.chapter_lines(vp)
        assert lines[0].startswith("0:00 ") and len(lines) >= 3
        assert all(ln.isascii() for ln in lines)
        d = ys.description(vp, {**cfg["series"], "repository": ""})
        assert ys.description_bytes(d) <= yr.DESCRIPTION_MAX
        assert "<" not in d and ">" not in d
        assert "Links" not in d and "リンク" not in d           # repository is empty
        assert "- Camera: " in d and "- カメラ: " in d
        en, ja = d.index("COARIA is a research platform"), d.index("COARIA（建設機械の自動化")
        assert en < ja
        assert "Do not drive a real machine" not in d and "実機を動かさないでください" not in d
        assert "\n".join(lines) in d and d.count("0:00 ") == 1
        assert f"{vp.speed:g}x speed of simulation time" in d
        assert "computing speed" in d and "not the playback" in d and "再生速度ではありません" in d
        for bad in ("local_", "legacy_", "wl25", "wl20", "PBD", "SPH", "FEM"):
            assert bad not in d
        assert vp.title in d and vp.title_ja in d and "{n}" not in vp.title
    assert "等倍" in ys.description(plans[0], cfg["series"])
    assert "2 倍速" in ys.description(plans[-1], cfg["series"])
    d = ys.description(plans[0], cfg["series"])
    assert "abc1234" not in d and "code " not in d and "コード" not in d  # commits: json only
    assert "- Camera: side, then ego (robot front) (each comparison" in d
    assert "- カメラ: 横 → ego（ロボット前方）（各比較をカメラごとに" in d
    js = ys.series_json(plans, {"dry": True}, "abc1234")
    back = json.loads(json.dumps(js, ensure_ascii=False))
    assert [v["key"] for v in back["videos"]] == list(COUNTS)
    ch = back["videos"][0]["chapters"][0]
    assert ch["start_s"] == 0 and ch["cells"][0]["commit"] == "abc1234"
    assert ch["cells"][0]["label"] == "soil, dynamic" and len(ch["cells"][0]["tile"]) == 4
    assert sum(len(c["cells"]) for v in back["videos"] for c in v["chapters"]) == 238


def test_description_fits_with_many_long_chapters(tmp_path):
    cfg, plans = _plans(tmp_path, keys=["backhoe"])
    vp = plans[0]
    ch = vp.chapters[0]
    long = copy.copy(ch.group)
    long.title = "cad_backhoe20 (20 t) - " + "x" * 70
    vp.chapters = [copy.copy(ch) for _ in range(20)]
    for k, c in enumerate(vp.chapters):
        c.group, c.start_s = long, 60.0 * k
    d = ys.description(vp, cfg["series"])
    assert ys.description_bytes(d) == len(d.encode("utf-8")) > len(d)
    assert ys.description_bytes(d) <= yr.DESCRIPTION_MAX


def test_description_links_only_with_a_repository(tmp_path):
    cfg, plans = _plans(tmp_path, keys=["dig"])
    url = "https://example.org/coaria"
    d = ys.description(plans[0], {**cfg["series"], "repository": url + "/"})
    assert f"- Repository: {url}\n" in d
    assert f"{url}/blob/main/docs/gallery.md" in d and f"{url}/blob/main/docs/gallery.ja.md" in d
    assert d.index("Links") < d.index("---") < d.index("リンク")
    assert "<" not in d and ">" not in d


def test_dry_run_warns_without_a_repository(tmp_path, capsys):
    assert ys.main(["--dry-run", "--videos", "dig", "--root", str(tmp_path),
                    "--repository", ""]) == 0
    err = capsys.readouterr().err
    assert "[series].repository is empty" in err


# ---------------------------------------------------------------- render


def _clip(path: Path, n: int, level: int):
    av = pytest.importorskip("av")
    np = pytest.importorskip("numpy")
    path.parent.mkdir(parents=True, exist_ok=True)
    with av.open(str(path), "w") as c:
        st = c.add_stream("mpeg4", rate=20)
        st.width, st.height, st.pix_fmt = 64, 36, "yuv420p"
        for _ in range(n):
            f = av.VideoFrame.from_ndarray(np.full((36, 64, 3), level, np.uint8), format="rgb24")
            for p in st.encode(f):
                c.mux(p)
        for p in st.encode(None):
            c.mux(p)


def test_render_two_tiles_hold_the_shorter(tmp_path):
    av = pytest.importorskip("av")
    long_p, short_p = tmp_path / "a" / "site_side.mp4", tmp_path / "b" / "site_side.mp4"
    _clip(long_p, 20, 200)          # 1.0 s
    _clip(short_p, 10, 200)         # 0.5 s
    cs = [c for c in CELLS if c.id in ("cad_dozer_t0_fast_ego", "cad_dozer_t0_physical_fast_ego")]
    g = ys.Group("T0 (height field): motion model", "method", cs, "cad_dozer")
    g.shared, g.axes = ys.split_axes(cs, M)
    res = (320, 180)
    rects = ys.grid_layout(2, res, ys.header_h(res), ys.gap_px(res))
    tiles = [ys.Tile(cs[0], "default setup", long_p.parent, {"side": long_p},
                     {"side": yr.probe_seconds(long_p)}, 1.0, rect=rects[0]),
             ys.Tile(cs[1], "dynamic", short_p.parent, {"side": short_p},
                     {"side": yr.probe_seconds(short_p)}, 2.0, rect=rects[1])]
    ch = ys.Chapter(g, tiles)
    vp = ys.VideoPlan("t", "Test video", "テスト", 1.0, ["side"], [ch], [], 0.0, 2)
    vp.total_s = ys.timeline([ch], ["side"], 1.0, 1.0, 0.5)
    assert ch.grid_s == pytest.approx(1.0) and tiles[1].held_s == pytest.approx(0.5)
    out = tmp_path / "v.mp4"
    n = ys.render_video(vp, out, {"environment": "test"}, res, 10.0, "libx264", 18, None, M)
    assert n == 10 + 5 + 10 == round(vp.total_s * 10)
    with av.open(str(out)) as c:
        frames = [f.to_ndarray(format="rgb24") for f in c.decode(c.streams.video[0])]
    assert len(frames) == n
    first, last = frames[15], frames[-1]

    def low(img, r):                # the lower middle of a tile (below the label)
        x, y, w, h = r
        return img[y + h - 12:y + h - 4, x + w // 2 - 4:x + w // 2 + 4].mean()

    assert low(first, rects[0]) > 170 and low(first, rects[1]) > 170
    assert low(last, rects[0]) > 170                       # still playing
    assert 80 < low(last, rects[1]) < 120                  # held, darkened to half (200 -> 100)
    assert frames[15][:ys.header_h(res)].mean() < 120      # header band


def test_video_url_is_optional_and_validated(tmp_path):
    assert all(v["url"] == "" or v["url"].startswith("https://www.youtube.com/watch?v=")
               for v in _cfg()["video"])
    text = ys.CONFIG.read_text(encoding="utf-8")

    def cfg_with(url):
        p = tmp_path / "s.toml"
        p.write_text(re.sub(r'\nurl = ".*"\n', f'\nurl = "{url}"\n', text, count=1), encoding="utf-8")
        return ys.load_config(p)

    for good in ("https://www.youtube.com/watch?v=abc", "https://youtu.be/abc"):
        cfg = cfg_with(good)
        assert cfg["video"][0]["url"] == good
        ys.validate(cfg, CELLS, M)
    for bad in ("https://example.com/watch?v=abc", "https://www.youtube.com/", "abc"):
        with pytest.raises(ys.ConfigError, match="YouTube video URL"):
            ys.validate(cfg_with(bad), CELLS, M)
