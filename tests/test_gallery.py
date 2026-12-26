"""The demo gallery pages (scripts/make_gallery.py, docs/gallery.md and docs/gallery.ja.md).
CPU only."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import demo_manifest as dm
import make_gallery as mg


def _ids(sections):
    return [e.cell.id for s in sections for e in s.entries]


def test_gallery_ids_are_cells_of_the_manifest():
    sections = mg.load_gallery()
    ids = _ids(sections)
    cells = {c.id for c in dm.cells()}
    assert 20 <= len(ids) <= 30
    assert len(set(ids)) == len(ids)
    assert set(ids) <= cells
    # CAD models only, no PBD (the manifest no longer has it), every scene covered
    assert all(dm.load()["machines"][e.cell.machine] for s in sections for e in s.entries)
    assert {e.cell.scene for s in sections for e in s.entries} == set(dm.load()["scripts"])
    assert not any("pbd" in i or "sph" in i or "fem" in i for i in ids)


def test_youtube_toml_is_one_video_with_gallery_ids_only():
    sections = mg.load_gallery()
    y = mg.load_youtube(set(_ids(sections)))
    assert isinstance(y["url"], str)
    assert set(y["start"]) <= set(_ids(sections))
    # the committed file is what dump_youtube writes (make_youtube_reel.py --update-toml)
    assert mg.YOUTUBE.read_text(encoding="utf-8") == mg.dump_youtube(y, sections)


def test_committed_pages_are_up_to_date_and_deterministic():
    sections = mg.load_gallery()
    y = mg.load_youtube(set(_ids(sections)))
    assert set(mg.PAGES) == set(mg.LANGS) == {"en", "ja"}
    for lang, page in mg.PAGES.items():
        series = mg.load_series()
        a = mg.render(sections, y, lang=lang, series=series)
        assert a == mg.render(mg.load_gallery(), y, lang=lang, series=series)
        assert page.read_text(encoding="utf-8") == a, f"run scripts/make_gallery.py ({lang})"
    assert mg.main(["--check"]) == 0


def test_both_pages_have_the_language_switch_and_every_entry():
    sections = mg.load_gallery()
    en, ja = (mg.PAGES[k].read_text(encoding="utf-8") for k in ("en", "ja"))
    assert en.split("\n")[:3] == ["# Demo gallery", "", "English | [日本語](gallery.ja.md)"]
    assert ja.split("\n")[:3] == ["# デモ動画集", "", "[English](gallery.md) | 日本語"]
    # every entry once (its GIF or the placeholder); the cell id keys the files only and is not
    # shown (the alt text is the title)
    for s in sections:
        for e in s.entries:
            cid = e.cell.id
            assert f"`{cid}`" not in en and f"`{cid}`" not in ja and f'alt="{cid}"' not in en
            if mg.gif_path(cid).exists():
                src = f'src="media/gallery/{cid}.gif"'
                assert en.count(src) == ja.count(src) == 1
    n = sum(len(s.entries) for s in sections)
    assert en.count("\n| <img ") + en.count("\n| GIF in preparation |") == n
    assert ja.count("\n| <img ") + ja.count("\n| GIF 準備中 |") == n
    assert en.count("\n## ") == ja.count("\n## ")
    # the English page has the English text of every section and entry, no Japanese left in
    # the entries (code spans and the language switch aside)
    for s in sections:
        assert s.title_en and f"## {s.title_en}\n" in en and (s.intro_en or not s.intro)
        for e in s.entries:
            assert e.title_en and f"**{e.title_en}**" in en and (e.caption_en or not e.caption)
    body = en.split("\n## ", 2)[2]
    assert not any("\u3040" <= ch <= "\u30ff" or "\u4e00" <= ch <= "\u9fff" for ch in body)


def _one_entry(tmp_path, body: str) -> Path:
    p = tmp_path / "gallery.toml"
    p.write_text('[camera]\ndig = "side"\n[[section]]\ntitle = "t"\ntitle_en = "t"\n'
                 '[[section.entry]]\n' + body)
    return p


def test_placeholders_without_gif_or_url(tmp_path):
    sections = mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\n'))
    page = mg.render(sections, {"url": "", "start": {"cad_wl_pool_fast_ego": 30}},
                     gif_dir=tmp_path / "g", page=tmp_path / "gallery.md")
    assert "| GIF 準備中 |" in page
    assert "動画 準備中" in page
    assert "<img" not in page.split("## t")[1]
    assert "▶" not in page
    # a URL but no start time for the entry (not in the uploaded reel): still a placeholder
    page = mg.render(sections, {"url": "https://youtu.be/abc", "start": {}},
                     gif_dir=tmp_path / "g", page=tmp_path / "gallery.md")
    assert "動画 準備中" in page and "▶" not in page
    page = mg.render(sections, {"url": "", "start": {}}, gif_dir=tmp_path / "g",
                     page=tmp_path / "gallery.md", lang="en")
    assert "| GIF in preparation |" in page and "Video in preparation" in page


def test_url_and_gif_are_shown(tmp_path):
    sections = mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\nwidth = 360\n'))
    gifs = tmp_path / "media" / "gallery"
    gifs.mkdir(parents=True)
    (gifs / "cad_wl_pool_fast_ego.gif").write_bytes(b"GIF89a")
    url = "https://youtu.be/abc"
    page = mg.render(sections, {"url": url, "title": "見る",
                                "start": {"cad_wl_pool_fast_ego": 75}},
                     gif_dir=gifs, page=tmp_path / "gallery.md")
    assert f"[見る（1:15〜）]({url}?t=75s)" in page
    assert '<img src="media/gallery/cad_wl_pool_fast_ego.gif" width="360"' in page
    body = page.split("## t")[1]
    assert "動画 準備中" not in body and "GIF 準備中" not in body
    # the English page: its own link text (default, or title_en), never the Japanese title
    y = {"url": url, "title": "見る", "start": {"cad_wl_pool_fast_ego": 75}}
    page = mg.render(sections, y, gif_dir=gifs, page=tmp_path / "gallery.md", lang="en")
    assert f"[Watch on YouTube (from 1:15)]({url}?t=75s)" in page and "見る" not in page
    page = mg.render(sections, {**y, "title_en": "Watch"}, gif_dir=gifs,
                     page=tmp_path / "gallery.md", lang="en")
    assert f"[Watch (from 1:15)]({url}?t=75s)" in page
    assert '<img src="media/gallery/cad_wl_pool_fast_ego.gif" width="360"' in page


def test_video_link_both_url_forms():
    assert mg.video_link("https://www.youtube.com/watch?v=abc", 75) == \
        "https://www.youtube.com/watch?v=abc&t=75s"
    assert mg.video_link("https://youtu.be/abc", 0) == "https://youtu.be/abc?t=0s"
    # an existing t is replaced, other parameters (the share link's si) kept
    assert mg.video_link("https://youtu.be/abc?si=XY&t=9", 75) == "https://youtu.be/abc?si=XY&t=75s"
    assert mg.video_link("https://www.youtube.com/watch?t=3s&v=abc", 12) == \
        "https://www.youtube.com/watch?v=abc&t=12s"
    for u in ("https://www.youtube.com/watch?v=abc", "https://youtube.com/watch?v=abc&si=1",
              "https://youtu.be/abc", "https://youtu.be/abc?si=1"):
        assert mg.is_video_url(u), u


def test_unknown_ids_and_keys_are_rejected(tmp_path):
    with pytest.raises(mg.ConfigError, match="not a cell"):
        mg.load_gallery(_one_entry(tmp_path, 'id = "no_such_cell"\n'))
    with pytest.raises(mg.ConfigError, match="unknown key"):
        mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\nwidht = 400\n'))
    with pytest.raises(mg.ConfigError, match="width"):
        mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\nwidth = 1920\n'))
    y = tmp_path / "youtube.toml"
    y.write_text('url = ""\n[start]\ncad_wl_t0_fast_ego = 10\n')
    with pytest.raises(mg.ConfigError, match="not an entry"):
        mg.load_youtube({"cad_wl_pool_fast_ego"}, y)
    y.write_text('url = ""\nlink = "x"\n')
    with pytest.raises(mg.ConfigError, match="allowed"):
        mg.load_youtube({"cad_wl_pool_fast_ego"}, y)
    y.write_text('[cad_wl_pool_fast_ego]\nurl = ""\n')  # the old per-entry format
    with pytest.raises(mg.ConfigError, match="allowed"):
        mg.load_youtube({"cad_wl_pool_fast_ego"}, y)
    y.write_text('url = "https://example.com/v"\n')
    with pytest.raises(mg.ConfigError, match="YouTube"):
        mg.load_youtube({"cad_wl_pool_fast_ego"}, y)
    for bad in ("https://www.youtube.com/", "https://www.youtube.com/watch?list=PL1",
                "https://youtu.be/", "https://www.youtube.com/@channel"):
        y.write_text(f'url = "{bad}"\n')
        with pytest.raises(mg.ConfigError, match="YouTube"):
            mg.load_youtube({"cad_wl_pool_fast_ego"}, y)
    y.write_text('url = 123\n')
    with pytest.raises(mg.ConfigError, match="strings"):
        mg.load_youtube({"cad_wl_pool_fast_ego"}, y)
    for bad in ("-1", "1.5", '"10"', "true"):
        y.write_text(f'url = ""\n[start]\ncad_wl_pool_fast_ego = {bad}\n')
        with pytest.raises(mg.ConfigError, match="seconds"):
            mg.load_youtube({"cad_wl_pool_fast_ego"}, y)
    with pytest.raises(mg.ConfigError, match="reel_duration_s"):
        mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\nreel_duration_s = 5\n'))
    with pytest.raises(mg.ConfigError, match="width"):
        mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\nwidth = 300\n'))
    with pytest.raises(mg.ConfigError, match="reel_box"):
        mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\nreel_box = "top"\n'))
    e = mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\nreel_box = "br"\n'))
    assert e[0].entries[0].reel["box"] == "br"
    with pytest.raises(mg.ConfigError, match="camera"):
        mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\ncamera = "sied"\n'))
    with pytest.raises(mg.ConfigError, match="camera"):  # telemetry views are fleet only
        mg.load_gallery(_one_entry(
            tmp_path, 'id = "cad_wl_pool_fast_ego"\ncamera = "telemetry_overview"\n'))
    p = tmp_path / "s.toml"
    p.write_text('[[section]]\nintr = "x"\ntitle = "t"\n')
    with pytest.raises(mg.ConfigError, match="section"):
        mg.load_gallery(p)
    p.write_text('[[section]]\nintro = "x"\n')
    with pytest.raises(mg.ConfigError, match="title"):
        mg.load_gallery(p)
    assert mg.main(["--ids", "no_such_cell"]) == 1


def test_english_text_is_required_and_validated(tmp_path, monkeypatch):
    cid = 'id = "cad_wl_pool_fast_ego"\n'
    with pytest.raises(mg.ConfigError, match="caption_en"):
        mg.load_gallery(_one_entry(tmp_path, cid + 'caption = "説明"\n'))
    with pytest.raises(mg.ConfigError, match="caption_en"):   # English without Japanese
        mg.load_gallery(_one_entry(tmp_path, cid + 'caption_en = "text"\n'))
    with pytest.raises(mg.ConfigError, match="title_en"):
        mg.load_gallery(_one_entry(tmp_path, cid + 'title = "題"\n'))
    with pytest.raises(mg.ConfigError, match="strings"):
        mg.load_gallery(_one_entry(tmp_path, cid + 'caption = "説明"\ncaption_en = 1\n'))
    e = mg.load_gallery(_one_entry(
        tmp_path, cid + 'title = "題"\ntitle_en = "Title"\ncaption = "説明"\ncaption_en = "Text"\n'
    ))[0].entries[0]
    assert (e.title, e.title_en, e.caption, e.caption_en) == ("題", "Title", "説明", "Text")
    # without a title, both titles come from the manifest labels (English: LABEL_EN)
    e = mg.load_gallery(_one_entry(tmp_path, cid))[0].entries[0]
    assert e.title == "ホイールローダー cad_wl・剛体粒プール"
    assert e.title_en == "Wheel loader cad_wl, rigid grain pool"
    p = tmp_path / "s.toml"
    p.write_text('[[section]]\ntitle = "t"\n')
    with pytest.raises(mg.ConfigError, match="title_en"):
        mg.load_gallery(p)
    p.write_text('[[section]]\ntitle = "t"\ntitle_en = "t"\nintro = "x"\n')
    with pytest.raises(mg.ConfigError, match="intro_en"):
        mg.load_gallery(p)
    # a manifest label without its English one (a new machine, material, ...) is an error
    monkeypatch.setitem(mg.LABEL_EN, "materials", {})
    with pytest.raises(mg.ConfigError, match="English label"):
        mg.load_gallery(_one_entry(tmp_path, cid))


def test_check_fails_for_each_stale_page(tmp_path, monkeypatch, capsys):
    pages = {k: tmp_path / v.name for k, v in mg.PAGES.items()}
    monkeypatch.setattr(mg, "PAGES", pages)
    monkeypatch.setattr(mg, "REPO", tmp_path)
    assert mg.main([]) == 0 and all(p.exists() for p in pages.values())
    assert mg.main(["--check"]) == 0
    pages["ja"].write_text("old", encoding="utf-8")
    assert mg.main(["--check"]) == 1
    err = capsys.readouterr().err
    assert "gallery.ja.md is out of date" in err and "gallery.md is out of date" not in err


def test_telemetry_entry_uses_the_overlay_video():
    """The telemetry cell's GIF must come from the overlay video of
    make_fleet_telemetry_video.py; the raw fleet_overview.mp4 has no overlay."""
    e = next(e for s in mg.load_gallery() for e in s.entries
             if e.cell.id == "fleet_cad_pool_telemetry_fast_ego")
    assert e.camera == "telemetry_overview"
    assert e.reel["box"] == "above"     # its corners hold its own text and charts
    import ast
    src = (mg.REPO / "scripts" / "make_fleet_telemetry_video.py").read_text(encoding="utf-8")
    views = next(ast.literal_eval(n.value) for n in ast.parse(src).body
                 if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "VIEW_CAMERA")
    assert set(mg.TELEMETRY_VIEWS) == set(views)


def test_find_video_picks_the_camera(tmp_path):
    d = tmp_path / "cad_wl_pool_fast_ego" / "cad_wl_soil"
    d.mkdir(parents=True)
    for n in ("dig_side.mp4", "dig_ego.mp4", "dig_grid.mp4"):
        (d / n).write_bytes(b"")
    assert mg.find_video("cad_wl_pool_fast_ego", "side", tmp_path).name == "dig_side.mp4"
    assert mg.find_video("cad_wl_pool_fast_ego", "bed", tmp_path) is None
    assert mg.find_video("cad_wl_t0_fast_ego", "side", tmp_path) is None
    d = tmp_path / "fleet_cad_pool_telemetry_fast_ego"
    d.mkdir()
    for n in ("telemetry_overview.mp4", "fleet_overview.mp4", "fleet_ego_loader.mp4"):
        (d / n).write_bytes(b"")
    cid = "fleet_cad_pool_telemetry_fast_ego"
    assert mg.find_video(cid, "overview", tmp_path).name == "fleet_overview.mp4"
    assert mg.find_video(cid, "telemetry_overview", tmp_path).name == "telemetry_overview.mp4"


def test_gif_builder_respects_width_and_size(tmp_path):
    pytest.importorskip("av")
    iio = pytest.importorskip("imageio.v3")
    np = pytest.importorskip("numpy")
    from PIL import Image

    rng = np.random.default_rng(0)
    frames = []
    for k in range(40):  # 2 s at 20 fps, 640x360, moving noise (hard to compress)
        f = np.zeros((360, 640, 3), np.uint8)
        f[:, :, 0] = np.linspace(0, 255, 640, dtype=np.uint8)
        f[60:300, 10 * k:10 * k + 200] = rng.integers(0, 255, (240, 200, 3), dtype=np.uint8)
        frames.append(f)
    root = tmp_path / "demos"
    src = root / "cad_wl_pool_fast_ego" / "cad_wl_soil" / "dig_side.mp4"
    src.parent.mkdir(parents=True)
    iio.imwrite(src, np.stack(frames), plugin="pyav", codec="mpeg4", fps=20)

    sections = mg.load_gallery(_one_entry(
        tmp_path, 'id = "cad_wl_pool_fast_ego"\nwidth = 360\nfps = 10\nduration_s = 1.5\n'))
    p = {**sections[0].entries[0].gif, "max_mb": 0.1}
    dst = tmp_path / "out" / "x.gif"
    ok, msg = mg.build_gif(src, dst, p)
    print(msg)
    with Image.open(dst) as im:
        assert im.width == 360 and im.n_frames >= 2
    assert ok and dst.stat().st_size <= 0.1e6, msg
    # a limit it cannot meet: the width stays at the 360 px floor and the result is flagged
    ok, msg = mg.build_gif(src, dst, {**p, "max_mb": 0.005})
    with Image.open(dst) as im:
        assert im.width == 360
    assert not ok and "over" in msg
    # the build loop: missing recordings are skipped, present ones written
    gifs = tmp_path / "gifs"
    sections = mg.load_gallery(_one_entry(tmp_path, 'id = "cad_wl_pool_fast_ego"\nwidth = 360\n'))
    assert mg.build_gifs(sections, root, gifs) == 0
    with Image.open(gifs / "cad_wl_pool_fast_ego.gif") as im:
        assert im.width == 360
    assert (gifs / "cad_wl_pool_fast_ego.gif").stat().st_size <= 1.5e6
    assert mg.build_gifs(sections, tmp_path / "empty", tmp_path / "gifs2") == 0
    assert not (tmp_path / "gifs2").exists()


def test_series_section_lists_videos_with_and_without_url():
    sections = mg.load_gallery()
    series = [{"title": f"T1 {3}", "title_ja": "日1（3 条件）",
               "url": "https://youtu.be/abc"},
              {"title": "T2", "title_ja": "日2", "url": ""}]
    en = mg.render(sections, {"url": "", "start": {}}, lang="en", series=series)
    ja = mg.render(sections, {"url": "", "start": {}}, lang="ja", series=series)
    assert "## Series: all conditions per task" in en
    assert "- T1 3: [Watch on YouTube](https://youtu.be/abc)" in en
    assert "- T2: Video in preparation" in en
    assert "## シリーズ: タスクごとに全条件を並べた動画" in ja
    assert "- 日1（3 条件）: [YouTube で見る](https://youtu.be/abc)" in ja
    assert "- 日2: 動画 準備中" in ja
    assert "reel" in en and "シリーズ" in ja
    assert "Series: all conditions" not in mg.render(sections, {"url": "", "start": {}},
                                                       lang="en")


def test_load_series_counts_cells_in_config_order():
    series = mg.load_series()
    assert len(series) == 6
    assert all(v["url"] == "" or v["url"].startswith(mg.YOUTUBE_PREFIXES) for v in series)
    assert all("{n}" not in v["title"] + v["title_ja"] for v in series)
    assert series[0]["title"].startswith("COARIA demos: wheel loader digging")


def test_fleet_motion_names_the_dump_trucks_dynamic():
    """--motion of run_fleet.py moves the excavator and the wheel loader only; the dump trucks are
    always dynamic, and the pages and the reel say so for the fleet's kinematic cells."""
    m = dm.load()
    by = {e.cell.id: e for s in mg.load_gallery() for e in s.entries}
    kin, dyn = by["fleet_cad_pool_fast_ego"], by["fleet_cad_pool_physical_fast_ego"]
    assert "ダンプは動力学的な型" in mg.describe(kin, m)[1]
    assert "dump trucks dynamic" in mg.describe(kin, m, "en")[1]
    for lang, mark in (("ja", "（既定）"), ("en", " (default)")):   # only the default is marked
        assert mark not in mg.describe(kin, m, lang)[1].split(mg.WORDS[lang]["sep"])[0]
        assert mark in mg.describe(dyn, m, lang)[1].split(mg.WORDS[lang]["sep"])[0]
    assert mg.motion_text(dyn.cell, m) == "動力学的"
    assert "ダンプは動力学的な型" in mg.motion_text(kin.cell, m)


def _video_gallery_summary():
    """`summary` of scripts/make_video_gallery.py (a script that parses its arguments on
    import: the function is taken from its source)."""
    import ast
    import json
    src = (mg.REPO / "scripts" / "make_video_gallery.py").read_text(encoding="utf-8")
    fn = next(n for n in ast.parse(src).body
              if isinstance(n, ast.FunctionDef) and n.name == "summary")
    ns = {"json": json, "Path": Path, "demo_manifest": dm}
    exec(compile(ast.Module([fn], []), "make_video_gallery.py", "exec"), ns)  # noqa: S102
    return ns["summary"]


def test_video_gallery_names_the_machine_once_in_every_scene(tmp_path):
    import json
    summary = _video_gallery_summary()

    def line(report: dict) -> str:
        run = tmp_path / str(len(list(tmp_path.iterdir())))
        run.mkdir()
        (run / "report.json").write_text(json.dumps(report), encoding="utf-8")
        return summary(run)

    # dig / truck loading (both keys, same value), site ("machine" only), old dig ("model" only)
    for rep in ({"machine": "cad_wl", "model": "cad_wl", "motion": "dynamic"},
                {"machine": "cad_wl", "motion": "dynamic"},
                {"model": "cad_wl", "motion": "dynamic"}):
        s = line(rep)
        assert s.startswith("機械 `cad_wl` / 運動モデル `dynamic`"), s
        assert s.count("機械") == 1 and "機種" not in s, s
    s = line({"machine": "cad_backhoe", "model": "cad_wl"})  # "machine" wins, shown once
    assert s == "機械 `cad_backhoe`"
    assert line({"scene": "fleet", "models": ["cad_wl"]}) == ""  # no single machine
    assert summary(tmp_path / "none") == ""
