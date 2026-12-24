"""Staging of the documentation site (scripts/build_docs_site.py), without Sphinx.

The staged copies keep every link working on the site: pages of the same language point to their
staged copy, pages of the other language to the other site, files that are not on the site to
GitHub; the in-page TOC is dropped; every page is in a toctree of index.md. The Sphinx build
itself (-W) runs in the docs workflow.
"""
import importlib.util
import re
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("build_docs_site",
                                               ROOT / "scripts" / "build_docs_site.py")
site = importlib.util.module_from_spec(_spec)
sys.modules["build_docs_site"] = site
_spec.loader.exec_module(site)

URL = "https://github.com/example/coaria"
FILES = ["README.md", "README.ja.md", "CHANGELOG.md", "CHANGELOG.ja.md", "LICENSE",
         "docs/README.md", "docs/README.ja.md", "docs/manual.md", "docs/manual.ja.md",
         "docs/extending/machines.md", "docs/extending/machines.ja.md",
         "docs/images/a.jpg", "docs/bench/t.csv", "src/coaria/core/stamp.py",
         "assets/README.md", "docs/_sphinx/conf.py"]


def _rw(lang):
    return site.Rewriter(FILES, lang, URL, ROOT)


def test_pages_and_staged_names():
    assert site.pages_of(FILES, "en") == {
        "README.md": "index.md", "CHANGELOG.md": "CHANGELOG.md", "docs/README.md": "docs/README.md",
        "docs/manual.md": "docs/manual.md",
        "docs/extending/machines.md": "docs/extending/machines.md"}
    ja = site.pages_of(FILES, "ja")
    assert ja["README.ja.md"] == "index.md" and ja["docs/extending/machines.ja.md"] == \
        "docs/extending/machines.md"
    assert "assets/README.md" not in site.pages_of(FILES, "en")  # outside docs/: not on the site


@pytest.mark.parametrize("lang,src,target,kind,new", [
    ("en", "docs/manual.md", "extending/machines.md#2-x", "page", "extending/machines.md#2-x"),
    ("en", "docs/extending/machines.md", "../../README.md#quick-start", "page",
     "../../index.md#quick-start"),
    ("ja", "docs/manual.ja.md", "extending/machines.ja.md", "page", "extending/machines.md"),
    ("en", "docs/manual.md", "manual.ja.md", "other", "../../ja/docs/manual.html"),
    ("ja", "docs/extending/machines.ja.md", "machines.md#a", "other",
     "../../../en/docs/extending/machines.html#a"),
    ("ja", "README.ja.md", "README.md", "other", "../en/index.html"),
    ("en", "docs/manual.md", "../src/coaria/core/stamp.py", "github",
     f"{URL}/blob/main/src/coaria/core/stamp.py"),
    ("en", "docs/manual.md", "bench/", "github", f"{URL}/tree/main/docs/bench"),
    ("en", "docs/manual.md", "../LICENSE", "github", f"{URL}/blob/main/LICENSE"),
    ("en", "docs/manual.md", "images/a.jpg", "keep", "images/a.jpg"),
    ("en", "docs/manual.md", "https://example.org/x", "keep", "https://example.org/x"),
    ("en", "docs/manual.md", "#3-y", "keep", "#3-y"),
    ("en", "docs/manual.md", "gone.md", "missing", "gone.md"),
])
def test_resolve(lang, src, target, kind, new):
    assert _rw(lang).resolve(src, target, in_html=False) == (kind, new)


def test_html_attribute_links_point_to_html():
    rw = _rw("en")
    out = rw.page("README.md", '<a href="docs/manual.md"><img src="docs/images/a.jpg"></a>')
    assert out == '<a href="docs/manual.html"><img src="docs/images/a.jpg"></a>'


def test_page_rewrites_links_but_not_code():
    rw = _rw("en")
    lines = ["# Manual", "", "English | [日本語](manual.ja.md)", "",
             "See [`Stamp`](../src/coaria/core/stamp.py) and `[not](a link)`.",
             "```", "[x](manual.ja.md)", "```"]
    text = "\n".join(lines)
    out = rw.page("docs/manual.md", text).split("\n")
    assert out[2] == 'English | <a href="../../ja/docs/manual.html">日本語</a>'
    assert out[4] == f"See [`Stamp`]({URL}/blob/main/src/coaria/core/stamp.py) and `[not](a link)`."
    assert out[6] == "[x](manual.ja.md)"  # inside a fenced block: untouched


def test_label_with_code_becomes_html_for_the_other_language():
    out = _rw("ja").page("docs/manual.ja.md", "[`run_dig.py` の説明](manual.md)")
    assert out == '<a href="../../en/docs/manual.html"><code>run_dig.py</code> の説明</a>'


def test_toc_dropped_and_one_rule_kept():
    lines = ["# T", "", "intro", "", "---", "", "## Contents", "", "<!-- toc:start -->",
             "- [1. A](#1-a)", "<!-- toc:end -->", "", "---", "", "## 1. A", "", "body"]
    text = "\n".join(lines)
    out = _rw("en").page("docs/manual.md", text)
    assert "toc:start" not in out and "## Contents" not in out
    assert out.count("---") == 1 and "## 1. A" in out


def test_missing_links_are_reported():
    text = "[ok](manual.ja.md) [bad](nothing.md) `[code](nothing.md)` <img src=\"no.png\">"
    assert _rw("en").missing("docs/manual.md", text) == ["nothing.md", "no.png"]


def _tracked():
    if shutil.which("git") is None or not (ROOT / ".git").exists():
        pytest.skip("not a git checkout")
    return site.tracked(ROOT)


@pytest.mark.parametrize("lang", site.LANGS)
def test_every_page_is_in_a_toctree(lang):
    files = _tracked()
    names = {n for _, group in site.toctree_groups(files, lang, ROOT) for n in group}
    pages = {s[:-3] for s in site.pages_of(files, lang).values()} - {"index"}
    assert names == pages


@pytest.mark.parametrize("lang", site.LANGS)
def test_no_link_of_the_real_docs_points_nowhere(lang):
    files = _tracked()
    rw = site.Rewriter(files, lang, site.repository_url(ROOT), ROOT)
    bad = [f"{p}: {t}" for p in rw.mine for t in rw.missing(p, (ROOT / p).read_text("utf-8"))]
    assert bad == []


def test_repository_url_from_pyproject():
    assert re.fullmatch(r"https://github\.com/[^/]+/[^/]+", site.repository_url(ROOT))
