"""Every document has an up-to-date table of contents (scripts/update_doc_toc.py).

Checks the tracked Markdown files in the script's scope: the generated block exists under the
`## Contents` / `## 目次` heading, it equals what the generator writes (same as `--check`), it lists
every `##` heading of the document, and every link in it points to a heading anchor of the same file.
"""
import importlib.util
import re
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("update_doc_toc", ROOT / "scripts" / "update_doc_toc.py")
toc = importlib.util.module_from_spec(_spec)
sys.modules["update_doc_toc"] = toc
_spec.loader.exec_module(toc)


def _docs():
    if shutil.which("git") is None or not (ROOT / ".git").exists():
        pytest.skip("not a git checkout")
    return toc.tracked_docs(ROOT)


def _lines(p):
    return (ROOT / p).read_text(encoding="utf-8").split("\n")


def _non_exempt():
    return [p for p in _docs() if not toc.exempt(p, ROOT)]


def test_scope_and_exemptions():
    docs = _docs()
    assert "README.md" in docs and "README.ja.md" in docs
    assert not any(p.startswith(".github/") or p == "CLAUDE.md" or "CHANGELOG" in p for p in docs)
    assert toc.is_exempt(["# t", "", "## a", "text"])
    assert not toc.is_exempt(["# t", "## a", "## b", "## c"])
    assert not toc.is_exempt(["# t"] + ["x"] * 60)


def test_every_document_has_an_up_to_date_toc():
    stale = [p for p in _docs()
             if toc.process("\n".join(_lines(p)), toc.language(p), toc.exempt(p, ROOT))
             != "\n".join(_lines(p))]
    assert not stale, f"run scripts/update_doc_toc.py: {stale}"
    missing = [p for p in _non_exempt() if toc.START not in "\n".join(_lines(p))]
    assert not missing, f"no table of contents: {missing}"


def test_toc_lists_every_h2_and_links_resolve():
    bad = []
    for p in _non_exempt():
        lines = _lines(p)
        span = toc._toc_span(lines)
        assert span, p
        heads = [h for h in toc._scan(lines) if not (span[0] <= h[0] <= span[1])]
        anc = set(toc.anchors(heads))
        block = lines[span[0]:span[1] + 1]
        assert toc.TITLE[toc.language(p)] in block[0], p
        targets = [m.group(1) for l in block for m in [re.search(r"\]\(#([^)]*)\)\s*$", l)] if m]
        bad += [f"{p}: #{t}" for t in targets if t not in anc]
        h2 = [a for (i, lv, t), a in zip(heads, toc.anchors(heads)) if lv == 2]
        bad += [f"{p}: ## missing #{a}" for a in h2 if a not in targets]
    assert not bad, "\n".join(bad)
