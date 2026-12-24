#!/usr/bin/env python3
"""Write a table of contents into every Markdown document (owner rule: every document has one).

    python scripts/update_doc_toc.py            # write the TOC into every in-scope document
    python scripts/update_doc_toc.py --check    # write nothing; exit 1 if a document is out of date

The TOC sits under a `## Contents` (English) or `## 目次` (Japanese: *.ja.md)
heading, between the markers `<!-- toc:start -->` and `<!-- toc:end -->`, and is generated from the
headings (headings inside fenced code blocks are skipped; GitHub-compatible anchors, duplicates get
-1, -2, ...). Placement: where a `## Contents` / `## 目次` heading already is, otherwise right before
the first `##` heading (before a `---` rule directly above it), i.e. after the title block, the
language switch and the introductory / status lines. Do not edit inside the markers by hand.

Rules (also used by tests/test_docs_toc.py):
  * Scope (`in_scope`): tracked `.md` files, except `.github/`, `CLAUDE.md` (agent instructions)
    and `CHANGELOG*` (a release list, not a document to navigate).
  * Levels: `##` entries; `###` entries are added below their `##` when the document has fewer
    than 40 `##`/`###` headings in total (`MAX_HEADINGS_WITH_SUB`), otherwise only `##`.
  * Exempt (`is_exempt`): fewer than 3 `##` headings AND fewer than 60 lines. An EN/JA pair is
    exempt only when both files are (the pairing test needs equal headings; `exempt`).
  * An old hand-written `## Contents` / `## 目次` that is only a link list is replaced by the
    generated block (same heading text); any other text in that section is kept after the block.
  * Generated pages call `process()` themselves (scripts/make_gallery.py), so their output is
    already up to date.
Standard library only.
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
import unicodedata
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
START, END = "<!-- toc:start -->", "<!-- toc:end -->"
TITLE = {"en": "Contents", "ja": "目次"}
MAX_HEADINGS_WITH_SUB = 40
MIN_H2 = 3
MIN_LINES = 60
EXCLUDED_PREFIXES = (".github/",)
EXCLUDED_FILES = {"CLAUDE.md"}

_FENCE = re.compile(r"^ {0,3}(`{3,}|~{3,})")
_HEADING = re.compile(r"^ {0,3}(#{1,6})[ \t]+(.*?)[ \t]*#*[ \t]*$")
_HEADING_EMPTY = re.compile(r"^ {0,3}#{1,6}[ \t]*$")
_TOC_HEADING = re.compile(r"^## (Contents|目次)\s*$")
_LINK_ITEM = re.compile(r"^\s*(?:\d+\.|[-*+])\s+\[.*\]\(#[^)]*\)\s*$")
_HR = re.compile(r"^ {0,3}(?:-{3,}|\*{3,}|_{3,})\s*$")


def language(path: str) -> str:
    return "ja" if path.endswith(".ja.md") else "en"


def in_scope(path: str) -> bool:
    return (path.endswith(".md") and path not in EXCLUDED_FILES
            and not path.startswith(EXCLUDED_PREFIXES)
            and not Path(path).name.startswith("CHANGELOG"))


def tracked_docs(root: Path = REPO) -> list[str]:
    out = subprocess.run(["git", "ls-files", "-z"], cwd=root, check=True,
                         capture_output=True).stdout.decode("utf-8")
    return sorted(p for p in out.split("\0") if p and in_scope(p))


def _scan(lines: list[str]):
    """(index, level, text) of every ATX heading outside fenced code blocks."""
    fence = None
    for i, line in enumerate(lines):
        m = _FENCE.match(line)
        if fence is None:
            if m:
                fence = m.group(1)
                continue
            h = _HEADING.match(line)
            if h:
                yield i, len(h.group(1)), h.group(2)
        elif m and m.group(1)[0] == fence[0] and len(m.group(1)) >= len(fence) \
                and not line.strip()[len(m.group(1)):].strip():
            fence = None


def _plain(text: str) -> str:
    """Heading text as rendered: links and images by their text, HTML tags dropped."""
    text = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", text)
    # Inside `code spans` "<name>" is literal text, elsewhere it is an HTML tag.
    parts = re.split(r"(`[^`]*`)", text)
    return "".join(x if x.startswith("`") else re.sub(r"<[^>]+>", "", x) for x in parts)


def slug(text: str) -> str:
    """GitHub anchor of a heading text (without the duplicate suffix)."""
    t = unicodedata.normalize("NFC", _plain(text).strip().lower())
    t = "".join(c for c in t if c in " -_" or unicodedata.category(c)[0] in "LN"
                or unicodedata.category(c) in ("Mn", "Mc", "Pc"))
    return t.replace(" ", "-")


def anchors(headings: list[tuple[int, int, str]]) -> list[str]:
    """Anchor of each heading in document order (duplicates: -1, -2, ...)."""
    seen: dict[str, int] = {}
    out = []
    for _, _, text in headings:
        s = slug(text)
        n = seen.get(s, 0)
        seen[s] = n + 1
        out.append(s if n == 0 else f"{s}-{n}")
    return out


def _toc_span(lines: list[str]):
    """(first, last) line of an existing TOC (heading .. end marker), or None."""
    try:
        s = next(i for i, l in enumerate(lines) if l.strip() == START)
        e = next(i for i in range(s, len(lines)) if lines[i].strip() == END)
    except StopIteration:
        return None
    h = s
    j = s - 1
    while j >= 0 and not lines[j].strip():
        j -= 1
    if j >= 0 and _TOC_HEADING.match(lines[j]):
        h = j
    return h, e


def _remove_toc(lines: list[str]):
    """(lines without the TOC, index where it was or None)."""
    span = _toc_span(lines)
    if span:
        h, e = span
        k = e + 1
        while k < len(lines) and not lines[k].strip():
            k += 1
        return lines[:h] + lines[k:], h
    for i, _, text in _scan(lines):  # an old hand-written TOC: heading plus a link list
        if _TOC_HEADING.match(lines[i]):
            k = i + 1
            keep = []
            while k < len(lines) and not _HEADING.match(lines[k]) and not _HR.match(lines[k]):
                if lines[k].strip() and not _LINK_ITEM.match(lines[k]):
                    keep.append(lines[k])
                k += 1
            rest = [""] + keep + [""] if keep else []
            return lines[:i] + rest + lines[k:], i
    return lines, None


def build(headings: list[tuple[int, int, str]], lang: str) -> list[str]:
    """Heading line plus marker block for the (level, text) headings of a document."""
    h23 = [h for h in headings if h[1] in (2, 3)]
    levels = (2, 3) if len(h23) < MAX_HEADINGS_WITH_SUB else (2,)
    anc = anchors(headings)
    body = []
    for (_, level, text), a in zip(headings, anc):
        if level in levels:
            body.append(f"{'  ' * (level - 2)}- [{_plain(text).strip()}](#{a})")
    return [f"## {TITLE[lang]}", "", START, *body, END, ""]


def is_exempt(lines: list[str]) -> bool:
    """Fewer than MIN_H2 `##` headings (TOC heading excluded) and fewer than MIN_LINES lines."""
    n2 = sum(1 for i, lv, _ in _scan(lines) if lv == 2 and not _TOC_HEADING.match(lines[i]))
    return n2 < MIN_H2 and len(lines) < MIN_LINES


def partner_of(path: str) -> str:
    """The other-language file of an EN/JA pair."""
    return path[:-6] + ".md" if path.endswith(".ja.md") else path[:-3] + ".ja.md"


def exempt(path: str, root: Path = REPO) -> bool:
    """is_exempt for the document and, when a partner exists, for both (they stay paired)."""
    if not is_exempt((root / path).read_text(encoding="utf-8").split("\n")):
        return False
    q = partner_of(path)
    return not ((root / q).exists()
                and not is_exempt((root / q).read_text(encoding="utf-8").split("\n")))


def process(text: str, lang: str, exempt_doc: bool | None = None) -> str:
    """The document with its generated TOC (unchanged if exempt or without headings).
    `exempt_doc` overrides the size rule (see `exempt`)."""
    lines = text.split("\n")
    if is_exempt(lines) if exempt_doc is None else exempt_doc:
        return text
    body, pos = _remove_toc(lines)
    heads = list(_scan(body))
    if pos is None:
        first = next((i for i, lv, _ in heads if lv >= 2), None)
        if first is None:
            return text
        pos = first
        k = pos - 1
        while k >= 0 and not body[k].strip():
            k -= 1
        if k >= 0 and _HR.match(body[k]):
            pos = k
    head, tail = body[:pos], body[pos:]
    while head and not head[-1].strip():
        head.pop()
    while tail and not tail[0].strip():
        tail.pop(0)
    return "\n".join(head + ([""] if head else []) + build(heads, lang) + tail)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true",
                    help="write nothing; exit 1 if a document is out of date")
    args = ap.parse_args(argv)
    stale = []
    for p in tracked_docs():
        f = REPO / p
        old = f.read_text(encoding="utf-8")
        new = process(old, language(p), exempt(p))
        if new != old:
            stale.append(p)
            if not args.check:
                f.write_text(new, encoding="utf-8")
    for p in stale:
        print(("out of date: " if args.check else "updated: ") + p)
    if not stale:
        print("all tables of contents are up to date")
    return 1 if (stale and args.check) else 0


if __name__ == "__main__":
    sys.exit(main())
