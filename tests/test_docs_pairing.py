"""The English and Japanese user documents stay paired, and relative Markdown links resolve.

Checks the tracked files (git ls-files): every user-facing foo.md has foo.ja.md and the other
way round, both have the same headings (count and level order, fenced code skipped), and every
relative link in a tracked .md file points to a tracked file or directory. Standard library only.
"""
import re
import shutil
import subprocess
from pathlib import Path
from urllib.parse import unquote

import pytest

ROOT = Path(__file__).resolve().parents[1]

# Not user documents: GitHub templates, agent instructions (Japanese only).
NOT_PAIRED_PREFIXES = (".github/",)
NOT_PAIRED_FILES = {"CLAUDE.md"}
# User documents kept in one language on purpose (none at the moment).
SINGLE_LANGUAGE = set()

_FENCE = re.compile(r"^ {0,3}(`{3,}|~{3,})")
_HEADING = re.compile(r"^ {0,3}(#{1,6})(?:[ \t]|$)")
_INLINE_LINK = re.compile(r"!?\[(?:[^\[\]]|\[[^\]]*\])*\]\(\s*(<[^>]*>|[^)\s]+)(?:\s+[^)]*)?\)")
_REF_DEF = re.compile(r"^ {0,3}\[[^\]]+\]:\s*(<[^>]*>|\S+)")
_CODE_SPAN = re.compile(r"(`+).*?\1")


def _tracked():
    if shutil.which("git") is None or not (ROOT / ".git").exists():
        pytest.skip("not a git checkout")
    out = subprocess.run(
        ["git", "ls-files", "-z"], cwd=ROOT, check=True, capture_output=True
    ).stdout.decode("utf-8")
    return [p for p in out.split("\0") if p]


def _prose_lines(path):
    """Lines of a Markdown file outside fenced code blocks."""
    fence = None
    for line in (ROOT / path).read_text(encoding="utf-8").splitlines():
        m = _FENCE.match(line)
        if fence is None:
            if m:
                fence = m.group(1)
                continue
            yield line
        elif m and m.group(1)[0] == fence[0] and len(m.group(1)) >= len(fence) \
                and not line.strip()[len(m.group(1)):].strip():
            fence = None


def _headings(path):
    return [len(m.group(1)) for line in _prose_lines(path) if (m := _HEADING.match(line))]


def _user_docs(files):
    return {
        p for p in files
        if p.endswith(".md") and p not in NOT_PAIRED_FILES and p not in SINGLE_LANGUAGE
        and not p.startswith(NOT_PAIRED_PREFIXES)
    }


def _pairs(files):
    docs = _user_docs(files)
    en = {p for p in docs if not p.endswith(".ja.md")}
    ja = {p for p in docs if p.endswith(".ja.md")}
    return en, ja


def test_every_user_document_has_both_languages():
    en, ja = _pairs(_tracked())
    assert en, "no user documents found"
    missing_ja = sorted(p for p in en if p[:-3] + ".ja.md" not in ja)
    missing_en = sorted(p for p in ja if p[:-6] + ".md" not in en)
    assert not missing_ja, f"no Japanese version: {missing_ja}"
    assert not missing_en, f"no English version: {missing_en}"


def test_both_languages_have_the_same_headings():
    en, ja = _pairs(_tracked())
    diff = []
    for p in sorted(en):
        q = p[:-3] + ".ja.md"
        if q not in ja:
            continue
        a, b = _headings(p), _headings(q)
        if a != b:
            diff.append(f"{p}: {len(a)} headings {a} vs {q}: {len(b)} headings {b}")
    assert not diff, "\n".join(diff)


def _link_targets(path):
    for line in _prose_lines(path):
        text = _CODE_SPAN.sub("", line)
        for m in _INLINE_LINK.finditer(text):
            yield m.group(1)
        m = _REF_DEF.match(text)
        if m:
            yield m.group(1)


def test_relative_links_point_to_tracked_files():
    files = _tracked()
    tracked = set(files)
    dirs = {d.as_posix() for p in files for d in Path(p).parents}
    broken = []
    for p in sorted(f for f in files if f.endswith(".md")):
        for raw in _link_targets(p):
            target = raw[1:-1] if raw.startswith("<") else raw
            if re.match(r"^[a-zA-Z][a-zA-Z0-9+.-]*:", target) or target.startswith("#"):
                continue  # http(s), mailto and other schemes; anchors in the same file
            file_part = unquote(target.split("#", 1)[0].split("?", 1)[0])
            if not file_part:
                continue
            if file_part.startswith("/"):
                resolved = Path(file_part.lstrip("/"))
            else:
                resolved = Path(p).parent / file_part
            parts = []
            for part in resolved.parts:
                if part == "..":
                    if parts:
                        parts.pop()
                    else:
                        parts.append(part)
                elif part != ".":
                    parts.append(part)
            key = "/".join(parts).rstrip("/")
            if key in tracked or key in dirs or key in ("", "."):
                continue
            broken.append(f"{p}: {target}")
    assert not broken, "broken relative links:\n" + "\n".join(broken)
