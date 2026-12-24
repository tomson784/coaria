#!/usr/bin/env python3
"""Build the documentation site (Sphinx + MyST, Read the Docs theme), one site per language.

    python scripts/build_docs_site.py                 # stage and build en and ja
    python scripts/build_docs_site.py --lang ja       # one language
    python scripts/build_docs_site.py --stage-only    # write the staged sources, no Sphinx
    python -m http.server -d build/docs_site/html     # look at it: http://localhost:8000/
    python scripts/build_docs_site.py --serve --lang ja   # live preview while editing (one language)

Needs the `docs` extra (`pip install -e '.[docs]'`). The Markdown files are not changed: they are
copied into build/docs_site/stage/<lang>/ with the repository layout (README.md becomes index.md,
*.ja.md lose their .ja in the ja stage), and only the copies are adapted:

- links to a page of the same language point to its staged copy; links to a page of the other
  language become an HTML link into the other site (../ja/... or ../en/...);
- links to files that are not on the site (sources, examples, CSV tables, ...) point to GitHub;
- the in-page table of contents (between the toc markers) is dropped: the sidebar shows it;
- index.md gets hidden toctrees in the order and groups of docs/README(.ja).md.

Output: build/docs_site/html/{en,ja}/ and an index.html that opens en/. Sphinx runs with -W.
"""
from __future__ import annotations

import argparse
import html
import posixpath
import re
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import update_doc_toc as toc  # scripts/ is not a package

REPO = Path(__file__).resolve().parents[1]
CONF_DIR = REPO / "docs" / "_sphinx"
OUT = REPO / "build" / "docs_site"
LANGS = ("en", "ja")
TOP_LEVEL = ("README", "DEVELOPMENT_ROADMAP", "CONTRIBUTING", "SECURITY", "CODE_OF_CONDUCT",
             "CHANGELOG")
COPIED_DIRS = ("docs/images", "docs/media")  # copied as they are (images, GIFs)
PROJECT_CAPTION = {"en": "Project", "ja": "プロジェクト"}
INDEX_CAPTION = {"en": "Documentation index", "ja": "文書の一覧"}

_LINK = re.compile(r"(!?)\[((?:[^\[\]]|\[[^\[\]]*\])*)\]\(([^()\s]+)\)")
_ATTR = re.compile(r"""\b(src|href)=(["'])([^"']+)\2""")
_CODE = re.compile(r"`[^`]*`")
_SCHEME = re.compile(r"^[a-zA-Z][a-zA-Z0-9+.-]*:")


def repository_url(root: Path = REPO) -> str:
    data = tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8"))
    return data["project"]["urls"]["Repository"].rstrip("/")


def tracked(root: Path = REPO) -> list[str]:
    out = subprocess.run(["git", "ls-files", "-z"], cwd=root, check=True,
                         capture_output=True).stdout.decode("utf-8")
    return sorted(p for p in out.split("\0") if p)


def is_page(path: str) -> bool:
    """A Markdown file that is on the site (docs/ and the top-level documents)."""
    if not path.endswith(".md"):
        return False
    if path.startswith("docs/"):
        return not path.startswith("docs/_sphinx/")
    stem = path[:-6] if path.endswith(".ja.md") else path[:-3]
    return stem in TOP_LEVEL


def page_lang(path: str) -> str:
    return "ja" if path.endswith(".ja.md") else "en"


def staged_name(path: str) -> str:
    """Path of a page inside its language's stage (README.md -> index.md, x.ja.md -> x.md)."""
    p = path[:-6] + ".md" if path.endswith(".ja.md") else path
    return "index.md" if p == "README.md" else p


def pages_of(files: list[str], lang: str) -> dict[str, str]:
    """{repository path: staged path} of the pages of one language."""
    return {p: staged_name(p) for p in files if is_page(p) and page_lang(p) == lang}


def _rel(target: str, start_file: str) -> str:
    return posixpath.relpath(target, posixpath.dirname(start_file) or ".")


class Rewriter:
    """Adapts the links of one page (repository path `src`) for the site of `lang`."""

    def __init__(self, files: list[str], lang: str, repo_url: str, root: Path = REPO):
        self.lang = lang
        self.other = "en" if lang == "ja" else "ja"
        self.mine = pages_of(files, lang)
        self.theirs = pages_of(files, self.other)
        self.files = set(files)
        self.dirs = {posixpath.dirname(f) for f in files}
        for f in list(self.dirs):
            while f:
                f = posixpath.dirname(f)
                self.dirs.add(f)
        self.repo_url = repo_url
        self.root = root

    def _copied(self, path: str) -> bool:
        return any(path == d or path.startswith(d + "/") for d in COPIED_DIRS)

    def resolve(self, src: str, target: str, in_html: bool) -> tuple[str, str]:
        """(kind, new target). kind: keep | page | other | github | missing."""
        if _SCHEME.match(target) or target.startswith(("#", "//")):
            return "keep", target
        path, sep, frag = target.partition("#")
        full = posixpath.normpath(posixpath.join(posixpath.dirname(src), path))
        frag = sep + frag
        here = self.mine[src]
        if full in self.mine:
            new = _rel(self.mine[full], here)
            return "page", (new[:-3] + ".html" if in_html else new) + frag
        if full in self.theirs:
            up = "../" * (here.count("/") + 1)
            return "other", up + self.other + "/" + self.theirs[full][:-3] + ".html" + frag
        if self._copied(full):
            return "keep", target
        if full in self.files:
            return "github", f"{self.repo_url}/blob/main/{full}{frag}"
        if full.rstrip("/") in self.dirs:
            return "github", f"{self.repo_url}/tree/main/{full.rstrip('/')}{frag}"
        return "missing", target

    def _inline(self, src: str, text: str) -> str:
        spans: list[str] = []  # code spans, masked while the links are rewritten

        def link(m: re.Match) -> str:
            bang, label, target = m.groups()
            kind, new = self.resolve(src, target, in_html=False)
            if kind == "other" and not bang:
                plain = re.sub("\x00(\\d+)\x00", lambda s: spans[int(s.group(1))], label)
                label_html = _CODE.sub(lambda c: f"<code>{html.escape(c.group(0)[1:-1])}</code>",
                                       html.escape(plain, quote=False))
                return f'<a href="{new}">{label_html}</a>'
            return f"{bang}[{label}]({new})"

        def attr(m: re.Match) -> str:
            name, quote, target = m.groups()
            _, new = self.resolve(src, target, in_html=True)
            return f"{name}={quote}{new}{quote}"

        def mask(m: re.Match) -> str:
            spans.append(m.group(0))
            return f"\x00{len(spans) - 1}\x00"

        out = _ATTR.sub(attr, _LINK.sub(link, _CODE.sub(mask, text)))
        return re.sub("\x00(\\d+)\x00", lambda m: spans[int(m.group(1))], out)

    def page(self, src: str, text: str) -> str:
        lines, at = toc._remove_toc(text.split("\n"))
        if at is not None:  # a rule above and below the TOC: keep one
            prev = next((j for j in range(at - 1, -1, -1) if lines[j].strip()), None)
            if prev is not None and at < len(lines) and toc._HR.match(lines[prev]) \
                    and toc._HR.match(lines[at]):
                del lines[prev:at]
        out, fence = [], None
        for line in lines:
            m = toc._FENCE.match(line)
            if fence is None and m:
                fence = m.group(1)
                out.append(line)
                continue
            if fence is not None:
                if m and m.group(1)[0] == fence[0] and len(m.group(1)) >= len(fence):
                    fence = None
                out.append(line)
                continue
            out.append(self._inline(src, line))
        return "\n".join(out)

    def missing(self, src: str, text: str) -> list[str]:
        """Link targets of a page that point nowhere (reported, not fixed)."""
        masked = _CODE.sub(lambda c: "\x00" * len(c.group(0)), text)  # code spans are no links
        found = [m.group(3) for m in _LINK.finditer(masked)
                 if self.resolve(src, m.group(3), in_html=False)[0] == "missing"]
        found += [m.group(3) for m in _ATTR.finditer(masked)
                  if self.resolve(src, m.group(3), in_html=True)[0] == "missing"]
        return found


def toctree_groups(files: list[str], lang: str, root: Path = REPO) -> list[tuple[str, list[str]]]:
    """(caption, staged docnames) in the order of the tables of docs/README(.ja).md, then the
    pages no table lists (the documentation index first, the top-level documents last)."""
    index = "docs/README.ja.md" if lang == "ja" else "docs/README.md"
    mine = pages_of(files, lang)
    groups: list[tuple[str, list[str]]] = [(INDEX_CAPTION[lang], [mine[index][:-3]])]
    seen = {index, "README.ja.md" if lang == "ja" else "README.md"}
    caption = None
    for line in (root / index).read_text(encoding="utf-8").split("\n"):
        h = re.match(r"^## (.+)$", line)
        if h:
            caption = h.group(1).strip()
            continue
        if caption and line.startswith("| ["):
            first = line.split("|")[1]
            for m in _LINK.finditer(first):
                full = posixpath.normpath(posixpath.join("docs", m.group(3).partition("#")[0]))
                if full in mine and full not in seen:
                    seen.add(full)
                    if not groups or groups[-1][0] != caption:
                        groups.append((caption, []))
                    groups[-1][1].append(mine[full][:-3])
    rest = [p for p in sorted(mine) if p not in seen]
    project = [mine[p][:-3] for p in rest if "/" not in p]
    other = [mine[p][:-3] for p in rest if "/" in p]
    if other:
        groups.append((PROJECT_CAPTION[lang], other + project))
    elif project:
        groups.append((PROJECT_CAPTION[lang], project))
    return groups


def toctree_block(groups: list[tuple[str, list[str]]]) -> str:
    out = []
    for caption, names in groups:
        out += ["", "```{toctree}", ":hidden:", f":caption: {caption}", ""] + names + ["```"]
    return "\n".join(out) + "\n"


def stage(lang: str, root: Path = REPO, out: Path = OUT) -> tuple[Path, list[str]]:
    """Write the staged sources of one language. Returns (stage dir, missing-link report)."""
    files = tracked(root)
    rw = Rewriter(files, lang, repository_url(root), root)
    dest = out / "stage" / lang
    report, wanted = [], set()
    # Files are only written when they change, so that sphinx-autobuild, which watches the
    # stage, sees one change per edited source and does not rebuild in a loop.
    for src, name in rw.mine.items():
        text = (root / src).read_text(encoding="utf-8")
        report += [f"{src}: {t}" for t in rw.missing(src, text)]
        new = rw.page(src, text)
        if name == "index.md":
            new = new.rstrip("\n") + "\n" + toctree_block(toctree_groups(files, lang, root))
        target = dest / name
        wanted.add(target)
        if not target.exists() or target.read_text(encoding="utf-8") != new:
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(new, encoding="utf-8")
    for d in COPIED_DIRS:
        for f in files:
            if f.startswith(d + "/") and not f.endswith(".md"):
                target = dest / f
                wanted.add(target)
                s = (root / f).stat()
                if not target.exists() or target.stat().st_size != s.st_size \
                        or target.stat().st_mtime_ns != s.st_mtime_ns:
                    target.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(root / f, target)
    if dest.exists():  # files of removed pages
        for f in dest.rglob("*"):
            if f.is_file() and f not in wanted:
                f.unlink()
    return dest, report


def build(lang: str, src: Path, out: Path = OUT) -> int:
    html_dir = out / "html" / lang
    cmd = [sys.executable, "-m", "sphinx", "-W", "--keep-going", "-q", "-b", "html",
           "-c", str(CONF_DIR), "-D", f"language={lang}", str(src), str(html_dir)]
    rc = subprocess.run(cmd, check=False).returncode
    for d in COPIED_DIRS:  # raw HTML <img> / <a> keep their paths: copy what they point at
        if (src / d).exists() and html_dir.exists():
            shutil.copytree(src / d, html_dir / d, dirs_exist_ok=True)
    return rc


def serve(lang: str, out: Path, port: int) -> int:
    """sphinx-autobuild on the stage of one language; edits under docs/ re-stage it first."""
    src, _ = stage(lang, out=out)
    restage = f"{sys.executable} {Path(__file__).resolve()} --stage-only --lang {lang} --out {out}"
    cmd = [sys.executable, "-m", "sphinx_autobuild", "--port", str(port), "-c", str(CONF_DIR),
           "-D", f"language={lang}", "--pre-build", restage, "--watch", str(REPO / "docs"),
           str(src), str(out / "serve" / lang)]
    for top in TOP_LEVEL:
        for suffix in (".md", ".ja.md"):
            if (REPO / (top + suffix)).exists():
                cmd[-2:-2] = ["--watch", str(REPO / (top + suffix))]
    return subprocess.run(cmd, check=False).returncode


ROOT_INDEX = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>COARIA documentation</title>
<meta http-equiv="refresh" content="0; url=en/index.html"></head>
<body><p><a href="en/index.html">English</a> | <a href="ja/index.html">日本語</a></p></body></html>
"""


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--lang", choices=LANGS, action="append", help="default: en and ja")
    ap.add_argument("--stage-only", action="store_true", help="write the staged sources only")
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--serve", action="store_true",
                    help="live preview with sphinx-autobuild (first --lang, default en)")
    ap.add_argument("--port", type=int, default=8000, help="port of --serve")
    a = ap.parse_args(argv)
    if a.serve:
        return serve((a.lang or ["en"])[0], a.out, a.port)
    rc = 0
    for lang in a.lang or LANGS:
        src, report = stage(lang, out=a.out)
        for line in report:
            print(f"[{lang}] link to nothing: {line}")
        if report:
            rc = 1
        if not a.stage_only:
            rc = build(lang, src, a.out) or rc
    if not a.stage_only:
        (a.out / "html").mkdir(parents=True, exist_ok=True)
        (a.out / "html" / "index.html").write_text(ROOT_INDEX, encoding="utf-8")
        (a.out / "html" / ".nojekyll").write_text("", encoding="utf-8")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
