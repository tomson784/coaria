# SPDX-FileCopyrightText: 2026 Tomohito Kawabe
# SPDX-License-Identifier: Apache-2.0
"""Sphinx configuration of the documentation site. Used by scripts/build_docs_site.py (-c), which
stages the Markdown sources per language and passes -D language=en|ja; not a document itself."""
from __future__ import annotations

import sys
import tomllib
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts"))

_meta = tomllib.loads((REPO / "pyproject.toml").read_text(encoding="utf-8"))["project"]

project = "COARIA"
author = ", ".join(a["name"] for a in _meta["authors"])
copyright = f"2026 {author}"
release = version = _meta["version"]

extensions = ["myst_parser", "sphinxcontrib.mermaid"]
source_suffix = {".md": "markdown"}
root_doc = "index"
exclude_patterns: list[str] = []

# The anchors the documents link to (`#2-環境とインストール`) are GitHub's: use the same rule.
myst_heading_anchors = 6
myst_heading_slug_func = "update_doc_toc.slug"  # an import path: the config stays cacheable
myst_fence_as_directive = ["mermaid"]
# Natural size: a fixed height (the default 500px) shrinks wide diagrams and lets tall ones
# run into the next one.
mermaid_height = "auto"
# Numbered diagram ids: ids taken from the clock can repeat on one page (seen in a headless
# browser), and then several diagrams are drawn into one.
mermaid_init_config = {"startOnLoad": False, "deterministicIds": True}

html_theme = "sphinx_rtd_theme"
html_title = f"COARIA {version}"
html_show_sourcelink = False  # the sources are staged copies: not linked, not copied
html_copy_source = False
html_theme_options = {"navigation_depth": 3, "collapse_navigation": False}
