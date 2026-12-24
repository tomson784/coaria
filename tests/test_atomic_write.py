"""Shared asset files (rock meshes, URDFs) are written atomically so parallel jobs never read
a half-written file (docs/realtime_performance.md section 11.2)."""

import pytest

pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_wl import _write_atomic


def test_write_atomic_replaces_and_skips_identical(tmp_path):
    p = tmp_path / "rock_0.obj"
    _write_atomic(p, "v 0 0 0\n")
    assert p.read_text() == "v 0 0 0\n"
    ino = p.stat().st_ino
    _write_atomic(p, "v 0 0 0\n")  # identical content: left untouched
    assert p.stat().st_ino == ino
    _write_atomic(p, "v 1 1 1\n")  # new content: swapped in by rename
    assert p.read_text() == "v 1 1 1\n"
    assert sorted(f.name for f in tmp_path.iterdir()) == ["rock_0.obj"]  # no temp file left
