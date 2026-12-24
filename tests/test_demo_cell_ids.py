"""Demo cell ids key the recordings: renames must not change them (snapshot in tests/data)."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import demo_manifest


def test_demo_cell_ids_unchanged():
    want = (ROOT / "tests" / "data" / "demo_cell_ids.txt").read_text().split()
    assert sorted(c.id for c in demo_manifest.cells()) == want
