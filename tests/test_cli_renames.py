"""The demo scripts register the renamed flags only through cli_compat.add_renamed_option
(contract 0.4.0). Static (AST) check: the scripts import Genesis, so they are not run here."""
import ast
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
FILES = sorted(SCRIPTS.glob("run_*.py")) + [SCRIPTS / "viz_lidar.py"]
# old flag -> its new spelling
RENAMED = {"--dynamics": "--motion", "--rocks": "--grains"}


def _name(f: ast.expr) -> str:
    return f.attr if isinstance(f, ast.Attribute) else getattr(f, "id", "")


def _calls(path: Path):
    for node in ast.walk(ast.parse(path.read_text(), str(path))):
        if isinstance(node, ast.Call):
            yield node


@pytest.mark.parametrize("path", FILES, ids=lambda p: p.name)
def test_old_flags_only_through_add_renamed_option(path):
    pairs = set()
    for call in _calls(path):
        consts = [a.value for a in call.args if isinstance(a, ast.Constant)]
        olds = [c for c in consts if c in RENAMED]
        if not olds:
            continue
        assert _name(call.func) == "add_renamed_option", (
            f"{path.name}:{call.lineno}: {olds[0]} registered with {_name(call.func)}")
        new, old = call.args[1].value, call.args[2].value
        assert RENAMED[old] == new, (path.name, call.lineno, new, old)
        pairs.add((new, old))
    assert ("--motion", "--dynamics") in pairs, path.name
    assert ("--grains", "--rocks") in pairs, path.name


@pytest.mark.parametrize("path", FILES, ids=lambda p: p.name)
def test_motion_values_and_old_value_map(path):
    for call in _calls(path):
        if _name(call.func) != "add_renamed_option" or len(call.args) < 4:
            continue
        if call.args[1].value != "--motion":
            continue
        assert _name(call.args[3]) == "LEGACY_MOTION", path.name
        kw = {k.arg: k.value for k in call.keywords}
        choices = ast.literal_eval(kw["choices"])
        assert sorted(choices) == ["dynamic", "kinematic"], path.name
        assert "physical" not in choices
