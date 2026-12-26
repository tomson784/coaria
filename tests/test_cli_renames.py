"""The demo scripts register the renamed flags only through cli_compat.add_renamed_option
(contract 0.4.0). Static (AST) check: the scripts import Genesis, so they are not run here."""
import ast
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
FILES = sorted(SCRIPTS.glob("run_*.py")) + [SCRIPTS / "viz_lidar.py"]
NO_OLD_NAMES = {"run_scene.py"}  # its options never had other names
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
    if path.name in NO_OLD_NAMES:
        assert not pairs, path.name
        return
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


# machines as peers: the run scripts take the machine as --machine (--model = the old spelling);
# the ROS bridge and its bench scripts keep --model (machine) and --machine (namespace)
def _script(name: str) -> Path:
    found = sorted(SCRIPTS.rglob(name))
    assert len(found) == 1, (name, found)
    return found[0]


def _machine_scripts() -> list[str]:
    from coaria.cli_compat import SCRIPT_RENAMED_FLAGS
    return sorted(s for s, t in SCRIPT_RENAMED_FLAGS.items() if "--model" in t)


def test_machine_rename_scripts():
    assert _machine_scripts() == ["granular_probe_wl.py", "measure_machine_response.py",
                                  "run_dig.py", "run_truck_loading.py"]


@pytest.mark.parametrize("name", _machine_scripts())
def test_machine_flag_through_add_renamed_option(name):
    path = _script(name)
    pairs, plain = set(), []
    for call in _calls(path):
        consts = [a.value for a in call.args if isinstance(a, ast.Constant)]
        if "--model" not in consts and "--machine" not in consts:
            continue
        if _name(call.func) == "add_renamed_option":
            pairs.add((call.args[1].value, call.args[2].value))
        elif _name(call.func) == "add_argument":
            plain.append(call.lineno)
    assert pairs == {("--machine", "--model")}, name
    assert not plain, (name, plain)  # neither spelling registered on its own
    text = path.read_text()
    assert "args.model" not in text and "a.model" not in text, name
    from coaria.cli_compat import SCRIPT_RENAMED_FLAGS
    assert SCRIPT_RENAMED_FLAGS[name] == {"--model": ("--machine", None)}


def test_other_run_scripts_do_not_take_model():
    """run_site already takes --machine; no other run script has a --model to rename."""
    from coaria.cli_compat import SCRIPT_RENAMED_FLAGS
    for path in FILES:
        if path.name in SCRIPT_RENAMED_FLAGS:
            continue
        for call in _calls(path):
            consts = [a.value for a in call.args if isinstance(a, ast.Constant)]
            assert "--model" not in consts, (path.name, call.lineno)
