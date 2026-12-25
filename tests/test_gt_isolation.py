"""No ground truth on the algorithm side; Core independence.

Algorithm-side modules (controllers, policies, machine I/O controllers, samples) must not import simulator
backends nor reference the privileged accessors (`sensor_taps`, `ground_truth`,
`eval_ground_truth`, `GroundTruth`) or the evaluation namespace `/coaria_eval`. Core and the
machine I/O modules must import without Genesis, ROS, Torch (and Core without YAML).
"""
import ast
import dataclasses
import subprocess
import sys
from pathlib import Path

import pytest

from coaria.core.contracts import Observation

SRC = Path(__file__).resolve().parents[1] / "src" / "coaria"
ALGORITHM_SIDE = [
    *sorted((SRC / "control").glob("*.py")),
    *sorted((SRC / "policies").glob("*.py")),
    *[SRC / "machine_io" / f"{m}.py" for m in ("controllers", "encoders", "calibration",
                                                 "episode", "samples")],
    *sorted((SRC / "adapters" / "ros2" / "ext_topics" / "samples").glob("*.py")),
    *sorted((SRC / "adapters" / "ros2" / "machine_io").glob("**/*.py")),  # once it exists
]
FORBIDDEN_NAMES = {"GroundTruth", "ground_truth", "sensor_taps", "eval_ground_truth"}


def _violations(path: Path) -> list[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    out = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            mods = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            mods = [node.module or ""]
        else:
            mods = []
        for m in mods:
            if m.startswith("coaria.backends"):
                out.append(f"imports {m}")
        if isinstance(node, ast.ImportFrom):
            out += [f"imports name {a.name}" for a in node.names if a.name in FORBIDDEN_NAMES]
        if isinstance(node, ast.Name) and node.id in FORBIDDEN_NAMES:
            out.append(f"uses {node.id}")
        if isinstance(node, ast.Attribute) and node.attr in FORBIDDEN_NAMES:
            out.append(f"uses .{node.attr}")
        if isinstance(node, ast.Constant) and isinstance(node.value, str) \
                and "/coaria_eval" in node.value:
            out.append("references /coaria_eval")
    return out


@pytest.mark.parametrize("path", ALGORITHM_SIDE, ids=lambda p: str(p.relative_to(SRC)))
def test_algorithm_side_has_no_ground_truth(path):
    assert _violations(path) == []


def test_scanner_catches_violations(tmp_path):
    bad = tmp_path / "bad.py"
    bad.write_text("from coaria.backends.mock_machine import MockMachineBackend\n"
                   "def f(b):\n    return b.sensor_taps(), b.eval_ground_truth()\n"
                   "T = '/coaria_eval/wl/ground_truth/odom'\n")
    v = _violations(bad)
    assert len(v) == 4


def test_observation_has_no_truth_field():
    assert [f.name for f in dataclasses.fields(Observation)] == ["stamp", "state", "sensors",
                                                                 "machine"]


CORE_FREE = ["coaria.core.contracts", "coaria.core.machine", "coaria.core.machine_io",
             "coaria.core.sensors"]
MIO = ["coaria.machine_io", "coaria.machine_io.controllers", "coaria.machine_io.actuators",
       "coaria.machine_io.backend", "coaria.machine_io.samples", "coaria.machine_io.episode",
       "coaria.machine_io.can_codec", "coaria.machine_io.sensors", "coaria.private_models",
       "coaria.machines.wheel_loader_io"]


def _loaded(mods: list[str]) -> set[str]:
    code = ("import sys\n" + "".join(f"import {m}\n" for m in mods)
            + "print(' '.join(sorted({n.split('.')[0] for n in sys.modules})))")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True,
                       env={"PYTHONPATH": str(SRC.parent), "PATH": "/usr/bin:/bin"})
    return set(r.stdout.split())


def test_core_independence():
    loaded = _loaded(CORE_FREE)
    assert not loaded & {"genesis", "rclpy", "torch", "numpy", "yaml"}, loaded


def test_site_commands_and_idle_policy_load_without_numpy_or_a_backend():
    code = ("import sys\nimport coaria.robots.site_commands, coaria.policies.idle\n"
            "print(' '.join(sorted(sys.modules)))")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True,
                       env={"PYTHONPATH": str(SRC.parent), "PATH": "/usr/bin:/bin"})
    mods = set(r.stdout.split())
    assert not {m.split(".")[0] for m in mods} & {"genesis", "rclpy", "torch", "numpy", "yaml"}
    assert not {m for m in mods if m.startswith("coaria.backends")}


def test_machine_io_independence():
    loaded = _loaded(MIO)
    assert not loaded & {"genesis", "rclpy", "torch", "yaml"}, loaded
