"""Static checks of the ROS side of machine I/O, no ROS needed.

- `safe_subscribe` refuses the evaluation namespace (fake node);
- algorithm-side ROS modules subscribe only through `safe_subscribe`;
- the local-model compose override is opt-in: the base compose file never mounts the local
  descriptions (COARIA_LOCAL_ASSETS), the override mounts them read-only and only for the mio
  service, at the same path as in the checkout.
"""
import ast
from pathlib import Path

import pytest

from coaria.adapters.ros2.config import EVAL_PREFIX
from coaria.adapters.ros2.machine_io.safe import is_eval_topic, safe_subscribe

ROOT = Path(__file__).resolve().parents[1]
ALGO = ROOT / "src" / "coaria" / "adapters" / "ros2" / "machine_io"

# the local descriptions: the folder assets/<name> of the checkout, at the same path inside
LOCAL_MOUNT = "../${COARIA_LOCAL_ASSETS:-assets/local}:/workspace/${COARIA_LOCAL_ASSETS:-assets/local}:ro"
LOCAL_ENV = ["COARIA_ALLOW_PRIVATE_MODELS=1", "COARIA_LOCAL_ASSETS=${COARIA_LOCAL_ASSETS:-assets/local}",
             "COARIA_PRIVATE_MODELS_MOUNTED=1"]


class FakeNode:
    def __init__(self, ns="/"):
        self.ns, self.subs = ns, []

    def resolve_topic_name(self, topic):
        return topic if topic.startswith("/") else f"{self.ns.rstrip('/')}/{topic}"

    def create_subscription(self, msg_type, topic, cb, qos, **kw):
        self.subs.append(topic)
        return topic


@pytest.mark.parametrize("topic,ns", [(f"{EVAL_PREFIX}/wheel_loader/ground_truth/odom", "/"),
                                      ("ground_truth/odom", EVAL_PREFIX + "/wheel_loader"),
                                      (EVAL_PREFIX, "/")])
def test_safe_subscribe_refuses_eval(topic, ns):
    n = FakeNode(ns)
    with pytest.raises(ValueError, match="evaluation-only"):
        safe_subscribe(n, object, topic, None, 10)
    assert n.subs == []


def test_safe_subscribe_passes_others():
    n = FakeNode("/wheel_loader")
    assert safe_subscribe(n, object, "sensors/gnss/gnss_rear", None, 10)
    assert safe_subscribe(n, object, "/coaria_evaluation_not/x", None, 10)  # other prefix
    assert not is_eval_topic("/coaria_evalx")


def test_algorithm_side_subscribes_only_through_safe_subscribe():
    bad = []
    for path in sorted(ALGO.glob("**/*.py")):
        if path.name == "safe.py":
            continue
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if isinstance(node, ast.Attribute) and node.attr == "create_subscription":
                bad.append(str(path.relative_to(ROOT)))
    assert bad == []


def _yaml(p):
    yaml = pytest.importorskip("yaml")
    return yaml.safe_load((ROOT / "docker" / p).read_text(encoding="utf-8"))


def test_private_models_are_opt_in_in_compose():
    base = _yaml("compose.ros2-mio.yaml")
    vols = base["x-mio"]["volumes"]
    assert not any("wheel_loader" in v for v in vols)
    assert "/workspace/assets:rw,mode=0755" in base["x-mio"]["tmpfs"]
    # review fix: the gitignored configs/local (local manifest, local profiles) is hidden too
    assert "/workspace/configs/local:rw,mode=0755" in base["x-mio"]["tmpfs"]
    assert "/workspace/configs/local:rw,mode=0755" in \
        _yaml("compose.ros2-ext-topics.yaml")["x-ext-topics"]["tmpfs"]
    for other, svc in (("compose.ros2.yaml", "ros2"), ("compose.ros2-genesis.yaml",
                                                         "ros2-genesis")):
        assert "/workspace/configs/local:rw,mode=0755" in _yaml(other)["services"][svc]["tmpfs"]
    assert base["services"]["mio"]["network_mode"] == "none"
    assert any(v.endswith("/workspace/assets/models:ro") for v in vols)
    assert not any("PRIVATE" in e for e in base["x-mio"]["environment"])
    over = _yaml("compose.local-models.yaml")
    assert set(over["services"]) == {"mio"}
    v, m, pr = over["services"]["mio"]["volumes"]
    assert v == LOCAL_MOUNT
    assert m.endswith(":/workspace/configs/local/local_models.toml:ro")
    assert pr.endswith(":/workspace/configs/local/machine_io:ro")
    assert over["services"]["mio"]["environment"] == LOCAL_ENV
    for other in ("compose.ros2.yaml", "compose.ros2-genesis.yaml", "compose.ros2-ext-topics.yaml",
                  "compose.ros2-mio.yaml"):
        assert "COARIA_LOCAL_ASSETS" not in (ROOT / "docker" / other).read_text(encoding="utf-8")
    # the same opt-in for the other compose files, each added only by its script's flag
    for name, services in (("compose.local-models.ros2-genesis.yaml", {"ros2-genesis"}),
                           ("compose.local-models.ext-topics.yaml",
                            {"ext-topics", "bridge", "samples"})):
        o = _yaml(name)
        assert set(o["services"]) == services
        for svc in o["services"].values():
            v, m, pr = svc["volumes"]
            assert v == LOCAL_MOUNT
            assert m.endswith(":/workspace/configs/local/local_models.toml:ro")
            assert pr.endswith(":/workspace/configs/local/machine_io:ro")
            assert svc["environment"] == LOCAL_ENV


def test_private_models_override_only_behind_the_flag():
    """Each Docker script adds its private-models override only inside the --private-models
    branch (default unchanged); the Mock ros2 image refuses the flag."""
    import re
    for script, override in (("ros2_machine_io.sh", "compose.local-models.yaml"),
                             ("ros2_docker.sh", "compose.local-models.ros2-genesis.yaml"),
                             ("ros2_ext_topics.sh", "compose.local-models.ext-topics.yaml")):
        text = (ROOT / "scripts" / script).read_text(encoding="utf-8")
        code = "\n".join(ln for ln in text.splitlines() if not ln.lstrip().startswith("#"))
        block = re.search(r'if \[ "\$\{1:-\}" = "--private-models" \]; then\n(.*?)\nfi', code,
                          re.DOTALL)
        assert block, script
        assert f"-f docker/{override}" in block.group(1)
        assert "private_models_optin || exit 2" in block.group(1)
        assert code.count(override) == 1, script
        assert "COARIA_ALLOW_PRIVATE_MODELS" not in code
    assert "only for the Genesis commands" in (ROOT / "scripts" / "ros2_docker.sh").read_text()


def test_image_context_excludes_assets():
    text = (ROOT / "docker" / "Dockerfile.ros2-mio.dockerignore").read_text(encoding="utf-8")
    lines = [ln for ln in text.splitlines() if ln and not ln.startswith("#")]
    # coaria_msgs again in the overlay (srv/Reset); still nothing under assets/
    assert lines == ["*", "!ros2/coaria_io_msgs/**", "!ros2/coaria_msgs/**"]
