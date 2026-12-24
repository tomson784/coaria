"""The non-public local wheel loader models (`local_*`) are opt-in (env + local manifest entry
with an existing directory).

No test reads a description file: the manifest and the directory are stand-ins under tmp_path
(coaria.local_models, $COARIA_LOCAL_MODELS)."""
import pytest

import coaria.private_models as pm
from coaria import local_models
from coaria.adapters.ros2.backend import (
    GENESIS_TICK_NS,
    check_genesis_options,
    check_hosted_backend,
    private_models_allowed,
)

MODELS = ("local_test_a", "local_test_b")  # stand-in names (tmp manifests only)
PARAMS = ('wheel_radius_m = 0.5\nspawn_height_m = 0.52\nbucket_edge_xz_m = [1.0, -0.5]\n'
          'bucket_lip_xz_m = [1.0, 1.0]\ndig_boom_rad = 0.05\nedge_x0_m = 5.0\n')


def _table(name, d, extra=""):
    return (f'[{name}]\ndir = "{d.as_posix()}"\nxacro = "urdf/x.urdf.xacro"\n'
            f'bucket_mesh = "mesh/x.stl"\n{PARAMS}{extra}')


def _manifest(monkeypatch, tmp_path, d):
    """A fake manifest listing two local models in `d` (which may be missing)."""
    m = tmp_path / "local_models.toml"
    m.write_text("".join(_table(n, d, "private = true\n") for n in MODELS))
    monkeypatch.setenv(local_models.ENV_VAR, str(m))


@pytest.fixture
def no_dir(monkeypatch, tmp_path):
    _manifest(monkeypatch, tmp_path, tmp_path / "nope")


@pytest.fixture
def with_dir(monkeypatch, tmp_path):
    d = tmp_path / "local_pkg"
    d.mkdir()
    _manifest(monkeypatch, tmp_path, d)


@pytest.fixture
def no_manifest(monkeypatch, tmp_path):
    monkeypatch.setenv(local_models.ENV_VAR, str(tmp_path / "absent.toml"))


def _check(model):
    check_genesis_options(GENESIS_TICK_NS, model, "soil", "pile", "cpu")


def test_default_refused(monkeypatch, with_dir):
    monkeypatch.delenv(pm.ENV_VAR, raising=False)
    assert not private_models_allowed()
    for model in MODELS:
        with pytest.raises(ValueError, match="non-public.*COARIA_ALLOW_PRIVATE_MODELS"):
            _check(model)


def test_env_without_directory_refused(monkeypatch, no_dir):
    monkeypatch.setenv(pm.ENV_VAR, "1")
    assert not private_models_allowed()
    with pytest.raises(ValueError, match="COARIA_ALLOW_PRIVATE_MODELS=1"):
        _check("local_test_b")


def test_env_without_manifest_refused(monkeypatch, no_manifest):
    monkeypatch.setenv(pm.ENV_VAR, "1")
    assert not private_models_allowed()
    # private by the local_ prefix even when no manifest lists them (any case)
    for model in (*MODELS, "local_anything", "LOCAL_Other"):
        assert pm.is_private(model)
        with pytest.raises(ValueError, match="non-public"):
            _check(model)


def test_other_tables_in_an_old_manifest_are_ignored(monkeypatch, tmp_path):
    """A table that is not a local model name (for example of a site machine removed from the
    tree), even with `private = true`: ignored with a warning (no private model, no error); the
    local entries keep their rules."""
    d = tmp_path / "d"
    d.mkdir()
    m = tmp_path / "m.toml"
    m.write_text(f'[old_site_machine]\ndir = "{d.as_posix()}"\nurdf = "a.urdf"\n'
                 f'tool_mesh = "b.dae"\nprivate = true\n' + _table("local_test_a", d))
    env = {local_models.ENV_VAR: str(m)}
    monkeypatch.setattr(local_models, "_WARNED_IGNORED", set())
    assert not pm.is_private("old_site_machine", env)  # not a local name; `private = true` ignored
    # no opt-in error: the name is not private (the bridges reject it as an unknown model)
    pm.check_private_model("old_site_machine", env=env)
    with pytest.raises(ValueError, match="non-public"):
        pm.check_private_model("local_test_a", env=env)
    with pytest.warns(RuntimeWarning, match="not a local model"):  # once (this test's reset)
        pm.check_private_model("local_test_a", env={**env, pm.ENV_VAR: "1"})
    with pytest.raises(ValueError, match="unknown"):
        _check("old_site_machine")


def test_allowed_counts_entries_without_flag(monkeypatch, tmp_path):
    """Review fix: every manifest entry is private, also for private_models_allowed() without
    a model, even when the entry leaves out `private = true`."""
    d = tmp_path / "d"
    d.mkdir()
    m = tmp_path / "m.toml"
    m.write_text(_table("local_test_a", d))
    env = {local_models.ENV_VAR: str(m), pm.ENV_VAR: "1"}
    assert pm.private_models_allowed(env)
    assert pm.private_models_allowed(env, "local_test_a")
    assert not pm.private_models_allowed(env, "local_test_b")  # not listed
    assert not pm.private_models_allowed(env, "cad_wl")  # public models need no opt-in
    pm.check_private_model("local_test_a", env=env)
    with pytest.raises(ValueError, match="non-public"):
        pm.check_private_model("local_test_b", env=env)


def test_entry_without_numbers_stays_refused(monkeypatch, tmp_path):
    """An old manifest entry without the numbers is dropped with a warning: the model is not
    available, and the opt-in does not host it."""
    d = tmp_path / "d"
    d.mkdir()
    m = tmp_path / "m.toml"
    m.write_text(f'[local_test_a]\ndir = "{d.as_posix()}"\nxacro = "a.xacro"\n'
                 'bucket_mesh = "b.stl"\n')
    env = {local_models.ENV_VAR: str(m), pm.ENV_VAR: "1"}
    with pytest.warns(RuntimeWarning, match="needs wheel_radius_m"):
        assert not pm.private_models_allowed(env, "local_test_a")
    with pytest.warns(RuntimeWarning), pytest.raises(ValueError, match="non-public"):
        pm.check_private_model("local_test_a", env=env)


def test_env_other_value_refused(monkeypatch, with_dir):
    monkeypatch.setenv(pm.ENV_VAR, "yes")
    assert not private_models_allowed()


def test_optin_passes_checks_without_loading(monkeypatch, with_dir):
    pytest.importorskip("numpy")  # check_genesis_options validates the terrain material
    monkeypatch.setenv(pm.ENV_VAR, "1")
    assert private_models_allowed()
    _check("local_test_b")
    _check("local_test_a")
    from types import SimpleNamespace
    check_hosted_backend(SimpleNamespace(cfg=SimpleNamespace(model="local_test_b"),
                                         tick_ns=GENESIS_TICK_NS))
    with pytest.raises(ValueError, match="unknown"):
        _check("other")


def test_ext_topics_config_same_rules(monkeypatch, tmp_path):
    from coaria.adapters.ros2.ext_topics.machines import ExtTopicsMachineConfig
    _manifest(monkeypatch, tmp_path, tmp_path / "nope")
    monkeypatch.delenv(pm.ENV_VAR, raising=False)
    with pytest.raises(ValueError, match="non-public"):
        ExtTopicsMachineConfig("wheel_loader", model="local_test_b", backend="mock")
    monkeypatch.setenv(pm.ENV_VAR, "1")
    with pytest.raises(ValueError, match="non-public"):
        ExtTopicsMachineConfig("wheel_loader", model="local_test_b", backend="mock")
    (tmp_path / "nope").mkdir()
    ExtTopicsMachineConfig("wheel_loader", model="local_test_b", backend="mock")


def test_private_tree_is_gitignored():
    from pathlib import Path
    gi = (Path(__file__).resolve().parents[1] / ".gitignore").read_text().splitlines()
    # everything under assets/ except the CAD models and the README; the local manifest
    assert {"assets/*", "!assets/models/", "!assets/README.md", "configs/local/*"} <= set(gi)
