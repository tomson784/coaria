"""Shared test setup.

Tests that need numpy, trimesh or PyYAML skip with `pytest.importorskip` where those are
missing, so a venv with only the [dev] extra collects every module (CI `core` job). In the ROS 2
test files these packages were hard imports before, so the guards do not fire in the ROS images
(where a module-level skip would skip the whole session under the launch_testing plugin, see
tests/test_ros2_genesis.py)."""
import pytest


@pytest.fixture(autouse=True)
def _no_private_model_optin(monkeypatch):
    """Tests run with the default (no opt-in for the non-public models); tests of
    the opt-in set it explicitly."""
    monkeypatch.delenv("COARIA_ALLOW_PRIVATE_MODELS", raising=False)


@pytest.fixture(autouse=True)
def _fresh_substeps_warnings():
    """`resolve_mpm_substeps` warns once per process for each case; every test starts with
    an empty record so a test that expects the warning does not depend on test order."""
    from coaria.terrain import granular_profile
    granular_profile._RAISED_WARNED.clear()
    yield
    granular_profile._RAISED_WARNED.clear()
