import json

import pytest

from coaria.cli import main


def test_run(capsys):
    assert main(["run", "--config", "configs/mock.toml"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["backend"] == "mock"
    assert data["sim_seconds"] == 5
    assert data["physical_model"] is False


def test_hardware_disabled(capsys):
    with pytest.raises(SystemExit) as exc:
        main(["run", "--config", "configs/real.example.toml"])
    assert exc.value.code == 2
    assert "not implemented" in capsys.readouterr().err


def test_backends(capsys):
    assert main(["backends"]) == 0
    out = capsys.readouterr().out
    assert "mock: available" in out
    assert "genesis: available" in out
    assert "planned" not in out
