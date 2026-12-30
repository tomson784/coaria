"""`ActuatorConfig` as a table: configuration files, machine packages, arguments and records.

    model = "per_joint"      # omitted: "per_joint"; "none"; "package.module:Class"; "file.py:Class"
    [channels]               # by joint or drive name, role, "travel" or "default"
    default = { deadtime_s = 0.1, tau_s = 0.1 }
    swing = { deadtime_s = 0.2, rate_limit_per_s = 1.5 }
    [params]                 # values for a class of your own

A model name instead of a table is allowed. Errors are ValueErrors that name the key. Pure Python
(stdlib only).
"""
from __future__ import annotations

import re
import tomllib
from collections.abc import Mapping
from math import isfinite
from pathlib import Path
from typing import Any

from coaria.core.joint_response import DEFAULT_KEY, ActuatorConfig
from coaria.core.machine_io import ActuatorSpec

__all__ = ["VALUES", "actuators_from_argument", "actuators_from_table", "actuators_table"]

VALUES = ("deadtime_s", "tau_s", "rate_limit_per_s")  # of one channel
_KEYS = ("model", "channels", "params")
_PAIR = re.compile(r"\s*([0-9.eE+-]+)\s*,\s*([0-9.eE+-]+)\s*")


def _table(v: Any, where: str) -> Mapping[str, Any]:
    if not isinstance(v, Mapping):
        raise ValueError(f"{where} must be a table (got {v!r})")  # noqa: TRY004 (a file key)
    return v


def _known(table: Mapping[str, Any], valid: tuple[str, ...], where: str) -> None:
    for k in table:
        if k not in valid:
            raise ValueError(f"{where}: unknown key {k!r} (valid: {', '.join(valid)})")


def _plain(v: Any, where: str) -> None:
    """A value of `params` that a record can hold."""
    if isinstance(v, Mapping):
        for k, x in v.items():
            _plain(x, f"{where}.{k}")
    elif isinstance(v, list):
        for x in v:
            _plain(x, where)
    elif not isinstance(v, (str, bool, int, float)) or (isinstance(v, float) and not isfinite(v)):
        raise ValueError(f"{where} must be a string, a boolean, a finite number, a list or a "
                         f"table (got {v!r})")


def _channel(v: Any, where: str) -> ActuatorSpec:
    t = _table(v, where)
    _known(t, VALUES, where)
    for k, x in t.items():
        if isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x):
            raise ValueError(f"{where}.{k} must be a number (got {x!r})")
        if x < 0 or (x == 0 and k == "rate_limit_per_s"):
            raise ValueError(f"{where}.{k} must be {'above' if k == VALUES[2] else 'at least'} 0 "
                             f"(got {x!r})")
    dead, tau, rate = (t.get(k) for k in VALUES)
    kind = "deadtime_lag" if tau or rate else "deadtime" if dead else "identity"
    return ActuatorSpec(kind, float(dead or 0.0), float(tau or 0.0),
                        None if rate is None else float(rate))


def _model(v: Any, base: Path | None, where: str) -> str:
    """A model name; the path of "file.py:Class" is relative to the folder `base`."""
    if not isinstance(v, str) or not v:
        raise ValueError(f"{where} must be a model name (got {v!r})")
    file = v.rpartition(":")[0]
    if base is not None and file.endswith(".py"):
        return str(base / Path(file).expanduser()) + v[len(file):]
    return v


def actuators_from_table(value: Any, where: str = "actuators", base: Path | None = None
                         ) -> ActuatorConfig:
    """The configuration of a table or of a model name. `where`: the key, for the messages;
    `base`: folder that the path of a class of your own is relative to."""
    if isinstance(value, str):
        table: Mapping[str, Any] = {"model": value}
        at = where
    else:
        table, at = _table(value, where), f"{where}.model"
        _known(table, _KEYS, where)
    channels = {str(k): _channel(v, f"{where}.channels.{k}")
                for k, v in _table(table.get("channels", {}), f"{where}.channels").items()}
    params = dict(_table(table.get("params", {}), f"{where}.params"))
    _plain(params, f"{where}.params")
    model = _model(table.get("model", "per_joint"), base, at)
    try:
        return ActuatorConfig(model, channels, params)
    except ValueError as e:
        raise ValueError(f"{where}: {e}") from None


def actuators_table(config: ActuatorConfig) -> dict[str, Any]:
    """The table of a configuration (the inverse of `actuators_from_table`): only what is set."""
    out: dict[str, Any] = {"model": config.model}
    if config.channels:
        out["channels"] = {
            k: {n: v for n in VALUES if (v := getattr(s, n))} for k, s in config.channels.items()}
    if config.params:
        out["params"] = dict(config.params)
    return out


def actuators_from_argument(text: str) -> ActuatorConfig:
    """The value of `--actuators`: "none", "DEADTIME,TAU" in seconds for every channel, or the
    path of a TOML file with the table."""
    if text == "none":
        return ActuatorConfig()
    if m := _PAIR.fullmatch(text):
        try:
            dead, tau = map(float, m.groups())
        except ValueError:
            raise ValueError(f"{text!r}: two numbers are needed (dead time, time constant "
                             "in s)") from None
        return actuators_from_table({"channels": {DEFAULT_KEY: {"deadtime_s": dead,
                                                                "tau_s": tau}}}, "actuators")
    path = Path(text).expanduser()
    if path.suffix != ".toml":
        raise ValueError(f"{text!r}: use none, DEADTIME,TAU (s) or a .toml file")
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8"))
    except OSError as e:
        raise ValueError(f"{text}: cannot read the file: {e.strerror or e}") from None
    except ValueError as e:  # TOMLDecodeError, UnicodeDecodeError
        raise ValueError(f"{text}: not a valid TOML file: {e}") from None
    return actuators_from_table(data, text, path.absolute().parent)
