"""Python objects named in a setting: "package.module:Name" or "path/to/file.py:Name".

Pure Python (stdlib only).
"""
from __future__ import annotations

import hashlib
import importlib
import importlib.util
import sys
from pathlib import Path
from typing import Any

__all__ = ["attribute_of_file", "load_attribute"]


def attribute_of_file(path: str, attr: str, what: str = "plugin") -> Any:
    """`attr` of a Python file, imported once under a name of its own. what: for the message of
    a missing file and in the module name."""
    p = Path(path).expanduser().resolve()
    if not p.is_file():
        raise ValueError(f"{what} file {p} not found")
    name = f"coaria_{what.replace(' ', '_')}_{hashlib.sha1(str(p).encode()).hexdigest()[:10]}"
    mod = sys.modules.get(name)
    if mod is None:
        spec = importlib.util.spec_from_file_location(name, p)
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        try:
            spec.loader.exec_module(mod)
        except Exception:
            del sys.modules[name]
            raise
    return getattr(mod, attr)


def load_attribute(spec: str, what: str = "plugin") -> Any:
    """The object of "package.module:Name" or "path/to/file.py:Name"."""
    mod, _, attr = spec.rpartition(":")
    if mod.endswith(".py"):
        return attribute_of_file(mod, attr, what)
    return getattr(importlib.import_module(mod), attr)
