# SPDX-License-Identifier: Apache-2.0
"""Local-only machine descriptions, located through a manifest that never leaves the machine.

Some machine descriptions are kept on a developer's machine only (not redistributable, or not
cleared for publication). Tracked code names none of them and holds none of their numbers: the
names, the files and the numbers COARIA derived for them (wheel radius, spawn height, bucket
outline, dig pose) are all in a gitignored TOML manifest:

- `$COARIA_LOCAL_MODELS` (path of the manifest), or by default
- `configs/local/local_models.toml` (`configs/local/*` is gitignored).

See `configs/local_models.example.toml`. One table per model; the table name must start with
`local_` (`PREFIX`) and is the model name::

    [local_<name>]
    dir = "assets/local/<model folder>"  # absolute, or relative to the repository root
    xacro = "urdf/<file>.urdf.xacro"     # file keys are relative to `dir`
    bucket_mesh = "mesh/<file>.stl"
    wheel_radius_m = 0.5                  # numbers: see `PARAM_KEYS` (WheelLoaderParams)
    ...

Every entry is a wheel loader (`kind = "wheel_loader"`, the default and the only kind) and is
private: the bridges refuse it unless the opt-in of `coaria.private_models` is in force
(`private = false` is an error). An entry counts only if it has the keys of `FILE_KEYS` and the
required keys of `PARAM_KEYS` and its `dir` exists (`local_model`, `available`). A broken entry
(or invalid TOML) is dropped there with a warning, so it never takes the public models down.
Tables whose name does not start with `local_` (for example those of site machines removed
from the tree) are ignored with a one-time warning that names the table of the user's file.
`package://` URIs in a description are resolved without naming the package
(`resolve_package_uris`).

Pure Python (stdlib `tomllib`), no simulator / ROS / NumPy imports.
"""
from __future__ import annotations

import math
import os
import re
import tomllib
import warnings
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path

ENV_VAR = "COARIA_LOCAL_MODELS"
REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MANIFEST = REPO_ROOT / "configs" / "local" / "local_models.toml"

# every model name of the manifest starts with this prefix; such names are private
PREFIX = "local_"
_NAME = re.compile(r"local_[a-z0-9_]+")
KINDS = ("wheel_loader",)
# file keys every entry needs (relative to dir)
FILE_KEYS = ("xacro", "bucket_mesh")
# numeric keys of a local wheel loader: key -> (number of values, 0 for a scalar; required;
# default). Units are in the key name.
PARAM_KEYS: dict[str, tuple[int, bool, object]] = {
    "wheel_radius_m": (0, True, None),
    "spawn_height_m": (0, True, None),
    "bucket_mesh_offset_m": (3, False, (0.0, 0.0, 0.0)),
    "bucket_edge_xz_m": (2, True, None),
    "bucket_lip_xz_m": (2, True, None),
    "bucket_x_min_m": (0, False, 0.04),
    "dig_boom_rad": (0, True, None),
    "edge_x0_m": (0, True, None),
}
_META_KEYS = ("dir", "private", "kind", "note")
DEFAULT_NOTE = "local wheel loader (local only)"
_EXAMPLE = "(see configs/local_models.example.toml)"


@dataclass(frozen=True)
class WheelLoaderParams:
    """The numbers of a local wheel loader (manifest keys in brackets). Derived from the local
    meshes (provisional; not manufacturer data)."""

    wheel_radius: float                       # [wheel_radius_m] m
    spawn_height: float                       # [spawn_height_m] base link z at spawn, m
    bucket_edge_xz: tuple[float, float]       # [bucket_edge_xz_m] cutting edge, bucket frame, m
    bucket_lip_xz: tuple[float, float]        # [bucket_lip_xz_m] top lip, bucket frame, m
    dig_boom: float                           # [dig_boom_rad] boom angle of the dig pose, rad
    edge_x0: float                            # [edge_x0_m] cutting edge x at the start pose, m
    bucket_mesh_offset: tuple[float, float, float] = (0.0, 0.0, 0.0)  # [bucket_mesh_offset_m]
    bucket_x_min: float = 0.04                # [bucket_x_min_m] envelope x >= this, m
    note: str = DEFAULT_NOTE                  # [note]


_PACKAGE_URI = re.compile(r"package://([^/\"'<>\s]+)/([^\"'<>\s]*)")


@dataclass(frozen=True)
class LocalModel:
    """One manifest entry. `files` maps a key (xacro, bucket_mesh, ...) to a path relative to
    `dir`; `params` holds the numbers (None only for an entry built by hand)."""

    name: str
    dir: Path
    files: Mapping[str, str] = field(default_factory=dict)
    params: WheelLoaderParams | None = None
    kind: str = "wheel_loader"
    private: bool = True  # every manifest entry is private (kept for the API)

    def available(self) -> bool:
        return self.dir.is_dir()

    def path(self, key: str) -> Path:
        if key not in self.files:
            raise KeyError(f"local model {self.name!r}: key {key!r} is missing in the manifest "
                           f"(has {sorted(self.files)})")
        return self.dir / self.files[key]

    def has(self, key: str) -> bool:
        return key in self.files

    def resolve_package_uris(self, text: str) -> str:
        return resolve_package_uris(text, self.dir)


def resolve_package_uris(text: str, root: Path) -> str:
    """Rewrite every `package://<p>/<rest>` to `root/<rest>` if that exists, else to
    `root/<p>/<rest>` if that exists, else to `root/<rest>`. Covers both the
    `package://<own package>/meshes/x` and the `package://meshes/x` styles without naming the
    package."""
    root = Path(root)

    def sub(m: re.Match) -> str:
        pkg, rest = m.group(1), m.group(2)
        direct = root / rest
        if not direct.exists() and (root / pkg / rest).exists():
            return str(root / pkg / rest)
        return str(direct)

    return _PACKAGE_URI.sub(sub, text)


def manifest_path(env: Mapping[str, str] | None = None) -> Path:
    env = os.environ if env is None else env
    p = env.get(ENV_VAR)
    return Path(p).expanduser() if p else DEFAULT_MANIFEST


def is_local_name(name: str) -> bool:
    """True for a valid manifest table name (`local_` + lower-case letters, digits, `_`)."""
    return _NAME.fullmatch(name) is not None


def _number(src: Path, name: str, key: str, v: object) -> float:
    if isinstance(v, bool) or not isinstance(v, int | float) or not math.isfinite(v):
        raise ValueError(f"{src}: [{name}] {key} must be a finite number (got {v!r}) {_EXAMPLE}")
    return float(v)


def _params(name: str, table: dict, src: Path) -> WheelLoaderParams:
    vals: dict[str, object] = {}
    missing = []
    for key, (n, required, default) in PARAM_KEYS.items():
        if key not in table:
            if required:
                missing.append(key)
            vals[key] = default
            continue
        v = table[key]
        if n == 0:
            vals[key] = _number(src, name, key, v)
        else:
            if not isinstance(v, list) or len(v) != n:
                raise ValueError(f"{src}: [{name}] {key} must be a list of {n} numbers "
                                 f"(got {v!r}) {_EXAMPLE}")
            vals[key] = tuple(_number(src, name, key, x) for x in v)
    if missing:
        raise ValueError(f"{src}: [{name}] needs {', '.join(missing)} {_EXAMPLE}")
    for key in ("wheel_radius_m", "spawn_height_m", "edge_x0_m"):
        if not vals[key] > 0:
            raise ValueError(f"{src}: [{name}] {key} must be > 0 (got {vals[key]!r}) {_EXAMPLE}")
    if not 0.0 <= vals["dig_boom_rad"] < math.pi / 2:
        raise ValueError(f"{src}: [{name}] dig_boom_rad must be in [0, pi/2) "
                         f"(got {vals['dig_boom_rad']!r}) {_EXAMPLE}")
    note = table.get("note", DEFAULT_NOTE)
    if not isinstance(note, str):
        raise ValueError(f"{src}: [{name}] note must be a string")  # noqa: TRY004
    return WheelLoaderParams(
        wheel_radius=vals["wheel_radius_m"], spawn_height=vals["spawn_height_m"],
        bucket_edge_xz=vals["bucket_edge_xz_m"], bucket_lip_xz=vals["bucket_lip_xz_m"],
        dig_boom=vals["dig_boom_rad"], edge_x0=vals["edge_x0_m"],
        bucket_mesh_offset=vals["bucket_mesh_offset_m"], bucket_x_min=vals["bucket_x_min_m"],
        note=note)


def _entry(name: str, table: object, src: Path) -> LocalModel:
    if not isinstance(table, dict):
        raise ValueError(f"{src}: [{name}] must be a table")  # noqa: TRY004 (manifest error)
    if not isinstance(table.get("dir"), str) or not table["dir"]:
        raise ValueError(f"{src}: [{name}] needs dir = \"<directory>\"")
    private = table.get("private", True)
    if not isinstance(private, bool):
        raise ValueError(f"{src}: [{name}] private must be true or false")  # noqa: TRY004
    if not private:
        raise ValueError(f"{src}: [{name}] private = false is not supported: every local "
                         "model is private (remove the key or set it to true)")
    kind = table.get("kind", "wheel_loader")
    if kind not in KINDS:
        raise ValueError(f"{src}: [{name}] kind must be \"wheel_loader\" (got {kind!r}; "
                         "no other kind of local model is supported)")
    files = {}
    for k, v in table.items():
        if k in _META_KEYS or k in PARAM_KEYS:
            continue
        if not isinstance(v, str) or not v:
            raise ValueError(f"{src}: [{name}] {k} must be a non-empty path string")
        if Path(v).is_absolute():
            raise ValueError(f"{src}: [{name}] {k} must be relative to dir")
        files[k] = v
    missing = [k for k in FILE_KEYS if k not in files]
    if missing:
        raise ValueError(f"{src}: [{name}] needs {', '.join(missing)} {_EXAMPLE}")
    params = _params(name, table, src)
    d = Path(table["dir"]).expanduser()
    return LocalModel(name, d if d.is_absolute() else REPO_ROOT / d, files, params, kind)


def load_manifest(path: Path | None = None,
                  env: Mapping[str, str] | None = None,
                  strict: bool = True) -> dict[str, LocalModel]:
    """All entries of the manifest (`path`, else `manifest_path(env)`); {} if there is no
    manifest. Entries whose directory is missing are included (see `local_model`). Tables
    whose name is not a local model name are ignored with a warning (once per file and name
    per process), in strict mode too.

    strict=True raises ValueError on any manifest error. strict=False (used by `local_model`,
    `available` and `coaria.private_models`) warns and drops the broken entry (or, for invalid
    TOML, every entry), so a broken local entry never breaks the public models."""
    src = Path(path) if path is not None else manifest_path(env)
    if not src.is_file():
        return {}
    try:
        data = tomllib.loads(src.read_text(encoding="utf-8"))
    except tomllib.TOMLDecodeError as e:
        if strict:
            raise ValueError(f"{src}: invalid TOML ({e})") from e
        _warn(f"{src}: invalid TOML ({e}); local models ignored")
        return {}
    ignored = [n for n in data if not is_local_name(n) and (str(src), n) not in _WARNED_IGNORED]
    if ignored:
        _WARNED_IGNORED.update((str(src), n) for n in ignored)
        _warn(f"{src}: {', '.join(f'[{n}]' for n in ignored)} ignored: not a local model "
              f"(table names must start with {PREFIX!r} and use a-z, 0-9, _; tables of site "
              "machines removed from the tree are no longer supported)")
    out = {}
    for name, table in data.items():
        if not is_local_name(name):
            continue
        try:
            out[name] = _entry(name, table, src)
        except ValueError as e:
            if strict:
                raise
            _warn(f"{e}; entry ignored")
    return out


_WARNED_IGNORED: set[tuple[str, str]] = set()


def _warn(msg: str) -> None:
    warnings.warn(f"local model manifest: {msg}", RuntimeWarning, stacklevel=3)


def local_model(name: str, env: Mapping[str, str] | None = None) -> LocalModel | None:
    """The entry of `name` if the manifest lists it and its directory exists, else None."""
    m = load_manifest(env=env, strict=False).get(name)
    return m if m is not None and m.available() else None


def available(name: str, env: Mapping[str, str] | None = None) -> bool:
    return local_model(name, env) is not None


def local_names(env: Mapping[str, str] | None = None) -> list[str]:
    """Sorted names of the manifest entries whose directory exists."""
    return sorted(n for n, m in load_manifest(env=env, strict=False).items() if m.available())


__all__ = ["DEFAULT_MANIFEST", "ENV_VAR", "FILE_KEYS", "KINDS", "PARAM_KEYS", "PREFIX",
           "LocalModel", "WheelLoaderParams", "available", "is_local_name", "load_manifest",
           "local_model", "local_names", "manifest_path", "resolve_package_uris"]
