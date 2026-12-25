"""Simulator configuration files (TOML, `configs/sim/`): reading, checks and precedence.

`scripts/simulate.py FILE` starts the run script that belongs to the layout and the machines of
the file (`script_for`) and hands the file over with `--config FILE`. The four run scripts parse
their options with `parse_with_config`. The order is: default of the script < file < typed
argument. An omitted key is an argument that was not given, so the scripts keep their defaults
and derived values; this module does not repeat them.

`KEYS` is the one table of the file keys: value type, option of the scripts and the scripts that
have it. The allowed values of a key come from the option itself, without the old names. An option
without a key can be given in the list `args` of the file. Paths in a file are relative to the
file.

Every error is one line with the file and the key (`ConfigError`; the entry points print it and
exit with status 2). Importing this module needs the standard library only. Machine packages and
names that are not built in load NumPy.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
import tomllib
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, NoReturn

from coaria.cli_compat import _reset, canonical_argv
from coaria.core.naming import RENDER_QUALITY_LEGACY, RENDERER_QUALITIES
from coaria.machines.package import PackageError, add_machine_file, packages
from coaria.robots import registry

__all__ = ["FORMAT", "KEYS", "LAYOUTS", "MATERIALS", "ConfigError", "Key", "SimFile",
           "add_config_options", "fail", "file_errors", "parse_with_config", "read", "script_for"]

FORMAT = "coaria.sim/0.1"
LAYOUTS = ("single_machine", "truck_loading", "fleet")
# names of coaria.terrain.heightfield.MATERIALS (a copy, readable without NumPy)
MATERIALS = ("soil", "crushed_stone", "coarse_rock")

DIG, SITE, TRUCK, FLEET = ("run_dig.py", "run_site.py", "run_truck_loading.py", "run_fleet.py")
ALL = (DIG, SITE, TRUCK, FLEET)
# the fleet scene fixes names and models
FLEET_MACHINES = {"excavator": "cad_backhoe", "loader": "cad_wl", "truck_a": "cad_truck",
                  "truck_b": "cad_truck"}


class ConfigError(ValueError):
    """An error in a configuration file (the message starts with the file)."""


class _Invalid(ValueError):
    """The reason of an error, before the file name is put in front."""


@dataclass(frozen=True)
class Key:
    """One file key. `section` "" = top level, "demo" = the `demo` table of a machine."""
    section: str
    name: str
    type: str  # string | boolean | integer | number | path | paths | names | size
    option: str
    scripts: tuple[str, ...] = ALL
    inverted: bool = False  # the option switches the key off
    minimum: float | None = None  # smallest value; a "number" with minimum 0 must be above it

    @property
    def dest(self) -> str:
        return self.option[2:].replace("-", "_")

    @property
    def label(self) -> str:
        if self.section == "demo":
            return f"machines[].demo.{self.name}"
        return f"{self.section}.{self.name}" if self.section else self.name


KEYS: tuple[Key, ...] = (
    Key("", "machine_files", "paths", "--machine-file", (DIG, SITE, TRUCK)),
    Key("world", "field", "string", "--field"),
    Key("world", "scenery", "boolean", "--no-scenery", inverted=True),
    Key("world", "plant", "string", "--plant", (DIG, TRUCK)),
    Key("world", "material", "string", "--material"),
    Key("demo", "cycles", "integer", "--cycles", (SITE, FLEET), minimum=0),
    Key("demo", "passes", "integer", "--passes", (TRUCK, FLEET), minimum=0),
    Key("method", "motion", "string", "--motion"),
    Key("method", "cell", "number", "--cell", minimum=0),
    Key("method", "grains", "integer", "--grains", minimum=0),
    Key("method", "particles", "path", "--granular-config", (DIG, SITE, FLEET)),
    Key("render", "cameras", "names", "--cameras"),
    Key("render", "resolution", "size", "--res"),
    Key("render", "camera_hz", "integer", "--camera-hz", (DIG, SITE, TRUCK), minimum=1),
    Key("render", "renderer", "string", "--renderer"),
    Key("render", "quality", "string", "--quality"),
    Key("run", "policy", "string", "--policy"),
    Key("run", "seconds", "number", "--seconds", minimum=0.05),
    Key("run", "device", "string", "--device", (DIG, SITE, FLEET)),
)
SECTIONS = ("world", "method", "render", "run")
# keys that are not a plain option of a script
_EXTRA = {"": ("format", "args", "machines", *SECTIONS), "world": ("layout",)}
# options that a particle profile overrides
_PROFILE_OPTIONS = ("granular", "granular_scheme", "granular_spawn", "granular_psize",
                    "granular_grid_density", "particle_budget")
# options that `script_for` reads -> their shortest unique abbreviation in the run scripts
_IN_FULL = {"--machine-file": "--machine-", "--model": "--mod", "--config": "--co"}
_NAME = re.compile(r"[A-Za-z0-9_]+")


@dataclass(frozen=True)
class SimFile:
    """A configuration file after the checks that need no script option."""
    path: str  # as given
    layout: str
    machines: tuple[dict, ...]  # name, model, demo
    values: dict[Key, Any]  # without `demo`
    args: tuple[str, ...]

    def error(self, message: str) -> ConfigError:
        return ConfigError(f"{self.path}: {message}")


# ---------------------------------------------------------------------------------- reading


def _show(v: Any) -> str:
    return json.dumps(v, default=str, ensure_ascii=False)


def _strings(v: Any) -> bool:
    return isinstance(v, list) and all(isinstance(x, str) and x for x in v)


def _value(key: Key, v: Any, label: str, base: Path) -> Any:
    """`v` as the value of the option; _Invalid with the reason if it does not fit."""
    def bad(what: str) -> _Invalid:
        return _Invalid(f"{label} must be {what} (got {_show(v)})")

    def is_int(x: Any) -> bool:
        return isinstance(x, int) and not isinstance(x, bool)

    if key.type == "boolean":
        if not isinstance(v, bool):
            raise bad("true or false")
        return (not v) if key.inverted else v
    if key.type == "integer":
        if not is_int(v):
            raise bad("an integer")
        if v < key.minimum:
            raise bad(f"at least {key.minimum:g}")
        return v
    if key.type == "number":
        if not (is_int(v) or isinstance(v, float)) or not math.isfinite(v):
            raise bad("a number")
        if not key.minimum and v <= 0:
            raise bad("greater than 0")
        if v < key.minimum:
            raise bad(f"at least {key.minimum:g}")
        return float(v)
    if key.type == "size":
        if not (isinstance(v, list) and len(v) == 2 and all(is_int(x) and x > 0 for x in v)):
            raise bad("[width, height] in pixels")
        return f"{v[0]}x{v[1]}"
    if key.type == "names":
        if not _strings(v) or any("," in x for x in v):
            raise bad("a list of names")
        return ",".join(v)
    if key.type == "paths":
        if not _strings(v):
            raise bad("a list of paths")
        return [str(base / x) for x in v]
    if not isinstance(v, str) or not v:
        raise bad("a path" if key.type == "path" else "a string")
    return str(base / v) if key.type == "path" else v


def _known(section: str) -> dict[str, Key]:
    return {k.name: k for k in KEYS if k.section == section}


def _check_names(table: dict, valid: Sequence[str], where: str) -> None:
    for name in table:
        if name not in valid:
            raise _Invalid(f"unknown key {name!r} {where} (valid: {', '.join(sorted(valid))})")


def _machine(i: int, m: Any, base: Path) -> dict:
    where = f"machines[{i}]"
    if not isinstance(m, dict):
        raise _Invalid("machines must be written as [[machines]] tables")
    _check_names(m, ("name", "model", "demo"), f"in {where}")
    for name in ("name", "model"):
        if name not in m:
            raise _Invalid(f"{where}.{name} is required")
        if not isinstance(m[name], str) or not m[name]:
            raise _Invalid(f"{where}.{name} must be a string (got {_show(m[name])})")
    if not _NAME.fullmatch(m["name"]):
        raise _Invalid(f"{where}.name must have only letters, digits and _ "
                       f"(got {_show(m['name'])})")
    demo = m.get("demo", {})
    if not isinstance(demo, dict):
        raise _Invalid(f"{where}.demo must be a table (got {_show(demo)})")
    keys = _known("demo")
    _check_names(demo, tuple(keys), f"in {where}.demo")
    return {"name": m["name"], "model": m["model"],
            "demo": {keys[k]: _value(keys[k], v, f"{where}.demo.{k}", base)
                     for k, v in demo.items()}}


def _parse(path: str, data: dict) -> SimFile:
    base = Path(path).absolute().parent
    if "format" not in data:
        raise _Invalid(f'format is required (format = "{FORMAT}")')
    if data["format"] != FORMAT:
        got = data["format"]
        raise _Invalid(f"format {repr(got) if isinstance(got, str) else _show(got)} is not "
                       f"supported (supported: {FORMAT})")
    values: dict[Key, Any] = {}
    for section in ("", *SECTIONS):
        table = data.get(section, {}) if section else data
        if not isinstance(table, dict):
            raise _Invalid(f"{section} must be a table ([{section}])")
        keys = _known(section)
        _check_names(table, (*keys, *_EXTRA.get(section, ())),
                     f"in [{section}]" if section else "at the top level")
        for name, v in table.items():
            if name in keys:
                values[keys[name]] = _value(keys[name], v, keys[name].label, base)
    layout = data.get("world", {}).get("layout")
    if layout is None:
        raise _Invalid(f"world.layout is required ({', '.join(LAYOUTS)})")
    if layout not in LAYOUTS:
        raise _Invalid(f"world.layout = {_show(layout)}: choose from {', '.join(LAYOUTS)}")
    raw = data.get("machines")
    if raw is None or raw == []:
        raise _Invalid("machines: at least one [[machines]] table is required")
    if not isinstance(raw, list):
        raise _Invalid("machines must be written as [[machines]] tables")
    machines = tuple(_machine(i, m, base) for i, m in enumerate(raw))
    names = [m["name"] for m in machines]
    for n in names:
        if names.count(n) > 1:
            raise _Invalid(f"machines: name {n!r} is used twice")
    args = data.get("args", [])
    if not isinstance(args, list):
        raise _Invalid(f"args must be a list of strings (got {_show(args)})")
    for i, a in enumerate(args):
        if not isinstance(a, str):
            raise _Invalid(f"args[{i}] must be a string (got {_show(a)})")
    return SimFile(path, layout, machines, values, tuple(args))


def read(path: str) -> SimFile:
    """Read a file and check keys, types and ranges. ConfigError with the file and the key."""
    path = str(path)
    try:
        with open(path, "rb") as f:
            data = tomllib.load(f)
    except OSError as e:
        raise ConfigError(f"{path}: cannot read the file: {e.strerror or e}") from e
    except ValueError as e:  # TOMLDecodeError, UnicodeDecodeError
        raise ConfigError(f"{path}: not a valid TOML file: {e}") from e
    try:
        return _parse(path, data)
    except ValueError as e:
        raise ConfigError(f"{path}: {e}") from e


# -------------------------------------------------------------------------- layout and script


def _kind(name: str) -> str | None:
    """Kind of a machine. The wheel-loader registry comes last: it also has the wheel loaders
    of the local manifest, which are not in the machine registry."""
    kind = registry.machine_kind(name)
    if kind is None:
        try:
            from coaria.robots.wheel_loader import MODELS
        except ImportError:  # no NumPy
            return None
        kind = registry.WHEEL_LOADER if name in MODELS else None
    return kind


def _kind_or_error(name: str, where: str) -> str:
    kind = _kind(name)
    if kind is None:
        pkgs = [n for n in registry.list_machines(packages=True)
                if n not in registry.BUILTIN_MACHINES]
        raise _Invalid(f"{where} {name!r}: unknown machine (built in: "
                       f"{', '.join(registry.BUILTIN_MACHINES)}; packages: "
                       f"{', '.join(pkgs) or 'none'})")
    return kind


def _count(kinds: Sequence[str]) -> str:
    return ", ".join(f"{kinds.count(k)} {k.replace('_', ' ')}{'s' * (kinds.count(k) > 1)}"
                     for k in dict.fromkeys(kinds))


def _resolve(sim: SimFile, machine: str | None, truck: str | None
             ) -> tuple[str, dict[str, str]]:
    """(script, machine options {dest: model}) with the typed --machine / --truck applied.
    Also checks that the script uses every key of the file."""
    kinds = [_kind_or_error(m["model"], f"machines[{i}].model")
             for i, m in enumerate(sim.machines)]
    model = sim.machines[0]["model"]
    remedy = ""
    if sim.layout == "single_machine":
        if len(kinds) != 1:
            raise _Invalid(f"layout single_machine needs one machine (got: {_count(kinds)})")
        if machine is not None:
            model, kinds = machine, [_kind_or_error(machine, "--machine")]
            remedy = "; remove it from the file"
        script = DIG if kinds[0] == registry.WHEEL_LOADER else SITE
        models = {"machine": model}
        where = f"for {model} in layout single_machine"
    else:
        script = TRUCK if sim.layout == "truck_loading" else FLEET
        models = {}
        where = f"in layout {sim.layout}"
    if sim.layout == "truck_loading":
        if sorted(kinds) != sorted((registry.WHEEL_LOADER, registry.DUMP_TRUCK)):
            raise _Invalid("layout truck_loading needs one wheel loader and one dump truck "
                           f"(got: {_count(kinds)})")
        for dest, kind, typed in (("machine", registry.WHEEL_LOADER, machine),
                                  ("truck", registry.DUMP_TRUCK, truck)):
            if typed is not None and _kind_or_error(typed, f"--{dest}") != kind:
                raise _Invalid(f"layout truck_loading: --{dest} {typed!r} is not a "
                               f"{kind.replace('_', ' ')}")
            models[dest] = typed or sim.machines[kinds.index(kind)]["model"]
    if sim.layout == "fleet":
        got = {m["name"]: m["model"] for m in sim.machines}
        if got != FLEET_MACHINES:
            def text(d: dict) -> str:
                return ", ".join(f"{k} = {v}" for k, v in d.items())
            raise _Invalid(f"layout fleet needs the machines {text(FLEET_MACHINES)} "
                           f"(got: {text(got)})")
    for key in sim.values:
        if script not in key.scripts:
            raise _Invalid(f"{key.label} is not used {where}{remedy}")
    user = {"cycles": registry.EXCAVATOR, "passes": registry.WHEEL_LOADER}
    for i, (m, kind) in enumerate(zip(sim.machines, kinds, strict=True)):
        for key in m["demo"]:
            if script not in key.scripts or user[key.name] != kind:
                shown = model if sim.layout == "single_machine" else m["model"]
                raise _Invalid(f"machines[{i}].demo.{key.name} is not used for {shown} in "
                               f"layout {sim.layout}{remedy}")
    return script, models


def _register(sim: SimFile, typed: Sequence[str]) -> None:
    """Register the machine packages of the file, then the typed ones."""
    files = next((v for k, v in sim.values.items() if k.name == "machine_files"), [])
    for where, paths in (("machine_files", files), ("--machine-file", typed)):
        for i, p in enumerate(paths):
            try:
                add_machine_file(p)
            except (PackageError, OSError) as e:
                label = where if where.startswith("--") else f"{where}[{i}]"
                raise _Invalid(f"{label}: {e}") from e
    packages()  # a broken $COARIA_MACHINE_PATH is an error here, not a missing machine


def _open(path: str, machine: str | None, truck: str | None, machine_files: Sequence[str]
          ) -> tuple[SimFile, str, dict[str, str]]:
    sim = read(path)
    try:
        _register(sim, machine_files)
        script, models = _resolve(sim, machine, truck)
    except ValueError as e:  # PackageError is one
        raise sim.error(str(e)) from e
    return sim, script, models


def script_for(path: str, argv: Sequence[str]) -> tuple[str, list[str]]:
    """(run script, its arguments) for a file and the typed arguments after it. Machine packages
    are registered in this process (`$COARIA_MACHINE_PATH`)."""
    ap = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    ap.add_argument("--machine")
    ap.add_argument("--model")  # the old spelling
    ap.add_argument("--truck")
    ap.add_argument("--machine-file", action="append", default=[])
    ap.add_argument("--config")
    for flag in (a.partition("=")[0] for a in argv):
        for option, shortest in _IN_FULL.items():
            if flag != option and flag.startswith(shortest) and option.startswith(flag):
                raise ConfigError(f"{path}: {flag}: write the option in full ({option})")
    known, _ = ap.parse_known_args(list(argv))
    if known.config is not None:
        raise ConfigError(f"{path}: --config cannot be combined with a file")
    if known.machine is not None and known.model is not None:
        raise ConfigError(f"{path}: --machine and its old name --model given; use --machine only")
    machine = known.model if known.machine is None else known.machine
    _, script, _ = _open(path, machine, known.truck, known.machine_file)
    rest = list(argv)
    if script == SITE:  # run_site.py has no old spelling of --machine
        new = canonical_argv(rest, {"--model": ("--machine", None)})
        if new != rest:
            print("warning: --model is deprecated, use --machine", file=sys.stderr)
        rest = new
    return script, ["--config", path, *rest]


# --------------------------------------------------------------------------------- precedence


def add_config_options(ap: argparse.ArgumentParser) -> None:
    """`--config FILE` (used by scripts/simulate.py)."""
    ap.add_argument("--config", default="", metavar="FILE", help=argparse.SUPPRESS)


def _add_scenery(ap: argparse.ArgumentParser) -> None:
    """`--scenery`, which overrides `scenery = false` of the file. Only with a file: without one
    it has no use and would make abbreviations such as `--s` ambiguous."""
    ap.add_argument("--scenery", dest="no_scenery", action="store_false",
                    default=argparse.SUPPRESS,
                    help="draw the scenery (default; overrides scenery = false of the file)")


def _given(ap: argparse.ArgumentParser, argv: Sequence[str]) -> dict[str, Any]:
    """Only the options that are in `argv` (dest -> value): a parse without any default."""
    actions = [(a, a.default) for a in ap._actions]
    defaults, ap._defaults = ap._defaults, {}
    try:
        for a, _ in actions:
            a.default = argparse.SUPPRESS
        return dict(vars(ap.parse_args(list(argv))))
    finally:
        ap._defaults = defaults
        for a, d in actions:
            a.default = d


def _file_args(ap: argparse.ArgumentParser, sim: SimFile) -> dict[str, Any]:
    """The values of the list `args` of the file."""
    def error(message: str):
        raise _Invalid(f"args: {message}")

    for a in sim.args:
        if a.startswith("-h") or (len(a) > 2 and "--help".startswith(a)):
            error(f"{a} is not allowed in a file")
    ap.error = error
    try:
        given = _given(ap, sim.args)
    finally:
        del ap.error
    olds = [a for a in ap._actions if getattr(a, "_coaria_used", False)
            and (getattr(a, "_coaria_old_of", None) or a._coaria_old_values)]
    _reset(ap)
    if olds:
        pair = getattr(olds[0], "_coaria_old_of", None)
        error(f"{pair[1]} is an old name, use {pair[2]}" if pair
              else f"old value of {olds[0].option_strings[0]}")
    labels = {k.dest: (k.option, k.label) for k in KEYS}
    labels["no_scenery"] = ("--scenery / --no-scenery", "world.scenery")
    labels |= {d: (f"--{d}", "machines[].model") for d in ("machine", "truck")}
    for dest in given:
        if dest in labels:
            error("{} has its own key, use {}".format(*labels[dest]))
        if dest in ("out", "tag", "config"):
            error(f"--{dest} cannot be set in a file")
    return given


def _choices(ap: argparse.ArgumentParser, key: Key) -> tuple[str, ...]:
    """Allowed values of the option without its old names (() = any)."""
    action = next(a for a in ap._actions if key.option in a.option_strings)
    old = set(getattr(action, "_coaria_value_map", None) or {})
    if hasattr(action, "_coaria_render"):
        old |= set(RENDER_QUALITY_LEGACY)
    if action.choices is None:
        return MATERIALS if key.dest == "material" else ()
    return tuple(c for c in action.choices if c not in old)


def _drop_render_conflict(sim: SimFile, values: dict[str, Any], typed: dict[str, Any]) -> None:
    """A typed --renderer or --quality that excludes the file's other value drops that value."""
    renderer, quality = typed.get("renderer"), typed.get("quality")
    implied, look = RENDER_QUALITY_LEGACY.get(quality, (None, quality))
    drop = used = None
    if renderer and not quality and "quality" in values:
        if values["quality"] not in RENDERER_QUALITIES[renderer]:
            drop, used = "quality", f"--renderer {renderer}"
    elif quality and not renderer and "renderer" in values:
        have = values["renderer"]
        if implied not in (None, have) or look not in RENDERER_QUALITIES[have]:
            drop, used = "renderer", f"--quality {quality}"
    if drop:
        print(f"{sim.path}: render.{drop} = {_show(values.pop(drop))} is not used with {used}",
              file=sys.stderr)


def _file_values(ap: argparse.ArgumentParser, script: str, path: str, typed: dict[str, Any]
                 ) -> dict[str, Any]:
    """The defaults that the file sets (dest -> value)."""
    sim, needed, models = _open(path, typed.get("machine"), typed.get("truck"),
                                typed.get("machine_file", []))
    try:
        if needed != script:
            raise _Invalid(f"this file starts {needed}, not {script} (start it with "
                           "scripts/simulate.py)")
        items = [(k, v, k.label) for k, v in sim.values.items()]
        items += [(k, v, f"machines[{i}].demo.{k.name}")
                  for i, m in enumerate(sim.machines) for k, v in m["demo"].items()]
        values: dict[str, Any] = {}
        for key, v, label in items:
            choices = _choices(ap, key)
            if choices and v not in choices:
                raise _Invalid(f"{label} = {_show(v)}: choose from {', '.join(choices)}")
            values[key.dest] = v
        r, q = values.get("renderer"), values.get("quality")
        if r and q and q not in RENDERER_QUALITIES[r]:
            raise _Invalid(f"render.quality = {_show(q)} cannot be combined with "
                           f"render.renderer = {_show(r)} (choose from "
                           f"{', '.join(RENDERER_QUALITIES[r])})")
        _drop_render_conflict(sim, values, typed)
        material = typed.get("material", MATERIALS[0])
        if material not in MATERIALS:
            raise _Invalid(f"--material {material!r}: choose from {', '.join(MATERIALS)}")
        extra = _file_args(ap, sim)
        if "granular_config" in values:
            profile = (None if "granular_config" in typed
                       else _load_profile(values["granular_config"]))
            for dest in _PROFILE_OPTIONS:
                if dest == "particle_budget" and not (profile and profile.budget):
                    continue  # a profile without a budget keeps the option
                opt = "--" + dest.replace("_", "-")
                if dest in extra:
                    raise _Invalid(f"args: {opt} is overridden by method.particles; remove "
                                   "one of them")
                if dest in typed and "granular_config" not in typed:
                    raise _Invalid(f"{opt} is overridden by method.particles; add "
                                   '--granular-config "" to drop the profile')
    except ValueError as e:
        raise sim.error(str(e)) from e
    return {**extra, **values, **models}


def _load_profile(path: str) -> Any:
    from coaria.terrain.granular_profile import load_profile
    try:
        return load_profile(path)
    except Exception as e:  # any fault of the profile file, also of the YAML parser
        reason = " ".join(str(e).split())
        raise _Invalid(f"method.particles: {reason}" + (
            "" if path in reason else f" ({path})")) from e


def parse_with_config(ap: argparse.ArgumentParser, script: str,
                      argv: Sequence[str] | None = None) -> argparse.Namespace:
    """`ap.parse_args(argv)` of the run script `script`, with the values of `--config FILE` under
    the typed options. Without `--config` it is `ap.parse_args(argv)`. The caller goes on as after
    `parse_args` (`check_renamed`, ...)."""
    argv = sys.argv[1:] if argv is None else list(argv)
    if any(a.partition("=")[0] == "--config" for a in argv):
        _add_scenery(ap)
    ns = ap.parse_args(argv)
    if not ns.config:
        return ns
    _reset(ap)  # the record of old spellings: only the last parse counts
    typed = _given(ap, argv)
    _reset(ap)
    try:
        values = _file_values(ap, script, ns.config, typed)
    except ConfigError as e:
        fail(e)
    ap.set_defaults(**values)
    return ap.parse_args(argv)


# ------------------------------------------------------------------------------------- errors


def fail(error: object) -> NoReturn:
    """Print one error line and exit with status 2."""
    print(error, file=sys.stderr)
    raise SystemExit(2)


class file_errors:
    """`with file_errors(args):` around code that checks the settings or builds the scene. With
    `--config`, a conflict found there ends the script with one line that has the file name.
    Without it, the exception goes on as before. `label` is put in front of the reason."""

    def __init__(self, args: argparse.Namespace, label: str = "") -> None:
        self.config, self.label = args.config, label

    def __enter__(self) -> None:
        pass

    def __exit__(self, kind: object, error: BaseException | None, tb: object) -> None:
        # GenesisException (an Exception): by name, this module does not import Genesis
        if not self.config or not (isinstance(error, (ValueError, RuntimeError))
                                   or type(error).__name__ == "GenesisException"):
            return
        # simulate.py hands over "--config FILE" and then the typed arguments
        typed = " (with the typed arguments)" if len(sys.argv) > 3 else ""
        reason = " ".join(str(error).split()) or type(error).__name__
        fail(f"{self.config}{typed}: {self.label}{reason}")
