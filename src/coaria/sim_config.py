"""Simulator configuration files (TOML, `configs/sim/`): reading, checks and precedence.

`scripts/simulate.py FILE` starts the run script that belongs to the layout and the machines of
the file (`script_for`) and hands the file over with `--config FILE`. The run scripts parse
their options with `parse_with_config`. The order is: default of the script < file < typed
argument. An omitted key is an argument that was not given, so the scripts keep their defaults
and derived values; this module does not repeat them.

The ROS bridge (`python3 -m coaria.adapters.ros2.bridge --config FILE`) takes the same files with
the same order (`parse_with_config` with `BRIDGE`): the machine that receives the commands gives
`--model` and its name the topic namespace `--machine`, and the layout gives the scenario. The
bridge of a scene with several machines (`coaria.adapters.ros2.scene_bridge`, `SCENE_BRIDGE`)
takes the files with layout free.

`KEYS` is the one table of the file keys: value type, option of the scripts, the scripts that
have it and option of the bridge. The allowed values of a key come from the option itself,
without the old names. An option without a key can be given in the list `args` of the file. Paths
in a file are relative to the file.

`save_config` writes `config.toml` into the output folder of a run: what the file and the typed
arguments set, in the same format, so the run can be started again from it.

Every error is one line with the file and the key (`ConfigError`; the entry points print it and
exit with status 2). Importing this module needs the standard library only. Machine packages and
names that are not built in load NumPy.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
import tomllib
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, NoReturn

from coaria.cli_compat import _reset, canonical_argv, firm_soil_values, keep_short_options
from coaria.core.actuator_table import actuators_from_table, actuators_table
from coaria.core.naming import (
    MOTION_MODELS,
    PILE_SOILS,
    RENDER_QUALITY_LEGACY,
    RENDERER_QUALITIES,
    check_ground_grip,
    check_resistance,
)
from coaria.machines.package import PackageError, add_machine_file, find, packages
from coaria.robots import registry

__all__ = ["BRIDGE", "CONFIG_NAME", "FORMAT", "KEYS", "LAYOUTS", "MATERIALS", "SCENE_BRIDGE",
           "ConfigError", "Key", "SimFile", "add_config_options", "check_method", "fail",
           "file_errors", "is_setting_error", "not_in_bridge", "not_in_scene_bridge",
           "parse_with_config", "read", "save_config", "script_for"]

FORMAT = "coaria.sim/0.1"
CONFIG_NAME = "config.toml"  # the file that every run writes into its output folder
LAYOUTS = ("single_machine", "truck_loading", "fleet", "free")
# names of coaria.terrain.heightfield.MATERIALS (a copy, readable without NumPy)
MATERIALS = ("soil", "crushed_stone", "coarse_rock")

DIG, SITE, TRUCK, FLEET = ("run_dig.py", "run_site.py", "run_truck_loading.py", "run_fleet.py")
SCENE = "run_scene.py"  # layout free
DEMOS = (DIG, SITE, TRUCK, FLEET)
ALL = (*DEMOS, SCENE)
BRIDGE = "bridge"  # the ROS bridge, as the `script` of `parse_with_config`
SCENE_BRIDGE = "scene_bridge"  # the ROS bridge of a scene with several machines (layout free)
SKIPPED, REFUSED = "skipped", "refused"  # `Key.bridge` of a key without an option of the bridge
# the fleet scene fixes names and models
FLEET_MACHINES = {"excavator": "cad_backhoe", "loader": "cad_wl", "truck_a": "cad_truck",
                  "truck_b": "cad_truck"}
# kind of the machine that a `demo` key belongs to
_DEMO_KINDS = {"cycles": registry.EXCAVATOR, "passes": registry.WHEEL_LOADER}


def _demo_used(name: str, kind: str, pit_cut: bool) -> bool:
    """Whether a machine of this kind uses the `demo` key. pit_cut: `dig_area` and `pit_entry` are
    set; a bulldozer then cuts one layer per cycle."""
    return kind == _DEMO_KINDS[name] or name == "cycles" and pit_cut and kind == registry.DOZER


# machine names in a written file when no input file gives them
_MACHINE_NAMES = {registry.WHEEL_LOADER: "wheel_loader", registry.EXCAVATOR: "backhoe",
                  registry.DOZER: "dozer", registry.DUMP_TRUCK: "truck"}


class ConfigError(ValueError):
    """An error in a configuration file (the message starts with the file)."""


class _Invalid(ValueError):
    """The reason of an error, before the file name is put in front."""


def _dest(option: str) -> str:
    return option[2:].replace("-", "_")


@dataclass(frozen=True)
class Key:
    """One file key. `section` "" = top level, "demo" = the `demo` table of a machine."""
    section: str
    name: str
    type: str  # string | boolean | integer | number | path | paths | names | size | area
    option: str
    scripts: tuple[str, ...] = ALL
    inverted: bool = False  # the option switches the key off
    minimum: float | None = None  # smallest value; a "number" with minimum 0 must be above it
    zero: bool = False  # a "number" with minimum 0 may be 0
    bridge: str = ""  # option of the ROS bridge ("" = `option`), SKIPPED or REFUSED

    @property
    def dest(self) -> str:
        return _dest(self.option)

    @property
    def label(self) -> str:
        if self.section == "demo":
            return f"machines[].demo.{self.name}"
        return f"{self.section}.{self.name}" if self.section else self.name


KEYS: tuple[Key, ...] = (
    Key("", "machine_files", "paths", "--machine-file", (DIG, SITE, TRUCK, SCENE)),
    Key("world", "field", "string", "--field"),
    Key("world", "scenery", "boolean", "--no-scenery", inverted=True),
    Key("world", "plant", "string", "--plant", (DIG, TRUCK)),
    Key("world", "material", "string", "--material"),
    Key("world", "dig_area", "area", "--dig-area", (SITE, SCENE)),
    Key("world", "dig_ramp", "number", "--dig-ramp", (SITE, SCENE), minimum=0, bridge=REFUSED),
    Key("demo", "cycles", "integer", "--cycles", (SITE, FLEET), minimum=0, bridge=SKIPPED),
    Key("demo", "passes", "integer", "--passes", (TRUCK, FLEET), minimum=0, bridge=SKIPPED),
    Key("method", "motion", "string", "--motion"),
    Key("method", "resistance", "string", "--resistance"),
    Key("method", "relaxation", "string", "--relaxation"),
    Key("method", "pile_soil", "string", "--pile-soil"),
    Key("method", "ground_soil", "string", "--ground-soil", (SITE, SCENE)),
    Key("method", "ground_grip", "string", "--ground-grip"),
    Key("method", "pit_entry", "boolean", "--pit-entry", (SITE, SCENE), bridge=REFUSED),
    Key("method", "track_support", "string", "--track-support", (SITE, SCENE), bridge=REFUSED),
    Key("method", "swell", "number", "--swell", minimum=1),
    Key("method", "firm_cohesion", "number", "--firm-cohesion", minimum=0, zero=True),
    Key("method", "firm_angle", "number", "--firm-angle", minimum=0),
    Key("method", "cell", "number", "--cell", minimum=0),
    Key("method", "grains", "integer", "--grains", minimum=0),
    Key("method", "particles", "path", "--granular-config", (DIG, SITE, FLEET), bridge=REFUSED),
    Key("render", "cameras", "names", "--cameras"),
    Key("render", "resolution", "size", "--res", bridge="--camera-res"),
    Key("render", "camera_hz", "integer", "--camera-hz", (DIG, SITE, TRUCK, SCENE),
        minimum=1),
    Key("render", "renderer", "string", "--renderer"),
    Key("render", "quality", "string", "--quality", bridge="--render-quality"),
    Key("lidar", "hz", "integer", "--lidar-hz", (SCENE,), minimum=1),
    Key("lidar", "pattern", "string", "--lidar-pattern", (SCENE,)),
    Key("lidar", "fields", "string", "--lidar-fields", (SCENE,)),
    Key("lidar", "objects", "string", "--lidar-objects", (SCENE,)),
    Key("run", "policy", "string", "--policy", bridge=SKIPPED),
    Key("run", "seconds", "number", "--seconds", minimum=0.05, bridge=SKIPPED),
    Key("run", "device", "string", "--device", (DIG, SITE, FLEET)),
)
SECTIONS = ("world", "method", "render", "lidar", "run")
# keys that are not a plain option of a script
_EXTRA = {"": ("format", "args", "machines", *SECTIONS), "world": ("layout",)}
# keys of layout free: numbers by name, with the smallest value (None: any; it is excluded for a
# required one) and the default of run_scene.py (None: required)
_POSE = {"x": (None, None), "y": (None, None), "yaw_deg": (None, 0.0)}
_PILE = {"x": (None, None), "y": (None, None), "radius": (0, None), "height": (0, None),
         "top_radius": (0.0, 0.0), "length": (0.0, 0.0)}
_TERRAIN = ("terrain_origin", "terrain_size")
# options that a particle profile overrides
_PROFILE_OPTIONS = ("granular", "granular_scheme", "granular_spawn", "granular_psize",
                    "granular_grid_density", "particle_budget")
# options that `script_for` reads -> their shortest unique abbreviation in the run scripts
_IN_FULL = {"--machine-file": "--machine-", "--model": "--mod", "--config": "--co"}
_NAME = re.compile(r"[A-Za-z0-9_]+")
_BARE = re.compile(r"[A-Za-z0-9_-]+")  # a TOML key without quotes


@dataclass(frozen=True)
class SimFile:
    """A configuration file after the checks that need no script option."""
    path: str  # as given
    layout: str
    # name, model, demo and, if set, actuators (ActuatorConfig); layout free: also pose and, if
    # set, motion, lidars, sensor_suite, joint_converter
    machines: tuple[dict, ...]
    values: dict[Key, Any]  # without `demo`
    args: tuple[str, ...]
    sha256: str = ""  # of the bytes that were read
    scene: dict[str, Any] = field(default_factory=dict)  # layout free: piles, terrain_*

    def get(self, label: str) -> Any:
        """The value of a key (for example "method.motion"), None if the file does not set it."""
        return next((v for k, v in self.values.items() if k.label == label), None)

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
        if not key.minimum and v <= 0 and not key.zero:
            raise bad("greater than 0")
        if v < key.minimum:
            raise bad(f"at least {key.minimum:g}")
        return float(v)
    if key.type == "size":
        if not (isinstance(v, list) and len(v) == 2 and all(is_int(x) and x > 0 for x in v)):
            raise bad("[width, height] in pixels")
        return f"{v[0]}x{v[1]}"
    if key.type == "area":
        if not (isinstance(v, list) and len(v) == 5 and all(map(_finite, v)) and min(v[2:]) > 0):
            raise bad("[x, y, length, width, depth] in m, the last three greater than 0")
        return [float(x) for x in v]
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


def _finite(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _numbers(table: Any, spec: dict, where: str) -> dict[str, float]:
    """The numbers of a table (`_POSE`, `_PILE`) that are set."""
    if not isinstance(table, dict):
        raise _Invalid(f"{where} must be a table (got {_show(table)})")
    out = {}
    for name, (least, default) in spec.items():
        if name not in table:
            if default is None:
                raise _Invalid(f"{where}.{name} is required")
            continue
        v = table[name]
        if not _finite(v):
            raise _Invalid(f"{where}.{name} must be a number (got {_show(v)})")
        if least is not None and (v < least or (v == 0 and default is None)):
            raise _Invalid(f"{where}.{name} must be "
                           f"{'greater than' if default is None else 'at least'} 0 "
                           f"(got {_show(v)})")
        out[name] = float(v)
    return out


def _unique(names: list[str], where: str) -> None:
    for n in names:
        if names.count(n) > 1:
            raise _Invalid(f"{where}: name {n!r} is used twice")


def _scene(data: dict) -> dict[str, Any]:
    """Piles and terrain area of layout free (only what the file sets)."""
    out: dict[str, Any] = {}
    for name in _TERRAIN:
        if name not in data["world"]:
            continue
        v = data["world"][name]
        size = name == "terrain_size"
        if not (isinstance(v, list) and len(v) == 2 and all(map(_finite, v))
                and not (size and min(v) <= 0)):
            raise _Invalid(f"world.{name} must be {'[length x, length y]' if size else '[x, y]'}"
                           f" in m (got {_show(v)})")
        out[name] = [float(x) for x in v]
    piles = data.get("piles", [])
    if not isinstance(piles, list) or not all(isinstance(p, dict) for p in piles):
        raise _Invalid("piles must be written as [[piles]] tables")
    for i, p in enumerate(piles):
        where = f"piles[{i}]"
        _check_names(p, ("name", "soil", *_PILE), f"in {where}")
        name = p.get("name")
        if not isinstance(name, str) or not _NAME.fullmatch(name):
            raise _Invalid(f"{where}.name must have only letters, digits and _ "
                           f"(got {_show(name)})" if "name" in p else f"{where}.name is required")
        pile = {"name": name, **_numbers(p, _PILE, where)}
        if "soil" in p:
            if p["soil"] not in PILE_SOILS:
                raise _Invalid(f"{where}.soil = {_show(p['soil'])}: choose from "
                               f"{', '.join(PILE_SOILS)}")
            pile["soil"] = p["soil"]
        out.setdefault("piles", []).append(pile)
    _unique([p["name"] for p in out.get("piles", [])], "piles")
    return out


def _machine(i: int, m: Any, base: Path, free: bool) -> dict:
    where = f"machines[{i}]"
    if not isinstance(m, dict):
        raise _Invalid("machines must be written as [[machines]] tables")
    _check_names(m, ("name", "model", "actuators", *(("pose", "motion", "lidars", "sensor_suite",
                                         "joint_converter") if free else ("demo",))),
                 f"in {where}")
    for name in ("name", "model"):
        if name not in m:
            raise _Invalid(f"{where}.{name} is required")
        if not isinstance(m[name], str) or not m[name]:
            raise _Invalid(f"{where}.{name} must be a string (got {_show(m[name])})")
    if not _NAME.fullmatch(m["name"]):
        raise _Invalid(f"{where}.name must have only letters, digits and _ "
                       f"(got {_show(m['name'])})")
    own = ({"actuators": actuators_from_table(m["actuators"], f"{where}.actuators", base)}
           if "actuators" in m else {})
    if free:
        if "pose" not in m:
            raise _Invalid(f"{where}.pose is required")
        if isinstance(m["pose"], dict):
            _check_names(m["pose"], tuple(_POSE), f"in {where}.pose")
        out = {"name": m["name"], "model": m["model"], "demo": {}, **own,
               "pose": _numbers(m["pose"], _POSE, f"{where}.pose")}
        if "motion" in m:
            if m["motion"] not in MOTION_MODELS:
                raise _Invalid(f"{where}.motion = {_show(m['motion'])}: choose from "
                               f"{', '.join(MOTION_MODELS)}")
            out["motion"] = m["motion"]
        if "lidars" in m:
            if not _strings(m["lidars"]):
                raise _Invalid(f"{where}.lidars must be a list of names (got {_show(m['lidars'])})")
            out["lidars"] = m["lidars"]
        if "sensor_suite" in m:
            v = m["sensor_suite"]
            if not isinstance(v, str) or not v:
                raise _Invalid(f"{where}.sensor_suite must be a string (got {_show(v)})")
            out["sensor_suite"] = str(base / v) if Path(v).suffix in (".yaml", ".yml") else v
        if "joint_converter" in m:
            v = m["joint_converter"]
            if not isinstance(v, str) or not v:
                raise _Invalid(f"{where}.joint_converter must be a string (got {_show(v)})")
            file = v.rpartition(":")[0]
            out["joint_converter"] = str(base / file) + v[len(file):] if file.endswith(".py") else v
        return out
    demo = m.get("demo", {})
    if not isinstance(demo, dict):
        raise _Invalid(f"{where}.demo must be a table (got {_show(demo)})")
    keys = _known("demo")
    _check_names(demo, tuple(keys), f"in {where}.demo")
    return {"name": m["name"], "model": m["model"], **own,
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
    world = data.get("world", {})
    free = isinstance(world, dict) and world.get("layout") == "free"
    extra = {**_EXTRA, **({"": (*_EXTRA[""], "piles"), "world": (*_EXTRA["world"], *_TERRAIN)}
                          if free else {})}
    values: dict[Key, Any] = {}
    for section in ("", *SECTIONS):
        table = data.get(section, {}) if section else data
        if not isinstance(table, dict):
            raise _Invalid(f"{section} must be a table ([{section}])")
        keys = _known(section)
        _check_names(table, (*keys, *extra.get(section, ())),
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
    machines = tuple(_machine(i, m, base, free) for i, m in enumerate(raw))
    _unique([m["name"] for m in machines], "machines")
    args = data.get("args", [])
    if not isinstance(args, list):
        raise _Invalid(f"args must be a list of strings (got {_show(args)})")
    for i, a in enumerate(args):
        if not isinstance(a, str):
            raise _Invalid(f"args[{i}] must be a string (got {_show(a)})")
    return SimFile(path, layout, machines, values, tuple(args),
                   scene=_scene(data) if free else {})


def read(path: str) -> SimFile:
    """Read a file and check keys, types and ranges. ConfigError with the file and the key."""
    path = str(path)
    try:
        raw = Path(path).read_bytes()
        data = tomllib.loads(raw.decode("utf-8"))
    except OSError as e:
        raise ConfigError(f"{path}: cannot read the file: {e.strerror or e}") from e
    except ValueError as e:  # TOMLDecodeError, UnicodeDecodeError
        raise ConfigError(f"{path}: not a valid TOML file: {e}") from e
    try:
        return replace(_parse(path, data), sha256=hashlib.sha256(raw).hexdigest())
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


def _resolve(sim: SimFile, machine: str | None, truck: str | None,
             bridge: bool = False) -> tuple[str, dict[str, Any]]:
    """(script, machine options {dest: model}; layout free: the machines, piles and terrain
    area) with the typed machine (`--machine`, for the ROS
    bridge `--model`) and --truck applied. Also checks that the script uses every key of the
    file. The bridge skips `demo`, so there a typed machine does not have to fit it."""
    machine_option = "--model" if bridge else "--machine"
    check_demo = True
    kinds = [_kind_or_error(m["model"], f"machines[{i}].model")
             for i, m in enumerate(sim.machines)]
    model = sim.machines[0]["model"]
    remedy = ""
    if sim.layout == "single_machine":
        if len(kinds) != 1:
            raise _Invalid(f"layout single_machine needs one machine (got: {_count(kinds)})")
        if machine is not None:
            model, kinds = machine, [_kind_or_error(machine, machine_option)]
            remedy = "; remove it from the file"
            check_demo = not bridge
        script = DIG if kinds[0] == registry.WHEEL_LOADER else SITE
        models = {"machine": model}
        where = f"for {model} in layout single_machine"
    else:
        script = {"truck_loading": TRUCK, "fleet": FLEET, "free": SCENE}[sim.layout]
        models = {}
        where = f"in layout {sim.layout}"
    if sim.layout == "truck_loading":
        if sorted(kinds) != sorted((registry.WHEEL_LOADER, registry.DUMP_TRUCK)):
            raise _Invalid("layout truck_loading needs one wheel loader and one dump truck "
                           f"(got: {_count(kinds)})")
        for dest, option, kind, typed in (
                ("machine", machine_option, registry.WHEEL_LOADER, machine),
                ("truck", "--truck", registry.DUMP_TRUCK, truck)):
            if typed is not None and _kind_or_error(typed, option) != kind:
                raise _Invalid(f"layout truck_loading: {option} {typed!r} is not a "
                               f"{kind.replace('_', ' ')}")
            models[dest] = typed or sim.machines[kinds.index(kind)]["model"]
    if sim.layout == "fleet":
        got = {m["name"]: m["model"] for m in sim.machines}
        if got != FLEET_MACHINES:
            def text(d: dict) -> str:
                return ", ".join(f"{k} = {v}" for k, v in d.items())
            raise _Invalid(f"layout fleet needs the machines {text(FLEET_MACHINES)} "
                           f"(got: {text(got)})")
    if sim.layout == "free":
        for option, typed in ((machine_option, machine), ("--truck", truck)):
            if typed is not None:
                raise _Invalid(f"{option} is not used in layout free; its machines come from "
                               "the file")
        models = {"machines": [{k: v for k, v in m.items() if k != "demo"} for m in sim.machines],
                  **sim.scene}
    else:
        given = {m["name"]: m["actuators"] for m in sim.machines if "actuators" in m}
        for i, (m, kind) in enumerate(zip(sim.machines, kinds, strict=True)):
            if script == TRUCK and kind == registry.DUMP_TRUCK and m["name"] in given:
                raise _Invalid(f"machines[{i}].actuators is not used: the truck stands still in "
                               "layout truck_loading")
        if given:  # one machine takes commands, except in the fleet
            models["actuators"] = given if script == FLEET else next(iter(given.values()))
    for key in sim.values:
        if script not in key.scripts:
            raise _Invalid(f"{key.label} is not used {where}{remedy}")
    set_ = {k.name for k, v in sim.values.items() if v}
    pit_cut = script == SITE and {"dig_area", "pit_entry"} <= set_
    for i, (m, kind) in enumerate(zip(sim.machines, kinds, strict=True)):
        for key in m["demo"] if check_demo else ():
            if script not in key.scripts or not _demo_used(key.name, kind, pit_cut):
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


def _open(path: str, machine: str | None, truck: str | None, machine_files: Sequence[str],
          bridge: bool = False) -> tuple[SimFile, str, dict[str, str]]:
    sim = read(path)
    try:
        _register(sim, machine_files)
        script, models = _resolve(sim, machine, truck, bridge)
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
    # abbreviations of the bridge's --scenario that --scenery would make ambiguous
    options = ap._option_string_actions
    if "--scenario" in options:
        for short in ("--sc", "--sce", "--scen"):
            options.setdefault(short, options["--scenario"])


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
    labels["actuators"] = ("--actuators", "machines[].actuators")
    labels["no_scenery"] = ("--scenery / --no-scenery", "world.scenery")
    labels |= {d: (f"--{d}", "machines[].model") for d in ("machine", "truck")}
    for dest in given:
        if dest in labels:
            error("{} has its own key, use {}".format(*labels[dest]))
        if dest in ("out", "tag", "config"):
            error(f"--{dest} cannot be set in a file")
    return given


def _choices(ap: argparse.ArgumentParser, option: str) -> tuple[str, ...]:
    """Allowed values of the option without its old names (() = any)."""
    action = next(a for a in ap._actions if option in a.option_strings)
    old = set(getattr(action, "_coaria_value_map", None) or {})
    if hasattr(action, "_coaria_render"):
        old |= set(RENDER_QUALITY_LEGACY)
    if action.choices is None:
        return MATERIALS if option == "--material" else ()
    return tuple(c for c in action.choices if c not in old)


def _drop_render_conflict(sim: SimFile, values: dict[str, Any], typed: dict[str, Any],
                          option: str) -> None:
    """A typed --renderer or quality (`option`) that excludes the file's other value drops that
    value."""
    dest = _dest(option)
    renderer, quality = typed.get("renderer"), typed.get(dest)
    implied, look = RENDER_QUALITY_LEGACY.get(quality, (None, quality))
    drop = used = None
    if renderer and not quality and dest in values:
        if values[dest] not in RENDERER_QUALITIES[renderer]:
            drop, used = dest, f"--renderer {renderer}"
    elif quality and not renderer and "renderer" in values:
        have = values["renderer"]
        if implied not in (None, have) or look not in RENDERER_QUALITIES[have]:
            drop, used = "renderer", f"{option} {quality}"
    if drop:
        label = "render.quality" if drop == dest else "render.renderer"
        print(f"{sim.path}: {label} = {_show(values.pop(drop))} is not used with {used}",
              file=sys.stderr)


def _key_values(ap: argparse.ArgumentParser, sim: SimFile, typed: dict[str, Any],
                bridge: bool = False) -> dict[str, Any]:
    """The values of the file keys (dest -> value) for the options of a run script or of the ROS
    bridge, with the checks that need the options."""
    items = [(k, v, k.label) for k, v in sim.values.items()]
    items += [(k, v, f"machines[{i}].demo.{k.name}")
              for i, m in enumerate(sim.machines) for k, v in m["demo"].items()]
    values: dict[str, Any] = {}
    for key, v, label in items:
        option = (key.bridge if bridge else "") or key.option
        if option == REFUSED:
            raise _Invalid(f"{label} cannot be used with the ROS bridge; remove it from the file")
        if option == SKIPPED:
            continue
        choices = _choices(ap, option)
        if choices and v not in choices:
            raise _Invalid(f"{label} = {_show(v)}: choose from {', '.join(choices)}")
        values[_dest(option)] = v
    quality = "--render-quality" if bridge else "--quality"
    r, q = values.get("renderer"), values.get(_dest(quality))
    if r and q and q not in RENDERER_QUALITIES[r]:
        raise _Invalid(f"render.quality = {_show(q)} cannot be combined with "
                       f"render.renderer = {_show(r)} (choose from "
                       f"{', '.join(RENDERER_QUALITIES[r])})")
    _drop_render_conflict(sim, values, typed, quality)
    now = {**values, **typed}
    loose = [o for o, k in (("--pile-soil", "pile_soil"), ("--ground-soil", "ground_soil"))
             if typed.get(k) == "loose"]
    soils = [now.get("pile_soil"), *(p.get("soil") for p in sim.scene.get("piles", ())),
             (now.get("ground_soil") or "firm") if now.get("dig_area") is not None else None]
    if loose and "firm" not in soils:
        for name in ("swell", "firm_cohesion", "firm_angle"):
            if name in values:
                print(f"{sim.path}: method.{name} = {_show(values.pop(name))} is not used with "
                      f"{loose[-1]} loose", file=sys.stderr)
    material = typed.get("material", MATERIALS[0])
    if material not in MATERIALS:
        raise _Invalid(f"--material {material!r}: choose from {', '.join(MATERIALS)}")
    return values


def _bridge_values(ap: argparse.ArgumentParser, path: str, typed: dict[str, Any]
                   ) -> tuple[SimFile, dict[str, Any]]:
    """`_file_values` for the ROS bridge. Its --model is the machine and its --machine the topic
    namespace. `apply_material` tells it that the material was set, for the machines that
    otherwise keep the material of their scene."""
    sim, script, models = _open(path, typed.get("model"), typed.get("truck"),
                                typed.get("machine_file", []), bridge=True)
    try:
        if script == SCENE:
            raise _Invalid("layout free cannot be used with the ROS bridge of one machine; start "
                           "the scene bridge: python3 -m coaria.adapters.ros2.scene_bridge "
                           f"--config {path}")
        if script == FLEET:
            raise _Invalid(f"layout {sim.layout} cannot be used with the ROS bridge (one machine "
                           "per bridge)")
        values = _key_values(ap, sim, typed, bridge=True)
        host = 0  # the machine that receives the commands
        if script == TRUCK:
            kinds = [_kind(m["model"]) for m in sim.machines]
            host = kinds.index(registry.WHEEL_LOADER)
            values["scenario"] = "truck_loading"
            if typed.get("scenario", "truck_loading") == "truck_loading":
                values["truck"] = models["truck"]
            else:
                print(f"{path}: machines[{1 - host}] ({sim.machines[1 - host]['name']}) is not "
                      f"used with --scenario {typed['scenario']}", file=sys.stderr)
        name = sim.machines[host]["name"]
        if "machine" not in typed and (name[0].isdigit() or not name.strip("_")):
            raise _Invalid(f"machines[{host}].name {name!r} cannot be a ROS namespace (it must "
                           "start with a letter); type another one with --machine")
        values |= {"model": models["machine"], "machine": name}
        if "actuators" in models:
            values["actuators"] = models["actuators"]
        if "material" in values or "material" in typed:
            values["apply_material"] = True
    except ValueError as e:
        raise sim.error(str(e)) from e
    return sim, values


def not_in_bridge(sim: SimFile) -> list[str]:
    """What the file sets for the built-in demo and the run scripts only (skipped by the
    bridge)."""
    out = [k.label for k in sim.values if k.bridge == SKIPPED]
    out += [f"machines[{i}].demo.{k.name}" for i, m in enumerate(sim.machines)
            for k in m["demo"] if k.bridge == SKIPPED]
    return out + ([f"args {_show(list(sim.args))}"] if sim.args else [])


def _on_machines(cameras: str) -> tuple[str, str]:
    """(cameras on a machine, the other ones) of a comma list."""
    names = [c for c in cameras.split(",") if c]
    return tuple(",".join(c for c in names if c.startswith("ego_") == own)
                 for own in (True, False))


def _in_scene_bridge(key: Key, draws: bool) -> bool:
    """Whether the scene bridge uses the key: it runs no built-in demo and draws (`draws`) only
    for cameras on the machines and for the viewer."""
    return (key.section in ("", "method", "lidar") or key.name in ("material", "dig_area")
            or (draws and key.section in ("world", "render")))


def not_in_scene_bridge(sim: SimFile, draws: bool) -> list[str]:
    """What the file sets for scripts/run_scene.py only (skipped by the scene bridge). `draws`:
    the bridge has cameras or a viewer."""
    out = [k.label for k in sim.values if not _in_scene_bridge(k, draws)]
    other = _on_machines(sim.get("render.cameras") or "")[1]
    if other and draws:
        out.append(f"render.cameras {other}")
    return out + ([f"args {_show(list(sim.args))}"] if sim.args else [])


def _scene_bridge_values(ap: argparse.ArgumentParser, path: str, typed: dict[str, Any]
                         ) -> tuple[SimFile, dict[str, Any]]:
    """`_file_values` for the scene bridge."""
    sim, script, models = _open(path, None, None, typed.get("machine_file", []))
    try:
        if script != SCENE:
            raise _Invalid(f"the scene bridge needs layout free (got: {sim.layout}); the bridge "
                           "of one machine is coaria.adapters.ros2.bridge")
        own = _on_machines(sim.get("render.cameras") or "")[0]
        draws = bool(typed.get("cameras", own) or typed.get("viewer"))
        used = {k: own if k.name == "cameras" else v for k, v in sim.values.items()
                if _in_scene_bridge(k, draws)}
        values = _key_values(ap, replace(sim, values=used), typed, bridge=True)
    except ValueError as e:
        raise sim.error(str(e)) from e
    return sim, {**values, **models}


def _file_values(ap: argparse.ArgumentParser, script: str, path: str, typed: dict[str, Any]
                 ) -> tuple[SimFile, dict[str, Any]]:
    """The file and the defaults that it sets (dest -> value)."""
    if script == BRIDGE:
        return _bridge_values(ap, path, typed)
    if script == SCENE_BRIDGE:
        return _scene_bridge_values(ap, path, typed)
    sim, needed, models = _open(path, typed.get("machine"), typed.get("truck"),
                                typed.get("machine_file", []))
    try:
        if needed != script:
            raise _Invalid(f"this file starts {needed}, not {script} (start it with "
                           "scripts/simulate.py)")
        values = _key_values(ap, sim, typed)
        extra = _file_args(ap, sim)
        if "granular_config" in values:
            profile = (None if "granular_config" in typed
                       else _load_profile(values["granular_config"]))
            for dest in _profile_options(profile):
                opt = "--" + dest.replace("_", "-")
                if dest in extra:
                    raise _Invalid(f"args: {opt} is overridden by method.particles; remove "
                                   "one of them")
                if dest in typed and "granular_config" not in typed:
                    raise _Invalid(f"{opt} is overridden by method.particles; add "
                                   '--granular-config "" to drop the profile')
    except ValueError as e:
        raise sim.error(str(e)) from e
    return sim, {**extra, **values, **models}


def _profile_options(profile: Any) -> list[str]:
    """The options that a particle profile overrides (one without a budget keeps the option)."""
    return [d for d in _PROFILE_OPTIONS
            if d != "particle_budget" or (profile and profile.budget)]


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
    """`ap.parse_args(argv)` of the run script `script` (or `BRIDGE`, `SCENE_BRIDGE`), with the values of
    `--config FILE` under the typed options. Without `--config` it is `ap.parse_args(argv)`. The
    caller goes on as after `parse_args` (`check_renamed`, ...). The parser keeps what was set,
    for `save_config`."""
    argv = sys.argv[1:] if argv is None else list(argv)
    keep_short_options(ap)
    flags = [a.partition("=")[0] for a in argv]
    if any(f.startswith(_IN_FULL["--config"]) and "--config".startswith(f) for f in flags):
        _add_scenery(ap)
    ns = ap.parse_args(argv)
    _reset(ap)  # the record of old spellings: only the last parse counts
    typed = _given(ap, argv)
    if not ns.config:
        ap._coaria_set = (script, None, typed)
        return ns
    _reset(ap)
    try:
        sim, values = _file_values(ap, script, ns.config, typed)
    except ConfigError as e:
        fail(e)
    ap._coaria_set = (script, sim, {**values, **typed})
    ap.set_defaults(**values)
    return ap.parse_args(argv)


def _check_firm_soil(args: argparse.Namespace) -> None:
    from coaria.terrain.firm import scene_firm_soil
    from coaria.terrain.heightfield import MATERIALS as TERRAIN
    if args.material in TERRAIN:  # else the simulator names the choice
        area = getattr(args, "dig_area", None)
        # with an area the scene has no pile
        scene_firm_soil(TERRAIN[args.material], args.pile_soil, (None,), firm_soil_values(args),
                        ground=None if area is None else args.ground_soil or "firm")


def _check_grip(args: argparse.Namespace, fleet: bool) -> None:
    from coaria.terrain.grip import scene_grip
    from coaria.terrain.heightfield import MATERIALS as TERRAIN
    # the dump trucks of the fleet are simulated in both motion models
    check_ground_grip(args.ground_grip, "--ground-grip", "dynamic" if fleet else args.motion)
    if args.material in TERRAIN:
        scene_grip(TERRAIN[args.material], args.ground_grip)


def check_dig_area_options(args: argparse.Namespace) -> None:
    """ValueError if --dig-area, --pit-entry or --dig-ramp does not fit, or for --ground-soil
    without an area."""
    from coaria.terrain.dig_area import check_dig_area, check_pit_entry
    area = check_dig_area(getattr(args, "dig_area", None))
    check_pit_entry(area, getattr(args, "pit_entry", False), getattr(args, "dig_ramp", None),
                    getattr(args, "track_support", "surface"),
                    getattr(args, "ground_soil", None) or "firm")
    if area is not None:
        return
    if getattr(args, "ground_soil", None) is not None:
        raise ValueError("--ground-soil: there is no --dig-area")


def check_method(ap: argparse.ArgumentParser, args: argparse.Namespace,
                 machines: Sequence[str] = ()) -> None:
    """End a run script with one error line if --resistance or --ground-grip does not fit
    --motion, or the soil does not fit --material and --dig-area. Call it after `check_renamed`. `machines`: the models
    with a tool, default that of --machine."""
    try:
        with file_errors(args):
            for m in machines or (args.machine,):
                check_resistance(args.resistance, args.motion, "--resistance", m)
            check_dig_area_options(args)
            _check_firm_soil(args)
            _check_grip(args, bool(machines))
    except ValueError as e:
        ap.error(str(e))


# ----------------------------------------------------------------------------------- writing


def _toml_value(v: Any) -> str:
    if isinstance(v, str):  # JSON escapes are TOML escapes, but JSON leaves DEL as it is
        return json.dumps(v, ensure_ascii=False).replace("\x7f", "\\u007f")
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, list):
        return "[" + ", ".join(map(_toml_value, v)) + "]"
    if isinstance(v, dict):  # inline table
        return "{ " + ", ".join(f"{k if _BARE.fullmatch(k) else _toml_value(k)} = {_toml_value(x)}"
                                for k, x in v.items()) + " }"
    return repr(v)


def _toml(data: dict[str, Any]) -> str:
    """TOML text of the settings: top-level keys, sections, [[machines]] and [[piles]]."""
    def lines(table: dict) -> list[str]:
        return [f"{k} = {_toml_value(v)}" for k, v in table.items()]

    lists = ("machines", "piles")
    out = lines({k: v for k, v in data.items() if k not in (*SECTIONS, *lists)})
    for name, v in data.items():
        if name in SECTIONS:
            out += ["", f"[{name}]", *lines(v)]
        elif name in lists:
            for m in v:
                out += ["", f"[[{name}]]", *lines(m)]
    return "\n".join(out) + "\n"


def _absolute(path: str) -> str:
    """Absolute path without links in its folder. The file name stays: the suffix has a meaning."""
    p = Path(path)
    return str(p.parent.resolve() / p.name)


def _file_form(key: Key, v: Any) -> Any:
    """The value of an option as it is written in a file (the inverse of `_value`)."""
    if key.type == "boolean":
        return (not v) if key.inverted else v
    if key.type == "names":
        return [x for x in v.split(",") if x]
    if key.type == "size":
        return [int(x) for x in v.split("x")]
    return _absolute(v) if key.type == "path" else v


def _tokens(ap: argparse.ArgumentParser, dest: str, v: Any) -> list[str]:
    """The arguments that give the option `dest` the value `v`, in its current spelling."""
    action = next(a for a in ap._actions
                  if a.dest == dest and getattr(a, "_coaria_old_of", None) is None)
    option = action.option_strings[0]
    if action.nargs == 0:
        return [option]
    v = v if isinstance(v, str) else repr(v)
    return [f"{option}={v}"] if v.startswith("-") else [option, v]


def _run_machines(script: str, sim: SimFile | None, args: argparse.Namespace) -> list[dict]:
    """Name and model of the machines of a run. Names come from the input file if there is one."""
    if script == FLEET:
        return [{"name": n, "model": m} for n, m in FLEET_MACHINES.items()]
    if script == SCENE:
        return [dict(m) for m in args.machines]
    models = [args.machine] + ([args.truck] if script == TRUCK else [])
    if sim is None:
        names = [_MACHINE_NAMES.get(_kind(m), "machine") for m in models]
        if script != TRUCK and registry.builtin_kind(models[0]) is None and find(models[0]):
            names = models  # a machine package: its own name
    elif script == TRUCK:
        of_kind = {_kind(m): m for m in models}
        names = [m["name"] for m in sim.machines]
        models = [of_kind[_kind(m["model"])] for m in sim.machines]
    else:
        names = [sim.machines[0]["name"]]
    return [{"name": n, "model": m} for n, m in zip(names, models, strict=True)]


def _actuators_of(m: dict, script: str, given: Any) -> Any:
    """The `ActuatorConfig` that a run set for the machine `m`, None if it set none. `given`: the
    value of `--actuators` or, in the fleet, also the table of the file by machine name."""
    if given is None:
        return m.get("actuators")
    if isinstance(given, dict):
        return given.get(m["name"])
    if script == TRUCK and _kind(m["model"]) == registry.DUMP_TRUCK:
        return None
    return given


def _left_out(reason: object) -> None:
    print(f"{CONFIG_NAME}: {reason}; it is left out", file=sys.stderr)


def _settings(ap: argparse.ArgumentParser, args: argparse.Namespace) -> dict[str, Any]:
    """The content of `config.toml`: what the file and the typed arguments set, and always the
    layout, the machines, the material and the motion model."""
    script, sim, given = ap._coaria_set
    given = {**given, "material": args.material}
    if args.motion is not None:  # else every machine of layout free has its own
        given["motion"] = args.motion
    renderer, quality = RENDER_QUALITY_LEGACY.get(given.get("quality"), (None, None))
    if quality:  # an old name; it may also stand for a renderer
        given |= {"quality": quality} | ({"renderer": renderer} if renderer else {})
    for dest in ("cell", "granular_config"):  # 0 and "": as if not given
        if dest in given and not given[dest]:
            del given[dest]
    if "granular_config" in given:
        try:
            path = given["granular_config"]
            if not Path(path).is_file():  # a pipe can be read only once
                raise _Invalid(f"method.particles: {path!r} is not a regular file")
            profile = _load_profile(path)
        except _Invalid as e:
            _left_out(e)
            del given["granular_config"]
        else:
            for dest in _profile_options(profile):
                given.pop(dest, None)
    def usable(what: str, check: Any) -> bool:
        """False, with one printed line, for a value that a file cannot hold."""
        try:
            check()
        except UnicodeEncodeError:
            reason = f"{what} is not valid UTF-8"
        except _Invalid as e:
            reason = str(e)
        else:
            return True
        _left_out(reason)
        return False

    machines = _run_machines(script, sim, args)
    for m in machines:
        config = _actuators_of(m, script, given.get("actuators"))
        m.pop("actuators", None)
        if config is not None:
            table = actuators_table(config)
            if usable("machines[].actuators", lambda t=table: _toml_value(t).encode()):
                m["actuators"] = table
    layout = {TRUCK: "truck_loading", FLEET: "fleet", SCENE: "free"}.get(script, "single_machine")
    data: dict[str, Any] = {"format": FORMAT, "machine_files": [], "args": [],
                            "world": {"layout": layout,
                                      **{k: given[k] for k in _TERRAIN if k in given}},
                            "machines": machines, "piles": given.get("piles", []),
                            **{s: {} for s in SECTIONS if s != "world"}}

    for m in machines:
        if registry.builtin_kind(m["model"]) is None and (pkg := find(m["model"])):
            path = str(pkg.manifest)
            if path not in data["machine_files"] and usable("machine_files", path.encode):
                data["machine_files"].append(path)
    for key in KEYS:
        if key.dest not in given or script not in key.scripts or key.type == "paths":
            continue
        v = _file_form(key, given[key.dest])
        if not usable(key.label, lambda k=key, v=v: (_value(k, v, k.label, Path()),
                                                     _toml_value(v).encode())):
            continue
        if key.section != "demo":
            data[key.section][key.name] = v
            continue
        for m in machines:  # a machine of another kind does not use the option
            if _demo_used(key.name, _kind(m["model"]), script == SITE and bool(
                    given.get("dig_area") and given.get("pit_entry"))):
                m["demo"] = {key.name: v}
    own = {k.dest for k in KEYS} | {"machine", "truck", "out", "tag", "config", "machines",
                                    "piles", "actuators", *_TERRAIN}
    for dest, v in given.items():
        if dest not in own:
            tokens = _tokens(ap, dest, v)
            if usable(tokens[0], " ".join(tokens).encode):
                data["args"] += tokens
    return {k: v for k, v in data.items() if v}


def save_config(ap: argparse.ArgumentParser, args: argparse.Namespace, out: Path
                ) -> dict[str, Any]:
    """Write `config.toml` into the output folder `out` of a run and return the entry `config` of
    its report.json: the input file as it was typed and its sha256, the sha256 of the particle profile (each None
    without one) and the settings that were written. Call it after `parse_with_config` and
    `check_renamed`, before the scene is built. It ends the script if the input file lies in
    `out`: the run would overwrite the results that belong to that file."""
    _, sim, _ = ap._coaria_set
    path = Path(out) / CONFIG_NAME
    if sim:
        source, folder = Path(sim.path), Path(out).resolve()
        if (folder in (source.parent.resolve(), source.resolve().parent)
                or (path.exists() and path.samefile(source))):
            fail(f"{sim.path}: this file is in the output folder {out}, and the run would "
                 "overwrite the results there; choose another folder with --tag or --out")
    settings = _settings(ap, args)
    profile = settings.get("method", {}).get("particles")
    head = ("# Settings of this run. An omitted key was not set.\n"
            "# Repeat: python scripts/simulate.py THIS_FILE --tag NAME   (keys: docs/manual.md)\n")
    if path.is_symlink():  # do not write into the file that it points to
        path.unlink()
    path.write_bytes((head + _toml(settings)).encode("utf-8"))
    return {"file": sim.path if sim else None,
            "sha256": sim.sha256 if sim else None,
            "particles_sha256": (hashlib.sha256(Path(profile).read_bytes()).hexdigest()
                                 if profile else None),
            "settings": settings}


# ------------------------------------------------------------------------------------- errors


def fail(error: object) -> NoReturn:
    """Print one error line and exit with status 2."""
    print(error, file=sys.stderr)
    raise SystemExit(2)


def is_setting_error(error: BaseException | None) -> bool:
    """Whether the simulators raise such an error for settings that do not fit."""
    # GenesisException (an Exception): by name, this module does not import Genesis
    return (isinstance(error, (ValueError, RuntimeError))
            or type(error).__name__ == "GenesisException")


class file_errors:
    """`with file_errors(args):` around code that checks the settings or builds the scene. With
    `--config`, a conflict found there ends the script with one line that has the file name.
    Without it, the exception goes on as before. `label` is put in front of the reason."""

    def __init__(self, args: argparse.Namespace, label: str = "") -> None:
        self.config, self.label = args.config, label

    def __enter__(self) -> None:
        pass

    def __exit__(self, kind: object, error: BaseException | None, tb: object) -> None:
        if not self.config or not is_setting_error(error):
            return
        # simulate.py hands over "--config FILE" and then the typed arguments
        typed = " (with the typed arguments)" if len(sys.argv) > 3 else ""
        reason = " ".join(str(error).split()) or type(error).__name__
        fail(f"{self.config}{typed}: {self.label}{reason}")
