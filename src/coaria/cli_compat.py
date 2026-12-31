"""Deprecated CLI spellings that keep working (argparse only, no heavy imports).

A renamed option is registered with `add_renamed_option(parser, new, old, value_map)`: the new
spelling is the documented one; the old one is hidden from --help, writes the same dest and
maps old values. After parsing, `check_renamed(parser, ns)` rejects giving both spellings and
prints one deprecation line per old spelling used.

`RENAMED_FLAGS` lists every renamed flag (old -> (new, value_map)); a flag that keeps its name
but renames values has itself as key. `SCRIPT_RENAMED_FLAGS` adds flags renamed in one script
only (script file name -> its own table; the same flag of another script, e.g. the ROS bridge's
`--model`, keeps its spelling). `canonical_argv` rewrites an argument list to the new spelling,
so scripts/demo_manifest.py can compare recorded runs with the manifest regardless of the
spelling the run used; pass `script_renamed_flags(script)` as its table for a script's argv.

Render settings: `add_render_options` registers `--renderer` and `--quality` (or the
bridge's `--render-quality`); `check_renamed` then resolves them to the canonical pair
(`coaria.core.naming.normalize_render`): old values photo / raytrace map with a deprecation line
("raytrace" also sets --renderer raytracer), an unset quality becomes the renderer's default and
the ray tracer with fast / balanced is a usage error. `canonical_argv` expands `--quality
raytrace` to `--renderer raytracer --quality camera` (`RENAMED_VALUE_EXPANSIONS`).

Limits: a required renamed option is enforced by `check_renamed` (argparse cannot require "one
of two spellings"), so callers must call it after every parse; `canonical_argv` maps only the
first value after a flag (enough for the single-value flags renamed so far).
"""
from __future__ import annotations

import argparse
import sys
from collections.abc import Mapping, Sequence
from typing import Any

from coaria.core.actuator_table import actuators_from_argument
from coaria.core.joint_response import ActuatorConfig
from coaria.core.naming import (
    DIGGING_RESISTANCES,
    GROUND_GRIPS,
    PILE_SOILS,
    RELAXATIONS,
    RENDER_QUALITIES,
    RENDER_QUALITY_LEGACY,
    RENDERER_QUALITIES,
    RENDERERS,
    normalize_render,
)

__all__ = [
    "RENAMED_FLAGS",
    "RENAMED_VALUE_EXPANSIONS",
    "SCRIPT_RENAMED_FLAGS",
    "add_dig_area_options",
    "add_firm_soil_options",
    "add_ground_grip_option",
    "add_pit_entry_options",
    "add_relaxation_option",
    "add_renamed_option",
    "add_render_options",
    "add_resistance_option",
    "camera_resolution",
    "canonical_argv",
    "check_renamed",
    "firm_soil_values",
    "keep_short_options",
    "old_spelling_used",
    "script_renamed_flags",
]

# old flag -> (new flag, {old value: new value} or None). Filled by the rename steps.
RENAMED_FLAGS: dict[str, tuple[str, dict | None]] = {
    # S3: rigid grain pool, rock -> grain
    "--rocks": ("--grains", None),
    "--show-parked-rocks": ("--show-parked-grains", None),
    # S4: motion model, --dynamics {kinematic,physical} -> --motion {kinematic,dynamic}
    "--dynamics": ("--motion", {"physical": "dynamic"}),
    # machines as peers: the ROS bridge's --site-motion (site machines only) became --motion
    # (every machine); --site-dynamics was the S4 old spelling of --site-motion. Both map
    # straight to --motion (canonical_argv is single pass)
    "--site-dynamics": ("--motion", {"physical": "dynamic"}),
    "--site-motion": ("--motion", {"physical": "dynamic"}),
    # S6: ROS bridge render mode value async -> auto (same flag; run_* --render is not renamed)
    "--render-mode": ("--render-mode", {"async": "auto"}),
    # render presets split into --renderer and --quality; photo -> camera (same flag),
    # raytrace -> --renderer raytracer --quality camera (RENAMED_VALUE_EXPANSIONS)
    "--quality": ("--quality", {"photo": "camera"}),
    "--render-quality": ("--render-quality", {"photo": "camera"}),
}

# (flag, old value) -> the new tokens that replace "flag old-value" in `canonical_argv` (a value
# that became two settings)
RENAMED_VALUE_EXPANSIONS: dict[tuple[str, str], tuple[str, ...]] = {
    ("--quality", "raytrace"): ("--renderer", "raytracer", "--quality", "camera"),
    ("--render-quality", "raytrace"): ("--renderer", "raytracer", "--render-quality", "camera"),
}

# script file name (e.g. "run_dig.py") -> flags renamed in that script only, same form as
# RENAMED_FLAGS; merged over it by `script_renamed_flags`.
# machines as peers: run_dig / run_truck_loading and the wheel-loader measurement scripts take
# the machine as --machine (--model = the old spelling); the ROS bridge and its bench scripts
# keep --model (machine) and --machine (namespace)
SCRIPT_RENAMED_FLAGS: dict[str, dict[str, tuple[str, dict | None]]] = {
    s: {"--model": ("--machine", None)}
    for s in ("run_dig.py", "run_truck_loading.py", "measure_machine_response.py",
              "granular_probe_wl.py")}


def script_renamed_flags(script: str | None,
                         scripts: Mapping[str, Mapping[str, tuple[str, Mapping | None]]]
                         | None = None) -> Mapping[str, tuple[str, Mapping | None]]:
    """The rename table for one script's argv: `RENAMED_FLAGS` with the script's own entries
    of `scripts` (default `SCRIPT_RENAMED_FLAGS`, keyed by file name; a path is reduced to its
    name) merged over it. `RENAMED_FLAGS` itself (not a copy) when the script has none or is
    None, so treat the result as read-only."""
    scripts = SCRIPT_RENAMED_FLAGS if scripts is None else scripts
    own = scripts.get(script.replace("\\", "/").rsplit("/", 1)[-1]) if script else None
    return {**RENAMED_FLAGS, **own} if own else RENAMED_FLAGS


RENDERER_HELP = ("rendering method (coaria.rendering.quality): rasterizer (default; "
                 "real time) | raytracer (LuisaRender path tracing, offline; quality camera only) "
                 "| nyx (EXPERIMENTAL Nyx path tracing, native Linux; "
                 "quality balanced | camera; docs/architecture.md section 8.5)")
QUALITY_HELP = ("look vs render time (coaria.rendering.quality): fast | balanced | camera "
                "(camera-like post-processing: supersampling, sky and haze, lens distortion, "
                "JPEG); default: fast with the rasterizer, camera with the raytracer, "
                "balanced with nyx")

_NO_VALUE = ("store_true", "store_false", "store_const", "count", "append_const")


def _map(value_map: Mapping | None, v: Any) -> tuple[Any, bool]:
    """(mapped value, whether an old value was used); lists are mapped element-wise."""
    if not value_map:
        return v, False
    if isinstance(v, list):
        out = [_map(value_map, x) for x in v]
        return [x for x, _ in out], any(u for _, u in out)
    try:
        if v in value_map:
            return value_map[v], True
    except TypeError:
        pass
    return v, False


def _track(action: argparse.Action, value_map: Mapping | None) -> None:
    """Swap the class of `action` for a subclass that records use and maps old values."""
    base = type(action)

    def __call__(self, parser, namespace, values, option_string=None):
        values, old_value = _map(value_map, values)
        self._coaria_used = True
        if old_value:
            self._coaria_old_values = True
        base.__call__(self, parser, namespace, values, option_string)

    action.__class__ = type(f"Renamed{base.__name__}", (base,), {"__call__": __call__})
    action._coaria_used = False
    action._coaria_old_values = False


def add_renamed_option(parser_or_group, new: str, old: str | Sequence[str] | None,
                       value_map: Mapping | None = None, **kw) -> argparse.Action:
    """Register option `new` (with **kw as for add_argument) and its deprecated spelling `old`
    (a string, or a sequence of old spellings).

    `old` writes the same dest, is hidden from --help and accepts the old values of
    `value_map` (mapped to the new ones). With `old=None` (or `old == new`) only the values are
    renamed: the flag accepts the old values as deprecated aliases. Returns the new action.
    Giving more than one spelling of the option (new and old, or two old ones) is an error in
    `check_renamed`.

    `required=True` applies to the pair: argparse sees both spellings as optional and
    `check_renamed` errors out when neither was given (call it after every parse)."""
    vm = dict(value_map) if value_map else None
    kw_new = dict(kw)
    choices = kw.get("choices")
    if vm and choices is not None:
        kw_new["choices"] = list(choices) + [k for k in vm if k not in choices]
        if "metavar" not in kw and kw.get("action") not in _NO_VALUE:
            kw_new["metavar"] = "{" + ",".join(map(str, choices)) + "}"
    act_new = parser_or_group.add_argument(new, **kw_new)
    _track(act_new, vm)
    act_new._coaria_new = new
    act_new._coaria_value_map = vm
    olds = [o for o in ((old,) if old is None or isinstance(old, str) else tuple(old))
            if o is not None and o != new]
    if not olds:
        return act_new
    if act_new.required:  # enforced for the pair in check_renamed
        act_new.required = False
        act_new._coaria_required = True
    kw_old = {k: v for k, v in kw_new.items()
              if k not in ("help", "metavar", "default", "required")}
    kw_old.update(dest=act_new.dest, help=argparse.SUPPRESS, default=argparse.SUPPRESS)
    for o in olds:
        act_old = parser_or_group.add_argument(o, **kw_old)
        _track(act_old, vm)
        act_old._coaria_old_of = (act_new, o, new)
    return act_new


def add_render_options(parser_or_group, quality_flag: str = "--quality",
                       renderer_help: str | None = None, quality_help: str | None = None
                       ) -> tuple[argparse.Action, argparse.Action]:
    """Register `--renderer {rasterizer,raytracer,nyx}` and `quality_flag {fast,balanced,camera}`
    (both default to None = unset). The quality flag also accepts the old presets
    photo / raytrace (hidden from --help). `check_renamed(parser, ns)` resolves the pair: call
    it after every parse. Returns (renderer action, quality action)."""
    act_r = parser_or_group.add_argument(
        "--renderer", default=None, choices=list(RENDERERS),
        help=RENDERER_HELP if renderer_help is None else renderer_help)
    act_q = parser_or_group.add_argument(
        quality_flag, default=None, choices=[*RENDER_QUALITIES, *RENDER_QUALITY_LEGACY],
        metavar="{" + ",".join(RENDER_QUALITIES) + "}",
        help=QUALITY_HELP if quality_help is None else quality_help)
    act_q._coaria_render = (act_r, quality_flag)
    return act_r, act_q


def add_lidar_options(parser_or_group) -> None:
    """Settings of the LiDARs of a scene with several machines (`MachineSceneConfig.lidar_*`)."""
    add = parser_or_group.add_argument
    add("--lidar-hz", type=int, default=10,
        help="scans per second of the LiDARs, at most 10; must divide the physics rate")
    add("--lidar-pattern", default="generic16", choices=["generic16", "generic32"],
        help="scan pattern")
    add("--lidar-fields", default="xyzi", choices=["xyzi", "xyzirt"],
        help="values of a point; xyzirt: also ring and time")
    add("--lidar-objects", default="off", choices=["off", "scene", "all"],
        help="what a LiDAR sees besides the terrain: off (default) | scene (the other machines, "
             "loads of truck beds, rigid grains) | all (also its own machine)")


def add_relaxation_option(parser_or_group) -> argparse.Action:
    """`--relaxation` (`HeightfieldTerrain.relax`)."""
    return parser_or_group.add_argument(
        "--relaxation", default="isotropic", choices=list(RELAXATIONS),
        help="how slopes steeper than the repose angle slump: isotropic (default; the same "
             "angle in every direction) or axis (along the axes of the grid, a slope diagonal to "
             "them can stay steeper)")


def add_ground_grip_option(parser_or_group) -> argparse.Action:
    """`--ground-grip` (`coaria.terrain.grip`)."""
    return parser_or_group.add_argument(
        "--ground-grip", default="fixed", choices=list(GROUND_GRIPS),
        help="friction of wheels and tracks on the ground: fixed (default; one value per machine) or "
             "soil (from the soil under each wheel: less on loose soil than on firm ground; dynamic "
             "motion model, materials soil and crushed_stone)")


def add_firm_soil_options(parser_or_group) -> None:
    """`--pile-soil` and the values of the firm soil (`coaria.terrain.firm`)."""
    add = parser_or_group.add_argument
    add("--pile-soil", default="loose", choices=list(PILE_SOILS),
        help="soil of the piles that set none in the configuration file: loose (default) or firm "
             "(not dug yet: it stands steeper, is harder to dig and swells when it is dug; only "
             "for --material soil, not with particles)")
    add("--swell", type=float, default=None, metavar="RATIO",
        help="volume of firm soil after digging / before (default: that of the material, 1.25)")
    add("--firm-cohesion", type=float, default=None, metavar="KPA",
        help="cohesion of the firm soil in kPa, for --resistance wedge (default: that of the "
             "material)")
    add("--firm-angle", type=float, default=None, metavar="DEG",
        help="exposed faces of firm soil steeper than this break off (default: that of the "
             "material, 60)")


def add_dig_area_options(parser_or_group) -> None:
    """`--dig-area` and `--ground-soil` (`coaria.terrain.dig_area`)."""
    add = parser_or_group.add_argument
    add("--dig-area", type=float, nargs=5, default=None,
        metavar=("X", "Y", "LENGTH", "WIDTH", "DEPTH"),
        help="part of the flat ground that can be dug, in m: its centre x, y, its length along x, "
             "its width along y and how deep it can be dug (default: no ground can be dug, only "
             "the piles on it). For scenes with an excavator or --pit-entry, not with grains or particles")
    add("--ground-soil", default=None, choices=list(PILE_SOILS),
        help="soil of the --dig-area: firm (default; walls stand upright up to about 1.5 m; only "
             "for --material soil) or loose (walls slump to the repose angle)")


def add_pit_entry_options(parser_or_group) -> None:
    """`--pit-entry`, `--dig-ramp` and `--track-support` (`coaria.terrain.dig_area`)."""
    add = parser_or_group.add_argument
    add("--pit-entry", action="store_true",
        help="the machines go down into the --dig-area and drive on what is dug (default: they stay "
             "at the height of the ground). Scenes of several machines then take it with "
             "every machine, scenes of one machine also with a bulldozer")
    add("--dig-ramp", type=float, default=None, metavar="RATIO",
        help="with --pit-entry: the --dig-area starts as a pit of its full depth with a ramp at each "
             "end along x, RATIO m long per m of depth (3 or more; default: not dug yet)")
    add("--track-support", default="surface", choices=["surface", "firm"],
        help="with --pit-entry on firm ground: loose soil carries tracks at its surface (surface, "
             "default), or tracks press through up to 0.3 m of it and stand on the firm soil (firm)")


def keep_short_options(parser: argparse.ArgumentParser) -> None:
    """An abbreviation that is unique without the options of `add_firm_soil_options`,
    `add_dig_area_options`, `add_pit_entry_options` and `add_ground_grip_option` stays one (for example `--s` of
    `--seconds` beside `--swell`). Call it when all options are there."""
    options = parser._option_string_actions
    pit = ("--pit-entry", "--dig-ramp", "--track-support")
    soil = ("--pile-soil", "--swell", "--firm-cohesion", "--firm-angle", "--dig-area", "--ground-soil",
            "--ground-grip")
    for names in ((*soil, *pit), pit):  # then what is unique without the options of the pit alone
        new = {o for o in names if o in options}
        for short in {o[:n] for o in new for n in range(3, len(o))}:
            others = {id(a): a for o, a in options.items() if o.startswith(short) and o not in new}
            if len(others) == 1 and short not in options:
                options[short] = next(iter(others.values()))


def firm_soil_values(ns: argparse.Namespace) -> dict[str, float] | None:
    """The values of `add_firm_soil_options` that are set, as `firm_soil` of a configuration."""
    given = {"swell": ns.swell, "angle_deg": ns.firm_angle,
             "cohesion": None if ns.firm_cohesion is None else 1e3 * ns.firm_cohesion}
    return {k: v for k, v in given.items() if v is not None} or None


def add_resistance_option(parser_or_group) -> argparse.Action:
    """`--resistance` (`coaria.core.naming.check_resistance` has the motion models it takes)."""
    return parser_or_group.add_argument(
        "--resistance", default="auto", choices=["auto", *DIGGING_RESISTANCES],
        help="digging resistance model of the terrain: wedge (a soil wedge in front of the "
             "tool; kinematic motion model: its force is only logged; dynamic: cad_wl, "
             "cad_backhoe, cad_backhoe20 and cad_dozer only, it acts on the machine), simple, or "
             "auto (default: wedge where it acts on the machine, else simple)")


def add_actuators_option(parser_or_group) -> argparse.Action:
    """`--actuators` (`coaria.core.actuator_table`): an `ActuatorConfig`, None if not given."""
    def value(text: str) -> ActuatorConfig:
        try:
            return actuators_from_argument(text)
        except ValueError as e:
            raise argparse.ArgumentTypeError(str(e)) from None
    return parser_or_group.add_argument(
        "--actuators", default=None, type=value, metavar="VALUE",
        help="response of the machines to their commands: none (at once) | DEADTIME,TAU (dead time "
             "and time constant in s, for every joint and the travel) | a .toml file with model, "
             "channels and params. Default: that of the configuration file, else of the machine "
             "package, else none")


def _resolve_render(parser: argparse.ArgumentParser, ns: argparse.Namespace,
                    lines: list[str]) -> None:
    """Canonical renderer / quality in `ns` for every `add_render_options` pair."""
    for a in parser._actions:
        pair = getattr(a, "_coaria_render", None)
        if pair is None:
            continue
        act_r, flag = pair
        r, q = getattr(ns, act_r.dest, None), getattr(ns, a.dest, None)
        if q in RENDER_QUALITY_LEGACY:
            implied, new_q = RENDER_QUALITY_LEGACY[q]
            if implied is not None and r not in (None, implied):
                parser.error(f"{flag} {q} is the old name of --renderer {implied} {flag} "
                             f"{new_q}; it cannot be combined with --renderer {r}")
            lines.append(f"warning: {flag} {q} is deprecated, use "
                         + (f"--renderer {implied} " if implied else "") + f"{flag} {new_q}")
            r, q = implied or r, new_q
        if r is not None and q is not None and q not in RENDERER_QUALITIES[r]:
            parser.error(f"--renderer {r} offers only {flag} "
                         f"{'|'.join(RENDERER_QUALITIES[r])}, not {q} (use the rasterizer for "
                         "the other qualities)")
        r, q = normalize_render(r, q, flag)
        setattr(ns, act_r.dest, r)
        setattr(ns, a.dest, q)


def check_renamed(parser: argparse.ArgumentParser, ns: argparse.Namespace | None = None,
                  file=None) -> None:
    """After parse_args: error out when both spellings were given, print one deprecation line
    (to stderr) per old spelling or old value used, and error out when a required renamed
    option was given in neither spelling. With `ns`, also resolve the render settings of
    `add_render_options` in place (canonical renderer and quality). Resets the record for the next parse; the record is
    only reset here, so a parser reused without calling this keeps the previous parse's state."""
    file = file if file is not None else sys.stderr
    lines: list[str] = []
    if ns is not None:
        _resolve_render(parser, ns, lines)
    groups: dict[int, tuple[argparse.Action, str, list[tuple[argparse.Action, str]]]] = {}
    for a in parser._actions:
        pair = getattr(a, "_coaria_old_of", None)
        if pair is not None:
            act_new, old, new = pair
            groups.setdefault(id(act_new), (act_new, new, []))[2].append((a, old))
    for act_new, new, olds in groups.values():
        used_old = [o for a, o in olds if a._coaria_used]
        if getattr(act_new, "_coaria_required", False) and not (
                used_old or act_new._coaria_used):
            _reset(parser)
            parser.error(f"the following arguments are required: {new}")
        if act_new._coaria_used and used_old:
            _reset(parser)
            parser.error(f"{new} and its deprecated spelling {used_old[0]} given; use {new} only")
        if len(used_old) > 1:
            _reset(parser)
            parser.error(f"{' and '.join(used_old)} given (deprecated spellings of {new}); "
                         f"use {new} only")
    for a in parser._actions:
        pair = getattr(a, "_coaria_old_of", None)
        if pair is None:
            continue
        act_new, old, new = pair
        if a._coaria_used:
            if ns is not None:  # which spelling set the dest: `old_spelling_used`
                spellings = ns.__dict__.setdefault("_coaria_old_spellings", {})
                spellings[act_new.dest] = old
            msg = f"warning: {old} is deprecated, use {new}"
            if a._coaria_old_values:
                vm = act_new._coaria_value_map or {}
                msg += " (" + ", ".join(f"{k} -> {v}" for k, v in vm.items()) + ")"
            lines.append(msg)
    for a in parser._actions:
        if getattr(a, "_coaria_new", None) and a._coaria_used and a._coaria_old_values:
            vm = a._coaria_value_map or {}
            lines.append(f"warning: deprecated value for {a._coaria_new} ("
                         + ", ".join(f"{k} -> {v}" for k, v in vm.items()) + ")")
    _reset(parser)
    for m in lines:
        print(m, file=file)


def old_spelling_used(ns: argparse.Namespace, dest: str) -> str | None:
    """The deprecated spelling (e.g. "--site-motion") that set `dest` in the last
    `check_renamed(parser, ns)`; None when the new spelling or none was given."""
    return getattr(ns, "_coaria_old_spellings", {}).get(dest)


def _reset(parser: argparse.ArgumentParser) -> None:
    for a in parser._actions:
        if hasattr(a, "_coaria_used"):
            a._coaria_used = False
            a._coaria_old_values = False


def canonical_argv(argv: list[str], table: Mapping[str, tuple[str, Mapping | None]] | None = None
                   ) -> list[str]:
    """`argv` with old flags/values rewritten to the new spelling (token order kept).

    Handles `--flag value` and `--flag=value`; idempotent. A value that became two settings
    (`RENAMED_VALUE_EXPANSIONS`) is replaced by the new tokens in place while the table keeps
    that flag's default entry (the default table, or a script's table from
    `script_renamed_flags`; a custom table without it does not expand). Only the first value
    after a flag is mapped: with nargs='+'/'*' later old values stay as they are (the argparse
    side maps every element), so table entries must be single-value flags."""
    table = RENAMED_FLAGS if table is None else table
    lookup: dict[str, tuple[str, Mapping | None]] = dict(table)
    for new, vm in table.values():
        if vm and new not in lookup:
            lookup[new] = (new, vm)
    expand = {k: v for k, v in RENAMED_VALUE_EXPANSIONS.items()
              if k[0] in RENAMED_FLAGS and table.get(k[0]) == RENAMED_FLAGS[k[0]]}
    out: list[str] = []
    i = 0
    while i < len(argv):
        tok = argv[i]
        flag, eq, val = tok.partition("=")
        if not eq and i + 1 < len(argv):
            val = argv[i + 1]
        if tok.startswith("--") and (flag, val) in expand:
            new_toks = list(expand[(flag, val)])
            # a flag of the expansion already in argv (e.g. --renderer raytracer) is not repeated
            present = {argv[k] for k in range(len(argv)) if k != i}
            for k in range(0, len(new_toks), 2):
                if new_toks[k] not in present or new_toks[k] == flag:
                    out += new_toks[k:k + 2]
            i += 1 if eq else 2
            continue
        if tok.startswith("--") and flag in lookup:
            new, vm = lookup[flag]
            if eq:
                out.append(f"{new}={_map(vm, val)[0]}")
            else:
                out.append(new)
                if vm and i + 1 < len(argv) and not argv[i + 1].startswith("--"):
                    out.append(_map(vm, argv[i + 1])[0])
                    i += 1
        else:
            out.append(tok)
        i += 1
    return out


def camera_resolution(ap: argparse.ArgumentParser, value: str) -> tuple[int, int]:
    """(width, height) in pixels of a `--res` value; a usage error if it is not WIDTHxHEIGHT."""
    try:
        w, h = (int(x) for x in value.split("x"))
    except ValueError:
        ap.error(f"--res {value!r}: use WIDTHxHEIGHT in pixels, for example 640x360")
    return w, h
