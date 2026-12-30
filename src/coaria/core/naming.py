"""Renamed public names and their deprecated aliases (stdlib only).

One place for the terminology renames of contract revision 0.4.0: the canonical values, the old
spellings that keep working, and small helpers that map an old name to the new one with a
DeprecationWarning. Readers of configs (YAML/TOML/mappings) use `take_renamed`, dataclasses use
`renamed_fields`, modules use `module_aliases`. The CLI side is in `coaria.cli_compat`.

DeprecationWarning is hidden by default outside __main__ and `take_renamed` attributes it to the
config reader, so readers of user files should also log/print the rename (later steps).

Core stays free of the simulator, ROS and accelerator libraries: this module imports the
standard library only.
"""
from __future__ import annotations

import dataclasses
import functools
import warnings
from collections.abc import Callable, Mapping, Sequence
from typing import Any

__all__ = [
    "BRIDGE_RENDER_MODES",
    "BRIDGE_RENDER_MODE_LEGACY",
    "DIGGING_RESISTANCES",
    "DYNAMIC_RESISTANCE_MACHINES",
    "GRAIN_POOL_FIELDS",
    "KIND_LEGACY",
    "LEGACY_MOTION",
    "MOTION_MODELS",
    "PILE_SOILS",
    "RELAXATIONS",
    "RENDERERS",
    "RENDERER_QUALITIES",
    "RENDER_QUALITIES",
    "RENDER_QUALITY_LEGACY",
    "STATE_SOURCES_LEGACY",
    "check_ground_grip",
    "check_pile_soil",
    "check_relaxation",
    "check_resistance",
    "legacy_preset_name",
    "module_aliases",
    "motion_arg",
    "normalize_motion",
    "normalize_render",
    "renamed_fields",
    "render_fields",
    "resolve_resistance",
    "take_renamed",
    "warn_renamed",
]

# Motion model of a machine (S4): kinematic (poses set directly) or dynamic (forces/torques
# through the physics engine). "physical" was the old name of "dynamic".
MOTION_MODELS: tuple[str, ...] = ("kinematic", "dynamic")
LEGACY_MOTION: dict[str, str] = {"physical": "dynamic"}

# Digging resistance models that a configuration can name (coaria.terrain.resistance has them)
DIGGING_RESISTANCES: tuple[str, ...] = ("simple", "wedge")
# How the slopes of the terrain slump (coaria.terrain.heightfield.HeightfieldTerrain.relax)
RELAXATIONS: tuple[str, ...] = ("axis", "isotropic")
# State of the soil of a pile at the start (coaria.terrain.firm)
PILE_SOILS: tuple[str, ...] = ("loose", "firm")
# Friction of wheels and tracks on the ground (coaria.terrain.grip)
GROUND_GRIPS: tuple[str, ...] = ("fixed", "soil")
# Machines on which the force of a model other than "simple" acts in the dynamic motion model
DYNAMIC_RESISTANCE_MACHINES: tuple[str, ...] = ("cad_wl", "cad_backhoe", "cad_backhoe20",
                                                "cad_dozer")

# Contract values renamed in revision 0.4.0 (used from S1/S2 on).
STATE_SOURCES_LEGACY: dict[str, str] = {"privileged": "ideal"}
KIND_LEGACY: dict[str, str] = {"carrier": "dump_truck"}

# ROS bridge render mode (S6): "auto" picks per machine (wheel loader: render worker process;
# site machines: split in realtime, deferred read-back in lockstep/direct). "async" was its old
# name. Only the bridge's value: GenesisWLConfig / SiteConfig / run_* --render keep theirs.
BRIDGE_RENDER_MODES: tuple[str, ...] = ("auto", "sync", "deferred", "split")
BRIDGE_RENDER_MODE_LEGACY: dict[str, str] = {"async": "auto"}

# Rigid grain pool (S3): config fields renamed rock -> grain, for `renamed_fields(**...)` on
# GenesisWLConfig / SiteConfig / FleetConfig (BridgeConfig has only `rock_pool`).
GRAIN_POOL_FIELDS: dict[str, tuple[str, None]] = {
    "rock_pool": ("grain_pool", None),
    "hide_parked_rocks": ("hide_parked_grains", None),
    "rock_spawn_rate": ("grain_spawn_rate", None),
    "rock_cut_fraction": ("grain_cut_fraction", None),
    "rock_settle_time": ("grain_settle_time", None),
    "rock_bucket_max": ("grain_bucket_max", None),
}


# Render settings: two axes instead of the four presets fast / balanced / photo /
# raytrace. `renderer` is the rendering method, `quality` the look. "photo" was the rasterizer's
# camera look, "raytrace" the ray tracer's (the only look the ray tracer has).
RENDERERS: tuple[str, ...] = ("rasterizer", "raytracer", "nyx")
RENDER_QUALITIES: tuple[str, ...] = ("fast", "balanced", "camera")
# looks each renderer offers; the first is its default (a quality left unset)
RENDERER_QUALITIES: dict[str, tuple[str, ...]] = {"rasterizer": ("fast", "balanced", "camera"),
                                                  "raytracer": ("camera",),
                                                  "nyx": ("balanced", "camera")}
# old quality value -> (renderer it implies or None = unchanged, new quality)
RENDER_QUALITY_LEGACY: dict[str, tuple[str | None, str]] = {
    "photo": (None, "camera"),
    "raytrace": ("raytracer", "camera"),
}


def warn_renamed(old: str, new: str, where: str, stacklevel: int = 2) -> None:
    """Emit one DeprecationWarning "<where>: '<old>' is deprecated, use '<new>'".

    `stacklevel` counts from the caller of this function (2 = the caller's caller, i.e. the
    code that used the old name when called from a helper one level deep)."""
    warnings.warn(f"{where}: '{old}' is deprecated, use '{new}'", DeprecationWarning,
                  stacklevel=stacklevel + 1)


def normalize_motion(v: str, where: str = "motion") -> str:
    """Canonical motion model for `v`: old values map with a DeprecationWarning, unknown
    values raise ValueError."""
    if v in MOTION_MODELS:
        return v
    if v in LEGACY_MOTION:
        new = LEGACY_MOTION[v]
        warn_renamed(v, new, where, stacklevel=2)
        return new
    raise ValueError(f"{where}: unknown motion model {v!r} (expected one of "
                     f"{', '.join(MOTION_MODELS)})")


def check_resistance(resistance: str, motion: str, where: str = "resistance",
                     machine: str | None = None) -> None:
    """ValueError for a digging resistance that is unknown, or that the (canonical) motion model
    does not take: in the dynamic motion model, "simple" is for every machine and the others for
    `DYNAMIC_RESISTANCE_MACHINES`. `machine`: the model name. A scene with several machines
    checks each one that has a tool. "auto" (`resolve_resistance`) fits every machine."""
    if resistance == "auto":
        return
    if resistance not in DIGGING_RESISTANCES:
        raise ValueError(f"{where}: unknown digging resistance {resistance!r} (one of "
                         f"auto, {', '.join(DIGGING_RESISTANCES)})")
    if resistance != "simple" and motion != "kinematic" \
            and machine not in DYNAMIC_RESISTANCE_MACHINES:
        raise ValueError(f"{where}: {resistance!r} needs the kinematic motion model, not "
                         f"{motion!r} (in the dynamic motion model it is available only for "
                         f"{', '.join(DYNAMIC_RESISTANCE_MACHINES[:-1])} or "
                         f"{DYNAMIC_RESISTANCE_MACHINES[-1]})")


def resolve_resistance(resistance: str, motion: str, machines: Sequence[str],
                       particles: bool = False) -> str:
    """The digging resistance that "auto" stands for; any other value is returned unchanged.
    "wedge" where it acts on the machine: in the dynamic motion model, if every one of `machines`
    (models with a tool) takes it and no patch of `particles` resists the tool. Else "simple"."""
    if resistance != "auto":
        return resistance
    ok = motion == "dynamic" and machines and not particles \
        and all(m in DYNAMIC_RESISTANCE_MACHINES for m in machines)
    return "wedge" if ok else "simple"


def check_ground_grip(ground_grip: str, where: str = "ground_grip", motion: str = "dynamic"
                      ) -> None:
    """ValueError for a grip that is unknown, or for "soil" with a `motion` that has no friction."""
    if ground_grip not in GROUND_GRIPS:
        raise ValueError(f"{where}: unknown ground grip {ground_grip!r} (one of "
                         f"{', '.join(GROUND_GRIPS)})")
    if ground_grip != "fixed" and motion != "dynamic":
        raise ValueError(f"{where} {ground_grip!r} needs a machine in the dynamic motion model")


def check_relaxation(relaxation: str, where: str = "relaxation") -> None:
    """ValueError for a slope relaxation that is unknown."""
    if relaxation not in RELAXATIONS:
        raise ValueError(f"{where}: unknown slope relaxation {relaxation!r} (one of "
                         f"{', '.join(RELAXATIONS)})")


def check_pile_soil(soil: str, where: str = "pile_soil") -> None:
    """ValueError for a state of the soil of a pile that is unknown."""
    if soil not in PILE_SOILS:
        raise ValueError(f"{where}: unknown soil {soil!r} (one of {', '.join(PILE_SOILS)})")


def motion_arg(motion: str | None, dynamics: str | None, where: str,
               default: str = "dynamic") -> str:
    """The motion model of a function that took `dynamics=` before contract 0.4.0 and takes
    `motion=` now: the old keyword warns (both raise TypeError), old values map, None means
    `default`."""
    if dynamics is not None:
        if motion is not None:
            raise TypeError(f"{where}: both 'motion' and 'dynamics' given")
        warn_renamed("dynamics", "motion", where, stacklevel=2)
        motion = LEGACY_MOTION.get(dynamics, dynamics)  # one warning: the old value maps silently
    return normalize_motion(default if motion is None else motion, f"{where}: motion")


def normalize_render(renderer: str | None, quality: str | None, where: str = "render",
                     stacklevel: int = 2) -> tuple[str, str]:
    """Canonical (renderer, quality) for the given values.

    None means unset: the renderer defaults to "rasterizer", the quality to the renderer's
    first look (rasterizer: "fast", raytracer: "camera", nyx: "balanced"). The old
    qualities "photo" / "raytrace" map with a DeprecationWarning ("raytrace" also sets renderer="raytracer"; ValueError when
    another renderer is given with it). A quality the renderer does not offer (`RENDERER_QUALITIES`)
    raises ValueError, as do unknown values."""
    if quality in RENDER_QUALITY_LEGACY:
        implied, new_q = RENDER_QUALITY_LEGACY[quality]
        if implied is not None and renderer not in (None, implied):
            raise ValueError(f"{where}: quality {quality!r} is the old name of renderer="
                             f"{implied!r} with quality {new_q!r}, but renderer={renderer!r} "
                             "was given")
        new = f"quality={new_q}" if implied is None else f"renderer={implied}, quality={new_q}"
        warn_renamed(f"quality={quality}", new, where, stacklevel=stacklevel)
        renderer = implied or renderer
        quality = new_q
    renderer = "rasterizer" if renderer is None else renderer
    if renderer not in RENDERERS:
        raise ValueError(f"{where}: unknown renderer {renderer!r} (expected one of "
                         f"{', '.join(RENDERERS)})")
    looks = RENDERER_QUALITIES[renderer]
    if quality is None:
        quality = looks[0]
    if quality not in RENDER_QUALITIES:
        raise ValueError(f"{where}: unknown render quality {quality!r} (expected one of "
                         f"{', '.join(RENDER_QUALITIES)})")
    if quality not in looks:
        raise ValueError(f"{where}: the {renderer} offers only the quality "
                         f"{', '.join(map(repr, looks))}, not {quality!r} (use the rasterizer "
                         "for the other qualities)")
    return renderer, quality


def legacy_preset_name(renderer: str | None, quality: str | None) -> str:
    """The single-word preset name of before the renderer / quality split (fast / balanced / photo / raytrace) for
    a (renderer, quality) pair: the names demo cell IDs and the RTF tables keep. Old names pass
    through; no warning (for readers of recorded runs)."""
    q = quality or "fast"
    if renderer == "nyx":  # newer than the old names
        return f"nyx_{quality or RENDERER_QUALITIES['nyx'][0]}"
    if q in RENDER_QUALITY_LEGACY:
        return q
    if q == "camera":
        return "raytrace" if renderer == "raytracer" else "photo"
    return q


def render_fields(quality: str = "render_quality", renderer: str = "renderer"
                  ) -> Callable[[type], type]:
    """Class decorator (above @dataclass): the dataclass keeps (renderer, quality) canonical.

    When either keyword is given, the wrapped `__init__` passes both through `normalize_render`
    (old qualities map with a DeprecationWarning; a renderer given without a quality gets the
    renderer's default look; the ray tracer with fast / balanced raises ValueError). Positional
    arguments are not mapped; with neither keyword the field defaults stay."""
    def deco(cls: type) -> type:
        if not dataclasses.is_dataclass(cls):
            raise TypeError("render_fields must be applied above @dataclass")
        names = {f.name for f in dataclasses.fields(cls)}
        for n in (quality, renderer):
            if n not in names:
                raise TypeError(f"{cls.__name__}: {n!r} is not a field")
        where = cls.__name__
        init = cls.__init__

        @functools.wraps(init)
        def __init__(self, *args, **kw):
            if quality in kw or renderer in kw:
                kw[renderer], kw[quality] = normalize_render(
                    kw.get(renderer), kw.get(quality), where, stacklevel=3)
            init(self, *args, **kw)

        cls.__init__ = __init__  # type: ignore[method-assign]
        return cls
    return deco


def take_renamed(mapping: Mapping[str, Any], new: str, old: str, where: str,
                 value_map: Mapping[Any, Any] | None = None) -> dict:
    """Copy of `mapping` with key `old` moved to `new` (for YAML/TOML/config readers).

    Warns when `old` is used; raises ValueError when both keys are present. `value_map`
    also renames old values (under either key) with a warning."""
    out = dict(mapping)
    if old in out:
        if new in out:
            raise ValueError(f"{where}: both '{new}' and '{old}' given")
        warn_renamed(old, new, where, stacklevel=2)
        out[new] = out.pop(old)
    if value_map and new in out:
        v = out[new]
        try:
            hit = v in value_map
        except TypeError:  # unhashable value: nothing to rename
            hit = False
        if hit:
            warn_renamed(f"{new}={v}", f"{new}={value_map[v]}", where, stacklevel=2)
            out[new] = value_map[v]
    return out


def _hashable(v) -> bool:
    try:
        hash(v)
    except TypeError:
        return False
    return True


def _map_value(value_map, v, field: str, where: str, stacklevel: int = 3):
    if value_map:
        try:
            hit = v in value_map
        except TypeError:
            hit = False
        if hit:
            warn_renamed(f"{field}={v}", f"{field}={value_map[v]}", where, stacklevel=stacklevel)
            return value_map[v]
    return v


def renamed_fields(**renames: tuple[str, Mapping | None]) -> Callable[[type], type]:
    """Class decorator (apply above @dataclass): accept old field names as deprecated aliases.

    `renamed_fields(old=("new", value_map_or_None))`. The wrapped `__init__` maps the old
    keyword to the new one with a DeprecationWarning (and values through `value_map`); giving
    both raises TypeError. An old value under the new keyword is mapped too, with its own
    warning (as take_renamed and the CLI do); positional arguments are not mapped. Each old name becomes a read property forwarding to the new field
    (with a setter unless the dataclass is frozen). dataclasses.replace()/asdict() see only the
    new fields."""
    def deco(cls: type) -> type:
        if not dataclasses.is_dataclass(cls):
            raise TypeError("renamed_fields must be applied above @dataclass")
        names = {f.name for f in dataclasses.fields(cls)}
        for old, (new, _) in renames.items():
            if new not in names:
                raise TypeError(f"{cls.__name__}: renamed field {new!r} is not a field")
            if old in names:
                raise TypeError(f"{cls.__name__}: old name {old!r} is still a field")
        where = cls.__name__
        frozen = cls.__dataclass_params__.frozen  # type: ignore[attr-defined]
        init = cls.__init__

        @functools.wraps(init)
        def __init__(self, *args, **kw):
            olds_of: dict[str, list[str]] = {}  # two old names of one field: name them both
            for old, (new, _) in renames.items():
                if old in kw:
                    olds_of.setdefault(new, []).append(old)
            for new, olds in olds_of.items():
                if len(olds) > 1:
                    raise TypeError(f"{where}: both {' and '.join(repr(o) for o in olds)} given "
                                    f"(old names of {new!r})")
            for old, (new, value_map) in renames.items():
                if old in kw:
                    if new in kw:
                        raise TypeError(f"{where}: both '{new}' and '{old}' given")
                    warn_renamed(old, new, where, stacklevel=2)
                    v = kw.pop(old)  # one warning: the old value maps silently
                    kw[new] = value_map.get(v, v) if value_map and _hashable(v) else v
                elif new in kw:
                    kw[new] = _map_value(value_map, kw[new], new, where)
            init(self, *args, **kw)

        cls.__init__ = __init__  # type: ignore[method-assign]

        for old, (new, _) in renames.items():
            def fget(self, _old=old, _new=new):
                warn_renamed(_old, _new, where, stacklevel=2)
                return getattr(self, _new)

            fset = None
            if not frozen:
                def fset(self, v, _old=old, _new=new, _vm=renames[old][1]):
                    warn_renamed(_old, _new, where, stacklevel=2)
                    setattr(self, _new, _map_value(_vm, v, _new, where))
            setattr(cls, old, property(fget, fset, doc=f"Deprecated alias of {new!r}."))
        return cls
    return deco


def module_aliases(globals_: dict, renames: Mapping[str, str]) -> Callable[[str], Any]:
    """Module `__getattr__` resolving old class/function names to the new ones with a warning.

    Use as `__getattr__ = module_aliases(globals(), {"OldName": "NewName"})`."""
    mod = globals_.get("__name__", "module")
    table = dict(renames)

    def __getattr__(name: str) -> Any:
        if name in table:
            new = table[name]
            warn_renamed(f"{mod}.{name}", f"{mod}.{new}", mod, stacklevel=2)
            return globals_[new]
        raise AttributeError(f"module {mod!r} has no attribute {name!r}")
    return __getattr__
