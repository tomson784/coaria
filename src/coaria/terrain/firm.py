"""The firm soil of a scene: which piles are firm before they are dug, and with which values
(`pile_soil` and `firm_soil` of the simulator configurations, `soil` of one pile)."""
from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import fields, replace
from typing import Any

from coaria.core.naming import check_pile_soil
from coaria.terrain.heightfield import MATERIALS, FirmSoil, HeightfieldTerrain, Material


def scene_firm_soil(material: Material, pile_soil: str, piles: Iterable[str | None],
                    values: FirmSoil | Mapping[str, float] | None = None,
                    particles: bool = False, ground: str | None = None) -> FirmSoil | None:
    """The firm soil of a scene, None if all soil is loose. `piles`: the soil of each pile, None =
    `pile_soil`. `ground`: the soil of the ground that can be dug, None without (`dig_area`).
    `values`: all values, or some of them by name (`FirmSoil`), in place of those of the material.
    ValueError if they do not fit."""
    check_pile_soil(pile_soil)
    soils = [pile_soil if s is None else s for s in piles]
    for s in soils:
        check_pile_soil(s, "soil of a pile")
    if pile_soil == "firm" and "firm" not in soils:
        raise ValueError("pile_soil 'firm': the scene has no pile of it")
    if "firm" not in soils and ground != "firm":
        if values:
            raise ValueError("values of the firm soil (swell, cohesion, angle) are given, but no "
                             "pile is firm (pile_soil 'firm')"
                             + (" and the ground is loose" if ground else ""))
        return None
    if material.firm is None:
        have = ", ".join(n for n, m in MATERIALS.items() if m.firm is not None)
        if "firm" not in soils:
            raise ValueError(f"material {material.name!r} has no firm soil for the ground of "
                             f"dig_area: use material {have}, or ground_soil 'loose'")
        raise ValueError(f"material {material.name!r} has no firm soil: its piles are always "
                         f"loose (firm soil: {have})")
    if particles:
        raise ValueError("firm soil cannot be combined with particles: they take soil from the "
                         "height field as if all of it were loose")
    if isinstance(values, FirmSoil):
        return values
    unknown = sorted(set(values or ()) - {f.name for f in fields(FirmSoil)})
    if unknown:
        raise ValueError(f"firm_soil: unknown values {unknown}")
    return replace(material.firm, **values) if values else material.firm


def firm_soil_report(terrain: HeightfieldTerrain, start: float) -> dict[str, Any] | None:
    """What a run records about the firm soil, None without. `start`: `firm_volume` at the start.
    `loosened_m3`: the space of the firm soil that was dug or broke off."""
    if terrain.firm is None:
        return None
    s, now = terrain.firm_soil, terrain.firm_volume()
    return {"swell": s.swell, "cohesion_kPa": s.cohesion / 1e3, "angle_deg": s.angle_deg,
            "start_m3": start, "loosened_m3": start - now}


__all__ = ["firm_soil_report", "scene_firm_soil"]
