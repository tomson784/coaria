"""One registry of machine names: which machines exist and what kind each one is.

Built-in machines (`BUILTIN_MACHINES`, name -> kind, in a fixed order) are the CAD models of
assets/models. Their specs live in `coaria.robots.wheel_loader.MODELS` (the wheel loader) and
`coaria.robots.site_machines.CAD_SITE_MACHINES` (the site machines). This table is a plain copy
of those names, so it can be read without NumPy. tests/test_machine_registry.py checks that
the copy matches them. A name in the table does not mean that its assets are present here.

Machine packages (`coaria.machines.package`, `$COARIA_MACHINE_PATH`) come after the built-in
machines. Their kind is read from the manifest, which is cheap (no URDF or mesh work). Without
the variable no package is read. The non-public local descriptions are not in this registry:
`coaria.private_models` gates them.

Kinds are the package kinds (`coaria.machines.package.KINDS`). `SITE_KINDS` are the kinds of
the site scene: `run_site.py` and `SiteMachineSpec`.

Pure Python, stdlib only (no NumPy, simulator or ROS imports). The ROS-free config checks and
the core CI job import it.
"""
from __future__ import annotations

from coaria.machines.package import KINDS, SITE_KINDS

WHEEL_LOADER = "wheel_loader"
EXCAVATOR = "excavator"
DOZER = "dozer"
DUMP_TRUCK = "dump_truck"

# built-in machines: name -> kind (order: the order of the lists derived from it)
BUILTIN_MACHINES: dict[str, str] = {
    "cad_wl": WHEEL_LOADER,
    "cad_backhoe": EXCAVATOR,
    "cad_backhoe20": EXCAVATOR,
    "cad_dozer": DOZER,
    "cad_truck": DUMP_TRUCK,
}


def _kinds(kind: str | tuple | list | None) -> tuple | None:
    if kind is None:
        return None
    kinds = (kind,) if isinstance(kind, str) else tuple(kind)
    unknown = [k for k in kinds if k not in KINDS]
    if unknown:
        raise ValueError(f"unknown machine kind(s) {unknown} (kinds: {', '.join(KINDS)})")
    return kinds


def builtin_kind(name: str) -> str | None:
    """Kind of a built-in machine, or None (packages are not read)."""
    return BUILTIN_MACHINES.get(name)


def machine_kind(name: str) -> str | None:
    """Kind of `name`: a built-in machine first, then a machine package on
    `$COARIA_MACHINE_PATH`; None for an unknown name. A broken package path raises
    `coaria.machines.package.PackageError` (only for a name that is not built in)."""
    kind = BUILTIN_MACHINES.get(name)
    if kind is not None:
        return kind
    from coaria.machines.package import kind_of
    return kind_of(name)


def is_site_kind(name: str) -> bool:
    """`name` is a machine of the site scene (`SITE_KINDS`): built in or a package."""
    return machine_kind(name) in SITE_KINDS


def list_machines(kind: str | tuple | list | None = None, *,
                  packages: bool = False) -> tuple[str, ...]:
    """Machine names, built-in first in table order. `kind` is one kind or several, and None
    means every kind. With `packages`, the machine packages on `$COARIA_MACHINE_PATH` follow, in
    path order."""
    kinds = _kinds(kind)
    out = [n for n, k in BUILTIN_MACHINES.items() if kinds is None or k in kinds]
    if packages:
        from coaria.machines.package import packages as _packages
        out += [n for n, p in _packages().items()
                if n not in BUILTIN_MACHINES and (kinds is None or p.kind in kinds)]
    return tuple(out)


def default_motion(name: str) -> str:
    """Motion model of a machine when none is given: "dynamic"; "kinematic" for a machine package
    without what its simulated body needs ([dynamic] of an excavator, a dozer or a custom
    machine)."""
    if name not in BUILTIN_MACHINES:
        from coaria.machines.package import CRAWLER_KINDS, find
        pkg = find(name)
        if pkg is not None and pkg.kind in CRAWLER_KINDS and pkg.dynamic is None:
            return "kinematic"
    return "dynamic"


__all__ = ["BUILTIN_MACHINES", "DOZER", "DUMP_TRUCK", "EXCAVATOR", "KINDS", "SITE_KINDS",
           "WHEEL_LOADER", "builtin_kind", "default_motion", "is_site_kind", "list_machines",
           "machine_kind"]
