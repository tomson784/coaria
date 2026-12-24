"""RAW <-> canonical through a profile's calibration. Pure Python.

`raw_to_canonical` is the simulator side (forward map, applied after RAW validation);
`canonical_to_raw` is the controller side (inverse map, then the controller's resolution
quantisation and saturation; the receiver rejects anything outside the RAW ranges).
"""
from __future__ import annotations

from collections.abc import Sequence

from coaria.core.machine_io import ActuationProfile, ProfileKind
from coaria.core.naming import module_aliases


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (min(x, hi))


def raw_to_canonical(p: ActuationProfile, raw: Sequence[float]) -> tuple[float, ...]:
    """Canonical inputs for RAW inputs (calibration + constants; neutral elsewhere)."""
    if p.kind == ProfileKind.CANONICAL:
        return tuple(float(v) for v in raw)
    out = list(p.canonical.neutral_inputs())
    for name, value in p.constants:
        out[p.canonical.input_index(name)] = float(value)
    for c in p.calibration:
        out[p.canonical.input_index(c.maps_to)] = c.to_canonical(raw[p.raw.input_index(c.channel)])
    return tuple(out)


def controller_limits(p: ActuationProfile) -> dict[str, tuple[float, float]]:
    """RAW range the controller emits per channel (saturation within the schema range)."""
    lim = {c.name: (c.lo, c.hi) for c in p.raw.inputs}
    for name, lo, hi in p.controller.saturation:
        lim[name] = (lo, hi)
    return lim


def quantise(p: ActuationProfile, raw: Sequence[float]) -> tuple[tuple[float, ...],
                                                                 tuple[str, ...]]:
    """Resolution rounding, then clamp into the controller limits. Returns (raw, saturated)."""
    res = dict(p.controller.resolution)
    lim = controller_limits(p)
    out, sat = [], []
    for spec, v in zip(p.raw.inputs, raw, strict=True):
        v = float(v)
        if spec.discrete is not None:
            out.append(float(min(spec.discrete, key=lambda d: abs(d - v))))
            continue
        q = res.get(spec.name)
        if q:
            v = round(round(v / q) * q, 12)
        lo, hi = lim[spec.name]
        c = _clamp(v, lo, hi)
        if c != v and abs(c - v) > (q or 0.0) * 0.5 + 1e-12:
            sat.append(spec.name)
        out.append(c)
    return tuple(out), tuple(sat)


def canonical_to_raw(p: ActuationProfile, canon: Sequence[float]) -> tuple[tuple[float, ...],
                                                                           tuple[str, ...]]:
    """RAW inputs for canonical inputs (inverse calibration, quantisation, saturation).
    Returns (raw values, names of RAW channels that were saturated)."""
    if p.kind == ProfileKind.CANONICAL:
        return quantise(p, canon)
    if p.kind == ProfileKind.JOINT_RATE:
        raise ValueError("joint_rate profiles have no calibration (the controller emits rates)")
    raw = list(p.raw.neutral_inputs())
    for c in p.calibration:
        raw[p.raw.input_index(c.channel)] = c.to_raw(canon[p.canonical.input_index(c.maps_to)])
    return quantise(p, raw)


__all__ = ["canonical_to_raw", "controller_limits", "quantise", "raw_to_canonical"]

# Deprecated name.
__getattr__ = module_aliases(globals(), {"encoder_limits": "controller_limits"})
