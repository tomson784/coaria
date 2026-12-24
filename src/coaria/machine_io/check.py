"""`python -m coaria.machine_io.check <profile.yaml|id> [--suite <file|id/version>]`

Loads and validates a profile (and its sensor suite), then prints its id, sha256, RAW
channels, the canonical -> RAW -> canonical round-trip error per calibrated channel (outside
dead bands) and the controller's saturation coverage. Exit status 1 on validation errors. No
network, no simulator.
"""
from __future__ import annotations

import argparse
import sys

from coaria.core.machine_io import ProfileKind


def round_trip(p) -> dict[str, float]:
    """Largest |canonical - forward(quantise(inverse(canonical)))| over a sweep, per channel,
    skipping values inside a dead band (flat segment), which map to the neutral by design."""
    from coaria.machine_io.calibration import controller_limits
    res = dict(p.controller.resolution)
    lim = controller_limits(p)
    out = {}
    for c in p.calibration:
        if c.curve is None:
            out[c.channel] = max(abs(c.to_canonical(c.to_raw(v)) - v) for _, v in c.table)
            continue
        lo, hi = c.curve.frac_range
        flats = {f0 for (_, f0), (_, f1) in zip(c.curve.points, c.curve.points[1:]) if f0 == f1}
        worst = 0.0
        for k in range(201):
            v = lo + (hi - lo) * k / 200
            if v in flats:
                continue
            r = c.to_raw(v)
            q = res.get(c.channel)
            if q:
                r = round(r / q) * q
            r = min(max(r, lim[c.channel][0]), lim[c.channel][1])
            worst = max(worst, abs(c.to_canonical(r) - v))
        out[c.channel] = worst
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m coaria.machine_io.check",
                                 description=__doc__.splitlines()[0])
    ap.add_argument("profile", help="profile YAML path or id under configs/machine_io/profiles")
    ap.add_argument("--suite", help="suite YAML path or <id>/<version> (default: the profile's)")
    a = ap.parse_args(argv)
    from coaria.machine_io.files import bind, find_profile, find_suite, load_profile, load_suite
    try:
        p = load_profile(find_profile(a.profile))
        if a.suite and a.suite.endswith((".yaml", ".yml")):
            s = load_suite(a.suite)
        else:
            s = load_suite(find_suite(a.suite or p.sensor_suite))
        bind(p, s)
    except (ValueError, FileNotFoundError, KeyError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1
    print(f"profile  {p.schema_id}  kind={p.kind.value}  provisional={p.provisional}")
    print(f"sha256   {p.sha256}")
    print(f"suite    {s.full_id}  sha256={s.sha256}")
    print(f"timing   {p.command_hz} Hz, ttl {p.ttl_periods} periods = {p.ttl_ns / 1e6:.0f} ms")
    print("raw inputs:")
    fb = dict(zip((c.name for c in p.raw.inputs), p.raw.fallback_inputs(), strict=True))
    for c in p.raw.inputs:
        disc = f" discrete={list(c.discrete)}" if c.discrete is not None else ""
        print(f"  {c.name:20s} {c.unit:9s} [{c.lo}, {c.hi}] neutral={c.neutral} "
              f"fallback={fb[c.name]}{disc}")
    print("raw outputs:", ", ".join(f"{n}<-{src}" for n, src in p.raw_output_from) or "(none)")
    if p.kind in (ProfileKind.ECU, ProfileKind.CAB_LEVER):
        print("round trip canonical -> raw -> canonical (max abs error, outside dead bands):")
        for ch, e in round_trip(p).items():
            print(f"  {ch:20s} {e:.4g}")
    from coaria.machine_io.calibration import controller_limits
    print("controller output range:")
    for name, (lo, hi) in controller_limits(p).items():
        print(f"  {name:20s} [{lo}, {hi}]")
    print("sensors:", ", ".join(f"{x.name}({x.type}{'' if x.supported else ', unsupported'})"
                                for x in s.sensors))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
