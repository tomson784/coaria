"""WGS84 local tangent plane (ENU) <-> geodetic (lat, lon, alt). Exact ECEF conversions (no
flat-earth approximation). Pure Python."""
from __future__ import annotations

import math

from coaria.core.sensors import Datum

A = 6378137.0
F = 1.0 / 298.257223563
E2 = F * (2.0 - F)


def lla_to_ecef(lat_deg: float, lon_deg: float, alt: float) -> tuple[float, float, float]:
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    s, c = math.sin(lat), math.cos(lat)
    n = A / math.sqrt(1.0 - E2 * s * s)
    return ((n + alt) * c * math.cos(lon), (n + alt) * c * math.sin(lon),
            (n * (1.0 - E2) + alt) * s)


def ecef_to_lla(x: float, y: float, z: float) -> tuple[float, float, float]:
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - E2))
    for _ in range(10):  # converges to < 1e-12 rad in a few iterations near the surface
        s = math.sin(lat)
        n = A / math.sqrt(1.0 - E2 * s * s)
        alt = p / math.cos(lat) - n
        new = math.atan2(z, p * (1.0 - E2 * n / (n + alt)))
        if abs(new - lat) < 1e-14:
            lat = new
            break
        lat = new
    s = math.sin(lat)
    n = A / math.sqrt(1.0 - E2 * s * s)
    alt = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), alt


class LocalTangentPlane:
    """ENU frame at a datum (x east, y north, z up), as the simulator map frame (REP-103)."""

    def __init__(self, datum: Datum) -> None:
        self.datum = datum
        self.o = lla_to_ecef(datum.lat_deg, datum.lon_deg, datum.alt_m)
        lat, lon = math.radians(datum.lat_deg), math.radians(datum.lon_deg)
        sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
        # rows: east, north, up (ECEF components)
        self.R = ((-so, co, 0.0), (-sl * co, -sl * so, cl), (cl * co, cl * so, sl))

    def enu_to_lla(self, e: float, n: float, u: float) -> tuple[float, float, float]:
        R = self.R
        x = self.o[0] + R[0][0] * e + R[1][0] * n + R[2][0] * u
        y = self.o[1] + R[0][1] * e + R[1][1] * n + R[2][1] * u
        z = self.o[2] + R[0][2] * e + R[1][2] * n + R[2][2] * u
        return ecef_to_lla(x, y, z)

    def lla_to_enu(self, lat_deg: float, lon_deg: float, alt: float
                   ) -> tuple[float, float, float]:
        x, y, z = lla_to_ecef(lat_deg, lon_deg, alt)
        d = (x - self.o[0], y - self.o[1], z - self.o[2])
        e, n, u = (sum(r[i] * d[i] for i in range(3)) for r in self.R)
        return e, n, u


__all__ = ["LocalTangentPlane", "ecef_to_lla", "lla_to_ecef"]
