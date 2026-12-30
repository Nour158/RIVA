"""WGS-84 geodetic <-> local East-North-Up (ENU) conversion.

The local ``map`` frame is a tangent plane anchored at a datum (normally the
launch point). For a pond or a river reach of a few kilometres the tangent
plane error is far below GNSS noise, so no projection library is needed.
The conversion is exact (geodetic -> ECEF -> ENU), not a flat-earth shortcut.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

WGS84_A = 6378137.0                 # semi-major axis (m)
WGS84_F = 1.0 / 298.257223563       # flattening
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)  # first eccentricity squared


def geodetic_to_ecef(lat_deg: float, lon_deg: float, alt_m: float) -> tuple[float, float, float]:
    """Convert latitude/longitude (deg) and ellipsoidal height (m) to ECEF metres."""
    _check_geodetic(lat_deg, lon_deg, alt_m)
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt_m) * math.cos(lat) * math.cos(lon)
    y = (n + alt_m) * math.cos(lat) * math.sin(lon)
    z = (n * (1.0 - WGS84_E2) + alt_m) * sin_lat
    return x, y, z


def ecef_to_geodetic(x: float, y: float, z: float) -> tuple[float, float, float]:
    """Inverse of :func:`geodetic_to_ecef` (Bowring iteration, sub-mm accuracy)."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    alt = 0.0
    for _ in range(10):
        sin_lat = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        alt = p / math.cos(lat) - n
        new_lat = math.atan2(z, p * (1.0 - WGS84_E2 * n / (n + alt)))
        if abs(new_lat - lat) < 1e-13:
            lat = new_lat
            break
        lat = new_lat
    return math.degrees(lat), math.degrees(lon), alt


def _check_geodetic(lat_deg: float, lon_deg: float, alt_m: float) -> None:
    if not all(math.isfinite(v) for v in (lat_deg, lon_deg, alt_m)):
        raise ValueError("latitude, longitude and altitude must be finite")
    if not -90.0 <= lat_deg <= 90.0:
        raise ValueError(f"latitude out of range: {lat_deg}")
    if not -180.0 <= lon_deg <= 180.0:
        raise ValueError(f"longitude out of range: {lon_deg}")


@dataclass(frozen=True)
class LocalTangentPlane:
    """ENU frame anchored at a datum (lat0, lon0, alt0)."""

    lat0_deg: float
    lon0_deg: float
    alt0_m: float = 0.0

    def __post_init__(self) -> None:
        _check_geodetic(self.lat0_deg, self.lon0_deg, self.alt0_m)

    def _rotation(self) -> tuple[tuple[float, float, float], ...]:
        lat = math.radians(self.lat0_deg)
        lon = math.radians(self.lon0_deg)
        sl, cl = math.sin(lat), math.cos(lat)
        so, co = math.sin(lon), math.cos(lon)
        return ((-so, co, 0.0), (-sl * co, -sl * so, cl), (cl * co, cl * so, sl))

    def to_enu(self, lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> tuple[float, float, float]:
        """Geodetic -> (east, north, up) in metres relative to the datum."""
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg, alt_m)
        x0, y0, z0 = geodetic_to_ecef(self.lat0_deg, self.lon0_deg, self.alt0_m)
        d = (x - x0, y - y0, z - z0)
        r = self._rotation()
        return tuple(sum(r[i][k] * d[k] for k in range(3)) for i in range(3))  # type: ignore[return-value]

    def to_geodetic(self, east: float, north: float, up: float = 0.0) -> tuple[float, float, float]:
        """(east, north, up) metres -> geodetic (deg, deg, m)."""
        r = self._rotation()
        enu = (east, north, up)
        d = tuple(sum(r[k][i] * enu[k] for k in range(3)) for i in range(3))
        x0, y0, z0 = geodetic_to_ecef(self.lat0_deg, self.lon0_deg, self.alt0_m)
        return ecef_to_geodetic(x0 + d[0], y0 + d[1], z0 + d[2])
