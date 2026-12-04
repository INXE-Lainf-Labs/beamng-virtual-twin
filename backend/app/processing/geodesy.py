"""Conversão geodésica WGS-84 → ECEF → ENU local (proposta §5.2).

A origem ENU é definida por sessão (normalmente no primeiro fix GPS válido).
A conversão é exata (não é a aproximação equiretangular), o que mantém o erro
abaixo de milímetros para as distâncias de uma pista.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

WGS84_A = 6_378_137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def geodetic_to_ecef(lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> tuple[float, float, float]:
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt_m) * cos_lat * math.cos(lon)
    y = (n + alt_m) * cos_lat * math.sin(lon)
    z = (n * (1.0 - WGS84_E2) + alt_m) * sin_lat
    return x, y, z


@dataclass(frozen=True, slots=True)
class EnuOrigin:
    latitude: float
    longitude: float
    altitude: float = 0.0

    def __post_init__(self) -> None:
        if not (-90.0 <= self.latitude <= 90.0 and -180.0 <= self.longitude <= 180.0):
            raise ValueError("origem geográfica fora da faixa")

    def to_enu(self, lat_deg: float, lon_deg: float, alt_m: float | None = None) -> tuple[float, float, float]:
        """Retorna (east, north, up) em metros relativos à origem."""
        alt = self.altitude if alt_m is None else alt_m
        x0, y0, z0 = geodetic_to_ecef(self.latitude, self.longitude, self.altitude)
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg, alt)
        dx, dy, dz = x - x0, y - y0, z - z0
        lat0, lon0 = math.radians(self.latitude), math.radians(self.longitude)
        sl, cl = math.sin(lat0), math.cos(lat0)
        so, co = math.sin(lon0), math.cos(lon0)
        east = -so * dx + co * dy
        north = -sl * co * dx - sl * so * dy + cl * dz
        up = cl * co * dx + cl * so * dy + sl * dz
        return east, north, up

    def from_enu(self, east: float, north: float, up: float = 0.0) -> tuple[float, float, float]:
        """Inversa (ENU → lat/lon/alt), por iteração de Bowring."""
        lat0, lon0 = math.radians(self.latitude), math.radians(self.longitude)
        sl, cl = math.sin(lat0), math.cos(lat0)
        so, co = math.sin(lon0), math.cos(lon0)
        dx = -so * east - sl * co * north + cl * co * up
        dy = co * east - sl * so * north + cl * so * up
        dz = cl * north + sl * up
        x0, y0, z0 = geodetic_to_ecef(self.latitude, self.longitude, self.altitude)
        x, y, z = x0 + dx, y0 + dy, z0 + dz
        lon = math.atan2(y, x)
        p = math.hypot(x, y)
        lat = math.atan2(z, p * (1.0 - WGS84_E2))
        for _ in range(6):
            n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * math.sin(lat) ** 2)
            lat = math.atan2(z + WGS84_E2 * n * math.sin(lat), p)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * math.sin(lat) ** 2)
        alt = p / math.cos(lat) - n
        return math.degrees(lat), math.degrees(lon), alt
