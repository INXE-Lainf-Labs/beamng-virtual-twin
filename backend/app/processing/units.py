"""Padronização de unidades para o SI (proposta §5.1).

Cada conversão é aplicada exatamente uma vez, no ponto de entrada
(``processing/normalizer.py``); os demais módulos trabalham apenas em SI.
"""

from __future__ import annotations

import math
from typing import Literal

KMH_PER_MPS = 3.6

SpeedUnit = Literal["km/h", "m/s"]


def kmh_to_mps(speed_kmh: float) -> float:
    """``v_m/s = v_km/h / 3.6``."""
    return speed_kmh / KMH_PER_MPS


def speed_to_mps(value: float, unit: SpeedUnit) -> float:
    if unit == "km/h":
        return kmh_to_mps(value)
    if unit == "m/s":
        return value
    raise ValueError(f"unidade de velocidade desconhecida: {unit}")


def ms_to_s(timestamp_ms: int | float) -> float:
    return float(timestamp_ms) / 1000.0


def deg_to_rad(angle_deg: float) -> float:
    return math.radians(angle_deg)
