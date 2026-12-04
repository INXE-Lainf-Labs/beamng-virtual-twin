"""Curvatura e esterçamento (proposta §6.2 e §6.3)."""

from __future__ import annotations

import math


def max_curvature(wheelbase_m: float, max_steer_angle_rad: float) -> float:
    """Maior curvatura atingível pelo modelo de bicicleta: ``tan(δ_max)/L``."""
    return math.tan(max_steer_angle_rad) / wheelbase_m


def curvature_from_yaw_rate(r: float, v: float, min_speed: float, kappa_max: float) -> float | None:
    """``κ = r / v``.

    Retorna ``None`` quando ``|v| < min_speed`` (estimativa instável — divisão
    por velocidade próxima de zero) e satura ``|κ| ≤ κ_max``.
    """
    if not (math.isfinite(r) and math.isfinite(v)) or abs(v) < min_speed:
        return None
    kappa = r / v
    return max(-kappa_max, min(kappa_max, kappa))


def steering_from_curvature(kappa: float, wheelbase_m: float) -> float:
    """Modelo cinemático de bicicleta: ``δ = arctan(L·κ)``."""
    return math.atan(wheelbase_m * kappa)


def menger_curvature(
    p1: tuple[float, float], p2: tuple[float, float], p3: tuple[float, float]
) -> float | None:
    """Curvatura com sinal do círculo que passa por três pontos.

    ``κ = 4·Área / (|p1p2|·|p2p3|·|p1p3|)``; positiva quando a sequência
    p1→p2→p3 gira à esquerda (anti-horário), coerente com Yaw positivo à
    esquerda.
    """
    (x1, y1), (x2, y2), (x3, y3) = p1, p2, p3
    cross = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1)  # = 2·Área com sinal
    a = math.hypot(x2 - x1, y2 - y1)
    b = math.hypot(x3 - x2, y3 - y2)
    c = math.hypot(x3 - x1, y3 - y1)
    denom = a * b * c
    if denom < 1e-9:
        return None
    return 2.0 * cross / denom
