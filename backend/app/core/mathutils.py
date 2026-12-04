"""Utilitários matemáticos compartilhados (ângulos, saturação, filtros simples)."""

from __future__ import annotations

import math


def wrap_angle(angle: float) -> float:
    """Normaliza um ângulo para o intervalo [-π, π)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def angle_diff(a: float, b: float) -> float:
    """Diferença angular ``a - b`` respeitando a periodicidade, em [-π, π)."""
    return wrap_angle(a - b)


def clamp(value: float, low: float, high: float) -> float:
    if low > high:
        raise ValueError("low > high")
    return low if value < low else high if value > high else value


def is_finite(*values: float) -> bool:
    return all(math.isfinite(v) for v in values)


def compass_deg_to_enu_yaw(heading_deg: float) -> float:
    """Converte rumo de bússola (graus, horário a partir do Norte) para yaw ENU.

    Yaw ENU: radianos, anti-horário a partir do Leste (eixo X/East), o que é
    consistente com "yaw positivo para a esquerda" com Z para cima.
    ``ψ = π/2 − heading_rad``.
    """
    return wrap_angle(math.pi / 2.0 - math.radians(heading_deg))


def lowpass_alpha(dt: float, tau: float) -> float:
    """Ganho de um filtro passa-baixa de 1ª ordem discretizado (exato)."""
    if dt <= 0.0:
        return 0.0
    if tau <= 0.0:
        return 1.0
    return 1.0 - math.exp(-dt / tau)


class LowPassFilter:
    """Filtro passa-baixa de primeira ordem com passo de tempo variável."""

    def __init__(self, tau_s: float) -> None:
        if tau_s < 0:
            raise ValueError("tau_s deve ser >= 0")
        self.tau_s = tau_s
        self.value: float | None = None

    def update(self, measurement: float, dt: float) -> float:
        if self.value is None or dt <= 0.0:
            self.value = measurement if self.value is None else self.value
            return self.value
        self.value += lowpass_alpha(dt, self.tau_s) * (measurement - self.value)
        return self.value

    def reset(self, value: float | None = None) -> None:
        self.value = value
