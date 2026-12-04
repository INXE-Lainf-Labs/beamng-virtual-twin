"""Controlador de direção Pure Pursuit (proposta §7.2).

    L_d = clamp(L_d,min + k·v, L_d,min, L_d,max)      (antecipação ∝ velocidade)
    α   = atan2(y_l, x_l)  com (x_l, y_l) = ponto-alvo no referencial do veículo virtual
    κ_d = 2·sen(α) / L_d
    δ_d = arctan(L·κ_d)

O ponto-alvo é buscado sobre a trajetória de referência a uma distância de
arco ``L_d`` à frente do ponto mais próximo do veículo virtual. Se a
trajetória for curta demais, o alvo é extrapolado a partir do estado de
referência mais recente ao longo do seu rumo (trajetória insuficiente). Sem
nenhum ponto válido, o controlador não produz comando (``None``).

Estabilidade: saturação ``|δ| ≤ δ_max``, limitação de taxa ``|dδ/dt| ≤ δ̇_max``
e filtro passa-baixa de 1ª ordem opcional.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from app.core.mathutils import clamp, lowpass_alpha
from app.trajectory.trajectory import ReferenceTrajectory


@dataclass(frozen=True, slots=True)
class PurePursuitParams:
    wheelbase_m: float
    max_steer_angle_rad: float
    lookahead_min_m: float
    lookahead_max_m: float
    lookahead_gain_s: float
    steering_rate_limit_rad_s: float
    steering_filter_tau_s: float


@dataclass(frozen=True, slots=True)
class SteeringOutput:
    delta: float  # ângulo das rodas comandado (rad), positivo à esquerda
    delta_raw: float  # antes de saturação/taxa/filtro
    curvature: float
    alpha: float
    lookahead: float
    target_x: float
    target_y: float
    extrapolated: bool


def lookahead_distance(v: float, p: PurePursuitParams) -> float:
    return clamp(p.lookahead_min_m + p.lookahead_gain_s * abs(v), p.lookahead_min_m, p.lookahead_max_m)


def pure_pursuit_curvature(alpha: float, lookahead: float) -> float:
    """``κ_d = 2·sen(α)/L_d``."""
    if lookahead <= 0:
        raise ValueError("lookahead deve ser > 0")
    return 2.0 * math.sin(alpha) / lookahead


class PurePursuitController:
    def __init__(self, params: PurePursuitParams) -> None:
        self.p = params
        self._last_delta: float | None = None
        self._last_index_global = 0

    def reset(self) -> None:
        self._last_delta = None
        self._last_index_global = 0

    def _target(
        self,
        traj: ReferenceTrajectory,
        x: float,
        y: float,
        ld: float,
        fallback: tuple[float, float, float] | None,
    ) -> tuple[float, float, bool] | None:
        n = len(traj)
        if n >= 2:
            # Busca local a partir do último índice (custo limitado); se o ponto
            # encontrado estiver longe (veículo reposicionado), refaz a busca global.
            start_local = max(0, self._last_index_global - traj.removed - 50)
            idx = traj.nearest_index(x, y, start_local, max_search=2000)
            if idx is not None:
                p_idx = traj.points[idx]
                if math.hypot(p_idx.x - x, p_idx.y - y) > 4.0 * ld:
                    idx = traj.nearest_index(x, y, 0) or 0
                self._last_index_global = idx + traj.removed
                target = traj.point_at_arc(traj.arc_length(idx) + ld, idx)
                if target is not None:
                    return target[0], target[1], False
                # Trajetória insuficiente à frente: extrapola a partir do último ponto.
                last = traj.points[-1]
                remaining = traj.arc_length(idx) + ld - traj.arc_length(n - 1)
                return last.x + remaining * math.cos(last.psi), last.y + remaining * math.sin(last.psi), True
        if fallback is not None:
            fx, fy, fpsi = fallback
            dist = math.hypot(fx - x, fy - y)
            extra = max(0.0, ld - dist)
            return fx + extra * math.cos(fpsi), fy + extra * math.sin(fpsi), True
        return None

    def compute(
        self,
        traj: ReferenceTrajectory,
        x: float,
        y: float,
        psi: float,
        v: float,
        dt: float,
        fallback_pose: tuple[float, float, float] | None = None,
    ) -> SteeringOutput | None:
        ld = lookahead_distance(v, self.p)
        tgt = self._target(traj, x, y, ld, fallback_pose)
        if tgt is None:
            return None
        tx, ty, extrapolated = tgt
        dx, dy = tx - x, ty - y
        xl = math.cos(psi) * dx + math.sin(psi) * dy
        yl = -math.sin(psi) * dx + math.cos(psi) * dy
        dist = math.hypot(xl, yl)
        if dist < 1e-6:
            return None
        alpha = math.atan2(yl, xl)
        # Usa a distância real ao alvo (igual a L_d quando o alvo está sobre o
        # círculo de antecipação), o que mantém a geometria do Pure Pursuit exata.
        kappa = pure_pursuit_curvature(alpha, dist)
        delta_raw = math.atan(self.p.wheelbase_m * kappa)
        delta = clamp(delta_raw, -self.p.max_steer_angle_rad, self.p.max_steer_angle_rad)
        if self._last_delta is not None and dt > 0:
            max_step = self.p.steering_rate_limit_rad_s * dt
            delta = clamp(delta, self._last_delta - max_step, self._last_delta + max_step)
            a = lowpass_alpha(dt, self.p.steering_filter_tau_s)
            delta = self._last_delta + a * (delta - self._last_delta)
        self._last_delta = delta
        return SteeringOutput(delta, delta_raw, kappa, alpha, dist, tx, ty, extrapolated)
