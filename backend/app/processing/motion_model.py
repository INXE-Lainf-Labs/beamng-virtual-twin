"""Modelo de movimento compartilhado pelos estimadores e pela previsão limitada.

Modelo cinemático com Yaw Rate e aceleração longitudinal aproximadamente
constantes no passo (variante discreta do CTRA), com vetor de estado
``X = [x, y, v, ψ, r, ax, ay]ᵀ`` (proposta §5.4):

    x_{k+1}  = x_k + v_k·cos(ψ_k)·Δt
    y_{k+1}  = y_k + v_k·sin(ψ_k)·Δt
    v_{k+1}  = v_k + ax_k·Δt
    ψ_{k+1}  = ψ_k + r_k·Δt          (proposta §6.1: ψ(t) = ψ(t−1) + r·Δt)
    r, ax, ay: passeio aleatório (constantes no passo)

O passo é subdividido (``max_step``) para manter o erro de discretização de
Euler pequeno em curvas.
"""

from __future__ import annotations

import math

import numpy as np

from app.core.mathutils import wrap_angle

IX, IY, IV, IPSI, IR, IAX, IAY = range(7)
STATE_DIM = 7


def step(x: np.ndarray, h: float) -> np.ndarray:
    """Um passo de Euler explícito do modelo (não modifica ``x``)."""
    out = x.copy()
    v, psi = x[IV], x[IPSI]
    out[IX] = x[IX] + v * math.cos(psi) * h
    out[IY] = x[IY] + v * math.sin(psi) * h
    out[IV] = v + x[IAX] * h
    out[IPSI] = wrap_angle(psi + x[IR] * h)
    return out


def jacobian(x: np.ndarray, h: float) -> np.ndarray:
    """Jacobiana ∂f/∂X do passo ``step`` avaliada em ``x``."""
    f = np.eye(STATE_DIM)
    v, psi = x[IV], x[IPSI]
    c, s = math.cos(psi), math.sin(psi)
    f[IX, IV] = c * h
    f[IX, IPSI] = -v * s * h
    f[IY, IV] = s * h
    f[IY, IPSI] = v * c * h
    f[IV, IAX] = h
    f[IPSI, IR] = h
    return f


def propagate(x: np.ndarray, dt: float, max_step: float) -> np.ndarray:
    """Propaga o estado por ``dt`` segundos em subpassos de até ``max_step``."""
    if dt < 0:
        raise ValueError("dt negativo")
    out = x.copy()
    remaining = dt
    while remaining > 1e-12:
        h = min(max_step, remaining)
        out = step(out, h)
        remaining -= h
    return out
