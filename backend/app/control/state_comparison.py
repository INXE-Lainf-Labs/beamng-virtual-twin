"""Comparação entre estados real e virtual (proposta §7.1).

``e_x = x_real − x_virtual``, ``e_y = y_real − y_virtual``,
``e_v = v_real − v_virtual``, ``e_ψ = wrap(ψ_real − ψ_virtual)``.

Ambos os estados devem estar no referencial ENU da sessão (o estado virtual é
convertido em ``simulator/frames.py``) e no mesmo instante (o estado real é
interpolado/previsto para o instante correspondente antes da comparação).
Também são calculados os erros longitudinal e lateral (cross-track) no
referencial do veículo real, úteis para o controle.
"""

from __future__ import annotations

import math

from app.core.mathutils import angle_diff
from app.models.state import SyncErrors, VirtualState


def compare_states(
    ref_t: float,
    x: float,
    y: float,
    psi: float,
    v: float,
    ax: float | None,
    ay: float | None,
    r: float | None,
    virtual: VirtualState,
) -> SyncErrors:
    ex = x - virtual.x
    ey = y - virtual.y
    c, s = math.cos(psi), math.sin(psi)
    # Projeção do erro no referencial do veículo real (X frente, Y esquerda).
    e_long = c * ex + s * ey
    e_lat = -s * ex + c * ey

    def diff(a: float | None, b: float | None) -> float | None:
        return None if a is None or b is None else a - b

    return SyncErrors(
        reference_t=ref_t,
        virtual_simulation_time=virtual.simulation_time,
        ex=ex,
        ey=ey,
        position_error=math.hypot(ex, ey),
        longitudinal_error=e_long,
        lateral_error=e_lat,
        ev=v - virtual.v,
        epsi=angle_diff(psi, virtual.psi),
        eax=diff(ax, virtual.ax),
        eay=diff(ay, virtual.ay),
        er=diff(r, virtual.r),
    )
