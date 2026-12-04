"""Mapeamento entre o referencial ENU da sessão e o mundo do BeamNG.tech.

    p_sim = R(θ)·p_enu + o        ψ_sim = ψ_enu + θ
    p_enu = R(−θ)·(p_sim − o)     ψ_enu = ψ_sim − θ

Hipóteses (pendentes de confirmação com o cliente BeamNGpy):

* o mundo do BeamNG é destro com Z para cima e ``orientation.yaw`` é medido em
  rad, anti-horário a partir do eixo +X do mundo;
* ``velocity`` é expressa no referencial do mundo.

``fixed``: ``θ`` e ``o`` vêm da configuração (mapa georreferenciado, ex.: o
mapa do Inmetro gerado a partir de dados topográficos).
``first_fix``: ``θ`` vem da configuração e ``o`` é ajustado para que a
primeira posição virtual coincida com a primeira posição real conhecida
(mapa não georreferenciado).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from app.core.mathutils import wrap_angle


@dataclass(slots=True)
class SimFrameMapping:
    rotation_rad: float = 0.0
    origin_x: float = 0.0
    origin_y: float = 0.0
    mode: str = "fixed"
    aligned: bool = False

    def __post_init__(self) -> None:
        if self.mode == "fixed":
            self.aligned = True

    def enu_to_sim(self, e: float, n: float) -> tuple[float, float]:
        c, s = math.cos(self.rotation_rad), math.sin(self.rotation_rad)
        return c * e - s * n + self.origin_x, s * e + c * n + self.origin_y

    def sim_to_enu(self, x: float, y: float) -> tuple[float, float]:
        dx, dy = x - self.origin_x, y - self.origin_y
        c, s = math.cos(self.rotation_rad), math.sin(self.rotation_rad)
        return c * dx + s * dy, -s * dx + c * dy

    def yaw_sim_to_enu(self, yaw: float) -> float:
        return wrap_angle(yaw - self.rotation_rad)

    def vec_sim_to_enu(self, vx: float, vy: float) -> tuple[float, float]:
        c, s = math.cos(self.rotation_rad), math.sin(self.rotation_rad)
        return c * vx + s * vy, -s * vx + c * vy

    def align_first_fix(self, sim_x: float, sim_y: float, enu_e: float, enu_n: float) -> None:
        """Define ``o`` para que (sim_x, sim_y) corresponda a (enu_e, enu_n)."""
        c, s = math.cos(self.rotation_rad), math.sin(self.rotation_rad)
        self.origin_x = sim_x - (c * enu_e - s * enu_n)
        self.origin_y = sim_y - (s * enu_e + c * enu_n)
        self.aligned = True
