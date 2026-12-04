"""Recepção da telemetria virtual: conversão de referencial e controle do tempo simulado.

* Tempo simulado (``simulation_time``) deve ser monotônico dentro da sessão
  (§9.3). Retrocessos pequenos são marcados como não-monotônicos e a amostra
  é descartada; retrocessos maiores que ``reset_threshold`` são tratados
  como reinício da simulação.
* Tempo de passo da simulação = Δ``simulation_time`` entre telemetrias
  consecutivas; fator de tempo real = Δsim / Δ``wall_time``.
* A relação tempo real ↔ tempo simulado é registrada a cada amostra.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum

from app.models.simulator import VirtualTelemetry
from app.models.state import VirtualState
from app.simulator.frames import SimFrameMapping


class SimTimeStatus(StrEnum):
    FIRST = "first"
    OK = "ok"
    REPEATED = "repeated"
    NON_MONOTONIC = "non_monotonic"
    RESET = "reset"


@dataclass(frozen=True, slots=True)
class SimTimeResult:
    status: SimTimeStatus
    step_s: float | None
    wall_step_ms: int | None
    real_time_factor: float | None


class SimTimeTracker:
    def __init__(self, reset_threshold_s: float) -> None:
        self.reset_threshold_s = reset_threshold_s
        self.last_sim_time: float | None = None
        self.last_wall_ms: int | None = None
        self.non_monotonic = 0
        self.resets = 0
        self.repeated = 0

    def observe(self, sim_time: float, wall_ms: int) -> SimTimeResult:
        if self.last_sim_time is None:
            self.last_sim_time, self.last_wall_ms = sim_time, wall_ms
            return SimTimeResult(SimTimeStatus.FIRST, None, None, None)
        step = sim_time - self.last_sim_time
        if step < -self.reset_threshold_s:
            self.resets += 1
            self.last_sim_time, self.last_wall_ms = sim_time, wall_ms
            return SimTimeResult(SimTimeStatus.RESET, None, None, None)
        if step < 0:
            self.non_monotonic += 1
            return SimTimeResult(SimTimeStatus.NON_MONOTONIC, step, None, None)
        if step == 0:
            self.repeated += 1
            return SimTimeResult(SimTimeStatus.REPEATED, 0.0, None, None)
        wall_step = wall_ms - (self.last_wall_ms or wall_ms)
        rtf = step / (wall_step / 1000.0) if wall_step > 0 else None
        self.last_sim_time, self.last_wall_ms = sim_time, wall_ms
        return SimTimeResult(SimTimeStatus.OK, step, wall_step, rtf)


def to_virtual_state(msg: VirtualTelemetry, mapping: SimFrameMapping, received_ms: int) -> VirtualState:
    vs = msg.vehicle_state
    e, n = mapping.sim_to_enu(vs.position.x, vs.position.y)
    psi = mapping.yaw_sim_to_enu(vs.orientation.yaw)
    vx_e, vy_n = mapping.vec_sim_to_enu(vs.velocity.x, vs.velocity.y)
    # Velocidade longitudinal com sinal: projeção da velocidade no rumo do veículo.
    v_long = vx_e * math.cos(psi) + vy_n * math.sin(psi)
    return VirtualState(
        simulation_time=msg.simulation_time,
        wall_time_ms=msg.wall_time,
        received_ms=received_ms,
        sequence=msg.sequence,
        x=e,
        y=n,
        psi=psi,
        v=v_long,
        vx_world=vs.velocity.x,
        vy_world=vs.velocity.y,
        ax=vs.acceleration.longitudinal if vs.acceleration else None,
        ay=vs.acceleration.lateral if vs.acceleration else None,
        r=vs.yaw_rate,
        sim_x=vs.position.x,
        sim_y=vs.position.y,
        sim_yaw=vs.orientation.yaw,
        controls_applied=msg.controls_applied.model_dump() if msg.controls_applied else None,
    )
