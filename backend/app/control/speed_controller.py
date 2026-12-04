"""Controle longitudinal: PID de velocidade → acelerador e freio (proposta §7.3).

Velocidade-alvo com correção do erro espacial longitudinal (§10.2,
"correção de erros espaciais"):

    v_alvo = v_ref + clamp(k_s · e_long, −Δv_max, +Δv_max),  v_alvo ≥ 0

Saída do PID ``u ∈ [−1, 1]`` com *feedforward* da aceleração longitudinal de
referência ``u_ff = k_ff · ax_ref``:

* ``u > +deadband`` ⇒ ``throttle = min(u, throttle_max)``, ``brake = 0``;
* ``u < −deadband`` ⇒ ``brake = min(−u·k_b, brake_max)``, ``throttle = 0``;
* zona morta ⇒ ambos 0.

Acelerador e freio **nunca** são positivos ao mesmo tempo. Com a referência
parada e o veículo virtual quase parado, aplica-se ``hold_brake`` para mantê-lo
imóvel (o integrador é zerado para não acumular).
"""

from __future__ import annotations

from dataclasses import dataclass

from app.control.pid import PidController, PidParams
from app.core.mathutils import clamp


@dataclass(frozen=True, slots=True)
class SpeedControllerParams:
    pid: PidParams
    accel_feedforward: float
    brake_gain: float
    deadband: float
    max_throttle: float
    max_brake: float
    along_track_gain: float
    max_speed_correction: float
    stop_speed: float
    hold_brake: float


@dataclass(frozen=True, slots=True)
class LongitudinalOutput:
    throttle: float
    brake: float
    target_speed: float
    u: float
    holding: bool


class SpeedController:
    def __init__(self, params: SpeedControllerParams) -> None:
        self.p = params
        self.pid = PidController(params.pid)

    def reset(self) -> None:
        self.pid.reset()

    def target_speed(self, v_ref: float, longitudinal_error: float) -> float:
        corr = clamp(
            self.p.along_track_gain * longitudinal_error, -self.p.max_speed_correction, self.p.max_speed_correction
        )
        return max(0.0, v_ref + corr)

    def compute(
        self,
        v_ref: float,
        v_virtual: float,
        dt: float,
        ax_ref: float = 0.0,
        longitudinal_error: float = 0.0,
    ) -> LongitudinalOutput:
        if v_ref <= self.p.stop_speed and abs(v_virtual) <= self.p.stop_speed:
            self.pid.reset()
            return LongitudinalOutput(0.0, self.p.hold_brake, 0.0, -self.p.hold_brake, True)
        target = self.target_speed(v_ref, longitudinal_error)
        out = self.pid.update(target, v_virtual, dt, feedforward=self.p.accel_feedforward * ax_ref)
        u = out.output
        throttle = brake = 0.0
        if u > self.p.deadband:
            throttle = min(u, self.p.max_throttle)
        elif u < -self.p.deadband:
            brake = min(-u * self.p.brake_gain, self.p.max_brake)
        return LongitudinalOutput(throttle, brake, target, u, False)
