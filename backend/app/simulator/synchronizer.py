"""Ciclo de sincronização real ↔ virtual (proposta §10).

A cada período de controle (``BVT_CONTROL_RATE_HZ``):

1. Verifica a validade do estado de referência (idade ≤ ``max_reference_age``)
   e da telemetria virtual (idade ≤ ``max_virtual_age``).
2. Prevê o estado de referência para "agora + latência estimada do simulador"
   (compensação de atraso), limitado a ``max_prediction_horizon``.
3. Compara o estado virtual com o estado real **no mesmo instante** (estado
   real interpolado na trajetória ou previsto para o instante do estado
   virtual) e no mesmo referencial (ENU) → erros e indicadores.
4. Atualiza Pure Pursuit (direção) e PID (velocidade, com correção do erro
   longitudinal) e gera o ``control_command``.

Modos de saída:

* ``track``: controle normal em malha fechada.
* ``hold``: referência e veículo virtual parados (freio de estacionamento leve).
* ``safe``: referência ausente/antiga — acelerador 0 e ``safe_brake`` (o comando
  não depende de estado algum, apenas leva o veículo virtual a uma condição
  segura).
* sem comando (``None``): simulador desconectado ou telemetria virtual
  ausente/antiga, quando não há como fechar a malha. O cliente aplica então a
  sua própria política de último comando válido/expiração (§8.5).
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field, replace

from app.config import Settings
from app.control.commands import build_command, steering_to_normalized
from app.control.pid import PidParams
from app.control.pure_pursuit import PurePursuitController, PurePursuitParams
from app.control.speed_controller import SpeedController, SpeedControllerParams
from app.control.state_comparison import compare_states
from app.models.simulator import ControlCommand
from app.models.state import EstimatedState, SyncErrors, VirtualState
from app.trajectory.trajectory import ReferenceTrajectory


@dataclass(slots=True)
class ControlDecision:
    mode: str
    command: ControlCommand | None
    reason: str = ""
    errors: SyncErrors | None = None
    reference_age_ms: float | None = None
    debug: dict[str, object] = field(default_factory=dict)


def controllers_from_settings(s: Settings) -> tuple[PurePursuitController, SpeedController]:
    pp = PurePursuitController(
        PurePursuitParams(
            wheelbase_m=s.wheelbase_m,
            max_steer_angle_rad=s.max_steer_angle_rad,
            lookahead_min_m=s.lookahead_min_m,
            lookahead_max_m=s.lookahead_max_m,
            lookahead_gain_s=s.lookahead_gain_s,
            steering_rate_limit_rad_s=s.steering_rate_limit_rad_s,
            steering_filter_tau_s=s.steering_filter_tau_s,
        )
    )
    sc = SpeedController(
        SpeedControllerParams(
            pid=PidParams(
                kp=s.pid_kp,
                ki=s.pid_ki,
                kd=s.pid_kd,
                out_min=-1.0,
                out_max=1.0,
                integral_limit=s.pid_integral_limit,
                derivative_tau_s=s.pid_derivative_tau_s,
                max_dt_s=s.pid_max_dt_s,
            ),
            accel_feedforward=s.pid_accel_feedforward,
            brake_gain=s.brake_gain,
            deadband=s.throttle_brake_deadband,
            max_throttle=s.max_throttle,
            max_brake=s.max_brake,
            along_track_gain=s.along_track_gain,
            max_speed_correction=s.max_speed_correction_mps,
            stop_speed=s.stop_speed_mps,
            hold_brake=s.hold_brake,
        )
    )
    return pp, sc


class Synchronizer:
    def __init__(self, settings: Settings, session_id: str) -> None:
        self.s = settings
        self.session_id = session_id
        self.steering, self.speed = controllers_from_settings(settings)
        self.sequence = 0
        self._last_step_ms: int | None = None
        self._last_steer_cmd = 0.0

    def reset_controllers(self) -> None:
        self.steering.reset()
        self.speed.reset()
        self._last_step_ms = None

    def _next_sequence(self) -> int:
        seq = self.sequence
        self.sequence += 1
        return seq

    def _command(self, now_ms: int, ref_ts_ms: int, steering: float, throttle: float, brake: float) -> ControlCommand:
        return build_command(
            self.session_id,
            self._next_sequence(),
            ref_ts_ms,
            now_ms,
            self.s.command_validity_ms,
            self.s.effective_simulation_dt,
            steering,
            throttle,
            brake,
        )

    def safe_command(self, now_ms: int, ref_ts_ms: int | None) -> ControlCommand:
        self.reset_controllers()
        return self._command(now_ms, ref_ts_ms if ref_ts_ms is not None else now_ms, 0.0, 0.0, self.s.safe_brake)

    def step(
        self,
        now_ms: int,
        reference: EstimatedState | None,
        reference_age_ms: float | None,
        predict: Callable[[float], EstimatedState | None],
        trajectory: ReferenceTrajectory,
        virtual: VirtualState | None,
        virtual_age_ms: float | None,
        virtual_device_t: float | None,
        latency_compensation_ms: float,
    ) -> ControlDecision:
        dt = (now_ms - self._last_step_ms) / 1000.0 if self._last_step_ms is not None else 0.0
        self._last_step_ms = now_ms

        if virtual is None or virtual_age_ms is None or virtual_age_ms > self.s.max_virtual_age_ms:
            self.reset_controllers()
            return ControlDecision("no_virtual", None, "telemetria virtual ausente ou antiga")

        ref_ok = (
            reference is not None
            and reference.position_valid
            and reference_age_ms is not None
            and 0 <= reference_age_ms <= self.s.max_reference_age_ms
        )
        if not ref_ok:
            ts = reference.t_ms if reference is not None else None
            return ControlDecision("safe", self.safe_command(now_ms, ts), "referência ausente, inválida ou antiga",
                                   reference_age_ms=reference_age_ms)
        assert reference is not None and reference_age_ms is not None

        # Compensação de atraso: prevê a referência para agora + latência do simulador.
        horizon_ms = min(reference_age_ms + latency_compensation_ms, self.s.max_prediction_horizon_ms)
        ref_now = predict(reference.t + horizon_ms / 1000.0) or reference
        if not _finite(ref_now.x, ref_now.y, ref_now.v, ref_now.psi, ref_now.ax,
                       virtual.x, virtual.y, virtual.v, virtual.psi):
            return ControlDecision("safe", self.safe_command(now_ms, reference.t_ms), "estado com valores não finitos",
                                   reference_age_ms=reference_age_ms)

        # Erros no mesmo instante: estado real no instante do estado virtual.
        errors = None
        if virtual_device_t is not None:
            p = trajectory.state_at(virtual_device_t)
            if p is not None:
                errors = compare_states(p.t, p.x, p.y, p.psi, p.v, p.ax, p.ay, p.r, virtual)
            else:
                ref_v = predict(min(virtual_device_t, reference.t + self.s.max_prediction_horizon_ms / 1000.0))
                if ref_v is not None and abs(ref_v.t - virtual_device_t) < 1e-3:
                    errors = compare_states(ref_v.t, ref_v.x, ref_v.y, ref_v.psi, ref_v.v, ref_v.ax, ref_v.ay,
                                            ref_v.r, virtual)
        if errors is not None and not reference.heading_valid:
            # Rumo da referência ainda não observável (veículo parado desde o início).
            errors = replace(errors, epsi=None)
        tracking = compare_states(ref_now.t, ref_now.x, ref_now.y, ref_now.psi, ref_now.v, ref_now.ax, ref_now.ay,
                                  ref_now.r, virtual)

        stopped = ref_now.v <= self.s.stop_speed_mps and abs(virtual.v) <= self.s.stop_speed_mps
        lon = self.speed.compute(ref_now.v, virtual.v, dt, ref_now.ax, tracking.longitudinal_error)

        debug: dict[str, object] = {
            "target_speed": lon.target_speed,
            "u": lon.u,
            "tracking_long_err": tracking.longitudinal_error,
            "tracking_lat_err": tracking.lateral_error,
            "horizon_ms": horizon_ms,
        }
        if stopped:
            steer_cmd = self._last_steer_cmd
            mode = "hold"
        else:
            out = self.steering.compute(
                trajectory, virtual.x, virtual.y, virtual.psi, virtual.v, dt,
                fallback_pose=(ref_now.x, ref_now.y, ref_now.psi) if reference.heading_valid else None,
            )
            if out is None:
                steer_cmd = self._last_steer_cmd
                debug["steering"] = "sem alvo (trajetória insuficiente)"
            else:
                steer_cmd = steering_to_normalized(out.delta, self.s.max_steer_angle_rad, self.s.steering_sign)
                debug.update({"delta": out.delta, "alpha": out.alpha, "lookahead": out.lookahead,
                              "extrapolated": out.extrapolated})
            mode = "track"
        self._last_steer_cmd = steer_cmd
        cmd = self._command(now_ms, ref_now.t_ms, steer_cmd, lon.throttle, lon.brake)
        return ControlDecision(mode, cmd, "", errors, reference_age_ms, debug)


def _finite(*values: float) -> bool:
    return all(math.isfinite(v) for v in values)
