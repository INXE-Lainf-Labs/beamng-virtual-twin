"""Filtro complementar (primeira etapa da fusão sensorial, proposta §5.4).

Para cada grandeza, a parte de alta frequência vem da integração de um sensor
inercial e a de baixa frequência de um sensor absoluto:

* Orientação: ``ψ ← ψ + r·Δt`` (giroscópio); a cada rumo GPS válido,
  ``ψ ← ψ + α_ψ·wrap(ψ_gps − ψ)`` com ``α = 1 − exp(−Δt_med/τ_ψ)``.
* Velocidade: ``v ← v + ax·Δt`` (acelerômetro); a cada velocidade OBD
  (referência) ``v ← v + α_v·(v_obd − v)``. A velocidade GPS só é usada se a
  OBD estiver indisponível.
* Posição: integração ``x += v·cosψ·Δt``, ``y += v·sinψ·Δt``; a cada fix GPS
  ``p ← p + α_p·(p_gps − p)``.
* ``r``, ``ax`` e ``ay`` são as leituras da IMU passadas por um passa-baixa de
  1ª ordem (``τ_a``).

As constantes de tempo τ definem a frequência de corte do complementar
(``f_c = 1/(2πτ)``).
"""

from __future__ import annotations

import math

from app.core.mathutils import LowPassFilter, lowpass_alpha, wrap_angle
from app.models.state import GpsMeasurement, ImuMeasurement, Measurement, ObdMeasurement
from app.processing.estimator_base import EstimatorParams, StateEstimator
from app.processing.motion_model import IAX, IAY, IPSI, IR, IV, IX, IY, propagate


class ComplementaryFilter(StateEstimator):
    name = "complementary"

    def __init__(self, params: EstimatorParams) -> None:
        super().__init__(params)
        self._lp_r = LowPassFilter(params.accel_tau_s)
        self._lp_ax = LowPassFilter(params.accel_tau_s)
        self._lp_ay = LowPassFilter(params.accel_tau_s)
        self._last_imu_t: float | None = None
        self._last_obd_t: float | None = None
        self._last_gps_t: float | None = None
        self._last_course_t: float | None = None
        self._speed_valid = False

    def _on_reset(self) -> None:
        for f in (self._lp_r, self._lp_ax, self._lp_ay):
            f.reset()
        self._last_imu_t = self._last_obd_t = self._last_gps_t = self._last_course_t = None
        self._speed_valid = False

    def _initialize_from(self, m: Measurement) -> None:
        pass

    def _predict(self, dt: float) -> None:
        self.x = propagate(self.x, dt, self.p.max_step_s)

    def _obd_recent(self, t: float) -> bool:
        return self._last_obd_t is not None and t - self._last_obd_t <= 2.0

    def _blend_speed(self, measured: float, t: float, last_t: float | None) -> None:
        if not self._speed_valid:
            self.x[IV] = measured
            self._speed_valid = True
            return
        a = lowpass_alpha(t - last_t, self.p.speed_tau_s) if last_t is not None else 1.0
        self.x[IV] += a * (measured - self.x[IV])

    def _update_obd(self, m: ObdMeasurement) -> None:
        if m.speed is None:
            return
        self._blend_speed(m.speed, m.t, self._last_obd_t)
        self._last_obd_t = m.t

    def _update_gps(self, m: GpsMeasurement) -> None:
        last_gps = self._last_gps_t
        if m.east is not None and m.north is not None:
            if not self.position_valid:
                self.x[IX], self.x[IY] = m.east, m.north
                self.position_valid = True
            else:
                a = lowpass_alpha(m.t - last_gps, self.p.position_tau_s) if last_gps is not None else 1.0
                self.x[IX] += a * (m.east - self.x[IX])
                self.x[IY] += a * (m.north - self.x[IY])
        if m.speed is not None and not self._obd_recent(m.t):
            self._blend_speed(m.speed, m.t, last_gps)
        self._last_gps_t = m.t
        if self._course_usable(m, float(self.x[IV])):
            assert m.course is not None
            if not self.heading_valid:
                self.x[IPSI] = m.course
                self.heading_valid = True
            else:
                last = self._last_course_t
                a = lowpass_alpha(m.t - last, self.p.heading_tau_s) if last is not None else 1.0
                self.x[IPSI] = wrap_angle(self.x[IPSI] + a * wrap_angle(m.course - self.x[IPSI]))
            self._last_course_t = m.t

    def _update_imu(self, m: ImuMeasurement) -> None:
        dt = (m.t - self._last_imu_t) if self._last_imu_t is not None else 0.0
        if m.wz is not None and math.isfinite(m.wz):
            self.x[IR] = self._lp_r.update(m.wz, dt)
        if m.ax is not None and m.ay is not None:
            self.x[IAX] = self._lp_ax.update(m.ax, dt)
            self.x[IAY] = self._lp_ay.update(m.ay, dt)
        self._last_imu_t = m.t
