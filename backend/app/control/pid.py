"""Controlador PID discreto com saturação, anti-windup e derivada filtrada.

    u = Kp·e + Ki·∫e dt − Kd·d(y_f)/dt + u_ff

* Derivada sobre a **medição** filtrada (evita *derivative kick* quando a
  referência muda bruscamente), com passa-baixa de constante ``τ_d``.
* Anti-windup por integração condicional (*clamping*): o integrador não
  acumula quando a saída está saturada e o erro empurra para mais saturação;
  além disso ``|Ki·∫e| ≤ integral_limit``.
* ``dt ≤ 0`` ou ``dt > max_dt``: o passo é tratado como reinício (sem
  integral nem derivada), evitando picos após pausas na comunicação.
"""

from __future__ import annotations

from dataclasses import dataclass

from app.core.mathutils import clamp, lowpass_alpha


@dataclass(frozen=True, slots=True)
class PidParams:
    kp: float
    ki: float
    kd: float
    out_min: float
    out_max: float
    integral_limit: float
    derivative_tau_s: float
    max_dt_s: float


@dataclass(frozen=True, slots=True)
class PidOutput:
    output: float
    p_term: float
    i_term: float
    d_term: float
    saturated: bool


class PidController:
    def __init__(self, params: PidParams) -> None:
        if params.out_min >= params.out_max:
            raise ValueError("out_min deve ser < out_max")
        self.p = params
        self.integral = 0.0
        self._prev_meas: float | None = None
        self._d_filtered = 0.0

    def reset(self) -> None:
        self.integral = 0.0
        self._prev_meas = None
        self._d_filtered = 0.0

    def update(self, setpoint: float, measurement: float, dt: float, feedforward: float = 0.0) -> PidOutput:
        err = setpoint - measurement
        valid_dt = 0.0 < dt <= self.p.max_dt_s
        p_term = self.p.kp * err

        d_term = 0.0
        if valid_dt and self._prev_meas is not None:
            raw = -(measurement - self._prev_meas) / dt
            self._d_filtered += lowpass_alpha(dt, self.p.derivative_tau_s) * (raw - self._d_filtered)
            d_term = self.p.kd * self._d_filtered
        elif not valid_dt:
            self._d_filtered = 0.0
        self._prev_meas = measurement

        i_term = self.p.ki * self.integral
        unsat = p_term + i_term + d_term + feedforward
        if valid_dt and self.p.ki > 0:
            pushing_high = unsat >= self.p.out_max and err > 0
            pushing_low = unsat <= self.p.out_min and err < 0
            if not (pushing_high or pushing_low):
                self.integral += err * dt
                lim = self.p.integral_limit / self.p.ki
                self.integral = clamp(self.integral, -lim, lim)
                i_term = self.p.ki * self.integral
                unsat = p_term + i_term + d_term + feedforward
        out = clamp(unsat, self.p.out_min, self.p.out_max)
        return PidOutput(out, p_term, i_term, d_term, out != unsat)
