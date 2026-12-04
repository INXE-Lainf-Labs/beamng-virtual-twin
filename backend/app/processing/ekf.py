"""Extended Kalman Filter para ``X = [x, y, v, ψ, r, ax, ay]ᵀ`` (proposta §5.4).

Predição
--------
Modelo ``f`` e Jacobiana ``F`` em ``processing/motion_model.py``. A covariância
é propagada em subpassos ``h``: ``P ← F P Fᵀ + Q(h)``.

Ruído de processo ``Q(h)`` (modelo de ruído branco contínuo discretizado):

* cadeia ``[v, ax]`` dirigida por *jerk* branco de densidade ``q_j``:
  ``Q[v,v] = q_j h³/3``, ``Q[v,ax] = q_j h²/2``, ``Q[ax,ax] = q_j h``;
* cadeia ``[ψ, r]`` dirigida por aceleração de guinada de densidade ``q_r``
  (mesma estrutura);
* ``ay``: passeio aleatório, ``Q[ay,ay] = q_ay h``;
* ``x``, ``y``: termo pequeno ``q_p h`` que absorve erros do modelo
  (deriva lateral, discretização);
* ``b_ax`` (estado auxiliar, viés do acelerômetro longitudinal): passeio aleatório,
  ``Q[b,b] = q_b h``.

Medições (cada uma processada no seu próprio timestamp)
-------------------------------------------------------
============================  ======================  ===================================
Medição                       h(X)                    R
============================  ======================  ===================================
GPS posição (E, N)            [x, y]                  σ_h² I, σ_h = clamp(acc·escala)
GPS velocidade                v                       speed_accuracy² ou σ_vgps²
GPS rumo (se v ≥ v_min)       ψ (inovação com wrap)   σ_ψgps²
OBD velocidade (referência)   v                       σ_obd²
Giroscópio Z (veículo)        r                       σ_gyro²
Acelerômetro X, Y (veículo)   [ax + b_ax, ay]         σ_acc² I
============================  ======================  ===================================

A velocidade OBD (referência) **não** passa pelo gating: ela sempre corrige ``v``.

Atualização com forma de Joseph ``P = (I−KH) P (I−KH)ᵀ + K R Kᵀ`` (numericamente
estável) e *gating* pela distância de Mahalanobis ``yᵀ S⁻¹ y > χ²``. Após
``MAX_CONSECUTIVE_REJECTIONS`` rejeições seguidas do mesmo tipo de medição, a
variância das componentes medidas é inflada em ``innovação²`` e a medição é
aceita, para que o filtro não fique "preso" após uma longa ausência de sensor
ou uma divergência.

Hipóteses: veículo em movimento para frente (a velocidade OBD não tem sinal),
deriva lateral desprezível (rumo GPS ≈ ψ), pista aproximadamente plana.
"""

from __future__ import annotations

import math

import numpy as np

from app.core.mathutils import wrap_angle
from app.models.state import GpsMeasurement, ImuMeasurement, Measurement, ObdMeasurement
from app.processing.estimator_base import EstimatorParams, StateEstimator
from app.processing.motion_model import IAX, IAY, IPSI, IR, IV, IX, IY, STATE_DIM, jacobian, step

# Estado auxiliar interno: viés do acelerômetro longitudinal (b_ax). Absorve a
# componente da gravidade em rampas (g·sen θ) e desalinhamentos de montagem. Não faz
# parte do estado exposto (X da proposta), mas é necessário para que um offset
# persistente não faça v divergir; o OBD (referência de v) o torna observável.
IBAX = STATE_DIM
EKF_DIM = STATE_DIM + 1

MAX_CONSECUTIVE_REJECTIONS = 5

# Covariância inicial (estado desconhecido): posição ±100 m, v ±10 m/s,
# ψ ±π, r ±1 rad/s, acelerações ±3 m/s².
_P0 = np.diag([100.0**2, 100.0**2, 10.0**2, math.pi**2, 1.0, 3.0**2, 3.0**2, 1.0**2])


class ExtendedKalmanFilter(StateEstimator):
    name = "ekf"

    def __init__(self, params: EstimatorParams) -> None:
        super().__init__(params)
        self.x = np.zeros(EKF_DIM)
        self.P = _P0.copy()
        self._consecutive_rejections: dict[str, int] = {}
        self.last_nis: dict[str, float] = {}
        self.forced_accepts = 0

    def _on_reset(self) -> None:
        self.x = np.zeros(EKF_DIM)
        self.P = _P0.copy()
        self._consecutive_rejections.clear()

    def _initialize_from(self, m: Measurement) -> None:
        self.P = _P0.copy()

    # ------------------------------------------------------------- predição
    def _process_noise(self, h: float) -> np.ndarray:
        q = np.zeros((EKF_DIM, EKF_DIM))
        for i_pos, i_rate, dens in ((IV, IAX, self.p.q_jerk), (IPSI, IR, self.p.q_yaw_accel)):
            q[i_pos, i_pos] += dens * h**3 / 3.0
            q[i_pos, i_rate] += dens * h**2 / 2.0
            q[i_rate, i_pos] += dens * h**2 / 2.0
            q[i_rate, i_rate] += dens * h
        q[IAY, IAY] += self.p.q_lateral_jerk * h
        q[IX, IX] += self.p.q_position * h
        q[IY, IY] += self.p.q_position * h
        q[IBAX, IBAX] += self.p.q_accel_bias * h
        return q

    def _predict(self, dt: float) -> None:
        remaining = dt
        while remaining > 1e-12:
            h = min(self.p.max_step_s, remaining)
            f = np.eye(EKF_DIM)
            f[:STATE_DIM, :STATE_DIM] = jacobian(self.x, h)
            self.x = step(self.x, h)
            self.P = f @ self.P @ f.T + self._process_noise(h)
            remaining -= h
        self.P = 0.5 * (self.P + self.P.T)

    # ----------------------------------------------------------- atualização
    def _update(
        self,
        kind: str,
        z: np.ndarray,
        idx: list[int],
        r_diag: list[float],
        angle_rows: tuple[int, ...] = (),
        gate: bool = True,
        extra: tuple[tuple[int, int], ...] = (),
    ) -> bool:
        """Atualização linear ``z = H·X``; ``extra`` acrescenta termos (linha, coluna) = 1 em H."""
        h_mat = np.zeros((len(idx), EKF_DIM))
        for row, col in enumerate(idx):
            h_mat[row, col] = 1.0
        for row, col in extra:
            h_mat[row, col] = 1.0
        innov = z - h_mat @ self.x
        for row in angle_rows:
            innov[row] = wrap_angle(innov[row])
        r_mat = np.diag(r_diag)
        s = h_mat @ self.P @ h_mat.T + r_mat
        s_inv = np.linalg.inv(s)
        nis = float(innov @ s_inv @ innov)
        self.last_nis[kind] = nis
        if gate and nis > self.p.gate_chi2:
            n = self._consecutive_rejections.get(kind, 0) + 1
            self._consecutive_rejections[kind] = n
            if n <= MAX_CONSECUTIVE_REJECTIONS:
                self.rejected += 1
                return False
            # Discordância persistente: o estado é que está errado. Infla a
            # incerteza das componentes medidas para que a medição seja absorvida.
            self.forced_accepts += 1
            for row, col in enumerate(idx):
                self.P[col, col] += float(innov[row]) ** 2
            s = h_mat @ self.P @ h_mat.T + r_mat
            s_inv = np.linalg.inv(s)
        self._consecutive_rejections[kind] = 0
        k = self.P @ h_mat.T @ s_inv
        self.x = self.x + k @ innov
        self.x[IPSI] = wrap_angle(self.x[IPSI])
        i_kh = np.eye(EKF_DIM) - k @ h_mat
        self.P = i_kh @ self.P @ i_kh.T + k @ r_mat @ k.T
        self.P = 0.5 * (self.P + self.P.T)
        return True

    def _hard_set(self, idx: list[int], values: list[float], variances: list[float]) -> None:
        """Inicializa componentes diretamente (descorrelacionando-as das demais)."""
        for i, val, var in zip(idx, values, variances, strict=True):
            self.x[i] = val
            self.P[i, :] = 0.0
            self.P[:, i] = 0.0
            self.P[i, i] = var

    def _update_gps(self, m: GpsMeasurement) -> None:
        if m.east is not None and m.north is not None:
            sigma = self.p.gps_position_sigma(m.horizontal_accuracy)
            if not self.position_valid:
                self._hard_set([IX, IY], [m.east, m.north], [sigma**2, sigma**2])
                self.position_valid = True
            else:
                self._update("gps_position", np.array([m.east, m.north]), [IX, IY], [sigma**2, sigma**2])
        if m.speed is not None:
            sig = m.speed_accuracy if m.speed_accuracy else self.p.gps_speed_sigma
            self._update("gps_speed", np.array([m.speed]), [IV], [max(sig, 0.05) ** 2])
        if self._course_usable(m, float(self.x[IV])):
            assert m.course is not None
            if not self.heading_valid:
                self._hard_set([IPSI], [m.course], [self.p.gps_course_sigma**2])
                self.heading_valid = True
            else:
                self._update("gps_course", np.array([m.course]), [IPSI], [self.p.gps_course_sigma**2], (0,))

    def _update_obd(self, m: ObdMeasurement) -> None:
        if m.speed is not None:
            # Referência de velocidade (proposta §5.4): não passa pelo gating. Rejeitá-la
            # permitiria que um viés persistente do acelerômetro (ex.: rampa) fizesse a
            # velocidade estimada divergir sem correção.
            self._update("obd_speed", np.array([m.speed]), [IV], [self.p.obd_speed_sigma**2], gate=False)

    def _update_imu(self, m: ImuMeasurement) -> None:
        if m.wz is not None:
            self._update("gyro", np.array([m.wz]), [IR], [self.p.gyro_sigma**2])
        if m.ax is not None and m.ay is not None:
            # f_x = ax + b_ax (viés/gravidade em rampa); f_y = ay
            self._update("accel", np.array([m.ax, m.ay]), [IAX, IAY], [self.p.accel_sigma**2] * 2,
                         extra=((0, IBAX),))

    def _std(self) -> tuple[float, ...]:
        return tuple(float(math.sqrt(max(v, 0.0))) for v in np.diag(self.P)[:STATE_DIM])

    @property
    def accel_bias(self) -> float:
        """Viés estimado do acelerômetro longitudinal (m/s²)."""
        return float(self.x[IBAX])

    @property
    def heading_std(self) -> float:
        return math.sqrt(max(self.P[IPSI, IPSI], 0.0))
