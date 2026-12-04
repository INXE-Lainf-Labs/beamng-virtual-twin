"""Interface comum dos estimadores de estado (filtro complementar e EKF)."""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np

from app.models.state import EstimatedState, GpsMeasurement, ImuMeasurement, Measurement, ObdMeasurement
from app.processing.motion_model import IAX, IAY, IPSI, IR, IV, IX, IY, STATE_DIM, propagate


@dataclass(frozen=True, slots=True)
class EstimatorParams:
    max_step_s: float
    reset_gap_s: float
    gps_course_min_speed: float
    gps_max_accuracy: float
    gps_min_accuracy: float
    gps_accuracy_scale: float
    gps_course_sigma: float
    gps_speed_sigma: float
    obd_speed_sigma: float
    gyro_sigma: float
    accel_sigma: float
    # EKF
    q_jerk: float = 4.0
    q_yaw_accel: float = 0.5
    q_lateral_jerk: float = 4.0
    q_position: float = 0.05
    q_accel_bias: float = 0.1
    gate_chi2: float = 16.0
    # complementar
    heading_tau_s: float = 2.0
    speed_tau_s: float = 0.5
    position_tau_s: float = 1.5
    accel_tau_s: float = 0.1

    @classmethod
    def from_settings(cls, s: object) -> "EstimatorParams":
        g = lambda name: getattr(s, name)  # noqa: E731
        return cls(
            max_step_s=g("estimator_max_step_s"),
            reset_gap_s=g("estimator_reset_gap_s"),
            gps_course_min_speed=g("gps_course_min_speed_mps"),
            gps_max_accuracy=g("gps_max_horizontal_accuracy_m"),
            gps_min_accuracy=g("gps_min_horizontal_accuracy_m"),
            gps_accuracy_scale=g("gps_accuracy_scale"),
            gps_course_sigma=g("gps_course_sigma_rad"),
            gps_speed_sigma=g("gps_speed_sigma_mps"),
            obd_speed_sigma=g("obd_speed_sigma_mps"),
            gyro_sigma=g("gyro_sigma_rad_s"),
            accel_sigma=g("accel_sigma_mps2"),
            q_jerk=g("ekf_q_jerk"),
            q_yaw_accel=g("ekf_q_yaw_accel"),
            q_lateral_jerk=g("ekf_q_lateral_jerk"),
            q_position=g("ekf_q_position"),
            q_accel_bias=g("ekf_q_accel_bias"),
            gate_chi2=g("ekf_gate_chi2"),
            heading_tau_s=g("comp_heading_tau_s"),
            speed_tau_s=g("comp_speed_tau_s"),
            position_tau_s=g("comp_position_tau_s"),
            accel_tau_s=g("comp_accel_tau_s"),
        )

    def gps_position_sigma(self, horizontal_accuracy: float | None) -> float:
        if horizontal_accuracy is None:
            return self.gps_max_accuracy
        return min(max(horizontal_accuracy * self.gps_accuracy_scale, self.gps_min_accuracy), self.gps_max_accuracy)


class StateEstimator(ABC):
    """Estimador orientado a eventos: as medições devem chegar em ordem de tempo."""

    name = "base"

    def __init__(self, params: EstimatorParams) -> None:
        self.p = params
        self.x = np.zeros(STATE_DIM)
        self.t: float | None = None
        self.position_valid = False
        self.heading_valid = False
        self.updates = 0
        self.rejected = 0
        self.out_of_order = 0
        self.resets = 0

    @property
    def initialized(self) -> bool:
        return self.t is not None

    def reset(self) -> None:
        self.x = np.zeros(STATE_DIM)
        self.t = None
        self.position_valid = False
        self.heading_valid = False
        self.resets += 1
        self._on_reset()

    def _on_reset(self) -> None:  # pragma: no cover - gancho opcional
        pass

    def process(self, m: Measurement) -> bool:
        """Incorpora uma medição. Retorna False se ela foi ignorada."""
        if self.t is None:
            self.t = m.t
            self._initialize_from(m)
        else:
            dt = m.t - self.t
            if dt < 0:
                self.out_of_order += 1
                return False
            if dt > self.p.reset_gap_s:
                self.reset()
                self.t = m.t
                self._initialize_from(m)
            elif dt > 0:
                self._predict(dt)
                self.t = m.t
        if isinstance(m, GpsMeasurement):
            self._update_gps(m)
        elif isinstance(m, ObdMeasurement):
            self._update_obd(m)
        elif isinstance(m, ImuMeasurement):
            self._update_imu(m)
        self.updates += 1
        return True

    def state(self) -> EstimatedState | None:
        if self.t is None:
            return None
        return self._to_state(self.x, self.t)

    def predict_state(self, t_target: float) -> EstimatedState | None:
        """Previsão (sem alterar o filtro) para ``t_target ≥ t``."""
        if self.t is None:
            return None
        dt = max(0.0, t_target - self.t)
        return self._to_state(propagate(self.x, dt, self.p.max_step_s), self.t + dt)

    def _to_state(self, x: np.ndarray, t: float) -> EstimatedState:
        return EstimatedState(
            t=t,
            x=float(x[IX]),
            y=float(x[IY]),
            v=float(x[IV]),
            psi=float(x[IPSI]),
            r=float(x[IR]),
            ax=float(x[IAX]),
            ay=float(x[IAY]),
            std=self._std(),
            estimator=self.name,
            position_valid=self.position_valid,
            heading_valid=self.heading_valid,
        )

    def _std(self) -> tuple[float, ...]:
        return ()

    def _course_usable(self, m: GpsMeasurement, speed_hint: float) -> bool:
        speed = m.speed if m.speed is not None else speed_hint
        return m.course is not None and speed >= self.p.gps_course_min_speed and math.isfinite(m.course)

    @abstractmethod
    def _initialize_from(self, m: Measurement) -> None: ...

    @abstractmethod
    def _predict(self, dt: float) -> None: ...

    @abstractmethod
    def _update_gps(self, m: GpsMeasurement) -> None: ...

    @abstractmethod
    def _update_obd(self, m: ObdMeasurement) -> None: ...

    @abstractmethod
    def _update_imu(self, m: ImuMeasurement) -> None: ...
