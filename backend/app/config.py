"""Configuração do backend via variáveis de ambiente (prefixo ``BVT_``).

Todos os parâmetros numéricos que dependem de calibração física (entre-eixos,
ângulo máximo de esterçamento, ganhos dos controladores, ruídos do EKF) estão
aqui para que não fiquem fixos no código. Os valores padrão são pontos de
partida razoáveis e estão documentados em ``backend/README.md`` e
``backend/.env.example``; eles **devem** ser calibrados com dados reais.
"""

from __future__ import annotations

import math
from functools import lru_cache
from typing import Literal

from pydantic import Field, SecretStr, field_validator, model_validator
from pydantic_settings import BaseSettings, SettingsConfigDict


class Settings(BaseSettings):
    """Parâmetros do backend. Ver ``.env.example`` para a descrição de cada um."""

    model_config = SettingsConfigDict(
        env_prefix="BVT_",
        env_file=".env",
        env_file_encoding="utf-8",
        extra="ignore",
    )

    # ------------------------------------------------------------------ servidor
    host: str = "0.0.0.0"
    port: int = Field(8000, ge=1, le=65535)
    log_level: Literal["DEBUG", "INFO", "WARNING", "ERROR"] = "INFO"
    # Token opcional. Se definido, os WebSockets e a API REST exigem
    # ``Authorization: Bearer <token>`` ou ``?token=<token>``.
    auth_token: SecretStr | None = None
    tls_certfile: str | None = None
    tls_keyfile: str | None = None
    max_message_bytes: int = Field(65_536, ge=1_024)
    max_sessions: int = Field(32, ge=1)
    session_idle_timeout_s: float = Field(300.0, gt=0)
    session_reaper_interval_s: float = Field(10.0, gt=0)

    # ------------------------------------------------------------- persistência
    storage_backend: Literal["sqlite", "memory", "none"] = "sqlite"
    sqlite_path: str = "data/beamng_twin.sqlite3"
    storage_queue_size: int = Field(200_000, ge=100)
    storage_batch_size: int = Field(500, ge=1)
    storage_flush_interval_s: float = Field(0.25, gt=0)

    # ------------------------------------------------------ georreferenciamento
    # Latitude/longitude/altitude que correspondem à origem ENU da sessão. Defina com
    # o ponto do mapa do BeamNG cujo (x, y) é conhecido (georreferenciamento do QGIS);
    # assim o mapeamento ENU → mundo do BeamNG é o mesmo em todas as sessões.
    # Vazio = origem no primeiro fix GPS de cada sessão.
    enu_origin_latitude: float | None = Field(None, ge=-90.0, le=90.0)
    enu_origin_longitude: float | None = Field(None, ge=-180.0, le=180.0)
    enu_origin_altitude: float = 0.0

    # ---------------------------------------------------------------- ingestão
    # Unidade de ``obd.speed`` no pacote do app. A proposta (§3.1) indica km/h
    # para o PID 0D, mas o exemplo de telemetria (§4.1) não explicita.
    obd_speed_unit: Literal["km/h", "m/s"] = "km/h"
    # Janela de reordenação: leituras são liberadas ao estimador em ordem de
    # timestamp somente depois de "maturarem" por esta janela.
    reorder_window_ms: int = Field(100, ge=0, le=5_000)
    reorder_buffer_max: int = Field(2_000, ge=10)
    # Timestamps anteriores a 2000-01-01 são considerados inválidos.
    min_valid_timestamp_ms: int = 946_684_800_000
    # Dispersão máxima permitida entre timestamps de sensores do mesmo pacote.
    max_intra_packet_spread_ms: int = Field(10_000, ge=0)
    gps_timeout_ms: int = Field(3_000, ge=1)
    imu_timeout_ms: int = Field(500, ge=1)
    obd_timeout_ms: int = Field(2_000, ge=1)
    clock_offset_window: int = Field(200, ge=5)
    sequence_reset_threshold: int = Field(1_000, ge=1)
    vehicle_send_feedback: bool = False

    # ------------------------------------------------------------ IMU/calibração
    gravity_mps2: float = Field(9.80665, gt=0)
    imu_accel_includes_gravity: bool = True
    # Rotação de montagem: aparelho -> veículo (X frente, Y esquerda, Z cima).
    imu_mount_roll_deg: float = 0.0
    imu_mount_pitch_deg: float = 0.0
    imu_mount_yaw_deg: float = 0.0
    gyro_bias_x: float = 0.0
    gyro_bias_y: float = 0.0
    gyro_bias_z: float = 0.0
    accel_bias_x: float = 0.0
    accel_bias_y: float = 0.0
    accel_bias_z: float = 0.0
    imu_auto_calibration: bool = True
    imu_calibration_samples: int = Field(50, ge=5)
    imu_stationary_gyro_max: float = Field(0.05, gt=0)
    imu_stationary_accel_tolerance: float = Field(0.6, gt=0)
    stationary_speed_mps: float = Field(0.2, ge=0)

    # ------------------------------------------------------------- estimação
    estimator_type: Literal["ekf", "complementary"] = "ekf"
    gps_max_horizontal_accuracy_m: float = Field(50.0, gt=0)
    gps_min_horizontal_accuracy_m: float = Field(1.0, gt=0)
    gps_accuracy_scale: float = Field(1.0, gt=0)
    gps_course_min_speed_mps: float = Field(2.0, ge=0)
    gps_course_sigma_rad: float = Field(0.15, gt=0)
    gps_speed_sigma_mps: float = Field(0.5, gt=0)
    obd_speed_sigma_mps: float = Field(0.4, gt=0)
    gyro_sigma_rad_s: float = Field(0.02, gt=0)
    accel_sigma_mps2: float = Field(0.4, gt=0)
    ekf_q_jerk: float = Field(4.0, gt=0)
    ekf_q_yaw_accel: float = Field(0.5, gt=0)
    ekf_q_lateral_jerk: float = Field(4.0, gt=0)
    ekf_q_position: float = Field(0.05, gt=0)
    # Viés do acelerômetro longitudinal (rampas do campus, montagem): passeio aleatório.
    ekf_q_accel_bias: float = Field(0.1, gt=0)
    ekf_gate_chi2: float = Field(16.0, gt=0)
    estimator_max_step_s: float = Field(0.05, gt=0)
    estimator_reset_gap_s: float = Field(5.0, gt=0)
    comp_heading_tau_s: float = Field(2.0, gt=0)
    comp_speed_tau_s: float = Field(0.5, gt=0)
    comp_position_tau_s: float = Field(1.5, gt=0)
    comp_accel_tau_s: float = Field(0.1, gt=0)

    # ------------------------------------------------------------- trajetória
    # Hyundai HB20 (veículo real e virtual): entre-eixos de 2.530 mm (ficha técnica).
    wheelbase_m: float = Field(2.53, gt=0)
    max_steer_angle_rad: float = Field(0.6, gt=0, lt=math.pi / 2)
    curvature_min_speed_mps: float = Field(1.0, gt=0)
    trajectory_max_points: int = Field(20_000, ge=10)
    trajectory_min_spacing_m: float = Field(0.2, ge=0)
    trajectory_min_interval_s: float = Field(0.05, ge=0)

    # ---------------------------------------------------------------- controle
    control_rate_hz: float = Field(20.0, gt=0, le=200)
    # Circuitos do campus do Inmetro: ~12 km/h e curvas fechadas.
    lookahead_min_m: float = Field(3.0, gt=0)
    lookahead_max_m: float = Field(25.0, gt=0)
    lookahead_gain_s: float = Field(0.6, ge=0)
    steering_sign: int = -1
    steering_rate_limit_rad_s: float = Field(1.5, gt=0)
    steering_filter_tau_s: float = Field(0.05, ge=0)
    pid_kp: float = Field(0.25, ge=0)
    pid_ki: float = Field(0.05, ge=0)
    pid_kd: float = Field(0.02, ge=0)
    pid_derivative_tau_s: float = Field(0.1, ge=0)
    pid_integral_limit: float = Field(0.5, ge=0)
    pid_accel_feedforward: float = Field(0.08, ge=0)
    pid_max_dt_s: float = Field(0.5, gt=0)
    brake_gain: float = Field(1.0, gt=0)
    throttle_brake_deadband: float = Field(0.02, ge=0, lt=1)
    max_throttle: float = Field(1.0, gt=0, le=1)
    max_brake: float = Field(1.0, gt=0, le=1)
    along_track_gain: float = Field(0.2, ge=0)
    max_speed_correction_mps: float = Field(1.0, ge=0)
    stop_speed_mps: float = Field(0.3, ge=0)
    hold_brake: float = Field(0.3, ge=0, le=1)
    safe_brake: float = Field(0.5, ge=0, le=1)

    # ----------------------------------------------------- comandos/simulador
    command_validity_ms: int = Field(100, ge=1)
    # Passos por segundo do modo determinístico do BeamNG (simulador do Inmetro: 60).
    simulation_steps_per_second: int = Field(60, ge=1, le=2_000)
    # ``simulation_dt`` enviado nos comandos; vazio = 1 / simulation_steps_per_second.
    simulation_dt: float | None = Field(None, gt=0)
    max_reference_age_ms: int = Field(1_000, ge=1)
    max_prediction_horizon_ms: int = Field(300, ge=0)
    max_virtual_age_ms: int = Field(500, ge=1)
    sim_alignment: Literal["fixed", "first_fix"] = "fixed"
    sim_origin_x: float = 0.0
    sim_origin_y: float = 0.0
    sim_rotation_deg: float = 0.0
    sim_time_reset_threshold_s: float = Field(1.0, gt=0)
    sim_time_sync_interval_s: float = Field(0.0, ge=0)

    @field_validator("auth_token", "tls_certfile", "tls_keyfile", "simulation_dt", "enu_origin_latitude",
                     "enu_origin_longitude", mode="before")
    @classmethod
    def _empty_is_none(cls, value: object) -> object:
        if isinstance(value, str) and not value.strip():
            return None
        return value

    @field_validator("steering_sign")
    @classmethod
    def _unit_sign(cls, value: int) -> int:
        if value not in (1, -1):
            raise ValueError("steering_sign deve ser 1 ou -1")
        return value

    @model_validator(mode="after")
    def _check_consistency(self) -> "Settings":
        if self.lookahead_max_m < self.lookahead_min_m:
            raise ValueError("lookahead_max_m deve ser >= lookahead_min_m")
        if self.gps_max_horizontal_accuracy_m < self.gps_min_horizontal_accuracy_m:
            raise ValueError("gps_max_horizontal_accuracy_m deve ser >= gps_min_horizontal_accuracy_m")
        if (self.enu_origin_latitude is None) != (self.enu_origin_longitude is None):
            raise ValueError("enu_origin_latitude e enu_origin_longitude devem ser definidos juntos")
        if (self.tls_certfile is None) != (self.tls_keyfile is None):
            raise ValueError("tls_certfile e tls_keyfile devem ser definidos juntos")
        return self

    @property
    def effective_simulation_dt(self) -> float:
        return self.simulation_dt if self.simulation_dt is not None else 1.0 / self.simulation_steps_per_second

    @property
    def fixed_enu_origin(self) -> tuple[float, float, float] | None:
        if self.enu_origin_latitude is None or self.enu_origin_longitude is None:
            return None
        return self.enu_origin_latitude, self.enu_origin_longitude, self.enu_origin_altitude

    @property
    def control_period_s(self) -> float:
        return 1.0 / self.control_rate_hz

    def public_dict(self) -> dict[str, object]:
        """Configuração sem segredos (para o endpoint de diagnóstico)."""
        data = self.model_dump()
        data["auth_token"] = "***" if self.auth_token else None
        return data


@lru_cache(maxsize=1)
def get_settings() -> Settings:
    return Settings()
