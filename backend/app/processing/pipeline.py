"""Pipeline de processamento do veículo real (fases 2 e 3).

Para cada pacote validado:

1. Normaliza cada leitura (SI, ENU, referencial do veículo) — ``normalizer``.
2. Alimenta a autocalibração estática da IMU (opcional).
3. Insere as medições no buffer de reordenação (dedup + detecção de atraso).
4. Libera, em ordem de timestamp de aquisição, as medições "maduras" para o
   estimador (EKF ou complementar) e para o alinhador temporal.
5. Atualiza a trajetória de referência e a curvatura GPS.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

from app.config import Settings
from app.ingestion.parser import ParsedVehiclePacket
from app.ingestion.reorder_buffer import BufferResult, ReorderBuffer
from app.ingestion.sensor_health import SensorHealthMonitor
from app.models.state import (
    EstimatedState,
    GpsMeasurement,
    ImuMeasurement,
    Measurement,
    ObdMeasurement,
    SensorKind,
    TrajectoryPoint,
)
from app.processing.complementary import ComplementaryFilter
from app.processing.ekf import ExtendedKalmanFilter
from app.processing.estimator_base import EstimatorParams, StateEstimator
from app.processing.imu import ImuCalibration, ImuTransformer, StaticCalibrator, rotation_from_rpy
from app.processing.geodesy import EnuOrigin
from app.processing.normalizer import MeasurementNormalizer
from app.processing.time_alignment import SensorAligner
from app.trajectory.trajectory import ReferenceTrajectory


# Leituras consecutivas classificadas como atrasadas que caracterizam um
# retrocesso do relógio do aparelho (≈ 0,25 s de dados a 100 leituras/s).
CLOCK_DISCONTINUITY_LATE_READINGS = 25


def build_estimator(settings: Settings, kind: str | None = None) -> StateEstimator:
    params = EstimatorParams.from_settings(settings)
    kind = kind or settings.estimator_type
    if kind == "ekf":
        return ExtendedKalmanFilter(params)
    if kind == "complementary":
        return ComplementaryFilter(params)
    raise ValueError(f"estimador desconhecido: {kind}")


def calibration_from_settings(s: Settings) -> ImuCalibration:
    rot = rotation_from_rpy(
        np.radians(s.imu_mount_roll_deg), np.radians(s.imu_mount_pitch_deg), np.radians(s.imu_mount_yaw_deg)
    )
    return ImuCalibration(
        rotation=rot,
        gyro_bias=np.array([s.gyro_bias_x, s.gyro_bias_y, s.gyro_bias_z]),
        accel_bias=np.array([s.accel_bias_x, s.accel_bias_y, s.accel_bias_z]),
        source="config",
    )


@dataclass(slots=True)
class PipelineResult:
    measurements: list[Measurement] = field(default_factory=list)
    rejected: list[tuple[str, int, str]] = field(default_factory=list)  # (sensor, t_ms, motivo)
    processed: list[Measurement] = field(default_factory=list)
    state: EstimatedState | None = None
    trajectory_points: list[TrajectoryPoint] = field(default_factory=list)
    aligned: dict[str, object] | None = None
    calibration_updated: bool = False
    clock_discontinuity: bool = False
    processing_time_ms: float = 0.0


class VehiclePipeline:
    def __init__(self, settings: Settings) -> None:
        self.settings = settings
        self.transformer = ImuTransformer(
            calibration_from_settings(settings), settings.gravity_mps2, settings.imu_accel_includes_gravity
        )
        self.calibrator = (
            StaticCalibrator(
                settings.imu_calibration_samples,
                settings.gravity_mps2,
                settings.imu_stationary_gyro_max,
                settings.imu_stationary_accel_tolerance,
                settings.imu_accel_includes_gravity,
            )
            if settings.imu_auto_calibration
            else None
        )
        origin = settings.fixed_enu_origin
        self.normalizer = MeasurementNormalizer(
            self.transformer,
            settings.obd_speed_unit,
            settings.gps_max_horizontal_accuracy_m,
            EnuOrigin(*origin) if origin is not None else None,
        )
        self.buffer = ReorderBuffer(settings.reorder_window_ms / 1000.0, settings.reorder_buffer_max)
        self.estimator = build_estimator(settings)
        self.trajectory = ReferenceTrajectory(
            settings.wheelbase_m,
            settings.max_steer_angle_rad,
            settings.curvature_min_speed_mps,
            settings.trajectory_max_points,
            settings.trajectory_min_spacing_m,
            settings.trajectory_min_interval_s,
        )
        gaps = {
            "gps": settings.gps_timeout_ms / 1000.0,
            "imu": settings.imu_timeout_ms / 1000.0,
            "obd": settings.obd_timeout_ms / 1000.0,
        }
        self.aligner = SensorAligner(max_gap_s=gaps, max_age_s=gaps)
        self.health = SensorHealthMonitor(settings.gps_timeout_ms, settings.imu_timeout_ms, settings.obd_timeout_ms)
        self._last_speed: tuple[float, float] | None = None  # (t, v) da última velocidade conhecida
        self._consecutive_late = 0
        self.clock_discontinuities = 0

    # ---------------------------------------------------------------- calibração
    def set_calibration(self, calibration: ImuCalibration) -> None:
        self.transformer.calibration = calibration

    def _is_stationary(self, t: float) -> bool:
        if self._last_speed is None:
            return False
        ts, v = self._last_speed
        return abs(t - ts) <= 1.0 and v <= self.settings.stationary_speed_mps

    # ------------------------------------------------------------------ ingestão
    def ingest(self, packet: ParsedVehiclePacket, server_ms: int) -> PipelineResult:
        started = time.perf_counter()
        res = PipelineResult()
        for name, err in packet.sensor_errors.items():
            self.health.record_invalid(SensorKind(name), err)

        new: list[Measurement] = []
        if packet.obd is not None:
            self.health.record_reading(SensorKind.OBD, packet.obd.timestamp, server_ms)
            m_obd = self.normalizer.obd(packet.obd)
            if m_obd.speed is not None:
                self._last_speed = (m_obd.t, m_obd.speed)
            new.append(m_obd)
        if packet.gps is not None:
            self.health.record_reading(SensorKind.GPS, packet.gps.timestamp, server_ms)
            m_gps = self.normalizer.gps(packet.gps)
            if m_gps.speed is not None and (self._last_speed is None or m_gps.t - self._last_speed[0] > 1.0):
                self._last_speed = (m_gps.t, m_gps.speed)
            new.append(m_gps)
        if packet.imu is not None:
            self.health.record_reading(SensorKind.IMU, packet.imu.timestamp, server_ms)
            if self.calibrator is not None:
                acc = packet.imu.accelerometer
                gyr = packet.imu.gyroscope
                done = self.calibrator.offer(
                    (acc.x, acc.y, acc.z) if acc else None,
                    (gyr.x, gyr.y, gyr.z) if gyr else None,
                    self._is_stationary(packet.imu.timestamp / 1000.0),
                )
                if done:
                    self.set_calibration(self.calibrator.apply(self.transformer.calibration))
                    res.calibration_updated = True
            new.append(self.normalizer.imu_measurement(packet.imu))

        for m in new:
            status = self.buffer.push(m)
            if status is BufferResult.LATE:
                self._consecutive_late += 1
                if self._consecutive_late >= CLOCK_DISCONTINUITY_LATE_READINGS:
                    # Muitas leituras seguidas "no passado": o relógio do aparelho
                    # retrocedeu (ex.: ajuste NTP). Reinicia a base de tempo.
                    self._reset_timebase()
                    res.clock_discontinuity = True
                    status = self.buffer.push(m)
            elif status is BufferResult.ACCEPTED:
                self._consecutive_late = 0
            if status is BufferResult.ACCEPTED:
                res.measurements.append(m)
                self.health.record_accepted(m.kind)
            else:
                if status is BufferResult.DUPLICATE:
                    self.health.record_duplicate(m.kind)
                elif status is BufferResult.LATE:
                    self.health.record_late(m.kind)
                res.rejected.append((m.kind.value, m.t_ms, status.value))

        self._run_estimator(self.buffer.pop_ready(), res)
        res.processing_time_ms = (time.perf_counter() - started) * 1000.0
        return res

    def _reset_timebase(self) -> None:
        """Descarta o estado dependente do relógio de aquisição (a origem ENU é mantida)."""
        self.buffer.reset()
        self.estimator.reset()
        self.trajectory.reset()
        self.aligner = SensorAligner(self.aligner.max_gap_s, self.aligner.max_age_s)
        self._last_speed = None
        self._consecutive_late = 0
        self.clock_discontinuities += 1

    def flush(self) -> PipelineResult:
        res = PipelineResult()
        self._run_estimator(self.buffer.flush(), res)
        return res

    def _run_estimator(self, ready: list[Measurement], res: PipelineResult) -> None:
        for m in ready:
            self._feed_aligner(m)
            if not self.estimator.process(m):
                continue
            res.processed.append(m)
            if isinstance(m, GpsMeasurement) and m.east is not None and m.north is not None:
                self.trajectory.gps_curvature.add(m.east, m.north)
            st = self.estimator.state()
            if st is not None:
                p = self.trajectory.append_state(st)
                if p is not None:
                    res.trajectory_points.append(p)
        if res.processed:
            res.state = self.estimator.state()
            if res.state is not None:
                aligned = self.aligner.align(res.state.t)
                res.aligned = {
                    k: {"value": v.value, "quality": v.quality.value, "age_s": v.age_s} for k, v in aligned.items()
                }

    def _feed_aligner(self, m: Measurement) -> None:
        a = self.aligner
        if isinstance(m, GpsMeasurement):
            a.add("gps_east", m.t, m.east)
            a.add("gps_north", m.t, m.north)
            a.add("gps_speed", m.t, m.speed)
        elif isinstance(m, ImuMeasurement):
            a.add("imu_ax", m.t, m.ax)
            a.add("imu_ay", m.t, m.ay)
            a.add("imu_wz", m.t, m.wz)
        elif isinstance(m, ObdMeasurement):
            a.add("obd_speed", m.t, m.speed)

    def reference_state(self, t_target: float, max_horizon_s: float) -> EstimatedState | None:
        """Estado de referência previsto para ``t_target``, com horizonte limitado."""
        st = self.estimator.state()
        if st is None:
            return None
        horizon = min(max(0.0, t_target - st.t), max_horizon_s)
        return self.estimator.predict_state(st.t + horizon)
