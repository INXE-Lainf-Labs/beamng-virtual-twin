"""Converte leituras validadas do app em medições padronizadas (SI, ENU, veículo).

É o **único** ponto onde as unidades de entrada são convertidas, o que evita
conversões duplicadas.
"""

from __future__ import annotations

from app.core.mathutils import compass_deg_to_enu_yaw
from app.models.state import GpsMeasurement, ImuMeasurement, ObdMeasurement
from app.models.telemetry import GpsReading, ImuReading, ObdReading
from app.processing.geodesy import EnuOrigin
from app.processing.imu import ImuTransformer
from app.processing.units import SpeedUnit, ms_to_s, speed_to_mps


class MeasurementNormalizer:
    def __init__(
        self,
        imu_transformer: ImuTransformer,
        obd_speed_unit: SpeedUnit,
        gps_max_horizontal_accuracy_m: float,
        fixed_origin: EnuOrigin | None = None,
    ) -> None:
        self.imu = imu_transformer
        self.obd_speed_unit = obd_speed_unit
        self.gps_max_accuracy = gps_max_horizontal_accuracy_m
        # Origem fixa (georreferenciamento do mapa) ou, se ausente, primeiro fix válido.
        self.origin: EnuOrigin | None = fixed_origin
        self.origin_fixed = fixed_origin is not None

    def set_origin(self, origin: EnuOrigin) -> None:
        self.origin = origin

    def gps(self, r: GpsReading) -> GpsMeasurement:
        accuracy_ok = r.horizontal_accuracy is None or r.horizontal_accuracy <= self.gps_max_accuracy
        if self.origin is None and accuracy_ok:
            # Origem ENU da sessão: primeiro fix GPS com precisão aceitável.
            self.origin = EnuOrigin(r.latitude, r.longitude, r.altitude or 0.0)
        east = north = None
        if self.origin is not None and accuracy_ok:
            east, north, _ = self.origin.to_enu(r.latitude, r.longitude, r.altitude)
        course = compass_deg_to_enu_yaw(r.heading) if r.heading is not None else None
        return GpsMeasurement(
            t=ms_to_s(r.timestamp),
            t_ms=r.timestamp,
            latitude=r.latitude,
            longitude=r.longitude,
            altitude=r.altitude,
            east=east,
            north=north,
            speed=r.speed,  # já em m/s pelo contrato (§3.2)
            course=course,
            horizontal_accuracy=r.horizontal_accuracy,
            speed_accuracy=r.speed_accuracy,
        )

    def imu_measurement(self, r: ImuReading) -> ImuMeasurement:
        ax = ay = az = wx = wy = wz = None
        if r.accelerometer is not None:
            ax, ay, az = self.imu.accel_to_vehicle((r.accelerometer.x, r.accelerometer.y, r.accelerometer.z))
        if r.gyroscope is not None:
            wx, wy, wz = self.imu.gyro_to_vehicle((r.gyroscope.x, r.gyroscope.y, r.gyroscope.z))
        return ImuMeasurement(ms_to_s(r.timestamp), r.timestamp, ax, ay, az, wx, wy, wz)

    def obd(self, r: ObdReading) -> ObdMeasurement:
        speed = speed_to_mps(r.speed, self.obd_speed_unit) if r.speed is not None else None
        return ObdMeasurement(ms_to_s(r.timestamp), r.timestamp, speed, r.rpm, r.throttle_position)
