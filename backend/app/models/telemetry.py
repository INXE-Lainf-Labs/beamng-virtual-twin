"""Contrato do pacote de telemetria enviado pelo aplicativo Flutter (proposta §4.1).

Os nomes dos campos seguem exatamente o exemplo da proposta. Campos que
aparecem nas tabelas de aquisição (§3.1/§3.2) mas não no exemplo
(``altitude``, ``speed_accuracy``) são aceitos como **opcionais**; todos os
demais campos desconhecidos são ignorados pela validação, mas o JSON original
é preservado integralmente na camada de persistência.

Unidades recebidas (antes da padronização feita em ``processing/units.py``):

* ``gps.timestamp``/``imu.timestamp``/``obd.timestamp``: ms desde a época Unix
  (relógio do smartphone).
* ``gps.latitude``/``gps.longitude``: graus (WGS-84).
* ``gps.speed``: m/s; ``gps.heading``: graus (rumo, horário a partir do Norte).
* ``gps.horizontal_accuracy``: m.
* ``imu.accelerometer``: m/s²; ``imu.gyroscope``: rad/s.
* ``obd.speed``: km/h ou m/s, conforme ``BVT_OBD_SPEED_UNIT`` (ver README).
* ``obd.rpm``: rpm; ``obd.throttle_position``: %.
"""

from __future__ import annotations

import re
from typing import Annotated

from pydantic import BaseModel, ConfigDict, Field, StrictInt, field_validator, model_validator

SESSION_ID_PATTERN = re.compile(r"^[A-Za-z0-9_\-.]{1,64}$")

TimestampMs = Annotated[StrictInt, Field(gt=0, lt=10**14)]

_SENSOR_CONFIG = ConfigDict(allow_inf_nan=False, extra="ignore", frozen=True)


class Vector3(BaseModel):
    model_config = _SENSOR_CONFIG

    x: float
    y: float
    z: float


class GpsReading(BaseModel):
    model_config = _SENSOR_CONFIG

    timestamp: TimestampMs
    latitude: float = Field(ge=-90.0, le=90.0)
    longitude: float = Field(ge=-180.0, le=180.0)
    altitude: float | None = Field(default=None, ge=-1_000.0, le=20_000.0)
    speed: float | None = Field(default=None, ge=0.0, le=150.0)
    heading: float | None = Field(default=None, ge=0.0, le=360.0)
    horizontal_accuracy: float | None = Field(default=None, ge=0.0, le=10_000.0)
    speed_accuracy: float | None = Field(default=None, ge=0.0, le=100.0)


class ImuReading(BaseModel):
    model_config = _SENSOR_CONFIG

    timestamp: TimestampMs
    accelerometer: Vector3 | None = None
    gyroscope: Vector3 | None = None

    @model_validator(mode="after")
    def _has_data(self) -> "ImuReading":
        if self.accelerometer is None and self.gyroscope is None:
            raise ValueError("leitura IMU sem acelerômetro e sem giroscópio")
        for name, vec, limit in (
            ("accelerometer", self.accelerometer, 200.0),
            ("gyroscope", self.gyroscope, 50.0),
        ):
            if vec is not None and max(abs(vec.x), abs(vec.y), abs(vec.z)) > limit:
                raise ValueError(f"{name} fora da faixa física plausível (|v| <= {limit})")
        return self


class ObdReading(BaseModel):
    model_config = _SENSOR_CONFIG

    timestamp: TimestampMs
    speed: float | None = Field(default=None, ge=0.0, le=500.0)
    rpm: float | None = Field(default=None, ge=0.0, le=20_000.0)
    throttle_position: float | None = Field(default=None, ge=0.0, le=100.0)


class TelemetryEnvelope(BaseModel):
    """Campos de identificação do pacote; os blocos de sensores são validados à parte.

    A validação independente de cada sensor permite que um bloco inválido
    (por exemplo, um GPS corrompido) seja descartado sem perder IMU e OBD do
    mesmo pacote.
    """

    model_config = ConfigDict(allow_inf_nan=False, extra="ignore")

    session_id: str
    vehicle_id: str = Field(min_length=1, max_length=64)
    sequence: StrictInt = Field(ge=0)
    gps: dict[str, object] | None = None
    imu: dict[str, object] | None = None
    obd: dict[str, object] | None = None

    @field_validator("session_id")
    @classmethod
    def _valid_session(cls, value: str) -> str:
        if not SESSION_ID_PATTERN.match(value):
            raise ValueError("session_id inválido")
        return value


class TelemetryPacket(BaseModel):
    """Pacote completo tipado (referência do contrato; usado em testes e docs)."""

    model_config = ConfigDict(allow_inf_nan=False, extra="ignore")

    session_id: str
    vehicle_id: str
    sequence: StrictInt = Field(ge=0)
    gps: GpsReading | None = None
    imu: ImuReading | None = None
    obd: ObdReading | None = None
