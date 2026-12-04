"""Estruturas internas já padronizadas (SI) usadas entre os módulos.

Convenções:

* Tempo ``t``: segundos desde a época Unix no relógio de aquisição do
  smartphone (``t_ms / 1000``). Os timestamps originais em ms são preservados
  em ``t_ms``.
* Referencial geográfico local **ENU** (``x`` = Leste, ``y`` = Norte, m), com
  origem definida por sessão no primeiro fix GPS válido.
* Orientação ``psi``: yaw em rad, anti-horário a partir do eixo Leste
  (positivo para a esquerda, Z para cima), normalizado em [-π, π).
* Referencial do **veículo**: X para frente, Y para a esquerda, Z para cima.
  ``ax``/``ay`` são acelerações longitudinal/lateral nesse referencial (m/s²);
  ``r`` é o Yaw Rate (rad/s, positivo para a esquerda).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import StrEnum


class SensorKind(StrEnum):
    GPS = "gps"
    IMU = "imu"
    OBD = "obd"


@dataclass(frozen=True, slots=True)
class GpsMeasurement:
    t: float
    t_ms: int
    latitude: float
    longitude: float
    altitude: float | None
    east: float | None
    north: float | None
    speed: float | None
    course: float | None
    horizontal_accuracy: float | None
    speed_accuracy: float | None
    kind: SensorKind = SensorKind.GPS


@dataclass(frozen=True, slots=True)
class ImuMeasurement:
    t: float
    t_ms: int
    ax: float | None
    ay: float | None
    az: float | None
    wx: float | None
    wy: float | None
    wz: float | None
    kind: SensorKind = SensorKind.IMU

    @property
    def has_accel(self) -> bool:
        return self.ax is not None and self.ay is not None

    @property
    def has_gyro(self) -> bool:
        return self.wz is not None


@dataclass(frozen=True, slots=True)
class ObdMeasurement:
    t: float
    t_ms: int
    speed: float | None
    rpm: float | None
    throttle_position_pct: float | None
    kind: SensorKind = SensorKind.OBD


Measurement = GpsMeasurement | ImuMeasurement | ObdMeasurement


@dataclass(slots=True)
class EstimatedState:
    t: float
    x: float
    y: float
    v: float
    psi: float
    r: float
    ax: float
    ay: float
    std: tuple[float, ...] = field(default_factory=tuple)
    estimator: str = ""
    position_valid: bool = False
    heading_valid: bool = False

    @property
    def t_ms(self) -> int:
        return int(round(self.t * 1000.0))

    def as_dict(self) -> dict[str, object]:
        data = asdict(self)
        data["t_ms"] = self.t_ms
        data["std"] = list(self.std)
        return data


@dataclass(frozen=True, slots=True)
class TrajectoryPoint:
    t: float
    x: float
    y: float
    psi: float
    v: float
    kappa: float | None
    ax: float
    ay: float
    r: float = 0.0
    kappa_gps: float | None = None
    steer_angle: float | None = None

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


@dataclass(frozen=True, slots=True)
class VirtualState:
    """Estado do veículo virtual já convertido para o referencial ENU da sessão."""

    simulation_time: float
    wall_time_ms: int
    received_ms: int
    sequence: int
    x: float
    y: float
    psi: float
    v: float
    vx_world: float
    vy_world: float
    ax: float | None
    ay: float | None
    r: float | None
    sim_x: float
    sim_y: float
    sim_yaw: float
    controls_applied: dict[str, float] | None = None


@dataclass(frozen=True, slots=True)
class SyncErrors:
    """Erros real − virtual (proposta §7.1), todos no referencial ENU."""

    reference_t: float
    virtual_simulation_time: float
    ex: float
    ey: float
    position_error: float
    longitudinal_error: float
    lateral_error: float
    ev: float
    epsi: float | None
    eax: float | None
    eay: float | None
    er: float | None

    def as_dict(self) -> dict[str, object]:
        return asdict(self)
