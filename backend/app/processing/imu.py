"""Transformação da IMU para o referencial do veículo e calibração (proposta §3.6, §5.2).

Modelo:

* ``a_veic = R · (a_disp − b_a) − [0, 0, g]`` (se o acelerômetro inclui a gravidade)
* ``ω_veic = R · (ω_disp − b_g)``

``R`` é a rotação de montagem aparelho → veículo (X frente, Y esquerda,
Z cima), composta como ``Rz(yaw)·Ry(pitch)·Rx(roll)``. ``b_a`` e ``b_g`` são
os offsets do acelerômetro e do giroscópio no referencial do aparelho.

O protocolo atual (§4.1) não traz a orientação do aparelho nem dados de
calibração. Por isso:

* a rotação e os bias podem ser configurados (``BVT_IMU_MOUNT_*``, ``BVT_*_BIAS_*``)
  ou enviados pela API REST de calibração;
* a autocalibração estática (opcional) estima o bias do giroscópio e o
  nivelamento (roll/pitch) a partir da direção da gravidade quando o veículo
  está parado. O yaw de montagem **não** é observável com o veículo parado e
  continua vindo da configuração; o bias do acelerômetro não é separável da
  inclinação apenas com dados estáticos e também vem da configuração.

Limitação: a compensação da gravidade assume pista aproximadamente plana
(pitch/roll do veículo ≈ 0 em relação ao nivelamento calibrado).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from app.core.mathutils import is_finite


def rotation_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rz @ ry @ rx


def rotation_aligning(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Rotação mínima (Rodrigues) que leva a direção ``a`` para a direção ``b``."""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    s = float(np.linalg.norm(v))
    c = float(np.dot(a, b))
    if s < 1e-12:
        if c > 0:
            return np.eye(3)
        # 180°: gira em torno de qualquer eixo ortogonal a ``a``.
        axis = np.cross(a, [1.0, 0.0, 0.0])
        if np.linalg.norm(axis) < 1e-6:
            axis = np.cross(a, [0.0, 1.0, 0.0])
        axis /= np.linalg.norm(axis)
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        return np.eye(3) + 2.0 * k @ k
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k * ((1.0 - c) / (s * s))


@dataclass(slots=True)
class ImuCalibration:
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))
    accel_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))
    source: str = "default"
    leveled: bool = False

    def __post_init__(self) -> None:
        self.rotation = np.asarray(self.rotation, dtype=float).reshape(3, 3)
        self.gyro_bias = np.asarray(self.gyro_bias, dtype=float).reshape(3)
        self.accel_bias = np.asarray(self.accel_bias, dtype=float).reshape(3)
        if not np.all(np.isfinite(self.rotation)):
            raise ValueError("rotação de calibração com valores não finitos")
        if not np.allclose(self.rotation @ self.rotation.T, np.eye(3), atol=1e-6) or np.linalg.det(self.rotation) < 0:
            raise ValueError("a matriz de calibração deve ser uma rotação própria (ortonormal, det=+1)")

    def as_dict(self) -> dict[str, object]:
        return {
            "rotation": self.rotation.round(9).tolist(),
            "gyro_bias": self.gyro_bias.round(9).tolist(),
            "accel_bias": self.accel_bias.round(9).tolist(),
            "source": self.source,
            "leveled": self.leveled,
        }


class ImuTransformer:
    def __init__(self, calibration: ImuCalibration, gravity: float, accel_includes_gravity: bool) -> None:
        self.calibration = calibration
        self.gravity = gravity
        self.accel_includes_gravity = accel_includes_gravity

    def accel_to_vehicle(self, acc_device: tuple[float, float, float]) -> tuple[float, float, float]:
        a = self.calibration.rotation @ (np.asarray(acc_device, dtype=float) - self.calibration.accel_bias)
        if self.accel_includes_gravity:
            a[2] -= self.gravity
        return float(a[0]), float(a[1]), float(a[2])

    def gyro_to_vehicle(self, gyro_device: tuple[float, float, float]) -> tuple[float, float, float]:
        w = self.calibration.rotation @ (np.asarray(gyro_device, dtype=float) - self.calibration.gyro_bias)
        return float(w[0]), float(w[1]), float(w[2])


class StaticCalibrator:
    """Autocalibração com o veículo parado (bias do giroscópio + nivelamento)."""

    def __init__(
        self,
        samples_required: int,
        gravity: float,
        gyro_max: float,
        accel_tolerance: float,
        accel_includes_gravity: bool,
    ) -> None:
        self.samples_required = samples_required
        self.gravity = gravity
        self.gyro_max = gyro_max
        self.accel_tolerance = accel_tolerance
        self.accel_includes_gravity = accel_includes_gravity
        self._acc: list[np.ndarray] = []
        self._gyr: list[np.ndarray] = []
        self.completed = 0

    def reset_window(self) -> None:
        self._acc.clear()
        self._gyr.clear()

    def offer(
        self,
        acc_device: tuple[float, float, float] | None,
        gyro_device: tuple[float, float, float] | None,
        stationary: bool,
    ) -> bool:
        """Acumula uma amostra; retorna True quando a janela está completa."""
        if not stationary or gyro_device is None or not is_finite(*gyro_device):
            self.reset_window()
            return False
        g = np.asarray(gyro_device, dtype=float)
        if float(np.linalg.norm(g)) > self.gyro_max:
            self.reset_window()
            return False
        if acc_device is not None and self.accel_includes_gravity:
            a = np.asarray(acc_device, dtype=float)
            if abs(float(np.linalg.norm(a)) - self.gravity) > self.accel_tolerance:
                self.reset_window()
                return False
            self._acc.append(a)
        self._gyr.append(g)
        return len(self._gyr) >= self.samples_required

    def apply(self, calibration: ImuCalibration) -> ImuCalibration:
        """Gera uma nova calibração a partir da janela acumulada."""
        gyro_bias = np.mean(np.asarray(self._gyr), axis=0)
        rotation = calibration.rotation
        leveled = calibration.leveled
        if self._acc and not calibration.leveled:
            g_dev = np.mean(np.asarray(self._acc), axis=0) - calibration.accel_bias
            g_veh = rotation @ g_dev
            rotation = rotation_aligning(g_veh, np.array([0.0, 0.0, 1.0])) @ rotation
            leveled = True
        self.completed += 1
        self.reset_window()
        return ImuCalibration(rotation, gyro_bias, calibration.accel_bias.copy(), "auto_static", leveled)
