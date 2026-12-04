"""Fase 2 — transformação/calibração da IMU e sincronização temporal."""

from __future__ import annotations

import math

import numpy as np
import pytest

from app.processing.imu import (
    ImuCalibration,
    ImuTransformer,
    StaticCalibrator,
    rotation_aligning,
    rotation_from_rpy,
)
from app.processing.time_alignment import SampleQuality, SensorAligner, TimeSeries

G = 9.80665


class TestRotations:
    def test_rpy_is_proper_rotation(self) -> None:
        r = rotation_from_rpy(0.1, -0.2, 0.3)
        assert np.allclose(r @ r.T, np.eye(3))
        assert np.linalg.det(r) == pytest.approx(1.0)

    def test_yaw_90_maps_x_to_y(self) -> None:
        r = rotation_from_rpy(0, 0, math.pi / 2)
        assert r @ np.array([1.0, 0, 0]) == pytest.approx([0, 1, 0])

    @pytest.mark.parametrize("a", [[0, 0, 1], [1, 0, 0], [0.3, -0.2, 0.9], [0, 0, -1]])
    def test_aligning(self, a: list[float]) -> None:
        a_arr = np.array(a, dtype=float)
        r = rotation_aligning(a_arr, np.array([0, 0, 1.0]))
        out = r @ (a_arr / np.linalg.norm(a_arr))
        assert out == pytest.approx([0, 0, 1], abs=1e-9)
        assert np.allclose(r @ r.T, np.eye(3))

    def test_invalid_calibration_matrix(self) -> None:
        with pytest.raises(ValueError):
            ImuCalibration(rotation=np.diag([1.0, 1.0, -1.0]))  # reflexão (det = −1)


class TestImuTransformer:
    def test_identity_with_gravity_compensation(self) -> None:
        t = ImuTransformer(ImuCalibration(), G, True)
        assert t.accel_to_vehicle((0.5, -1.0, G)) == pytest.approx((0.5, -1.0, 0.0))
        assert t.gyro_to_vehicle((0.0, 0.0, 0.2)) == pytest.approx((0.0, 0.0, 0.2))

    def test_android_portrait_flat_mount(self) -> None:
        # Aparelho deitado, topo da tela para frente: y_disp = frente, x_disp = direita.
        # Veículo: X frente, Y esquerda → x_veic = y_disp, y_veic = −x_disp, ou seja, Rz(−90°).
        cal = ImuCalibration(rotation=rotation_from_rpy(0, 0, -math.pi / 2))
        t = ImuTransformer(cal, G, True)
        ax, ay, az = t.accel_to_vehicle((-2.0, 3.0, G))  # 3 m/s² p/ frente, 2 m/s² p/ esquerda
        assert (ax, ay, az) == pytest.approx((3.0, 2.0, 0.0))
        # Giro anti-horário (esquerda) é +z em ambos os referenciais
        assert t.gyro_to_vehicle((0, 0, 0.3))[2] == pytest.approx(0.3)

    def test_bias_removed_in_device_frame(self) -> None:
        cal = ImuCalibration(gyro_bias=[0.01, -0.02, 0.05], accel_bias=[0.1, 0.0, 0.0])
        t = ImuTransformer(cal, G, True)
        assert t.gyro_to_vehicle((0.01, -0.02, 0.25)) == pytest.approx((0.0, 0.0, 0.2))
        assert t.accel_to_vehicle((0.1, 0.0, G))[0] == pytest.approx(0.0)

    def test_without_gravity(self) -> None:
        t = ImuTransformer(ImuCalibration(), G, False)
        assert t.accel_to_vehicle((0.0, 0.0, 0.4))[2] == pytest.approx(0.4)


class TestStaticCalibrator:
    def test_estimates_gyro_bias_and_levels_tilted_phone(self) -> None:
        tilt = rotation_from_rpy(math.radians(8), math.radians(-5), 0)
        gravity_dev = tilt.T @ np.array([0, 0, G])  # gravidade vista pelo aparelho inclinado
        bias = np.array([0.004, -0.003, 0.012])
        cal = StaticCalibrator(20, G, 0.05, 0.6, True)
        done = False
        for _ in range(20):
            done = cal.offer(tuple(gravity_dev), tuple(bias), stationary=True)
        assert done
        new = cal.apply(ImuCalibration())
        assert new.gyro_bias == pytest.approx(bias)
        assert new.leveled
        t = ImuTransformer(new, G, True)
        assert t.accel_to_vehicle(tuple(gravity_dev)) == pytest.approx((0, 0, 0), abs=1e-9)
        # O nivelamento é a rotação mínima: o eixo de rotação é horizontal (sem componente de yaw)
        r = new.rotation
        assert r[1, 0] - r[0, 1] == pytest.approx(0.0, abs=1e-12)

    def test_window_resets_when_moving(self) -> None:
        cal = StaticCalibrator(5, G, 0.05, 0.6, True)
        for _ in range(4):
            cal.offer((0, 0, G), (0, 0, 0), True)
        assert not cal.offer((0, 0, G), (0, 0, 0.5), True)  # rotação alta → não está parado
        assert not cal.offer((0, 0, G), (0, 0, 0), False)
        assert len(cal._gyr) == 0


class TestTimeAlignment:
    def test_interpolation_hold_and_missing(self) -> None:
        s = TimeSeries()
        s.add(10.0, 0.0)
        s.add(10.2, 2.0)
        v = s.value_at(10.05, max_gap_s=0.5, max_age_s=0.3)
        assert v.quality is SampleQuality.INTERPOLATED and v.value == pytest.approx(0.5)
        assert s.value_at(10.2, 0.5, 0.3).quality is SampleQuality.EXACT
        held = s.value_at(10.4, 0.5, 0.3)
        assert held.quality is SampleQuality.HELD and held.value == 2.0 and held.age_s == pytest.approx(0.2)
        assert s.value_at(10.6, 0.5, 0.3).quality is SampleQuality.MISSING
        assert s.value_at(9.0, 0.5, 0.3).quality is SampleQuality.MISSING

    def test_does_not_interpolate_across_gaps(self) -> None:
        s = TimeSeries()
        s.add(0.0, 0.0)
        s.add(5.0, 10.0)
        v = s.value_at(2.5, max_gap_s=1.0, max_age_s=1.0)
        assert v.quality is SampleQuality.MISSING

    def test_out_of_order_insertion_and_dedup(self) -> None:
        s = TimeSeries()
        for t, val in [(1.0, 1.0), (3.0, 3.0), (2.0, 2.0), (2.0, 99.0)]:
            s.add(t, val)
        assert len(s) == 3
        assert s.value_at(2.5, 5, 5).value == pytest.approx(2.5)

    def test_sensor_aligner(self) -> None:
        gaps = {"gps": 1.0, "imu": 0.1, "obd": 0.5}
        a = SensorAligner(gaps, gaps)
        a.add("imu_wz", 0.00, 0.1)
        a.add("imu_wz", 0.02, 0.3)
        a.add("obd_speed", 0.0, 10.0)
        out = a.align(0.01)
        assert out["imu_wz"].value == pytest.approx(0.2)
        assert out["obd_speed"].quality is SampleQuality.HELD
        assert out["gps_east"].quality is SampleQuality.MISSING
