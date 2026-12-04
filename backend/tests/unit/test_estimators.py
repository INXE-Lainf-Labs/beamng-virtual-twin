"""Fase 2 — modelo de movimento, filtro complementar (validado primeiro) e EKF."""

from __future__ import annotations

import math

import numpy as np
import pytest

from app.models.state import GpsMeasurement, ImuMeasurement, ObdMeasurement
from app.processing.complementary import ComplementaryFilter
from app.processing.ekf import ExtendedKalmanFilter
from app.processing.estimator_base import EstimatorParams
from app.processing.motion_model import IPSI, IV, IX, IY, jacobian, propagate, step
from tests.conftest import make_settings

T0 = 1_794_950_000.0


def params() -> EstimatorParams:
    return EstimatorParams.from_settings(make_settings())


def gps(t: float, e: float | None, n: float | None, speed: float | None = None, course: float | None = None,
        acc: float = 3.0) -> GpsMeasurement:
    return GpsMeasurement(t, int(round(t * 1000)), 0.0, 0.0, None, e, n, speed, course, acc, None)


def imu(t: float, ax: float = 0.0, ay: float = 0.0, wz: float = 0.0) -> ImuMeasurement:
    return ImuMeasurement(t, int(round(t * 1000)), ax, ay, 0.0, 0.0, 0.0, wz)


def obd(t: float, v: float) -> ObdMeasurement:
    return ObdMeasurement(t, int(round(t * 1000)), v, None, None)


class TestMotionModel:
    def test_straight_line(self) -> None:
        x = np.array([0, 0, 10.0, 0.0, 0, 0, 0])
        out = propagate(x, 2.0, 0.01)
        assert out[IX] == pytest.approx(20.0) and out[IY] == pytest.approx(0.0)

    def test_orientation_integration_formula(self) -> None:
        # ψ(t) = ψ(t−1) + r·Δt
        x = np.array([0, 0, 0.0, 0.5, 0.2, 0, 0])
        assert step(x, 0.1)[IPSI] == pytest.approx(0.52)

    def test_circle_closes(self) -> None:
        v, radius = 10.0, 50.0
        x = np.array([0, 0, v, 0.0, v / radius, 0, 0])
        out = propagate(x, 2 * math.pi * radius / v, 0.001)
        assert math.hypot(out[IX], out[IY]) < 0.2  # volta à origem (erro de Euler pequeno)

    def test_jacobian_matches_finite_differences(self) -> None:
        x = np.array([1.0, 2.0, 8.0, 0.7, 0.1, 0.5, 0.3])
        h = 0.02
        f = jacobian(x, h)
        num = np.zeros((7, 7))
        eps = 1e-6
        for j in range(7):
            d = np.zeros(7)
            d[j] = eps
            num[:, j] = (step(x + d, h) - step(x - d, h)) / (2 * eps)
        assert np.allclose(f, num, atol=1e-6)

    def test_negative_dt(self) -> None:
        with pytest.raises(ValueError):
            propagate(np.zeros(7), -1.0, 0.01)


@pytest.mark.parametrize("cls", [ComplementaryFilter, ExtendedKalmanFilter])
class TestEstimatorsCommon:
    def test_stationary_vehicle(self, cls: type) -> None:
        f = cls(params())
        for k in range(200):
            t = T0 + 0.02 * k
            f.process(imu(t))
            if k % 5 == 0:
                f.process(obd(t, 0.0))
            if k % 10 == 0:
                f.process(gps(t, 0.0, 0.0, 0.0, None))
        st = f.state()
        assert st is not None and st.position_valid and not st.heading_valid
        assert math.hypot(st.x, st.y) < 0.05 and abs(st.v) < 0.01

    def test_obd_is_speed_reference(self, cls: type) -> None:
        f = cls(params())
        for k in range(100):
            t = T0 + 0.05 * k
            f.process(obd(t, 12.0))
            f.process(imu(t + 0.01))
        assert f.state().v == pytest.approx(12.0, abs=0.05)

    def test_heading_from_gps_course_and_gyro(self, cls: type) -> None:
        f = cls(params())
        f.process(obd(T0, 10.0))
        f.process(gps(T0, 0, 0, 10.0, 1.0))
        assert f.state().heading_valid
        assert f.state().psi == pytest.approx(1.0, abs=1e-6)
        # sem GPS, só giroscópio: ψ cresce r·Δt
        for k in range(1, 51):
            f.process(imu(T0 + 0.02 * k, wz=0.1))
        assert f.state().psi == pytest.approx(1.0 + 0.1 * 1.0, abs=0.02)

    def test_course_ignored_at_low_speed(self, cls: type) -> None:
        f = cls(params())
        f.process(gps(T0, 0, 0, 0.5, 2.0))
        assert not f.state().heading_valid

    def test_out_of_order_measurement_is_ignored(self, cls: type) -> None:
        f = cls(params())
        f.process(imu(T0 + 1.0))
        assert f.process(imu(T0 + 0.5)) is False
        assert f.out_of_order == 1

    def test_long_gap_resets(self, cls: type) -> None:
        f = cls(params())
        f.process(gps(T0, 5.0, 5.0))
        f.process(imu(T0 + 100.0))
        assert f.resets == 1 and not f.state().position_valid

    def test_temporary_gps_loss_dead_reckoning(self, cls: type) -> None:
        f = cls(params())
        v = 10.0
        for k in range(0, 101):
            t = T0 + 0.02 * k
            f.process(imu(t))
            if k % 5 == 0:
                f.process(obd(t, v))
            if k % 10 == 0:
                f.process(gps(t, v * 0.02 * k, 0.0, v, 0.0))
        # 2 s sem GPS
        for k in range(101, 201):
            t = T0 + 0.02 * k
            f.process(imu(t))
            if k % 5 == 0:
                f.process(obd(t, v))
        st = f.state()
        assert st.x == pytest.approx(v * 0.02 * 200, abs=0.5)
        assert abs(st.y) < 0.5

    def test_predict_state_does_not_modify(self, cls: type) -> None:
        f = cls(params())
        f.process(obd(T0, 10.0))
        f.process(gps(T0, 0, 0, 10.0, 0.0))
        before = f.state()
        pred = f.predict_state(T0 + 0.5)
        # x(t) = x0 + v0·t + ½·ax·t² (ψ = 0, r = 0)
        assert pred.x == pytest.approx(before.x + before.v * 0.5 + 0.5 * before.ax * 0.25, abs=1e-3)
        assert f.state().x == before.x


class TestEkfSpecifics:
    def test_covariance_shrinks_with_measurements_and_stays_spd(self) -> None:
        f = ExtendedKalmanFilter(params())
        f.process(gps(T0, 0, 0, 10.0, 0.0))
        p_first = f.P.copy()
        for k in range(1, 200):
            t = T0 + 0.02 * k
            f.process(imu(t))
            if k % 5 == 0:
                f.process(obd(t, 10.0))
            if k % 10 == 0:
                f.process(gps(t, 10.0 * 0.02 * k, 0.0, 10.0, 0.0))
        assert f.P[IV, IV] < p_first[IV, IV]
        assert np.allclose(f.P, f.P.T)
        assert np.all(np.linalg.eigvalsh(f.P) > 0)

    def test_gps_outlier_is_gated(self) -> None:
        f = ExtendedKalmanFilter(params())
        for k in range(50):
            t = T0 + 0.1 * k
            f.process(obd(t, 0.0))
            f.process(gps(t, 0.0, 0.0, 0.0, None, acc=2.0))
        f.process(gps(T0 + 5.1, 300.0, 0.0, 0.0, None, acc=2.0))  # salto de 300 m
        assert f.rejected >= 1
        assert abs(f.state().x) < 1.0

    def test_persistent_measurement_is_eventually_accepted(self) -> None:
        f = ExtendedKalmanFilter(params())
        for k in range(20):
            f.process(gps(T0 + 0.1 * k, 0.0, 0.0, 0.0, None, acc=1.0))
        for k in range(20, 40):
            f.process(gps(T0 + 0.1 * k, 200.0, 0.0, 0.0, None, acc=1.0))
        assert f.state().x == pytest.approx(200.0, abs=5.0)

    def test_heading_innovation_wraps(self) -> None:
        f = ExtendedKalmanFilter(params())
        f.process(gps(T0, 0, 0, 10.0, math.radians(179)))
        f.process(gps(T0 + 0.01, 0.1, 0, 10.0, math.radians(-179)))
        # a média deve ficar perto de ±180°, e não perto de 0°
        assert abs(abs(f.state().psi) - math.pi) < math.radians(3)

    def test_gyro_and_accel_update_rates(self) -> None:
        # Com a referência de velocidade (OBD) coerente com ax, a aceleração medida é atribuída
        # ao movimento e não ao viés. Sem referência, ax e o viés não são distinguíveis.
        f = ExtendedKalmanFilter(params())
        for k in range(250):
            t = T0 + 0.02 * k
            f.process(imu(t, ax=1.5, ay=-0.7, wz=0.25))
            if k % 5 == 0:
                f.process(obd(t, 1.5 * 0.02 * k))
        st = f.state()
        assert st.r == pytest.approx(0.25, abs=0.01)
        assert st.ax == pytest.approx(1.5, abs=0.05)
        assert st.ay == pytest.approx(-0.7, abs=0.05)


class TestAccelBias:
    def test_ramp_gravity_component_does_not_make_speed_diverge(self) -> None:
        """Regressão: em rampa o acelerômetro mede ax + g·sen θ; o OBD deve continuar mandando em v."""
        f = ExtendedKalmanFilter(params())
        bias = 9.80665 * math.sin(math.radians(6.0))  # ≈ 1,02 m/s²
        for k in range(1500):  # 30 s a 50 Hz, velocidade constante de 3,33 m/s
            t = T0 + 0.02 * k
            f.process(imu(t, ax=bias))
            if k % 5 == 0:
                f.process(obd(t, 3.33))
        st = f.state()
        assert st.v == pytest.approx(3.33, abs=0.05)
        assert st.ax == pytest.approx(0.0, abs=0.05)
        assert f.accel_bias == pytest.approx(bias, abs=0.05)
        assert f.rejected == 0

    def test_obd_reference_is_never_gated(self) -> None:
        f = ExtendedKalmanFilter(params())
        for k in range(50):
            f.process(obd(T0 + 0.1 * k, 10.0))
        f.process(obd(T0 + 5.1, 30.0))  # salto grande: ainda assim é aplicado
        assert f.rejected == 0 and f.state().v > 12.0

    def test_exposed_state_keeps_proposal_vector(self) -> None:
        f = ExtendedKalmanFilter(params())
        f.process(obd(T0, 5.0))
        assert len(f.state().std) == 7  # X = [x, y, v, ψ, r, ax, ay]
