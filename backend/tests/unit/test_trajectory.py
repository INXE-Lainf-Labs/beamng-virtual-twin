"""Fase 3 — curvatura, esterçamento (bicicleta) e trajetória."""

from __future__ import annotations

import math

import pytest

from app.models.state import EstimatedState
from app.trajectory.geometry import (
    curvature_from_yaw_rate,
    max_curvature,
    menger_curvature,
    steering_from_curvature,
)
from app.trajectory.trajectory import GpsCurvatureEstimator, ReferenceTrajectory


class TestGeometry:
    def test_curvature_formula(self) -> None:
        assert curvature_from_yaw_rate(0.2, 10.0, 1.0, 1.0) == pytest.approx(0.02)
        assert curvature_from_yaw_rate(-0.2, 10.0, 1.0, 1.0) == pytest.approx(-0.02)

    @pytest.mark.parametrize("v", [0.0, 1e-9, 0.5, -0.5])
    def test_curvature_near_zero_speed_is_none(self, v: float) -> None:
        assert curvature_from_yaw_rate(0.3, v, 1.0, 1.0) is None

    def test_curvature_saturates(self) -> None:
        kmax = max_curvature(2.7, 0.6)
        assert kmax == pytest.approx(math.tan(0.6) / 2.7)
        assert curvature_from_yaw_rate(5.0, 1.0, 0.5, kmax) == pytest.approx(kmax)

    def test_bicycle_steering(self) -> None:
        # δ = arctan(L·κ); κ = 1/R
        assert steering_from_curvature(1 / 20.0, 2.7) == pytest.approx(math.atan(2.7 / 20.0))
        assert steering_from_curvature(0.0, 2.7) == 0.0

    def test_menger_on_known_circle(self) -> None:
        r = 25.0
        pts = [(r * math.cos(a), r * math.sin(a)) for a in (0.0, 0.3, 0.6)]
        assert menger_curvature(*pts) == pytest.approx(1 / r)
        assert menger_curvature(*reversed(pts)) == pytest.approx(-1 / r)  # sentido horário → negativa
        assert menger_curvature((0, 0), (1, 0), (2, 0)) == pytest.approx(0.0)
        assert menger_curvature((0, 0), (0, 0), (1, 1)) is None

    def test_gps_curvature_estimator_spacing(self) -> None:
        g = GpsCurvatureEstimator(spacing_m=3.0)
        r = 30.0
        for k in range(30):
            a = k * 0.05
            g.add(r * math.cos(a), r * math.sin(a))
        assert g.kappa == pytest.approx(1 / r, rel=1e-3)


def state(t: float, x: float, y: float, psi: float = 0.0, v: float = 10.0, r: float = 0.0) -> EstimatedState:
    return EstimatedState(t, x, y, v, psi, r, 0.1, v * r, position_valid=True, heading_valid=True)


class TestReferenceTrajectory:
    def make(self, **kw: float) -> ReferenceTrajectory:
        args = {"wheelbase_m": 2.7, "max_steer_angle_rad": 0.6, "curvature_min_speed": 1.0, "max_points": 1000,
                "min_spacing_m": 0.5, "min_interval_s": 0.1}
        args.update(kw)
        return ReferenceTrajectory(**args)  # type: ignore[arg-type]

    def test_point_fields_and_curvature(self) -> None:
        tr = self.make()
        p = tr.append_state(state(0.0, 0, 0, 0.3, 10.0, 0.2))
        assert p is not None
        assert (p.t, p.x, p.y, p.psi, p.v, p.ax, p.ay) == (0.0, 0, 0, 0.3, 10.0, 0.1, pytest.approx(2.0))
        assert p.kappa == pytest.approx(0.02)
        assert p.steer_angle == pytest.approx(math.atan(2.7 * 0.02))

    def test_spacing_and_invalid_states(self) -> None:
        tr = self.make()
        assert tr.append_state(state(0.0, 0, 0)) is not None
        assert tr.append_state(state(0.01, 0.1, 0)) is None  # pouco tempo e pouca distância
        assert tr.append_state(state(0.02, 1.0, 0)) is not None  # distância suficiente
        assert tr.append_state(state(0.01, 5.0, 0)) is None  # tempo retrocedeu
        invalid = state(1.0, 9, 9)
        invalid.position_valid = False
        assert tr.append_state(invalid) is None
        assert len(tr) == 2

    def test_state_at_interpolates_with_angle_wrap(self) -> None:
        tr = self.make()
        tr.append_state(state(0.0, 0, 0, math.radians(170)))
        tr.append_state(state(1.0, 10, 0, math.radians(-170)))
        p = tr.state_at(0.5)
        assert p.x == pytest.approx(5.0)
        assert abs(abs(p.psi) - math.pi) < 1e-9
        assert tr.state_at(2.0) is None and tr.state_at(-1.0) is None

    def test_arc_length_lookup(self) -> None:
        tr = self.make()
        for k in range(11):
            tr.append_state(state(float(k), 2.0 * k, 0))
        assert tr.arc_length(10) == pytest.approx(20.0)
        assert tr.point_at_arc(7.0) == pytest.approx((7.0, 0.0))
        assert tr.point_at_arc(25.0) is None
        assert tr.nearest_index(6.9, 1.0) == 3

    def test_bounded_memory(self) -> None:
        tr = self.make(max_points=100)
        for k in range(1000):
            tr.append_state(state(float(k), float(k), 0))
        assert len(tr) <= 100
        assert tr.removed + len(tr) == 1000
        assert tr.points[-1].x == 999.0
